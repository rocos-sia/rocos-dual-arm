"""Audit device_simulation.py artifacts without loading whole cycle traces into RAM."""

import argparse
import json
import re
import struct
from array import array
from pathlib import Path

import numpy as np

HEADER = struct.Struct(">4sBBH16QBBiBBB")


def load(path):
    return json.loads(path.read_text())


def percentiles_ns(values):
    if not len(values):
        return {}
    p = np.percentile(np.asarray(values) / 1e6, [50, 99, 99.9, 100])
    return dict(zip(("p50", "p99", "p999", "max"), p.tolist()))


def client(root, name):
    folder = root / name
    tx = np.loadtxt(folder / "send.csv", dtype=np.int64, delimiter=",", ndmin=2)
    rx = np.loadtxt(folder / "feedback.csv", dtype=np.int64, delimiter=",", ndmin=2)
    assert tx.shape[1] == 4 and rx.shape[1] == 11 and len(tx) > 1
    assert np.array_equal(tx[:, 0], np.arange(1, len(tx) + 1))
    assert np.all(np.diff(tx[:, 1]) > 0) and np.all(tx[:, 2] >= tx[:, 1])
    assert np.all(np.diff(rx[:, 0]) > 0) and np.all(np.diff(rx[:, 2]) >= 0)
    assert np.all(rx[:, 3] <= rx[:, 2]) and not np.any(rx[:, 10])
    assert rx[-1, 2] == rx[-1, 3] == len(tx) and rx[-1, 8] == 5
    outcome = (folder / "log").read_text()
    normal = "normal=1 reason=finish" in outcome
    assert normal or (name == "arms-pair" and "normal=0 reason=target_expired" in outcome)
    selected = re.search(r"\bselected=(\d+)", outcome)
    assert "READ samples=" in (root / ("read-" + name) / "log").read_text()
    rows = rx[rx[:, 9] == 1]
    assert len(rows) > 1 and np.all(rows[:, 0] >= rows[:, 1])
    # Client may miss transient states. Only compare a sequence with its own acceptance timestamp.
    changes = rows[np.diff(rows[:, 2], prepend=0) > 0]
    accepted = changes[:, 4] - tx[changes[:, 2] - 1, 1]
    assert np.all(accepted >= 0)
    duration = (rows[-1, 0] - rows[0, 0]) / 1e9
    half = np.searchsorted(tx[:, 1], int(tx[0, 1]) + (int(tx[-1, 1]) - int(tx[0, 1])) // 2)
    stats = {
        "sent": len(tx),
        "last_applied": int(rx[-1, 3]),
        "normal": normal,
        "velocity_masks": np.unique(tx[:, 3]).tolist(),
        "half_gap_median_ms": [
            float(np.median(np.diff(part[:, 1]))) / 1e6
            for part in (tx[:half], tx[half:])
            if len(part) > 1
        ],
        "input_gap_ms": percentiles_ns(np.diff(tx[:, 1])),
        "publish_ms": percentiles_ns(tx[:, 2] - tx[:, 1]),
        "observed_accepted": len(changes),
        "sample_to_accept_ms": percentiles_ns(accepted),
        "feedback_age_ms": percentiles_ns(rows[:, 0] - rows[:, 1]),
        "feedback_gap_ms": percentiles_ns(np.diff(rows[:, 0])),
        "valid_samples": len(rows),
        "observed_hz": (len(rows) - 1) / duration,
        "worker_hz": float(rows[-1, 6] - rows[0, 6]) / duration,
        "missed_ticks": int(rx[-1, 7]),
    }
    if selected:
        count = int(selected[1])
        assert len(changes) <= count <= len(tx)
        stats.update(selected=count, unselected=len(tx) - count)
    if name.startswith("hands-"):
        assert np.all(changes[:, 3] == changes[:, 2]) and np.all(changes[:, 5] >= changes[:, 4])
        stamps = np.unique(rows[:, 1])
        if len(stamps) > 1:
            stats["unique_feedback_hz"] = float(len(stamps) - 1) * 1e9 / float(stamps[-1] - stamps[0])
            stats["source_gap_ms"] = percentiles_ns(np.diff(stamps))
        stats["observed_write_ms"] = percentiles_ns(changes[:, 5] - tx[changes[:, 2] - 1, 1])
    return stats, tx, dict(zip(changes[:, 2], changes[:, 4]))


def arm(root, status, tx, accepted, block, *, dispatched=None, pair_stamps=None):
    # RobotClient has one sequence per request, including multi-row chunks.
    # Compare arm progress to actual Coordinator dispatches, never to request count.
    expected = len(tx) if dispatched is None else dispatched
    first = {}
    periods, plans, path, downstream = (array("q") for _ in range(4))
    previous = 0
    last = 0
    count = 0
    gaps = []
    with (root / f"cycles-{status['arm']}.bin").open("rb") as stream:
        while raw := stream.read(HEADER.size):
            (
                magic,
                version,
                kind,
                size,
                instance,
                session,
                _,
                _,
                cycle,
                received,
                planned,
                applied,
                _,
                stamp,
                submitted,
                _,
                _,
                _,
                plan_ns,
                sampled,
                _,
                _,
                error,
                flags,
                dof,
                dq,
            ) = HEADER.unpack(raw)
            assert (magic, version, kind, dof) == (b"RCS4", 1, 4, 7)
            assert (instance, session) == (status["instance"], status["session"])
            assert dq in (0, 1) and size == HEADER.size + 56 * (8 + dq)
            data = stream.read(size - HEADER.size)
            # Seven doubles for q_ref, followed by dq_ref, ddq_ref and q_cmd.
            assert len(data) == size - HEADER.size and data[-224:-168] == data[-56:]
            count += 1
            assert count == cycle and not error and flags == 3
            assert last <= applied <= planned <= received <= expected
            if previous:
                assert stamp > previous
                periods.append(stamp - previous)
            previous = stamp
            plans.append(plan_ns)
            if applied != last:
                if applied > last + 1 and len(gaps) < 20:
                    gaps.append(
                        {
                            "first_missing": last + 1,
                            "next_applied": applied,
                            "cycle": cycle,
                            "preceding_period_ms": periods[-1] / 1e6 if periods else None,
                            "first_missing_seen_by_node": last + 1 in accepted,
                        }
                    )
                if tx is not None:
                    sent = tx[applied - 1]
                    assert sampled == sent[1] and dq == ((sent[3] >> block) & 1)
                assert submitted >= sampled
                if pair_stamps is not None and pair_stamps.setdefault(applied, sampled) != sampled:
                    raise ValueError(f"pair timestamp mismatch at dispatch {applied}")
                first[applied] = submitted
                path.append(submitted - sampled)
                if applied in accepted:
                    assert submitted >= accepted[applied]
                    downstream.append(submitted - accepted[applied])
                last = applied
    assert count == status["cycle"] and last == expected == status["applied"]
    assert not status["trace_drops"] and not status["error"] and status["state"] == "STOPPED"
    stats = {
        "cycles": count,
        "hz": 1e9 / np.mean(periods),
        "submitted": len(first),
        "missing": expected - len(first),
        "gap_examples": gaps,
        "covered": status["covered"],
        "rejected": status["rejected"],
        "submission_ms": percentiles_ns(path),
        "accept_to_submit_ms": percentiles_ns(downstream),
        "period_ms": percentiles_ns(periods),
        "over_2ms": int(np.sum(np.asarray(periods) > 2000000)),
        "plan_ms": percentiles_ns(plans),
        "plan_over_1ms": int(np.sum(np.asarray(plans) > 1000000)),
    }
    return stats, first


def robot_report(root):
    terminal = load(root / "terminal.json")
    codes = load(root / "exit.json")
    sessions = re.findall(
        r"terminal generation=(\d+) reason=(\S+) stopped=(\d+) dispatched=(\d+) normal=(\d+)",
        (root / "coordinator/log").read_text(),
    )
    paired = terminal["same_group"]
    assert len(sessions) == (1 if paired else 2)
    expected = {}
    if codes["mock-left"] == -9:
        expected["mock-left"] = -9
        assert paired and sessions[0][2] == "11" and sessions[0][4] == "0"
    elif sessions[0][1] == "input_timeout":
        assert paired and sessions[0][2] == "15" and sessions[0][4] == "0"
    else:
        assert all(s[1] == "finish" and s[4] == "1" for s in sessions)
        assert [int(s[2]) for s in sessions] == ([15] if paired else [5, 10])
        if paired:
            assert terminal["last_pair_applied"] and terminal["normal_stop_confirmed"]
    assert all(value == expected.get(key, 0) for key, value in codes.items())
    results, commits = {}, []
    pair_stamps = {} if paired else None
    for i, side in enumerate(("left", "right")):
        count = int(sessions[0 if paired else i][3])
        results[side], times = arm(root, terminal[side], None, {}, i, dispatched=count,
                                   pair_stamps=pair_stamps)
        commits.append(times)
    if paired:
        left, right = commits
        results["unilateral"] = len(left.keys() ^ right.keys())
        skew = [abs(left[k] - right[k]) for k in left.keys() & right.keys()]
        results["skew_ms"] = percentiles_ns(skew)
        results["skew_over_1ms"] = sum(x > 1_000_000 for x in skew)
    (root / "robot-metrics.json").write_text(json.dumps(results, indent=2) + "\n")
    print(root, "submitted", [len(x) for x in commits], "unilateral", results.get("unilateral"))
    if paired and results["unilateral"]:
        raise ValueError("asymmetric pair submission, inspect traces")


def report(root):
    if not __debug__:
        raise ValueError("enable assertions for auditing")
    if (root / "coordinator").exists():
        return robot_report(root)
    assert not any(load(root / "exit.json").values())
    terminal = load(root / "terminal.json")
    paired = (root / "arms-pair").exists()
    results = {}
    for side in ("left", "right"):
        name = "hands-" + side
        results[name] = client(root, name)[0]
    if paired:
        results["arms-pair"], tx, accepted = client(root, "arms-pair")
        assert terminal["same_group"] and terminal["stopped"]
        if results["arms-pair"]["normal"]:
            assert terminal["last_pair_applied"] and terminal["normal_stop_confirmed"]
            assert terminal["pair_seq"] == terminal["complete_seq"] == len(tx)
        assert terminal["session"] == terminal["left"]["session"] == terminal["right"]["session"]
    commits = []
    for index, side in enumerate(("left", "right")):
        key = "arms-pair"
        if not paired:
            key = "arms-" + side
            results[key], tx, accepted = client(root, key)
        assert f"session={terminal[side]['session']}\n" in (root / key / "log").read_text()
        results[side], times = arm(root, terminal[side], tx, accepted, index if paired else 0)
        commits.append(times)
    if paired:
        left, right = commits
        common = left.keys() & right.keys()
        results["unilateral"] = len(left.keys() ^ right.keys())
        results["skew_ms"] = percentiles_ns([abs(left[k] - right[k]) for k in common])
    (root / "device-metrics.json").write_text(json.dumps(results, indent=2) + "\n")
    print(
        root,
        "submitted",
        [len(x) for x in commits],
        "missing",
        [results[s]["missing"] for s in ("left", "right")],
        "unilateral",
        results.get("unilateral"),
    )
    if paired and results["unilateral"]:
        raise ValueError("asymmetric pair submission, inspect traces")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    for run in parser.parse_args().runs:
        report(run)
