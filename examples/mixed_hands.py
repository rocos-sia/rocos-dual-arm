"""Offline example for two seven-axis arms, a left G20 and a right RH56E2."""

import argparse
from pathlib import Path

import numpy as np

from drivers.hands.g20.g20_left import protocol as g20


FPS = 20
STEP_MS = 1000 // FPS
G20_INDICES = [i for i, name in enumerate(g20.JOINT_NAMES) if name != "Reserved"]
RH_CHANNELS = ("thumb-rot", "thumb", "index", "middle", "ring", "pinky")
NAMES = (
    [f"{side}_arm.joint_{joint}_rad" for side in ("left", "right") for joint in range(1, 8)]
    + [f"left_g20.{g20.JOINT_NAMES[i]}" for i in G20_INDICES]
    + [f"right_rh56e2.{name}" for name in RH_CHANNELS]
)
ARMS = slice(0, 14)
LEFT = slice(14, 30)
RIGHT = slice(30, 36)


class ActionTimeline:
    """Single-threaded virtual clock. Each row is an absolute interval target."""

    def __init__(self):
        self.pending = {}
        self.last_sequence = -1

    def submit(self, sequence, arrival_ms, start_ms, actions):
        if sequence <= self.last_sequence:
            return
        rows = np.asarray(actions, dtype=np.float32)
        if rows.ndim == 1:
            rows = rows[None, :]
        if rows.ndim != 2 or not len(rows) or rows.shape[1] != len(NAMES):
            raise ValueError("Expected a target (36,) or a chunk (N, 36)")
        if start_ms < 0 or start_ms % STEP_MS or not np.isfinite(rows).all():
            raise ValueError("Expected aligned start time and finite targets")
        for hand, limit in ((LEFT, 255), (RIGHT, 1000)):
            values = rows[:, hand]
            if np.any((values < 0) | (values > limit) | (values != np.rint(values))):
                raise ValueError(f"Hand targets must be integers in [0, {limit}]")

        self.last_sequence = sequence
        # Keep the original time base when inference completes late.
        first = max(0, (arrival_ms - start_ms + STEP_MS - 1) // STEP_MS)
        if first >= len(rows):
            return
        splice_ms = start_ms + first * STEP_MS
        self.pending = {t: row for t, row in self.pending.items() if t < splice_ms}
        for index in range(first, len(rows)):
            self.pending[start_ms + index * STEP_MS] = rows[index].copy()


class MockHandNode:
    def __init__(self, initial, period_ms):
        self.period_ms = period_ms
        self.target = initial.copy()
        self.feedback = initial.copy()
        self.sample_ms = 0

    def tick(self, now_ms, latest):
        if now_ms % self.period_ms:
            return
        self.feedback = self.target
        self.sample_ms = now_ms
        self.target = latest.copy()


def g20_frames(target):
    # Preserve the reserved bytes from the SDK's preset when encoding commands.
    positions = list(g20.POSES["open"])
    for index, value in zip(G20_INDICES, target, strict=True):
        positions[index] = int(value)
    return g20.position_frames(positions)


def pose(fraction):
    arms = np.linspace(-0.03, 0.03, 14) * fraction
    opened = np.array(g20.POSES["open"])[G20_INDICES]
    closed = np.array(g20.POSES["fist"])[G20_INDICES]
    left = np.rint(opened + fraction * (closed - opened))
    right = [865] + [round(1000 - 200 * fraction)] * 5
    return np.concatenate((arms, left, right)).astype(np.float32)


def simulate():
    # (arrival, first interval, one target or a chunk). The last chunk arrives
    # after its first interval has started, so its first row must be skipped.
    events = {
        0: (0, pose(0.1)),
        34: (50, [pose(0.2), pose(0.3), pose(0.4), pose(0.5)]),
        187: (150, [pose(0.9), pose(0.6), pose(0.5), pose(0.4), pose(0.3)]),
        348: (350, pose(0.1)),
    }
    timeline = ActionTimeline()
    initial = pose(0)
    arms = initial[ARMS]
    left = MockHandNode(initial[LEFT], period_ms=100)
    right = MockHandNode(initial[RIGHT], period_ms=50)
    frames = []
    now = 0
    while True:
        if now in events:
            start, actions = events[now]
            timeline.submit(now, now, start, actions)
        if now % STEP_MS == 0:
            target = timeline.pending.pop(now, None)
            if target is None:
                break
            origin = arms
            left.tick(now, target[LEFT])
            right.tick(now, target[RIGHT])
            if left.sample_ms == now:
                payloads = [frame[1:] for frame in g20_frames(left.target)]
                decoded = np.array(g20.decode_joints(payloads))[G20_INDICES]
                np.testing.assert_array_equal(decoded, left.target)
            frames.append({
                "observation.state": np.concatenate((arms, left.feedback, right.feedback)),
                "action": target,
                "hand_target": np.concatenate((left.target, right.target)),
                "observation.hand_age_ms": np.array(
                    [now - left.sample_ms, now - right.sample_ms], dtype=np.float32
                ),
            })
        # Illustrative 1 ms samples with zero velocity and acceleration at each end.
        phase = (now % STEP_MS + 1) / STEP_MS
        blend = phase**3 * (10 + phase * (-15 + 6 * phase))
        arms = origin + blend * (target[ARMS] - origin)
        now += 1
    print(f"{now} virtual cycles per arm, {len(frames)} frames at {FPS} FPS")
    return frames


def write_and_verify(root: Path, frames):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    names = {
        "observation.state": NAMES,
        "action": NAMES,
        "hand_target": NAMES[14:],
        "observation.hand_age_ms": ["left", "right"],
    }
    features = {
        key: {"dtype": "float32", "shape": (len(fields),), "names": fields}
        for key, fields in names.items()
    }
    repo_id = "local/rocos_mixed_hands_sim"
    dataset = LeRobotDataset.create(
        repo_id=repo_id, root=root, fps=FPS, features=features,
        robot_type="rocos_dualarm_g20_rh56e2_sim", use_videos=False,
    )
    try:
        for frame in frames:
            dataset.add_frame({**frame, "task": "Simulate a two-hand grasp"})
        dataset.save_episode()
    finally:
        dataset.finalize()

    restored = LeRobotDataset(repo_id=repo_id, root=root)
    if len(restored) != len(frames) or restored.num_episodes != 1:
        raise ValueError("Unexpected episode or frame count")
    for index, frame in enumerate(frames):
        sample = restored[index]
        for key, values in frame.items():
            np.testing.assert_array_equal(sample[key].numpy(), values)
        np.testing.assert_allclose(sample["timestamp"].item(), index / FPS, atol=1e-6)
    print(f"Verified {len(frames)} frames from {root}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="Write and verify a new local LeRobot dataset")
    args = parser.parse_args()
    frames = simulate()
    if args.output:
        write_and_verify(args.output, frames)
