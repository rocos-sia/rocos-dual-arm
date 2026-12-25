"""Opt-in device and RobotClient integration in a private MuJoCo and hand simulation."""

import argparse
import json
import os
import secrets
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def read(path):
    return json.loads(path.read_text())


def wait_for(check, timeout=12):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if check():
                return
        except urllib.error.URLError:
            pass
        time.sleep(0.025)
    raise TimeoutError("fixture did not become ready")


def main(args):
    if not __debug__ or not 2 <= args.seconds <= 3600:
        raise ValueError("enable assertions and choose a duration between 2 and 3600 s")
    if (args.expire_arm or args.kill_arm_node) and (args.independent or args.seconds < 6):
        raise ValueError("arm fault injection needs paired mode and at least 6 s")
    if args.coordinator:
        if (args.independent or args.kill_arm_node or args.expire_arm or args.position_only
                or args.split_rate or args.seconds < 5):
            raise ValueError("coordinator scenarios need dedicated simulation and at least 5 seconds")
        args.yaml_hands = True
    if args.split_rate:
        args.independent = True
    out = args.output.resolve()
    nodes = args.nodes.resolve()
    prefix = args.app_prefix.resolve()
    app = prefix / "bin/rocosDualArmMain"
    sim = args.sim.resolve()
    fixture = args.dualarm.resolve() / "test/streaming_mujoco.py"
    assert not out.exists() and all(f.is_file() for f in (app, sim, fixture))
    for name in ["rocos_mock_hand", "rocos_dual_arm_node", "rocos_device_client"]:
        assert (nodes / name).is_file()
    if args.yaml_hands:
        assert (nodes / "rocos_hand_node").is_file()
    if args.coordinator:
        assert (nodes / "rocos_coordinator").is_file()
        assert (nodes.parent / "python/rocos_robot.py").is_file()
        if args.coordinator == "cpp":
            assert (nodes / "rocos_robot_stream").is_file()
    # Use the dualarm branch's checked configuration generator without launching it.
    command = [
        sys.executable,
        fixture,
        "--check",
        "--bin",
        app.parent,
        "--arm",
        "pair",
        "--model-root",
        prefix / "share/rocos/dualarm/model",
        "--output",
        out,
        "--seconds",
        str(args.seconds + 10),
    ]
    if args.shoulder:
        command.append("--shoulder")
    subprocess.run(command, check=True, timeout=30)
    cfg = read(out / "app.json")
    scenario = read(out / "simulator.json")
    assert cfg["http_host"] == "127.0.0.1" and len(scenario["masters"]) == 2
    port = cfg["http_port"]
    buses = [item["ecat_id"] for item in scenario["masters"]]
    sides = ["left", "right"]
    assert len(set(buses)) == 2 and min(buses) > 1
    for side, bus in zip(sides, buses):
        robot = read(out / side / "user.json")["robot"]
        assert robot["master_type"] == "mujoco" and robot["ecat_id"] == bus
        assert not list(Path("/dev/shm").glob(f"*_{bus}*"))
    group = [str(20 + secrets.randbelow(180)), "cell_" + secrets.token_hex(6)]
    procs = {}
    env = dict(
        os.environ,
        HOME=str(out),
        ROCOS_STREAM_TRACE_DIR=str(out),
        OPENBLAS_NUM_THREADS="1",
        OMP_NUM_THREADS="1",
    )

    if args.coordinator:
        env["PYTHONPATH"] = str(nodes.parent / "python")
        script = ROOT / "examples/robot_control/stream.py"

    def spawn(name, cmd):
        folder = out / name
        folder.mkdir()
        with (folder / "log").open("w") as log:
            proc = subprocess.Popen(
                list(map(str, cmd)), cwd=folder, stdout=log, stderr=subprocess.STDOUT, env=env
            )
        procs[name] = proc
        (out / "processes.json").write_text(
            json.dumps({k: [v.pid, v.args] for k, v in procs.items()}, indent=2)
        )
        return proc

    def call(side, path, body=None, headers=None):
        url = f"http://127.0.0.1:{port}/api/arms/{side}/{path}"
        request = urllib.request.Request(
            url,
            data=None if body is None else json.dumps(body).encode(),
            headers={"Content-Type": "application/json", **(headers or {})},
        )
        with OPENER.open(request, timeout=3) as response:
            result = json.load(response)
        assert result["success"], result.get("message")
        return result.get("data")

    def owned():
        assert server.poll() is None and simulator.poll() is None
        inodes = {
            row.split()[9]
            for row in Path("/proc/net/tcp").read_text().splitlines()[1:]
            if row.split()[1] == f"0100007F:{port:04X}" and row.split()[3] == "0A"
        }
        if not inodes:
            return False
        sockets = {f"socket:[{inode}]" for inode in inodes}
        for fd in Path(f"/proc/{server.pid}/fd").iterdir():
            try:
                if os.readlink(fd) in sockets:
                    return True
            except FileNotFoundError:
                # A transient descriptor can close between readdir and readlink.
                continue
        return False

    def switch(side, operation):
        assert owned()
        owner = group[1] + "-" + side
        data = call(side, "control/acquire", {"client_id": owner, "client_name": "simulation"})
        headers = {"X-Rocos-Control-Token": data["token"], "X-Rocos-Client-Id": owner}
        try:
            call(side, "robot/" + operation, {}, headers)
        finally:
            call(side, "control/release", {}, headers)

    def client(label, resource, mode="run", seconds=None):
        return spawn(
            label, [nodes / "rocos_device_client", *group, resource, seconds or args.seconds, mode]
        )

    def done(name, timeout):
        p = procs[name]
        if p.wait(timeout) != 0:
            raise RuntimeError(name + ": " + (out / name / "log").read_text()[-900:])

    launched = time.monotonic()
    killed = False
    try:
        simulator = spawn("simulator", [sim, "--config", out / "simulator.json"])
        wait_for(lambda: all(Path(f"/dev/shm/ecm_v2_{b}").exists() for b in buses))
        assert Path(f"/proc/{simulator.pid}/exe").resolve() == sim
        maps = Path(f"/proc/{simulator.pid}/maps").read_text()
        assert all(f"/dev/shm/ecm_v2_{b}\n" in maps for b in buses)
        server = spawn("app", [app, "--config=" + str(out / "app.json")])
        wait_for(owned)
        assert Path(f"/proc/{server.pid}/exe").resolve() == app.resolve()
        maps = Path(f"/proc/{server.pid}/maps").read_text()
        assert all(f"/dev/shm/ecm_v2_{b}\n" in maps for b in buses)
        for side, bus in zip(sides, buses):
            st = call(side, "robot/streaming/status")
            assert st["master_id"] == bus and st["state"] == "IDLE"
        for side in sides:
            switch(side, "enable")
        wait_for(
            lambda: all(call(s, "robot/streaming/status")["state"] == "STOPPED" for s in sides)
        )
        spawn("arms", [nodes / "rocos_dual_arm_node", *group, port])
        for side in sides:
            if args.yaml_hands:
                file = "l20_left.yaml" if side == "left" else "rh56e2_right.yaml"
                spawn("mock-" + side, [
                    nodes / "rocos_hand_node", *group, ROOT / "config/devices" / file, "--sim"
                ])
            else:
                spawn("mock-" + side, [nodes / "rocos_mock_hand", *group, "hands/" + side])
        resources = ["arms/left", "arms/right"] if args.independent else ["arms/pair"]
        resources += ["hands/left", "hands/right"]
        writers = []
        if args.coordinator:
            resources = []
            spawn("coordinator", [nodes / "rocos_coordinator", *group, "--sim"])
            watch = "watch-sides" if args.coordinator == "sides" else "watch"
            spawn("read-robot", [sys.executable, script, *group, args.seconds, watch])
            wait_for(lambda: "WATCHING" in (out / "read-robot/log").read_text())
            cmd = ([nodes / "rocos_robot_stream", *group, 15, args.seconds]
                   if args.coordinator == "cpp" else
                   [sys.executable, script, *group, args.seconds, args.coordinator])
            spawn("robot", cmd)
            writers.append("robot")
        for resource in resources:
            name = resource.replace("/", "-")
            client("read-" + name, resource, "watch", args.seconds + 2)
            if resource.startswith("hands/") and args.yaml_hands:
                client(name, resource, "yaml-sim")
            elif resource == "arms/pair" and args.expire_arm:
                client(name, resource, "expire", args.seconds / 2)
            elif resource.startswith("arms/") and args.split_rate:
                client(name, resource, "split")
            elif resource.startswith("arms/") and args.position_only:
                client(name, resource, "position")
            else:
                client(name, resource)
            writers.append(name)
        wait_for(lambda: all("READY" in (out / k / "log").read_text() for k in writers))
        if args.seconds >= 6 and args.coordinator not in ("dropout", "disconnect"):
            client("compete", "arms/pair" if args.independent else "arms/left", "busy", 1)
            done("compete", 5)
        print("Streaming", writers, "for", args.seconds, "s", flush=True)
        lost_hand = False
        isolated_stop = False
        with (out / "health.jsonl").open("w") as health:
            while any(procs[k].poll() is None for k in writers):
                assert all(
                    procs[k].poll() is None or (lost_hand and k == "mock-left")
                    for k in ["mock-left", "mock-right", "app", "simulator"]
                )
                assert killed or procs["arms"].poll() is None
                assert time.monotonic() - launched < args.seconds + 21
                status = call("pair", "robot/streaming/status")
                if args.coordinator:
                    assert procs["coordinator"].poll() is None
                    if args.coordinator == "disconnect" and not lost_hand and status.get("complete_seq", 0) >= 5:
                        procs["mock-left"].kill()
                        assert procs["mock-left"].wait(3) == -9
                        lost_hand = True
                if args.kill_arm_node and not killed and status.get("complete_seq", 0) >= 20:
                    procs["arms"].kill()
                    assert procs["arms"].wait(3) == -9
                    killed = True
                if (args.expire_arm or killed) and status["stopped"] and status["same_group"]:
                    isolated_stop |= all(procs["hands-" + s].poll() is None for s in sides)
                print(
                    json.dumps(
                        [
                            time.monotonic_ns(),
                            status["same_group"],
                            status["left"].get("applied"),
                            status["right"].get("applied"),
                        ]
                    ),
                    file=health,
                    flush=True,
                )
                time.sleep(0.25)
        for name in writers:
            if name == "arms-pair" and killed:
                assert procs[name].wait(4) == 1
                assert "normal=1" not in (out / name / "log").read_text()
            else:
                done(name, 4)
            done("read-" + name, 5)
        status = call("pair", "robot/streaming/status")
        (out / "terminal.json").write_text(json.dumps(status, indent=2))
        if args.coordinator in ("dropout", "disconnect"):
            assert lost_hand == (args.coordinator == "disconnect")
            # An explicit device stop can succeed even when the group task failed.
            assert status["stopped"] and status["same_group"]
            group_log = (out / "coordinator/log").read_text()
            assert "normal=0" in group_log
            if lost_hand:
                assert "stopped=11" in group_log
            else:
                assert "reason=input_timeout stopped=15" in group_log
        elif args.kill_arm_node:
            assert killed and isolated_stop and status["stopped"] and status["same_group"]
            assert not status["normal_stop_confirmed"]
            reasons = {status[s]["reason"] for s in sides}
            assert 3 in reasons and reasons <= {3, 5}, reasons
        elif args.expire_arm:
            assert isolated_stop and status["stopped"] and status["same_group"]
            assert "normal=0 reason=target_expired" in (out / "arms-pair/log").read_text()
        elif args.coordinator == "sides":
            assert not status["same_group"]
            assert (out / "coordinator/log").read_text().count("normal=1") == 2
        elif not args.independent:
            assert status["normal_stop_confirmed"] and status["last_pair_applied"]
        for side in sides:
            t = status[side]
            assert t["state"] == "STOPPED" and not t["active"] and not t["error"]
            assert t["applied"] and not t["trace_drops"]
            if not killed:
                assert t["applied"] == t["received"]
            switch(side, "disable")
        wait_for(lambda: all(call(s, "robot/streaming/status")["state"] == "IDLE" for s in sides))
    finally:
        for name, p in reversed(list(procs.items())):
            if p.poll() is None and name != "simulator":
                p.terminate()
            try:
                p.wait(
                    timeout=max(
                        10, scenario["duration_sec"] * 1.5 + 12 - (time.monotonic() - launched)
                    )
                    if name == "simulator"
                    else 10
                )
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        codes = {k: p.returncode for k, p in procs.items()}
        (out / "exit.json").write_text(json.dumps(codes, indent=2))
        assert not any(Path(f"/dev/shm/ecm_v2_{b}").exists() for b in buses)
    expected = {"arms": -9, "arms-pair": 1} if killed else {}
    if args.coordinator == "disconnect":
        expected["mock-left"] = -9
    assert all(x == expected.get(k, 0) for k, x in codes.items()), codes
    print("PASS", out)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--nodes", type=Path, default=ROOT / "build/devices/nodes")
    p.add_argument("--dualarm", type=Path, default=ROOT.parent / "rocos-app")
    p.add_argument("--app-prefix", type=Path, required=True)
    p.add_argument("--sim", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--seconds", type=int, default=10)
    p.add_argument("--coordinator", choices=("cpp", "python", "dropout", "disconnect", "sides"),
                   help="run RobotClient through the group coordinator with simulated hands")
    p.add_argument("--yaml-hands", action="store_true", help="simulate both configured CAN protocols")
    p.add_argument("--shoulder", action="store_true")
    p.add_argument("--independent", action="store_true")
    modes = p.add_mutually_exclusive_group()
    modes.add_argument(
        "--kill-arm-node", action="store_true", help="test App watchdog after node loss"
    )
    modes.add_argument(
        "--expire-arm", action="store_true", help="let the paired target expire halfway through"
    )
    modes.add_argument("--position-only", action="store_true", help="omit optional arm velocities")
    modes.add_argument(
        "--split-rate", action="store_true", help="independent arms swapping 20 and 100 Hz"
    )
    main(p.parse_args())
