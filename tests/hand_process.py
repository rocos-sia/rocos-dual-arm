"""Two YAML-driven device processes, DDS SDK writer and independent observer. Never opens CAN."""
import argparse
import contextlib
import re
import subprocess
import tempfile
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LEFT = (ROOT / "config/devices/l20_left.yaml").read_text()
RIGHT = (ROOT / "config/devices/rh56e2_right.yaml").read_text()


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def audit(log, seconds, rates, writer):
    lines = [line for line in log.splitlines() if line.startswith("DONE ")]
    require(len(lines) == len(rates), log)
    for side, (command, feedback) in rates.items():
        line, = [s for s in lines if s.split()[1] == side]
        fields = {k: float(v) for k, v in re.findall(r"(\w+)=([0-9.]+)", line)}
        require(abs(fields["samples"] - feedback * seconds) <= max(4, feedback * seconds * .02), line)
        require(fields["max_age_ms"] < 150, line)
        if writer:
            require(fields["normal"] == 1 and fields["rejected"] == 0, line)
            require(fields["applied"] == fields["sent"] and fields["selected"] > 0, line)
            for key in ("sent", "ticks", "selected"):
                require(abs(fields[key] - command * seconds) <= max(4, command * seconds * .02), line)
        else:
            require(fields["sent"] == 0, line)
        print(line)


def test(nodes, root, soak):
    group = ["182", "hands_" + uuid.uuid4().hex]
    processes = {}
    exe = nodes / "rocos_hand_node"
    sdk = nodes / "rocos_hands"

    def launch(*args):
        path = root / f"{len(processes)}.log"
        with path.open("w") as output:
            p = subprocess.Popen(args, cwd=root, stdout=output, stderr=subprocess.STDOUT)
        processes[p] = path
        return p

    def output(p):
        return processes[p].read_text()

    def wait(p, success=True, timeout=10):
        code = p.wait(timeout)
        require((code == 0) == success, f"{p.args} returncode={code}\n{output(p)}")
        return output(p)

    def ready(p):
        end = time.monotonic() + 8
        while p.poll() is None and time.monotonic() < end:
            if "READY " in output(p):
                return
            time.sleep(.01)
        raise RuntimeError(output(p))

    def client(side, seconds, mode="sim"):
        return launch(sdk, *group, side, str(seconds), mode)

    def config(name, text):
        path = root / name
        path.write_text(text)
        return path

    try:
        if soak:
            rates = {"left": (50, 30), "right": (50, 30)}
            seconds = soak
        else:
            rates = {"left": (20, 37), "right": (80, 15)}
            seconds = 4
            for bad in [
                LEFT.replace("hz: 50", "hz: 0"),
                RIGHT.replace("speed: 1000", "speed: 1001"),
                LEFT.replace("confirm_positions: true", "confirm_positions: false"),
                RIGHT.replace("active_channels: 6", "active_channels: 16"),
                LEFT.replace("left:", "right:"),
                LEFT + "    can_id: 0x29\n",
                LEFT + RIGHT,
            ]:
                wait(launch(exe, *group, config("bad.yaml", bad), "--sim"), False)
        configs = {}
        servers = {}
        for side, text in [("left", LEFT), ("right", RIGHT)]:
            command, feedback = rates[side]
            text = text.replace("hz: 50", f"hz: {command}").replace("hz: 30", f"hz: {feedback}")
            configs[side] = config(side + ".yaml", text)
            servers[side] = launch(exe, *group, configs[side], "--sim")
        if not soak:
            audit(wait(client("both", 1, "watch")), 1, rates, False)
            old = launch(nodes / "rocos_device_client", *group, "hands/left", "1")
            require("mock hands only" in wait(old, False), "legacy trajectory not rejected")
        reader = client("both", seconds, "watch")
        writer = client("both", seconds)
        ready(writer)
        if not soak:
            busy = wait(client("left", 1), False)
            require("CONTROL_BUSY" in busy, busy)
        audit(wait(writer, timeout=seconds + 12), seconds, rates, True)
        audit(wait(reader), seconds, rates, False)
        if not soak:
            old = client("left", 15)
            ready(old)
            servers["left"].kill()
            servers["left"].wait(3)
            servers["left"] = launch(exe, *group, configs["left"], "--sim")
            wait(old, False, 4)
            for side in rates:
                audit(wait(client(side, 1)), 1, {side: rates[side]}, True)
    finally:
        for p in reversed(processes):
            if p.poll() is None:
                p.terminate()
                with contextlib.suppress(subprocess.TimeoutExpired):
                    p.wait(3)
                if p.poll() is None:
                    p.kill()
                    p.wait()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nodes", type=Path)
    parser.add_argument("--soak", type=int, help="duration in seconds using the deployed YAML rates")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.output:
        args.output.mkdir(parents=True, exist_ok=False)
        test(args.nodes.resolve(), args.output.resolve(), args.soak)
    else:
        with tempfile.TemporaryDirectory() as work:
            test(args.nodes.resolve(), Path(work), args.soak)
