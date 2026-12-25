"""Loopback DDS process regression, without CAN, arm controllers or external services."""

import contextlib
import re
import subprocess
import sys
import tempfile
import time
import uuid
from pathlib import Path


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def run(root):
    hand, client = (str(Path(x).resolve()) for x in sys.argv[1:])
    args = ["186", "hands_" + uuid.uuid4().hex]
    left, right = "hands/left", "hands/right"
    workers = []
    logs = []

    def spawn(exe, *cmd):
        folder = root / str(len(workers))
        folder.mkdir()
        log = folder / "output.log"
        with log.open("w") as f:
            p = subprocess.Popen(
                [exe, *args, *cmd], cwd=folder, text=True, stdout=f, stderr=subprocess.STDOUT
            )
        workers.append(p)
        logs.append(log)
        return p

    def output(p):
        return logs[workers.index(p)].read_text()

    def ready(p):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and p.poll() is None:
            if "READY " in output(p):
                return
            time.sleep(0.01)
        raise RuntimeError(output(p))

    def finish(p, marker):
        check(p.wait(15) == 0 and marker in output(p), output(p))
        print(output(p).strip())

    def kill(p):
        p.kill()
        p.wait(5)

    try:
        server = spawn(hand, left)
        spawn(hand, right)
        writer = spawn(client, left, "3")
        other = spawn(client, right, "3")
        ready(writer)
        reader = spawn(client, left, "2", "watch")
        finish(spawn(client, left, "1", "busy"), "BUSY_OK")
        finish(reader, "READ samples=")
        for p in [writer, other]:
            finish(p, "normal=1")
            fields = {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", output(p))}
            check(
                285 <= fields["ticks"] <= 310 and fields["applied"] == fields["sent"],
                "mock control frequency or completion outside envelope",
            )
        finish(spawn(client, right, ".35", "expire"), "reason=target_expired")
        # Simulate an abandoned writer. No in-process teardown or explicit stop.
        abandoned = spawn(client, left, "30")
        ready(abandoned)
        time.sleep(0.1)
        kill(abandoned)
        time.sleep(1.2)
        finish(spawn(client, left, ".4"), "normal=1")
        # Kill a node with a live writer. The old writer must not continue after restart.
        old = spawn(client, left, "30")
        ready(old)
        kill(server)
        spawn(hand, left, "6")
        check(old.wait(5) != 0, "old writer silently recovered")
        time.sleep(2.4)
        finish(spawn(client, left, "1", "partial"), "normal=0 reason=device_error")
        finish(spawn(client, right, ".4"), "normal=1")
    finally:
        for p in reversed(workers):
            if p.poll() is None:
                p.terminate()
                with contextlib.suppress(subprocess.TimeoutExpired):
                    p.wait(4)
                if p.poll() is None:
                    kill(p)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        run(Path(tmp))
