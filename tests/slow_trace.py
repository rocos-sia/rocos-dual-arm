"""Verify a slow CSV consumer does not hold up simulated hand control."""
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]


def run(nodes, work):
    group = ["168", "fifo_" + uuid.uuid4().hex]
    fifo = work / "feedback.csv"
    os.mkfifo(fifo)
    fd = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)
    processes = []
    try:
        fcntl.fcntl(fd, fcntl.F_SETPIPE_SZ, 4096)
        server = subprocess.Popen(
            [nodes / "rocos_hand_node", *group, ROOT / "config/devices/l20_left.yaml", "--sim"],
            cwd=work,
        )
        processes.append(server)
        client = subprocess.Popen(
            [nodes / "rocos_device_client", *group, "hands/left", "4", "yaml-sim"],
            cwd=work, stdout=subprocess.PIPE, text=True,
        )
        processes.append(client)
        ready = client.stdout.readline()
        if not ready.startswith("READY "):
            raise RuntimeError(ready)
        # About 14 KiB will be logged before we read the first 4 KiB.
        time.sleep(2.8)
        data = bytearray()
        end = time.monotonic() + 7
        while time.monotonic() < end:
            try:
                chunk = os.read(fd, 4096)
                if not chunk and client.poll() is not None:
                    break
                data.extend(chunk)
            except BlockingIOError:
                pass
            time.sleep(.001)
        code = client.wait(2)
        result = client.stdout.read()
        print(result)
        if code or "normal=1" not in result or len(data) < 16000:
            raise RuntimeError("slow trace disrupted control")
        if f"samples={len(data.splitlines())} " not in result:
            raise RuntimeError("lost feedback rows")
    finally:
        os.close(fd)
        for p in reversed(processes):
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(3)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp:
        run(Path(sys.argv[1]).resolve(), Path(temp))
