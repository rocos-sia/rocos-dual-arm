"""Two isolated Linux network namespaces, veth only. No host network changes."""
import os
from pathlib import Path
import subprocess as sp
import sys
import time
import tempfile
import uuid
from contextlib import ExitStack

ROOT = Path(__file__).resolve().parents[1]
NODES = Path(sys.argv[1]).resolve()
NS = "lan_" + uuid.uuid4().hex
DOMAIN = 161


def test():
    if os.readlink("/proc/self/ns/net") == os.environ["ROCOS_OUTER_NETWORK"]:
        raise RuntimeError("isolated network required")
    with ExitStack() as stack:
        def launch(cmd, env=None):
            p = stack.enter_context(sp.Popen(cmd, env=env))
            stack.callback(p.terminate)
            return p

        # Fast DDS treats participants with the same machine-id as local.
        # Bind a unique synthetic ID only in the peer's private mount namespace.
        machine = stack.enter_context(tempfile.NamedTemporaryFile(mode="w"))
        machine.write(uuid.uuid4().hex+"\n")
        machine.flush()
        peer = launch(["unshare", "--net", "--mount", "--propagation", "private",
                       "sh", "-ec", 'mount --bind "$1" /etc/machine-id; exec sleep 60', "peer", machine.name])
        for _ in range(100):
            if os.readlink(f"/proc/{peer.pid}/ns/net") != os.readlink("/proc/self/ns/net"):
                break
            time.sleep(.01)
        else:
            raise RuntimeError("second namespace unavailable")
        remote = ["nsenter", "-t", str(peer.pid), "-n", "-m", "--"]

        for _ in range(100):
            if Path(f"/proc/{peer.pid}/root/etc/machine-id").read_text() == Path(machine.name).read_text():
                break
            time.sleep(.01)
        else:
            raise RuntimeError("isolated machine identity unavailable")

        def ip(prefix, *args):
            sp.run([*prefix, "/usr/sbin/ip", *args], check=True)

        ip([], "link", "add", "lab0", "type", "veth", "peer", "name", "lab1")
        ip([], "link", "set", "lab1", "netns", str(peer.pid))
        for i, prefix in enumerate(([], remote)):
            dev = "lab" + str(i)
            ip(prefix, "link", "set", "lo", "up")
            ip(prefix, "addr", "add", f"192.0.2.{i+1}/24", "dev", dev)
            ip(prefix, "link", "set", dev, "up")
            ip(prefix, "route", "add", "224.0.0.0/4", "dev", dev)
        os.environ.update(ROCOS_DDS_IPV4="192.0.2.1", ROCOS_DDS_CLOCK="unix")
        other = dict(os.environ, ROCOS_DDS_IPV4="192.0.2.2")
        from rocos_robot import RobotClient, Phase
        args = [str(DOMAIN), NS]
        launch([NODES / "rocos_coordinator", *args, "--sim"])
        launch([*remote, NODES / "rocos_hand_node", *args, ROOT / "config/devices/l20_left.yaml", "--sim"], other)
        client = RobotClient(DOMAIN, NS)
        for _ in range(60):
            if client.get_observation().valid_mask == 4: break
            time.sleep(.05)
        assert client.get_observation().valid_mask == 4
        s = client.acquire(4)
        assert abs(s.source_ns[2] - time.time_ns()) < 150_000_000
        client.send_action(s.reference, sampled_ns=time.monotonic_ns())
        assert client.finish().normal
        # A remote SDK writer also crosses the same link.
        cpp = launch([*remote, NODES / "rocos_robot_stream", *args, "4", "1"], other)
        assert cpp.wait(10) == 0
        s = client.acquire(4)
        client.send_action_chunk([s.reference] * 40)
        time.sleep(.2)
        assert client.get_observation().applied[2] > 0
        ip([], "link", "set", "lab0", "down")
        time.sleep(.35)
        assert not client.get_observation().valid_mask
        time.sleep(4)
        s = client.get_observation()
        assert s.phase == Phase.FAULT and not s.normal and s.stopped_mask == 0
        print("network failure handled", s.reason)


if __name__ == "__main__":
    if len(sys.argv) == 2:
        cmd = ["unshare", "-Urn"]
        if sp.run([*cmd, "true"]).returncode:
            sys.exit(77)
        os.environ["ROCOS_OUTER_NETWORK"] = os.readlink("/proc/self/ns/net")
        sys.exit(sp.call([*cmd, sys.executable, __file__, str(NODES), "isolated"]))
    test()
