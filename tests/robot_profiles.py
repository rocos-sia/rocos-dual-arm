"""Layout, telemetry, time limits and version isolation. Only simulated devices."""
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import time
import uuid
from contextlib import ExitStack

from rocos_robot import RobotClient, Phase

ROOT = Path(__file__).resolve().parents[1]
NODES = Path(sys.argv[1]).resolve()
DOMAIN = 174
config = (ROOT / "config/coordinator.yaml").read_text()
rh = (ROOT / "config/devices/rh56e2_right.yaml").read_text()
l20 = (ROOT / "config/devices/l20_left.yaml").read_text()


def wait(client, condition):
    until = time.monotonic() + 3
    while time.monotonic() < until:
        s = client.get_observation()
        if condition(s):
            return s
        time.sleep(.005)
    raise RuntimeError((s.phase, s.valid_mask, s.reason))


def reject(fn, why):
    try:
        fn()
    except RuntimeError as e:
        if why not in str(e):
            raise
        return
    raise AssertionError("expected rejection: " + why)


def exercise(left, right, checks, change=lambda x: x):
    ns = "layout_" + uuid.uuid4().hex
    with tempfile.TemporaryDirectory() as tmp, ExitStack() as stack:
        root = Path(tmp)
        (root / "devices").mkdir()
        lc = root / "devices/l20_left.yaml"
        rc = root / "devices/rh56e2_right.yaml"
        lc.write_text(left)
        rc.write_text(right)
        cfg = root / "coordinator.yaml"
        cfg.write_text(change(config))

        def start(name, *args):
            p = stack.enter_context(sp.Popen([NODES / name, str(DOMAIN), ns, *args]))
            stack.callback(p.terminate)
            return p

        lh = start("rocos_hand_node", lc, "--sim")
        start("rocos_hand_node", rc, "--sim")
        start("rocos_coordinator", "--sim", cfg)
        checks(RobotClient(DOMAIN, ns), lh)


def default(c, lh):
    s = wait(c, lambda s: s.phase == Phase.IDLE and s.valid_mask == 12 and s.tactile_mask == 4)
    assert s.hand_dof == [16, 6] and len(s.actual) == 36
    assert not s.velocity_mask and not s.torque_mask
    assert s.current_mask == s.force_mask == 8 and s.current[30:] == [-1,-2,-3,-4,-5,-6]
    assert s.force[30:] == list(range(20,26)) and s.tactile[:6] == [72,144,216,288,360,1344]
    assert s.reference == s.actual and s.auxiliary_ns[0] > 0
    a = c.acquire(12)
    c.send_action(a.reference)
    result = c.finish()
    s = wait(c, lambda s: s.phase == Phase.STOPPED and s.valid_mask == 12 and s.source_ns[2] > result.source_ns[2])
    assert s.applied == result.applied and s.normal
    lh.kill()
    lh.wait(3)
    s = wait(c, lambda s: s.valid_mask == 8)
    assert not s.tactile_mask and s.current_mask == 8


def swapped(c, _):
    s = wait(c, lambda s: s.tactile_mask == 8 and s.current_mask == 4)
    assert s.hand_dof == [6, 16] and s.left_model == "rh56e2_sim"
    assert s.actual[14:20] == [1000,1000,1000,999,320,985] and s.current[14]==-6
    assert s.channel_order[:6] == [5,4,3,2,1,0]
    assert s.actual[20] == 253
    q = c.acquire(12).reference
    q[14] -= 1
    q[20] -= 1
    c.send_action(left_hand=q[14:20], right_hand=q[20:])
    wait(c, lambda s: s.phase == Phase.RUNNING and s.actual == q)
    assert c.finish().normal


generic = """hands:
  left:
    driver: simulated_hand
    active_channels: 3
    maximum: 500
    channel_order: [2, 0, 1]
    requested_command_hz: 50
    requested_feedback_hz: 30
"""


def different(c, _):
    s = wait(c, lambda s: s.valid_mask == 12)
    assert s.hand_dof == [3, 6] and s.actual[14:17] == [2,0,1] and len(s.actual) == 23
    assert s.maximum == [500, 1000] and s.actual[17] == 985
    q = c.acquire(12).reference
    reject(lambda: c.send_action([0]*36), "target length")
    bad = q[:]
    bad[14] += 3
    reject(lambda: c.send_action(bad), "target jump")
    q[14] += 2
    c.send_action(left_hand=q[14:17], right_hand=q[17:])
    wait(c, lambda s: s.phase == Phase.RUNNING and s.actual == q)
    assert c.finish().normal
    t = time.monotonic()
    c.acquire(4)
    wait(c, lambda s: s.reason=="first_action_timeout" and s.phase==Phase.STOPPED)
    assert time.monotonic() - t < .48
    c.abort()


def mismatch(c, _):
    # Same model and width but different ordering would address the wrong joints.
    wait(c, lambda s: s.valid_mask == 8)
    reject(lambda: c.acquire(12), "unsupported simulation profile hands/left")
    q = c.acquire(8).reference
    c.send_action(q)
    assert c.finish().normal_mask == 8


def invalid():
    with tempfile.TemporaryDirectory() as tmp:
        cfg = Path(tmp) / "bad.yaml"
        base = config.replace("devices/", str(ROOT / "config/devices") + "/")
        for bad in (base + "tick_ms: 5\n", base.replace("tick_ms: 10", "tick_ms: 0"),
                    base.replace("input_timeout_ms: 150", "input_timeout_ms: 230"),
                    base.replace("0.03", ".nan"), base + "invalid: 10\n"):
            cfg.write_text(bad)
            result = sp.run([NODES / "rocos_coordinator", "180", "bad", "--sim", cfg],timeout=4)
            assert result.returncode == 1
        for order in ("2,0,2", "2,1", "0,1,99"):
            cfg.write_text(generic.replace("2, 0, 1", order))
            assert sp.run([NODES/"rocos_hand_node","180","bad",cfg,"--sim"],timeout=3).returncode==1
        for kv in ("read_aux: typo", "touch_type: invalid"):
            cfg.write_text(l20 + "    " + kv + "\n")
            assert sp.run([NODES/"rocos_hand_node","180","bad",cfg,"--sim"],timeout=3).returncode==1
        for addr in ("not-an-ip", "192.0.2.199"):
            env = dict(os.environ,ROCOS_DDS_IPV4=addr)
            assert sp.run([NODES/"rocos_coordinator","180","bad","--sim"],env=env,timeout=4).returncode==1


if __name__ == "__main__":
    invalid()
    exercise(l20, rh, default)
    exercise(rh.replace("right","left")+"    channel_order: [5,4,3,2,1,0]\n",
             l20.replace("left","right"), swapped)
    exercise(generic, rh, different, lambda text: text.replace("left_jump: 40", "left_jump: 2")
             .replace("first_action_ms: 500", "first_action_ms: 180"))
    with tempfile.TemporaryDirectory() as tmp:
        wrong = Path(tmp) / "wrong.yaml"
        wrong.write_text(generic.replace("2, 0, 1", "0, 1, 2"))
        exercise(generic, rh, mismatch, lambda text: text.replace("devices/l20_left.yaml", str(wrong)))
