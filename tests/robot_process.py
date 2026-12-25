"""Robot v2 cross-language process test. Uses isolated DDS and simulated hands only."""
import subprocess
import sys
import time
import uuid
from contextlib import ExitStack
from pathlib import Path

from rocos_robot import LEFT_HAND, RIGHT_HAND, Phase, RobotAction, RobotClient

ROOT = Path(__file__).resolve().parents[1]
NODES = Path(sys.argv[1]).resolve()
DOMAIN, NS = 173, "robot_" + uuid.uuid4().hex
BOTH = LEFT_HAND | RIGHT_HAND


def launch(stack, exe, *args):
    process = subprocess.Popen([NODES / exe, str(DOMAIN), NS, *args])
    stack.callback(stop, process)
    return process


def stop(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def expect_error(fn, text):
    try:
        fn()
    except (RuntimeError, ValueError) as exc:
        if text not in str(exc):
            raise
        return
    raise AssertionError("accepted invalid request: " + text)


def observe(reader, check, timeout=4):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        s = reader.get_observation()
        if check(s):
            return s
        time.sleep(.005)
    raise AssertionError((s.generation, s.phase, s.reason, s.applied))


def main():
    if not __debug__:
        raise RuntimeError("tests require assertions")
    with ExitStack() as stack:
        for name in ("l20_left.yaml", "rh56e2_right.yaml"):
            launch(stack, "rocos_hand_node", ROOT / "config/devices" / name, "--sim")
        launch(stack, "rocos_coordinator", "--sim")
        reader = RobotClient(DOMAIN, NS)
        writer = RobotClient(DOMAIN, NS)
        cpp = launch(stack, "rocos_robot_stream", str(BOTH), "1.2")
        observe(reader, lambda s: s.valid_mask == BOTH and s.phase == Phase.RUNNING)
        expect_error(lambda: writer.acquire(BOTH), "CONTROL_BUSY")
        assert cpp.wait(8) == 0
        s = observe(reader, lambda s: s.normal)
        assert s.normal_mask == s.stopped_mask == BOTH and s.applied[2:] == [s.dispatched] * 2

        state = writer.acquire(BOTH)
        q = state.reference
        assert writer.send_action(left_hand=q[14:30], right_hand=q[30:]).seq == 1
        receipt = writer.send_action_chunk([q] * 12)
        assert receipt.seq == 2
        expect_error(lambda: writer.send_action(left_hand=q[14:30]), "acquired resources")
        expect_error(lambda: writer.send_action(RobotAction(q, LEFT_HAND)), "resource mask")
        expect_error(lambda: writer.send_action(q, sampled_ns=time.monotonic_ns()-200_000_000), "stale")
        expect_error(lambda: writer.send_action_chunk([q], dt=.003), "step")
        bad = q[:]
        bad[14] = float("nan")
        expect_error(lambda: writer.send_action(bad), "nonfinite")
        assert writer.send_action_chunk([q] * 3, append=True).seq == 3
        receipt = writer.send_action_chunk([q] * 5, start_ns=time.monotonic_ns()+60_000_000)
        assert receipt.seq == 4 and receipt.skipped > 0
        result = writer.finish()
        assert result.normal and result.source_seq == 4 and result.source_row == 4
        assert result.applied[2:] == [result.dispatched] * 2

        # An unselected device remains available to an independent SDK writer.
        state = writer.acquire(LEFT_HAND)
        writer.send_action_chunk([state.reference] * 50)
        independent = launch(stack, "rocos_hands", "right", "1", "sim")
        assert independent.wait(6) == 0
        result = writer.abort()
        assert not result.normal and result.stopped_mask == LEFT_HAND and result.reason == "abort"

        for reason in ("first_action_timeout", "input_timeout"):
            state = writer.acquire(RIGHT_HAND)
            if reason == "input_timeout":
                writer.send_action(right_hand=state.reference[30:])
            s = observe(reader, lambda s: s.generation == state.generation and s.phase == Phase.STOPPED)
            assert s.reason == reason and not s.normal and s.stopped_mask == RIGHT_HAND
            writer.abort()

        # A crashed owner must not leave a 3.2-second plan executing to the end.
        child = subprocess.Popen([sys.executable, "-c", """
import sys, time
from rocos_robot import RobotClient
robot = RobotClient(int(sys.argv[1]), sys.argv[2])
q = robot.acquire(12).reference
robot.send_action_chunk([q] * 64)
time.sleep(10)
""", str(DOMAIN), NS])
        stack.callback(stop, child)
        active = observe(reader, lambda s: s.phase == Phase.RUNNING and s.pending > 50)
        child.kill()
        child.wait(3)
        s = observe(reader, lambda s: s.generation == active.generation and s.phase == Phase.STOPPED)
        assert s.reason == "client_lease_expired" and s.stopped_mask == BOTH and s.dispatched < 40
        with writer.control(BOTH):
            writer.send_action(writer.get_observation().reference)
        assert writer.get_observation().normal


if __name__ == "__main__":
    main()
