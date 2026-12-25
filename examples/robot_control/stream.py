"""Standalone RobotClient example for the private four-device simulator."""
import math
import sys
import time

from rocos_robot import Phase, RobotAction, RobotClient


def move_hand(q, state, side, delta):
    offset = 14 + (state.hand_dof[0] if side else 0)
    index = offset + min(1 + side, state.hand_dof[side] - 1)
    q[index] = max(0, q[index] - round(delta))


def run(client, seconds, mode):
    if mode == "sides":
        for side, mask in enumerate((5, 10)):
            state = client.acquire(mask)
            print("READY generation", state.generation, "mask", mask, flush=True)
            begin = time.monotonic()
            while time.monotonic() - begin < seconds / 2:
                t = time.monotonic() - begin
                q = state.reference
                q[side * 7] += .01 * math.sin(t)
                move_hand(q, state, side, 4 * (1 - math.cos(t)))
                command = RobotAction(q, mask, dq=[.01 * math.cos(t)] * 14, velocity_mask=1 << side)
                client.send_action(command)
                time.sleep(.03)
            result = client.finish()
            if not result.normal or result.normal_mask != mask or result.stopped_mask != mask:
                raise RuntimeError("side stop unconfirmed")
            print("DONE side", side, result.dispatched, result.normal_mask, flush=True)
        return

    if mode in ("watch", "watch-sides"):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            idle = client.get_observation()
            if (idle.phase == Phase.IDLE and idle.valid_mask == 15 and idle.velocity_mask == 3
                    and idle.torque_mask == 3 and idle.tactile_mask == 4
                    and idle.current_mask == idle.force_mask == 8):
                break
            time.sleep(.01)
        else:
            raise RuntimeError(f"idle telemetry missing {idle.valid_mask} {idle.tactile_mask} {idle.current_mask}")
        print("WATCHING idle telemetry complete", flush=True)
        end = time.monotonic() + seconds + 5
        samples = 0
        observed = set()
        last = 0
        while time.monotonic() < end:
            state = client.get_observation()
            if state.phase in (Phase.STOPPED, Phase.FAULT):
                if mode == "watch-sides" and state.generation == 1 and state.normal:
                    time.sleep(.003)
                    continue
                if mode == "watch-sides" and observed != {5, 10}:
                    raise RuntimeError("did not observe both sessions")
                if not samples:
                    raise RuntimeError("no live observations")
                if state.normal:
                    deadline = time.monotonic() + 2
                    while time.monotonic() < deadline:
                        after = client.get_observation()
                        if (after.valid_mask == 15 and after.velocity_mask == after.torque_mask == 3
                                and all(a > b for a, b in zip(after.source_ns, state.source_ns))
                                and after.applied == state.applied):
                            break
                        time.sleep(.01)
                    else:
                        raise RuntimeError("missing post-stop telemetry")
                print("DONE observer", samples, state.phase, state.reason, state.stopped_mask)
                return
            if state.mask and state.valid_mask == state.mask and state.stamp_ns != last:
                if state.velocity_mask != state.mask & 3 or state.torque_mask != state.mask & 3:
                    raise RuntimeError("missing arm dynamics")
                observed.add(state.mask)
                if any(not stamp for i, stamp in enumerate(state.source_ns) if state.mask & (1 << i)):
                    raise RuntimeError("missing source time")
                last = state.stamp_ns
                samples += 1
            time.sleep(.003)
        raise RuntimeError("observer timeout")

    state = client.acquire()
    origin = state.reference
    print("READY generation", state.generation, flush=True)

    def target(t):
        q = origin[:]
        for i in range(14):
            q[i] += .012 * math.sin(t)
        move_hand(q, state, 0, 5 * (1 - math.cos(t)))
        move_hand(q, state, 1, 15 * (1 - math.cos(t)))
        return RobotAction(q, dq=[.012 * math.cos(t)] * 14, velocity_mask=3)

    begin = time.monotonic()
    receipt = client.send_action(target(0))
    if mode in ("dropout", "disconnect"):
        end = begin + seconds
        while time.monotonic() < end:
            s = client.get_observation()
            if s.phase in (Phase.STOPPED, Phase.FAULT):
                if s.normal or (mode == "dropout" and (s.stopped_mask != 15 or s.reason != "input_timeout")):
                    raise RuntimeError("incorrect group stop")
                if mode == "disconnect" and (s.phase != Phase.FAULT or s.stopped_mask != 11):
                    raise RuntimeError("failed to isolate missing left hand")
                if mode == "disconnect":
                    contender = RobotClient(int(sys.argv[1]), sys.argv[2])
                    try:
                        contender.acquire(8)
                    except RuntimeError as error:
                        if "CONTROL_BUSY" not in str(error):
                            raise
                    else:
                        contender.abort()
                        raise RuntimeError("fault allowed a new session")
                print("DONE", s.phase, s.reason, s.stopped_mask)
                return
            if mode == "disconnect" and s.phase in (Phase.READY, Phase.RUNNING):
                try:
                    client.send_action(target(time.monotonic() - begin))
                except RuntimeError:
                    # A rejected RPC may arrive just before the next state sample.
                    deadline = time.monotonic() + .15
                    while client.get_observation().phase not in (Phase.STOPPING, Phase.FAULT):
                        if time.monotonic() >= deadline:
                            raise
                        time.sleep(.002)
            time.sleep(.025)
        raise RuntimeError("group stop timeout")

    while time.monotonic() - begin < seconds / 2:
        time.sleep(.01 if receipt.seq % 2 else .045)
        receipt = client.send_action(target(time.monotonic() - begin))
    # Replace future rows every 200 ms. Keep the original 50 ms grid.
    grid = time.monotonic_ns() + 35_000_000
    step = 50_000_000
    row = 0
    while time.monotonic() - begin < seconds - .45:
        start = grid + row * step
        chunk = [target((start + i * step) * 1e-9 - begin) for i in range(8)]
        receipt = client.send_action_chunk(chunk, start_ns=start, dt=.05)
        row += 4
        time.sleep(max(0, (grid + row * step - 40_000_000 - time.monotonic_ns()) * 1e-9))
    result = client.finish()
    if not (result.normal and result.normal_mask == 15 and result.source_seq == receipt.seq
            and all(n == result.dispatched for n in result.applied)):
        raise RuntimeError("terminal action not confirmed on every device")
    print("DONE accepted", result.accepted, "dispatched", result.dispatched,
          "skipped", result.skipped, "normal", result.normal)


if __name__ == "__main__":
    run(RobotClient(int(sys.argv[1]), sys.argv[2]), float(sys.argv[3]), sys.argv[4])
