"""Run inside a fresh Linux network namespace, using a virtual CAN device."""

import select
import socket
import struct
import subprocess
import sys
from pathlib import Path

FRAME = struct.Struct("=IB3x8s")
EXTENDED = 0x80000000
HAND_ID = 7
CHANNELS = ["thumb-rot", "thumb", "index", "middle", "ring", "pinky"]
ACTUAL_POSITION = [1556, 1554, 1552, 1550, 1548, 1546]


def register_id(address, *, write=False, hand_id=HAND_ID):
    return EXTENDED | (int(write) << 26) | (address << 14) | hand_id


def receive(bus):
    frame_id, length, payload = FRAME.unpack(bus.recv(FRAME.size))
    return frame_id, payload[:length]


def send(bus, frame_id, payload):
    bus.send(FRAME.pack(frame_id, len(payload), payload))


def word(value):
    return value.to_bytes(2, "little", signed=value < 0)


def start(binary, *args, hand=HAND_ID):
    return subprocess.Popen(
        [binary, "--interface", "vcan0", "--id", str(hand), *args],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )


def finish(process, status):
    output, error = process.communicate(timeout=3)
    assert process.returncode == status, (process.returncode, output, error)
    return output, error


def expect_idle(bus):
    assert not select.select([bus], [], [], 0.05)[0], "unexpected frame on the virtual bus"


def verify_writes(bus, binary):
    index = register_id(1492, write=True)
    with start(binary, "finger", "index", "800") as process:
        assert receive(bus) == (index, word(800))
        send(bus, index ^ 1, b"")    # Another device ACK
        send(bus, index, word(800))  # Write echo cannot confirm a command
        send(bus, index, b"")
        output, _ = finish(process, 0)
        assert "Confirmed 1 frame(s) (1 ACK, 0 register read-back)" in output

    for command, name, address, value in [("speed", "index", 1528, 250),
                                          ("force", "pinky", 1498, 300)]:
        with start(binary, command, name, str(value)) as process:
            frame_id = register_id(address, write=True)
            assert receive(bus) == (frame_id, word(value))
            send(bus, frame_id, b"")
            output, _ = finish(process, 0)
            assert "Confirmed 1 frame(s) (1 ACK" in output
        expect_idle(bus)

    with start(binary, "force", "3000") as process:
        for address in [1508, 1506, 1504, 1502, 1500, 1498]:
            frame_id = register_id(address, write=True)
            assert receive(bus) == (frame_id, word(3000))
            send(bus, frame_id, b"")
        output, _ = finish(process, 0)
        assert "Confirmed 6 frame(s) (6 ACK" in output

    with start(binary, "--queue-only", "finger", "index", "800") as process:
        assert receive(bus) == (index, word(800))
        output, _ = finish(process, 0)
        assert "Queued 1 frame(s)" in output
    expect_idle(bus)

    with start(binary, "finger", "index", "800") as process:
        assert receive(bus) == (index, word(800))
        send(bus, index, b"\x02")
        output, _ = finish(process, 0)
        assert "1 ACK, 0 register read-back" in output
    expect_idle(bus)

    index_readback = register_id(1492)
    with start(binary, "--timeout-ms", "60", "finger", "index", "800") as process:
        assert receive(bus) == (index, word(800))
        send(bus, index ^ 1, b"\x02")
        send(bus, index, b"\x01")
        send(bus, index, word(800))
        assert receive(bus) == (index_readback, b"\x02")
        send(bus, index_readback, word(800))
        output, _ = finish(process, 0)
        assert "0 ACK, 1 register read-back" in output

    with start(binary, "--timeout-ms", "40", "finger", "index", "800") as process:
        assert receive(bus) == (index, word(800))
        assert receive(bus) == (index_readback, b"\x02")  # The write is not retried.
        send(bus, index_readback, word(800))
        output, _ = finish(process, 0)
        assert "0 ACK, 1 register read-back" in output

    with start(binary, "--timeout-ms", "40", "finger", "index", "800") as process:
        assert receive(bus) == (index, word(800))
        assert receive(bus) == (index_readback, b"\x02")
        _, error = finish(process, 1)
        assert "device ACK and register read-back both timed out" in error
    expect_idle(bus)

    with start(binary, "--timeout-ms", "40", "position", "500", "875", "875", "875", "875",
               "875") as process:
        first = register_id(1496, write=True)
        assert receive(bus) == (first, word(500))
        send(bus, first, b"")
        assert receive(bus) == (register_id(1494, write=True), word(875))
        thumb = register_id(1494)
        assert receive(bus) == (thumb, b"\x02")
        send(bus, thumb, word(1000))
        _, error = finish(process, 1)
        assert "write failed at thumb after 1 frame(s) confirmed" in error, error
        assert "register read-back is 1000, expected 875" in error, error
    expect_idle(bus)


def verify_positions(bus, binary):
    positions = [500, 970, 620, 0, 526, 1000]
    with start(binary, "--timeout-ms", "200", "read") as process:
        for address, position in zip(ACTUAL_POSITION, positions):
            frame_id = register_id(address)
            assert receive(bus) == (frame_id, b"\x02")
            send(bus, frame_id ^ 1, b"\x64\x00")
            send(bus, frame_id, b"\x02")
            send(bus, frame_id, b"\xff\xff")
            send(bus, frame_id, word(position))
        output, _ = finish(process, 0)
        expected = [f"{channel}={value}" for channel, value in zip(CHANNELS, positions)]
        assert output.splitlines() == expected, output

    with start(binary, "--timeout-ms", "50", "read", "index") as process:
        assert receive(bus) == (register_id(1552), b"\x02")
        send(bus, register_id(1552, hand_id=6), word(800))
        output, error = finish(process, 1)
        assert not output and "no valid position reply from index within 50 ms" in error

    with start(binary, "--timeout-ms", "250", "--total-timeout-ms", "80", "read") as process:
        assert receive(bus) == (register_id(1556), b"\x02")
        send(bus, register_id(1556), word(865))
        assert receive(bus) == (register_id(1554), b"\x02")
        output, error = finish(process, 1)
        assert not output and "total timeout while reading position from thumb" in error


def verify_status(bus, binary, *, partial):
    with start(binary, "--timeout-ms", "60", "status") as process:
        for address in ACTUAL_POSITION:
            assert receive(bus) == (register_id(address), b"\x02")
            if not partial or address != 1552:
                send(bus, register_id(address), word(900))

        for address, values in [(1606, bytes(range(6))), (1612, b"\xff" * 6),
                                (1625, b"\xff" * 5 + b"\x00"),
                                (1618, bytes(range(22, 28)))]:
            assert receive(bus) == (register_id(address), b"\x06")
            send(bus, register_id(address), values)

        for base, value in [(1486, 0xffff), (1522, 1000), (1498, 500), (1582, -147), (1594, -4)]:
            for address in range(base + 10, base - 1, -2):
                assert receive(bus) == (register_id(address), b"\x02")
                send(bus, register_id(address), word(value))

        output, error = finish(process, int(partial))
        expected = "timeout" if partial else "900"
        assert f"position thumb-rot=900 thumb=900 index={expected}" in output, output
        assert "error thumb-rot=5 thumb=4 index=3 middle=2 ring=1 pinky=0" in output, output
        assert "device-status thumb-rot=unknown(255)" in output, output
        assert "mode thumb-rot=0 thumb=unknown(255)" in output, output
        assert "temperature-c thumb-rot=27 thumb=26" in output, output
        assert "target thumb-rot=0xFFFF" in output, output
        assert "force-raw thumb-rot=-147" in output and "current-raw thumb-rot=-4" in output, output
        assert ("status is partial" in error) == partial, error


def verify_concurrency(bus, binary):
    index = register_id(1552)
    with start(binary, "--timeout-ms", "600", "read", "index") as first:
        assert receive(bus) == (index, b"\x02")
        with start(binary, "--total-timeout-ms", "40", "finger", "index", "800") as blocked:
            _, error = finish(blocked, 1)
            assert "CAN hand is busy" in error
        expect_idle(bus)

        with start(binary, "read", "index", hand=6) as other_hand:
            other_index = register_id(1552, hand_id=6)
            assert receive(bus) == (other_index, b"\x02")
            send(bus, other_index, word(700))
            output, _ = finish(other_hand, 0)
            assert output == "index=700\n"

        with start(binary, "read", "index") as second:
            expect_idle(bus)
            send(bus, index, word(875))
            output, _ = finish(first, 0)
            assert output == "index=875\n"
            assert receive(bus) == (index, b"\x02")
            send(bus, index, word(800))
            output, _ = finish(second, 0)
            assert output == "index=800\n"


def verify_status_deadline(bus, binary):
    with start(binary, "--timeout-ms", "500", "--total-timeout-ms", "70", "status") as process:
        assert receive(bus) == (register_id(1556), b"\x02")
        send(bus, register_id(1556), word(865))
        assert receive(bus) == (register_id(1554), b"\x02")
        output, error = finish(process, 1)
        assert "position thumb-rot=865 thumb=deadline index=deadline" in output, output
        assert "error thumb-rot=deadline" in output
        assert "status is partial" in error
    expect_idle(bus)


def main():
    binary = str(Path(sys.argv[1]).resolve())
    subprocess.run(["ip", "link", "add", "vcan0", "type", "vcan"], check=True)
    subprocess.run(["ip", "link", "set", "vcan0", "up"], check=True)

    with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.bind(("vcan0",))
        bus.settimeout(1)
        verify_writes(bus, binary)
        verify_positions(bus, binary)
        verify_status(bus, binary, partial=False)
        verify_status(bus, binary, partial=True)
        verify_status_deadline(bus, binary)
        verify_concurrency(bus, binary)
    print("vcan verified ACKs, read-back, channel settings, partial status, deadlines, and device locking.")


if __name__ == "__main__":
    main()
