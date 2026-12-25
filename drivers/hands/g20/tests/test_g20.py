"""不连接硬件。用 python-can 虚拟总线验证帧、收发和错误处理。"""

import unittest
from unittest.mock import patch
from uuid import uuid4

import can

from g20_left import G20Left, POSES, PositionWriteError, from_radians, to_radians
from g20_left.touch import decode_touch, touch_request


class TestG20(unittest.TestCase):
    def setUp(self):
        channel = str(uuid4())
        self.bus = can.Bus(interface="virtual", channel=channel, ignore_config=True)
        self.peer = can.Bus(interface="virtual", channel=channel, ignore_config=True)
        self.addCleanup(self.bus.shutdown)
        self.addCleanup(self.peer.shutdown)
        self.hand = G20Left(bus=self.bus, timeout=0.03)
        self.addCleanup(self.hand.close)

    def reply(self, data, can_id=0x28, extended=False):
        self.peer.send(can.Message(arbitration_id=can_id, data=data, is_extended_id=extended))

    def answer_with(self, callback):
        send = self.bus.send

        def exchange(message, timeout):
            send(message, timeout)
            request = self.peer.recv(0)
            self.assertEqual(request.arbitration_id, 0x28)
            self.assertFalse(request.is_extended_id)
            callback(bytes(request.data))

        mock = patch.object(self.bus, "send", side_effect=exchange)
        mock.start()
        self.addCleanup(mock.stop)

    def test_motion_and_invalid_input(self):
        self.assertIsNone(self.peer.recv(0))
        for invalid in ([1] * 19, [1] * 19 + [256], [True] * 20, [0.5] * 20):
            with self.assertRaises(ValueError):
                self.hand.move(invalid)
        self.assertIsNone(self.peer.recv(0))
        self.hand.move(range(20))
        for payload in ("410A05000B0C0F", "42060B010D0E10", "43070C020D0E11",
                        "44080D030E0F12", "45090E040F1013"):
            msg = self.peer.recv(0)
            self.assertEqual(msg.arbitration_id, 0x28)
            self.assertFalse(msg.is_extended_id or msg.is_fd)
            self.assertEqual(msg.data, bytes.fromhex(payload))
        self.assertIsNone(self.peer.recv(0))

    def confirmed_hand(self):
        return G20Left(bus=self.bus, timeout=0.015, confirm_positions=True)

    def test_confirmed_move_and_read(self):
        requests = []
        def respond(request):
            requests.append(request)
            # Position replies may describe the old pose.
            self.reply([request[0], 4, 3, 2, 0, 0, 1])

        self.answer_with(respond)
        with self.confirmed_hand() as hand, patch("g20_left.transport.time.sleep") as sleep:
            hand.move(range(20))
            self.assertEqual([r.hex() for r in requests], [
                "410a050000000f", "42060001000010", "43070002000011",
                "44080003000012", "45090004000013",
            ])
            self.assertEqual(hand.get_state()[:5], [2] * 5)
            self.assertEqual(requests[5:], [bytes([i]) for i in range(0x41, 0x46)])
            sleep.assert_not_called()

    def test_confirmed_partial_timeout(self):
        commands = []
        def respond(request):
            commands.append(request[0])
            if request[0] != 0x43:
                self.reply(request)

        self.answer_with(respond)
        with self.confirmed_hand() as hand, self.assertRaises(PositionWriteError) as raised:
            hand.move(range(20))
        e = raised.exception
        self.assertEqual((e.command, e.submitted, e.confirmed, e.total), (0x43, 3, 2, 5))
        self.assertIsInstance(e.__cause__, TimeoutError)
        self.assertEqual(commands, [0x41, 0x42, 0x43])

    def test_confirmed_ignores_unrelated_frames(self):
        self.reply([0x41] + [0] * 6)
        def noise(request):
            self.reply(request, can_id=0x27)
            self.reply(request, extended=True)
            self.reply([0x42] + [0] * 6)
            self.reply(request[:-1])
            self.reply(request + b"\x00")
            self.peer.send(can.Message(arbitration_id=0x28, data=request, is_fd=True,
                                       is_extended_id=False))

        self.answer_with(noise)
        with self.confirmed_hand() as hand, self.assertRaises(PositionWriteError) as raised:
            hand.set_thumb_positions([0] * 6)
        self.assertEqual((raised.exception.submitted, raised.exception.confirmed), (1, 0))

    def test_confirmed_send_failure(self):
        with self.confirmed_hand() as hand, patch.object(
            self.bus, "send", side_effect=can.CanOperationError()
        ), self.assertRaises(PositionWriteError) as raised:
            hand.set_thumb_positions([0] * 6)
        self.assertEqual((raised.exception.submitted, raised.exception.confirmed), (0, 0))

    def test_confirmed_mode_keeps_speed_pacing_and_range(self):
        with self.confirmed_hand() as hand, patch("g20_left.transport.time.sleep") as sleep:
            with self.assertRaises(ValueError):
                hand.set_thumb_speed([800] * 6)
            self.assertIsNone(self.peer.recv(0))
            hand.set_thumb_speed([204] * 6)
            self.assertEqual(bytes(self.peer.recv(0).data), bytes([0x49] + [204] * 6))
            sleep.assert_called_once_with(0.003)

    def test_settings(self):
        for method, first in ((self.hand.set_speed, 0x49), (self.hand.set_torque, 0x51)):
            method([51, 52, 53, 54, 55])
            for i in range(5):
                self.assertEqual(self.peer.recv(0).data, bytes([first + i] + [51 + i] * 6))
        self.hand.set_index_positions([1, 2, 3, 4, 5, 6])
        self.assertEqual(self.peer.recv(0).data, bytes([0x42, 1, 2, 3, 4, 5, 6]))
        self.hand.set_tip_positions(range(5))
        self.assertEqual(self.peer.recv(0).data, bytes([6, 0, 1, 2, 3, 4]))
        self.hand.clear_faults([0, 1, 0, 1, 0])
        self.assertEqual(self.peer.recv(0).data, bytes([0x83, 0, 1, 0, 1, 0]))

    def test_read_filters_stale_wrong_and_short_frames(self):
        self.reply([0x41] + [99] * 6)

        def respond(request):
            command, = request
            self.reply([command] + [99] * 6, can_id=0x27)
            self.reply([command] + [99] * 6, extended=True)
            self.reply([command + 1] + [99] * 6)
            self.reply([command, 99])
            self.reply([command] + [command - 0x41 + 10 * i for i in range(6)])

        self.answer_with(respond)
        self.assertEqual(self.hand.get_state(), [
            20, 21, 22, 23, 24, 10, 1, 2, 3, 4, 0, 0, 0, 0, 0, 50, 51, 52, 53, 54,
        ])

    def test_timeout_and_close(self):
        with self.assertRaisesRegex(TimeoutError, "0xC2"):
            self.hand.get_version()
        self.hand.close()
        with self.assertRaises(RuntimeError):
            self.hand.get_version()

    def test_partial_send_stops(self):
        with patch.object(self.bus, "send", side_effect=[None, None, can.CanOperationError()]) as send:
            with self.assertRaisesRegex(can.CanOperationError, "2/5"):
                self.hand.pose("open")
            self.assertEqual(send.call_count, 3)

    def test_factory_guard(self):
        with self.assertRaises(PermissionError):
            self.hand.erase_position_calibration()
        with self.assertRaises(PermissionError):
            self.hand.set_comm_id(0x22)
        with self.assertRaises(PermissionError):
            self.hand.set_uid([0])
        with self.assertRaises(ValueError):
            self.hand.send_command(0xCD, [])
        self.assertIsNone(self.peer.recv(0))

    def test_uid_out_of_order(self):
        def respond(request):
            self.assertEqual(request, b"\xc0")
            for i in (2, 1, 1, 0, 3):
                self.reply([0xC0, i] + [65 + i] * 6)

        self.answer_with(respond)
        self.assertEqual(self.hand.get_serial_number(), "AAAAAABBBBBBCCCCCCDDDDDD")

    def test_matrix_and_force(self):
        def respond(request):
            if request == b"\xb0":
                self.reply([0xB0, 7])
                return
            self.assertEqual(request, bytes([0xB6, 14, 16, 1]))
            for start in range(0, 224, 5):
                self.reply([0xB6, *divmod(start, 16), *range(start, min(start + 5, 224))])
            self.reply([0xB6, 255, 0x34, 0x12])

        self.answer_with(respond)
        sample = self.hand.get_palm_touch()
        self.assertEqual(sample.to_bytes(), bytes(range(224)))
        self.assertEqual(sample.mass, [0x1234])
        self.assertEqual(sample.total, sum(range(224)))

    def test_matrix_geometry_and_missing_frame(self):
        for sensor, part, rows, cols in (
            (5, "thumb", 23, 9), (5, "palm", 28, 20), (7, "index", 12, 6),
        ):
            request = touch_request(sensor, part)
            self.assertEqual(request, bytes([rows, cols, 1]))
            frames = [bytes([*divmod(i, cols)] + [11] * min(5, rows * cols - i))
                      for i in range(0, rows * cols, 5)]
            frames.append(bytes([255, 1, 0, 2, 0, 3, 0]))
            sample = decode_touch(request, frames)
            self.assertEqual(sample.mass, [1, 2, 3])
            self.assertEqual(sample.matrix, [[11] * cols] * rows)
            with self.assertRaises(TimeoutError):
                decode_touch(request, frames[1:])
        for sensor, rows, cols in ((2, 12, 6), (4, 10, 4)):
            frames = [bytes([i << 4] + [i] * cols) for i in range(rows)]
            sample = decode_touch(touch_request(sensor, "thumb"), frames)
            self.assertEqual(sample.matrix, [[i] * cols for i in range(rows)])

    def test_all_presets_and_angles(self):
        for pose in POSES.values():
            result = from_radians(to_radians(pose))
            self.assertEqual(result, [*pose[:11], 0, 0, 0, 0, *pose[15:]])
