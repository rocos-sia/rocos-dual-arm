"""左手 G20 的整手控制与设备信息。"""

from collections.abc import Sequence

from . import protocol, touch
from .commands import G20Commands
from .protocol import FrameProperty as Cmd


class G20Left(G20Commands):
    @staticmethod
    def show_fun_table() -> None:
        for command in Cmd:
            print(f"0x{command:02X}  {command.name}")

    def send_command(self, frame_property: int, data_list: Sequence[int] = ()) -> None:
        """按协议发送一帧。出厂命令需使用独立接口，查询请用对应的读取方法。"""
        command = Cmd(frame_property)
        if command in (Cmd.HOST_CMD_HAND_ERASE_POS_CALI, Cmd.HAND_COMM_ID_SET, Cmd.HAND_UID_SET):
            raise ValueError("请使用对应的出厂设置函数")
        if len(data_list) > 7:
            raise ValueError("经典 CAN 的指令载荷最多七字节")
        self._set(command, data_list, len(data_list))

    def get_finger_all_data(self, finger: str) -> list[int]:
        """读取 0x98～0x9C 的首帧原始载荷。"""
        return self._read(Cmd.THUMB_ALL_DATA + protocol.FINGERS.index(finger))

    def move(self, positions: Sequence[int]) -> None:
        """按 SDK 顺序下发 20 项位置。发送完成不代表已到位。"""
        self._write(protocol.position_frames(positions, zero_reserved=self._confirm_positions))

    def pose(self, name: str) -> None:
        if name not in protocol.POSES:
            raise ValueError(f"未知手势 {name!r}，可选 {', '.join(protocol.POSES)}")
        self.move(protocol.POSES[name])

    def set_speed(self, speed: Sequence[int]) -> None:
        """依次设置拇指至小指的速度。"""
        self._write(protocol.setting_frames(Cmd.THUMB_SPEED, speed))

    def set_torque(self, torque: Sequence[int]) -> None:
        """依次设置拇指至小指的最大扭矩。"""
        self._write(protocol.setting_frames(Cmd.THUMB_TORQUE, torque))

    def _read_joints(self, first_command: int) -> list[int]:
        with self._lock:
            rows = [self._read(first_command + index, 6) for index in range(5)]
        return protocol.decode_joints(rows)

    def get_state(self) -> list[int]:
        return self._read_joints(Cmd.THUMB_POS)

    def get_speed(self) -> list[int]:
        return self._read_joints(Cmd.THUMB_SPEED)

    def get_torque(self) -> list[int]:
        return self._read_joints(Cmd.THUMB_TORQUE)

    def get_fault(self) -> list[int]:
        return self._read_joints(Cmd.THUMB_FAULT)

    def get_temperature(self) -> list[int]:
        return self._read_joints(Cmd.THUMB_TEMPERATURE)

    def get_current(self) -> list[list[int]]:
        """按照原 G20 SDK 返回横滚、航向、指根 1～3、指尖六组原始值。"""
        with self._lock:
            return [self._read(Cmd.ROLL_TORQUE + i, 5) for i in range(6)]

    def get_group(self, group: str, field: str = "positions") -> list[int]:
        """查询某一类关节的五指数据。"""
        commands = {
            "positions": Cmd.ROLL_POS,
            "speed": Cmd.ROLL_SPEED,
            "torque": Cmd.ROLL_TORQUE,
            "fault": Cmd.ROLL_FAULT,
            "temperature": Cmd.ROLL_TEMPERATURE,
        }
        if field not in commands:
            raise ValueError(f"未知属性 {field!r}")
        return self._read(commands[field] + protocol.GROUPS.index(group), 5)

    def get_uid(self) -> list[int]:
        """按分包编号重排 UID，避免重复包或乱序包污染序列号。"""
        chunks = {}
        with self._lock:
            for data in self._responses(Cmd.HAND_UID_GET, min_length=2):
                index = data[0]
                if index > 3:
                    continue
                chunks[index] = data[1:]
                if len(chunks) == 4:
                    return list(b"".join(chunks[i] for i in range(4)))
        raise TimeoutError("UID 数据不完整")

    def get_serial_number(self) -> str:
        return bytes(self.get_uid()).rstrip(b"\x00").decode("ascii")

    def get_force(self) -> list[list[int]]:
        with self._lock:
            return [
                self.get_normal_force(), self.get_tangential_force(),
                self.get_tangential_force_dir(), self.get_approach_inc(),
            ]

    def get_touch_sensor_type(self) -> int:
        """优先查询 0xB0，旧固件超时则按原 SDK 的序列号标识识别。"""
        with self._lock:
            try:
                return self._read(Cmd.TOUCH_SENSOR_TYPE)[0]
            except TimeoutError:
                parts = self.get_serial_number().split("-")
                types = {"A": 1, "B": 2, "J": 3, "F": 4, "Z": -1}
                if len(parts) < 5 or parts[4] not in types:
                    raise
                return types[parts[4]]

    def read_touch(self, part: str, *, sensor: int | None = None) -> touch.TouchSample:
        """读取一个区域的完整矩阵和硬件合力，part 为手指英文名或 palm。"""
        command = Cmd.THUMB_TOUCH + touch.PARTS.index(part)
        with self._lock:
            if sensor is None:
                sensor = self.get_touch_sensor_type()
            payload = touch.touch_request(sensor, part)
            return touch.decode_touch(payload, self._responses(command, payload))

    def get_touch(self, *, include_palm: bool = True) -> dict[str, touch.TouchSample]:
        with self._lock:
            sensor = self.get_touch_sensor_type()
            parts = touch.PARTS if include_palm and sensor in touch.GEOMETRY else protocol.FINGERS
            return {part: self.read_touch(part, sensor=sensor) for part in parts}

    def get_matrix_touch(self) -> tuple[list[list[int]], ...]:
        samples = self.get_touch(include_palm=False)
        return tuple(sample.matrix for sample in samples.values())

    def move_radians(self, angles: Sequence[float]) -> None:
        self.move(protocol.from_radians(angles))

    def get_radians(self) -> list[float]:
        return protocol.to_radians(self.get_state())

    def finger_move(self, pose: Sequence[int]) -> None:
        self.move(pose)

    def set_joint_positions(self, joint_ranges: Sequence[int]) -> None:
        self.move(joint_ranges)

    @staticmethod
    def get_finger_order() -> list[str]:
        return list(protocol.JOINT_NAMES)

    @staticmethod
    def cmd_range_to_joint_range(cmd_list: Sequence[int]) -> list[list[int]]:
        return [list(frame[1:]) for frame in protocol.position_frames(cmd_list)]

    @staticmethod
    def joint_state_to_cmd_state(state: Sequence[Sequence[int]]) -> list[int]:
        return protocol.decode_joints(state)

    @staticmethod
    def range_to_arc_left(state: Sequence[int], hand_joint: str = "G20") -> list[float]:
        if hand_joint != "G20":
            raise ValueError("仅适用于 G20 左手")
        return protocol.to_radians(state)

    @staticmethod
    def arc_to_range_left(state: Sequence[float], hand_joint: str = "G20") -> list[int]:
        if hand_joint != "G20":
            raise ValueError("仅适用于 G20 左手")
        return protocol.from_radians(state)

    # SDK 同一功能的不同入口共享实现。
    get_embedded_version = get_version = G20Commands.get_software_version
    get_current_status = get_current_pub_status = get_state_for_pub = get_state
    get_joint_speed = get_speed
    set_joint_speed = set_speed
    clear_faults = G20Commands.clear_finger_faults
    get_touch_type = get_touch_sensor_type
    get_matrix_touch_v2 = get_matrix_touch
    build_matrix = staticmethod(touch.build_matrix)
    build_matrix_mass = staticmethod(touch.build_matrix_mass)
    close_can = close_can_interface = G20Commands.close

    def get_thumb_touch(self) -> touch.TouchSample:
        return self.read_touch("thumb")

    def get_thumb_matrix_touch(self) -> list[list[int]]:
        return self.get_thumb_touch().matrix

    def get_index_touch(self) -> touch.TouchSample:
        return self.read_touch("index")

    def get_index_matrix_touch(self) -> list[list[int]]:
        return self.get_index_touch().matrix

    def get_middle_touch(self) -> touch.TouchSample:
        return self.read_touch("middle")

    def get_middle_matrix_touch(self) -> list[list[int]]:
        return self.get_middle_touch().matrix

    def get_ring_touch(self) -> touch.TouchSample:
        return self.read_touch("ring")

    def get_ring_matrix_touch(self) -> list[list[int]]:
        return self.get_ring_touch().matrix

    def get_little_touch(self) -> touch.TouchSample:
        return self.read_touch("little")

    def get_little_matrix_touch(self) -> list[list[int]]:
        return self.get_little_touch().matrix

    def get_palm_touch(self) -> touch.TouchSample:
        return self.read_touch("palm")

    def get_palm_matrix_touch(self) -> list[list[int]]:
        return self.get_palm_touch().matrix
