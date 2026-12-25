"""G20 单帧命令。单指数据为六字节，跨指的同类关节数据为五字节。"""

from collections.abc import Sequence

from .protocol import FrameProperty as Cmd, validate
from .transport import CanDevice


class G20Commands(CanDevice):
    def _set(self, command: Cmd, values: Sequence[int], count: int) -> None:
        self._write([bytes([command]) + validate(values, count)])

    def set_finger_speed(self, speed_values: Sequence[int]) -> None:
        self._set(Cmd.FINGER_SPEED, speed_values, 5)

    def set_finger_torque(self, torque_values: Sequence[int]) -> None:
        self._set(Cmd.FINGER_TORQUE, torque_values, 5)

    def clear_finger_faults(self, finger_mask: Sequence[int] = (1, 1, 1, 1, 1)) -> None:
        if any(value not in (0, 1) for value in finger_mask):
            raise ValueError("故障清除掩码仅允许 0 或 1")
        self._set(Cmd.FINGER_FAULT, finger_mask, 5)

    def get_finger_temperature(self) -> list[int]:
        return self._read(Cmd.FINGER_TEMPERATURE, 5)

    def get_normal_force(self) -> list[int]:
        return self._read(Cmd.HAND_NORMAL_FORCE, 5)

    def get_tangential_force(self) -> list[int]:
        return self._read(Cmd.HAND_TANGENTIAL_FORCE, 5)

    def get_tangential_force_dir(self) -> list[int]:
        return self._read(Cmd.HAND_TANGENTIAL_FORCE_DIR, 5)

    def get_approach_inc(self) -> list[int]:
        return self._read(Cmd.HAND_APPROACH_INC, 5)

    def get_hardware_version(self) -> list[int]:
        return self._read(Cmd.HAND_HARDWARE_VERSION_GET)

    def get_software_version(self) -> list[int]:
        return self._read(Cmd.HAND_SOFTWARE_VERSION_GET)

    def get_comm_id(self) -> list[int]:
        return self._read(Cmd.HAND_COMM_ID_GET)

    def get_struct_version(self) -> list[int]:
        return self._read(Cmd.HAND_STRUCT_VERSION_GET)

    def _factory_write(self, command: Cmd, payload: bytes, confirm: bool) -> None:
        if confirm is not True:
            raise PermissionError("该操作会改写设备配置，需要显式传入 confirm=True")
        self._write([bytes([command]) + payload])

    def erase_position_calibration(self, *, confirm: bool = False) -> None:
        """擦除位置校准值，操作不可撤销。"""
        self._factory_write(Cmd.HOST_CMD_HAND_ERASE_POS_CALI, b"", confirm)

    def set_comm_id(self, new_id: int, *, confirm: bool = False) -> None:
        """发送改址命令后关闭当前连接。用新 ID 重新连接并核实。"""
        with self._lock:
            self._factory_write(Cmd.HAND_COMM_ID_SET, validate([new_id], 1), confirm)
            self.close()

    def set_uid(self, uid_data: Sequence[int], *, confirm: bool = False) -> None:
        """写入一帧出厂 UID 数据。"""
        if not 1 <= len(uid_data) <= 7:
            raise ValueError("一帧 UID 载荷需要 1～7 字节")
        self._factory_write(Cmd.HAND_UID_SET, validate(uid_data, len(uid_data)), confirm)

    def set_roll_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.ROLL_POS, joint_ranges, 5)

    def set_yaw_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.YAW_POS, joint_ranges, 5)

    def set_root1_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.ROOT1_POS, joint_ranges, 5)

    def set_root2_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.ROOT2_POS, joint_ranges, 5)

    def set_root3_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.ROOT3_POS, joint_ranges, 5)

    def set_tip_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.TIP_POS, joint_ranges, 5)

    def set_thumb_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.THUMB_POS, joint_ranges, 6)

    def get_thumb_positions(self) -> list[int]:
        return self._read(Cmd.THUMB_POS, 6)

    def set_thumb_speed(self, speed_values: Sequence[int]) -> None:
        self._set(Cmd.THUMB_SPEED, speed_values, 6)

    def get_thumb_speed(self) -> list[int]:
        return self._read(Cmd.THUMB_SPEED, 6)

    def set_thumb_torque(self, torque_values: Sequence[int]) -> None:
        self._set(Cmd.THUMB_TORQUE, torque_values, 6)

    def get_thumb_torque(self) -> list[int]:
        return self._read(Cmd.THUMB_TORQUE, 6)

    def get_thumb_fault(self) -> list[int]:
        return self._read(Cmd.THUMB_FAULT, 6)

    def get_thumb_temperature(self) -> list[int]:
        return self._read(Cmd.THUMB_TEMPERATURE, 6)

    def set_index_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.INDEX_POS, joint_ranges, 6)

    def get_index_positions(self) -> list[int]:
        return self._read(Cmd.INDEX_POS, 6)

    def set_index_speed(self, speed_values: Sequence[int]) -> None:
        self._set(Cmd.INDEX_SPEED, speed_values, 6)

    def get_index_speed(self) -> list[int]:
        return self._read(Cmd.INDEX_SPEED, 6)

    def set_index_torque(self, torque_values: Sequence[int]) -> None:
        self._set(Cmd.INDEX_TORQUE, torque_values, 6)

    def get_index_torque(self) -> list[int]:
        return self._read(Cmd.INDEX_TORQUE, 6)

    def get_index_fault(self) -> list[int]:
        return self._read(Cmd.INDEX_FAULT, 6)

    def get_index_temperature(self) -> list[int]:
        return self._read(Cmd.INDEX_TEMPERATURE, 6)

    def set_middle_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.MIDDLE_POS, joint_ranges, 6)

    def get_middle_positions(self) -> list[int]:
        return self._read(Cmd.MIDDLE_POS, 6)

    def set_middle_speed(self, speed_values: Sequence[int]) -> None:
        self._set(Cmd.MIDDLE_SPEED, speed_values, 6)

    def get_middle_speed(self) -> list[int]:
        return self._read(Cmd.MIDDLE_SPEED, 6)

    def set_middle_torque(self, torque_values: Sequence[int]) -> None:
        self._set(Cmd.MIDDLE_TORQUE, torque_values, 6)

    def get_middle_torque(self) -> list[int]:
        return self._read(Cmd.MIDDLE_TORQUE, 6)

    def get_middle_fault(self) -> list[int]:
        return self._read(Cmd.MIDDLE_FAULT, 6)

    def get_middle_temperature(self) -> list[int]:
        return self._read(Cmd.MIDDLE_TEMPERATURE, 6)

    def set_ring_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.RING_POS, joint_ranges, 6)

    def get_ring_positions(self) -> list[int]:
        return self._read(Cmd.RING_POS, 6)

    def set_ring_speed(self, speed_values: Sequence[int]) -> None:
        self._set(Cmd.RING_SPEED, speed_values, 6)

    def get_ring_speed(self) -> list[int]:
        return self._read(Cmd.RING_SPEED, 6)

    def set_ring_torque(self, torque_values: Sequence[int]) -> None:
        self._set(Cmd.RING_TORQUE, torque_values, 6)

    def get_ring_torque(self) -> list[int]:
        return self._read(Cmd.RING_TORQUE, 6)

    def get_ring_fault(self) -> list[int]:
        return self._read(Cmd.RING_FAULT, 6)

    def get_ring_temperature(self) -> list[int]:
        return self._read(Cmd.RING_TEMPERATURE, 6)

    def set_little_positions(self, joint_ranges: Sequence[int]) -> None:
        self._set(Cmd.LITTLE_POS, joint_ranges, 6)

    def get_little_positions(self) -> list[int]:
        return self._read(Cmd.LITTLE_POS, 6)

    def set_little_speed(self, speed_values: Sequence[int]) -> None:
        self._set(Cmd.LITTLE_SPEED, speed_values, 6)

    def get_little_speed(self) -> list[int]:
        return self._read(Cmd.LITTLE_SPEED, 6)

    def set_little_torque(self, torque_values: Sequence[int]) -> None:
        self._set(Cmd.LITTLE_TORQUE, torque_values, 6)

    def get_little_torque(self) -> list[int]:
        return self._read(Cmd.LITTLE_TORQUE, 6)

    def get_little_fault(self) -> list[int]:
        return self._read(Cmd.LITTLE_FAULT, 6)

    def get_little_temperature(self) -> list[int]:
        return self._read(Cmd.LITTLE_TEMPERATURE, 6)
