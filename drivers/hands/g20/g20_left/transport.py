"""同步控制一只 G20 左手。每个实例独占一个 CAN 接收队列。"""

import math
import threading
import time
from collections.abc import Iterator

import can

from . import protocol


class PositionWriteError(can.CanOperationError):
    """一组分指位置帧中途失败。已提交但未确认的帧可能已经执行。"""

    def __init__(self, command: int, submitted: int, confirmed: int, total: int):
        self.command = command
        self.submitted = submitted
        self.confirmed = confirmed
        self.total = total
        super().__init__(
            f"0x{command:02X} 位置写入未确认，已提交 {submitted}/{total} 帧，"
            f"已确认 {confirmed}/{total} 帧。请先核对设备状态。"
        )


class CanDevice:
    def __init__(
        self,
        channel: str = "can0",
        *,
        timeout: float = 0.1,
        bus: can.BusABC | None = None,
        can_id: int = protocol.CAN_ID,
        confirm_positions: bool = False,
    ):
        """传入 bus 时由调用方关闭。timeout 是每次发送或等待一组回复的超时秒数。"""
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout 必须为正的有限数值")
        if not isinstance(confirm_positions, bool):
            raise TypeError("confirm_positions 必须是布尔值")
        self._confirm_positions = confirm_positions
        self._can_id = protocol.validate([can_id], 1)[0]
        self._timeout = timeout
        self._lock = threading.RLock()
        self._closed = False
        self._owns_bus = bus is None
        if bus is None:
            bus = can.Bus(
                interface="socketcan",
                channel=channel,
                ignore_config=True,
                can_filters=[{"can_id": self._can_id, "can_mask": 0x7FF, "extended": False}],
            )
        self._bus = bus

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            if self._owns_bus:
                self._bus.shutdown()

    def _send(self, data: bytes, *, paced: bool = True) -> None:
        if self._closed:
            raise RuntimeError("控制器已关闭")
        message = can.Message(arbitration_id=self._can_id, data=data, is_extended_id=False)
        self._bus.send(message, timeout=self._timeout)
        if paced:
            time.sleep(0.003)

    def _write_positions(self, frames: list[bytes]) -> None:
        # 读写回复是同一种位置帧。一次仅允许一个请求在途，绝不自动补发。
        for i, frame in enumerate(frames):
            submitted = i
            try:
                self._drain()
                self._send(frame, paced=False)
                submitted += 1
                next(self._replies(frame[0], 6, exact=True))
            except (can.CanError, OSError) as error:
                raise PositionWriteError(frame[0], submitted, i, len(frames)) from error

    def _write(self, frames: list[bytes]) -> None:
        with self._lock:
            if self._confirm_positions and frames and all(
                len(frame) == 7 and 0x41 <= frame[0] <= 0x45 for frame in frames
            ):
                self._write_positions(frames)
                return
            for sent, frame in enumerate(frames):
                try:
                    self._send(frame)
                except (can.CanError, OSError) as error:
                    raise can.CanOperationError(
                        f"0x{frame[0]:02X} 发送失败，已提交 {sent}/{len(frames)} 帧，"
                        f"请重新读取手部状态。{error}"
                    ) from error

    def _drain(self) -> None:
        # 查询和设置使用相同的命令字，先丢弃已经排队的旧回复。
        if self._closed:
            raise RuntimeError("控制器已关闭")
        deadline = time.monotonic() + self._timeout
        while self._bus.recv(timeout=0) is not None:
            if time.monotonic() >= deadline:
                raise TimeoutError("CAN 接收队列持续繁忙")

    def _responses(self, command: int, payload: bytes = b"", min_length: int = 1) -> Iterator[bytes]:
        """调用方在持锁期间消费本次请求的回复，共用一个截止时间。"""
        self._drain()
        position = self._confirm_positions and 0x41 <= command <= 0x45 and not payload
        self._send(bytes([command]) + payload, paced=not position)
        yield from self._replies(command, min_length, exact=position)

    def _replies(self, command: int, min_length: int, *, exact: bool) -> Iterator[bytes]:
        deadline = time.monotonic() + self._timeout
        while (remaining := deadline - time.monotonic()) > 0:
            msg = self._bus.recv(timeout=remaining)
            if msg is None:
                break
            if (
                msg.arbitration_id == self._can_id
                and msg.is_rx
                and not msg.is_extended_id
                and not msg.is_fd
                and not msg.is_error_frame
                and not msg.is_remote_frame
                and len(msg.data) >= min_length + 1
                and (not exact or len(msg.data) == msg.dlc == 7)
                and msg.data[0] == command
            ):
                yield bytes(msg.data[1:])
        raise TimeoutError(f"G20 左手 0x{self._can_id:02X} 指令 0x{command:02X} 等待有效回复超时")

    def _read(self, command: int, min_length: int = 1) -> list[int]:
        with self._lock:
            return list(next(self._responses(command, min_length=min_length)))
