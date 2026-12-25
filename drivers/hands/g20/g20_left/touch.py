"""G20 矩阵触觉的请求格式与多帧解码。"""

from collections.abc import Iterable, Sequence
from dataclasses import dataclass

from .protocol import FINGERS

PARTS = (*FINGERS, "palm")
# 每项分别是单指和掌心的行列数。
GEOMETRY = {5: ((23, 9), (28, 20)), 7: ((12, 6), (14, 16))}


@dataclass
class TouchSample:
    matrix: list[list[int]]
    mass: list[int]

    @property
    def total(self) -> int:
        """按原 ROS 节点的计算方式对所有点求和。"""
        return sum(map(sum, self.matrix))

    def to_bytes(self) -> bytes:
        return bytes(value for row in self.matrix for value in row)


def touch_request(sensor: int, part: str) -> bytes:
    if part not in PARTS:
        raise ValueError(f"未知触觉区域 {part!r}")
    if sensor in GEOMETRY:
        finger, palm = GEOMETRY[sensor]
        rows, cols = palm if part == "palm" else finger
        return bytes([rows, cols, 1])
    if part == "palm" or sensor not in (2, 3, 4):
        raise ValueError(f"传感器类型 {sensor} 不支持所选矩阵，请检查传感器型号")
    return bytes([0xA4 if sensor == 4 else 0xC6])


def build_matrix_mass(hex_data: Sequence[int]) -> list[int]:
    if len(hex_data) not in (3, 5, 7) or hex_data[0] != 0xFF:
        raise ValueError("无效的合力帧")
    return [hex_data[i] | (hex_data[i + 1] << 8) for i in range(1, len(hex_data), 2)]


def _fill(matrix: list[list[int]], data: Sequence[int]) -> None:
    if len(data) < 3:
        return
    row, col = data[:2]
    cols = len(matrix[0])
    if not (0 <= row < len(matrix) and 0 <= col < cols):
        return
    for offset, value in enumerate(data[2:], row * cols + col):
        y, x = divmod(offset, cols)
        if y >= len(matrix):
            break
        matrix[y][x] = value


def build_matrix(data: Iterable[Sequence[int]], r: int = 23, c: int = 9) -> list[list[int]]:
    matrix = [[-1] * c for _ in range(r)]
    for frame in data:
        _fill(matrix, frame)
    return matrix


def decode_touch(request: bytes, responses: Iterable[bytes]) -> TouchSample:
    legacy = len(request) == 1
    if legacy:
        rows, cols = divmod(request[0], 16)
    else:
        rows, cols = request[:2]
    matrix = [[-1] * cols for _ in range(rows)]
    mass = []
    for data in responses:
        if legacy:
            # 旧版用一个字节的高低半字节分别表示行、列。
            if len(data) == 2:
                mass = [int.from_bytes(data, "little")]
                continue
            if len(data) != cols + 1:
                continue
            row, col = divmod(data[0], 16)
            _fill(matrix, [row, col, *data[1:]])
        elif data[0] == 0xFF:
            mass = build_matrix_mass(data)
        else:
            _fill(matrix, data)
        if (legacy or mass) and all(-1 not in row for row in matrix):
            return TouchSample(matrix, mass)
    raise TimeoutError("触觉矩阵数据不完整")
