"""G20 左手经典 CAN 协议。映射和预设沿用 LinkerHand SDK 3.2.3。"""

from collections.abc import Sequence
from enum import IntEnum
from math import isfinite
from numbers import Integral

CAN_ID = 0x28
FINGERS = ("thumb", "index", "middle", "ring", "little")
GROUPS = ("roll", "yaw", "root1", "root2", "root3", "tip")


class FrameProperty(IntEnum):
    # 手指运动控制 - 并联型控制指令（控制所有手指同一关节）
    ROLL_POS = 0x01  # 横滚关节位置
    YAW_POS = 0x02  # 航向关节位置
    ROOT1_POS = 0x03  # 指根1关节位置
    ROOT2_POS = 0x04  # 指根2关节位置
    ROOT3_POS = 0x05  # 指根3关节位置
    TIP_POS = 0x06  # 指尖关节位置

    # 关节速度指令
    ROLL_SPEED = 0x09  # 横滚关节速度
    YAW_SPEED = 0x0A  # 航向关节速度
    ROOT1_SPEED = 0x0B  # 指根1关节速度
    ROOT2_SPEED = 0x0C  # 指根2关节速度
    ROOT3_SPEED = 0x0D  # 指根3关节速度
    TIP_SPEED = 0x0E  # 指尖关节速度

    # 关节扭矩指令
    ROLL_TORQUE = 0x11  # 横滚关节扭矩
    YAW_TORQUE = 0x12  # 航向关节扭矩
    ROOT1_TORQUE = 0x13  # 指根1关节扭矩
    ROOT2_TORQUE = 0x14  # 指根2关节扭矩
    ROOT3_TORQUE = 0x15  # 指根3关节扭矩
    TIP_TORQUE = 0x16  # 指尖关节扭矩

    # 关节故障码
    ROLL_FAULT = 0x19  # 横滚关节故障码
    YAW_FAULT = 0x1A  # 航向关节故障码
    ROOT1_FAULT = 0x1B  # 指根1关节故障码
    ROOT2_FAULT = 0x1C  # 指根2关节故障码
    ROOT3_FAULT = 0x1D  # 指根3关节故障码
    TIP_FAULT = 0x1E  # 指尖关节故障码

    # 关节温度
    ROLL_TEMPERATURE = 0x21  # 横滚关节过温保护阈值
    YAW_TEMPERATURE = 0x22  # 航向关节过温保护阈值
    ROOT1_TEMPERATURE = 0x23  # 指根1关节过温保护阈值
    ROOT2_TEMPERATURE = 0x24  # 指根2关节过温保护阈值
    ROOT3_TEMPERATURE = 0x25  # 指根3关节过温保护阈值
    TIP_TEMPERATURE = 0x26  # 指尖关节过温保护阈值

    # 手指运动控制 - 串联型控制指令（控制同一手指所有关节）
    THUMB_POS = 0x41  # 大拇指指关节位置
    INDEX_POS = 0x42  # 食指关节位置
    MIDDLE_POS = 0x43  # 中指关节位置
    RING_POS = 0x44  # 无名指关节位置
    LITTLE_POS = 0x45  # 小拇指关节位置

    # 手指速度
    THUMB_SPEED = 0x49  # 大拇指速度
    INDEX_SPEED = 0x4A  # 食指速度
    MIDDLE_SPEED = 0x4B  # 中指速度
    RING_SPEED = 0x4C  # 无名指速度
    LITTLE_SPEED = 0x4D  # 小拇指速度

    # 手指扭矩
    THUMB_TORQUE = 0x51  # 大拇指扭矩
    INDEX_TORQUE = 0x52  # 食指扭矩
    MIDDLE_TORQUE = 0x53  # 中指扭矩
    RING_TORQUE = 0x54  # 无名指扭矩
    LITTLE_TORQUE = 0x55  # 小拇指扭矩

    # 手指故障码
    THUMB_FAULT = 0x59  # 大拇指故障码
    INDEX_FAULT = 0x5A  # 食指故障码
    MIDDLE_FAULT = 0x5B  # 中指故障码
    RING_FAULT = 0x5C  # 无名指故障码
    LITTLE_FAULT = 0x5D  # 小拇指故障码

    # 手指温度
    THUMB_TEMPERATURE = 0x61  # 大拇指过温保护阈值
    INDEX_TEMPERATURE = 0x62  # 食指过温保护阈值
    MIDDLE_TEMPERATURE = 0x63  # 中指过温保护阈值
    RING_TEMPERATURE = 0x64  # 无名指过温保护阈值
    LITTLE_TEMPERATURE = 0x65  # 小拇指过温保护阈值

    # 手指运动控制 - 合并指令区域
    FINGER_SPEED = 0x81  # 设置手指速度
    FINGER_TORQUE = 0x82  # 设置手指输出扭矩
    FINGER_FAULT = 0x83  # 清除手指故障及故障码
    FINGER_TEMPERATURE = 0x84  # 手指各关节温度

    # 指尖传感器数据
    HAND_NORMAL_FORCE = 0x90  # 五指法向压力
    HAND_TANGENTIAL_FORCE = 0x91  # 五指切向压力
    HAND_TANGENTIAL_FORCE_DIR = 0x92  # 五指切向方向
    HAND_APPROACH_INC = 0x93  # 五指接近感应

    # 手指所有数据
    THUMB_ALL_DATA = 0x98  # 大拇指所有数据
    INDEX_ALL_DATA = 0x99  # 食指所有数据
    MIDDLE_ALL_DATA = 0x9A  # 中指所有数据
    RING_ALL_DATA = 0x9B  # 无名指所有数据
    LITTLE_ALL_DATA = 0x9C  # 小拇指所有数据

    # 触觉传感器
    TOUCH_SENSOR_TYPE = 0xB0  # 触觉传感器类型
    THUMB_TOUCH = 0xB1  # 大拇指触觉传感
    INDEX_TOUCH = 0xB2  # 食指触觉传感
    MIDDLE_TOUCH = 0xB3  # 中指触觉传感
    RING_TOUCH = 0xB4  # 无名指触觉传感
    LITTLE_TOUCH = 0xB5  # 小拇指触觉传感
    PALM_TOUCH = 0xB6  # 手掌指触觉传感

    # 查询指令
    HAND_UID_GET = 0xC0  # 唯一标识码查询
    HAND_HARDWARE_VERSION_GET = 0xC1  # 硬件版本查询
    HAND_SOFTWARE_VERSION_GET = 0xC2  # 软件版本查询
    HAND_COMM_ID_GET = 0xC3  # 设备id查询
    HAND_STRUCT_VERSION_GET = 0xC4  # 结构版本号查询

    # 出厂指令
    HOST_CMD_HAND_ERASE_POS_CALI = 0xCD  # 擦除位置校准值
    HAND_COMM_ID_SET = 0xD1  # 通信ID设置
    HAND_UID_SET = 0xF0  # 唯一标识码设置


# 每行对应一根手指的六个发送字节。保留原 SDK 对预留字节的填充方式。
FINGER_INDICES = (
    (10, 5, 0, 11, 12, 15),
    (6, 11, 1, 13, 14, 16),
    (7, 12, 2, 13, 14, 17),
    (8, 13, 3, 14, 15, 18),
    (9, 14, 4, 15, 16, 19),
)

# 原 SDK 的 get_finger_order 顺序。
JOINT_NAMES = (
    'Thumb Base', 'Index Finger Base', 'Middle Finger Base', 'Ring Finger Base', 'Pinky Finger Base',
    'Thumb Abduction', 'Index Finger Abduction', 'Middle Finger Abduction', 'Ring Finger Abduction', 'Pinky Finger Abduction',
    'Thumb Horizontal Abduction', 'Reserved', 'Reserved', 'Reserved', 'Reserved',
    'Thumb Tip', 'Index Finger Tip', 'Middle Finger Tip', 'Ring Finger Tip', 'Pinky Finger Tip',
)

# gui_control/config/constants.py 的全部 G20 预设。
POSES = {
    "点赞": (255, 0, 0, 0, 0, 255, 162, 162, 144, 100, 210, 255, 255, 255, 255, 255, 0, 0, 0, 0),
    "握拳": (96, 0, 0, 0, 0, 0, 193, 158, 128, 91, 132, 255, 255, 255, 255, 144, 0, 0, 0, 0),
    "张开": (255, 255, 255, 255, 255, 255, 193, 148, 105, 42, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "OK": (148, 110, 255, 255, 255, 44, 164, 100, 114, 127, 178, 255, 255, 255, 255, 94, 71, 255, 255, 255),
    "拇指对中指": (191, 255, 55, 255, 255, 96, 95, 100, 114, 127, 105, 255, 255, 255, 255, 94, 255, 108, 255, 255),
    "拇指对无名指": (191, 255, 255, 72, 255, 115, 95, 100, 114, 127, 60, 255, 255, 255, 255, 94, 255, 255, 97, 255),
    "拇指对小指": (191, 255, 255, 255, 55, 0, 95, 100, 114, 121, 70, 255, 255, 255, 255, 94, 255, 255, 255, 100),
    "准备1": (255, 0, 0, 0, 0, 255, 162, 162, 144, 100, 210, 255, 255, 255, 255, 255, 0, 0, 0, 0),
    "壹": (96, 255, 0, 0, 0, 0, 190, 161, 127, 80, 68, 255, 255, 255, 255, 144, 255, 0, 0, 0),
    "贰": (96, 255, 255, 0, 0, 0, 190, 66, 127, 80, 68, 255, 255, 255, 255, 144, 255, 255, 0, 0),
    "叁": (96, 255, 255, 255, 0, 0, 200, 132, 76, 80, 68, 255, 255, 255, 255, 144, 255, 255, 255, 0),
    "肆": (80, 255, 255, 255, 255, 78, 200, 132, 114, 48, 129, 255, 255, 255, 255, 64, 255, 255, 255, 255),
    "伍": (255, 255, 255, 255, 255, 255, 193, 148, 105, 42, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "陆": (255, 0, 0, 0, 255, 255, 156, 126, 125, 42, 245, 255, 255, 255, 255, 255, 0, 0, 0, 255),
    "漆": (38, 0, 0, 0, 0, 55, 156, 126, 125, 117, 145, 255, 255, 255, 255, 255, 164, 163, 0, 0),
    "捌": (255, 255, 0, 0, 0, 255, 162, 162, 144, 100, 210, 255, 255, 255, 255, 255, 255, 0, 0, 0),
    "玖": (67, 255, 0, 0, 0, 37, 162, 162, 144, 100, 85, 255, 255, 255, 255, 169, 0, 0, 0, 0),
    "动作1": (255, 255, 255, 255, 255, 255, 193, 148, 105, 42, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "动作2": (255, 255, 255, 255, 255, 255, 125, 129, 125, 130, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "动作3": (255, 255, 255, 255, 255, 255, 193, 148, 105, 42, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "动作4": (255, 255, 255, 255, 255, 255, 125, 129, 125, 130, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "动作5": (255, 255, 255, 255, 255, 255, 255, 255, 247, 255, 210, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "动作6": (255, 255, 255, 255, 255, 255, 0, 0, 0, 0, 210, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "动作7": (255, 255, 255, 255, 255, 255, 255, 255, 247, 255, 210, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "动作8": (255, 255, 255, 255, 255, 255, 0, 0, 0, 0, 210, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "动作9": (255, 255, 255, 255, 255, 255, 125, 129, 125, 130, 210, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "根部1": (0, 0, 0, 0, 0, 255, 125, 129, 125, 130, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "根部2": (255, 255, 255, 255, 255, 255, 125, 129, 125, 130, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "末端1": (6, 0, 0, 0, 0, 255, 125, 129, 125, 130, 219, 255, 255, 255, 255, 125, 0, 0, 0, 0),
    "末端2": (6, 0, 0, 0, 0, 255, 125, 129, 125, 130, 219, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "末端3": (6, 0, 0, 0, 0, 255, 125, 129, 125, 130, 219, 255, 255, 255, 255, 125, 0, 0, 0, 0),
    "末端4": (6, 0, 0, 0, 0, 255, 125, 129, 125, 130, 219, 255, 255, 255, 255, 255, 255, 255, 255, 255),
    "默认": (255, 255, 255, 255, 255, 255, 193, 148, 105, 42, 245, 255, 255, 255, 255, 255, 255, 255, 255, 255),
}
POSES.update(open=POSES["张开"], fist=POSES["握拳"], ok=POSES["OK"], thumbs_up=POSES["点赞"])


def validate(values: Sequence[int], size: int) -> bytes:
    if len(values) != size:
        raise ValueError(f"需要 {size} 个数值，收到 {len(values)} 个")
    for index, value in enumerate(values):
        if isinstance(value, bool) or not isinstance(value, Integral) or not 0 <= value <= 255:
            raise ValueError(f"下标 {index} 的值必须是 0～255 的整数，收到 {value!r}")
    return bytes(int(value) for value in values)


def position_frames(positions: Sequence[int], *, zero_reserved: bool = False) -> list[bytes]:
    pose = validate(positions, 20)
    frames = []
    for command, indices in enumerate(FINGER_INDICES, FrameProperty.THUMB_POS):
        data = [pose[index] for index in indices]
        # L20 V10 实测帧中，拇指保留第二个关节，其余手指此字节预留。
        if zero_reserved:
            if command != FrameProperty.THUMB_POS:
                data[1] = 0
            data[3:5] = [0, 0]
        frames.append(bytes([command] + data))
    return frames


def setting_frames(command: int, values: Sequence[int]) -> list[bytes]:
    fingers = validate(values, 5)
    return [bytes([command + index] + [value] * 6) for index, value in enumerate(fingers)]


def decode_joints(rows: Sequence[Sequence[int]]) -> list[int]:
    """从五根手指的响应中取有效关节，SDK 的四个预留位读作零。"""
    if len(rows) != 5 or any(len(row) < 6 for row in rows):
        raise ValueError("关节反馈需要五行，每行至少六字节")
    result = [0] * 20
    for index, row in enumerate(rows):
        result[index] = row[2]
        result[5 + index] = row[0]
        result[15 + index] = row[5]
    result[5] = rows[0][1]
    result[10] = rows[0][0]
    return result


# 原 SDK 的 G20 左手标定，所有有效关节均反向映射。
MIN_RAD = (0, 0, 0, 0, 0, -0.297, -0.26, -0.26, -0.26, -0.26, 0.122, 0, 0, 0, 0, 0, 0, 0, 0, 0)
MAX_RAD = (0.87, 1.4, 1.4, 1.4, 1.4, 0.683, 0.26, 0.26, 0.26, 0.26, 1.78, 0, 0, 0, 0, 1.29, 1.08, 1.08, 1.08, 1.08)


def to_radians(positions: Sequence[int]) -> list[float]:
    values = validate(positions, 20)
    return [high - value * (high - low) / 255
            for value, low, high in zip(values, MIN_RAD, MAX_RAD)]


def from_radians(angles: Sequence[float]) -> list[int]:
    if len(angles) != 20 or not all(isfinite(value) for value in angles):
        raise ValueError("需要 20 个有限的弧度值")
    values = [0] * 20
    for i, (angle, low, high) in enumerate(zip(angles, MIN_RAD, MAX_RAD)):
        if high > low:
            angle = min(high, max(low, angle))
            values[i] = round((high - angle) * 255 / (high - low))
    return values
