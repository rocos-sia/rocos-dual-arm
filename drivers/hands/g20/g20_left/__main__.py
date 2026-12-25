"""用 python3 -m g20_left 操作左手，控制命令支持离线预览。"""

import argparse
import json
import sys
from dataclasses import asdict

import can

from . import G20Left, POSES
from .protocol import position_frames
from .touch import PARTS


READERS = {
    "state": G20Left.get_state,
    "radians": G20Left.get_radians,
    "speed": G20Left.get_speed,
    "torque": G20Left.get_torque,
    "temperature": G20Left.get_temperature,
    "fault": G20Left.get_fault,
    "current": G20Left.get_current,
    "version": G20Left.get_version,
    "hardware": G20Left.get_hardware_version,
    "structure": G20Left.get_struct_version,
    "id": G20Left.get_comm_id,
    "serial": G20Left.get_serial_number,
    "sensor": G20Left.get_touch_sensor_type,
    "force": G20Left.get_force,
}
WRITERS = {
    "move": G20Left.move,
    "speed": G20Left.set_speed,
    "thumb-speed": lambda hand, values: hand.set_thumb_speed(values * 6),
    "torque": G20Left.set_torque,
    "pose": G20Left.pose,
    "clear-faults": G20Left.clear_finger_faults,
}


def parse_args():
    parser = argparse.ArgumentParser(prog="g20-left", description="G20 左手 SocketCAN 控制器")
    parser.add_argument("--channel", default="can0", help="SocketCAN 接口，默认 can0")
    parser.add_argument("--timeout", type=float, default=0.1, help="单次请求超时秒数")
    parser.add_argument("--can-id", type=lambda v: int(v, 0), default=0x28, help="设备 ID，默认 0x28")
    parser.add_argument("--confirm-positions", action="store_true",
                        help="L20 V10 分指位置逐帧等待匹配回复")
    actions = parser.add_subparsers(dest="action", required=True)
    actions.add_parser("poses", help="列出预设动作")
    actions.add_parser("commands", help="列出 CAN 命令字")
    read = actions.add_parser("read", help="查询设备")
    read.add_argument("field", choices=READERS)
    touch = actions.add_parser("touch", help="查询一根手指或手掌的矩阵和合力")
    touch.add_argument("part", choices=PARTS)
    for name in WRITERS:
        write = actions.add_parser(name)
        write.add_argument("--dry-run", action="store_true", help="使用虚拟总线预览发送帧")
        if name == "pose":
            write.add_argument("values", choices=POSES)
        elif name == "thumb-speed":
            write.add_argument("values", type=int, nargs=1, metavar="SPEED")
        else:
            write.add_argument("values", type=int, nargs=20 if name == "move" else 5)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.action == "poses":
        print(" ".join(POSES))
        return 0
    if args.action == "commands":
        G20Left.show_fun_table()
        return 0
    try:
        if getattr(args, "dry_run", False):
            if args.confirm_positions and args.action in ("move", "pose"):
                pose = POSES[args.values] if args.action == "pose" else args.values
                for frame in position_frames(pose, zero_reserved=True):
                    print(f"{args.can_id:03X}#{frame.hex().upper()}")
                return 0
            with can.Bus(interface="virtual", ignore_config=True, receive_own_messages=True) as bus:
                with G20Left(bus=bus, can_id=args.can_id, timeout=args.timeout) as hand:
                    WRITERS[args.action](hand, args.values)
                while (message := bus.recv(timeout=0)) is not None:
                    print(f"{message.arbitration_id:03X}#{message.data.hex().upper()}")
            return 0
        with G20Left(args.channel, can_id=args.can_id, timeout=args.timeout,
                     confirm_positions=args.confirm_positions) as hand:
            if args.action == "read":
                print(json.dumps(READERS[args.field](hand)))
            elif args.action == "touch":
                sample = hand.read_touch(args.part)
                print(json.dumps({**asdict(sample), "total": sample.total}))
            else:
                WRITERS[args.action](hand, args.values)
                if args.confirm_positions and args.action in ("move", "pose"):
                    print("五帧位置指令均收到匹配回复，请另行读取实际位置")
                else:
                    print("CAN 指令已发送")
        return 0
    except (can.CanError, OSError, ValueError) as error:
        print(f"G20 操作失败，{error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
