# G20 / L20 V10 左手 Python 控制器

适用于 Linux SocketCAN，默认接口 `can0`，左手 ID `0x28`，经典 CAN 标准帧，速率 1 Mbit/s。整个 `drivers/hands/g20` 目录可以单独复制。运行环境为 Python 3.10 及以上，唯一直接依赖是 `python-can`。连接和关闭只管理 CAN 套接字，手指动作、参数设置和故障清除均由调用方触发。

## L20 V10 实机配置

现场 L20 左手使用独立 XCAN-USB，实测为 `can2`、1 Mbit/s、标准帧 ID `0x28`。结构版本 10.1.0、硬件 4.0.1、软件 1.0.10 使用 G20 分指协议。旧版 L20 的命令布局不同。USB 枚举可能改变通道名，连接前请核对设备。

```bash
python3 -m g20_left --channel can2 read structure
python3 -m g20_left --channel can2 --confirm-positions read state
python3 -m g20_left --channel can2 thumb-speed 204 --dry-run
```

`thumb-speed` 仅发送拇指速度指令 `0x49`，按 SDK 约定把一个 0～255 整数重复六次。`204` 是 80% 量程，离线预览为 `028#49CCCCCCCCCCCC`。直接输入 800 会被拒绝。实测拇指速度与力矩查询在运动期间也返回零，不能用这两个字段确认目标设置或实际到位。启动驱动不会写入速度。

## 安装和离线验证

在 `drivers/hands/g20` 目录执行以下命令。已有 `python-can` 时可以直接运行 `python3 -m g20_left`。安装后可以在任意目录使用 `g20-left` 和 `from g20_left import G20Left`。

```bash
python3 -m pip install .
python3 -m g20_left poses
python3 -m g20_left pose 张开 --dry-run
python3 -m unittest discover -s tests -v
```

`--dry-run` 离线预览 CAN 帧，不打开物理总线。`move`、`pose`、`speed`、`thumb-speed`、`torque` 和 `clear-faults` 都支持该选项。

## 连接和控制

对处于 DOWN 状态的接口设置速率并启用，然后查询固件和关节位置。已启用的接口可直接检查速率。

```bash
sudo ip link set can0 up type can bitrate 1000000
ip -details link show can0
python3 -m g20_left --channel can0 read version
python3 -m g20_left read state
python3 -m g20_left read fault
```

以下 Python 示例会设置速度和最大扭矩，并让手张开。五指顺序均为拇指、食指、中指、无名指、小指。设备值使用 0～255 的整数。控制器不自动设置默认速度和扭矩。

```python
from g20_left import G20Left

with G20Left("can0", timeout=0.1) as hand:
    print(hand.get_version())
    print(hand.get_state())
    hand.set_speed([60] * 5)
    hand.set_torque([80] * 5)
    hand.pose("张开")
```

自定义 20 项位置可从当前读数或已有手势开始。以下示例只更改目标姿态中的食指根部。

```python
from g20_left import G20Left

with G20Left() as hand:
    target = hand.get_state()
    target[1] = 180
    hand.move(target)
```

| 下标（从 0 开始） | 内容 |
| --- | --- |
| 0～4 | 五指根部 |
| 5～9 | 五指侧摆 |
| 10 | 拇指横摆 |
| 11～14 | SDK 预留，读取为 0 |
| 15～19 | 五指指尖 |

## Python 接口

`G20Left(channel="can0", timeout=0.1, can_id=0x28, bus=None, confirm_positions=False)` 支持 `with` 和 `close()`。`bus` 可传入独占的 `python-can` 总线，传入时由调用方关闭。单个实例会串行处理操作。一个设备同时只应由一个控制程序收发，避免同一命令字的回复混在一起。

| 用途 | 方法与返回值 |
| --- | --- |
| 整手运动 | `move(positions)`、`set_joint_positions(joint_ranges)`、`finger_move(pose)`，均接收 20 项。`pose(name)` 使用 33 个原始预设或别名 `open`、`fist`、`ok`、`thumbs_up` |
| 速度和最大扭矩 | `set_speed(speed)`、`set_joint_speed(speed)`、`set_torque(torque)` 接收五项，每指发一帧。`set_finger_speed(values)` 和 `set_finger_torque(values)` 使用合并指令 0x81、0x82 |
| 关节反馈 | `get_state()`、`get_speed()`、`get_torque()`、`get_fault()`、`get_temperature()` 均返回 20 项。`get_finger_order()` 返回关节名 |
| 电流及诊断 | `get_current()` 沿用原 SDK 的 0x11～0x16，返回六组原始字节，设备物理单位待实测。`get_finger_temperature()` 读取合并温度。`clear_faults()` 清全部，`clear_finger_faults([0, 1, 0, 0, 0])` 只清食指 |
| 弧度 | `get_radians()`、`move_radians(angles)`。模块函数 `to_radians(positions)`、`from_radians(angles)` 使用左手标定，超出关节范围的角度取最近边界，预留项置零 |
| 设备 | `get_uid()` 返回按编号 0～3 重组的字节列表，`get_serial_number()` 返回 ASCII 文本。`get_hardware_version()`、`get_software_version()`、`get_version()`、`get_struct_version()`、`get_comm_id()` 返回原始字节列表 |
| 单点触觉 | `get_force()` 依次返回 `get_normal_force()`、`get_tangential_force()`、`get_tangential_force_dir()`、`get_approach_inc()` 四组数据 |
| 矩阵触觉 | `get_touch_sensor_type()` 查型号，`read_touch("index")`、`read_touch("palm")` 读单区。`get_touch()` 返回按部位索引的采样字典，`get_matrix_touch()` 返回五指矩阵元组 |
| 协议 | `show_fun_table()` 列出命令字。`send_command(frame_property, data_list)` 只发送单帧，查询使用各自的读取方法 |
| 出厂设置 | `set_comm_id(new_id)`、`set_uid(uid_data)`、`erase_position_calibration()` 需要额外的关键字参数 `confirm=True`。改址后当前连接关闭，重新连接时传入新 ID。擦除校准不可撤销 |

### 单指和分组

将方法中的 `index` 换成 `thumb`、`middle`、`ring` 或 `little` 即可操作其余手指。单指位置、速度、扭矩均为六字节原始协议顺序，拇指依次为横摆、侧摆、根部、预留、预留、指尖，其余手指为侧摆、预留、根部、预留、预留、指尖。

- `set_index_positions(values)`、`set_index_speed(values)`、`set_index_torque(values)` 每次只发送一帧。
- `get_index_positions()`、`get_index_speed()`、`get_index_torque()`、`get_index_temperature()`、`get_index_fault()` 读取单指反馈。`get_finger_all_data("index")` 返回该指综合查询首帧的原始载荷。
- `set_roll_positions(values)`、`set_yaw_positions(values)`、`set_root1_positions(values)`、`set_root2_positions(values)`、`set_root3_positions(values)`、`set_tip_positions(values)` 各接收五项。预留位能否响应取决于固件。`get_group("tip", "positions")` 可以查询同类关节的 `positions`、`speed`、`torque`、`temperature` 或 `fault`。

### 触觉采样

`read_touch(part)` 返回 `TouchSample`。`matrix` 是二维列表，`mass` 是设备返回的分区合力，`total` 是矩阵点值之和，`to_bytes()` 输出逐行排列的字节。`get_index_touch()`、`get_palm_touch()` 返回同样的数据结构。只取矩阵时可用 `get_index_matrix_touch()` 或 `get_palm_matrix_touch()`。

| 传感器类型 | 单指 | 掌心 |
| --- | --- | --- |
| 5 | 23 × 9 | 28 × 20 |
| 7 | 12 × 6 | 14 × 16 |
| 2、3 | 12 × 6 | — |
| 4 | 10 × 4 | — |

类型 5、7 必须收全点阵和合力帧。旧版传感器的合力字段可能为空。类型 4 按 SDK 中序列号 F 对应的 0xA4 格式实现，具体固件回包待真机验证。已知传感器类型可用 `hand.read_touch("index", sensor=5)` 省去型号查询。

## 运行机制

`g20_left/transport.py` 负责 CAN 过滤、超时和互斥，`protocol.py` 定义协议映射、手势和弧度转换，`commands.py` 实现单帧命令，`controller.py` 封装整手操作，`touch.py` 组装多帧触觉数据。同步读取按命令字匹配新回复。原 SDK 的后台接收、ROS 话题和定时发布由调用方按需读取取代。

默认保留原 SDK 的每帧 3 ms 等待与预留位映射。现场 L20 V10 可显式开启 `G20Left("can2", confirm_positions=True)`，或使用全局 CLI 参数 `--confirm-positions`。

- 仅分指位置帧 `0x41～0x45` 采用逐帧收发。读写都取消固定等待，匹配同设备、同命令、DLC 7 的经典 CAN 标准数据帧。整手 `move()` 在此模式下按实测分指布局将预留字节置零。原始单指接口仍按调用者传入的六字节发送。速度、扭矩、触觉和其他指令保留原有节奏。
- 回复携带当时的实际位置，可能仍是旧姿态。需要用 `get_state()` 独立复核。五帧依次发送，无法保证同时生效。`timeout` 用于单次发送和单次等待，不是整组截止时间。
- 位置写入超时或总线出错后停止本组，抛出 `PositionWriteError`，属性 `command`、`submitted`、`confirmed`、`total` 分别表示失败命令字、已提交数、已收到匹配回复数和总数。驱动不会自动重发。协议没有事务序号，超时后应先暂停控制，核对总线及实际位置，避免迟到回复与新请求混淆。

协议表、左手标定和手势改编自 LinkerHand ROS 2 SDK 3.2.3，许可证见 [LICENSE](LICENSE)。
