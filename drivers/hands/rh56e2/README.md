# RH56E2-SocketCAN

用 C++17 和 Linux SocketCAN 直接控制一只因时 RH56E2 灵巧手。工程可独立构建，支持单通道和六路位置控制、单指和整手速度与力阈值设置、设备写入确认、状态读取和离线帧预览。

## 已验证的接线

本地左手与远端右手在不同机器上验证。远端右手为 LYS 双通道适配器第一路 `can0`、1 Mbps、ID `2`。下方历史示例使用左手 ID `1`，不要根据安装侧自动推断设备 ID。右手只读检查示例为 `./build/rh56e2 --interface can0 --id 2 status`。

### 左手配置

| 项目 | 实机配置 |
| --- | --- |
| 设备 | 因时 RH56E2 左手 |
| SocketCAN 接口 | `can0` |
| 波特率 | `1000000` bit/s（1 Mbps） |
| 设备 CAN ID | `1`（十进制） |
| 六路顺序 | 拇指侧摆、拇指弯曲、食指、中指、无名指、小指 |

这台左手查询 ID `2` 时未应答，使用 ID `1` 时六路位置均成功读回。换手或换接口后，以实际配置和读回结果为准。

## 1. 构建和离线检查

从仓库根目录进入 `drivers/hands/rh56e2`，再执行以下命令。

```bash
cmake -S . -B build
cmake --build build --parallel
ctest --test-dir build --output-on-failure

./build/rh56e2 --help
./build/rh56e2 --interface can0 --id 1 --dry-run finger index 875
```

`--dry-run` 只打印帧，不打开 CAN 接口。上面的食指目标应打印 `can0 05750001#6B03 index`。

系统支持用户命名空间和 `vcan` 时，可在隔离的虚拟总线上验证写应答、超时回读、单通道参数、部分状态读取和同设备并发控制。

```bash
unshare --user --map-root-user --net python3 tests/vcan_test.py ./build/rh56e2
```

## 2. 启用 can0 并验证 1 Mbps

给左手供电并接入对应的 CAN 适配器。先查看接口，若已经是 `UP` 且波特率为 `1000000`，即可进入读取步骤。

```bash
ip -details -statistics link show dev can0

# 当前接口为 DOWN 时，配置并启用
sudo ip link set dev can0 up type can bitrate 1000000

ip -details -statistics link show dev can0
```

如果接口已启用但波特率不同，停止同一总线上的控制进程，先用 `sudo ip link set dev can0 down` 将接口降下，再用上面的命令启用。实机验证时，`can0` 为 `UP / ERROR-ACTIVE`，`bitrate 1000000`，TX/RX 错误计数为 `0/0`。接口启动成功后，用下一步确认设备应答。

## 3. 读取位置和诊断状态

```bash
# 读取六路实际位置
./build/rh56e2 --interface can0 --id 1 --timeout-ms 200 read

# 只读取食指
./build/rh56e2 --interface can0 --id 1 read index

# 读取六路实际位置、目标、速度、力阈值、受力、电流、故障、状态、温度和模式
./build/rh56e2 --interface can0 --id 1 status
```

位置使用设备刻度 `0..1000`。五路弯曲通道中，`1000` 为张开端，`0` 为闭合端。拇指侧摆另行设定。

`read` 在所有请求的通道都采到有效位置后输出结果。`status` 会保留已读到的数据，并将缺失项标为 `timeout`、`deadline`（总时限已用完）或 `io-error`。返回部分状态时退出码为 `1`。设备返回的 `0xFFFF` 目标原样显示，状态码或模式的未知值显示为 `unknown(原始值)`。

单次 CAN 请求默认等待 100 ms，可用 `--timeout-ms` 调整。整条命令默认有 2000 ms 总时限，包含等锁、发送和应答等待，可用 `--total-timeout-ms` 调整。选项写在子命令前。

```bash
./build/rh56e2 --interface can0 --id 1 --timeout-ms 150 --total-timeout-ms 2500 status
```

需要用原始帧核对故障码和控制模式时，可继续使用 `can-utils` 的 `candump` 和 `cansend`。先在一个终端启动监听。

```bash
candump -L can0,01918001:DFFFFFFF,01930001:DFFFFFFF,01948001:DFFFFFFF,01964001:DFFFFFFF
```

再在另一个终端发送只读请求。

```bash
cansend can0 01918001#06  # 六路故障码
cansend can0 01930001#06  # 六路状态码
cansend can0 01948001#06  # 六路温度
cansend can0 01964001#06  # 六路控制模式原始值
```

每条请求的载荷为一个字节 `06`，设备应答有六个字节。原始应答的顺序是小指、无名指、中指、食指、拇指弯曲、拇指侧摆，与本项目 CLI 的显示顺序相反。本次六路故障码均为 `00`，温度为 `22–24 °C`。六路状态码和控制模式均返回 `FF`，本次未确认其具体含义。

## 4. 逐指动作和恢复

先确认手指周围有活动空间，并记下被测通道的实际位置。一次只测一路，看到对应手指运动并确认回到起点后，再开始下一路。

以下以本次食指测试为例。实测食指起点为 `1000`，目标为 `875`，测试速度为 `250`。用 `status` 先记录食指的实际位置、目标和速度。测试时只临时调整食指速度。

```bash
./build/rh56e2 --interface can0 --id 1 status

# 食指速度设为 250，目标设为 875
./build/rh56e2 --interface can0 --id 1 speed index 250
./build/rh56e2 --interface can0 --id 1 finger index 875
sleep 2
./build/rh56e2 --interface can0 --id 1 read index

# 回到测试前的实际位置
./build/rh56e2 --interface can0 --id 1 finger index 1000
sleep 1
./build/rh56e2 --interface can0 --id 1 read index
```

确认食指回到 `1000` 后，按测试前记录恢复目标和速度。若原目标是 `0..1000`，用 `finger index` 恢复读到的目标。本次原始目标是 `0xFFFF`，用原始帧恢复；原速度是 `1000`，用单通道 CLI 恢复。其他现场数据以测试前读回为准。

```bash
cansend can0 05750001#FFFF
./build/rh56e2 --interface can0 --id 1 speed index 1000
./build/rh56e2 --interface can0 --id 1 status
```

测试其他通道时，使用表中的通道名和帧 ID。读取目标和速度的帧 ID 分别把表中对应写帧 ID 的开头 `05` 改为 `01`。这些帧 ID 对应本次左手的设备 ID `1`。

| 通道 | CLI 通道名 | 目标写帧 ID | 速度写帧 ID |
| --- | --- | --- | --- |
| 拇指侧摆 | `thumb-rot` | `05760001` | `057F0001` |
| 拇指弯曲 | `thumb` | `05758001` | `057E8001` |
| 食指 | `index` | `05750001` | `057E0001` |
| 中指 | `middle` | `05748001` | `057D8001` |
| 无名指 | `ring` | `05740001` | `057D0001` |
| 小指 | `pinky` | `05738001` | `057C8001` |

拇指侧摆单独验证时，先读 `thumb-rot` 当前值。本次起点为 `865`，目标设为 `765`，随后下发 `865` 返回起点，再恢复原始目标和速度。

## 5. 日常控制

```bash
# 设置单路位置
./build/rh56e2 --interface can0 --id 1 finger index 875

# 按固定顺序设置六路位置
./build/rh56e2 --interface can0 --id 1 position 865 1000 875 1000 1000 1000

# 张开或闭合五指，保留拇指侧摆目标
./build/rh56e2 --interface can0 --id 1 open
./build/rh56e2 --interface can0 --id 1 close

# 只改食指速度和小指力阈值
./build/rh56e2 --interface can0 --id 1 speed index 250
./build/rh56e2 --interface can0 --id 1 force pinky 300

# 整手速度和力阈值，也可分别传入六个值
./build/rh56e2 --interface can0 --id 1 speed 300
./build/rh56e2 --interface can0 --id 1 force 300
```

位置和速度允许 `0..1000`，力阈值允许 `0..3000`，均为设备寄存器刻度。`speed` 和 `force` 的单通道格式只写指定通道，一个数值或六个数值的格式写全部六路。

写入默认等待设备 ACK。两字节写请求按完整扩展帧 ID 匹配回复，兼容空载荷和单字节 `02`。例如右手食指的 `05750002#02` 是写应答，不能把两字节写帧回显、其他单字节值或另一设备的回复当作成功。RH56E2 使用手册第 2.3.2 节给出回复长度 1，载荷 `02` 来自本次右手实测。读取仍按请求长度严格校验。

ACK 超时后读取刚写的寄存器，值相符时记为回读确认，不重发运动目标。输出 `Confirmed` 会分别列出两种确认的数量。两者都不能证明实际到位，需另外读取位置。多通道命令遇到第一个未确认的通道就停止发后续帧，并报出已经确认的数量。已发送的帧仍可能生效，可用 `status` 核对现场状态。

旧的仅排队方式可通过写命令前的 `--queue-only` 显式启用。此时 `Queued` 表示帧已提交给 SocketCAN。

同一网络命名空间内，`rh56e2` 会按 CAN 接口和设备 ID 串行执行整条命令，读写确认期间一直持锁。其他设备 ID 可以独立操作。原始 `cansend` 和其他程序不参与这个锁，同一只手应由一个控制端统一发送。命令退出后设备保留最后写入的目标。

## 本次实机验证记录

实测于 2026 年 12 月 4 日。先确认 `can0` 可绑定，启用 1 Mbps 后读取 ID `1` 的初始位置 `[865, 1000, 1000, 1000, 1000, 1000]`。初次写入用小指验证，目标 `970`，实测 `968`，随后恢复到 `1000`。再逐路以速度 `250` 测试，每路由现场观察确认后再继续。

| 现场验证顺序 | 起点 | 下发目标 | 测试时实际位置 | 复位时实际位置 |
| --- | ---: | ---: | ---: | ---: |
| 食指弯曲 | 1000 | 875 | 873 | 1000 |
| 中指弯曲 | 1000 | 875 | 877 | 1000 |
| 无名指弯曲 | 1000 | 875 | 875 | 1000 |
| 小指弯曲 | 1000 | 875 | 878 | 1000 |
| 拇指弯曲 | 1000 | 875 | 878 | 1000 |
| 拇指侧摆 | 865 | 765 | 749 | 862 |

六路动作方向和通道映射均经现场确认。测试恢复了被测通道的速度和原始目标 `0xFFFF`，六路故障码均为 `0`。最后一次整手读回为 `[862, 1000, 998, 1000, 1000, 997]`。侧摆与其测试起点相差 3 个刻度。
