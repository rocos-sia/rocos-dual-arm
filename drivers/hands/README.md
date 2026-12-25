# 灵巧手驱动

两套驱动通过 Linux SocketCAN 访问各自的设备，可从各自目录独立构建或安装。

| 设备 | 目录 | 控制入口 | 文档示例 CAN ID |
| --- | --- | --- | --- |
| 因时 RH56E2 | [`rh56e2/`](rh56e2/README.md) | C++17 `rh56e2` CLI，六路位置、速度、力阈值和诊断 | `1`，扩展帧 |
| LinkerHand G20 / L20 V10 左手 | [`g20/`](g20/README.md) | Python `G20Left` 和 `g20-left` CLI，位置、速度、扭矩和触觉 | `0x28`，标准帧 |

现场左手 L20 V10 接 XCAN-USB 的 `can2`，右手 RH56E2 接 LYS 的 `can0`，ID 为 2，均为 1 Mbit/s。G20 驱动默认使用 `can0` 和 `0x28`。RH56E2 必须显式指定 `--interface` 和 `--id`，表中的 `1` 来自左手验证记录。RH56E2 默认以设备 ACK 或寄存器回读确认写入。G20 默认只确认提交，L20 V10 可使用 `confirm_positions=True` 逐帧确认分指位置命令。实际到位需要读取设备位置反馈。

独立 CLI 仍可单独运行。[配置手节点](../../nodes/README.md) 在 C++ 中复用 RH56E2 的 SocketCAN 和寄存器实现，L20 V10 按分指协议在 C++ 中收发并逐帧确认。DDS 业务协议放在仓库的 `protocols/`，双臂运行时由 `rocos-app` 的 `dualarm` 分支提供。手节点既支持独立调用，也可经整机协调器加入仿真任务。具体参数见[配置指南](../../config/README.md)。

`rh56e2/` 的源码来自原独立仓库 `cheng9911/RH56E2-SocketCAN` 的提交 `e644d8f58a202f9f8db6b573c4c686bd0c0c5386`。G20 保留随代码提供的 [许可证](g20/LICENSE)。
