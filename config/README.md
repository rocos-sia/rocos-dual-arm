# 整机配置与跨机部署

## 配置生效

[coordinator.yaml](coordinator.yaml) 中的手配置路径相对该文件解析。手节点和协调器要引用同一份布局。运行中的节点不热加载。改动后先确认任务已停止，重启相关节点并重新申请控制权。

```bash
build/devices/nodes/rocos_coordinator 78 bench --sim "$PWD/config/coordinator.yaml"
```

未传路径时，协调器读取可执行文件上一级目录的 `share/rocos_robot/coordinator.yaml`。构建时同步源配置，安装时复制到前缀。启动示例见[整机示例](../examples/robot_control/README.md)。

| 参数组 | 默认值与调整约束 |
|---|---|
| tick_ms / step_min_ms / step_max_ms | 10 / 10 / 100。tick_ms 控制状态发布和周期安全检查，与片段间隔独立。最小片段步长 ≤ 最大步长 |
| first_action_ms / input_timeout_ms / target_ttl_ms | 500 / 150 / 200。首帧等待须覆盖最大步长加一个周期。最大步长加周期须小于断流阈值，断流阈值加周期须小于目标寿命，目标寿命最大 250 ms |
| feedback_timeout_ms / auxiliary_timeout_ms | 150 / 600。位置反馈过期导致所选任务联停。扩展观测超龄时清除对应字段的有效位 |
| lease_ms / device_renew_ms | 750 / 250。客户端租约与协调器向设备续约的间隔。设备端独立保护仍生效 |
| start_timeout_ms / stop_timeout_ms / horizon_ms | 600 / 3600 / 6500。分别限制设备组启动、设备停止确认、未来计划窗口 |
| arm_range_rad / arm_jump_rad | 位置绝对值上限和相邻目标最大变化，默认约 2π / 0.03 rad |
| arm_speed_rad_s / initial_speed_rad_s | 速度及首帧速度绝对值上限，默认 2 / 0.03 rad/s |
| left_jump / right_jump | 相邻目标的最大变化，默认 40 / 150 个设备刻度，换手后按对应设备复核 |

例如将 tick_ms 改为 20，状态按约 50 Hz 发布，仍可调度步长 12.5 ms 的片段。单点到达会唤醒线程，不需要对齐状态周期。调整 tick_ms 时仍要保留首帧、断流与有效期之间的安全余量。

未知键、重复键、越界或互相矛盾的配置会导致启动失败。设备自身的 CAN 超时、v4 限制和 SDK 请求期限不由这些参数关闭。

## 换手

每个文件只声明一个安装侧，`mount` 必须与顶层侧一致。左、右均可选择以下驱动。驱动协议定义了真实有效通道数，修改 YAML 中的数字不能改变硬件能力。

| driver | 通道与量程 | 扩展反馈 |
|---|---|---|
| `linkerhand_g20` | L20 V10 分指协议，16 路，0～255 | 指尖及掌心六区域矩阵总和，支持类型 5、7 |
| `inspire_rh56e2` | 6 路，0～1000 | 六路有符号电流和受力寄存器原值 |
| `simulated_hand` | 仿真专用，1～32 路，maximum 1～65535 | 无，扩展有效位保持清零 |

`channel_order` 默认恒等，填入时必须是 0 到通道数减一的完整排列，方向为公开通道到驱动通道。发送、反馈、部分写掩码和受限食指检查共用映射。换手示例可用下面的三通道模拟配置替换左侧，右侧保留 RH56E2，整机向量将变为 23 维。

```yaml
hands:
  left:
    mount: left
    driver: simulated_hand
    active_channels: 3
    maximum: 500
    channel_order: [2, 0, 1]
    requested_command_hz: 50
    requested_feedback_hz: 30
```

新硬件协议需要对应的驱动实现。现有 CAN 设备参数见 [L20](devices/l20_left.yaml) 和 [RH56E2](devices/rh56e2_right.yaml)。实机更换时还需重新核实方向、标定、固件、供电和限位，左右互换只做过仿真。设备识别失败不会退回到任意 CAN 接口。

右手示例的 `usb_serial` 使用 `SET_LOCAL_SERIAL` 占位符，仿真可直接使用。现场配置请保留在 Git 忽略的 `work/local-config/devices/` 下。首次部署时复制模板，在副本中填写实际适配器序列号，核实型号、接口和端口。启动独立实机节点时显式指定该副本，并先用 `--read-only` 核对设备。安装与分发包只带示例配置。

扩展采集通过 `read_aux` 控制。仿真默认开启，实机默认关闭，避免在未验证总线负载时增加查询。L20 还需按传感器实际类型配置 `touch_type` 为 5 或 7，0 表示不读，仿真默认 7。每个反馈周期轮询一个区域，完整六区域才有效，时间取最早区域。矩阵原始值累加，未进行力标定。RH56E2 按约 200 ms 读取六路电流和受力。扩展采集与位置读写共享设备线程，缺帧或超时按设备读失败处理。空闲时也采集。不把目标速度、力阈值或控制寄存器解释为实测值。

## 可信局域网

默认只用回环。所有节点使用相同的 DDS domain 和 namespace。每台机器在启动相关进程前指定本机已启用网卡的 IPv4。下面的文档地址需换为实际地址。

```bash
export ROCOS_DDS_IPV4=192.0.2.1
export ROCOS_DDS_CLOCK=unix
```

对端使用自己的地址，例如 192.0.2.2。要允许 UDP 组播发现和 DDS 单播数据，Fast DDS 还需每台主机有独立 machine-id。双臂节点与 App 保持同机，CAN 节点与对应适配器同机。配置只决定 DDS 收发网卡，不提供认证或加密，禁止接入不受信网络。

各主机提前同步系统时钟，优先 PTP，并持续监测偏差。网络模式在进程启动时将单调时钟投影到 Unix 纳秒，保持调度周期使用单调时钟。设备及 SDK 能检测本地相对启动映射偏移超过 20 ms 的情况并拒绝继续控制。该检测无法识别启动前已有的跨机偏差。未来时刻或过旧目标会被拒绝，时钟偏差较大时不应启动控制。应用传给 RobotClient 的 sampled_ns 和 start_ns 始终是调用机单调纳秒，网络模式返回的状态时间戳使用 Unix 纳秒。不要把网络状态时间戳直接传回动作 API。
