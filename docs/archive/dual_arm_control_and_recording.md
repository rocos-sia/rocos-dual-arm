> 历史资料，保留旧版设计或验证结果。当前实现、协议与启动方式请看[整机架构](../dual_arm_system_architecture.md)。

# ROCOS 双臂灵巧手控制与数据采集框架 V1

**讨论稿 v0.1 · 2026-12-24**

本文讨论如何让遥操作、模型推理和数据回放共用一套双臂双手控制接口，并将示教过程保存为可供 LeRobot 训练的数据集。文中的进程划分、接口名、频率和验收顺序均为建议，供评审后逐项确定。

### 已确定的代码边界 · 2026-12-25

- `rocos-app` 的 `v4` 提供单臂控制库、标准入口和 SDK，负责每臂的 Ruckig 跟踪。
- `dualarm` 分支独立消费 v4 安装包，组合两个 Robot，提供独立和成对控制、联停与状态。
- `rocos-dual-arm` 负责后续左 G20、右 RH56E2 手节点、遥操作、模型推理、时间对齐与 LeRobot 采集。上层按实际输入节奏发送关节位置和可选末速度，手使用各自周期。下文早期 RCI 方案供逐周期输入场景参考。

## 1. 需求与设计选择

| 已确认的需求 | 建议方案 | 首先要验证的问题 |
| --- | --- | --- |
| 左右臂各 7 轴，伺服频率 1 kHz | 通过 dualarm 的 SDK 发送独立或成对 Streaming 目标，由每侧 v4 库跟踪 | 两臂实际应用指令的时间差是否满足任务要求 |
| 左 G20、右 RH56E2，今后可能换手 | 每只手运行一个可替换驱动的 HandNode，读写频率分别配置 | 同时控制、读回、采集触觉时，反馈最迟多久能更新 |
| 模型输出可能是单目标或动作序列，推理间隔不稳定 | 协调器接受两种输入，按共同时间轴调度，双臂本地插补 | 遇到迟到、乱序和断流时，哪些动作仍可以执行 |
| 训练数据按照 LeRobot 形式存储 | 保留带时间戳的原始流，按固定帧率导出 LeRobotDataset v3 | 观测与哪一层动作配对，慢设备的旧反馈如何标记 |

**建议先确定动作的含义和时间基准。** 例如，模型根据 100 ms 的观测生成目标，180 ms 才返回。协调器需要知道该目标希望何时发生、最晚何时仍可执行。采集器还要知道设备最终选中了哪个目标。仅记录模型输出值和到达顺序，无法还原这段过程。

## 2. 系统架构

采用集中协调、设备独立执行的混合架构。应用通过 Python 或 C++ SDK 发起任务。Fast DDS 承载上层指令、状态与服务，机械臂高频伺服走现有 RCI UDP 链路。

```mermaid
flowchart TB
    Apps["遥操作 · 模型推理 · 数据回放"] --> SDK["Python / C++ SDK"]
    SDK <-->|Fast DDS| Coordinator["Robot Coordinator<br/>控制权、任务、组级故障处理"]
    Coordinator --> Scheduler["Action Scheduler<br/>校验、对时、动作调度"]
    Scheduler --> Buffer["双臂轨迹缓存与插补"]
    Buffer --> Executor["Dual Arm Executor<br/>左、右 RCI 线程"]
    Executor <-->|Streaming 目标与状态| App["rocos-app dualarm<br/>两台 7 轴 Robot"]
    Scheduler -->|DDS| Left["左 HandNode · G20"]
    Scheduler -->|DDS| Right["右 HandNode · RH56E2"]
    Executor -.-> State["State Aggregator<br/>整机观测与新鲜度"]
    Left -.-> State
    Right -.-> State
    Camera["Camera Node · RGB-D"] -.-> State
    State -.-> SDK
    State -.-> Coordinator
    Scheduler -.-> Raw["Recorder · 原始采集"]
    Executor -.-> Raw
    Left -.-> Raw
    Right -.-> Raw
    Camera -.-> Raw
    Raw --> Export["时间对齐与 LeRobot v3 导出"]
```

实线表示任务、控制或数据导出路径，虚线表示反馈和采集路径。Recorder 直接接收各设备的原始流，保留整机观测降采样前的信息。

### 2.1 仓库职责

| 仓库 | 主要职责 |
| --- | --- |
| `rocos-app` 的 `dualarm` 分支 | 双臂 Robot 生命周期、运动学与动力学、底层伺服、运动限制和通信保护 |
| `rocos-dual-arm` | 整机协调、动作调度、设备适配、通信契约、数据采集、回放和 SDK |
| `rocos-mujoco` | 仿真主站、双臂模型、控制联调和故障注入 |
| `rocos-viz` | 可视化、设备状态、遥操作和采集界面 |
| 模型项目 | 策略训练、推理和动作空间适配 |

当前 `rocos-dual-arm` 已有通用 DDS 通信库、相机协议草案和两套独立手驱动。整机协调器、设备节点和正式采集服务属于拟建模块。已有接口背景见 [双臂 DDS 历史草案](dual_arm_dds_interface_design.md)、[通信契约](../communication-contract.md) 和 [协议待决策项](protocol-open-questions.md)。

### 2.2 进程与线程

| 进程 | 主要线程与职责 |
| --- | --- |
| `rocosDualArmMain` | 现有左右臂控制循环、RCI UDP、HTTP 和诊断服务 |
| `rocos_robot_controller` | C++ 协调器、调度器、组级监控、状态聚合、DDS 收发和两条独立 RCI 线程 |
| `rocos_hand_node --side left` | G20 的独立收发、状态缓存、触觉与诊断 |
| `rocos_hand_node --side right` | RH56E2 的独立收发、写入确认、状态缓存与诊断 |
| `rocos_camera_node` | 图像采集、设备时钟映射、RGB-D 配对与标定 |
| `rocos_recorder` | 多路缓存、原始数据落盘和 episode 管理，导出可离线运行 |
| 策略或遥操作进程 | 获取观测、计算动作，通过 SDK 提交 |

两个 RCI 线程共享一份只读轨迹计划，各自跟随本臂的新周期反馈。每次回调只取对应时刻的参考值，并将反馈写入预分配的有界缓冲区。DDS、CAN、推理、文件写入和视频编码由其他线程处理。缓冲区溢出时记录丢失区间和计数，采集压力不能阻塞伺服。

现有双臂 App 分别管理每臂的控制权与 RCI 会话。整机协调器负责在双臂任务开始前确认两侧均已就绪。若只有一侧成功，撤回本次已取得的资源并报告组任务失败。运行中一侧失效时，按任务配置决定是否联动停止另一侧。

**同步边界**　两条独立 RCI 会话可以共享计划起点，仍需测量各自主站周期、指令应用偏差和实际运动偏差。双臂共同搬运、闭链约束等任务需要单独定义容差。若要求严格同周期执行，应评估在 `rocos-app` 内部增加同步机制。

## 3. 多频率执行与可替换手节点

### 3.1 建议起测频率

| 数据或执行路径 | 起测频率 | 调度依据 |
| --- | ---: | --- |
| 每臂底层伺服与 RCI | 1 kHz | App 新周期反馈，名义周期 1 ms |
| 左 G20 目标与位置反馈 | 各 20 Hz | 同一设备串行收发，分别统计读写耗时 |
| 右 RH56E2 目标与位置反馈 | 各 20 Hz | 逐通道请求、ACK、超时回读 |
| G20 触觉 | 5–10 Hz | 服从位置读写预算，按分区测量 |
| 温度与诊断 | 1–10 Hz | 根据设备开销配置 |
| 相机 | 30 FPS | 图像曝光或设备采样时间 |
| 整机观测 | 50 Hz | 各路最近有效样本，附来源时间与年龄 |
| 模型推理 | 异步 | 独立统计推理间隔和端到端延迟 |
| 策略动作与训练帧 | 首版各 20 Hz | 每个动作区间 50 ms，后续可分别配置 |

G20 现有实现每次发送后等待 3 ms。整手写入五帧，整手位置读取再查询五次，两者合计已有约 30 ms 等待，另有设备响应和调度开销。20 Hz 周期共 50 ms，触觉和诊断可用的余量需要实测。RH56E2 的写入确认、逐通道读回和超时也会影响可用频率。详见 [G20 传输实现](../../drivers/hands/g20/g20_left/transport.py) 和 [RH56E2 写入与读回](../../drivers/hands/rh56e2/src/main.cpp)。

### 3.2 HandNode 职责

每个实例独占一只设备的收发，向上提供统一接口。节点内部由通信接口、控制逻辑和设备驱动三部分组成。

| 接口 | 语义 |
| --- | --- |
| `connect / disconnect` | 管理连接和设备资源 |
| `get_capabilities` | 返回型号、安装侧、通道顺序、单位、范围、标定版本和支持的操作 |
| `get_state` | 返回实测位置、采样时间、有效性、最近选中目标及确认状态 |
| `set_positions` | 按能力描述中的通道顺序提交连续位置目标 |
| `set_speed / set_effort_limit` | 设置设备支持的速度、力或扭矩限制，明确物理含义和单位 |
| `open / close / clear_faults` | 按命令 ID 跟踪离散操作的受理、完成或失败 |
| `get_tactile` | 按能力声明返回触觉区域、矩阵尺寸、单位和采样时间 |

连续位置流在节点周期内取最新的有效目标。抓取、释放和复位采用独立的可确认命令，避免被下一条位置更新覆盖。设备重连后重新读取能力、校验配置并清理旧目标。断流时手应维持夹持、停止运动还是释放，由任务和设备能力共同决定。

写入结果要区分已接收、已提交总线、设备已确认、实际到位。G20 当前能报告发送结果，RH56E2 支持 ACK 或寄存器回读。多帧部分成功时，保留已提交或已确认的通道信息，重新读取现场状态后再决定后续动作。

### 3.3 设备配置示意

```yaml
robot:
  name: rocos_dual_arm
  profile: g20_left_rh56e2_right

arms:
  left:  {driver: rocos_rci, dof: 7, control_hz: 1000, udp_port: 8081}
  right: {driver: rocos_rci, dof: 7, control_hz: 1000, udp_port: 8083}

hands:
  left:
    driver: linkerhand_g20
    side: left
    interface: can0
    can_id: 0x28
    command_hz: 20
    state_hz: 20
    tactile_hz: 5
  right:
    driver: inspire_rh56e2
    side: right
    interface: can1
    can_id: null
    command_hz: 20
    state_hz: 20

recording:
  fps: 20
  format: lerobot_v3
  save_raw: true
```

示例假设两只手各用一个 CAN 接口。现有 RH56E2 文档中的 ID 1 来自左手验证。右手的实际 ID、通道方向和限位仍需核对，`null` 表示待配置，真机启动时应拒绝缺失的 ID。参见 [手驱动说明](../../drivers/hands/README.md)。

### 3.4 换手与动作映射

驱动层保留厂商数据。设备层给出有效通道及范围。模型层通过映射器选择归一化位置、弧度、手势或抓取协同变量。建议首版评估归一化有效位置，并保存原始刻度、每个通道的正方向及映射版本。

换手时重新生成能力描述，核对侧别、顺序、范围和标定。即使新旧设备维度相同，也要验证动作含义。若训练特征的维度或语义发生变化，应切换数据集配置并重新校验策略兼容性。

## 4. 模型输入与动作调度

### 4.1 五个核心对象

| 对象 | 建议内容 |
| --- | --- |
| `RobotCapabilities` | 硬件配置版本、设备清单、关节名和顺序、单位、范围、坐标系、支持的动作空间 |
| `RobotObservation` | 观测 ID、整机时间、各设备实测值、来源时间、年龄、有效性和图像引用 |
| `RobotAction` | 会话、动作 ID、序号、关联观测、动作空间、期望执行时间、有效期和目标 |
| `RobotActionChunk` | 会话、片段 ID、序号、关联观测、起始时间、步长、过期时间、更新方式及动作序列 |
| `RobotStatus` | 控制权、任务与设备状态、最近受理和应用的动作、轨迹覆盖截止时间、故障和停止原因 |

首版建议采用关节绝对位置目标。后续若支持末端位姿，需要一并约定参考坐标系、工具、姿态表示、逆解连续性和不可达处理。

### 4.2 两类输入共用时间轴

- **单目标**　输入形状为 `(36,)`。在线轨迹生成器从当前参考位置、速度和加速度过渡到新目标。目标到达间隔不固定，需单独约定到达时间、最大有效期和超时动作。
- **动作序列**　输入形状为 `(N, 36)`。每行对应一个动作区间。以 50 ms 为步长时，16 行覆盖 800 ms。模型可以在执行当前片段时异步预测下一段。

双臂与双手共用计划时间。双臂按各自的伺服周期插补。手节点在各自周期选择当前有效目标。对抓取、交接等任务，还要使用事件条件。例如双臂接近目标、双手闭合、确认夹持后，协调器才允许进入抬升阶段。若设备无法提供夹持证明，任务应声明替代观测或失败处理。

### 4.3 迟到、乱序与轨迹拼接

以 50 ms 动作区间为例，假设 100 ms 的观测产生一个从 100 ms 开始的片段，结果在 180 ms 到达。建议已经开始的区间继续使用原计划。

| 区间起点 | 新片段 | 调度结果 |
| ---: | --- | --- |
| 100 ms | B0 | 已执行，丢弃 |
| 150 ms | B1 | 当前区间已开始，保留原计划 |
| 200 ms | B2 | 首个候选接入点，检查剩余时间和拼接可行性 |
| 250 ms | B3 | 若通过校验，继续执行新片段 |

以上规则适用于按时间索引的绝对目标。增量动作必须先明确相对基准与累计方式，避免跳过旧行后改变后续动作的物理含义。

接收片段时校验会话、配置版本、序号、时间范围、维度、有限值和设备限制。滚动替换只改写未来可修改区间。顺序追加则检查是否存在时间缺口。新片段无法连续衔接时保留原有可执行计划，并报告拒绝原因。插补需满足位置、速度、加速度连续性及逐关节跃度限制。

异步预测和轨迹拼接可以先在执行器侧实现。对支持相应条件输入的模型，后续可评估 [LeRobot Real-Time Chunking](https://huggingface.co/docs/lerobot/en/rtc)。

### 4.4 缓存不足与组级停止

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> READY: 设备就绪
    READY --> BUFFERING: 收到动作
    BUFFERING --> RUNNING: 满足执行条件
    RUNNING --> LOW_BUFFER: 轨迹余量不足
    LOW_BUFFER --> RUNNING: 新计划及时接入
    LOW_BUFFER --> BRAKING: 达到制动边界
    RUNNING --> BRAKING: 停止请求或控制权失效
    BRAKING --> HOLD: 已确认静止
    HOLD --> BUFFERING: 重新授权并提交新计划
    RUNNING --> FAULT: 设备故障
    LOW_BUFFER --> FAULT: 设备故障
    BRAKING --> FAULT: 停止失败
    FAULT --> READY: 故障解除并重新确认就绪
```

以覆盖 500 ms 的序列为例，可先在剩余 250 ms 时请求下一次推理，在剩余 150 ms 时预警。正式阈值依据推理与传输延迟分布、动作拼接开销、实际运动状态和可用制动距离确定。调度器需在双臂仍可受控停止时启动制动。单目标模式单独检查目标有效期，避免把正常到点误判为片段缺失。

| 异常 | 主要处理模块 | 处理原则 |
| --- | --- | --- |
| 模型断流 | 动作调度器 | 监控剩余有效时间，提前制动，清除旧任务，恢复后重新建立计划 |
| RCI 丢包或反馈停滞 | RCI 客户端与底层 App | 保留现有通信保护，向协调器报告本臂状态 |
| 一侧设备故障 | 整机协调器 | 共同搬运等耦合任务联动停止，独立任务按资源范围处置 |
| 手部通信中断 | HandNode 与协调器 | 标记反馈失效，阻止依赖抓取成功的后续步骤 |
| 采集积压 | Recorder | 记录丢帧和缺失时间段，按质量规则结束或标记 episode |

## 5. DDS 通信与 SDK

### 5.1 逻辑通信接口

下表列出拟议的业务路径。正式地址沿用 `rocos/v1/{namespace}/...` 规则，Topic、Service 和版本号由业务协议集中维护。相机实例可使用独立 namespace，具体类型沿用 [相机协议草案](../../protocols/camera/README.md)。

| Topic 逻辑路径 | 数据流 | 建议行为 |
| --- | --- | --- |
| `robot/action`、`robot/action_chunk` | 策略或遥操作 → 协调器 | 异步提交，会话校验、有效期检查和执行结果追踪 |
| `robot/state`、`robot/status` | 协调器 → SDK 和界面 | 整机观测与运行状态分别发布 |
| `arms/{side}/state` | 机械臂执行器 → 订阅方 | 频率可配置，带周期号和源时间 |
| `hands/{side}/command` | 调度器 → 对应手节点 | 连续位置取最新有效目标 |
| `hands/{side}/state`、`hands/{side}/tactile` | 手节点 → 状态聚合与采集 | 位置与触觉各自采样，独立标记有效性 |
| `cameras/{name}/color`、`cameras/{name}/depth` | 相机 → 视觉与采集 | 保存帧号、配对关系、标定版本和采样时间 |
| `robot/events` | 协调器 → 订阅方 | 故障、任务转换、设备重连和停止事件 |

Service 负责能力查询、控制权申请与释放、使能、下使能、复位、停止、切换模式和采集管理。请求受理与运动完成分别报告。超时后按动作 ID 查询结果，防止重复执行。停止请求需要在普通指令队列已满时仍能处理。

现有 `rocos_comm` 主要提供 C++ 接口。Python SDK 和 G20 节点接入 DDS 的路径仍待选择，可评估 C++ 绑定或独立适配进程。评审时需同时考虑部署成本、故障隔离和时间戳传递。

### 5.2 SDK 使用示意

以下伪代码展示拟议调用方式。单目标循环与序列循环是两种可选运行模式。

```python
from rocos import Robot

robot = Robot("config/robots/dualarm.yaml")
robot.connect()
caps = robot.get_capabilities()
robot.enable()

# 单目标模式，例如遥操作示教
robot.recording.start(task="Pick up the bottle", fps=20)
while teleoperator.active:
    observation = robot.get_observation()
    action = teleoperator.get_action()
    robot.send_action(action, observation_id=observation.id)
robot.recording.stop()
robot.recording.save_episode()
```

```python
# 动作序列模式，执行器在等待预测时继续消费已有计划
while robot.running:
    observation = robot.get_observation()
    actions = policy.predict_chunk(observation)
    robot.send_action_chunk(
        actions,
        dt=0.05,
        observation_id=observation.id,
        observation_time=observation.timestamp,
    )
```

SDK 还可提供按设备访问的 `robot.left_arm.move_joints()`、`robot.right_hand.open()` 等操作。单设备和整机指令共用控制权仲裁，避免多个入口同时覆盖同一设备的目标。

## 6. 时间同步与数据采集

### 6.1 统一时间基准

每条设备样本记录设备 ID、序号、源采样时间、接收时间、时钟域和有效性。动作额外记录观测 ID、推理开始与结束、计划执行时间、过期时间，以及能从设备得到的实际应用序号或时间。

单机用单调时钟调度。不同设备、不同 RCI 会话的源时间需映射到共同时间轴，保留原始值和映射误差。跨机部署时可评估 PTP。若设备没有可用的源时间，明确标注使用主机接收时间估计。

例如在整机时间 100 ms 取观测时，左臂最近样本为 100 ms，右臂为 99 ms，左手为 80 ms，右手为 92 ms，相机为 96 ms。相应样本年龄为 0、1、20、8、4 ms。首版建议选择采样时刻之前且当时已经收到的最新有效观测，避免训练时意外使用未来信息。反馈过期时标记失效，关键设备缺失则分段或剔除。

### 6.2 原始记录与训练导出

先保留各设备原始时间序列，再按任务要求离线导出。这样后续可以重新选择训练频率、关节或末端动作表示、相机时间偏移和触觉特征。

```text
recordings/session_000001/
├── metadata.json
├── robot_config.yaml
├── calibration/
├── arms/
│   ├── left.parquet
│   └── right.parquet
├── hands/
│   ├── left.parquet
│   ├── right.parquet
│   └── left_tactile.parquet
├── actions/
│   ├── policy.parquet
│   └── scheduled.parquet
├── cameras/
│   ├── front.mp4
│   └── front_timestamps.parquet
└── events.parquet
```

机械臂原始记录建议包含周期号、`q`、`dq`、`tau`、`q_d`、`q_cmd`、`tau_cmd`、`applied_message_id`、输出有效性和可用的 TCP 位姿。手部保留原始命令、读回、确认结果、故障和可用的触觉数据。视频配套帧时间索引，深度可按需单独保存原始精度和单位。

RCI 客户端会跳过积压的旧反馈。若要求逐周期完整保存 1 kHz 数据，需要评估在 App 侧增加独立采集缓冲区，通过周期序号核对缺失率。仅订阅整机最新状态无法恢复全部历史周期。

### 6.3 左 G20、右 RH56E2 的训练特征

首版按两臂和两手的位置组成 36 维向量。以下下标从 0 开始，`observation.state` 和 `action` 使用相同通道顺序。

| 下标 | 设备 | 维度 | 原始表示 |
| --- | --- | ---: | --- |
| 0–6 | 左臂 | 7 | 本臂关节顺序，rad |
| 7–13 | 右臂 | 7 | 本臂关节顺序，rad |
| 14–29 | 左 G20 | 16 | 取 SDK 下标 0–10、15–19，设备刻度 0–255 |
| 30–35 | 右 RH56E2 | 6 | 拇指侧摆、拇指弯曲、食指、中指、无名指、小指，设备刻度 0–1000 |

G20 的 SDK 下标 11–14 为预留字段，在驱动层按协议处理。16 表示当前映射中的有效位置字段数。归一化方案和手指开合方向需要在训练与部署两端保持一致。可选特征包括双臂速度和力矩各 14 维、两只手的反馈年龄及有效性、前视与腕部图像和触觉数据。

| 数据层次 | 用途 |
| --- | --- |
| `policy_action` | 记录模型或遥操作原始输出，包含被后续预测替换的动作 |
| `scheduled_action` | 记录调度器选中、通过约束检查的目标 |
| `applied_action` | 依据实际可获得的应用序号、控制输出或设备确认关联，未知时显式标记 |
| `observation.state` | 记录观测时刻可获得的真实反馈 |

训练标签 `action` 应与部署时策略承担的动作空间和时间步长一致。建议先评估使用每个策略区间的已选目标，另存慢速手节点实际采用的目标。这样可以识别同一个手目标跨多个训练帧保持的情况。回放前核对设备配置、标定版本、单位和初始状态。

### 6.4 LeRobotDataset v3

采用官方写入器生成本地数据集。固定帧率导出前先完成多路对齐，保留源时间与样本年龄用于追溯。每个 episode 绑定任务描述、设备配置和有效区间。写完重新加载，核对帧数、时间步长、向量顺序、动作配对和图像对应关系。

```text
datasets/rocos_dual_arm_pick/
├── meta/
│   ├── info.json
│   ├── stats.json
│   ├── tasks.parquet
│   └── episodes/
├── data/chunk-000/file-000.parquet
└── videos/
    ├── observation.images.front/
    ├── observation.images.left_wrist/
    └── observation.images.right_wrist/
```

具体文件分片与元数据由选定版本的写入器管理。格式参考 [LeRobotDataset v3 官方文档](https://huggingface.co/docs/lerobot/lerobot-dataset-v3)。

## 7. 建议的仓库布局

下图描述目标布局，按需逐步建立。已有 `comm/` 和 `interfaces/` 继续处理通用通信与内部服务信封。

```text
rocos-dual-arm/
├── comm/
├── interfaces/
├── protocols/      # common、arm、hand、camera、robot、recording
├── drivers/        # hands/{g20,rh56e2,mock}、cameras/realsense
├── nodes/          # hand、camera、recorder 进程入口
├── controller/     # coordinator、arm_executor、action_scheduler
│                   # trajectory、state_aggregator、safety
├── recording/      # raw、synchronization、lerobot、replay
├── sdk/            # cpp、python
├── config/         # robots、hands、cameras、recording
├── launch/
├── examples/       # control、teleoperation、policy、recording、replay
├── tests/
├── scripts/
├── cmake/
└── docs/
```

## 8. 开发与验收顺序建议

| 阶段 | 交付内容 | 验收重点 |
| --- | --- | --- |
| P0 | 整机架构、五个核心对象和时间契约 | 用同一条示教记录解释观测、目标、设备应用与反馈的关联 |
| P1 | HandNode、G20、RH56E2 和虚拟手 | 独立读写、错设备拒绝、超时和部分成功处理，测量读写延迟分布 |
| P2 | 双臂 RCI 执行器 | 验证 1 kHz 周期分布、丢周期、左右应用时间差和单侧故障 |
| P3 | 轨迹缓存与调度 | 注入推理抖动、迟到、乱序和断流，验证轨迹衔接与制动 |
| P4 | 整机协调器 | 验证单目标、动作序列、抓取确认及组级停止 |
| P5 | 原始记录 | 核对时间戳、丢帧统计、录制负载对控制周期的影响 |
| P6 | LeRobot 导出与回放 | 官方加载器读回，核对 36 维通道、帧率、动作和观测配对 |
| P7 | 相机与遥操作 | 完成带图像的示教 episode，测量视觉与关节时间偏差 |
| P8 | 模型部署 | 在代表性推理延迟下评估缓存余量、任务表现与恢复行为 |

## 9. 下一轮讨论清单

| 优先级 | 需要决定的问题 | 影响 |
| --- | --- | --- |
| 1 | 首版覆盖双臂独立动作、共同起步，还是要求共同搬运时保持相对位姿？允许多大时间差和位姿误差？ | 决定协调器放在 RCI 客户端还是需要深入底层控制器 |
| 2 | 单目标表示到达点还是下一步参考？动作序列首行按观测、计划起点还是接收时间对齐？ | 决定迟到处理、插补和训练标签 |
| 3 | 两只手向策略暴露原始刻度、归一化位置还是标定后的物理量？换手后如何判断配置兼容？ | 决定动作映射与训练数据复用范围 |
| 4 | 模型断流、单侧故障、抓取反馈失效时，哪些设备联动停止，手如何处理正在夹持的物体？ | 决定组级状态机与恢复条件 |
| 5 | 是否要求完整保存每个 1 kHz 周期？训练首版按多少 FPS，对各设备允许多旧的反馈？ | 决定采集位置、吞吐预算与数据质量门限 |
| 6 | 首版单机还是跨机部署？Python 节点如何接入现有 C++ 通信库？ | 决定时钟映射、SDK 绑定与进程边界 |
