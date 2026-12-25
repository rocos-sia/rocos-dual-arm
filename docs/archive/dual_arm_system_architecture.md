> 历史资料，保留旧版设计或验证结果。当前实现、协议与启动方式请看[整机架构](../dual_arm_system_architecture.md)。

# ROCOS 双臂双手整机架构与 100 Hz 手控验证方案

> 当前部署配置为左 L20 V10、右 RH56E2，每只手独立 50 Hz 控制、30 Hz 读回。本文的 100 Hz 仍是探索目标。以 [节点说明](../../nodes/README.md)、[设备协议](../../protocols/device/README.md) 和 [SDK](../../sdk/README.md) 为准。

**评审稿 v0.2 · 2026-12-25 · `rocos-dual-arm`**

**工程进度**　独立设备路径已进入仿真验证，现可构建双臂节点、两个模拟手实例和独立 DDS 客户端。参见[启动方式](../../nodes/README.md)、[当前设备契约](../../protocols/device/README.md)和[本轮验证记录](../device_nodes_validation.md)。双手 C++ SDK 和 SocketCAN 后端已接入，正式节点仍待双手实机验收。整机模式已实现同机仿真版，当前可调用接口以 [Robot v1](../../protocols/robot/v1/WholeBody.idl)、[C++ 与 Python 示例](../../examples/robot_control/README.md)及[实测记录](robot_control_validation.md)为准。以下拟议接口和频率目标仍保留供评审。第 11 节保留引入设备节点前的基线。

本稿汇总设备节点、整机协调器（Coordinator）与 SDK 的调用关系，以及双臂双手控制、遥操作、模型推理、回放和 LeRobot 采集方案。当前设备组合为两条七轴机械臂、左手 L20 V10（G20 分指协议）、右手 RH56E2。

**设备节点管理设备和最终写权限，Coordinator 管理跨设备任务，SDK 为应用提供统一入口。** 独立模式允许 SDK 直连设备节点。整机模式由 Coordinator 统一申请所需设备并协调执行。两种模式复用同一批节点、消息定义和控制权检查。

| 状态 | 范围 |
|---|---|
| 已确定 | v4 独立维护单臂基础库，dualarm 独立组合两臂，本仓库负责整机。支持独立与整机两种调用方式。两只手目前均采用 50 Hz 控制、30 Hz 采样 |
| 已有实现 | C++ Fast DDS 基础通信、相机 IDL 草案、两套独立 SocketCAN 驱动、混合动作离线示例。相邻 dualarm 工作区已完成双臂 StreamingServo 仿真复测 |
| 建议设计 | 三个设备节点、按资源申请控制权、100 Hz 整机调度、Python/C++ 业务 SDK、状态聚合与采集。本文接口、消息名和 YAML 均为设计示例 |
| 仍需验证 | 两手实际写入和反馈上限、右手标定、超时处置、多设备停止策略、跨机时间误差、硬实时与实机安全 |

本文更新了[早期控制与采集讨论稿](dual_arm_control_and_recording.md)中的执行路径。低频遥操作与策略输入使用 StreamingServo，由 v4 生成每臂参考轨迹。上层双 RCI 线程和重复插补不纳入这条路径。早期手控 20 Hz 建议保留为起测点。

## 1. 仓库与进程边界

| 层次 | 维护位置 | 职责 |
|---|---|---|
| 单臂控制 | `rocos-app` 的 `v4` 分支 | 单臂 Robot、控制循环、Ruckig、关节约束、通信保护、标准单臂入口和 SDK |
| 双臂执行 | `rocos-app` 的 `dualarm` 分支 | 链接已安装的 v4 库，在 `rocosDualArmMain` 内管理两个 Robot，提供分侧与成对控制、联停、状态及双臂 SDK |
| 整机运行 | `rocos-dual-arm` | DDS 设备节点、资源仲裁、任务调度、状态、统一 SDK、数据记录和导出 |
| 仿真与应用 | `rocos-mujoco`、可视化和模型项目 | 仿真主站、场景、操作界面、模型训练与推理 |

第一版建议同机多进程部署。完整控制需要一个双臂 App、一个双臂节点、两个手节点、一个 Coordinator 和应用客户端。相机与采集按需启动。运行双臂 App 时，无须再启动两个单臂 `rocosAppMain`。

```mermaid
flowchart TB
    T["遥操作 / 策略 / 数据回放"] --> RC["RobotClient"]
    U["独立调试"] --> DC["DualArmClient / HandClient"]
    RC -->|DDS 整机任务| C["Coordinator"]
    C -->|DDS 设备命令| A["DualArmNode"]
    C -->|DDS 设备命令| L["LeftHandNode"]
    C -->|DDS 设备命令| R["RightHandNode"]
    DC -->|DDS 独立控制| A
    DC -->|DDS 独立控制| L
    DC -->|DDS 独立控制| R
    A <-->|本机双臂 SDK| APP["rocosDualArmMain"]
    APP --> AL["左臂 v4"]
    APP --> AR["右臂 v4"]
    L <-->|SocketCAN| G["左 G20"]
    R <-->|SocketCAN| H["右 RH56E2"]
    A -.-> F["DDS 设备反馈"]
    L -.-> F
    R -.-> F
    CAM["CameraNode"] -.-> F
    F -.-> C
    F -.-> DC
    C -.->|整机观测| RC
    F -.-> REC["Recorder"]
    C -.->|动作与事件| REC
    REC --> DS["离线对齐与 LeRobot 导出"]
```

图中同一设备的两条控制路径互斥。观察者可以并行订阅。第一版将 DualArmNode 和双臂 App 放在同一主机，沿用已验证的本机 Streaming 通道。模型进程后续可以跨机通过 DDS 访问上层服务。

## 2. 谁调用谁

| 使用场景 | 调用链 | 最小启动范围 |
|---|---|---|
| 单独调试左手 | 应用 → HandClient → LeftHandNode → G20 | 左手节点、客户端 |
| 单臂或双臂调试 | 应用 → DualArmClient → DualArmNode → 双臂 SDK → 双臂 App | 双臂 App、双臂节点、客户端及对应设备或仿真主站 |
| 整机任务 | 应用 → RobotClient → Coordinator → 所需设备节点 | Coordinator、客户端及所选节点和依赖 |
| 只读监控与采集 | 设备状态 → 观察者、聚合器或 Recorder | 所需数据源及订阅者，无写租约 |

独立模式支持单手、单臂、左右臂独立异频以及双臂成对控制。调用方负责自己的任务流程。整机模式增加共同时间轴、跨设备条件和组级故障处理。协调器可以只申请左臂和左手，其他无冲突资源仍可独立使用。

### 2.1 独立模式

```mermaid
sequenceDiagram
    participant S as HandClient
    participant N as LeftHandNode
    participant H as G20
    S->>N: 查询能力并申请控制权
    N-->>S: 节点实例、租约和有效期
    S->>N: 携带租约、序号和有效期的位置目标
    N->>H: 按设备周期提交有效目标
    H-->>N: 位置读回
    N-->>S: 发布实际反馈及最近写入进度
    S->>N: 请求停止
    N-->>S: 返回处置结果及终态
    S->>N: 释放控制权
```

### 2.2 整机模式

```mermaid
sequenceDiagram
    participant S as RobotClient
    participant C as Coordinator
    participant A as DualArmNode
    participant L as LeftHandNode
    participant R as RightHandNode
    S->>C: 申请四个资源
    C->>A: 申请两臂并准备成对会话
    C->>L: 申请左手
    C->>R: 申请右手
    A-->>C: 双臂准备结果
    L-->>C: 左手准备结果
    R-->>C: 右手准备结果
    alt 所有必需设备均已就绪
        C-->>S: 任务会话就绪
        S->>C: 提交动作 100
        par 同一动作标识
            C->>A: 双臂成对目标
        and 左手
            C->>L: 左手位置目标
        and 右手
            C->>R: 右手位置目标
        end
        A-->>C: 两臂提交进度与反馈
        L-->>C: 左手反馈与确认程度
        R-->>C: 右手反馈与确认程度
        C-->>S: 整机观测和动作进度
    else 任一必需设备失败
        C->>C: 取消准备并逐项回收已取得的资源
        C-->>S: 返回失败设备及回收状态
    end
```

实际启动应先预留全部资源，再检查配置、使能状态和反馈，最后开启有首帧期限的 Streaming 会话。全部就绪前禁止下发任务目标。各设备共享动作标识，但 DDS 消息到达、设备写入和物理到位分别发生，跨设备执行可能部分成功。

## 3. 设备节点和控制权

### 3.1 四个逻辑资源，三个节点

| 资源 | 权威节点 | 约束 |
|---|---|---|
| `left_arm`、`right_arm` | DualArmNode | 分侧各自授权。成对控制同时占用两侧，与任一分侧写者互斥 |
| `left_hand` | LeftHandNode | 独占左 G20 的驱动连接及接收队列 |
| `right_hand` | RightHandNode | 独占右 RH56E2 的驱动连接及接收队列 |

每个节点提供 `get_capabilities`、`get_state`、`subscribe_state`、`acquire_control`、`heartbeat`、`release_control`、`send_target`、`stop` 和 `reset_fault`。使能、触觉、速度和力阈值等按设备能力开放。双臂节点分别维护两侧状态和组关系。

```mermaid
stateDiagram-v2
    [*] --> Disconnected
    Disconnected --> Initializing
    Initializing --> Ready: 配置和反馈有效
    Initializing --> Fault: 初始化失败
    Ready --> Reserved: 授权
    Reserved --> Running: 开始执行
    Running --> Stopping: 停止或超时
    Stopping --> Reserved: 已停止且租约有效
    Stopping --> Ready: 已停止且旧租约失效
    Reserved --> Ready: 释放
    Running --> Fault: 设备故障
    Stopping --> Fault: 无法确认停止
    Fault --> Ready: 恢复并重新验证
    Fault --> Disconnected: 连接失效
```

### 3.2 租约、切换与冲突

1. 每个资源只允许一个有效写者。独立模式的写者是设备客户端，整机模式的写者是 Coordinator。只读订阅不占用控制权。
2. 写命令携带目标实例、租约代次、会话、资源、序号和有效期。设备节点在接收和实际选用目标时校验，拒绝旧会话、乱序、过期、越权和不兼容配置。
3. 已被占用时返回 `CONTROL_BUSY` 和可公开的持有者信息。禁止静默抢占，不向观察者暴露控制令牌。组合申请按固定资源顺序进行，失败只回收本次已取得的授权。
4. 模式切换依次停止接收旧任务、清空未来目标、确认设备处置、释放旧租约、重新申请、读取当前反馈、建立新会话。无需重启节点。停止未确认时保留故障或未知状态，禁止直接交接。
5. 应用失联时 Coordinator 对任务进行处置。Coordinator 失联时设备节点独立执行本地保护。设备重启生成新实例，旧命令和旧授权失效，禁止自动续跑。
6. 业务租约、底层 App 租约、目标有效期和反馈新鲜度分别检查。DDS 发现状态和心跳只说明连接或租约状态，不能延长旧运动目标的有效期。

DualArmNode 持有两层会话映射。上层 DDS 授权对应底层双臂 SDK 管理的控制权和 Streaming 会话。上层失效时应立即请求对应的底层停机、核对状态并回收资源。生产部署应限制绕过节点直接写 App 或手驱动的路径，避免独立 CLI 与节点争用设备。

## 4. DualArmNode 与 StreamingServo

双臂节点复用已安装的 `rocos::dualarm`，通过 `find_package(rocos_dualarm CONFIG REQUIRED)` 引入。SDK 负责底层管理请求、心跳与 UDP 数据发送。节点处理 DDS 校验、控制权映射、分侧或成对调用、状态转换和异常上报。

| 路径 | 执行方式 | 结束条件 |
|---|---|---|
| 独立单臂或异频双写 | 每侧一个会话，调用 `sendJointTarget()` | 建议按侧等待本会话末序号，再停止并确认终态。现有示例直接 stop 有丢末帧风险 |
| 成对双臂 | 两侧相同正序号、共同采样时间，分别给绝对关节位置和可选速度，调用 `sendPair()` | 正常结束调用 `finishPair()`，核对 `final_applied`、`stopped`、`normal_stop_confirmed` |
| 故障或断流 | 立即停止继续写入，调用 `stop()` 并核对 `waitStopped()` 和停止原因 | 跳过正常末帧等待，不能把超时停机计作任务成功 |

左右臂各用一个 `StreamingObserver`。通过 `readPair()` 检查会话、新鲜度、有效位及错误。正常结束默认最多等 50 ms 观察末帧，随后请求停止并以 3 s 轮询预算复核终态。通信失败需要独立核查。提交只表示当周期参考输出已提交。需要到位的任务还应检查实测位置、速度、容差和持续时间。

双臂 App 先校验完整目标，再成对放行，上一对双方提交后才允许发布下一对。一侧已提交而另一侧超过 5 ms 未提交时触发组内联停。已提交的指令无法回滚。两臂各自规划，不保证同周期或同时到达，也未提供闭链协调和双臂避碰。

### 4.1 本地 HTTP 管理草案

下表记录已测试的本地行为。上次核对时 Apifox 默认分支未收录双臂与 Streaming 路由，未在线发布。HTTP 管理会话和读取状态，连续目标走 SDK 数据通道。

| 方法 | 路径 | 用途 |
|---|---|---|
| GET | `/api/arms` | 发现控制库版本、两臂及 Streaming 能力 |
| GET | `/api/arms/pair/robot/info` | 读取两侧关节顺序与控制器信息 |
| GET | `/api/arms/pair/robot/state` | 获取同一 App 两侧的独立状态快照，Streaming 关闭时可读 |
| POST | `/api/arms/pair/robot/streaming/start` | 以同一客户端的两份租约建立组会话 |
| GET | `/api/arms/pair/robot/streaming/status` | 查看组会话、双方提交进度、采样时间差和停止原因 |
| POST | `/api/arms/pair/robot/streaming/stop` | 按组会话请求停止。响应是即时快照，继续轮询终态 |

状态读取不要求写租约。需要精确保留 64 位实例号和会话号。正常停止应核对 `same_group`、本地会话、`complete_seq == pair_seq == 本地最后发送序号` 和 `normal_stop_confirmed`。服务端无法知道未到达或被拒收的最后一帧。独立模式不能借用组停止接口。

v4 内部按名义 1 ms 周期使用 Ruckig。上层不重复生成 1 kHz 轨迹，也不叠加旧伺服链路的滤波和逐项限幅。设备约束校验、反馈保护及制动保护继续保留。传统 RCI 留给能够按周期持续供点的客户端。本方案不修改阻抗控制器，也不把位置 Streaming 的验证扩大到阻抗目标或力矩控制。

## 5. 两只手独立运行，分别验证 100 Hz

两只手采用统一 HandNode 业务契约，各自拥有常驻进程、驱动适配器和 CAN 接收队列。左 G20 保留现有 Python 实现，可通过 C++ DDS 绑定或本地桥接接入。右 RH56E2 复用 C++ 驱动库，将现有 CLI 中的事务管理整理成可持续运行的接口。控制周期内不反复启动 CLI。

```mermaid
flowchart LR
    RX["DDS 接收及校验"] --> SLOT["最新有效位置目标"]
    SLOT --> SCHED["设备调度器<br/>目标周期 10 ms"]
    CMD["抓取 / 释放 / 复位"] --> SCHED
    SCHED --> IO["单一 CAN 收发模块"]
    AUX["触觉与诊断任务"] --> IO
    IO <--> DEV["一只手"]
    IO --> CACHE["反馈缓存与通道确认记录"]
    CACHE --> TX["DDS 状态发布"]
    WATCH["本地超时和故障监控"] --> SCHED
```

| 任务 | 试验目标 | 处理原则 |
|---|---|---|
| DDS 接收 | 异步 | 校验租约、序号、范围和过期时间，连续位置只保留最新有效目标 |
| 控制调度 | 100 Hz | 每 10 ms 选择目标，记录计划时刻、实际开始和超期 |
| CAN I/O | 事件驱动 | 串行管理同设备的多帧写、回包匹配、超时和确认。避免多线程争抢接收队列 |
| 整手实测位置 | 尝试 100 Hz | 写入与读回频率分开配置，记录第一与最后通道采样时间 |
| 状态发布 | 目标 100 Hz | 明确当前反馈年龄及是否为新样本。重复发布缓存不计入有效读回频率 |
| 触觉与诊断 | 触觉先试 10 Hz，视余量扩至 50 Hz。诊断 1～10 Hz | 分区采集、限制带宽，优先保障位置控制、关键反馈和故障处置 |

连续目标可以合并。已开始的多帧写入应保持同一动作版本，正常情况下不在一组帧中途切换目标。部分失败应记录逐通道结果、读取现场状态并按任务策略恢复。抓取、释放、复位等离散操作有独立命令 ID 和终态，禁止被新的连续目标覆盖。

### 5.1 两套驱动的时间预算

**100 Hz 每周期只有 10 ms。** 以下为代码分析，尚未验证两只实手的持续控制能力。

| 项目 | 左 G20 | 右 RH56E2 |
|---|---|---|
| 当前入口 | Python `G20Left` | C++ `rh56e2_driver` 与 CLI |
| 整手命令 | 20 槽中 16 个有效，按五指拆分为五帧 | 六路位置逐通道处理 |
| 当前确认 | 发送完成表示已提交 SocketCAN | 默认逐路等待 ACK。ACK 超时后尝试读取写入寄存器 |
| 写入预算 | 当前每帧固定等待 3 ms，五帧至少 15 ms，现有路径无法持续 100 Hz 整手写 | 六次写事务平均每次仅约 1.67 ms，尚未扣除调度开销 |
| 整手读写预算 | 位置查询再发五帧，读写固定等待至少 30 ms，另有设备应答和系统调度 | 若再逐路读六次实际位置，十二次事务平均每次约 0.83 ms |

G20 先确认 3 ms 间隔的协议依据、固件支持的最短间隔、批量模式和主动上报能力。未验证前保留现有间隔。仅改用 C++ 或提高发布频率不能消除现有等待。

RH56E2 当前 CLI 默认单事务超时 100 ms，整条命令总超时 2000 ms。需评估常驻连接、单周期截止时间和超时回读安排。ACK 丢失时先核实原写入，避免盲目重发。仅入发送队列的模式不能用于证明设备确认率。现有实机记录来自左手，右手 CAN ID、通道方向、限位及标定必须重新核对。

驱动依据见 [G20 传输](../../drivers/hands/g20/g20_left/transport.py)、[G20 帧布局](../../drivers/hands/g20/g20_left/protocol.py)、[G20 整手读写](../../drivers/hands/g20/g20_left/controller.py)、[RH56E2 事务处理](../../drivers/hands/rh56e2/src/main.cpp)及[现有实机配置](../../drivers/hands/rh56e2/README.md)。

### 5.2 如何判定 100 Hz 是否可用

每只手单独测试，随后双手并发，最后加入双臂、触觉、相机和记录负载。建议按 20、50、75、100 Hz 逐级加压。分开运行纯写、纯读、写读并发、加入触觉与诊断四种工况。先在模拟或虚拟总线上验证逻辑，再在确认设备身份、通道和安全范围的实机上小幅起测。

| 指标 | 统计依据 |
|---|---|
| 指令接收频率 | 节点接受的不同有效目标序号数 / 实际时间 |
| 整手写入频率 | 完整提交整手全部目标帧的次数 / 实际时间，单独计部分写和覆盖 |
| 设备确认频率 | 所需通道均获得设备确认的次数 / 实际时间，区分 ACK 与寄存器回读。不支持时标为未知 |
| 实际反馈频率 | 全部有效通道都更新的整手样本数 / 实际时间，禁止重复计旧缓存 |
| 时间与可靠性 | 记录周期、整手耗时、反馈年龄的 p50、p95、p99、最大值，以及超过 10 ms、连续超期、丢帧、总线错误和重连次数 |

对每种负载分别给出持续频率和最坏延迟。若某手只能实现 100 Hz 写、50 Hz 新反馈，应按实测能力分别配置和报告。若整手写入本身未达到 100 Hz，应降低执行频率并公开当前限制。虚拟 CAN 测试只能验证协议与错误处理。实机验收时长、容许超期比例、反馈最大年龄及安全降级条件待评审。

## 6. Coordinator 与多频率调度

当前整机仿真版由 `rocos_coordinator` 以 100 Hz 检查计划并发布任务状态。手节点按各自 YAML 以 50 Hz 选取目标、30 Hz 采样。双臂走 StreamingServo，v4 负责参考轨迹。实际字段、时限及联停语义见 [Robot v1](../../protocols/robot/v1/WholeBody.idl)。下列设计表包含尚未实施的扩展。

| 模块 | 主要职责 |
|---|---|
| ResourceManager | 按任务申请、续约、释放资源，处理冲突、回滚和重启 |
| ActionScheduler | 校验单目标及动作片段，维护共同时间轴，按执行窗口分发 |
| StateAggregator | 聚合设备状态、样本时间、有效性和最近提交的动作 ID |
| SafetyManager | 监督设备健康、输入断流、反馈过期、任务联停与停止结果。底层本地保护保持独立 |

### 6.1 时钟与频率

| 环节 | 建议配置或已知条件 |
|---|---|
| 每臂 v4 参考生成 | 名义 1 kHz，仿真实测见第 11 节 |
| 双臂 Streaming 目标 | 已测试 20～100 Hz 变频输入，位置必填，速度可选 |
| 双臂 SDK 状态订阅 | 仿真配置每臂 250 Hz |
| 左手、右手 | 各自尝试 100 Hz 写和 100 Hz 新反馈，独立降频 |
| Coordinator | 初版建议 100 Hz 调度检查，整机观测先试 50 Hz，按任务调整 |
| 策略与遥操作 | 模型异步，遥操作建议从 50～100 Hz 试起 |
| 相机、训练导出 | 相机先试 30 FPS，训练集按任务导出 20 或 30 FPS |

100 Hz 调度表示每 10 ms 检查计划和超时。模型以 20 Hz 输出时，可以出现以下序列。

```text
时间 / ms          0    10    20    30    40    50
模型有效输出        A                             B
调度检查            ✓     ✓     ✓     ✓     ✓     ✓
双臂新目标          A                             B
手节点选取目标      A     A     A     A     A     B
```

手节点可按已验证的设备要求保持或刷新当前目标，必须保留目标的原始有效期。机械臂只在有新有效目标时提交。禁止通过重复旧指令掩盖模型断流。任一侧 CAN 读写、DDS 可靠传输、日志写入或视频编码都不能阻塞机械臂控制循环。

### 6.2 单目标与 Action Chunk

| 对象 | 建议字段 |
|---|---|
| `RobotCapabilities` | 设备和配置版本、关节顺序、单位、范围、标定、支持模式与实测频率 |
| `RobotObservation` | 观测 ID、整机时间、各设备源时间、接收时间、年龄、有效位、图像引用 |
| `RobotAction` | 任务会话、动作 ID、序号、关联观测、目标执行时间、过期时间、目标及速度有效位 |
| `RobotActionChunk` | 片段 ID、序号、观测 ID、起始时间、步长、截止时间、更新方式和动作序列 |
| `RobotStatus` | 资源持有者、当前任务、各设备最近受理和提交的动作、剩余计划时间、故障及停止原因 |

单帧使用绝对位置。新目标可覆盖尚未执行的旧连续目标。片段每行代表一个动作区间，16 行、间隔 50 ms 可覆盖 800 ms。顺序追加检查是否有缺口，滚动替换只修改允许更新的未来区间。接收时检查版本、会话、序号、维度、有限值、范围和时间覆盖。增量动作需要先约定参考状态，不能直接照搬绝对目标的跳帧规则。

例如基于 100 ms 观测生成的片段在 180 ms 才返回。若片段起点为 100 ms、步长 50 ms，则 100 ms 的动作已过期，150 ms 的区间已经开始。保留现有区间，从 200 ms 起检查拼接可行性。无法衔接时保留原有可执行计划并报告拒绝，余量不足时提前受控制动。

设备反馈携带自身序号及其对应的共同 `action_id`。整机动作可以处于部分提交状态。抓取任务按“接近 → 闭合 → 确认夹持 → 抬升”推进。缺少夹持证据时，根据已定义的替代观测或失败策略处理，不能只凭写成功进入抬升。

### 6.3 停止与故障

| 场景 | 设备节点 | Coordinator |
|---|---|---|
| 正常结束 | 确认所需末帧、执行停止、返回设备终态 | 汇总逐设备结果，确认后释放 |
| 模型断流或计划耗尽 | 目标过期后停止采纳旧动作，保留本地超时保护 | 检查计划余量，在无法安全续接前启动停止 |
| 双臂成对会话一侧故障 | 由底层联停两臂并上报具体原因 | 根据任务依赖决定其他设备的处置 |
| 手部部分写入或通信中断 | 标记受影响通道和反馈失效，执行配置好的本地策略 | 阻止后续依赖夹持的动作，必要时停臂 |
| Coordinator 退出或设备重启 | 本地租约到期保护、清理计划、拒绝旧实例指令 | 恢复后重新发现、核实现场、授权，禁止自动续跑 |
| 采集积压 | 控制继续按本地预算运行 | 记录缺失，按质量要求标记或结束 episode |

空载和抓持时的手部故障策略可能不同。保持夹持、停止驱动或释放均需要任务定义和设备能力支持。常规软件停止不能替代实机急停或独立安全回路。

## 7. DDS 业务协议与 SDK

### 7.1 控制流、管理流与状态流

复用 [rocos_comm 通信契约](../communication-contract.md)和 [C++ Node 接口](../../comm/include/rocos/comm/node.hpp)。`comm/` 保持通用，`interfaces/` 只放内部服务信封，机器人业务 IDL 放在 `protocols/`。以下均为逻辑名称。物理 Topic 沿用 `rocos/v1/<namespace>/topics/<name>/v1`，服务地址由通信库映射。最终名称及类型待冻结。

| 逻辑名称 | 方向 | 传输与处理建议 |
|---|---|---|
| `arms/left/target`、`arms/right/target`、`arms/pair/target` | 设备客户端或协调器 → 双臂节点 | 连续 Topic，成对目标使用单条完整消息 |
| `hands/{side}/target` | 设备客户端或协调器 → 手节点 | 连续 Topic，每侧最新有效位置，附动作 ID 和有效期 |
| `robot/action` | RobotClient → Coordinator | 单帧目标，校验控制会话、配置及时间 |
| `robot/action_chunk` | RobotClient → Coordinator | 可靠传输并确认片段受理，检查范围、拼接结果和剩余覆盖时间 |
| `arms/{side}/state`、`hands/{side}/state`、`hands/{side}/tactile` | 设备 → 聚合器、SDK、采集器 | 反馈带实例、源时间、周期、状态有效性及对应动作 |
| `robot/observation`、`robot/health`、`robot/events` | Coordinator → 应用 | 最新观测、健康快照及带序号的可靠事件分别传输 |
| `acquire_control`、`heartbeat`、`release_control`、`get_capabilities` | 控制客户端 → 对应服务端 | 可靠 Service，超时可查询，业务操作按 ID 去重 |
| `enable`、`disable`、`start_streaming`、`reset_fault`、抓取与释放 | 授权写者 → 执行节点 | 明确受理、执行、完成或失败，区分控制权释放和手部释放 |
| `stop` | 授权写者或安全管理模块 → 设备 | 独立处理路径，普通队列拥塞时仍可处理，核实终态 |

现有 `Qos::command()` 默认 Reliable、Keep Last 64、最大写等待 10 ms，一次等待可占满 100 Hz 周期。建议连续位置采用 Volatile、Keep Last 1、零或有界短等待，结合实测选择可靠性。不同资源使用独立 Topic 或键，按键配置实例容量。节点应拒绝无权写者，验证非法发布不会挤掉合法流。状态快照可用 `Qos::state()` 的 Best Effort、深度 1。历史记录另外保留有界缓冲和缺失计数。

Service 超时只结束客户端等待。运动可能已执行，需查询原操作 ID 后再决定是否重试。现有服务载荷上限为 65536 字节，片段长度、序列化大小及队列容量均应设上限。DDS 编码、发布、磁盘操作及业务处理都在非实时线程完成。

### 7.2 面向应用的接口示意

现版 Python 模块为 `rocos_robot`，C++ 目标为 `rocos::robot`。下列 Python 代码表示远期拟议调用关系，尚不能直接导入。手或臂的设备客户端直连对应节点，RobotClient 只向 Coordinator 提交整机任务。

```python
from rocos_sdk import DualArmClient, HandClient, RobotClient

# 独立调试左手，右手可另开 HandClient("right")
hand = HandClient("left")
with hand.control():
    hand.set_positions(g20_target)
    state = hand.get_state()

# 分侧控制，独立调试时可以只启用其中一侧
arms = DualArmClient()
with arms.left.control():
    arms.left.send_position(q_left)
with arms.right.control():
    arms.right.send_position(q_right)

# 单条成对命令，同时占用两臂
with arms.pair.control():
    arms.pair.send_target(left=q_left, right=q_right)
```

```python
# 整机单帧模式。也可以仅申请 ["left_arm", "left_hand"] 等任务子集
robot = RobotClient()
resources = ["left_arm", "right_arm", "left_hand", "right_hand"]
with robot.control(resources=resources):
    while running():
        obs = robot.get_observation()
        action = policy.predict(obs)
        robot.send_action(action, observation_id=obs.id)
```

```python
# 整机片段模式。只有未来仍有效的动作才可被选中
with robot.control(resources=resources):
    obs = robot.get_observation()
    actions = policy.predict_chunk(obs)
    robot.send_action_chunk(
        actions, dt=0.05, observation_id=obs.id, start_time=obs.timestamp
    )
    robot.wait_until_done()
```

也可提供具名入口 `robot.send_action(left_arm=q_left, right_arm=q_right, left_hand=g20_target, right_hand=rh_target)`。仅申请部分资源时限定可用字段，禁止把缺省目标解释成零位置。上下文管理器负责正常结束与异常中止的不同路径，返回或抛出可查询的最终结果。模型推理阻塞时，租约和目标期限仍需分别监控。

## 8. 可换手配置与动作空间

由 Robot Profile 描述设备组合、通道映射、单位、正方向、限位、标定版本和数据集特征。启动时读取真实能力并与配置比对。以下配置仅示意目标值，关闭实机写入，CAN 接口和 ID 均需现场确认。

```yaml
robot:
  profile: g20_left_rh56e2_right
  allow_hardware_write: false
  scheduler_hz: 100
  observation_hz: 50
arms:
  driver: rocos_dualarm_streaming
  mode: pair
  dof_per_side: 7
  observer_hz: 250
hands:
  left:
    driver: linkerhand_g20
    interface: can0
    can_id: 0x28
    active_channels: 16
    requested_command_hz: 100
    requested_feedback_hz: 100
    tactile_hz: 10
  right:
    driver: inspire_rh56e2
    interface: can1
    can_id: null
    active_channels: 6
    requested_command_hz: 100
    requested_feedback_hz: 100
recording:
  format: lerobot_v3
  fps: 20
  save_raw: true
```

建议先按双 CAN 接口验证。右手 ID 缺失时应拒绝真机写入，不能沿用已验证左手的 ID。设备重连后重新读取能力，检查标定并清除旧目标。更换设备时保留统一节点契约，更新适配器、Profile、动作映射及数据集版本。即使维度相同也必须验证每个通道的物理含义。

当前组合沿用[双手离线示例](../../examples/mixed_hands.py)的零起始下标。完整动作可为 `(36,)` 或 `(N, 36)`。36 维只属于该配置，公共协议按能力描述解释数据。可选速度使用独立字段和有效位。

| 下标 | 设备 | 维度与原始值 |
|---|---|---|
| 0–6 | 左臂 | 7 轴，按左臂关节顺序，rad |
| 7–13 | 右臂 | 7 轴，按右臂关节顺序，rad |
| 14–29 | 左 G20 | 16 个有效字段，SDK 下标 0–10、15–19，整数 0～255。驱动负责 11–14 预留槽 |
| 30–35 | 右 RH56E2 | 拇指侧摆、拇指弯曲、食指、中指、无名指、小指，整数 0～1000，右手方向待实测核对 |

## 9. 状态聚合、时间同步与 LeRobot 采集

Recorder 独立订阅设备原始流及 Coordinator 的任务事件。控制线程只向有界缓冲写入快照。记录侧检测序号缺口、队列溢出和磁盘错误，不能反向阻塞控制。

| 数据层 | 需要保存的内容 |
|---|---|
| `requested_action` | 遥操作或模型原始输出、观测 ID、推理起止时间、片段 ID 和计划时间 |
| `scheduled_action` | 校验、跳帧和拼接后选中的动作，各设备目标、发送时间和对应序号 |
| `applied_action` | 各侧实际采用的目标、提交时间、总线写入结果、确认程度和失败通道。没有设备证据时标记未知 |
| `observation` | 各臂实测位置、速度、力矩、参考输出，各手实际位置、触觉、相机帧引用、样本年龄和有效性 |

记录顺序应可追溯到“节点收到 → 选中目标 → 提交总线或控制输出 → 设备确认 → 实际到位”。G20 的 SocketCAN 提交、RH56E2 的 ACK 或写寄存器读回、机械臂的末序号提交具有不同含义。握持成功还需要相应的力、触觉或任务观测。

同机按单调时钟调度，保留设备源时钟、接收时间和时钟域。设备缺少源时间时标注接收时间估计。跨机部署先建立时钟映射并记录误差，禁止直接比较不同主机的单调时间。聚合时只选择观测时刻之前且当时已经收到的最新有效样本。某手上次有效采样在 80 ms，整机在 100 ms 取观测时，应保留 20 ms 的年龄。超出任务上限后标为失效，不能用未来反馈补齐。

建议先保留以下原始数据，再按固定帧率离线导出 LeRobotDataset v3。

```text
recordings/session_000001/
├── metadata.json              # 设备、软件版本、时钟映射、任务与质量标记
├── robot_config.yaml
├── calibration/
├── arms/                      # 左右臂原始状态、参考和提交记录
├── hands/                     # 各手位置、确认程度、触觉
├── actions/                   # 原始、调度、采用的目标及其关联
├── cameras/                   # 图像、深度与源时间索引
└── events.parquet             # 缺失、切换、复位、停止与故障
```

导出首版建议 `observation.state` 取实测位置，`action` 取与观测对应的已调度目标，保留设备实际采用序号、反馈年龄、有效位与图像引用供复核。训练前明确标签取值及时间偏移，禁止将缺失反馈当作零。采集与训练映射版本随 episode 保存。若需要完整的 1 kHz 轨迹，应增加 App 侧逐周期采集通道并核对周期号，250 Hz 订阅和整机快照不能恢复全部周期。

## 10. 目标目录与部署

```text
rocos-dual-arm/
├── comm/                       # 通用 Fast DDS 通信库
├── interfaces/                 # 内部服务信封
├── protocols/                  # common、arm、hand、robot、camera、recording
├── drivers/hands/              # g20、rh56e2
├── nodes/                      # dual_arm、hand、camera 的进程入口
├── controller/                 # coordinator、scheduler、resource_manager
│                               # state_aggregator、safety_manager
├── sdk/                        # cpp、python
├── recording/                  # recorder、synchronization、lerobot
├── apps/                       # teleoperation、inference、replay
├── config/                     # robots、devices、deployments
├── launch/                     # 单设备、组合任务及整机启动
├── simulation/                 # mock_hand、mock_policy
├── examples/
├── tests/
└── docs/
```

| 建议进程 | 语言与依赖 | 部署 |
|---|---|---|
| `rocosDualArmMain` | C++，来自独立 dualarm 安装包 | 控制机 |
| `rocos_dual_arm_node` | C++，依赖双臂 SDK 和 DDS | 与双臂 App 同机 |
| `rocos_g20_node` | Python 驱动加 DDS 接入，或后续 C++ 适配 | 左手 CAN 所在主机 |
| `rocos_rh56e2_node` | C++，复用 SocketCAN 驱动 | 右手 CAN 所在主机 |
| `rocos_coordinator` | C++，非实时调度与监督 | 第一版放在控制机 |
| `rocos_camera_node`、`rocos_recorder` | 图像采集、原始记录和导出 | 按带宽和磁盘吞吐部署 |
| 策略、遥操作和回放 | Python 或 C++ SDK | 首版同机，后续可迁移至推理机 |

以上为目标布局，当前根工程仍以 [rocos_comm](../../README.md) 为主。[设备节点](../../nodes/README.md)可选构建。当前整机控制位于 [nodes/coordinator](../../nodes/coordinator) 与 [sdk](../../sdk/README.md)，`controller/` 保留为早期设计位置。[两套手驱动](../../drivers/hands/README.md)可独立使用，[相机协议](../../protocols/camera/README.md)为草案。现有离线示例使用模拟手和虚拟时间，设备节点集成测试则使用独立进程和真实单调时钟。

## 11. 双臂 StreamingServo 仿真基线

2026-12-25 的复测从 `rocosDualArmMain` 开始，使用本地 v4 提交 `8ffe3f7`（4.0.0-rc.1）与基于 `28c773a` 的 dualarm 工作区。每个标准运动场景运行 MuJoCo、双臂 App、独立模型客户端和独立观察者。共 34 次隔离仿真，68 个临时主站已清理。本节覆盖双臂底层，尚未经过本稿拟建的 DDS 设备节点、Coordinator 或真实手驱动。

| 验证项 | 实测结果 |
|---|---|
| 双臂基础测试、非法配置 | 10/10 通过，14 项非法配置均被拒绝 |
| 两套模型外部用例 | 28/28 通过已有判据，含分侧、异频、成对、重启、拒收、断流、联停及读者压力 |
| 逐周期轨迹回放 | 56/56 通过 |
| HTTP 运动中只读探针 | 2920 组有效 state 与 status，无请求或断言错误。各窗口最差 p99 分别约 3.133、2.323 ms |
| SDK 独立观察者 | 配置 250 Hz，D05～D07 最差窗口反馈年龄 p99 约 1.267 ms，最长到达间隔 8.448 ms |

主矩阵 seed 为 1225。D05 为两臂各约 20 Hz、100 Hz 并中途交换频率。D06、D07 每轮 61 s，间隔 10～50 ms，标准客户端主要运动两侧第六关节。

| 模型及成对输入 | 双侧提交 / 发出 | 首次提交时间差 p99 | 最大差值 |
|---|---:|---:|---:|
| legacy D06 纯位置 | 2033 / 2033 | 0.137 ms | 1.115 ms |
| legacy D07 位置与可选速度 | 2033 / 2033 | 0.579 ms | 1.150 ms |
| shoulder-v1 D06 纯位置 | 2033 / 2033 | 0.164 ms | 1.074 ms |
| shoulder-v1 D07 位置与可选速度 | 2033 / 2033 | 0.145 ms | 2.463 ms |

**成对模式**共发送 8132 对，均核对到双方提交和正常停止。故意追加过期末帧时，两套模型均返回 `final_applied=0 stopped=1 normal_stop_confirmed=0`。这一反例说明只检查 STOPPED 会误判。

**独立模式**的 12 条流共 15915 帧，提交 15907 帧。8 条流各缺末帧，中间未发现缺帧。两轮 D05 左臂收到序号 3637，规划和提交止于 3636，客户端从最后发包完成到进入停止流程只隔 9.525 和 9.891 微秒。现有判据允许这种尾帧缺失。临时对照客户端只在正常结束时等待两侧末序号，额外等待约 2.536 和 1.511 ms，两轮共 14559/14559 帧提交。建议正式客户端补齐确认，并将独立末帧核对加入验收。对照改动尚未合入。

**14 关节扩展测试**使用临时外部模型，给各轴不同的小幅正弦目标。legacy 成对 61 s 共 2021/2021 对。shoulder-v1 在同一 App 和 MuJoCo 下先独立 75 s，左右分别提交 4473/4473、4477/4477 帧，随后重建成对会话 75 s，共 2489/2489 对。各轴实测范围均超过目标范围一半，最大实测位置与当周期参考之差为 0.003732 rad。

**实时性仍需验证。** D05～D07 六个窗口共 689366 个单臂周期，按单调时钟实测约 939.5～942.8 Hz。周期间隔超过 2 ms 共 207 次，超过 5 ms 共 7 次。参考生成墙钟耗时超过 1 ms 共 4 次，最长 2.511 ms，包含调度等待。实时调度申请失败，实际为 SCHED_OTHER/0。另一次 25 s 对照仅将临时模拟器子进程定时器容差从 50000 ns 降到 1 ns，实测约从 943.1 Hz 提升至 986.2 Hz，仍有最长 3.726 ms 的周期。未更改系统持久配置。上述数据不足以证明稳定 1 kHz、机械同步或实机安全。

本机证据目录为 `../rocos-app/build/dual-layer-20261225-1448/`（相对本仓库根目录）。其中 `README.md`、`checks.json`、`pair-audit.jsonl`、`http.json` 和 `reference-audit.json` 可用于复查。本轮未复跑新版 30 分钟长测，也未验证双手实机。

## 12. 实施顺序与评审清单

| 阶段 | 工作范围 | 验收重点 |
|---|---|---|
| P1 双臂接入 | DualArmNode、分侧和成对 IDL、DDS 外部客户端 | 重跑双臂仿真基线，验证租约映射、独立末帧、组联停、状态并发读取与 DDS 增量延迟 |
| P2 模拟双手 | HandNode 公共契约、两只 MockHand | 独立启动和授权、100 Hz 调度、迟到与覆盖、部分写入、失联及重启。模拟结果只作为软件验证 |
| P3 真实手驱动 | G20 与 RH56E2 常驻适配器 | 完成第 5 节逐级测量，分别出具两手整手写入、确认和新反馈的能力表 |
| P4 整机协调 | 资源管理、调度、状态聚合、组级故障 | 无冲突资源并行，冲突写入拒绝，部分申请失败回滚。节点崩溃、输入过期和会话切换均不得恢复旧动作 |
| P5 统一业务 SDK | Python/C++ 设备客户端和 RobotClient | 独立与整机模式复用节点，单帧与片段共用时间轴，过期片段跳过，停止结果可查 |
| P6 采集与导出 | 多路原始记录、相机、LeRobot 导出 | 换手后校验映射，按时间因果对齐并回读 episode，核对动作、维度、缺失和时间戳，验证磁盘积压不阻塞控制 |
| P7 整机闭环 | 遥操作、策略推理、回放、压力与耐久 | 模拟推理抖动、断流、读者负载与多次切换。先完成新版 30 分钟仿真，再按硬件安全条件分阶段验证实机 |

### 评审时需定下的参数

- 两手整手写入、实际反馈和触觉的最低可用频率，100 Hz 持续测试时长、超期比例和降频条件。
- 上层租约、首帧时限、目标有效期、反馈过期、片段预警及停止确认超时。各期限需与底层保护匹配。
- 左右臂允许的提交偏差与实际位姿偏差，空载、夹持、交接等任务各自的停止策略和恢复条件。
- G20 的间隔约束、右手 RH56E2 的实机配置与通道标定、Python 驱动接入 DDS 的具体方式。
- 动作与观测的归一化、训练标签层次、采集缺失处理、跨机时钟容差和可冻结的业务 IDL。

下一步建议并行准备双臂 DDS 接入和手驱动性能验证。先验证控制权、时间戳与故障处理，再依据两手的实测能力确定整机调度参数。
