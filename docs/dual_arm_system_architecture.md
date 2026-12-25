# ROCOS 整机控制架构

当前代码采用 Robot v2 与 Device v2。整机模式只允许隔离仿真。双臂节点必须连接经核验的本地 MuJoCo App。单独传入 `--sim` 无法验证外部 App 使用的主站。实机手节点保留独立入口。

[整机控制简图](#整机控制简图) · [源码导航](#源码导航) · [成对下发与确认](#成对下发与确认) · [单臂伺服周期](#单臂伺服周期) · [整机任务状态机](#整机任务状态机) · [设备节点状态机](#设备节点状态机) · [时间和状态](#时间和状态)

## 整机控制简图

![三种动作来源、当前直接调用路径和未来的 ModeManager 交接方案，经整机调度分发到双臂与双手](figures/control-flow.svg)

实线表示每个任务从三个来源中选择一个，直接通过 `RobotClient` 申请整机控制权。虚线表示[尚未实现的任务内交接](#未来可选功能)。断流时执行联停，不会自动切换来源。

`ActionScheduler` 是 Coordinator 内部的调度器。图底部的三条箭头省略了 `Link`、Device v2 和设备节点，实际调用关系见下图。

## 调用和控制权

![整机与独立控制两条路径，共用双臂和双手设备节点，虚线表示状态返回](figures/control-architecture.svg)

- 应用使用 [RobotClient](../sdk/README.md)。一个协调器同时受理一个任务，掩码 1、2、4、8 分别选择左右臂和左右手。控制申请需要所有所选设备就绪，失败后中止已取得的授权。
- [Coordinator](../nodes/coordinator/main.cpp) 负责资源、会话、控制权续租和故障联停。[调度器](../nodes/coordinator/scheduler.cpp) 检查计划、拼接单点及片段，按当前时间只取最新到期行。[Link](../nodes/coordinator/link.cpp) 负责适配设备、状态聚合与末帧确认。
- 独立模式直接向设备申请控制权。两种模式共用[设备运行时](../nodes/common/runtime.cpp)。设备节点执行最后的写权限校验，未选资源仍可独立使用。只读观察无需控制权。
- 单臂 v4 负责 StreamingServo 与 Ruckig。dualarm 组合两个单臂实例。两臂同时选择时走 `arms/pair`，单侧走对应独立路由。手节点按模型和通道布局转换，慢设备可跳过中间目标。跨设备写入没有原子提交保证。

## 源码导航

![整机节点、双臂 SDK、双臂应用和 v4 单臂控制库的代码依赖](figures/code-architecture.svg)

本图对应 `rocos-dual-arm/dev` 与 `rocos-app` 的两个分支。核对时单臂 `v4` 为 `8ffe3f7`，双臂 `dualarm` 为 `28c773a` **加本地未提交改动**。单独检出该双臂提交缺少成对 Streaming 实现。构建前先核对配套 SDK、应用和 [CMake 选项](../nodes/README.md)。

| 查什么 | 代码入口 | 主要职责 |
|---|---|---|
| 动作与观测 | [Python 封装](../sdk/python/rocos_robot.py) → [绑定](../sdk/python/bindings.cpp) → [C++ SDK](../sdk/robot.cpp) | 共用 [Robot v2](../protocols/robot/v2/WholeBody.idl)，管理请求、受理回执和状态读取 |
| 任务与唤醒 | [Coordinator](../nodes/coordinator/main.cpp) · [ActionScheduler 和 SafetyManager](../nodes/coordinator/scheduler.cpp) | 授权、时效、跳变校验、到期行选择、断流和联停 |
| 设备通信 | [Link](../nodes/coordinator/link.cpp) → [Device v2](../protocols/device/v2/Device.idl) → [Endpoint](../nodes/common/runtime.cpp) | 拆分目标、检查租约和序号、汇总反馈 |
| 机械臂和手 | [ArmStream](../nodes/dual_arm/main.cpp) · [手节点](../nodes/hand/node.cpp) · [手后端](../nodes/hand/backend.cpp) | 机械臂调用双臂 SDK，手节点按各自 YAML 读写 |
| 双臂客户端 | `dualarm/include/dualarm_streaming.h` · `dualarm/dualarm_streaming.cpp` | `sendPair` 发送成对目标，`finishPair` 检查末帧和两侧停止结果 |
| 双臂应用 | `dualarm/streaming_group.{hpp,cpp}` | `DualArmStreamingGroup` 管理一对会话，`PairState` 和 `ArmGate` 协调放行与取消 |
| v4 通信 | `librocos/src/streaming.cpp` · `src/streaming/transport.cpp` | 本机 HTTP 管理会话，UDP 传输目标与观测 |
| v4 单臂执行 | `src/robot.cpp` · `src/executor.cpp` · `src/position_controller.cpp` | 启动伺服、切换运动对象，依次生成参考、生成指令、输出和确认 |
| v4 在线规划 | `src/streaming/` 下的 `streaming_session.hpp`、`streaming_servo.cpp`、`online_target_generator.cpp` | 会话检查、目标交接、Ruckig 轨迹生成、制动与提交 |

## 成对下发与确认

![从 RobotClient 到两臂各自输出位置，StreamingObserver 读取状态并回传 RobotState](figures/streaming-pipeline.svg)

1. **建立会话。** `acquire()` 选择两臂时，Coordinator 申请 `arms/pair`。设备节点创建左右两个 `StreamingObserver` 和一个写客户端。双臂应用为左右臂建立同一会话 ID 的两个 v4 会话。只选单臂时走分侧路由，调用 `sendJointTarget`。
2. **确定下发时刻。** 单点唤醒调度线程，片段按绝对时间到期。若同时有多行到期，调度器取最新一行。原请求和行号保留在 `source_seq`、`source_row`。Coordinator 为实际下发的行另分配 `dispatched` 序号，`Link::send` 用该行到期时间填写 `sampled_ns`。
3. **成对放行。** `ArmStream::send` 将 14 轴拆为两个 7 轴目标，转换到本地时钟后通过 `sendPair` 同包发送。双臂应用检查上一对是否均已确认、两侧会话和目标是否有效。任一检查不通过时整对拒绝，两个 `rejected` 计数均增加。通过时先写入两侧，再发布共享序号。两臂可在各自的下一个有效反馈周期取走目标。
4. **核对输出。** 每臂核对输出快照后报告 `applied` 和提交时间。双臂进度取两侧 `applied` 的较小值。若已提交的一侧在后续检查中发现对侧超过 5 ms 仍未确认同一序号，当前实现会触发同伴取消。这个阈值用于故障检测，不能保证同周期输出。
5. **正常结束。** `finish()` 等待计划排空并核对末行、所选设备进度与停止结果。双臂的 `finishPair` 检查两侧末帧，发出停止请求，再核对两个终态。手节点另行确认，四个设备没有跨设备原子提交保证。

排查动作滞后时，先用 `accepted` 检查请求是否受理，再用 `source_seq / source_row` 定位实际下发的行。将 **`dispatched` 与所选设备的 `applied`** 比较。一个片段请求可产生多次下发，不能直接比较请求序号与设备序号。若两臂输出进度已追平，继续比较各自的参考位置、实际位置、速度和反馈时间。目标首次通过输出确认时，轨迹可能才走了一个周期。

## 单臂伺服周期

![v4 StreamingServo 启动条件、逐周期参考生成、位置输出、受控制动与故障处理](figures/streaming-servo-cycle.svg)

`Robot::StartStreamingServo` 要求已启用 Streaming、仿真主站、位置模式、机械臂已使能且处于 `STOPPED`，同时排除脚本、RCI 或其他 Streaming 会话占用。启动时读取模型和驱动限制，`Reset` 核对上次输出、当前命令和反馈。随后通过 `EventServoReq` 进入已有的 `SERVOING` 状态，执行器切换为 `StreamingServo`。

| 本周期遇到的情况 | v4 的处理 |
|---|---|
| 尚无首帧，仍在有效期内 | `Waiting` 保持初始参考位置 |
| 反馈源时间与上一帧相同 | 仍检查会话期限，重发上次位置。成功时不消费新目标、不推进规划、不重复确认 |
| 首个目标，或目标位置、速度变化 | 从已提交的参考位置、速度和加速度规划，按硬件周期采样。未给出的目标速度按零处理 |
| 只有序号更新，或本周期没有新目标 | `Tracking` 继续已有轨迹，`Holding` 保持参考。相同数值的新序号仍可被确认 |
| 轨迹走到终点 | 末速度为零则进入 `Holding`。末速度非零且无新目标接续时，`EndBrake` 制动后保持 |
| 请求停止、首帧或续帧超时、租约到期、对侧取消 | `StopBrake` 制动至 `Finished`。规划推进失败也会尝试制动。正常与异常结束须结合 `reason` 区分 |
| 反馈无效、制动不可行、执行失败或输出不符 | 进入 `Fault` 并请求安全停止，不确认失败的输出 |

`GenerateRef` 调用 Ruckig 后检查候选点和后续制动可行性，复核输出位置差分得到的速度、加速度、Jerk 及耦合一致性。旧 `MoveServo` 的低通滤波和逐级限幅不在此路径中。这里保留约束检查，发现异常会制动或报错。

`PositionController::GenerateCmd` 接收关节位置参考，`UpdateCmd` 校验并写出 CSP 位置。对新反馈周期，`CompleteCycle` 检查执行结果、输出模式和位置快照。核对成功后才提交本次推进，并为有效的新目标更新 `applied`。实测位置、速度和力矩来自反馈快照，和本次命令输出分开记录。

## 整机任务状态机

![Coordinator 从申请控制权、就绪、执行到排空计划、联停及故障锁定的状态流转](figures/coordinator-states.svg)

[Coordinator](../nodes/coordinator/main.cpp) 管理整组任务。`finish()` 会封闭输入并等待剩余计划和末帧确认。`abort()`、断流或反馈异常会取消待发动作并请求联停。`STOPPED` 表示停止流程已确认，正常完成还要检查 `normal` 和 `normal_mask`。详见 [Robot v2](../protocols/robot/README.md)。

## 设备节点状态机

![设备从空闲申请授权，停止确认后经 RELEASE 或租约到期回到空闲，无法确认停止时进入故障](figures/device-states.svg)

[设备节点](../nodes/common/runtime.cpp) 只管理自身资源。设备进入 `STOPPED` 后还要释放控制权才回到 `IDLE`，此时协调器可以保留上一任务的 `STOPPED` 结果。若有设备未确认停止或释放，整机进入 `FAULT`，应先检查 `reason` 和 `stopped_mask`。详见 [Device v2](../protocols/device/README.md)。

## 时间和状态

![时序示例，单点到达即唤醒，片段按时下发，双臂、双手和状态发布各按自己的周期运行](figures/action-timing.svg)

图中以同一时刻起算，手节点在 20 ms 取到目标 2，在 40 ms 没有新目标。片段在 53 ms 到达，起点设为 65 ms，后两行分别在 90 ms 和 115 ms 到期。实际到达时间还会受通信和线程调度影响。

单点受理后立即唤醒调度线程。动作片段按每行的绝对到期时间调度，替换和追加会更新等待时间。状态发布与周期安全检查默认 100 Hz，控制权、反馈与目标时效也在下发前校验。双臂在新目标到期时接收指令，底层名义伺服频率为 1 kHz。两只手分别 50 Hz 选新目标、30 Hz 读取位置，一个设备内的总线操作串行执行。频率、时间阈值、换手与跨机配置见[配置指南](../config/README.md)。

调度线程使用条件变量等待最早的动作、首帧、断流、控制权、反馈时效或周期维护截止时间。新计划和中止会打断等待，DDS 服务线程只更新请求与唤醒标志。下一行到期时间由片段起点和行号计算，不累加上次执行延迟。任务开始和结束时会额外发布状态。

活动任务中状态有效位对应已选设备。空闲、停止后以及故障锁定中，协调器继续接收匹配设备的状态。双臂使用单独的只读 HTTP 线程以约 20 Hz 查询位置、速度和力矩，在活动会话中优先使用 Streaming 实测反馈。手扩展观测另有有效位与时间戳。停止时保留末帧进度，不把异步快照解释为同步采样。

可通过 [Robot v2](../protocols/robot/README.md) 读取动作进度和状态，通过 [Device v2](../protocols/device/README.md) 排查设备故障。正常完成要求每台设备提交末序号并确认正常停止。超时或部分写入不能算完成。停止确认仅证明结束下发，无法证明手指物理停稳。

## 已验证与后续工作

见[新版验证](robot_control_validation.md)、[历史设备测试](device_nodes_validation.md)和[历史双手测试](hand_nodes_validation.md)。实机双手并发控制、硬实时、碰撞与抓持保护仍需专门验收。遥操作映射、模型执行和整机 LeRobot 采集留在上层。旧版设计见[历史目录](archive/README.md)。

## 未来可选功能

![未来方案，尚未实现。由 ModeManager 协调同一任务内的动作来源，超时或断流时受控停止](figures/mode-handover-proposal.svg)

**遥操作、模型推理与技能执行之间的无缝交接暂不开发。** 当前场景可以按任务选择动作来源。以遥操作结束后执行技能为例，遥操作客户端调用 `finish()`，确认任务正常结束、所选设备已释放，再由技能客户端调用 `acquire()`，根据新会话的 READY 参考姿态初始化目标。停止未确认时先排查设备，禁止自动接管。

若未来需要在同一任务中切换动作来源并保持底层 StreamingServo 会话连续，例如人工接管模型、纠正动作后再交还模型，可考虑在应用层引入 `ModeManager`。届时由它统一持有一个 `RobotClient`，Coordinator 继续管理任务生命周期和设备控制权。

交接方案需验证以下条件。

- 只有明确的切换请求才能发起交接。撤销旧来源的写入权限，清除未执行的旧计划，并拒绝迟到的旧指令。
- 依据双臂实际位置、参考位置和速度初始化新来源，同时检查双手目标，避免切换时突然松开抓持物。
- 对交接设置期限，保留断流、反馈超时和故障联停保护。新来源未及时就绪时受控停止。意外断线不授权其他来源。
