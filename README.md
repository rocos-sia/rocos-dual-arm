# rocos-dual-arm

用一套 C++ / Python API 协调两条七轴机械臂和两只灵巧手。应用可以发送遥操作单点、按时间执行模型输出的动作片段，也可以只订阅整机状态。调试单台设备时，客户端可以直接连接设备节点。

[整机架构](docs/dual_arm_system_architecture.md) · [节点构建与运行](nodes/README.md) · [SDK 安装](sdk/README.md) · [换手与联网](config/README.md) · [仿真验证](docs/robot_control_validation.md)

**架构图索引**

- 从代码到执行　[整机控制简图](#整机控制简图) · [控制总览](#控制链路) · [代码依赖](#代码架构) · [双臂动作全链路](#双臂动作全链路) · [StreamingServo 单周期](#单臂伺服周期)
- 从调度到停止　[调度时序](#动作调度与设备周期) · [整机任务状态机](#整机任务状态机) · [设备节点状态机](#设备节点状态机) · [未来交接方案](docs/figures/mode-handover-proposal.svg)

当前开发分支为 `dev`。首次运行可直接跳到[双手仿真快速开始](#双手仿真快速开始)。

> **运行边界**　当前 Coordinator 和双臂控制入口仅用于隔离仿真。下方快速开始使用两只模拟手，无需接通 CAN 或机械臂。独立手节点有 SocketCAN 后端，实机验收范围和限制见[设备节点说明](nodes/README.md)。

## 整机控制简图

![遥操作、模型推理或技能执行经 RobotClient、Coordinator 和 ActionScheduler 控制双臂双手，虚线表示规划中的 ModeManager](docs/figures/control-flow.svg)

**沿实线看当前流程。** 每个任务选择一个动作来源，直接调用 `RobotClient`。虚线表示未来可选的 [ModeManager 交接方案](docs/dual_arm_system_architecture.md#未来可选功能)。目前切换来源要先结束原任务，确认停止并释放控制权，再由新来源申请控制权。

## 控制链路

![整机与独立控制两条路径，共用双臂和双手设备节点，虚线表示状态返回](docs/figures/control-architecture.svg)

- **整机模式**由 Coordinator 向所选设备申请控制权，统一校验目标并处理断流和故障。双臂使用一次 `sendPair` 下发，共享动作序号和目标时间戳。
- **独立模式**由设备 SDK 直接申请控制权。两种模式共用设备侧的独占写入检查。读者无需申请控制权，空闲和正常停止后仍可读状态。
- **底层分工**由 `rocos-app` 的 `v4` 分支提供单臂库，`dualarm` 分支组合两个单臂。本仓库通过安装后的 SDK 调用双臂应用，负责设备接入、整机调度和上层接口。

## 代码架构

![两个仓库三个分支的模块依赖，整机节点调用双臂 SDK，双臂应用组合两份 v4 单臂控制库](docs/figures/code-architecture.svg)

从 [RobotClient](sdk/robot.cpp) 到 [Coordinator](nodes/coordinator/main.cpp) 和 [ArmStream](nodes/dual_arm/main.cpp) 的代码在本仓库。双臂节点链接客户端 SDK，规划器运行在独立的 `rocosDualArmMain` 进程中。图中的 `dualarm` 包含本地未发布改动，配套版本和文件入口见[源码导航](docs/dual_arm_system_architecture.md#源码导航)。

## 双臂动作全链路

![一条动作经调度、设备校验、双臂成对放行和两个 StreamingServo 输出，实测状态沿虚线返回](docs/figures/streaming-pipeline.svg)

**Coordinator 决定何时发，单臂 StreamingServo 决定每个周期如何运动。** 两臂共享目标序号与时间戳，各自确认位置输出。只有上一对均确认后，双臂应用才接受下一对。应用判断到位时还要读取实际位置和速度。详见[成对下发与确认](docs/dual_arm_system_architecture.md#成对下发与确认)。

## 单臂伺服周期

![单臂 v4 从进入 SERVOING、处理反馈、Ruckig 规划到 CSP 输出、提交或停止的运行逻辑](docs/figures/streaming-servo-cycle.svg)

每臂在现有 `SERVOING` 状态内运行 `StreamingServo`。首个目标或目标位置、速度变化时重规划。跟踪中即使没有新目标，也按原轨迹继续推进，直到到达终点或触发停止条件。位置输出不经过旧 `MoveServo` 的滤波与逐级限幅，仍要通过[轨迹和输出校验](docs/dual_arm_system_architecture.md#单臂伺服周期)。

## 动作调度与设备周期

![时序示例，单点到达即唤醒，片段按时下发，双臂、双手和状态发布各按自己的周期运行](docs/figures/action-timing.svg)

| 环节 | 默认行为 |
|---|---|
| `send_action` | 单点通过校验后唤醒调度线程，覆盖尚未下发的计划。积压时保留最新有效目标 |
| `send_action_chunk` | 每段 1～64 行，按绝对截止时间唤醒。默认允许 10～100 ms 步长，支持替换和追加 |
| 状态与安全检查 | 独立按 100 Hz 周期运行。首帧、断流、反馈和控制权有独立期限，发出动作前再次校验 |
| 双臂 | 随目标到期下发关节位置和可选速度。单臂 v4 按底层名义 1 kHz 伺服周期规划 |
| 双手 | 各自按 50 Hz 选取目标、30 Hz 读取位置。两只手分别加载 YAML |

`tick_ms` 控制状态发布和周期检查。单点无需等待下一个状态周期。受理回执只说明请求进入计划，`finish()` 会核对末帧和所选设备的停止确认。机械部件是否到位需要查看实际反馈。

## 整机任务状态机

![Coordinator 从申请控制权、就绪、执行到排空计划、联停及故障锁定的状态流转](docs/figures/coordinator-states.svg)

[Coordinator](nodes/coordinator/main.cpp) 管理整组任务。`finish()` 会封闭输入并等待剩余计划和末帧确认。`abort()`、断流或反馈异常会取消待发动作并请求联停。`STOPPED` 表示停止流程已确认，正常完成还要检查 `normal` 和 `normal_mask`。详见 [Robot v2](protocols/robot/README.md)。

## 设备节点状态机

![设备从空闲申请授权，停止确认后经 RELEASE 或租约到期回到空闲，无法确认停止时进入故障](docs/figures/device-states.svg)

[设备节点](nodes/common/runtime.cpp) 只管理自身资源。设备进入 `STOPPED` 后还要释放控制权才回到 `IDLE`，此时协调器可以保留上一任务的 `STOPPED` 结果。若有设备未确认停止或释放，整机进入 `FAULT`，应先检查 `reason` 和 `stopped_mask`。详见 [Device v2](protocols/device/README.md)。

<details>
<summary>未来可选方案：同一任务内切换遥操作、模型与技能（尚未实现）</summary>

![未来方案，尚未实现。由 ModeManager 协调同一任务内的动作来源，超时或断流时受控停止](docs/figures/mode-handover-proposal.svg)

当前按任务选择动作来源。只有需要保留同一底层会话时，才考虑增加 `ModeManager`。详见[交接条件和故障处理](docs/dual_arm_system_architecture.md#未来可选功能)。

</details>

## 双手仿真快速开始

以下命令从仓库根目录执行，验证环境为 Ubuntu 22.04 x86_64、GCC 11、C++17、CMake 3.22 以上、Ninja、JDK 17 和 Python 3.10。双手仿真无需安装 v4、dualarm 或 MuJoCo。

### 1. 准备依赖并构建

系统需要 `build-essential cmake ninja-build git openjdk-17-jdk-headless python3 libssl-dev libyaml-cpp-dev python3-dev pybind11-dev`。首次构建需要访问 GitHub、Gradle 和 Maven。依赖脚本将[锁定版本](dependencies.lock.json)安装在 `work/`，已有依赖时可跳过 bootstrap。

```bash
source scripts/env.sh
python3 scripts/bootstrap.py --jobs 4
cmake -S . -B build/hands-check -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DROCOS_BUILD_DEVICES=ON -DROCOS_BUILD_ROBOT_PYTHON=ON -DBUILD_TESTING=ON \
  -DCMAKE_PREFIX_PATH="$PWD/work/deps-install"
cmake --build build/hands-check --parallel 4
```

### 2. 启动三个进程

每行命令分别放在一个终端。所有进程使用同一个 DDS 域 `78` 和命名空间 `bench`。

```bash
build/hands-check/nodes/rocos_hand_node 78 bench config/devices/l20_left.yaml --sim
build/hands-check/nodes/rocos_hand_node 78 bench config/devices/rh56e2_right.yaml --sim
build/hands-check/nodes/rocos_coordinator 78 bench --sim
```

### 3. 在第四个终端运行客户端

先运行 C++ 示例，控制两只模拟手 3 秒。正常结束时应看到 `normal=1 stopped=12`。

```bash
build/hands-check/nodes/rocos_robot_stream 78 bench 12 3
```

再运行 Python 示例，从当前参考姿态生成一段 30 Hz 的保持动作。使用上下文管理器时，正常退出会等待计划结束，遇到异常会请求中止。

```bash
PYTHONPATH="$PWD/build/hands-check/python" python3 - <<'PY'
from rocos_robot import LEFT_HAND, RIGHT_HAND, RobotClient

robot = RobotClient(78, "bench")
with robot.control(LEFT_HAND | RIGHT_HAND):
    state = robot.get_observation()
    print("hand_dof", state.hand_dof)
    robot.send_action_chunk([state.reference] * 12, dt=1 / 30)

result = robot.get_observation()
print("normal", result.normal, "stopped_mask", result.stopped_mask)
assert result.normal and result.stopped_mask == LEFT_HAND | RIGHT_HAND
PY
```

完成后按 Ctrl-C 停止协调器，再退出两个手节点。需要直接调试单手时，参见[独立双手 SDK](sdk/README.md)和[节点命令](nodes/README.md)。

## 双臂双手联调

先准备配套的 v4、dualarm、MuJoCo 和 libcurl。按[双臂构建说明](nodes/README.md)启用 `ROCOS_BUILD_DEVICES` 与 `ROCOS_BUILD_DUAL_ARM_NODE`，再按[整机仿真示例](examples/robot_control/README.md)启动独立写者和状态读者。测试脚本会创建私有仿真主站并检查 App 的连接，支持位置和可选速度、分侧控制、断流、设备退出及轨迹回放。

| 资源 | 左臂 | 右臂 | 左手 | 右手 | 双臂 | 双手 | 整机 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 控制掩码 | 1 | 2 | 4 | 8 | 3 | 12 | 15 |

动作顺序为左臂 7 轴、右臂 7 轴、左手、右手。默认布局为 36 维。换手时从 READY 状态读取 `hand_dof`、`channel_order` 和 `maximum`。读取状态时先检查 `valid_mask` 和各字段有效位，再按 `source_ns` 判断采样时间。跨设备状态为异步快照。

- [整机配置](config/coordinator.yaml)管理超时、跳变和片段边界。[左手](config/devices/l20_left.yaml)与[右手](config/devices/rh56e2_right.yaml)分别定义设备和频率。右手模板的 USB 序列号是占位符，实机使用本地副本。
- DDS 默认绑定回环。跨机部署需要可信局域网、同步时钟和指定网卡，详见[配置指南](config/README.md)。当前 DDS 链路没有身份认证和加密。
- [Robot v2](protocols/robot/README.md) 与 [Device v2](protocols/device/README.md) 使用独立的版本化路径。升级时请同步重建节点和 SDK，v1 文件仅供追溯。

## 测试与 SDK 安装

```bash
ctest --test-dir build/hands-check --output-on-failure
ctest --test-dir build/hands-check -R '^robot_wakeup$' -V --repeat until-fail:3
cmake --install build/hands-check --prefix "$PWD/build/sdk-install"
python3 scripts/package_robot_sdk.py build/hands-check build/packages
```

独立 CMake 项目使用 `find_package(rocos_robot 2 CONFIG REQUIRED)`，按需链接 `rocos::robot` 或 `rocos::hands`。安装包包含本次启用的节点及绑定，外部依赖需单独准备。详见[安装和打包](sdk/README.md)。

[测试清单](tests/README.md)涵盖调度、控制权、虚拟 CAN、网络中断和外部工程安装。隔离网络及虚拟 CAN 用例需要相应的 Linux 能力，请检查是否有跳过项。[验证记录](docs/robot_control_validation.md)列出延迟、双臂提交时间差和测试边界。仿真结果不构成实机或硬实时验收。

## 通信库与其他模块

仅使用 Fast DDS 通信库时，准备好锁定依赖后运行默认预设。该构建不引入机械臂和手驱动。

```bash
source scripts/env.sh
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
cmake --install build
```

在两个终端分别运行 `./build/rocos_demo server 42 demo` 和 `./build/rocos_demo client 42 demo`，可验证状态订阅、服务调用、租约和幂等处理。

| 目录 | 内容 |
|---|---|
| [comm](comm/README.md)、[interfaces](interfaces/) | C++ 发布订阅、异步服务、内部信封和[通信契约](docs/communication-contract.md) |
| [nodes](nodes/README.md)、[sdk](sdk/README.md) | 设备节点、Coordinator、ActionScheduler、C++ 与 Python 客户端 |
| [drivers/hands](drivers/hands/README.md) | RH56E2 与 LinkerHand 的独立驱动 |
| [examples](examples/README.md)、[tests](tests/README.md) | 可运行示例与自动化验收 |
| [protocols/camera](protocols/camera/README.md) | RGB-D / D435 协议草案，`ROCOS_BUILD_CAMERA=ON` 可验证编解码 |
| [docs/archive](docs/archive/README.md) | 历史设计和旧版验证记录 |

项目尚未指定开源许可证。第三方代码保留各自许可证。提交前请阅读[协作约定](CONTRIBUTING.md)。
