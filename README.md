# rocos-dual-arm

用一套 C++ / Python API 协调两条七轴机械臂和两只灵巧手。应用可以发送遥操作单点、按时间执行模型输出的动作片段，也可以只订阅整机状态。调试单台设备时，客户端可以直接连接设备节点。

[整机架构](docs/dual_arm_system_architecture.md) · [节点构建与运行](nodes/README.md) · [SDK 安装](sdk/README.md) · [换手与联网](config/README.md) · [仿真验证](docs/robot_control_validation.md)

> **运行边界**　当前 Coordinator 和双臂控制入口仅用于隔离仿真。下方快速开始使用两只模拟手，无需接通 CAN 或机械臂。独立手节点有 SocketCAN 后端，实机验收范围和限制见[设备节点说明](nodes/README.md)。

## 控制链路

```text
遥操作 / 模型 / 技能
        │
   RobotClient ── Robot v2 ── Coordinator + ActionScheduler
                                      │
独立设备客户端 ──────────────── Device v2（Fast DDS）
                        ┌─────────────┼─────────────┐
                     双臂节点        左手节点        右手节点
                        │          L20 V10        RH56E2
               rocosDualArmMain
                  ┌─────┴─────┐
                左臂 v4      右臂 v4
             StreamingServo + Ruckig
```

- **整机模式**由 Coordinator 向所选设备申请控制权，统一校验目标并处理断流和故障。双臂使用一次 `sendPair` 下发，共享动作序号和目标时间戳。
- **独立模式**由设备 SDK 直接申请控制权。两种模式共用设备侧的独占写入检查。读者无需申请控制权，空闲和正常停止后仍可读状态。
- **底层分工**由 `rocos-app` 的 `v4` 分支提供单臂库，`dualarm` 分支组合两个单臂。本仓库通过安装后的 SDK 调用双臂应用，负责设备接入、整机调度和上层接口。

| 环节 | 默认行为 |
|---|---|
| `send_action` | 单点通过校验后唤醒调度线程，覆盖尚未下发的计划。积压时保留最新有效目标 |
| `send_action_chunk` | 每段 1～64 行，按绝对截止时间唤醒。默认允许 10～100 ms 步长，支持替换和追加 |
| 状态与安全检查 | 独立按 100 Hz 周期运行。首帧、断流、反馈和控制权有独立期限，发出动作前再次校验 |
| 双臂 | 随目标到期下发关节位置和可选速度。单臂 v4 按底层名义 1 kHz 伺服周期规划 |
| 双手 | 各自按 50 Hz 选取目标、30 Hz 读取位置。两只手分别加载 YAML |

`tick_ms` 控制状态发布和周期检查。单点无需等待下一个状态周期。受理回执只说明请求进入计划，`finish()` 会核对末帧和所选设备的停止确认。机械部件是否到位需要查看实际反馈。

## 快速开始：双手仿真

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
