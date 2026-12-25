# 双臂与双手设备节点

本目录实现[整机方案](../docs/dual_arm_system_architecture.md)的独立设备与整机仿真路径。所有设备先执行各自的写权限检查。设备节点只有一个有效写者，其他进程可并发查询和订阅。双臂入口用于隔离仿真，手节点提供显式的仿真和实机模式。

| 入口 | 调用路径 | 边界 |
| --- | --- | --- |
| [整机协调器](coordinator/main.cpp) | RobotClient → Coordinator → 现有设备节点 | 隔离仿真，单点到达唤醒，片段按到期时间执行，状态默认 100 Hz 发布。[运行示例](../examples/robot_control/README.md) |
| [独立客户端](../examples/devices/client.cpp) | 申请、续约、发目标、读状态、确认停止和释放 | 用于测试 DDS 协议，每进程一个资源。可同时启动多个实例 |
| [双臂节点](dual_arm/main.cpp) | DDS → 租约及会话检查 → 已安装的双臂 SDK → rocosDualArmMain → v4 | 两个独立七轴资源或成对十四轴。SDK 负责底层心跳、管理接口及 UDP。App 内完成 Ruckig 规划 |
| [配置手节点](hand/node.cpp) | DDS → 通道校验 → SocketCAN 或帧级仿真 | 左 L20 V10 和右 RH56E2 各自运行 |
| [旧模拟手](../tests/fixtures/mock_hand.cpp) | DDS → 同一套检查 → MockHand | 两次启动分别模拟左 G20 和右 RH56E2，手的写入和反馈不占用手臂伺服线程 |
| [公共运行时](common/runtime.cpp) | 每条路由有独立工作线程。控制与停止使用分开的 Service | 节点在非实时线程处理 DDS，调度周期不等于底层实际控制频率 |

配置替换、时间参数和跨主机部署见[配置指南](../config/README.md)。

### 构建

从仓库根目录运行。先按[根目录说明](../README.md)准备固定的 Fast DDS 依赖。仅模拟手和通用客户端时不需要 v4 或 dualarm。启用设备时需 libyaml-cpp-dev，默认 Python 扩展还需 python3-dev 和 pybind11-dev。只需要 C++ 时可加 `-DROCOS_BUILD_ROBOT_PYTHON=OFF`。

```bash
source scripts/env.sh
cmake -S . -B build/hands-check -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DROCOS_BUILD_DEVICES=ON -DCMAKE_PREFIX_PATH="$PWD/work/deps-install"
cmake --build build/hands-check --parallel 2
ctest --test-dir build/hands-check -R '^(device|robot)_' --output-on-failure
```

双臂仿真需要 libcurl4-openssl-dev，并预先安装双臂 SDK、v4 SDK 和 MuJoCo 仿真器。以下为本次验证的相邻工作区布局。若布局不同，替换安装前缀。保持双臂和 v4 包配套。设备目标只参与本工程的可选构建，不加入通用通信库安装包。

```bash
source scripts/env.sh
dual="$PWD/../rocos-app/build/sync-dual/prefix"
v4="$PWD/../rocos-app-v4/build/sync-v4/prefix"
sim="$PWD/../rocos-app-v4/build/v4-sim"
cmake -S . -B build/devices -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DROCOS_BUILD_DEVICES=ON -DROCOS_BUILD_DUAL_ARM_NODE=ON \
  -DCMAKE_PREFIX_PATH="$PWD/work/deps-install;$dual;$v4"
cmake --build build/devices --parallel 2
ctest --test-dir build/devices --output-on-failure
```

### 仅供回归的 MockHand

仅在 BUILD_TESTING 开启时构建。常规演示请使用后文的 YAML 仿真节点。

以下命令在三个终端分别执行。每个写者在工作目录生成 `send.csv` 和 `feedback.csv`，同时调试其他资源时另建日志目录。将 `hands/left` 全部换成 `hands/right` 即可运行右手。模拟手收到终止信号后退出。

```bash
build/hands-check/nodes/rocos_mock_hand 73 demo hands/left
build/hands-check/nodes/rocos_device_client 73 demo hands/left 12 watch
mkdir -p build/manual-left && (cd build/manual-left && ../hands-check/nodes/rocos_device_client 73 demo hands/left 8 run)
```

客户端参数为 `DOMAIN NAMESPACE RESOURCE SECONDS [MODE]`。可选资源和字段定义见 [Device v2](../protocols/device/README.md)。读者 `watch` 查询后订阅状态，不持有控制权。写者 `run` 给手以 10 ms 周期发目标，给臂以 10～50 ms 的变化间隔发送小幅关节位置和可选速度。`position` 只发位置，`split` 用于分侧异频。`busy`、`expire`、`partial` 用于测试拒绝和故障。手节点可选的末参数指定从哪个序号起注入半数通道写失败。

### 双臂、模拟手和外部读写进程

使用 Linux 和 Python 3，离线指标脚本另需 NumPy。测试目录必须是新路径。测试脚本从相邻 dualarm 源码的 `test/streaming_mujoco.py --check` 取得隔离配置。它检查回环监听进程、两条临时主站的映射和主站 ID，确认是本次创建的私有 MuJoCo 后才在仿真内使能。脚本不接管既有 App，不调用真实手驱动。不要将节点手动指向实机端口。

```bash
export LD_LIBRARY_PATH="$sim/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
run=build/devices/example
python3 tests/device_simulation.py --app-prefix "$dual" \
  --sim "$sim/bin/rocos_mujoco_sim" --seconds 61 --output "$run"
python3 tests/device_metrics.py "$run"
python3 ../rocos-app/scripts/verify_streaming_traces.py \
  --binary "$v4/bin/streaming_replay" "$run"
```

- 默认每个写者都有独立读者，另一进程通过 HTTP 并发核对状态。运行至少 6 秒时另起冲突写者。`--shoulder` 使用 shoulder-v1，`--seconds 1800` 运行 30 分钟。仿真器按模拟时间退出，进程清理还需额外时间。
- `--independent` 同时运行分侧客户端。`--split-rate` 令两侧在中途交换 20 Hz 和 100 Hz。`--position-only` 关闭速度字段。`--expire-arm` 让成对输入中途过期，检查两臂停止且其他设备仍在运行。
- `--kill-arm-node` 只杀掉脚本自己创建的双臂适配进程。此项验收以脚本检查的异常退出码、App 终态及双手正常完成为准，不能使用正常结束审计脚本。
- `bash tests/device_matrix.sh build/devices/new-matrix` 在两套模型上顺序运行异频、纯位置、带速度、分侧和过期场景，每例自动审计和回放。可用 `DUALARM_ROOT`、`DUALARM_PREFIX`、`V4_ROOT`、`SIM_PREFIX`、`REPLAY` 覆盖路径。

### 如何解读结果

`send.csv` 记录序号、采样时间、发布完成时间和速度掩码。`feedback.csv` 记录读到状态的时间、源时间、accepted、applied、选用时间、提交时间、调度次数、跳过周期、阶段、有效位和拒收次数。时钟为本机单调纳秒。`selected` 是成功交给后端的次数，末序号本身不能用作统计次数。手节点按周期取最新值，允许覆盖。同一频率的两个独立周期也可能因为相位和调度抖动跳过目标。

`device-metrics.json` 从 v4 逐周期二进制记录核对实例、会话、周期连续性、反馈有效性、实际提交序号、速度掩码、采样时间以及参考与输出指令的一致性。时间分布均为毫秒。`sample_to_accept_ms` 包含发布、DDS 和设备工作线程等待，只统计观察到的目标。`submission_ms` 从客户端采样到该序号在底层首次提交。`skew_ms` 是相同序号两侧首次提交的绝对时间差。`reference-audit.json` 由独立 Ruckig 回放生成。实际位置到位、机械同步和硬实时需要单独验证。

双臂节点空闲时从 App 只读查询位置、速度、力矩，活动时使用 Streaming 快照。旧测试替身仅在活动会话中产生反馈。成对控制应订阅 `arms/pair`。停止未确认时资源保持 FAULT，当前没有在线强制解锁或自动复位。Coordinator 已接入隔离仿真，数据采集待实现。详见[实测与限制](../docs/device_nodes_validation.md)。

### 配置驱动的手节点与独立 SDK

在仓库根目录构建上面的设备目标，需安装 yaml-cpp。以下示例启动的是两个仿真节点。三个命令分别在独立终端运行。

```bash
build/hands-check/nodes/rocos_hand_node 78 bench config/devices/l20_left.yaml --sim
build/hands-check/nodes/rocos_hand_node 78 bench config/devices/rh56e2_right.yaml --sim
build/hands-check/nodes/rocos_hands 78 bench both 10 sim
```

将 both 换成 left 或 right 即可单独调用，末参数 watch 只订阅。实机先在外部核对并启用 1 Mbps 接口，使用 --read-only 代替 --sim。请先阅读 [Device v2](../protocols/device/README.md)。

节点构建需要 Linux、SocketCAN 头文件和 `libyaml-cpp-dev`。配置加载严格检查单侧、通道数、驱动、身份参数和频率，控制与反馈分别允许 10～100 Hz。当前双手各 50 Hz 控制、30 Hz 采样。实现与调用见 [SDK](../sdk/README.md)。旧 `rocos_mock_hand` 的 100 Hz 行为保留。

| 节点参数 | 能力及限制 |
| --- | --- |
| `--sim` | 进程内按 CAN 帧模拟寄存器及确认。位置瞬时生效，未模拟电机动力学或 USB 延迟 |
| `--read-only` | 实机只读，不接受控制权申请。可观察空闲期状态 |
| `--index-only` | 实机受限测试。左手只发食指帧，右手只写食指寄存器。左、右起点分别至少 245、990，目标分别至少 225、900。其余通道须等于 READY 参考值 |
| `--full-hand` | 整手各通道都会写入。尚未完成实机验收。RH56E2 若存在原先禁用的通道，写入后可能运动 |

右手实机需要[本地配置副本](../config/README.md)，仓库模板不含真实适配器序列号。实机使用前先排除其他控制程序，核对紧急断电、空载空间和配置。节点既不拉起总线也不修改速率。按 USB 产品和端口匹配，右手还匹配序列号。接口名仅作提示。左手适配器没有可用序列号，出现两个匹配项会拒绝启动。启动期间复核实际接口状态和 1 Mbps 速率。拔插后须手工重启并重新授权。独立 CLI 和第三方程序不会自动遵守 DDS 租约。

左手只支持本次验证过的 L20 V10 版本组合。右手使用 YAML 的 speed 核对参与控制的通道，读数与设定不符时禁止启动控制。节点不写速度、力矩或标定。一次 CAN 交易超时预算 12 ms，约每 200 ms 复查故障和温度。40°C 是本次试验采用的保守运动暂停线，非厂家过温阈值。设备异常后不自动回位、不续发目标，需现场核对。

### 自动验证

```bash
ctest --test-dir build/hands-check --output-on-failure
python3 tests/hand_process.py build/hands-check/nodes --soak 1800 --output build/hands-long
```

后一条命令只运行仿真，输出目录必须是新路径。它同时启动两个配置节点、一个 SDK 双手写者和一个双手读者。按独立时间戳计数，检查调度次数、实际选用次数、终态与发布末序号。双臂 MuJoCo 联合验证可在上述 `device_simulation.py` 命令追加 `--yaml-hands`。此模式仅接受两个 50 Hz 模拟节点。审计时使用 `unique_feedback_hz` 查看新采样率，`observed_hz` 包含重复发布的状态。

`hand_vcan` 通过 unshare 创建独立的用户和网络命名空间，只在其中新建 vcan0 和 vcan1，退出后回收。内核不支持时测试显示跳过。该项直接调用手后端和 SocketCAN，以模拟设备响应进行并发写读、错误 ACK、接口 DOWN/UP、超时与重连验证。它与 DDS 长测分开运行，不会操作主机现有 CAN 接口。
