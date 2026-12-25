> 历史资料，保留旧版设计或验证结果。当前实现、协议与启动方式请看[整机架构](../dual_arm_system_architecture.md)。

# dualarm 独立应用与 v4 控制库集成验收

2026-12-25 · [StreamingServo 单臂方案](streaming_servo_v4_plan.md)

**分支独立维护。** 本分支在 `dualarm` 构建组合应用和适配器，匹配 v4 的控制库与 SDK。第 1 节保留原始 RCI 基线，其余章节描述集成和验收条件。当前仅本地内测。

## 1. 已有双臂能力与本轮实测

| 来源 | 核对版本或环境 |
| --- | --- |
| rocos-app v3 | `3c850caa06f81084ef965968bf88837610fb1f9b`，作为 v4 基线，缺少 dualarm 入口 |
| rocos-app dualarm | `28c773a45ad195019484f078e126848a24a4d1d7`，测试脚本和配置取自该提交 |
| 测试控制端 | 复用现有 `build/dualarm/bin` 里的 rocosDualArmMain、dualarm_rci_client 与测试二进制，构建目录版本 3.2.0-rc.23。未重新编译 App，无法仅凭构建目录证明二进制与上述 SHA 完全一致 |
| rocos-mujoco | `feat/dualarm-mujoco`，`73df3dae82188666cbeef06073b4ac5c039ca341`，在临时目录按锁定的 rocos-shm `87c436c` 构建 linux-headless |
| 隔离范围 | 独立临时 HOME 和配置，同一仿真器暴露两个独立 1000 µs 主站。未连接实物，没有切换或改写现有 App 和仿真仓库 |

| 已执行的检查 | 结果 | 证据 |
| --- | --- | --- |
| dualarm_unit_test | 8 个用例、322 项断言通过 | [原始输出](../validation/dualarm-20261224/dualarm_unit_test.log) |
| dualarm_calibration_test | 6 个用例、95 项断言通过 | [原始输出](../validation/dualarm-20261224/dualarm_calibration_test.log) |
| config_test.py | 19 个离线配置用例通过 | [原始输出](../validation/dualarm-20261224/config.log) |
| 两份入口配置 | app.yaml、app_shoulder.yaml 均通过 --check_config，左右各绑定 7 轴。该检查不连接主站 | [标准配置](../validation/dualarm-20261224/app_check.txt)、[肩部配置](../validation/dualarm-20261224/shoulder_check.txt) |
| 公共基座 legacy | 并发采样时左 J1 位移 −0.010176 rad，右 J1 位移 +0.039255 rad。右臂失联故障码 −1008，左臂继续执行，清理无错误 | [验证 JSON，已省略本机路径前缀](../validation/dualarm-20261224/legacy.json) |
| 肩部基座 shoulder-v1 | 同一检查下左 J1 位移 −0.010130 rad，右 J1 位移 +0.039155 rad。右臂失联故障码 −1008，左臂继续执行，清理无错误 | [验证 JSON，已省略本机路径前缀](../validation/dualarm-20261224/shoulder.json) |

两轮均由一个 rocosDualArmMain 管理两个 Robot，外部 librocos 使用左右独立 UDP 端口。测试先验证右臂运动时左臂保持，再执行双臂并发运动，最后故意暂停右臂发送以验证故障隔离。−1008 是此处预期的 RCI 故障。表中位移是重叠区间采样值，不是精度、最大行程或同步误差。肩部测试首次启动遇到前一轮 HTTP 端口处于 TIME_WAIT，在使能前退出，等待端口释放后完整复测通过。

复现时使用独立导出的同级 `rocos-app` 与 `rocos-mujoco` 目录，保留脚本的模型相对路径。以下是本轮基线命令模板。APP_BIN 指向含 App 和 RCI 客户端的二进制目录，SIM_BIN 指向匹配的无头模拟器，OUT 为全新目录。先确认模型属于上述版本、两侧 master_type 均为 mujoco、8080 和 8082 空闲。旧脚本仅在 --rci-only 路径为本套件选取隔离主站 ID。不同轮次串行，等待回环端口与 IPC 释放。

```bash
"$APP_BIN/dualarm_unit_test"
"$APP_BIN/dualarm_calibration_test"
python3 dualarm/tests/config_test.py "$APP_BIN/rocosDualArmMain" dualarm/config/app.yaml
"$APP_BIN/rocosDualArmMain" --config dualarm/config/app.yaml --check_config
"$APP_BIN/rocosDualArmMain" --config dualarm/config/app_shoulder.yaml --check_config
python3 dualarm/tests/integration_mujoco.py --rci-only \
  --app "$APP_BIN/rocosDualArmMain" --sim "$SIM_BIN" --output "$OUT/legacy"
# 等上一轮端口和共享内存释放后，再进行下一轮
python3 dualarm/tests/integration_mujoco.py --rci-only --shoulder \
  --app "$APP_BIN/rocosDualArmMain" --sim "$SIM_BIN" --output "$OUT/shoulder"
```

本轮没有运行 v4 的新功能、低频 Streaming、双读者、整组联停、长测或实机验证。以下 D 系列全部待实施、待测试。

<a id="port"></a>

## 2. 在 dualarm 独立消费 v4 安装包

单臂 v4 负责 `Robot`、状态机、硬件、Ruckig、StreamingServo、通用会话和 SDK。组合应用负责两臂实例、侧别与资源映射、组合管理、目标校验和联停。`DualArmStreamingGroup` 为两个单臂会话各提供一个 `CommitGate`，先暂存，确认两侧目标完整后再放行同一序号。实时线程不等待对端。对侧延迟策略与异常处理位于 dualarm。

在 dualarm 分支根目录构建。`V4_PREFIX` 是 v4 独立安装目录，`DUAL_MODEL_ROOT` 包含两套模型。更换控制库后在新目录重新编译。旧双臂程序不具备直接替换动态库所需的 ABI 保证。

```bash
cmake -S . -B build/standalone -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$V4_PREFIX" -DROCOS_DUALARM_MODEL_DIR="$DUAL_MODEL_ROOT/urdf"
cmake --build build/standalone --parallel 2
ctest --test-dir build/standalone --output-on-failure
cmake --install build/standalone --prefix "$PWD/build/dualarm-v4"
python3 dualarm/tests/check_controller_dependency.py \
  build/dualarm-v4/bin/rocosDualArmMain "$V4_PREFIX/lib/librobot.so.4"
```

## 3. 外部调用与故障策略

同一个标准双臂 App 同时承载左右运动。外部模型、只读观察进程通过公开 SDK 连接同一个 App 地址。双臂控制权和写入资格按侧管理，组会话必须持有两侧有效资格。Apifox 默认分支本轮未检出按臂或组 Streaming 定义，下列均为拟议行为和调用草案。P1 明确新增契约后实现，不能把本地旧路由当作正式契约。

| 调用方式 | 目标和状态 | 停止策略 |
| --- | --- | --- |
| 仅左或仅右 | 显式指定 left 或 right，发送本臂 7 轴 q、可选 dq，另一侧可保持未使能 | 只影响本臂，禁止隐式使能或移动另一臂 |
| 独立并发 | 两个独立会话、两个写端点、各自 20～100 Hz，可不同频率、不同速度输入 | 单侧超时只停本侧，另一侧独立运行。对共享资源故障按故障范围处理 |
| 成对双臂 | 一次提交 left[7] 和 right[7]，每侧独立 has_dq，共享 group_id、pair_seq、采样时刻、有效期和成对目标 | 默认联停。任一侧失联、失权、停机或不能继续跟踪时撤销整组后续目标，健康侧受控制动。故障侧遵循自身安全路径 |

**SDK 本地草案**。应用在隔离仿真中检查状态、选择工作模式并使能对应臂。使用 `<dualarm_streaming.h>` 的 `librocos::dualarm::Client`，传入 `{port, "left"}` 或 `{port, "right"}` 后调用 `start()` 和 `sendJointTarget(target)`。成对模式使用 `{port, "pair"}`，调用 `sendPair(left, right)`。两侧相同 seq 和 sampled。只读进程为每侧单独创建 `librocos::StreamingObserver`。完整错误处理见该分支的 `examples/streaming/`。

- **映射**。标准配置使用 base_link，肩部配置使用 left_base 和 right_base。依次核对 Left_Joint1～7 与 Right_Joint1～7、各自 tip、单位和工具坐标。若上层输入 14 维，SDK 只在显式映射下拆为左 7 后右 7。每臂在自己的模型轴序内工作。不能用相同的驱动编号推断左右归属。
- **启动**。组操作按固定顺序获取两侧命令锁，验证双方授权、反馈、CSP、静止、配置和可用资源。两侧准备成功前保持原目标，不接收可执行动作。失败时撤销本次新建会话、端口和本次取得的租约，保留既有独立所有者和原使能状态。锁外等待有界结果，不阻塞实时循环。重复请求按请求 ID 查询或返回已有结果。
- **成对发布**。组模式使用单个版本化的双臂命令报文和独立的组写凭据。完整校验两臂后才发布不可变的成对目标，禁止两次独立发送后宣称成对成功。过期、缺侧、跨组、乱序或任一侧非法均整帧拒绝，不续期。只覆盖尚未向任一臂分发的旧帧。已分发的一对保留至双方采用或超时，不能让快臂连续跳到下一对。实时线程不等待对端。
- **实际应用**。每臂按本地 1 kHz 独立规划。以同一单调时钟记录每侧首次成功提交的时间。两侧均成功才标记该 pair_seq 已完整应用。部分提交无法回滚，必须明确记录并联停。禁止以接收确认代替应用确认。首轮仿真建议两侧首次提交偏差 p99 ≤ 2 ms，单侧提交后超过 5 ms 仍缺另一侧则停止继续分发并联停。实测后评审阈值。
- **反馈**。每侧保留主方案第 4.5 节所有状态并增加 arm、device_id、master_id、group_id、pair_seq 和单调提交时刻。提供独立按臂快照与双臂组合视图，分别标记左右年龄、有效性、实际周期号、两侧采样时间差和组阶段。独立模式允许不同步。成对模式额外给出双方最近完整采用的 pair_seq，禁止把不同序号的帧冒充同一次动作。侧别或实例变更必须使旧缓存失效。
- **安全边界**。同对目标的逻辑发布不保证同一硬件周期、同一到达时间或固定相对位姿。首版只验收独立与成对目标下发，不开放闭链搬运、碰撞保护或物理硬同步声明。双臂模型的 Jerk 示例值为 10000 rad/s³，与单臂 Talon 不同，属于仿真参数。测试应显式核对各轴限值并从低幅、低速、互不干涉轨迹开始，不得外推到实机。

## 4. 双臂仿真编排

```text
模型模拟客户端 ── 左/右独立目标 或 成对目标 ──► rocosDualArmMain
              ◄── 双臂状态 ──────────────────┤
独立只读进程  ◄── 左、右、组合状态 ────────────┤
                                    左 Robot     右 Robot
                                      1 kHz       1 kHz
                                       ↓            ↓
                                   主站 L         主站 R
                                       └─ 同一个 MuJoCo 世界 ─┘
```

1. 用 `feat/dualarm-mujoco` 的独立副本构建无头模拟器。生成临时 headless 配置，masters 列表包含两个未占用、互不相同、非 0/1 的测试 ID，左右分别引用 hardware_left.yaml 和 hardware_right.yaml。共用一个 scene.xml，肩部配置全套切换至对应模型，不混搭。cycle_time_us 为 1000。
2. 顶层配置由 arms.left.config 和 arms.right.config 引用独立子配置。每侧 robot.ecat_id、master.id、仿真 ID 匹配，同侧硬件配置与仿真一致。隔离设备、临时 HOME、工具、日志、快照和校准目录。校验 workcell 资源与两侧模型链。若任一配置不符，禁止进入使能阶段。
3. 先执行双臂 --check_config，再启动仿真器并核对两个主站均属于本次子进程。启动一个安装版 rocosDualArmMain，确认两个 Robot 同时为未使能 IDLE、两侧能力与轴序正确。禁止同时运行 rocosAppMain 接管任一主站。
4. 先启独立观察进程，再启动独立模型模拟客户端。按用例分别请求权限和仿真使能。不要求单臂用例使能另一侧。对双臂使用不同符号、相位和幅度的可行轨迹，实测左右指令与反馈归属。两个读者各自记录两臂反馈。不能使用同一份读缓存冒充两个进程。
5. 结束时先停止对应会话，等待每侧最终状态，再对本次使能的臂下使能、释放权限并复核。故障例按预期状态结束，禁止自动让旧命令恢复。核对所有子进程、端口和两个主站对象的清理结果。

在 dualarm 分支运行验收脚本。

```bash
python3 scripts/test_streaming_dualarm_mujoco.py \
  --app-prefix build/dualarm-v4 --sim-bin "$SIM_BIN" \
  --model-root "$DUAL_MODEL_ROOT" --profiles legacy,shoulder-v1 \
  --suite acceptance --seed 42 --output build/streaming-report/dualarm
```

## 5. D 系列必测项

D01–D16 需记录双臂构建和实际依赖的 v4 版本。两种坐标配置都跑 D01–D15，D16 至少在发布默认配置跑满。故障注入仅限受控仿真或自有离线夹具。单独列出构建、离线、外部闭环和异常测试结果。

| 编号 | 操作 | 通过条件 |
| --- | --- | --- |
| D01 | 独立构建、安装与发现 | 验证 v4 安装包可独立消费，缺失或混用时配置失败。检查加载的控制库、外部 SDK 示例和双臂离线测试 |
| D02 | 检查双主站、不同基座、缺失模型、重复 ID、周期不一致、左右绑定错误 | 合法配置各识别 7 轴，错误配置在运动前失败，无半启动残留 |
| D03 | 只使能左臂并发送 q。右臂保持 IDLE，再以已使能保持状态复测 | 左臂实际移动。右臂无新运动或使能变化，保持指令在一个计数容差内不变，反馈不超过预先核定的静止漂移阈值 |
| D04 | 左右镜像，单独向右发送 q+dq | 同 D03，验证可选速度、左右坐标和停止隔离 |
| D05 | 两侧独立会话，一侧约 20 Hz，另一侧约 100 Hz，中途交换速率，持续 60 s | 两臂都运动，序号互不覆盖。模型进程和独立观察者同时读取两侧状态，快臂不等待慢臂 |
| D06 | 成对下发 7+7 轴纯位置，间隔 10～50 ms，连续 60 s | 两侧采用同对目标，左右动作不同，无交换、无单边提前启动，输出时间差可复算 |
| D07 | 同一组中切换无速度、仅左有速度、仅右有速度、双方有速度，连续 60 s | 逐侧速度有效位准确，省略时归零，不继承旧值或串臂，参考对照独立 Ruckig 通过 |
| D08 | 双方已有不同所有者，交叉使用凭据、端口、臂标识和旧组序号，另测重复启动 | 非法操作不续期、不改变另一臂。旧请求不能关闭新会话 |
| D09 | 右臂占用、第二侧初始化失败、订阅或握手超时，左右互换 | 组启动失败后双方均未执行第一帧，无资源泄漏，不撤销他人租约。修复后能再次建立会话 |
| D10 | 独立模式单侧断流、单侧停止、单侧下使能，左右互换 | 失效侧按原因退出，健康侧继续采用新目标至少 1 s。两端可见两侧不同状态，不触发意外组停 |
| D11 | 成对模式丢帧、单侧不再提交、反馈异常、租约失效或单侧请求停止 | 拒绝残缺帧。满足联停条件后不再分发新目标，健康侧首个有效周期开始制动。故障侧进入对应保护，报告实际时间差及未成对序号 |
| D12 | 延迟或丢失一侧状态，慢读者、热加入、退出、观察进程重启 | 读者逐侧标记陈旧，组合视图不伪造同步。只读端异常不改变控制权。写端观测失效按独立或成对策略处理 |
| D13 | 不同臂分别运行旧 RCI 与 Streaming，同一臂请求冲突，切换回 MoveJ 和双臂 RCI | 同侧互斥、异侧独立，原 RCI v2 及旧工具、标定、命令结果恢复回归无退化。第 1 节两轮 RCI 基线在 v4 上重跑 |
| D14 | 模型崩溃、App 有序重启、重复停止、运行中下使能、故障恢复与重连 | 每侧状态与退出意图一致，旧标识全部失效，重连必须重新授权和显式启动 |
| D15 | 双读者、高频状态查询、增加慢订阅者、突发命令与错误报文 | 两侧分别满足主方案正常窗口的周期和状态要求，对比额外观察前后 CPU、锁等待、丢帧和最长连续超期 |
| D16 | 双臂外部四进程 30 分钟长测，独立和成对模式有序退出后切换 | 无未解释的失联、停机、权限串用或资源增长，两个主站清理无残留，复测单臂启动与停止 |

## 6. 验收和发布证据

- D05–D07 每个正常窗口至少 60 s，模型进程和只读进程均须读取两臂。每个读者每侧以 250 Hz 协商时至少收到 14250 帧有效去重状态。状态年龄 p99 ≤ 20 ms、正常窗口无持续 100 ms 陈旧。按臂核对主方案第 9 节的计算时限、轨迹误差、应用率、观测一致性与实际运动。D05 按其独立速率表核对，D06 和 D07 按主方案抖动分布核对。
- 对成对目标单列完整应用率，正常轮次两侧均成功采用的 pair_seq 占发送对数至少 99%。记录每侧首次提交单调时间、两者绝对差的 p50/p95/p99/最大值、未完成对数及联停响应。禁止直接相减两套独立周期号推断时间差。阈值均为仿真首轮建议，必须在运行前明确，不能按结果改写。
- 归档两份按臂周期数据、两侧实际反馈、组事件、模型收发、独立观察日志、逐对比对表、故障时间线、进程身份、脱敏配置、安装清单和模型版本。报告需同时显示左、右、成对三个结果，任一缺项不得以合并平均值代替。
- 在 dualarm 分支更新 `dualarm/README.md`，新增 `docs/streaming_dualarm.md` 和 `docs/streaming_dualarm_test_report.md`。写明从干净安装到启动、左/右/独立并发/成对调用、同时读状态、超时、停止、下使能、清理、重连的实际命令。示例必须可编译、可复现，并给出已验证的配置路径。
- 双臂发布单独记录已验证的单臂版本与双臂提交。旧版基线不能替代 D 系列。
