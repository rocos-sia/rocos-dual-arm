# 整机控制仿真示例

本目录提供 [C++](stream.cpp) 和 [Python](stream.py) 两个独立写者示例。后者也可作为只读进程。所有示例均在可信隔离仿真中使用，不能指向实机 App。SDK 只向 Coordinator 请求授权，不负责设备使能。

## 双手最小示例

先按[构建说明](../../nodes/README.md)构建 `build/hands-check`，启用 `ROCOS_BUILD_DEVICES` 和默认的 Python 绑定。无需安装机械臂 SDK。以下命令从仓库根目录运行。前三条分别在三个终端执行，结束时先退出客户端，再用 Ctrl-C 停止协调器及各手节点。

```bash
build/hands-check/nodes/rocos_hand_node 78 bench config/devices/l20_left.yaml --sim
build/hands-check/nodes/rocos_hand_node 78 bench config/devices/rh56e2_right.yaml --sim
build/hands-check/nodes/rocos_coordinator 78 bench --sim
```

另开终端运行 C++ 写者，然后运行 Python。两者均需独占所选设备。

```bash
build/hands-check/nodes/rocos_robot_stream 78 bench 12 3
export PYTHONPATH="$PWD/build/hands-check/python"
```

```python
from rocos_robot import LEFT_HAND, RIGHT_HAND, RobotClient

robot = RobotClient(78, "bench")
with robot.control(LEFT_HAND | RIGHT_HAND):
    state = robot.get_observation()
    q = state.reference
    right = 14 + state.hand_dof[0]
    robot.send_action(left_hand=q[14:right], right_hand=q[right:])
    robot.send_action_chunk([q] * 10, dt=0.05)
    robot.send_action_chunk([q] * 4, dt=0.05, append=True)
result = robot.get_observation()
print(result.normal, result.dispatched, result.applied)
```

单点到达就唤醒调度线程，片段按到期时间调度。例如 `robot.send_action_chunk([q] * 12, dt=1 / 30)` 按约 33.33 ms 的间隔执行。单点会覆盖尚未下发的片段。突发输入仍采用最新有效目标，不能依赖每个输入都被设备执行。

使用 `control` 正常退出会封闭输入、等待剩余计划和末帧确认并释放资源。遇到异常会请求中止。也可以显式调用 `acquire(mask)`，再调用 `finish()` 或 `abort()` 读取终态。未申请控制权的另一个 RobotClient 可以并行读取当前任务与空闲反馈。每个句柄只在一个应用线程中使用。

## 双臂双手联调

按[构建说明](../../nodes/README.md)构建 `build/devices`，保留其中的 `dual`、`v4`、`sim` 变量。测试脚本会创建私有主站、回环端口和命名空间，核验 MuJoCo 与 App 的进程和共享内存，启动两个配置手仿真节点、双臂节点、Coordinator、写者和独立状态读者。输出路径必须尚不存在。

```bash
export LD_LIBRARY_PATH="$sim/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
run=build/devices/robot-python
python3 tests/device_simulation.py --app-prefix "$dual" --sim "$sim/bin/rocos_mujoco_sim" \
  --output "$run" --coordinator python --seconds 60
python3 ../rocos-app/scripts/verify_streaming_traces.py \
  --binary "$v4/bin/streaming_replay" "$run"
python3 tests/device_metrics.py "$run"  # 需要 NumPy，生成 robot-metrics.json
```

| `--coordinator` | 验证内容 |
|---|---|
| `python` | 先以 10/45 ms 变化间隔下发单点，再每 200 ms 替换 8 行、步长 50 ms 的片段 |
| `cpp` | 关节位置和四种速度掩码，双手共用动作序号。可加 `--shoulder` 切换模型 |
| `sides` | 先申请左臂与左手，再申请右臂与右手，分两个会话完成 |
| `dropout` | 单帧后继续心跳但停止发送目标，要求整机非正常结束 |
| `disconnect` | 只终止测试自身的左手仿真进程，要求其他三台设备确认停止，整机锁定故障 |

各模式均需 Python 扩展供独立读者使用。查看 `robot/log`、`read-robot/log`、`coordinator/log` 和 `terminal.json`。设备侧主动停止成功与整机任务成功分别判断，详见[整机协议](../../protocols/robot/README.md)和[验证记录](../../docs/robot_control_validation.md)。

## v2 布局和状态

启动协调器可在 `--sim` 后传入 `config/coordinator.yaml`。从 `s = robot.get_observation()` 读取 `s.hand_dof`、`s.channel_order` 与 `s.valid_mask`。右手起点为 `14 + s.hand_dof[0]`。先检查 `s.velocity_mask`、`s.torque_mask`、`s.current_mask`、`s.force_mask`、`s.tactile_mask`，再使用对应反馈。详见 [v2 契约](../../protocols/robot/v2/README.md)。
