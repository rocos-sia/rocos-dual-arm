# 示例

[整机控制示例](robot_control/README.md) 通过 C++ 或 Python RobotClient 控制仿真设备，支持双手、分侧及整机任务。

robot/ 包含业务 IDL、能力查询、租约申请和状态发布。构建后运行 rocos_demo server 与 rocos_demo client，详细命令见根目录 README。

租约独占、过期和业务去重属于示例 LeaseManager，不属于通信核心。示例不连接真实机械臂。

## 左 G20、右 RH56E2 离线示例

[`mixed_hands.py`](mixed_hands.py) 用虚拟时钟模拟双臂与两只手。单个绝对位置目标和动作序列共用同一时间轴，输入形状分别为 `(36,)` 和 `(N, 36)`。每行描述一个 50 ms 动作区间的目标，起始时刻相对本次 episode。到达时已经开始的区间沿用已有指令，过期行丢弃，新结果从首个可用区间起替换后续计划。计划耗尽即结束示例，重新开始需要新建时间轴。

| 下标 | 含义 | 单位 |
| --- | --- | --- |
| 0–6、7–13 | 左、右臂各七轴，按各臂关节顺序 | rad |
| 14–29 | 左 G20，依次取 SDK 下标 0–10、15–19 | 设备刻度 0–255 |
| 30–35 | 右 RH56E2，拇指侧摆、拇指弯曲、食指、中指、无名指、小指 | 设备刻度 0–1000 |

每帧先读取模拟反馈 `observation.state`，再记录上层目标 `action`。模拟手节点在自己的周期取最新目标，`hand_target` 记录两只手当前实际选中的目标，`observation.hand_age_ms` 记录反馈年龄。G20 的四个预留项仅在驱动转换时按原预设填充。示例假设机械臂理想跟踪五次插值，手在下一次轮询时到达上次目标。模拟频率和轨迹只用于测试数据流。真机接入还需要校验关节限制、制动距离、右手通道和 CAN 配置。

从仓库根目录执行。基础示例依赖 NumPy 和 python-can，导出另需 LeRobot。输出目录应为新路径。

```bash
python3 -m examples.mixed_hands
uv venv --python 3.10 work/mixed-venv
uv pip install --python work/mixed-venv/bin/python --torch-backend cpu lerobot==0.4.4 torch==2.7.1 torchvision==0.22.1 torchcodec==0.5 python-can
work/mixed-venv/bin/python -m examples.mixed_hands --output work/mixed-demo
```

导出使用本地 LeRobotDataset v3，写完后重新读取并校验各帧。数据全部由仿真生成，运行过程只在内存中编码 G20 帧。
