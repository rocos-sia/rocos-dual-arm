> 历史资料，保留旧版设计或验证结果。当前实现、协议与启动方式请看[整机架构](../dual_arm_system_architecture.md)。

# 控制器运行时

本目录为早期设计占位。当前整机协调器、调度和保护逻辑见 [nodes/coordinator](../../nodes/coordinator)，调用方式见 [RobotClient](../../examples/robot_control/README.md)。

计划包含 DDS Gateway、会话与租约管理、命令状态管理、双臂协调和 rocos-app 适配。

所有运动入口统一仲裁。DDS 接收线程经有界队列向本地实时执行循环提交内部命令；状态由非实时线程发布。

当前为模块占位，未接入 rocos-app 或真实硬件。
