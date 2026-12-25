# 验收测试

运行 ctest --preset dev。

- comm_tests.cpp：真实 DDS Participant 之间的通信和异常语义。
- process_integration.py：多个独立进程，包括 SIGKILL 与重启。
- external_acceptance.py：安装库，复制独立 consumer 工程，以其自有 IDL 构建并运行。

external_app 仅通过 find_package 和公开头文件接入，不引用框架源码。测试使用独立 namespace。

默认通信验收范围是本机 UDP 多进程，不代表跨物理主机时延、丢包网络或运动控制已经验证。

## 机器人 v2 回归

按[构建说明](../nodes/README.md)开启设备、Python 和测试。运行 `ctest --test-dir build/devices --output-on-failure`。独立 MuJoCo 场景的准备、运行与回放见[整机示例](../examples/robot_control/README.md)。

| 用例 | 主要断言 |
|---|---|
| device_unit / device_process | 授权、会话、目标校验、崩溃、重启与部分写入 |
| hand_backend / hand_process / hand_slow_trace | YAML、两种手协议、双手周期、独占控制、慢日志 |
| hand_vcan | 隔离虚拟 CAN，总线断开、重连、ACK 丢失和触觉多帧完整性 |
| robot_scheduler / robot_process | 片段边界、单点、超时、客户端退出和资源回收 |
| robot_wakeup | 直接订阅手节点目标，验证单点抢占、12.5 ms 片段及追加、独立 20 ms 状态周期、末帧确认和取消后无旧目标 |
| robot_profiles | 换侧、重排、可变通道、观测有效性、配置校验 |
| robot_network | 独立网络和挂载命名空间、两条虚拟网卡、跨 IP 读写及断网联停 |
| robot_install | 移动安装目录，外部 CMake 工程和 Python 运行真实控制会话 |

运行 `ctest --test-dir build/devices -R '^robot_wakeup$' -V --repeat until-fail:3` 可重复检查唤醒延迟。探针先在独立仿真会话内下发 10 行保持动作，确认观察者收到最后一行且设备已提交该行，然后开启新的计时会话。探针使用同机单调时钟。单点在同步 RPC 返回后读取目标，耗时含受理往返。片段从行到期时刻计算，统计到 DDS 读者取到目标为止。手节点仍按自己的控制周期执行。

网络用例需要 Linux 的 unshare、nsenter、mount 和 iproute2。测试只在临时命名空间内创建接口，对端使用单独的临时 machine-id。无法建立隔离环境时检查跳过项，不应计为通过。
