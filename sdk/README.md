# 整机与设备 SDK

## 整机 RobotClient

启用 `ROCOS_BUILD_DEVICES`，在本工程中链接 `rocos::robot` 并包含 [rocos/robot.hpp](include/rocos/robot.hpp)。Python 模块 `rocos_robot` 通过 pybind11 复用 C++ 客户端。构建目录下的 `python/` 需在 PYTHONPATH 内。见[运行示例](../examples/robot_control/README.md)和[协议](../protocols/robot/README.md)。

- `acquire(mask)` 等到所有选中资源就绪才返回。掩码 1、2、4、8 依次对应左臂、右臂、左手、右手。默认 15 选择整机。一个 Coordinator 同时持有一个任务。
- `get_observation()` 返回最新 RobotState。仅对 `valid_mask` 中的位使用实际姿态，按 `source_ns` 判断各侧采样时间。空闲与停止后仍可读各设备的最新有效反馈。独立读者无需授权。
- `send_action` 发送绝对关节目标，`send_action_chunk` 提交最多 64 行的计划。C++ 步长单位为纳秒，Python 的 dt 单位为秒。动作输入时间戳使用调用机单调纳秒，状态时间戳取决于通信模式，外部样本应传入原始 `sampled_ns`。单点受理后立即唤醒调度线程。片段按各行的绝对时间唤醒，默认 100 Hz 状态发布独立计时。返回值确认受理。末帧提交与停止需另行核对。
- `finish()` 等到整个有效计划执行并核对各设备正常停止，`abort()` 取消剩余动作。故障或无法确认时抛出异常。每个句柄由一个应用线程使用，续约由独立线程执行。通信结果不明时客户端尝试中止，禁止盲目重发。客户端不会自动重新接管。

## 双手 C++ SDK

在启用 `ROCOS_BUILD_DEVICES` 的工程里链接 `rocos::hands`，包含 [rocos/hands.hpp](include/rocos/hands.hpp)。安装后的 rocos_robot 包也提供这两个目标。完整可运行示例见 [hands.cpp](../examples/devices/hands.cpp)。

## 独立读写

一个 `comm::Node` 可以创建两个独立的 `Hand`。每个句柄由一个线程使用，Node 最后销毁。只读者可以另建句柄或进程，不需要控制权。每侧的授权、续约、异常及停止分别处理，双手没有原子提交保证。

```cpp
#include <rocos/hands.hpp>
using namespace std::chrono_literals;
rocos::comm::Node node({78, "observer", "bench", {"127.0.0.1"}, 2000ms, 300ms});
rocos::hands::Hand left(node, rocos::hands::Side::left);
rocos::hands::Hand right(node, rocos::hands::Side::right);
auto left_state = left.read();
auto right_state = right.read();
```

- `inspect()` 查询型号、控制周期、占用者和缓存状态。构造时锁定设备实例。读者用 `read()` 取最新状态，先检查 `valid()`，按 `stamp_ns()` 去重。超过 150 ms 的旧反馈标为无效。
- 写者先 `acquire()`，返回 READY 状态。用该状态的 `reference()` 初始化目标。按 [通道约定](../protocols/device/README.md) 按状态中的 dof 提供对应数量的整数。`send(q, sampled)` 要求实际采样时刻，使用本机单调时钟。返回发布序号。目标寿命 200 ms，节点按周期取最新值，可以跳号。
- 由调用者每约 250 ms 调用 `renew()`，不能用续约代替发送有效目标。正常停止用 `finish()`，检查末序号、正常停止并释放。中止用 `abort()`。两者确认的是结束下发，设备仍可能向上次目标运动。
- 节点重启、失联、控制权冲突、确认超时或故障均须处理异常。没有隐式重发。确认设备安全后重建句柄，重新读取姿态并申请控制权。析构时的尽力中止不能替代显式的停止确认。

独立手设备和整机客户端共用设备侧仲裁。推理、遥操作映射和数据采集由上层应用负责。

## 安装与外部调用

按[节点构建](../nodes/README.md)启用设备后安装到独立前缀。安装包版本为 2.0.0，C++ 和 Python 必须与 v2 服务匹配。旧版 IDL 只用于协议追溯。命令以 Ubuntu 22.04、CPython 3.10 和默认 lib 目录为例。

```bash
prefix="$PWD/build/sdk-install"
cmake --install build/devices --prefix "$prefix"
export CMAKE_PREFIX_PATH="$prefix:$PWD/work/deps-install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$PWD/work/deps-install/lib:$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$prefix/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
python3 -c 'from rocos_robot import RobotClient'
```

独立项目的 CMakeLists.txt 可以直接使用以下目标。

```cmake
find_package(rocos_robot 2 CONFIG REQUIRED)
add_executable(client main.cpp)
target_link_libraries(client PRIVATE rocos::robot rocos::hands)
```

SDK 依赖兼容的 Fast DDS、Fast CDR 和线程库。Python 扩展须匹配构建时的 Python ABI。节点还需要 yaml-cpp，双臂节点需配套的 v4、dualarm 和 libcurl。安装前缀不含外部依赖和仿真器。安装时关闭 Python 可用 `-DROCOS_BUILD_ROBOT_PYTHON=OFF` 重新配置构建。

v2 的 C++ 动作为有界序列。建议先执行 `auto s = client.acquire(mask);`，再用 `action.q(s.reference());` 赋初始值，避免对空向量写下标。每个动作必须完整提供当前布局长度。Python 的命名参数从 READY 状态读取每只手的通道数。网络时钟与手布局参见[配置指南](../config/README.md)。

### 制作本地分发包

在 Linux 本机构建完成后，执行 `python3 scripts/package_robot_sdk.py build/devices build/packages`。脚本在临时目录安装，替换示例 YAML 中的 USB 序列号，加入[安装说明](INSTALL.txt)，生成带版本和机器架构的 tar.gz，若目标文件已存在则拒绝覆盖。版本号来自导出的 CMake 配置。依赖库需要另外准备，CMake 查找要求 Fast DDS 3.6.2.0、Fast CDR 2.3.6。打包不会上传文件。
