# 通用通信 SDK

已实现 Node、类型化 Publisher/Subscriber、异步 ServiceClient/ServiceServer。

公共 API 位于 `include/rocos/comm/`，DDS 适配位于 `src/node.cpp`。业务端通过生成的类型支持类调用，无需创建原生 DDS 实体。

行为和限制见 [通信契约](../docs/communication-contract.md)。

## 外部项目

```cmake
find_package(rocos_comm 0.1 REQUIRED CONFIG)
rocos_generate_idl(my_types FILES MyTypes.idl)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE rocos_comm::rocos_comm my_types)
```

通过 `CMAKE_PREFIX_PATH` 指向框架和依赖安装目录，通过 `FASTDDSGEN_EXECUTABLE` 指向固定版本生成器。应用 IDL 在自己的构建目录生成。

```cpp
#include <rocos/comm/service.hpp>
#include <MyTypesPubSubTypes.hpp>

rocos::comm::Node node({42, "sensor_app", "cell_a", {}});
auto pub = node.publisher<my_app::ReadingPubSubType>(
    "topics/reading/v1", rocos::comm::Qos::state());
auto sub = node.subscriber<my_app::ReadingPubSubType>(
    "topics/reading/v1", rocos::comm::Qos::state());
// pub.publish(value) 返回 Status；sub.take() 返回 Result<Reading>。
```

完整独立工程见 [tests/external_app](../tests/external_app)，Service 用法见 [examples/robot/main.cpp](../examples/robot/main.cpp)。
