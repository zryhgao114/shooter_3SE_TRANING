# 快速接入

## 1. 加到工程

### CMake

把仓库放到工程，例如：

```text
project/
├─ CMakeLists.txt
├─ app/
└─ third_party/
   └─ rm-studio-mcu/
```

顶层 CMake：

```cmake
add_subdirectory(third_party/rm-studio-mcu)
target_link_libraries(your_firmware PRIVATE rm_studio::mcu)
```

库要求 C++17，不依赖 HAL、CMSIS-RTOS、FreeRTOS、STM32Cube 或特定 UART 驱动。

### 非 CMake

把 `include/` 加入 include path，并编译 `src/` 与 `src/tune/` 下的 `.cpp`。

## 2. 在参数定义旁绑定

```cpp
#include "tune/bind.hpp"

float chassis_kp = 8.0f;
float max_vx = 4.5f;

TUNE_BIND_F32("chassis", "kp", chassis_kp,
              0.0f, 50.0f, 0.1f, tune::WritePolicy::Live)

TUNE_BIND_F32_UNIT("chassis", "max_vx", max_vx, "m/s",
                   0.0f, 10.0f, 0.1f,
                   tune::WritePolicy::SafeOnly)
```

参数表由链接器 section 自动聚合，不需要再维护中央 registry 文件。

## 3. 绑定监控变量

```cpp
#include "rm_studio/bind.hpp"

float motor_speed = 0.0f;
RM_WATCH_F32("motor", "speed", motor_speed, "rad/s", 100, 500)
```

`100` 是推荐采样 Hz，`500` 是该变量允许的最大 Hz。

## 4. 接 Transport / Clock / Flash

使用现有驱动映射到：

- `rm_studio::Transport`
- `rm_studio::Clock`
- `tune::StorageBackend`
- `tune::RuntimeHooks`

不要为了 RM Studio 再造一套 UART/USB/BSP。

## 5. 创建服务

```cpp
auto registry = tune::Registry::FromLinker();
tune::ConfigStore store(registry, storage);
store.Init();

tune::Service tune_service("BOARD", store,
                           {NowMs, VehicleState, nullptr});

rm_studio::MonitorService monitor(
    "BOARD", rm_studio::WatchRegistry::FromLinker(), clock);

rm_studio::StudioRuntime runtime(transport, monitor, &tune_service);
```

## 6. 低优先级执行

RX 到达、Watch 到期、Heartbeat lease 到期或 TX 需要重试时，在最低/低优先级调试任务调用：

```cpp
runtime.ProcessOneSlice();
```

不要放到电机控制 ISR、高频控制环或关键实时任务中。
