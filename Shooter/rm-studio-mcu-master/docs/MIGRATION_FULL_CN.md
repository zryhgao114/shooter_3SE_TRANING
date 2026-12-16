# RM Studio MCU v2.5.6｜完整移植指南

本文分两种情况：

1. **原 V256 / 原 RM 工程已经存在 `boards/common/rm_studio`**；
2. **一个新的 STM32/C++ 工程第一次接 RM Studio MCU**。

---

# A. 从 V256 原工程迁移到独立 Git 单库

## A1. 原则

不要把新库和旧：

```text
boards/common/rm_studio
```

同时编译。

否则会出现：

- duplicate symbols；
- 两份 registry/runtime；
- CRC implementation 重复；
- 行为难以判断。

迁移完成后，构建系统只能有一个 RM Studio MCU 实现来源。

## A2. 推荐放置位置

例如：

```text
YourRobot/
├── app/
├── boards/
├── components/
└── third_party/
    └── rm-studio-mcu/
```

也可以使用 Git submodule：

```powershell
git submodule add https://gitee.com/ZZY-YES/rm-studio-mcu.git third_party/rm-studio-mcu
```

## A3. CMake 接入

删除/停用原来把：

```text
boards/common/rm_studio
boards/common/rm_studio/tune
```

加入 target 的 CMake 逻辑。

加入：

```cmake
add_subdirectory(third_party/rm-studio-mcu)

target_link_libraries(your_firmware
    PRIVATE
        rm_studio::mcu
)
```

库会自动公开：

```text
third_party/rm-studio-mcu/include
```

因此原来大部分：

```cpp
#include "rm_studio/..."
#include "tune/..."
```

不需要改。

## A4. 非 CMake 工程

加入 include path：

```text
rm-studio-mcu/include
```

编译以下 `.cpp`：

```text
src/monitor_frame.cpp
src/monitor_service.cpp
src/studio_runtime.cpp
src/trace.cpp
src/watch.cpp
src/tune/config_store.cpp
src/tune/crc.cpp
src/tune/frame.cpp
src/tune/registry.cpp
src/tune/service.cpp
```

## A5. 原 CRC 依赖

独立库已经内置 RM Studio 使用的 CRC16。

因此**仅就 RM Studio MCU 本库而言**，不再需要：

```text
boards/third_party/crc_check
```

但如果你机器人其他模块仍在使用 `crc_check`，不要因为 RM Studio 迁移把它从整个项目删除。

## A6. 原参数声明

原来的：

```cpp
#include "tune/bind.hpp"

float kp = 8.0f;

TUNE_BIND_F32(
    "chassis",
    "kp",
    kp,
    0.0f,
    50.0f,
    0.1f,
    tune::WritePolicy::Live
)
```

继续保留。

不要重新建立中央参数表。

## A7. 原 Watch 声明

原来的：

```cpp
#include "rm_studio/bind.hpp"

float motor_speed = 0.0f;

RM_WATCH_F32(
    "motor",
    "speed",
    motor_speed,
    "rad/s",
    100,
    500
)
```

继续保留。

---

# B. 全新 STM32 工程第一次接入

## B1. 架构位置

推荐：

```text
Application / control tasks
          │
          │ parameters / variables
          ▼
     RM Studio MCU
          │
          │ callback only
          ▼
existing UART / USB / Flash / Clock / RTOS APIs
```

RM Studio 不应该进入：

- 电机 ISR；
- IMU ISR；
- 高频 PID ISR；
- CAN ISR 主路径；
- 硬实时控制关键段。

## B2. 第一步：加入库

CMake：

```cmake
add_subdirectory(third_party/rm-studio-mcu)
target_link_libraries(your_firmware PRIVATE rm_studio::mcu)
```

要求：

```text
C++17
```

## B3. 第二步：定义 Tune 参数

例如：

```cpp
#include "tune/bind.hpp"

float chassis_kp = 8.0f;
float chassis_kd = 0.30f;
float max_vx = 4.5f;

TUNE_BIND_F32(
    "chassis", "kp", chassis_kp,
    0.0f, 50.0f, 0.1f,
    tune::WritePolicy::Live
)

TUNE_BIND_F32(
    "chassis", "kd", chassis_kd,
    0.0f, 20.0f, 0.01f,
    tune::WritePolicy::Live
)

TUNE_BIND_F32_UNIT(
    "chassis", "max_vx", max_vx, "m/s",
    0.0f, 10.0f, 0.1f,
    tune::WritePolicy::SafeOnly
)
```

建议：

- PID 小范围实时可调：`Live`；
- 可能导致突然运动的参数：`SafeOnly`；
- 结构/方向类高风险参数：`KillOnly`；
- 仅用于观察：`ReadOnly`。

## B4. 第三步：定义 Watch

```cpp
#include "rm_studio/bind.hpp"

float yaw = 0.0f;
float yaw_target = 0.0f;
int16_t yaw_current = 0;

RM_WATCH_F32("gimbal", "yaw", yaw, "rad", 100, 500)
RM_WATCH_F32("gimbal", "yaw_target", yaw_target, "rad", 100, 500)
RM_WATCH_I16("gimbal", "yaw_current", yaw_current, "raw", 50, 500)
```

这里：

```text
100 = 推荐 Hz
500 = 最大允许 Hz
```

PC 实际只采订阅的变量。

## B5. 第四步：接 Transport

接口：

```cpp
struct rm_studio::Transport {
    void* ctx;
    int32_t (*try_read)(void*, uint8_t*, std::size_t);
    int32_t (*try_write)(void*, const uint8_t*, std::size_t);
};
```

要求 `try_read`：

```text
> 0   本次读取字节数
= 0   当前没有数据
< 0   错误
```

要求 `try_write`：

当前 runtime 最适合对接**非阻塞且能够接受完整帧**的发送接口。

成功接受完整帧时返回：

```text
len
```

### UART 例子

```cpp
int32_t DebugTryRead(void*, uint8_t* dst, std::size_t cap)
{
    return ExistingUartRxPop(dst, cap);
}

int32_t DebugTryWrite(void*, const uint8_t* src, std::size_t len)
{
    return ExistingUartTxTrySubmit(src, len)
        ? static_cast<int32_t>(len)
        : 0;
}
```

### USB CDC 例子

```cpp
int32_t DebugUsbTryRead(void*, uint8_t* dst, std::size_t cap)
{
    return ExistingUsbCdcRxPop(dst, cap);
}

int32_t DebugUsbTryWrite(void*, const uint8_t* src, std::size_t len)
{
    return ExistingUsbCdcTxTrySubmit(src, len)
        ? static_cast<int32_t>(len)
        : 0;
}
```

UART 与 USB 二选一时，只替换 `Transport`，业务协议不变。

## B6. 第五步：接 Clock

```cpp
uint32_t RMNowMs(void*)
{
    return ExistingNowMs();
}

uint32_t RMNowUs(void*)
{
    return ExistingNowUs();
}
```

创建：

```cpp
rm_studio::Clock clock{
    nullptr,
    RMNowMs,
    RMNowUs,
    nullptr,
    0
};
```

如果已有 DWT cycle counter，可以额外提供：

```text
cycle_counter
cycle_hz
```

不是强制。

## B7. 第六步：接 VehicleState

Tune 写权限最终由 MCU 判断。

```cpp
tune::VehicleState RMVehicleState(void*)
{
    switch (robot_mode) {
    case ROBOT_KILL:
        return tune::VehicleState::Kill;

    case ROBOT_SAFE:
        return tune::VehicleState::Safe;

    case ROBOT_RUNNING:
        return tune::VehicleState::Running;

    case ROBOT_FAULT:
        return tune::VehicleState::Fault;

    default:
        return tune::VehicleState::Armed;
    }
}
```

不要只依靠 PC UI 做安全限制。

## B8. 第七步：规划 Flash A/B slot

接口：

```cpp
struct tune::StorageBackend {
    void* ctx;
    std::size_t slot_size;

    bool (*read)(
        void*, uint8_t slot,
        std::size_t offset,
        void* dst,
        std::size_t len
    );

    bool (*erase)(
        void*, uint8_t slot
    );

    bool (*write)(
        void*, uint8_t slot,
        std::size_t offset,
        const void* src,
        std::size_t len
    );
};
```

必须准备：

```text
slot 0
slot 1
```

两个 slot 擦除必须相互独立。

默认：

```text
TUNE_MAX_SNAPSHOT = 2304 bytes
```

实际 Flash slot 至少需要覆盖实际 snapshot，建议按 MCU 的**完整 erase sector/page 边界**分配，常见可以直接每个 slot 给 4 KiB 或更大，但最终以你的芯片 Flash erase geometry 为准。

例如：

```cpp
tune::StorageBackend storage{
    &flash_ctx,
    4096,
    FlashRead,
    FlashErase,
    FlashWrite
};
```

### Flash callback 原则

`read(slot, offset, ...)`

负责把：

```text
slot + offset
```

映射到真实 Flash 地址。

`erase(slot)`

只擦对应 slot。

`write(slot, offset, ...)`

不能跨出该 slot。

如果现有 BSP 已经提供 Flash API，直接调用现有 API，不要为 RM Studio 新造一层 Flash driver。

## B9. 第八步：初始化 ConfigStore

```cpp
auto params = tune::Registry::FromLinker();

tune::ConfigStore store(
    params,
    storage
);

const auto boot = store.Init();
```

`Init()` 会：

1. 读取两个 Flash slot；
2. 校验 magic / format / CRC；
3. 比较 generation；
4. 选择较新的有效 slot；
5. 处理 schema；
6. 处理 firmware factory default fingerprint；
7. 恢复运行参数。

## B10. 第九步：创建 Tune Service

```cpp
tune::RuntimeHooks hooks{
    RMNowMs,
    RMVehicleState,
    nullptr
};

tune::Service tune_service(
    "BOARD",
    store,
    hooks
);
```

`"BOARD"` 可以换成实际设备名，例如：

```text
GIMBAL
CHASSIS
SHOOT
DJI-A
```

## B11. 第十步：创建 Monitor Service

```cpp
rm_studio::TraceRecorder::Global().Configure(clock);

rm_studio::MonitorService monitor(
    "BOARD",
    rm_studio::WatchRegistry::FromLinker(),
    clock
);
```

如果你有 RTOS Runtime Viewer，再传 `RuntimeProvider`。

没有则保持默认空 provider。

## B12. 第十一步：创建 StudioRuntime

```cpp
rm_studio::Transport transport{
    nullptr,
    DebugTryRead,
    DebugTryWrite
};

rm_studio::StudioRuntime studio(
    transport,
    monitor,
    &tune_service
);
```

建议全部对象：

- 静态；
- 全局静态；
- 或由 Application 生命周期长期持有。

不要在循环中重复构造。

## B13. 第十二步：低优先级运行

最简单：

```cpp
for (;;) {
    studio.ProcessOneSlice();
    ExistingDelayOrYield();
}
```

FreeRTOS 建议：

```cpp
void RMStudioTask(void*)
{
    for (;;) {
        studio.ProcessOneSlice();

        const uint32_t wait_ms = monitor.RecommendedWaitMs();

        if (wait_ms == 0xFFFFFFFFu) {
            // 没有 session 时可以等待 RX event / notification。
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        } else {
            ulTaskNotifyTake(
                pdTRUE,
                pdMS_TO_TICKS(wait_ms)
            );
        }
    }
}
```

USB/UART RX callback 最好只：

```text
写入现有 RX ring
+
notify RM Studio task
```

不要在 ISR 里面运行完整协议解析。

## B14. Runtime Viewer 可选接入

提供：

```cpp
rm_studio::RuntimeProvider provider{
    ctx,
    SnapshotPage
};
```

`SnapshotPage` 只有在 PC 请求时才会被调用。

不要另外创建一个周期性 Runtime 采样线程。

## B15. Linker registry 注意事项

Tune / Watch 使用 GNU section：

```text
rm_tune_params
rm_studio_watch
```

独立库已经把 section boundary symbol 做成 weak，所以**一个参数都没有**或**一个 Watch 都没有**时可以正常链接。

正常 GNU ld / Arm GNU Toolchain 构建时，descriptor section 会由链接器聚合。

如果你的自定义 linker script 使用非常激进的 section discard / LTO / GC 策略，应检查最终 ELF：

```text
rm_tune_params
rm_studio_watch
```

是否存在。

绑定宏已经带：

```text
used
section(...)
```

但自定义 linker script 如果明确丢弃相关 section，仍需要修 linker script。

## B16. 配置资源上限

可以在编译选项或公共配置头中调整：

```text
RM_STUDIO_MAX_WATCH
RM_STUDIO_MAX_TRACE_EVENTS
RM_STUDIO_RX_BUFFER
RM_STUDIO_TX_BUFFER
RM_STUDIO_HEARTBEAT_TIMEOUT_MS
RM_STUDIO_DEFAULT_BUDGET_BPS

TUNE_MAX_PARAMS
TUNE_MAX_FRAME
TUNE_MAX_SNAPSHOT
```

不要直接为了“看起来大”把所有上限拉高。

嵌入式建议按实际资源定。

## B17. 第一次上板验证顺序

建议严格按顺序：

### Step 1

先不开 Flash 写，只验证：

```text
库编译
link
启动
无 HardFault
```

### Step 2

接 UART/USB：

```text
PC Hello
Heartbeat
GetInfo
```

### Step 3

验证参数 catalog：

```text
参数数量
group/name
类型
min/max/step
```

### Step 4

验证临时 Write：

```text
写入 RAM
不 Save
断连
恢复 committed value
```

### Step 5

验证 Save：

```text
写参数
Save
复位 MCU
参数恢复
```

### Step 6

破坏 slot 0：

```text
确认 slot 1 仍可恢复
```

再反向测试。

### Step 7

修改固件 factory default：

```text
重新刷固件
检查 factory fingerprint 迁移
```

### Step 8

Watch：

```text
不订阅 -> 不持续发
订阅 1 个 -> 只发 1 个
取消 -> 停止
```

### Step 9

逐步增加 Watch，确认：

```text
控制周期无明显抖动
带宽 budget 正常
```

### Step 10

最后再打开：

```text
Trace
Runtime Viewer
```

---

# C. 从 V256 原工程替换时的最小改动总结

如果原工程本来已经正确接好了 RM Studio，最小迁移通常是：

```text
1. 把独立 repo 放入 third_party/
2. CMake 改为 link rm_studio::mcu
3. 停止编译 boards/common/rm_studio 原副本
4. 保持原 #include
5. 保持原 TUNE_BIND / RM_WATCH
6. 保持原 UART/USB adapter
7. 保持原 Flash backend
8. 保持原 VehicleState
9. 删除“仅 RM Studio 使用”的旧 CRC adapter 依赖
10. PC 做一次完整协议回归
```

不要重新设计整个底层。

---

# D. 迁移完成判定

必须同时满足：

```text
[ ] 只有一个 RM Studio MCU 实现被编译
[ ] C++17 编译通过
[ ] 无 duplicate symbol
[ ] Tune catalog 正常
[ ] Watch catalog 正常
[ ] Hello/Heartbeat 正常
[ ] RAM 临时参数正常
[ ] Save/Discard 正常
[ ] 断连 session 正常
[ ] A/B Flash 复位恢复正常
[ ] SafeOnly/KillOnly MCU 侧限制正常
[ ] 不订阅 Watch 时没有持续流量
[ ] 原控制任务实时性没有明显退化
```

完成这些以后，才建议把独立库替换原 `boards/common/rm_studio` 作为正式工程依赖。
