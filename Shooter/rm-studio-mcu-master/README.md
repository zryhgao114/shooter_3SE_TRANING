# RM Studio MCU

**RM Studio MCU** 是 RM Studio 的独立嵌入式设备端调试库，面向 STM32 等 MCU，提供参数调节、实时变量监控、Trace、Runtime Viewer、会话安全控制和 Flash 配置持久化。

它不是 BSP，也不拥有 UART / USB / RTOS / Flash。库只通过很薄的 callback 接口使用你现有工程能力，因此可以保持低侵入、低耦合。

当前版本：**v2.5.6**  
协议：**Tune Protocol v2**  
语言：**C++17**

## 特性

- Tune 参数 registry：参数就地绑定，不维护中央大表；
- Live / SafeOnly / KillOnly / ReadOnly 写策略；
- Heartbeat session，断连自动丢弃未保存临时参数；
- A/B Flash slot + generation + CRC16；
- 固件默认值 fingerprint 迁移；
- Selective Watch：只采 PC 实际订阅的变量；
- 带 bandwidth budget 的监控发送；
- Trace ring：满时 drop，不阻塞控制任务；
- 可选 Runtime Provider：按 PC 请求读取 RTOS 状态；
- UART / USB 共用同一套 protocol；
- 核心无 HAL / STM32Cube / FreeRTOS 依赖；
- 核心无动态堆分配；
- 内置 CRC16，不依赖原工程 `crc_check`；
- 可直接 `add_subdirectory()` 接入。

## 目录

```text
rm-studio-mcu/
├─ include/
│  ├─ rm_studio/           # Watch / Trace / Monitor / Runtime
│  └─ tune/                # 参数、协议、存储、Session
├─ src/
│  └─ tune/
├─ examples/
│  ├─ host_minimal/
│  └─ stm32_port_template/
├─ tests/
├─ docs/
├─ CMakeLists.txt
├─ LICENSE
├─ COPYING.GPLv3
└─ README.md
```

## 最快接入

```cmake
add_subdirectory(third_party/rm-studio-mcu)
target_link_libraries(your_firmware PRIVATE rm_studio::mcu)
```

定义参数：

```cpp
#include "tune/bind.hpp"

float kp = 8.0f;
TUNE_BIND_F32("chassis", "kp", kp,
              0.0f, 50.0f, 0.1f,
              tune::WritePolicy::Live)
```

定义监控变量：

```cpp
#include "rm_studio/bind.hpp"

float motor_speed = 0.0f;
RM_WATCH_F32("motor", "speed", motor_speed, "rad/s", 100, 500)
```

平台只需要提供现有接口 adapter：

```cpp
rm_studio::Transport transport{ctx, TryRead, TryWrite};
rm_studio::Clock clock{ctx, NowMs, NowUs, CycleCounter, cycle_hz};
tune::StorageBackend storage{ctx, slot_size, FlashRead, FlashErase, FlashWrite};
```

然后创建：

```cpp
auto params = tune::Registry::FromLinker();
tune::ConfigStore store(params, storage);
store.Init();

tune::Service tune_service("BOARD", store,
                           {NowMs, VehicleState, ctx});

rm_studio::MonitorService monitor(
    "BOARD", rm_studio::WatchRegistry::FromLinker(), clock);

rm_studio::StudioRuntime runtime(transport, monitor, &tune_service);
```

在低优先级任务或事件循环中调用：

```cpp
runtime.ProcessOneSlice();
```

完整接入流程见 [docs/QUICK_START_CN.md](docs/QUICK_START_CN.md) 和 [docs/PORTING_CN.md](docs/PORTING_CN.md)。

## Host 编译测试

```bash
cmake -S . -B build -DRM_STUDIO_BUILD_TESTS=ON -DRM_STUDIO_BUILD_EXAMPLES=ON
cmake --build build
ctest --test-dir build --output-on-failure
./build/examples/host_minimal/rm_studio_host_minimal
```

## 设计边界

RM Studio MCU 应放在**应用软件层与现有驱动层之间**：

```text
RM Studio PC
     │
 UART / USB byte stream
     │
RM Studio MCU
     │
existing BSP / Flash / RTOS / app APIs
```

不要为了接入本库重写现有 BSP，也不要再创建第二套 UART/USB 业务协议。

## 文档

- [实际现况与 V256 差异](docs/ACTUAL_STATUS_CN.md)
- [完整移植指南](docs/MIGRATION_FULL_CN.md)
- [STM32 接入速查](docs/STM32_INTEGRATION_CHEATSHEET_CN.md)
- [快速接入](docs/QUICK_START_CN.md)
- [平台移植](docs/PORTING_CN.md)
- [参数系统](docs/PARAMETERS_CN.md)
- [Flash 持久化](docs/FLASH_STORAGE_CN.md)
- [Watch / Trace / Runtime](docs/WATCH_TRACE_RUNTIME_CN.md)
- [资源配置](docs/RESOURCE_CONFIG_CN.md)
- [自动 Registry / linker](docs/LINKER_REGISTRY_CN.md)
- [PC 兼容关系](docs/PC_COMPATIBILITY_CN.md)
- [Git 发布说明](docs/GIT_PUBLISH_CN.md)

## License

RM Studio MCU 原创代码采用 **GNU Lesser General Public License v3.0 or later**：

```text
SPDX-License-Identifier: LGPL-3.0-or-later
```

LGPLv3 是基于 GPLv3 条款并附加 library-specific permissions 的许可证。本仓库同时提供 `LICENSE`（LGPLv3）与 `COPYING.GPLv3`（GPLv3）文本。

对于嵌入式静态链接后向第三方发布固件的场景，请阅读 LGPLv3 关于 Combined Work / relinking 的实际义务；不要把“LGPL”理解成静态链接后完全没有发布要求。

Copyright (C) 2026 zzy
