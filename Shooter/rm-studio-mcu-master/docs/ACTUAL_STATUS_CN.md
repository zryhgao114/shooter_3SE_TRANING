# RM Studio MCU v2.5.6｜实际现况说明

## 1. 结论

当前 `rm-studio-mcu` 是从 **RM Studio V256 原工程的 `boards/common/rm_studio` MCU 公共层**抽离出来的独立库版本。

它不是重新写的一套协议，也不是功能缩水版。当前独立库继续使用 V256 的 Tune / Watch / Trace / Runtime / Flash Config 核心设计，并保持 `rm_studio/...` 与 `tune/...` 的主要 include/API 结构。

但它也**不是逐字节复制**。为了真正成为可独立发布、可脱离原机器人 BSP 构建的 Git 单库，对 6 个核心文件做了必要的解耦修改。

## 2. 与 V256 源码的实际比对

比对基线：

```text
V256:
boards/common/rm_studio
boards/common/rm_studio/tune
```

独立库对应：

```text
include/rm_studio
include/tune
src
src/tune
```

核心源码/头文件共比对 **31 个**。

去除新增 SPDX/LGPL 文件头后：

```text
完全一致：25
独立库必要修改：6
```

6 个变化文件：

| 文件 | 独立库修改 | 原因 |
|---|---|---|
| `include/rm_studio/watch.hpp` | 空 registry 指针检查 | 没有 Watch descriptor 时也能安全运行 |
| `src/watch.cpp` | linker section 起止符号改为 weak | 独立工程没有 Watch section 时仍可链接 |
| `include/tune/registry.hpp` | 空 registry 指针检查 | 没有 Tune 参数时也能安全运行 |
| `src/tune/registry.cpp` | linker section 起止符号改为 weak | 独立工程没有 Tune section 时仍可链接 |
| `include/tune/crc.hpp` | 去掉原工程 CRC adapter 描述 | 独立库不再依赖原 BSP |
| `src/tune/crc.cpp` | 内置兼容 CRC16 实现 | 去掉 `boards/third_party/crc_check` 硬依赖 |

因此当前关系应理解为：

```text
V256 MCU common layer
        │
        ├── 25/31 核心文件逻辑原样保留
        │
        └── 6/31 文件做独立库化解耦
                 │
                 ▼
       rm-studio-mcu v2.5.6
```

## 3. 保留的核心功能

### Tune 参数系统

保留：

- linker-section 自动参数 registry；
- Stable ID；
- F32 / I32 / U32 / Bool 参数；
- factory value；
- min / max / step；
- 单次最大变化限制 `max_step`；
- `Live` / `SafeOnly` / `KillOnly` / `ReadOnly` 写策略；
- apply callback；
- session 临时修改；
- Save / Discard / ResetFactory；
- heartbeat session。

### Flash 配置

保留：

- A/B 双 slot；
- generation；
- CRC16；
- schema version；
- factory fingerprint；
- 新固件默认值变化后的自动迁移；
- 写后回读验证；
- committed / session 分离。

默认上限：

```text
TUNE_MAX_PARAMS    = 128
TUNE_MAX_FRAME     = 512
TUNE_MAX_SNAPSHOT  = 2304
```

### Selective Watch

保留：

- linker-section 自动 Watch registry；
- PC 按需订阅；
- recommended Hz / max Hz；
- active subscription table；
- bandwidth budget；
- heartbeat session；
- Sample frame。

### Trace

保留 Trace registry / recorder 和事件发送路径。

### Runtime Viewer

保留可选 `RuntimeProvider`。

RTOS 任务快照**不会周期性主动读取**，只有 PC 明确请求 Runtime Viewer 时才调用平台 callback。

### Transport

UART 和 USB 仍然只是 byte-stream transport：

```text
UART adapter ─┐
              ├─ same RM Studio protocol
USB adapter ──┘
```

不维护两套业务协议。

## 4. 当前独立库不包含什么

这个 Git 单库故意不包含：

- STM32 HAL；
- CubeMX/CubeIDE 工程；
- UART 驱动；
- USB CDC 驱动；
- FreeRTOS/CMSIS-RTOS；
- Flash driver；
- DJI Board / UICRM Board 专用层；
- PC 上位机；
- 原机器人 Application；
- 本地 Git 维护脚本；
- `tools/`；
- 原工程 `boards/third_party/crc_check`。

这些能力都由实际固件现有接口通过 callback 接进来。

## 5. 当前验证状态

### 已验证

Host 环境：

```text
C++17
GCC
-Wall
-Wextra
-Wpedantic
-Werror
```

CTest：

```text
rm_studio_crc              PASS
rm_studio_empty_registry   PASS
rm_studio_registry         PASS
rm_studio_config           PASS
rm_studio_protocol         PASS
rm_studio_monitor          PASS
```

总计：

```text
6 / 6 PASS
```

Host minimal example：

```text
params=1
watches=1
PASS
```

CRC：

独立实现与 V256 原 CRC 路径进行了 **1000 组生成测试向量兼容性比对：PASS**。

### 尚未在打包环境中声称验证

当前打包环境没有 Arm GNU Toolchain，因此：

```text
STM32/ARM cross compile：未在本次打包环境验证
真实 UART/USB 联机：需要目标板验证
真实 Flash page/sector：需要目标板验证
真实 RTOS Runtime Provider：需要目标板验证
```

这不代表接口不可用，而是这些结果不能用 Host 测试替代。

## 6. 版本兼容判断

独立库版本：

```text
RM Studio MCU v2.5.6
Tune Protocol v2
C++17
```

对于从 V256 原工程迁移：

- `#include "rm_studio/..."` 路径保持；
- `#include "tune/..."` 路径保持；
- Tune descriptor 宏保持；
- Watch descriptor 宏保持；
- Tune Protocol v2 核心保持；
- 原大工程的 CRC adapter 不再是本库依赖。

因此迁移重点不是重写参数和协议，而是：

```text
替换构建来源
+
把现有 UART/USB/Flash/Clock/VehicleState 接到 callback
+
删除旧 rm_studio 重复编译
```

## 7. 建议的仓库定位

```text
RM Studio
├── rm-studio-pc      PC 上位机
└── rm-studio-mcu     MCU 独立库
```

两边独立 Git 仓库，但协议必须保持版本兼容。

MCU 库本身应保持：

- 极简；
- 不拥有 BSP；
- 不拥有 transport 驱动；
- 不拥有 RTOS；
- 不修改用户现有底层；
- 不为了 RM Studio 再造一层平台框架。
