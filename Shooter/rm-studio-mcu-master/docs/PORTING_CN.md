# 平台接入说明

RM Studio MCU 的边界非常明确：**库只做调试协议与状态管理，平台仍由你的工程负责。**

## Transport

```cpp
struct Transport {
    void* ctx;
    int32_t (*try_read)(void*, uint8_t*, std::size_t);
    int32_t (*try_write)(void*, const uint8_t*, std::size_t);
};
```

要求：

- 非阻塞；
- `try_read` 没有数据时返回 `0`；
- 错误可返回负数；
- `try_write` 成功接受完整帧时返回 `len`；
- UART 和 USB 只需各做一个 adapter，协议层完全共用。

## Clock

至少提供 `now_ms` 和 `now_us`。`cycle_counter` 可选，用于更细的诊断统计。

## Flash Storage

`StorageBackend` 使用两个 slot：

```cpp
StorageBackend{
    ctx,
    slot_size,
    read,
    erase,
    write,
};
```

两个 slot 必须互相独立，擦除一个不能破坏另一个。库会用 generation + CRC 选择有效版本。

## VehicleState

参数写入权限最终由 MCU 侧判断，而不是只依赖 PC UI：

- `Live`：运行时允许；
- `SafeOnly`：仅安全状态；
- `KillOnly`：仅 Kill；
- `ReadOnly`：不允许修改。

请把你现有机器人状态机映射到 `tune::VehicleState`。

## RTOS

库不依赖 RTOS。使用 FreeRTOS/CMSIS-RTOS 时建议：

- 单独低优先级任务；
- UART/USB RX 回调只通知任务；
- 没有 session/watch/trace 时允许长期阻塞；
- Runtime Viewer 的任务快照只在 PC 明确请求时调用。

参考 `examples/stm32_port_template/`。
