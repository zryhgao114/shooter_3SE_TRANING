# Watch / Trace / Runtime

## Selective Watch

Watch 是订阅制。没有 PC 订阅时不会周期发送全部变量。

```cpp
RM_WATCH_F32("gimbal", "pitch", pitch, "rad", 200, 1000)
```

PC 选择变量后 MCU 才创建 active slot。默认最多由 `RM_STUDIO_MAX_WATCH` 控制。

## Trace

Trace 默认只在 PC 开启 capture 后记录。探针提供：

```text
RM_TRACE_DECLARE
RM_TRACE_EVENT
RM_TRACE_EVENT_VALUE
RM_TRACE_SCOPE
```

Ring 满或多 producer 冲突时直接 drop 诊断事件，不在车辆任务里等待。

## Runtime Viewer

Runtime Provider 是可选回调，仅在 PC 请求任务页时抓取 RTOS 状态。公共库不 include FreeRTOS 头文件。
