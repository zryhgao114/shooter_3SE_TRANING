# STM32 接入速查

## 最小对象关系

```cpp
auto params = tune::Registry::FromLinker();

tune::ConfigStore config(params, storage);
config.Init();

tune::Service tune_service(
    "BOARD",
    config,
    {NowMs, VehicleState, nullptr}
);

rm_studio::Clock clock{
    nullptr,
    NowMs,
    NowUs,
    nullptr,
    0
};

rm_studio::TraceRecorder::Global().Configure(clock);

rm_studio::MonitorService monitor(
    "BOARD",
    rm_studio::WatchRegistry::FromLinker(),
    clock
);

rm_studio::Transport transport{
    nullptr,
    TryRead,
    TryWrite
};

rm_studio::StudioRuntime runtime(
    transport,
    monitor,
    &tune_service
);
```

低优先级执行：

```cpp
runtime.ProcessOneSlice();
```

## 平台必须提供的最小能力

```text
1. non-blocking RX
2. non-blocking TX
3. millisecond clock
4. microsecond clock（Watch/统计建议提供）
5. VehicleState
6. Flash read
7. Flash erase slot
8. Flash write
```

如果暂时不需要 Flash 持久化，可以在 bring-up 阶段先只验证 transport/monitor，再接正式 storage；正式 Tune Save 功能必须提供有效 StorageBackend。

## 强烈不建议

```text
不要修改 HAL
不要修改底层 UART 驱动结构
不要修改 USB CDC 底层架构
不要重新造 transport framework
不要把 RM Studio 放进高频 ISR
不要在 ISR 里写 Flash
不要把 Runtime Viewer 周期性常开
不要同时编译旧 V256 rm_studio 和新独立库
```
