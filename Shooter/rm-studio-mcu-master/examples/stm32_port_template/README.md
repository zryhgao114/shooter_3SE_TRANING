# STM32 接入模板

这里不是一套新的 BSP。RM Studio MCU 只要求应用层把**现有** UART/USB、时钟、Flash、RTOS 能力通过回调接进来。

建议在你的工程中新增一个很薄的 `rm_studio_port.cpp`，只做以下映射：

1. `Transport::try_read` → 现有 UART/USB RX ring 的非阻塞读取；
2. `Transport::try_write` → 现有 UART/USB TX 的非阻塞写入；
3. `Clock` → 现有 `millis/us` 或 DWT；
4. `StorageBackend` → 两个独立 Flash slot 的 read/erase/write；
5. `RuntimeHooks::vehicle_state` → 机器人当前 Kill/Safe/Running 状态；
6. 可选 `RuntimeProvider` → FreeRTOS/RTOS 现有公开任务统计 API。

完整代码骨架见 `rm_studio_port_skeleton.cpp`。里面的 `App*()` 函数是占位符，替换成你工程现有公开接口即可。
