# Data_Collect：开环激励任务

`Data_Collect.c/.h` 是一个独立的开环激励模块：

- 不调用 `DM6006Control`、`DJI3508Control` 等电机控制函数；
- 不包含电机 `motor_t`、PID 结构体；
- 不依赖正常控制任务的 PID 状态；
- 直接构造 CAN 帧，通过工程已有的 `Send_Data()` 发送。

## 1. 能激励哪些对象

当前模块对 MIT 模式的 Yaw（DM6006）/ Pitch（DM4310，帧 0x06）注入力矩、对 DJI3508 注入电流，用于拟合速度环对象。
Dial（DM4310）是**位置速度模式**（float P_des/V_des），没有力矩开环接口；
`DataCollect_Start()` 对它返回 false，非目标时只发失能帧，不会向它发 MIT 位域帧。

| 目标 | 指令单位 | 协议限幅 | CAN 通道 / ID |
|---|---|---|---|
| Yaw（DM6006） | 力矩 N·m | ±20 | CAN1 / 0x007 |
| Pitch（DM4310，MIT） | 力矩 N·m | ±10 | CAN2 / 0x06 |
| Dial（DM4310，位置速度模式） | 不支持力矩开环激励（`Start()` 返回 false） | — | CAN2 / 0x108（仅发失能帧） |
| Shooter 1/2/3（DJI3508） | C620 电流指令 | ±16000 | CAN1 / 0x200 |

注意：

- 它是**开环**，不包含位置环。外环位置对象（位置 PID 输出到角度）需要保留速度环或另行测试，不能直接用本模块注入位置/速度闭环。
- 协议限幅只是防止帧溢出，不是安全幅值。实际测试请从小幅值开始。
- 方向假设与当前工程一致（各电机方向宏均为正向）。如果改了电机方向或 CAN ID，需要同步改 `Data_Collect.c` 顶部的常量。
- 每个 1ms 周期会对四个对象都发帧：目标对象发激励，其他对象发零指令/失能帧。

## 2. 默认接管正常控制

默认 `DATA_COLLECT_TAKE_OVER_CONTROL = 1`：测试开始时模块会：

1. 挂起 `CANTransmit` 任务；
2. 挂起 `GymbaTask`、`ShootTask`；
3. 清空三路 CAN 发送队列中已经排队的旧帧；
4. 发送目标电机的使能/清错帧，然后开始按 1ms 发送激励；
5. 结束时对全部电机发送 5ms 零指令，再恢复上述任务。

这会依赖工程里的三个任务句柄符号：

```text
GymbaTaskHandle
ShootTaskHandle
CANTransmitHandle
```

因此建议：

- 在 `TaskInit()` 中，其他任务都 `xTaskCreate` 完成之后调用 `DataCollect_Init()`；
- `DataCollect_Start()` 在任务上下文调用（不能在中断里调用）；
- 开始测试前把遥控器置于安全/锁定状态，并确保机构有足够活动空间；结束时恢复正常控制任务，如果此时状态机处于运行态，它们会立即接管电机；
- 测试期间其他电机都是零力矩/零电流，云台或拨盘可能会因重力下落，台架测试前要固定或托住。

如果移植到其他工程，把 `DATA_COLLECT_TAKE_OVER_CONTROL` 设为 0 即可去掉这些任务句柄依赖。此时本模块只负责发帧，**必须由调用者自行保证没有其他任务往同一电机发控制帧**，否则总线上会出现两套指令，无法保证开环效果。

## 3. 集成方式

把 `Data_Collect.c`、`Data_Collect.h` 加入 Keil 工程，并加入 include 路径，然后在 `Task/TaskInit()` 里所有任务创建之后调用一次：

```c
if (!DataCollect_Init())
{
    /* 任务创建失败，检查 FreeRTOS 堆和 DATA_COLLECT_TASK_STACK */
}
```

`DataCollect_Init()` 会创建内部任务 `DataCollect_Task`。任务空闲时阻塞在任务通知上，不占 CPU。

启动一次测试示例：

```c
DataCollect_Config_t cfg = {
    .motor = DATA_COLLECT_MOTOR_PITCH,  /* DM4310，力矩 N·m 指令 */
    .wave = DATA_COLLECT_WAVE_STEP,
    .offset = 0.0f,
    .amplitude = 50.0f,                 /* 小信号，只作示例 */
    .frequency_hz = 0.0f,               /* STEP 不用 */
    .pre_ms = 500U,                     /* 先保持 offset 500ms */
    .duration_ms = 2000U,               /* 激励持续 2s */
    .prbs_bit_ms = 20U,                 /* PRBS 才用 */
    .prbs_seed = 1U
};

if (DataCollect_Start(&cfg))
{
    /* 然后用 DataCollect_IsRunning()/GetState() 轮询结束 */
}
```

波形定义：

- `STEP`：`pre_ms` 阶段保持 `offset`；激励阶段恒为 `offset + amplitude`。
- `SINE`：`pre_ms` 阶段保持 `offset`；激励阶段为  
  `offset + amplitude * sin(2*pi*frequency_hz*t)`。
- `PRBS`：`pre_ms` 阶段保持 `offset`；激励阶段为 `offset + amplitude` 或
  `offset - amplitude`，每 `prbs_bit_ms` 切换一次。

`DataCollect_Config_t` 会在 `DataCollect_Start()` 中复制，调用后可以释放/覆盖原结构体。

状态值：

```text
IDLE / PRE_DELAY / RUNNING / DONE / STOPPED / ERROR
```

测试结束后状态是 `DONE`；调用 `DataCollect_Stop()` 提前停止后是 `STOPPED`。
`DataCollect_Stop()` 只设置停止请求，任务会在下一个周期发零指令并恢复控制任务；不要依赖它在同一时刻立即切断。

## 4. 数据采集

本模块只发激励，不采集反馈。反馈继续通过原有 RM Studio Watch 获取。

为了方便把**实际施加的输入**和反馈同步记录，模块导出了：

```c
extern volatile float    g_data_collect_input;
extern volatile uint32_t g_data_collect_elapsed_ms;
extern volatile uint32_t g_data_collect_tx_errors;
```

- `g_data_collect_input`：当前施加给目标电机的指令，单位随目标类型变化（见上面的表）；
- `g_data_collect_elapsed_ms`：本次测试经过的 ms；
- `g_data_collect_tx_errors`：发送失败计数，正常应为 0。

可以在 `RM_studio_task.c` 中把它们注册为 Watch（需要包含 `Data_Collect.h`）：

```c
RM_StudioRegisterWatchF32("DataCollect", "Input",
                          &g_data_collect_input, "", 100, 500);
RM_StudioRegisterWatchU32("DataCollect", "ElapsedMs",
                          &g_data_collect_elapsed_ms, "ms", 100, 500);
RM_StudioRegisterWatchU32("DataCollect", "TxErrors",
                          &g_data_collect_tx_errors, "", 10, 50);
```

注意：

- PRBS 的 `prbs_bit_ms` 不要小于 PC 端 Watch 采样周期，否则输入变化比日志采样快，MATLAB 里无法准确重建输入；
- 建议 `pre_ms` 至少留几百 ms，方便在 PC 端开始记录后再触发阶跃，并让旧 CAN 帧完全过去；
- 结束后的 5ms 零指令也是一个明显的“输入回到 0”标记。

## 5. 配置宏

可以在编译参数中覆盖：

```text
DATA_COLLECT_TASK_STACK           默认 512（字）
DATA_COLLECT_TASK_PRIORITY        默认 6
DATA_COLLECT_PERIOD_MS            默认 1ms
DATA_COLLECT_STOP_NEUTRAL_MS      默认 5ms
DATA_COLLECT_TAKE_OVER_CONTROL    默认 1
```

`DataCollect_Start()` 会检查参数：目标电机、波形、幅值/偏置是否在协议范围内、
正弦频率是否合理、PRBS bit 时间是否非零、`pre_ms + duration_ms` 是否溢出等。
参数非法时返回 `false`，不会接管控制。

## 6. 已知边界

- 没有读取反馈做闭环保护，只能靠 CAN 协议限幅、`amplitude` 设置、有限
  `duration_ms` 和 `DataCollect_Stop()`；请务必保证台架安全。
- 目标电机的使能/清错只在测试开始时发一次；如果测试中电机自己报错，需要重新
  `DataCollect_Start()`。
- 没有实现 CAN bus-off 恢复；测试时确保 CAN 线连接正常。正常 `CANTransmit`
  任务被挂起期间不会做总线恢复。
- 已发送到硬件 TX FIFO 的历史帧无法在软件层清掉，`pre_ms` 阶段会覆盖这段过渡。
- 本模块不修改工程原有的 CAN ID、电机参数和正常控制代码。
