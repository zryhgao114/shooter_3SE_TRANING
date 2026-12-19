# RM Studio MCU 固件封装说明

本目录是给 `rm-studio-mcu` 库用的固件侧适配层：

- `RM_Studio.h`：给固件其他模块（C 或 C++）调用的 C 接口
- `RM_Studio.cpp`：适配 STM32 HAL / UART / Flash / 时钟，并构造库对象

## 1. 为什么这样构建文件

这里改用库**公开的构造函数**：

```text
tune::Registry(descriptor_begin, descriptor_end)
rm_studio::WatchRegistry(descriptor_begin, descriptor_end)
```

在 RAM 中维护小规模 descriptor 表，由注册函数填入实际变量地址。这样：

- 应用可以把自己的增益变量、云台/拨盘/发射遥测变量指针传进来；
- 不依赖 `__start_` / `__stop_` linker section 符号，AC6/armclang 也能用；
- 不需要修改 `rm-studio-mcu` 库源码。

代价是：**本文件不再自动收集散落在其他文件里的 `TUNE_BIND_*` / `RM_WATCH_*` 宏**。
所有需要暴露给 PC 的参数和监控量都要通过本文件提供的注册函数登记。

## 2. 正确的注册顺序

所有 `RM_StudioRegister*` 函数必须在 `RM_StudioInit()` 之前调用；注册的指针必须
在固件整个生命周期内有效（全局变量、static 变量或 static 结构体成员）。

```cpp
#include "RM_Studio.h"

/* 应用自己的变量；也可以是结构体成员，例如 &gimbal_pid.kp */
float yaw_target = 0.0f;
float yaw_angle  = 0.0f;
float yaw_error  = 0.0f;

float yaw_kp = 8.0f;
float yaw_ki = 0.0f;
float yaw_kd = 0.0f;

void RM_StudioBoardInit(void)
{
    /* 1. 参数注册。factory 默认值 = 注册时变量当前值，所以先赋初值再注册。 */
    RM_StudioRegisterYawParams(&yaw_kp, &yaw_ki, &yaw_kd,
                               RM_STUDIO_WRITE_LIVE);

    /* 2. 监控量注册。直接指向真实变量，不需要拷贝或镜像。 */
    RM_StudioRegister_Yaw(&yaw_target, &yaw_angle, &yaw_error);

    /* 3. 硬件注册（不调用则使用下面的默认实现）。 */
    // RM_StudioRegisterUartWrite(MyUartSend);
    // RM_StudioRegisterClock(GetMs, GetUs);
    // RM_StudioRegisterVehicleState(GetVehicleState);
    // RM_StudioRegisterStorage(FlashRead, FlashErase, FlashWrite, 4096);

    /* 4. 初始化库对象。 */
    RM_StudioInit();
}
```

`Pitch` / `Dial` / `Shooter` 同理：

```cpp
RM_StudioRegisterPitchParams(&pitch_kp, &pitch_ki, &pitch_kd,
                             RM_STUDIO_WRITE_LIVE);
RM_StudioRegister_Pitch(&pitch_target, &pitch_angle, &pitch_error);

RM_StudioRegisterDialParams(&dial_kp, &dial_ki, &dial_kd,
                            RM_STUDIO_WRITE_LIVE);
RM_StudioRegister_Dial(&dial_target, &dial_angle, &dial_error);

RM_StudioRegisterShooterParams(&shooter_kp, &shooter_ki, &shooter_kd,
                               RM_STUDIO_WRITE_LIVE);
RM_StudioRegister_Shooter(&shooter_target, &shooter_angle, &shooter_error);
```

每个函数都返回 `bool`，建议检查返回值。重复的 `component.name`（或重复的
watch group/name）会返回 `false`。

参数写入后库会**直接写你传进来的变量**，所以控制任务直接读这些变量即可，不需要
再调用 `apply` 回调（本封装没有注册 apply 回调）。

### 原稿中的 `tune::StepPolicy::Linear`

当前版本的 `rm-studio-mcu` **没有 `StepPolicy`**。参数 descriptor 的最后一个参数是
`tune::WritePolicy`：

| 原稿 | 本封装中的对应值 |
|---|---|
| 运行期调 PID | `RM_STUDIO_WRITE_LIVE` |
| 仅 Safe/Kill 可改 | `RM_STUDIO_WRITE_SAFE_ONLY` |
| 仅 Kill 可改 | `RM_STUDIO_WRITE_KILL_ONLY` |
| 只读 | `RM_STUDIO_WRITE_READ_ONLY` |

原来的 `STEP` 参数（例如 `0.1f`、`0.01f`）仍然作为步长传入，封装里已经按原稿的
kp/ki/kd 范围配置好；需要其他范围/步长/单次最大变化时调用通用的
`RM_StudioRegisterParamF32()`。

## 3. 硬件接口

### 3.1 UART

默认实现使用 `huart10` 和阻塞式 `HAL_UART_Transmit`，超时 100 ms：

- 在 `RM_Studio.h` 或编译参数中覆盖 `RM_STUDIO_UART_HANDLE` 可以改串口。
- 调试串口的波特率需要和 PC 端一致（例如 921600）。
- 建议这个串口专用于 RM Studio，不要和裁判系统等高实时/专有协议共用。
- 默认 TX 是阻塞的，在最坏 512 字节约 5.6 ms（921600 bps）。若不能接受，可以
  注册自己的发送函数，但必须遵守下面的约定：

```cpp
static bool MyUartSend(const uint8_t* data, uint16_t len)
{
    /* 只有整帧都被接受时才返回 true。
     * 如果使用 DMA/中断发送，必须先把 data 拷贝到自己的发送缓冲；
     * 因为库在返回 true 后就会认为帧已经发送完成。
     * 返回 false 时库会在下一次 ProcessOneSlice 从帧头重试。 */
    return HAL_UART_Transmit(&huart10, (uint8_t*)data, len, 100) == HAL_OK;
}

RM_StudioRegisterUartWrite(MyUartSend);
```

### 3.2 UART 接收

接收字节必须送入 `RM_Studio_PushRx()`。它可以从中断或 DMA 回调中调用：

```cpp
static uint8_t s_rx_byte;

/* 在启动某个任务之前调用一次 */
static void StartStudioRx(void)
{
    HAL_UART_Receive_IT(&huart10, &s_rx_byte, 1);
}

/* 如果工程里已经有 HAL_UART_RxCpltCallback，请把下面的内容合并进去，
 * 不要定义第二个同名函数。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart10) {
        RM_Studio_PushRx(&s_rx_byte, 1);
        HAL_UART_Receive_IT(&huart10, &s_rx_byte, 1);
    }
}
```

如果工程用 DMA + IDLE 接收，在 IDLE 回调里把本批次实际收到的字节传给
`RM_Studio_PushRx()` 即可。默认软件环形缓冲是 2048 字节
（`RM_STUDIO_RX_RING_SIZE`，必须是 2 的幂），一次回调不要送入超过剩余空间的
数据；环形缓冲满时多出的字节会被丢弃，可读取 `RM_StudioRxDroppedBytes()` 观察。

**不要在中断里调用 `RM_Process()`**，它只应在一个低优先级任务/主循环里执行。

### 3.3 时钟

默认使用 `HAL_GetTick()` 作为毫秒时钟，微秒时钟由毫秒 × 1000 推导，分辨率 1 ms。
这足够 100 Hz 左右的 Watch；如果要用更高采样率或更精确的 Trace 时间戳，注册自己的
微秒时钟：

```cpp
RM_StudioRegisterClock(GetMs, GetUs);
```

两个函数都返回 32 位无符号时间，允许自然回绕（库内部使用有符号差值处理回绕）。
注册了 `GetMs` 但没有 `GetUs` 时，微秒会自动由 `GetMs() * 1000` 得到。

### 3.4 车辆状态（安全策略）

默认车辆状态是 `RM_STUDIO_VEHICLE_KILL`，方便台架调试。正式上车时请注册真实状态：

```cpp
static RM_StudioVehicleState GetVehicleState(void)
{
    /* 由现有状态机映射：Kill / Safe / Armed / Running / Fault */
    return RM_STUDIO_VEHICLE_KILL;
}

RM_StudioRegisterVehicleState(GetVehicleState);
```

`Fault` 会拒绝所有写参数；`ReadOnly` 永远拒绝；`SafeOnly` 仅允许 Safe/Kill，
`KillOnly` 仅允许 Kill。注意 `Live` 参数在 `Armed`/`Running` 下仍然可写，这是库的
设计语义，和原库一致。

### 3.5 Flash / 配置持久化

库要求两个 slot（slot 0、slot 1）实现 A/B 双备份。回调里用 slot 选择实际 Flash
地址，offset 是 slot 内偏移：

```cpp
static bool FlashRead(uint8_t slot, uint32_t off, void* dst, uint32_t len);
static bool FlashErase(uint8_t slot);
static bool FlashWrite(uint8_t slot, uint32_t off, const void* src, uint32_t len);

RM_StudioRegisterStorage(FlashRead, FlashErase, FlashWrite, 4096);
```

`slot_size` 至少应为 `20 + 16 * 参数个数` 字节（12 个参数约 212 字节），通常直接
使用 Flash 一个/两个扇区的大小。两个 slot 必须位于不会被擦写/升级覆盖的空闲区域。

没有注册真实 Flash 时，本封装默认启用 `RM_STUDIO_RAM_STORAGE_FALLBACK=1`：
`Save` 会成功，但只写 RAM，**复位后丢失**。接入真实 Flash 后建议在编译参数中把
`RM_STUDIO_RAM_STORAGE_FALLBACK` 设为 0 以省下 2 KB RAM。若设为 0 且未注册
Flash，参数仍可在 RAM 中调，但 `Save` 会失败，`RM_StudioGetBootResult()` 会返回
`RM_STUDIO_BOOT_STORAGE_ERROR`。

## 4. 运行

```cpp
/* 低优先级任务中，建议 1 ms 或 2 ms 周期调用；也可以只在有事件时调用，
 * 但必须持续调用，否则会话超时不会推进，RX 也不会被消费。 */
void Task_RMStudio(void* argument)
{
    RM_StudioInit();  /* 或由 main 在任务启动前调用 */
    for (;;) {
        RM_Process();
        osDelay(1);
    }
}
```

不要在 `RM_Process()` 外面再判断 `HasBackgroundWork()`。会话建立之前没有 Watch
订阅，`HasBackgroundWork()` 为 false；如果因此不调用 `RM_Process()`，连第一条
`Hello` 都读不到。本封装的 `RM_Process()` 每次都无条件调用
`ProcessOneSlice()`。

调用约束：

- `RM_StudioInit()` 和所有 `RM_StudioRegister*()` 只在一个上下文调用（通常在
  `main` 或初始化任务中）。
- `RM_Process()` 只能在一个低优先级任务里调用，不能和中断并发。
- `RM_Studio_PushRx()` 可以被 UART 中断/DMA 回调调用，内部是单生产者单消费者
  的环形缓冲。

## 5. 资源与兼容性说明

- 本封装不分配堆内存，所有缓冲区都是静态的。
- 默认 RAM 开销包括：
  - 库的 `ConfigStore`：两块 `TUNE_MAX_SNAPSHOT`（默认 2304）的 snapshot 缓冲，
    以及 `committed_`/`expected_` 两个 128 元素数组；
  - 封装额外：参数/监控 descriptor 表和字符串、RAM Flash fallback（2 KB）、
    软件 RX 环（默认 2 KB）。
- 如果 RAM 紧张：
  - 降低 `RM_STUDIO_RAM_SLOT_BYTES`（需满足 20 + 16×参数数）；
  - 去掉 RAM fallback（`RM_STUDIO_RAM_STORAGE_FALLBACK=0`）；
  - 降低 `RM_STUDIO_RX_RING_SIZE`（保持 2 的幂，但 512 字节帧建议至少 1024）；
  - 在**所有编译单元使用相同编译参数**的前提下降低库的
    `TUNE_MAX_PARAMS` / `TUNE_MAX_SNAPSHOT` / `RM_STUDIO_*` 宏。
- 本封装使用运行时 descriptor 表，不依赖 `__start_` / `__stop_` 自动注册；
  `RM_STUDIO_USE_HAL_DEFAULT=0` 时可以让纯 C++ 工程不包含 `main.h`/`usart.h`，
  但必须自己注册 UART 和时钟。
- 库内部 `MonitorService` 仍会调用 `TraceRegistry::FromLinker()`；如果工程没有
  Trace 描述符，GNU/AC6 链接器会把弱未解析符号解析为 0，Trace catalog 为空即可。
  本封装暂未暴露 Trace 和 Runtime Viewer 的注册接口。

## 6. 快速自检

可以先用 `RM_STUDIO_RAM_STORAGE_FALLBACK=1`、默认 `huart10` 和上文的接收回调把
链路跑通，再逐项替换真实 Flash、车辆状态和时钟：

1. PC 发送 `Hello`，确认能收到 Tune 与 Monitor 的响应。
2. 写入 `Gimbal.Yaw.kp`，观察变量是否变化；保存后复位再读，确认 Flash 生效。
3. 订阅 `Gimbal.Yaw.Target`，观察是否持续收到 Sample 帧。
4. 断线超过 1.2 s，确认未保存的临时参数回滚到已保存值。
