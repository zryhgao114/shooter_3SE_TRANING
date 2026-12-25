# Shooter 固件：代码结构，数据流，状态映射

> 目标 MCU：STM32H723VGTx  
> RTOS：FreeRTOS（1 kHz tick）  
> 构建：Keil MDK / ArmClang 6.24；修改后请执行 Rebuild All，以最新 Build Output 为准

本文描述当前 `Shooter` 工程的初始化流程、任务划分、状态机、CAN/遥控数据流，以及各个电机从“目标值”到“CAN 帧”的完整链路。

---

## 1. 总览

这套代码按“**状态决策 → 任务调度 → 模块控制 → 硬件驱动**”四层组织，另有 RM Studio 调试与开环 Data_Collect 测试层：

- **决策层**：`StateUpdate()` 统一决定云台/发射的运行状态、云台角度步长和发射速度；
- **任务层**：`GymbaTask`、`ShootTask` 每 1 ms 把状态翻译成具体控制；
- **模块层**：`Gymba_state`、`Shooter_state` 维护各自的状态机、斜坡、保护和调试结构体；
- **驱动层**：DJI3508 / DM6006 / DM4310（拨盘） / DM4310_Pitch（云台 pitch）只负责“给定目标 → 计算输出 → 打包 CAN 帧”。
- **调试层**：`RM_StudioTask` 通过 UART10 提供参数调节和 Watch 采样；`Data_Collect` 用于直接发 CAN 帧的开环激励。

两路 CAN 的职责（12.20 新发射架接线，FDCAN3 不再使用）：

| 总线 | 索引 | 电机 | 作用 |
|---|---|---|---|
| FDCAN1 | 0 | DM6006（0x07 / 反馈 0x17） | 云台 yaw |
| FDCAN1 | 0 | DJI3508 ×3（0x200 / 反馈 0x201~0x203） | 摩擦轮 |
| FDCAN2 | 1 | DM4310 Pitch（控制帧 0x06 / 反馈 0x16） | 云台 pitch |
| FDCAN2 | 1 | DM4310 Dial（控制帧 0x108 / 反馈 0x18） | 拨盘 |

> 两个 DM4310 的模式不同：**Pitch 是 MIT 模式**（调试助手 CAN ID = 0x06，Master ID = 0x16，控制/使能帧 ID = 0x06，MIT 位域帧）；
> **拨盘是位置速度模式**（调试助手 CAN ID = 0x08，Master ID = 0x18，控制/使能帧地址 = 0x100 + 0x08 = 0x108，负载是 `float P_des + float V_des`）。
> 两者反馈帧都是统一的 MIT 位域格式。


---

## 2. 目录结构

```text
Shooter/
├─ Application/
│  ├─ system.h                 # 主枚举/结构体、任务句柄、栈/优先级、调参入口
│  ├─ PID/                     # 通用位置式 PID
│  ├─ RM_Studio/               # RM Studio MCU 封装（Tune/Watch/协议）
│  ├─ StateMachine/
│  │  ├─ statemachine.c/.h     # rc_state / shoot_state 顶层状态机
│  │  ├─ GymbaState/           # 云台 yaw/pitch 状态机
│  │  │  ├─ Gymba_state.c
│  │  │  └─ Gymba_state.h
│  │  └─ ShooterState/         # 摩擦轮 + 拨盘状态机
│  │     ├─ Shooter_state.c
│  │     └─ Shooter_state.h
│  └─ BombSupply/              # 预留（当前仅占位）
├─ Hardware/
│  ├─ CAN/                     # FDCAN 初始化、过滤器、发送队列、接收分发
│  ├─ DJI3508/                 # 摩擦轮速度环
│  ├─ DM6006/                  # 云台 yaw，MIT 协议，CAN1
│  ├─ DM4310/                  # 拨盘 DM4310.c（CAN2，位置速度模式）+ 云台 pitch DM4310_pitch.c（CAN2，MIT）
│  ├─ MG6012-i8/               # 旧 pitch 驱动，已不参与编译
│  ├─ Remote_Control/          # DR16 解码、解锁、双上保护、掉线
│  ├─ motor_init.c/.h          # 电机结构体与统一初始化
│  ├─ CBoardIMU/               # 预留，当前空
│  └─ UART/                    # 预留，当前空
├─ Task/
│  ├─ task_init.c              # 一次性初始化 + 创建任务
│  ├─ Task_Decision/           # 1 ms：电机 Judge + StateUpdate
│  ├─ Remote_task/             # 10 ms：遥控掉线/解锁处理
│  ├─ CAN_Transmit/            # CAN 发送任务
│  ├─ Gymba_task/              # 1 ms：云台执行
│  ├─ Shoot_task/              # 1 ms：发射执行
│  ├─ RM_Studio_task/          # 1 ms：RM Studio UART10 参数/监视
│  └─ UART_Transmit/           # 预留，任务未创建
├─ Core/                       # CubeMX：main、HAL、FreeRTOS、外设初始化
├─ Drivers/                    # STM32H7 HAL / CMSIS
├─ Middlewares/                # FreeRTOS / USB Device
├─ USB_DEVICE/                 # USB CDC（已初始化，暂无业务协议）
├─ MDK-ARM/                    # Keil 工程
├─ Data_Collect/               # 开环激励任务（直接发 CAN 帧）
├─ rm-studio-mcu-master/       # RM Studio MCU 库源码
└─ qp/                        # QP/C 源码，未加入当前工程（当前用 FreeRTOS）
```

---

## 3. 启动与初始化

### 3.1 上电流程

```text
main()
 ├─ MPU / I-Cache / D-Cache
 ├─ HAL_Init()
 ├─ SystemClock_Config()
 ├─ MX_GPIO/DMA/ADC/UART5/FDCAN1-3/SPI/TIM... Init()
 ├─ MX_FREERTOS_Init()
 │   └─ osThreadCreate(defaultTask = TaskInit, 256 words)
 └─ osKernelStart()
```

### 3.2 TaskInit（defaultTask）

`Task/task_init.c` 只执行一次，然后删除自己：

```c
MX_USB_DEVICE_Init();
MotorInit();      // 电机结构体、PID、CAN_id、方向（含 DM4310_Pitch）
CANInit();        // 2 路 FDCAN 过滤器、队列、队列集、启动
Remote_Init();    // UART5 DMA + IDLE 接收
StateInit();      // state 初值：LOCKED / STOP
Gymba_Init();     // 云台结构体清零、DM6006 + DM4310_Pitch 使能
Shoot_Init();     // 发射结构体清零、DM4310 拨盘使能
RM_StudioBoardInit(); // RM Studio 参数/Watch 注册、UART10 接收

xTaskCreate(GymbaTask, ...);
xTaskCreate(ShootTask, ...);
xTaskCreate(CANTransmit, ...);
xTaskCreate(RemoteTask, ...);
xTaskCreate(DecisionTask, ...);
xTaskCreate(RM_StudioTask, ...);
vTaskDelete(NULL);
```

顺序原因：

1. `MotorInit()` 先建立 `motor_t` / PID / CAN_id；
2. `CANInit()` 建立每路发送队列和队列集，并启动 FDCAN；
3. `Remote_Init()` 启动遥控 DMA；
4. `StateInit()` 给状态机初值；
5. 两个 `*_Init()` 发 DM 使能帧（此时队列已存在）；
6. `RM_StudioBoardInit()` 在 PID 和状态初值就绪后注册参数/Watch；
7. 最后才创建周期任务。

`Gymba_Init()` / `Shoot_Init()` 内部各有 10 ms 延时；TaskInit 的栈已从 128 words 增加到 **256 words**。

---

## 4. 任务模型

| 任务 | 优先级 | 栈（words） | 周期 | 主要工作 |
|---|---:|---:|---|---|
| `CANTransmit` | 5 | 256 | 事件驱动，最多阻塞 10 ms | `CAN_Tx()`：从队列集取帧并发送 |
| `DecisionTask` | 4 | 256 | 1 ms | 4 个电机 `*_Judge()` → `StateUpdate()` |
| `RemoteTask` | 4 | 256 | 10 ms | `Remote_Update()`：掉线、解锁、双上保护 |
| `GymbaTask` | 4 | 512 | 1 ms | 按 `rc_state` 调 `Gymba_Rough/Fine/Release`，再 `Gymba_Run()` |
| `ShootTask` | 4 | 512 | 1 ms | 按 `rc_state + shoot_state` 调 `Shoot_Ready/Push/Load/Block`，再 `Shoot_Run()` |
| `RM_StudioTask` | 3 | 512 | 1 ms | `RM_StudioNowUs()`, `RM_Process()`, UART10/UART7 双口接收维护 |
| `UARTTransmit` | — | 256 | — | 当前**未创建**，预留 |

说明：

- `CANTransmit` 优先级最高，保证发送队列不积压；
- `DecisionTask` 和 `RemoteTask` 同优先级 4，`DecisionTask` 每 1 ms 刷新状态，`RemoteTask` 每 10 ms 处理一次遥控；
- `GymbaTask` / `ShootTask` 优先级 4，是最终执行层；
- FreeRTOS tick 为 1 kHz，所有 `vTaskDelay(pdMS_TO_TICKS(1))` 约为 1 ms（受调度影响有少量抖动）。

---

## 5. 整体数据流

```text
                 ┌──────────────────────────────┐
DR16 (UART5) ───▶│ Remote_Control               │
 DMA + IDLE      │ 解码 18B → rc_ctrl           │
                 │ 掉线 / armed / 双上保护      │
                 └──────────────┬───────────────┘
                                │ Remote_Get(&now)
                                ▼
                 ┌──────────────────────────────┐
                 │ DecisionTask (1 ms)          │
                 │  DJI3508_Judge()             │
                 │  DM4310_Judge()              │
                 │  DM6006_Judge()              │
                 │  DM4310_PitchJudge()              │
                 │  StateUpdate()               │
                 └──────────────┬───────────────┘
                                │ state
              ┌─────────────────┴─────────────────┐
              ▼                                   ▼
   ┌────────────────────┐              ┌────────────────────┐
   │ GymbaTask (1 ms)   │              │ ShootTask (1 ms)   │
   │ rc_state           │              │ rc_state+FINE      │
   │  ROUGH/FINE/Release│              │  READY/PUSH/Block  │
   │ Gymba_Run()        │              │ Shoot_Run()        │
   └─────────┬──────────┘              └─────────┬──────────┘
             │                                   │
             ▼                                   ▼
   ┌────────────────────┐              ┌────────────────────┐
   │ DM6006 / DM4310_Pitch│              │ DJI3508 / DM4310   │
   │ 位置→速度→力矩     │              │ 速度环 / 位置环    │
   └─────────┬──────────┘              └─────────┬──────────┘
             │ xQueueSend                        │ xQueueSend
             ▼                                   ▼
   ┌──────────────────────────────────────────────────────┐
   │ 每路 CAN_Instance[i].tx_queue（深度 8）              │
   │ CAN_Queue（队列集）                                  │
   └──────────────────────────┬───────────────────────────┘
                              ▼
                    CANTransmit → CAN_Tx()
                              │
                              ▼
                    Send_Data() → FDCAN TX FIFO
```

反向（反馈）通路：

```text
FDCAN RX IRQ
  → HAL_FDCAN_RxFifo0/1Callback（CAN1→FIFO0、CAN2→FIFO1）
→ Can1Received_infoHandle（yaw + 摩擦轮）/ Can2Received_infoHandle（pitch + 拨盘）
  → DM4310_PitchParaHandle / DJI3508Motor_ParaHandle
    / DM6006Motor_ParaHandle / DM4310Motor_ParaHandle
  → motor_t.feedback / realangle / realrotationrate
  → 下一周期 Judge / Control 使用
```

---

## 6. 状态机

### 6.1 顶层：`rc_state` / `shoot_state`

`Application/StateMachine/statemachine.c` 的 `StateUpdate()` 每 1 ms 执行一次：

| 条件 | rc_state | 发射状态 | 云台档位 / 发射速度 |
|---|---|---|---|
| 遥控掉线 | `LOCKED` | `STOP` | 全部 0（`State_ForceStop`） |
| 双上保护 / 电机 protect | `PROTECT` | `STOP` | 全部 0 |
| 未解锁 `armed==0` | `LOCKED` | `STOP` | 全部 0 |
| s2 中档(2) | `ROUGH` | `STOP` | 云台 ROUGH 角度步长 |
| s2 下档(3) + s1 中档(2) | `FINE` | `READY` | 云台 FINE 角度步长 + 摩擦轮 2000 rpm |
| s2 下档(3) + s1 下档(3) | `FINE` | `PUSH` | 云台 FINE 角度步长 + 摩擦轮 5000 rpm |
| s2 下档(3) + s1 上档(1) | `FINE` | `LOAD` | 云台 FINE 角度步长，摩擦轮释放，拨盘低速向上推弹固定时间 |
| s2 上档(1)（default） | `LOCKED` | `STOP` | 全部 0 |

- `armed`：右拨 s2 在中档(2)或下档(3) 一次置 1；中档=ROUGH、下档=FINE，上档=LOCKED。
- 左拨 s1（仅 S2 下档=FINE 时）：上档(1)=LOAD，中档(2)=READY，下档(3)=PUSH。
- 双上保护：s1、s2 同时在上档(1) 时 `protect=1`、`armed=0`。
- DR16 原始帧里 s1=右拨、s2=左拨，原始开关值是 1上/3中/2下；`RemoteDecode` 先归一化为 1上/2中/3下，再交换为逻辑 s1=左拨、s2=右拨。

要点：

- `State_ForceStop()` 会把 `shoot_state`、`shoot_speed`、云台角度步长全部清零；这样 `ShootTask` 不会在 PROTECT/LOCKED 时继续按旧的 READY/PUSH 运行。
- `ShootTask` 还有第二道保险：只有 `state.rc_state == FINE` 才允许 READY/PUSH/LOAD，否则一律 `Shoot_Block()`。
- `Protect_Judge()` 把“遥控双上保护”和“四个电机 protect”做逻辑或，写回 `now.protect`。

### 6.2 云台 yaw：`GymbaState`

`Gymba_Rough()` / `Gymba_Fine()` 把当前档位的 `state.gymba_yaw_angle_step` / `gymba_pitch_angle_step` 和对应前馈值写进 `g_gymba_state` / 速度 PID，并标记模式；真正的控制在 `Gymba_Run()`。

yaw 内部状态：

| 状态 | 行为 |
|---|---|
| `RELEASED` | 未接管 / 掉线 / 上锁，`DM6006Release()` 零力矩 |
| `POSITION` | 摇杆积分目标角，不设绝对角度上限，可 360° 连续旋转 |
| `STALL` | 堵转锁存，零力矩；回中 150 ms 或反向推解除 |

- 目标角：每 1 ms 按 `targetangle -= stick * yaw_angle_step` 累加；
- yaw 速度环前馈：`forfeed_param = -stick`，`forfeed = 当前档位 ROUGH/FINE 前馈值`；
- 堵转判据：误差 > 0.50 rad、转速 < 0.25 rad/s，持续 500 ms；
- yaw 不限制绝对角度；`DM6006Control` 用 `wrap_pi` 取最近的一圈，目标超过 ±12.5 rad 的协议量程时仍按最近目标跟随；
- 进入 STALL 后目标锚回实测角，误差立即归零。

### 6.3 云台 pitch：双层保护

1. **命令侧 clamp**：`[0.0°, +20.0°]`（`system.h` 可调，12.20 已收紧）；
2. **反馈侧跳闸**：实测角超过限位外侧 2° → `pitch_trip`，立即 `DM4310_PitchRelease()`；回到精确限位内才解除。

Pitch 不执行软件或 CAN 标零：`realangle = 协议位置 × dir`，目标角和限位使用同一坐标系。本硬件测试默认上电位置就是协议 0 点，不增加首帧偏移或新的发射逻辑。测试流程见 [TEST_FLOW.md](TEST_FLOW.md)。

另外两轴都有 20 ms 反馈超时：`FrameCounter` 不再变化就视为掉线并释放。

### 6.4 发射：`ShooterState`

| 状态 | 摩擦轮 | 拨盘 |
|---|---|---|
| `READY` | 慢速待机，默认 2000 rpm | 释放（零力矩，不保持也不步进） |
| `PUSH` | 按 20 rad/s² 斜坡加速到 5000 rpm | 一个周期=大角度+小角度：大角度到位后停 `SHOOT_STIR_GAP_MS`(1s)，小角度到位后停 `SHOOT_STIR_CYCLE_GAP_MS`(3s)，再下一周期 |
| `LOAD` | 摩擦轮释放 | 拨盘缓慢匀速向上推，速度 `SHOOT_LOAD_SPEED_RAD_S`(默认 0.5rad/s)，时长 `SHOOT_LOAD_PUSH_TIME_MS`(默认 2000ms)，到时间停止递增并保持最终目标 |
| `STOP/BLOCK` | 释放 | 释放 |

- 拨盘只在 `mode==PUSH/LOAD` 才调用位置速度控制；READY/STOP/BLOCK 一律 `DM4310Release()`；
- PUSH 的拨弹条件：`mode==PUSH`、拨盘反馈有效、上一格误差 < 0.25 rad；
  `Shooter_state.c` 的 `FIRE_REQUIRES_FRIC_READY` 默认 0（按当前需求不等三轮到速），带弹测试建议改回 1，此时还要求三轮实际转速 ≥ 95% 目标；
- 每拨一格 `targetangle +=` 大/小角度交替：`SHOOT_STIR_STEP_LARGE_DEG` / `SHOOT_STIR_STEP_SMALL_DEG`（`system.h`），第一格从大角度开始；大/小之间停 `SHOOT_STIR_GAP_MS`(1000ms)，一个周期(大+小)后停 `SHOOT_STIR_CYCLE_GAP_MS`(3000ms)；位置速度模式单次 P_des 增量不能超过 π，所以大步距会自动拆成 ≤`SHOOT_STIR_SUBSTEP_MAX_DEG`(120°) 的子步连续走完，走完一整格才切换下一格大小或进入停顿；
- 不再用反馈符号自动置 `dir_fault_mask` 并切轮；三轮换向按每个轮子自己的 `dir` 处理（见 `DJI3508.h` 的 `SHOOTER_FRIC_DIR_1/2/3`）；
- 拨盘目标角、位置误差和“到位”判断统一使用 `DM4310WrapPosition()`，按电机实际 PMAX 量程 ±106.814rad（整个量程 2×106.814rad）回绕：`x > +106.814` 时 `x -= 2×106.814`，`x < -106.814` 时 `x += 2×106.814`；

### 6.5 遥控器拨杆速查（左 S1 / 右 S2）

> 物理位置：**左拨杆 = S1，右拨杆 = S2**。DR16 原始帧里两者是反的，`RemoteDecode()` 已经交换过，这里说的都是交换后的项目逻辑值：1=上、2=中、3=下。

**右拨 S2 决定云台档位；左拨 S1 只在 FINE 档决定发射。**

| | S1 上(1) | S1 中(2) | S1 下(3) |
|---|---|---|---|
| **S2 上(1)** | `PROTECT`（双上保护），全部零输出 | `LOCKED`，全部零输出 | `LOCKED`，全部零输出 |
| **S2 中(2)** | `ROUGH` + `STOP` | `ROUGH` + `STOP` | `ROUGH` + `STOP` |
| **S2 下(3)** | `FINE` + `LOAD` | `FINE` + `READY` | `FINE` + `PUSH` |

- 云台：`ROUGH` 每个 1ms 角度步长 yaw 0.004 rad、pitch 0.002 rad；`FINE` yaw 0.002 rad、pitch 0.001 rad（`system.h`）；满杆前馈默认 yaw 1.0/0.5 N*m、pitch 0.5/0.2 N*m。
- 摇杆：yaw 使用 `rc.rc.ch2`，pitch 使用 `rc.rc.ch1`；`ch0/ch3` 当前未使用；死区 10、满行程 660。
- 发射：`READY` 2000 rpm、`PUSH` 5000 rpm（`READY_SHOOT_SPEED` / `PUSH_SHOOT_SPEED`，单位是电机转子 rpm）。
- 解锁：上电后 `armed=0`，必须把 S2 拨到中档或下档（离开上档）才置 `armed=1`；S2 停在上档时即使已经解锁，`rc_state` 也只是 `LOCKED`。
- 双上保护：S1、S2 同时在上档 → `protect=1`、`armed=0`，任务层全部 Release；之后必须把 S2 拨回中/下重新解锁。
- 掉线 100 ms：`online=0`、`armed=0`，拨杆值清回中档，状态回 `LOCKED`。
- 任一电机 `protect`（DJI3508 / DM4310 拨盘 / DM6006 / DM4310_Pitch）也会把 `now.protect` 置 1，整体走 `PROTECT`。

推荐上电顺序：S1 上、S2 上（保持双上保护）→ 主控上电 → S2 拨中解锁（`ROUGH`）→ 需要发射时 S2 拨下（`FINE`），再用 S1 选 LOAD / READY / PUSH。

---

## 7. 电机控制链

完整的 PID 位置环/速度环、微分滤波和前馈控制图见第 14 节；本节只列各对象的控制链路。

### 7.1 DJI3508（摩擦轮，CAN1）

```text
targetrotationrate (rad/s，输出轴)
  → DJI3508Control()：速度 PID
  → out = 电流指令（-16000 ~ +16000）
  → DJI3508Send()：3 个 int16 小端打包进 0x200
  → C620 ×3
```

- 反馈：0x201 / 0x202 / 0x203，机械角 0~8192、转子 rpm；
- 换算：`realrotationrate = rpm/60*2π/减速比`（保持 C620 原始符号）；
- 三轮方向统一为 `FORWARD`（`SHOOTER_FRIC_DIR_1/2/3`）；去掉反馈侧的 dir 后，实机三轮的 C620 原始转速与输出电流同号（正电流→正反馈转速），因此**反馈保持 C620 原始符号，只在输出电流上乘 dir**；
- `DJI3508Send()` 打包负电流时必须先 `(int16_t)out` 再从 `float` 转 `uint16_t` 取补码；直接 `(uint16_t)负float` 在 ArmClang 会生成 `VCVT.U32.F32` 把负数饱和成 0，ESC 实际收到的是 0 电流；
- 无使能帧；`DJI3508Release()` 清 PID、零电流；
- `DJI3508_Judge()`：电流大 + 转速低 150 ms → `protect=1`。

### 7.2 DM6006（云台 yaw，CAN1）

```text
targetangle
  → 位置 PID（wrap_pi 误差）
  → target_speed
  → 速度 PID（含 yaw 前馈与 D 滤波）
  → target_torque
  → MIT 帧（p=pos, v=0, kp=0, kd=0, t=torque）
  → 0x07（CAN1）
```

- 反馈：0x17；位置/速度/力矩 MIT 解码；
- `DM6006Enable()`：`0xFF×7 + 0xFC`，上电 / 每 500 ms 补发；
- `DM6006Release()`：目标锚回实测，MIT 帧零力矩；
- `DM6006_Judge()`：超速 50 ms 或堵转 250 ms → `protect=1`。

### 7.3 DM4310（拨盘，CAN2）

```text
targetangle（大角度 / 小角度交替）
  → 位置 PID
  → V_des 速度限制
  → 位置速度帧（float P_des + float V_des）
  → 0x108（0x100 + 配置的 CAN ID 0x08）
```

- 位置速度模式下电机内部位置环负责到位，`DM4310Control()` 发 `P_des` 和 `V_des`；外部速度环/力矩只保留作 `out` 调试量；
- 反馈：0x18；
- `DIAL_DIRECTION = -1`：实机拨盘方向反了，目标/反馈坐标整体取反后，正目标角对应向上的拨弹方向；
- 反馈位置按电机上位机实际 `PMAX = 106.814rad`（=17圈）解码：`DIAL_P_MIN/MAX = ∓106.814`（此前误按 ±12.5 解码，电机已转 1.185rad 时 `realangle` 只显示约 0.138，导致永远不满足到位条件、只拨一下）；`realangle` 超过 +106.814 后会跳回 -106.814，所以每次 `targetangle +=` 后以及 `DM4310Control` 的 `pos_target` 都用 `DM4310WrapPosition()` 折回 `[-106.814, +106.814]`；
- `DM4310Enable()` 发 `0xFF×7 + 0xFC` 到 0x108；`DM4310Release()` 在位置速度模式没有零力矩帧，改发失能帧 `0xFF×7 + 0xFD`；
- 只有 PUSH/LOAD 才使能拨盘；READY/STOP/BLOCK 持续发失能帧，所以上电不会自己转；
- `DM4310_Judge()`：只保留实际转速超限（≥30 rad/s 持续 50 ms）的疯转保护；不再用外部误差/虚拟力矩判堵转，避免起步阶段反复误进 PROTECT；
- **PROTECT 状态紧急制动**：`Shoot_Run()` 在 `state.rc_state == PROTECT` 时逐轮检测转速。|速度| > `SHOOT_FRIC_PROTECT_START_RAD_S`(0.50 rad/s) 投入制动，制动电流 = min(|速度|×`SHOOT_FRIC_PROTECT_BRAKE_KP`(2000)，`SHOOT_FRIC_PROTECT_BRAKE_CURRENT_MAX`(16000))：高速段满幅，低速段按速度线性收回；降到 ≤`SHOOT_FRIC_PROTECT_STOP_RAD_S`(0.20 rad/s) 退出制动。带 START/STOP 回差是为了避免零速附近反复满幅反接造成静止颤动；
- 注意：电机上位机 Control Mode 必须为位置速度模式，CAN ID = `0x08`、Master ID = `0x18`。

### 7.4 DM4310_Pitch（云台 pitch，CAN2）

```text
targetangle（电机协议位置 × dir 坐标）
  → 位置 PID（wrap_pi）
  → target_speed
  → 速度 PID（含 pitch 前馈与 D 滤波）
  → target_torque（N*m，限幅 GIMBAL_PITCH_SPEED_OUT_MAX）
  → MIT 帧（p=pos, v=speed, kp=0, kd=0, t=torque）
  → 0x06（MIT 帧 ID = 配置的 CAN ID；不是位置速度 float 帧）
```

- Pitch 是 MIT 模式（与拨盘的位置速度模式不同），位置环 + 速度环 + 前馈都在本工程里闭环；
- 反馈：0x16，标准帧；MIT 解码位置/速度/力矩，`realangle = 协议位置 × dir`；
- `DM4310_PitchEnable()`：`0xFF×7 + 0xFC` 到 0x06，上电与每 500 ms 补发（MIT 电机可保持使能，Release 时发零力矩帧）；
- `DM4310_PitchRelease()`：PID 复位、目标锚回实测、发 MIT 零力矩帧（kp=kd=0、t=0）；
- 不提供运行期标零接口，Release 只对齐目标角，不修改反馈角度坐标；
- `DM4310_PitchJudge()`：超速 50 ms 或堵转 600 ms → `protect=1`，故障消失 300 ms 自动解除；
- 注意：电机上位机 Control Mode = MIT、CAN ID = `0x06`、Master ID = `0x16`；PMAX 需与代码的 `PITCH_DM_P_MAX`（3.14，位置量程对称 ±3.14）一致。

### 7.5 保护链

```text
电机反馈 ──▶ *_Judge() ──▶ motor_t.protect ─┐
遥控双上 ──▶ rc.protect ───────────────────┼─▶ Protect_Judge()
                                            ▼
                                   now.protect = 1
                                            ▼
                              StateUpdate → PROTECT
                                            ▼
                         Gymba_Release / Shoot_Block
```

四个 Judge（DJI3508 / DM4310 拨盘 / DM6006 / DM4310_Pitch）在 `DecisionTask` 中每次 `StateUpdate()` 之前执行，所以保护在一帧内生效。

### 7.5 反馈 FrameCounter 与电机重新上电清零

- `Motor_ResetRuntime()` 只清运行期数据（feedback、real/target angle、real/target speed、out、protect、PID 状态），保留 type/id/CAN_id/dir/mode/减速比/PID 指针等配置；
- 四个反馈处理函数在入口发现 `mot->feedback.FrameCounter == 0` 时先调用 `Motor_ResetRuntime()`，再 `FrameCounter++` 并解码新一帧；
- 反馈超时（`SHOOT_FB_TIMEOUT_MS` / `GYMBA_FB_TIMEOUT_MS`）时也清零该电机（含 `feedback.FrameCounter=0`）。这样电机断电重启后，旧角度、旧目标、旧输出和 PID 积分都不会残留；新反馈到来时会以 `FrameCounter=1` 重新初始化，拨盘/Pitch 随后重新锚定当前实测角；

---

## 8. CAN 发送与接收

### 8.1 发送

- 每路 CAN 一个 `tx_queue`，深度 `CAN_LENGTH = 8`；
- `CAN_Queue` 是 2 路队列的队列集；
- `CAN_Tx()` 用 `xQueueSelectFromSet(..., 10 ms)` 等任意一路就绪，然后循环取空；
- `CAN_TxFrame_t.can` 为 NULL 时，按出队的队列反查 `CAN_Instance[i].can`；
- `Send_Data()` 填 FDCAN 头（经典帧、标准/扩展、DLC=8）并写入 TX FIFO。

注意：生产者用 `xQueueSend(..., 0)`，队列满时**静默丢帧**。如果 1 ms 周期内发送量超过队列深度，需要加大队列或降低发送频率。

### 8.2 接收

| 总线 | 过滤器 | FIFO | 处理函数 |
|---|---|---|---|
| FDCAN1 | `0x17` / `0x200` + mask `0x700` | FIFO0 | `Can1Received_infoHandle` → DM6006 / DJI3508[0..2] |
| FDCAN2 | `0x16` / `0x18` | FIFO1 | `Can2Received_infoHandle` → DM4310_Pitch / DM4310 拨盘 |

- `Core/Src/fdcan.c` 中 FDCAN1/FDCAN2 的 `StdFiltersNbr` 已从 1 改为 2（每路各两个标准过滤器）；
- CAN2 非匹配标准帧也放行到 FIFO1：若 Pitch 电机 Master ID 不是 `0x16`，`Can2Received_infoHandle` 会按反馈字节低 4 位（电机 ID=6）认领为 Pitch；最近一次被认领的实际 ID 存在 `g_can2_pitch_rx_id` 便于 Watch 核对（正常情况应为 `0x16`）；
- FDCAN3 不再启动、不再配置过滤器，`MX_FDCAN3_Init()` 保留仅为兼容 CubeMX 生成代码。


---

## 9. 关键数据结构

| 结构体 | 位置 | 作用 |
|---|---|---|
| `system_state_t` | `system.h` | 顶层状态：`rc_state`、`shoot_state`、云台角度步长/前馈、发射速度 |
| `GymbaState_t` | `Gymba_state.h` | 云台模式、角度步长、yaw 状态、pitch 限位/跳闸、反馈标志、调试量 |
| `ShooterState_t` | `Shooter_state.h` | 发射模式、摩擦轮目标/斜坡、拨弹状态、方向故障、反馈标志、累计格数 |
| `motor_t` | `motor_init.h` | 电机类型/ID/方向/减速比/反馈/PID/输出/CAN 帧/protect |
| `RC_Ctrl_t` | `Remote_Control.h` | 通道、s1/s2、鼠标、键盘、online/armed/protect |
| `CAN_Instance_t` | `can.h` | 控制器、RX FIFO、发送队列 |
| `CAN_TxFrame_t` | `can.h` | id/data/dlc/is_extended/can |

单位约定：

- `state.gymba_*_angle_step`：每个 1 ms 控制周期、满杆时的目标角增量（rad）；
- `state.rough/fine_*_angle_step`：云台 ROUGH/FINE 档位角度步长（rad/1ms）；
- `state.rough/fine_*_feedforward`：速度环满杆前馈输出（yaw / pitch 均为 N*m）；
- `PID.forfeed_param` / `PID.forfeed`：前馈系数/前馈值，实际贡献为两者乘积；
- `state.shoot_speed`：电机**转子 rpm**；
- `motor_t.realrotationrate`：输出轴 rad/s；
- `motor_t.realangle`：rad，当前 DM 电机使用协议位置乘方向，不执行运行期标零；
- `GymbaState_t.pitch_*_d`：度，只用于调试显示。

---

## 10. 调参位置

### 10.1 只改 `Application/system.h`

- 云台快慢：`ROUGH/FINE_GYMBA_YAW_ANGLE_STEP`、`ROUGH/FINE_GYMBA_PITCH_ANGLE_STEP`；
- 云台速度环前馈缺省值：`ROUGH/FINE_GYMBA_*_FOR_SPEED`；
- 云台限位：`GYMBA_PITCH_MIN_DEG/MAX_DEG`、`GYMBA_PITCH_TRIP_MARGIN_DEG`；yaw 不设绝对角度限制；
- 堵转/回中：`GYMBA_YAW_STALL_*`、`GYMBA_YAW_CENTER_*`；
- 发射速度：`READY_SHOOT_SPEED`、`PUSH_SHOOT_SPEED`（rpm）；
- 发射斜坡/拨弹：`SHOOT_FRIC_RAMP_RAD_S2`、`SHOOT_FRIC_READY_RATIO`、`SHOOT_STIR_*`；
- 反馈/使能周期：`GYMBA_FB_TIMEOUT_MS`、`SHOOT_FB_TIMEOUT_MS`、`*_DM_ENABLE_PERIOD_MS`；
- 任务栈/优先级：`*_TASK_SIZE`、`*_TASK_PRIORITY`。

### 10.2 驱动头文件

- PID 增益、输出限幅：`Application/PID/PID.h` 及调用处；运行期通过 RM Studio 的 `Gimbal.*`、`Dial.*`、`Shooter.*` 参数调整；
- PID D 滤波参数和前馈参数建议在 RM Studio 在线调整，具体注册名见第 15 节；
- 电机 ID、减速比、协议量程：`Hardware/*/*.h`；
- 当前 DM 驱动直接使用协议位置，不执行软件标零；`GIMBAL_YAW_ZERO_POINT`、`DIAL_ZERO_POINT` 为未被驱动使用的历史宏。

### 10.3 模块内部常量

- `Gymba_state.c`：`RAD2DEG`、pitch 弧度换算；
- `Shooter_state.c`：`SHOOT_PI`、`FIRE_REQUIRES_FRIC_READY`；
- 这些是“实现常量”，一般不需要动。

---

## 11. 构建与当前状态

- Keil MDK，ArmClang 6.24；
- 修改 `system_state_t`、`RM_Studio` 注册表容量、PID/前馈参数后，建议执行一次 **Rebuild All**；
- 当前构建命令、Error/Warning 数量和 Program Size 以 Keil 最新 Build Output 为准。

历史构建记录（仅作参考）：

```text
Program Size: Code=76388 RO-data=928 RW-data=260 ZI-data=311100
dm_mcV610.axf - 0 Error(s), 0 Warning(s)
```

- 没有做整机链接之外的上机验证；首次上电请先架空、限流，确认 CAN 反馈和方向。

---

## 12. 已知限制 / 注意事项

1. **`UARTTransmit` 任务未创建**：`uart_transmit.c` 只定义了 3 个队列，`UARTinit()` 也被注释；UART 发送功能目前是预留。
2. **`Hardware/CBoardIMU/IMU.c`、`Hardware/UART/uart.c` 为空文件**；`BombSupply` 仅有占位实现。使用这些功能前需要补齐。
3. **`qp/` 未加入工程**：当前固件使用 FreeRTOS，QP/C 只是目录残留。
4. **DM4310 的 CAN ID / 模式**：Pitch 是 MIT 模式，CAN ID `0x06` / 反馈 Master `0x16`（CAN2，MIT 控制帧 0x06）；拨盘是位置速度模式，CAN ID `0x08` / 反馈 Master `0x18`（CAN2，控制帧 0x108 = 0x100 + 0x08）。
5. **CAN 接线（新发射架）**：CAN1 = yaw DM6006 + 3 个摩擦轮，CAN2 = pitch DM4310 + 拨盘 DM4310；FDCAN3 不使用。
6. **pitch 限位**：当前 `system.h` 设为 0°~+20°，首次上机必须实测上下机械挡块后再决定是否调整。
6. **1 ms 固定 `dt`**：`Gymba_Run` / `Shoot_Run` 里的积分和斜坡都按 1 ms 计算；任务实际周期受调度影响，会有少量抖动。
7. **遥控快照 10 ms 更新、状态机 1 ms 使用**：同一帧遥控数据会被状态机复用约 10 次，这是正常设计；掉线判定在 `Remote_Update` 里。
8. **CAN 队列满会丢帧**：`xQueueSend(..., 0)` 不等待；发送频率过高时需要加深队列。
9. **`GYMBA_YASK_SIZE` 拼写**：历史遗留的宏名（YASK），不影响功能，改的话注意一起改 `task_init.c`。
10. **USB CDC 已初始化但无业务协议**：`MX_USB_DEVICE_Init()` 只把 USB 设备跑起来；RM Studio 调试走 UART10，不走 USB CDC。
11. **RM Studio 参数掉电保存尚未接入真实 Flash**：默认使用 RAM fallback，`Save` 不能跨掉电保持；要持久化需注册 `RM_StudioRegisterStorage()` 的真实 Flash 读写接口。

---

## 13. 一句话数据流

```text
DR16 → rc_ctrl → StateUpdate → state
├─ GymbaTask → Gymba_state → DM6006（CAN1）/DM4310_Pitch（CAN2）
                                  └─ ShootTask → Shooter_state → DJI3508（CAN1）/DM4310（CAN2）
电机反馈 → FDCAN RX → motor_t → Judge → protect → StateUpdate
CAN 发送队列 → CANTransmit → CAN_Tx → FDCAN TX
```

---

## 14. PID 控制图

### 14.1 位置环 + 速度环

```text
                    ┌──────────────────────────────────────────────┐
                    │ 遥控器                                       │
                    │ s2: ROUGH / FINE  → 选择 angle_step / forfeed│
                    │ ch2 (yaw) / ch1 (pitch) → stick ∈ [-1, 1]    │
                    └───────────────────────┬──────────────────────┘
                                            │ stick
                                            ▼
                    ┌──────────────────────────────────────────────┐
                    │ 角度映射（每 1ms）                           │
                    │ yaw:   targetangle -= stick * yaw_angle_step │
                    │ pitch: targetangle += stick * pitch_angle_step│
│ pitch 目标角 clamp 到 [0°, +20°]              │
                    └───────────────────────┬──────────────────────┘
                                            │ targetangle
                                            ▼
                    ┌──────────────────────────────────────────────┐
                    │ 位置 PID                                     │
                    │ e = targetangle - realangle                  │
                    │ out = Kp*e + Ki*Σe + Kd*D_filter(e)          │
                    └───────────────────────┬──────────────────────┘
                                            │ target_speed
                                            ▼
┌──────────────────────────────────────────────────────────────────────────────┐
│ 速度 PID                                                                     │
│ e = target_speed - realrotationrate                                          │
│ out = Kp*e + Ki*Σe + Kd*D_filter(e) + forfeed_param * forfeed                │
└──────────────────────────────────────┬───────────────────────────────────────┘
                                       │ torque / current
                                       ▼
                                     电机
                                       │
                    realangle / realrotationrate ──┘
```

要点：

- Yaw/Pitch 两级都是外部位置环 + 外部速度环，DM6006/DM4310_Pitch 只发力矩帧；
- 位置环和速度环都使用 `PID.c` 中的 `PID_Calculate`，D 项带 `filter_param`；
- 当前只有 Yaw/Pitch 速度环设置了前馈；位置环、Dial、Shooter 没有前馈赋值；
- Yaw 目标角不设绝对上限；Pitch 目标角在 `GYMBA_PITCH_MIN_DEG/MAX_DEG` 处 clamp；
- Yaw 目标角使用 `-= stick`，所以 yaw 速度环前馈的输入是 `-stick`；Pitch 使用 `+= stick`，前馈输入是 `+stick`。

### 14.2 D 项微分滤波公式

当前 `PID_Calculate()` 中的实现是：

```text
D_cur_raw  = e[n] - e[n-1]
D_prev_raw = e[n-1] - e[n-2]
D_out = Kd * (filter_param * D_prev_raw + (1 - filter_param) * D_cur_raw)
```

`filter_param`：

- 注册范围 0~1，默认 0.3；
- `0`：只使用当前差分；`1`：只使用上一次差分；
- 当前实现是两个原始差分的加权平均，不是带 `D_filtered` 持久状态的递归一阶低通。

默认 `Kd`：

| 环 | 默认 Kd |
|---|---:|
| Yaw 位置环 | 5.0 |
| Yaw 速度环 | 0 |
| Pitch 位置环 | 0 |
| Pitch 速度环 | 0 |
| Dial 位置/速度环 | 0 |
| Shooter 速度环 | 0 |

因此，默认只会在 Yaw 位置环看到 D 项效果；要验证速度环微分滤波，需要先把对应 `kd` 调大。

### 14.3 速度环前馈

前馈贡献为：

```text
forfeed_term = forfeed_param * forfeed
```

当前赋值：

- Yaw 速度环：`forfeed = state.rough/fine_yaw_feedforward`，`forfeed_param = -stick`；
- Pitch 速度环：`forfeed = state.rough/fine_pitch_feedforward`，`forfeed_param = +stick`；
- `forfeed` 由 `s2` 选择的 ROUGH/FINE 档位写入，默认满杆值：
  - Yaw：ROUGH 1.0 N*m，FINE 0.5 N*m；
  - Pitch：ROUGH 0.5 N*m，FINE 0.2 N*m。

这些值现在可以在 RM Studio 的 `Gimbal.*FeedForward` 参数中修改。

Pitch 目标角到达限位后，朝限位外的前馈输入清零；反向离开限位时仍保留前馈。位置环和速度环保持运行，不会因为清前馈而释放保持力矩。

---

## 15. RM Studio 上位机注册

### 15.1 MCU 侧连接与注册时机

RM Studio 调试口是 **UART10（PE3 TX / PE2 RX），921600 8N1**；`RM_StudioTask` 以 1 ms 周期调用 `RM_Process()`，UART 接收中断把字节写入 RM Studio 软件环形缓冲区。

注册必须在 `MotorInit()` / `CANInit()` / `Remote_Init()` / `StateInit()` 之后完成，当前 `TaskInit()` 的顺序是：

```c
MX_USB_DEVICE_Init();
MotorInit();
CANInit();
Remote_Init();
StateInit();
Gymba_Init();
Shoot_Init();
RM_StudioBoardInit();       /* 注册 Tune/Watch，并初始化 RM Studio + UART10 RX */

xTaskCreate(GymbaTask, ...);
xTaskCreate(ShootTask, ...);
xTaskCreate(CANTransmit, ...);
xTaskCreate(RemoteTask, ...);
xTaskCreate(DecisionTask, ...);
xTaskCreate(RM_StudioTask, ...);
```

上位机不需要手动填写变量地址：MCU 注册的 descriptor 会组成 Tune/Watch catalog，RM Studio 连接后自动读取。

### 15.2 已注册的参数

参数组和相关 PID 参数：

| 对象 | PID 参数 | D 项滤波参数 |
|---|---|---|
| Yaw 位置环 | `Gimbal.YawPos.kp/ki/kd` | `Gimbal.Yaw_Pos.Filter_Param` |
| Yaw 速度环 | `Gimbal.YawSpd.kp/ki/kd` | `Gimbal.Yaw_Speed.Filter_Param` |
| Pitch 位置环 | `Gimbal.PitchPos.kp/ki/kd` | `Gimbal.Pitch_Pos.Filter_Param` |
| Pitch 速度环 | `Gimbal.PitchSpd.kp/ki/kd` | `Gimbal.Pitch_Speed.Filter_Param` |
| Dial 位置环 | `Dial.Pos.kp/ki/kd` | `Dial.Pos.Filter_Param` |
| Dial 速度环 | `Dial.Spd.kp/ki/kd` | `Dial.Speed.Filter_Param` |
| Shooter 1/2/3 | `Shooter.FricN.kp/ki/kd` | `Shooter.FricN.Filter_Param` |

档位与速度环前馈参数：

| 参数名 | 含义 | 范围/单位 | 写策略 |
|---|---|---|---|
| `Gimbal.RoughYawAngle` | ROUGH yaw 每 1ms 角度步长 | 0~0.01 rad/1ms | SAFE_ONLY |
| `Gimbal.FineYawAngle` | FINE yaw 每 1ms 角度步长 | 0~0.01 rad/1ms | SAFE_ONLY |
| `Gimbal.RoughPitchAngle` | ROUGH pitch 每 1ms 角度步长 | 0~0.01 rad/1ms | SAFE_ONLY |
| `Gimbal.FinePitchAngle` | FINE pitch 每 1ms 角度步长 | 0~0.01 rad/1ms | SAFE_ONLY |
| `Gimbal.RoughYawFeedForward` | ROUGH yaw 满杆前馈 | 0~5 N*m | SAFE_ONLY |
| `Gimbal.FineYawFeedForward` | FINE yaw 满杆前馈 | 0~5 N*m | SAFE_ONLY |
| `Gimbal.RoughPitchFeedForward` | ROUGH pitch 满杆前馈 | 0~5 N*m | SAFE_ONLY |
| `Gimbal.FinePitchFeedForward` | FINE pitch 满杆前馈 | 0~5 N*m | SAFE_ONLY |
| `Shooter.ReadySpeed` | READY 档摩擦轮目标 | rpm | SAFE_ONLY |
| `Shooter.PushSpeed` | PUSH 档摩擦轮目标 | rpm | SAFE_ONLY |

安全写策略：

- `LIVE`（PID 增益、D 滤波参数）：运行中也允许写；
- `SAFE_ONLY`（角度步长、前馈、发射档位速度）：要求车辆状态为 SAFE 或 KILL。当前映射在遥控未解锁/掉线/保护时返回 SAFE，在 ROUGH/FINE 运行态返回 RUNNING；因此这些参数应在 **S2 上/未解锁/安全状态** 下修改。

RM Studio 注册表上限已调整为：

- `RM_STUDIO_MAX_REGISTERED_PARAMS = 48`；
- 当前参数应能全部注册；如果 `g_rm_studio_register_failures` 不为 0，优先检查参数名重复、容量和注册顺序。

### 15.3 已注册的关键 Watch

| 对象 | Watch |
|---|---|
| Yaw | `Gimbal.Yaw.Target`、`Yaw.Angle`、`Yaw.Error`、`Yaw.PosOut`、`Yaw.SpeedOut`、`Yaw.Rate`、`State.YawAngleSetpoint` |
| Yaw 前馈 | `Gimbal.YawFeedForward`（当前档位满杆前馈值）、`Gimbal.YawFeedForwardInput`（有符号摇杆输入，yaw 为 `-stick`） |
| Pitch | `Gimbal.Pitch.Target`、`Pitch.Angle`、`Pitch.Error`、`Pitch.PosOut`、`Pitch.SpeedOut`、`Pitch.Rate`、`State.PitchAngleSetpoint` |
| Pitch 前馈 | `Gimbal.PitchFeedForward`、`Gimbal.PitchFeedForwardInput` |
| Dial | `Dial.Target`、`Dial.Angle`、`Dial.Error`、`Dial.PosOut`、`Dial.SpeedOut`、`Dial.Rate` |
| Shooter | `Shooter.FricN.TargetSpeed`、`Shooter.FricN.Speed`、`Shooter.FricN.Error`、`Shooter.FricN.SpeedOut`、`State.ShootSpeedSetpoint` |
| 遥控状态 | `Control.Left`、`Control.Right`、`State.Online`、`State.Protect`、`State.Armed` |
| 开环数据采集 | `DataCollect.Input`、`DataCollect.ElapsedMs`、`DataCollect.TxErrors`（仅在数据采集分支注册） |

前馈实际贡献可由上位机计算：`YawFeedForward * YawFeedForwardInput` 或 `PitchFeedForward * PitchFeedForwardInput`。

### 15.4 上位机连接步骤

1. 用 USB-TTL 连接 UART10：PE3 TX / PE2 RX / GND（电平匹配），串口参数 921600 8N1；
2. 打开 RM Studio 上位机，选择对应串口并连接；
3. 连接后上位机发送 Hello 并读取参数/监视目录；确认没有断线；
4. 在参数页按组名查找：
   - `Gimbal.*`：Yaw/Pitch PID、滤波、角度步长、前馈；
   - `Dial.*`：拨盘 PID、滤波；
   - `Shooter.*`：摩擦轮 PID、滤波、发射档位；
5. 需要在线修改 `SAFE_ONLY` 参数时，先让 S2 回到上档/未解锁，确认 `State.Armed == 0`，修改后再解锁测试；
6. 在 Watch/监视页面添加所需变量，设置采样率（默认注册建议 100 Hz，最大 500 Hz），开始记录；
7. 同时活跃订阅数上限为 48，避免一次订阅过多变量；只保留当前实验需要的量。

当前工程尚未注册真实 Flash 存储，RM Studio 参数使用 RAM fallback；参数 `Save` 不能保证掉电保持。

---

## 16. 数据采集步骤

### 16.1 正常控制 PID 录波

1. 使用正常控制模式（`COLLECET_FLAG == 0`），执行 Rebuild 并烧录；台架上固定云台，拆下发射机构/弹丸，限制运动范围。
2. 连接 RM Studio（UART10，921600 8N1），确认 `State.Online == 1`，并关注 `State.Protect`、`State.Armed`。
3. 在未解锁状态设置本次实验的 `SAFE_ONLY` 参数：角度步长、前馈（以及需要时发射档位速度）；PID/滤波参数可以先设置一个初始值。
4. 选择 Watch：
   - 位置环调试至少选：`Target`、`Angle`、`Error`、`PosOut`、`Rate`、`SpeedOut`；
   - Yaw/Pitch 前馈调试加选：`YawFeedForward`、`YawFeedForwardInput`（Pitch 同理）；
   - Shooter 调试选：`Shooter.FricN.TargetSpeed`、`Speed`、`Error`、`SpeedOut`。
5. 设置采样率并开始记录。对于位置环，可用 S2 选择 ROUGH/FINE，然后快速拨动摇杆产生角度指令变化；记录目标角、实际角和位置环输出。
6. 观察速度环输入/输出关系时，可以用正常模式下的 `PosOut` 作为速度指令、`Rate` 作为响应；如果需要**精确的力矩/电流开环激励**，使用独立的 `Data_Collect` 模式（见 16.2）。
7. 停止记录并导出/保存数据，按“目标 → 输出 → 误差”分析上升时间、超调、稳态误差和噪声。
8. 调参顺序建议：
   - 先保证速度环稳定；
   - 再调整位置环；
   - 需要验证 D 滤波时，先将对应环的 `kd` 调为非零，再改变 `Filter_Param`；
   - 验证前馈时，在安全状态修改 `*FeedForward`，对比开启/关闭前馈时的 `SpeedOut` 与 `Rate` 响应；
   - 每次只改一组参数，保存数据后再改下一组。

说明：

- 正常模式下遥控器给的是“摇杆归一化 × 档位角度步长”的增量角度，手动输入不可能完全重复；它适合 PID 调参，不适合高精度系统辨识；
- `DataCollect` 的 `Input/ElapsedMs/TxErrors` 在正常模式分支中没有注册，只有数据采集分支才注册；
- 当前 D 滤波是两点加权差分（见 14.2），不是带状态的递归低通；
- Pitch 命令侧到达限位后会 clamp 目标角，并清零朝外的前馈输入；仍需避免长时间顶机械挡块。

### 16.2 开环辨识（Data_Collect）

需要得到“已知力矩/电流输入 → 转速/角度响应”时，使用 **Data_Collect** 模块直接发 CAN 帧。它不是正常控制模式下的 PID 录波，而是独立接管 CAN 输出的开环测试模式，包含 `DataCollect.Input`、`DataCollect.ElapsedMs`、`DataCollect.TxErrors` 等 Watch。

配置方法、接管逻辑、波形定义和输入记录步骤见：

- [Data_Collect/README.md](Data_Collect/README.md)
