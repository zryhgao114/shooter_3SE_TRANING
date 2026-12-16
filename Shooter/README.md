# Shooter 固件：代码结构，数据流，状态映射

> 目标 MCU：STM32H723VGTx  
> RTOS：FreeRTOS（1 kHz tick）  
> 构建：Keil MDK / ArmClang 6.24，当前工程最近一次构建 **0 Error / 0 Warning**

本文描述当前 `Shooter` 工程的初始化流程、任务划分、状态机、CAN/遥控数据流，以及各个电机从“目标值”到“CAN 帧”的完整链路。

---

## 1. 总览

这套代码按“**状态决策 → 任务调度 → 模块控制 → 硬件驱动**”四层组织：

- **决策层**：`StateUpdate()` 统一决定云台/发射的运行状态和速度；
- **任务层**：`GymbaTask`、`ShootTask` 每 1 ms 把状态翻译成具体控制；
- **模块层**：`Gymba_state`、`Shooter_state` 维护各自的状态机、斜坡、保护和调试结构体；
- **驱动层**：DJI3508 / DM6006 / DM4310 / MG6012 只负责“给定目标 → 计算输出 → 打包 CAN 帧”。

三路 CAN 的职责：

| 总线 | 电机 | 作用 |
|---|---|---|
| FDCAN1 | MG6012-i8 | 云台 pitch |
| FDCAN2 | DJI3508 ×3 | 摩擦轮 |
| FDCAN3 | DM6006 / DM4310 | 云台 yaw / 拨盘 |

---

## 2. 目录结构

```text
Shooter/
├─ Application/
│  ├─ system.h                 # 主枚举/结构体、任务句柄、栈/优先级、调参入口
│  ├─ PID/                     # 通用位置式 PID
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
│  ├─ DM6006/                  # 云台 yaw，MIT 协议
│  ├─ DM4310/                  # 拨盘，MIT 协议
│  ├─ MG6012-i8/               # 云台 pitch，0xA1 力矩帧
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
│  └─ UART_Transmit/           # 预留，任务未创建
├─ Core/                       # CubeMX：main、HAL、FreeRTOS、外设初始化
├─ Drivers/                    # STM32H7 HAL / CMSIS
├─ Middlewares/                # FreeRTOS / USB Device
├─ USB_DEVICE/                 # USB CDC（已初始化，暂无业务协议）
├─ MDK-ARM/                    # Keil 工程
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
MotorInit();      // 电机结构体、PID、CAN_id、方向
CANInit();        // 3 路 FDCAN 过滤器、队列、队列集、启动
Remote_Init();    // UART5 DMA + IDLE 接收
StateInit();      // state 初值：LOCKED / STOP
Gymba_Init();     // 云台结构体清零、DM/MG 使能
Shoot_Init();     // 发射结构体清零、DM4310 使能

xTaskCreate(GymbaTask, ...);
xTaskCreate(ShootTask, ...);
xTaskCreate(CANTransmit, ...);
xTaskCreate(RemoteTask, ...);
xTaskCreate(DecisionTask, ...);
vTaskDelete(NULL);
```

顺序原因：

1. `MotorInit()` 先建立 `motor_t` / PID / CAN_id；
2. `CANInit()` 建立每路发送队列和队列集，并启动 FDCAN；
3. `Remote_Init()` 启动遥控 DMA；
4. `StateInit()` 给状态机初值；
5. 两个 `*_Init()` 发 DM 使能帧（此时队列已存在）；
6. 最后才创建周期任务。

`Gymba_Init()` / `Shoot_Init()` 内部各有 10 ms 延时；TaskInit 的栈已从 128 words 增加到 **256 words**。

---

## 4. 任务模型

| 任务 | 优先级 | 栈（words） | 周期 | 主要工作 |
|---|---:|---:|---|---|
| `CANTransmit` | 5 | 256 | 事件驱动，最多阻塞 10 ms | `CAN_Tx()`：从队列集取帧并发送 |
| `DecisionTask` | 4 | 256 | 1 ms | 4 个电机 `*_Judge()` → `StateUpdate()` |
| `RemoteTask` | 4 | 256 | 10 ms | `Remote_Update()`：掉线、解锁、双上保护 |
| `GymbaTask` | 3 | 512 | 1 ms | 按 `rc_state` 调 `Gymba_Rough/Fine/Release`，再 `Gymba_Run()` |
| `ShootTask` | 3 | 512 | 1 ms | 按 `rc_state + shoot_state` 调 `Shoot_Ready/Push/Block`，再 `Shoot_Run()` |
| `UARTTransmit` | — | 256 | — | 当前**未创建**，预留 |

说明：

- `CANTransmit` 优先级最高，保证发送队列不积压；
- `DecisionTask` 和 `RemoteTask` 同优先级 4，`DecisionTask` 每 1 ms 刷新状态，`RemoteTask` 每 10 ms 处理一次遥控；
- `GymbaTask` / `ShootTask` 优先级 3，是最终执行层；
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
                 │  MG6012_Judge()              │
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
   │ DM6006 / MG6012    │              │ DJI3508 / DM4310   │
   │ 位置→速度→力矩/iq  │              │ 速度环 / 位置环    │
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
  → HAL_FDCAN_RxFifo0/1Callback
  → Can1/2/3Received_infoHandle
  → DJI3508Motor_ParaHandle / DM6006Motor_ParaHandle
    / DM4310Motor_ParaHandle / MG6012_i8Motor_ParaHandle
  → motor_t.feedback / realangle / realrotationrate
  → 下一周期 Judge / Control 使用
```

---

## 6. 状态机

### 6.1 顶层：`rc_state` / `shoot_state`

`Application/StateMachine/statemachine.c` 的 `StateUpdate()` 每 1 ms 执行一次：

| 条件 | rc_state | 发射状态 | 速度 |
|---|---|---|---|
| 遥控掉线 | `LOCKED` | `STOP` | 全部 0（`State_ForceStop`） |
| 双上保护 / 电机 protect | `PROTECT` | `STOP` | 全部 0 |
| 未解锁 `armed==0` | `LOCKED` | `STOP` | 全部 0 |
| s2 中档(2) | `ROUGH` | `STOP` | 云台 ROUGH 速度 |
| s2 下档(3) + s1 中档(2) | `FINE` | `READY` | 云台 FINE 速度 + 摩擦轮 2000 rpm |
| s2 下档(3) + s1 下档(3) | `FINE` | `PUSH` | 云台 FINE 速度 + 摩擦轮 5000 rpm |
| s2 下档(3) + s1 上档(1) | `FINE` | `STOP` | 云台 FINE 速度，发射停止 |
| s2 上档(1)（default） | `LOCKED` | `STOP` | 全部 0 |

- `armed`：右拨 s2 在中档(2)或下档(3) 一次置 1；中档=ROUGH、下档=FINE，上档=LOCKED。
- 左拨 s1：上档(1)=STOP，中档(2)=READY，下档(3)=PUSH。
- 双上保护：s1、s2 同时在上档(1) 时 `protect=1`、`armed=0`。
- DR16 原始帧里 s1=右拨、s2=左拨，原始开关值是 1上/3中/2下；`RemoteDecode` 先归一化为 1上/2中/3下，再交换为逻辑 s1=左拨、s2=右拨。

要点：

- `State_ForceStop()` 会把 `shoot_state`、`shoot_speed`、云台速度全部清零；这样 `ShootTask` 不会在 PROTECT/LOCKED 时继续按旧的 READY/PUSH 运行。
- `ShootTask` 还有第二道保险：只有 `state.rc_state == FINE` 才允许 READY/PUSH，否则一律 `Shoot_Block()`。
- `Protect_Judge()` 把“遥控双上保护”和 `DM4310 / DM6006 / MG6012` 的 `protect` 做逻辑或，写回 `now.protect`；**`DJI3508` 摩擦轮堵转只触发局部安全停机并锁存，不再触发全车 `PROTECT`**。

### 6.2 云台 yaw：`GymbaState`

`Gymba_Rough()` / `Gymba_Fine()` 只做一件事：把 `state.gymba_yaw_speed` / `state.gymba_pitch_speed` 写进 `g_gymba_state`，并标记模式；真正的控制在 `Gymba_Run()`。

yaw 内部状态：

| 状态 | 行为 |
|---|---|
| `RELEASED` | 未接管 / 掉线 / 上锁，`DM6006Release()` 零力矩 |
| `POSITION` | 摇杆积分目标角，不设绝对角度上限，可 360° 连续旋转 |
| `STALL` | 堵转锁存，零力矩；回中 150 ms 或反向推解除 |

- 目标角：`targetangle -= stick * rate * 1ms`；
- 堵转判据：误差 > 0.50 rad、转速 < 0.25 rad/s，持续 500 ms；
- yaw 不限制绝对角度；`DM6006Control` 用 `wrap_pi` 取最近的一圈，目标超过 ±12.5 rad 的协议量程时仍按最近目标跟随；
- 进入 STALL 后目标锚回实测角，误差立即归零。

### 6.3 云台 pitch：双层保护

1. **命令侧 clamp**：`[-15.0°, +37.5°]`（`system.h` 可调）；
2. **反馈侧跳闸**：实测角超过限位外侧 2° → `pitch_trip`，立即 `MG6012_i8Release()`；回到精确限位内才解除。

另外两轴都有 20 ms 反馈超时：`FrameCounter` 不再变化就视为掉线并释放。

### 6.4 发射：`ShooterState`

| 状态 | 摩擦轮 | 拨盘 |
|---|---|---|
| `READY` | 慢速待机，默认 2000 rpm | 保持位置 |
| `PUSH` | 按 20 rad/s² 斜坡加速到 5000 rpm | 到速 95% 且上一格到位才拨 |
| `STOP/BLOCK` | 释放 | 释放 |

- PUSH 的拨弹条件：`mode==PUSH`、摩擦轮实际转速 ≥ 95% 目标、上一格误差 < 0.25 rad；
- 每拨一格 `targetangle += 60°`；
- 方向自检：目标为正、实测持续为负 100 ms → `dir_fault_mask`，停轮；进入 STOP/BLOCK 的那一拍清故障位；
- 摩擦轮堵转保护（局部停机 + 锁存）：
  - `DJI3508_Judge()` 检测到任一摩擦轮堵转（150 ms）后置位对应电机的 `protect`，但不再进入全车 `PROTECT`（云台保持正常）；
  - `Shooter_state` 锁存 `fric_stall=1`，记录故障来源位 `fric_stall_mask` / `last_fric_stall_mask`（bit0=左 bit1=右 bit2=上）及累计次数 `fric_stall_count`；
  - 故障期间调用 `DJI3508SafeStop()` 切断电流并闭锁拨盘，**保留速度环 PID 状态**用于诊断，禁止自动解除或意外重启；
  - 人工检查并确认解除：仅在 `s1` 回到 `STOP` 档（上档）时，通过以下任一方式确认复位（清除锁存并复位 PID）：
    1. `s1=UP && s2=UP`（双上保护）持续 200 ms；
    2. `s1=UP`（STOP 档）且拨轮 `|wheel| >= 300` 持续 100 ms（不停云台即可复位）；
    3. 调试器/软件置位 `g_shooter_state.fric_fault_clear=1`（或调用 `Shoot_ClearFricStall()`）。
- 拨盘“到位”判断使用 `ShootWrapPi()` 回绕，避免累计多圈后 `target - real` 超过 π 导致永久不满足。

### 6.5 遥控器拨杆速查（左 S1 / 右 S2）

> 物理位置：**左拨杆 = S1，右拨杆 = S2**。DR16 原始帧里两者是反的，`RemoteDecode()` 已经交换过，这里说的都是交换后的项目逻辑值：1=上、2=中、3=下。

**右拨 S2 决定云台档位；左拨 S1 只在 FINE 档决定发射。**

| | S1 上(1) | S1 中(2) | S1 下(3) |
|---|---|---|---|
| **S2 上(1)** | `PROTECT`（双上保护），全部零输出 | `LOCKED`，全部零输出 | `LOCKED`，全部零输出 |
| **S2 中(2)** | `ROUGH` + `STOP` | `ROUGH` + `STOP` | `ROUGH` + `STOP` |
| **S2 下(3)** | `FINE` + `STOP` | `FINE` + `READY` | `FINE` + `PUSH` |

- 云台：`ROUGH` 摇杆满行程 yaw 3.0 rad/s、pitch 2.0 rad/s；`FINE` yaw 2.0 rad/s、pitch 1.0 rad/s（`system.h`）。
- 摇杆：右摇杆横向 `ch0` → yaw，右摇杆纵向 `ch1` → pitch；左摇杆 `ch2/ch3` 当前未使用；死区 10、满行程 660。
- 发射：`READY` 2000 rpm、`PUSH` 5000 rpm（`READY_SHOOT_SPEED` / `PUSH_SHOOT_SPEED`，单位是电机转子 rpm）。
- 解锁：上电后 `armed=0`，必须把 S2 拨到中档或下档（离开上档）才置 `armed=1`；S2 停在上档时即使已经解锁，`rc_state` 也只是 `LOCKED`。
- 双上保护：S1、S2 同时在上档 → `protect=1`、`armed=0`，任务层全部 Release；之后必须把 S2 拨回中/下重新解锁。
- 掉线 100 ms：`online=0`、`armed=0`，拨杆值清回中档，状态回 `LOCKED`。
- `DM4310 / DM6006 / MG6012` 任一电机 `protect` 仍会把 `now.protect` 置 1，整体走 `PROTECT`；`DJI3508` 摩擦轮堵转只停摩擦轮与拨盘，不影响云台。

推荐上电顺序：S1 上、S2 上（保持双上保护）→ 主控上电 → S2 拨中解锁（`ROUGH`）→ 需要发射时 S2 拨下（`FINE`），再用 S1 选 STOP / READY / PUSH。

---

## 7. 电机控制链

### 7.1 DJI3508（摩擦轮，CAN2）

```text
targetrotationrate (rad/s，输出轴)
  → DJI3508Control()：速度 PID
  → out = 电流指令（-16000 ~ +16000）
  → DJI3508Send()：3 个 int16 大端打包进 0x200
  → C620 ×3
```

- 反馈：0x201 / 0x202 / 0x203，机械角 0~8192、转子 rpm；
- 换算：`realrotationrate = rpm/60*2π/减速比*dir`；
- 无使能帧；`DJI3508Release()` 清 PID、零电流；`DJI3508SafeStop()` 零电流但保留速度环 PID 状态；
- `DJI3508_Judge()`：电流大 + 转速低 150 ms → `protect=1`（锁存，不再自动清零，需人工确认后 `DJI3508_ClearProtect()` 清除）。

### 7.2 DM6006（云台 yaw，CAN3）

```text
targetangle
  → 位置 PID（wrap_pi 误差）
  → target_speed
  → 速度 PID
  → target_torque
  → MIT 帧（p=pos, v=target_speed, kp=0, kd=0, t=torque）
  → 0x07
```

- 反馈：0x017；位置/速度/力矩 MIT 解码；
- `DM6006Enable()`：`0xFF×7 + 0xFC`，上电 / 每 500 ms 补发；
- `DM6006Release()`：目标锚回实测，MIT 帧零力矩；
- `DM6006_Judge()`：超速 50 ms 或堵转 250 ms → `protect=1`。

### 7.3 DM4310（拨盘，CAN3）

```text
targetangle（每发 +60°）
  → 位置 PID
  → 速度 PID
  → MIT 力矩帧
  → 0x108
```

- 反馈：0x018；
- `DM4310Enable()` / `DM4310Release()` 与 DM6006 类似；
- `DM4310_Judge()`：超速 / 堵转 → `protect=1`；
- 注意：`0x108` 与 `0x018` 必须和电机上位机里的 CAN ID / Master ID 配置一致。

### 7.4 MG6012-i8（云台 pitch，CAN1）

```text
targetangle
  → 位置 PID（wrap_pi）
  → target_speed
  → 速度 PID
  → target_iq
  → 0xA1 转矩帧（data[4..5] = iq 小端，data[1..3]=0）
  → 0x141
```

- 反馈：0x141，命令字 0xA1 / 0xA4 / 0x9C；
- `MG6012_i8Enable()`：先发 0x88 电机运行，再发一帧 iq=0 的 0xA1；
- `MG6012_i8Release()`：PID 复位 + 0xA1 零 iq；
- 没有外部 PID 时退回 0xA4 内部位置环（data[2..3]=maxSpeed，data[4..7]=angle；当前工程 PID 已绑定，不会走这条路）；
- `MG6012_Judge()`：超速 / 堵转 → `protect=1`。

### 7.5 保护链

```text
电机反馈 ──▶ *_Judge() ─┬─▶ DM4310/DM6006/MG6012.protect ─┐
                        │                                 ├─▶ Protect_Judge() → now.protect=1 → 全车 PROTECT
遥控双上 ──▶ rc.protect ──────────────────────────────────┘
                        └─▶ DJI3508[0..2].protect ─────────▶ Shooter_state 锁存 → 仅摩擦轮安全停机 & 闭锁拨盘
```

四个 Judge 在 `DecisionTask` 中每次 `StateUpdate()` 之前执行，所以保护在一帧内生效。

---

## 8. CAN 发送与接收

### 8.1 发送

- 每路 CAN 一个 `tx_queue`，深度 `CAN_LENGTH = 8`；
- `CAN_Queue` 是 3 路队列的队列集；
- `CAN_Tx()` 用 `xQueueSelectFromSet(..., 10 ms)` 等任意一路就绪，然后循环取空；
- `CAN_TxFrame_t.can` 为 NULL 时，按出队的队列反查 `CAN_Instance[i].can`；
- `Send_Data()` 填 FDCAN 头（经典帧、标准/扩展、DLC=8）并写入 TX FIFO。

注意：生产者用 `xQueueSend(..., 0)`，队列满时**静默丢帧**。如果 1 ms 周期内发送量超过队列深度，需要加大队列或降低发送频率。

### 8.2 接收

| 总线 | 过滤器 | FIFO | 处理函数 |
|---|---|---|---|
| FDCAN1 | `0x141` | FIFO0 | `Can1Received_infoHandle` → MG6012 |
| FDCAN2 | `0x200` + mask `0x700` | FIFO1 | `Can2Received_infoHandle` → DJI3508[0..2] |
| FDCAN3 | `0x017` / `0x018` | FIFO1 | `Can3Received_infoHandle` → DM6006 / DM4310 |

---

## 9. 关键数据结构

| 结构体 | 位置 | 作用 |
|---|---|---|
| `system_state_t` | `system.h` | 顶层状态：`rc_state`、`shoot_state`、云台速度、发射速度 |
| `GymbaState_t` | `Gymba_state.h` | 云台模式、速率、yaw 状态、pitch 限位/跳闸、反馈标志、调试量 |
| `ShooterState_t` | `Shooter_state.h` | 发射模式、摩擦轮目标/斜坡、拨弹状态、方向故障、反馈标志、累计格数 |
| `motor_t` | `motor_init.h` | 电机类型/ID/方向/减速比/反馈/PID/输出/CAN 帧/protect |
| `RC_Ctrl_t` | `Remote_Control.h` | 通道、s1/s2、鼠标、键盘、online/armed/protect |
| `CAN_Instance_t` | `can.h` | 控制器、RX FIFO、发送队列 |
| `CAN_TxFrame_t` | `can.h` | id/data/dlc/is_extended/can |

单位约定：

- `state.gymba_*_speed`：rad/s（目标角速度）；
- `state.shoot_speed`：电机**转子 rpm**；
- `motor_t.realrotationrate`：输出轴 rad/s；
- `motor_t.realangle`：rad，DM/MG 相对各自零位；
- `GymbaState_t.pitch_*_d`：度，只用于调试显示。

---

## 10. 调参位置

### 10.1 只改 `Application/system.h`

- 云台快慢：`ROUGH/FINE_GYMBA_YAW_SPEED`、`ROUGH/FINE_GYMBA_PITCH_SPEED`；
- 云台限位：`GYMBA_PITCH_MIN_DEG/MAX_DEG`、`GYMBA_PITCH_TRIP_MARGIN_DEG`；yaw 不设绝对角度限制；
- 堵转/回中：`GYMBA_YAW_STALL_*`、`GYMBA_YAW_CENTER_*`；
- 发射速度：`READY_SHOOT_SPEED`、`PUSH_SHOOT_SPEED`（rpm）；
- 发射斜坡/拨弹：`SHOOT_FRIC_RAMP_RAD_S2`、`SHOOT_FRIC_READY_RATIO`、`SHOOT_STIR_*`；
- 反馈/使能周期：`GYMBA_FB_TIMEOUT_MS`、`SHOOT_FB_TIMEOUT_MS`、`*_DM_ENABLE_PERIOD_MS`；
- 任务栈/优先级：`*_TASK_SIZE`、`*_TASK_PRIORITY`。

### 10.2 驱动头文件

- PID 增益、输出限幅：`Application/PID/PID.h` 及调用处；
- 电机 ID、减速比、协议量程：`Hardware/*/*.h`；
- 机械零位：`GIMBAL_PITCH_ZERO_POINT`、`DM6006/4310` 相关宏。

### 10.3 模块内部常量

- `Gymba_state.c`：`RAD2DEG`、pitch 弧度换算；
- `Shooter_state.c`：`SHOOT_PI`、`FIRE_REQUIRES_FRIC_READY`；
- 这些是“实现常量”，一般不需要动。

---

## 11. 构建与当前状态

- Keil MDK，ArmClang 6.24；
- 最近一次构建：

```text
Program Size: Code=76388 RO-data=928 RW-data=260 ZI-data=311100
dm_mcV610.axf - 0 Error(s), 0 Warning(s)
```

- 没有做整机链接之外的上机验证；首次上电请先架空、限流，确认 CAN 反馈和方向。

---

## 12. 已知限制 / 注意事项

1. **`UARTTransmit` 任务未创建**：`uart_transmit.c` 只定义了 3 个队列，`UARTinit()` 也被注释；UART 发送功能目前是预留。
2. **`Hardware/CBoardIMU/IMU.c` 和 `IMU.h` 均为空**，当前未实现 IMU 姿态解算，也没有世界坐标系下的云台姿态稳定控制。`Hardware/UART/uart.c` 为空文件，`BombSupply` 仅有占位实现。使用这些功能前需要补齐。
3. **`qp/` 未加入工程**：当前固件使用 FreeRTOS，QP/C 只是目录残留。
4. **DM4310 的 `0x108` / `0x018`** 需要和电机上位机里的 CAN ID / Master ID 对应；如果反馈收不到，先核对这两个值。
5. **pitch 限位是保守值**（-15°~+37.5°），首次上机必须实测上下机械挡块后再决定是否收紧。
6. **1 ms 固定 `dt`**：`Gymba_Run` / `Shoot_Run` 里的积分和斜坡都按 1 ms 计算；任务实际周期受调度影响，会有少量抖动。
7. **遥控快照 10 ms 更新、状态机 1 ms 使用**：同一帧遥控数据会被状态机复用约 10 次，这是正常设计；掉线判定在 `Remote_Update` 里。
8. **CAN 队列满会丢帧**：`xQueueSend(..., 0)` 不等待；发送频率过高时需要加深队列。
9. **`GYMBA_YASK_SIZE` 拼写**：历史遗留的宏名（YASK），不影响功能，改的话注意一起改 `task_init.c`。
10. **USB CDC 已初始化但无业务协议**：`MX_USB_DEVICE_Init()` 只把 USB 设备跑起来，当前没有上位机通信协议。

---

## 13. 一句话数据流

```text
DR16 → rc_ctrl → StateUpdate → state
                                  ├─ GymbaTask → Gymba_state → DM6006/MG6012 → CAN1/CAN3
                                  └─ ShootTask → Shooter_state → DJI3508/DM4310 → CAN2/CAN3
电机反馈 → FDCAN RX → motor_t → Judge → protect → StateUpdate
CAN 发送队列 → CANTransmit → CAN_Tx → FDCAN TX
```
