# 云台 ADRC

参考 `hero_up/PrivateApplications/ADRC` 和 `MainControl/gimbalControl.c`：
保留 LTD 二阶跟踪、ESO 扰动估计、误差反馈及扰动补偿的结构。
本移植使用线性 ESO，速度误差采用电机实测速度，避免复制参考工程
对云台全局变量、DWT 和度制非线性观测器的依赖。

## 接入与单位

- `DM6006Control()`：yaw，输出 N·m，仍发送 kp=kd=0 的 MIT 帧。
- `MG6012_i8Control()`：pitch，输出 iq，仍发送 0xA1。
- 两轴输入统一为 rad、rad/s，周期采用 `GYMBA_PERIOD_S`（1 ms）。
- `u = (k1 * e1 + k2 * e2 - z3) / b + feedforward`。
- ESO 使用上一周期限幅后的输出；pitch 使用实际打包的整数 iq。
- yaw 的 LTD、ESO 和位置误差均按 ±π 环绕，支持跨零和多圈目标。
- 释放、掉线、限位及堵转沿用原状态机；释放时清除观测器和控制输出，
  下次控制从最新反馈初始化。pitch 重新标零时同步清除目标与观测器。

## 配置与调试

`Application/system.h` 的 `GYMBA_YAW_USE_ADRC` 和
`GYMBA_PITCH_USE_ADRC` 默认均为 `1`，各自改为 `0` 可恢复对应轴的双环 PID。
原 PID 参数只在 PID 模式有效；前馈参数在两种模式下都有效。
`GYMBA_*_ADRC_*` 为上电默认参数，不是已验证的实机整定值。

RM Studio 的 `YawADRC`、`PitchADRC` 组提供：

- 安全状态下可写：`r`、`b`、`k1`、`k2`、`beta01/02/03`、`z3_limit`。
- 观测：`z1`（rad）、`z2`（rad/s）、`z3`（rad/s²）、`Output`（N·m/iq）。
- 原 `Gimbal` 组的目标、角度、误差、转速和档位/前馈仍保留；
  ADRC 模式的误差为平滑目标与观测位置的误差，不再注册无效的 PID 调参项。

初值借鉴参考工程带宽，但电机和控制对象不同，不能视为可直接上车的参数。
pitch 的 `b` 从参考工程的 `3 deg/s²/iq` 换算为
`0.0523599 rad/s²/iq`，保留 `k1=70`、`k2=8` 和较低的扰动积分增益。
输出不超过当前驱动的 yaw ±20 N·m、pitch ±900 iq。
这些限幅是现有上限，不代表初次测试应使用的输出。

首次实机测试应固定机器人、支撑 pitch、防止伤人，先降低输出限幅并核对
电机方向、反馈速度单位及周期，再逐轴整定 `b`、反馈增益与 ESO 带宽。
软件仿真不能证明实际机械系统稳定。

## 主机回归

在仓库根目录运行 `py -3 tests/run_adrc_tests.py`，需要 GCC 在 PATH 中。
测试编译实际 ADRC、驱动和云台状态机源码，仅替换 RTOS/CAN 外设接口，
并分别检查双轴 ADRC、双轴 PID 和两种混合配置。
