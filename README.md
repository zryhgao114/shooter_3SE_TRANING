# shooter_3SE_TRANING

STM32H723VGTx 发射机构固件。默认 `COLLECET_FLAG=0`，使用正常控制模式；不要为常规烧录改成自动激励的采集模式。

## 拉取后编译

源码、STM32 HAL/CMSIS/FreeRTOS、RM Studio 库、启动文件和工程配置均保存在仓库内，不需要复制原作者电脑上的文件。编译工具、设备 Pack 和调试器驱动需要在使用者电脑上安装。

### Keil µVision

1. 安装 Keil MDK、Arm Compiler 6.24，并在 µVision 中注册该编译器。工程目标固定使用 `V6.24`；其他编译器版本不属于默认配置。
2. 通过 Pack Installer 安装 `Keil::STM32H7xx_DFP@4.1.3` 和 `ARM::CMSIS@6.4.0`。
3. 打开 `Shooter/MDK-ARM/dm_mcV610.uvprojx`，选择目标 `dm_mcV610`。
4. 执行 **Rebuild all target files**。工程使用相对路径，输出目录会自动生成。
5. 本次生成的固件为 `Shooter/MDK-ARM/dm_mcV610/dm_mcV610.axf` 和 `.hex`。不要使用以前遗留的输出文件。

### VS Code / CMSIS

保留了 CMSIS 工程，可使用 Arm CMSIS Solution 扩展和 Arm Tools Environment Manager 安装工程声明的 AC6 6.24 工具链。打开 `Shooter/MDK-ARM` 文件夹，加载 `dm_mcV610.csolution.yml`。

从 `Shooter/MDK-ARM` 目录执行：

```powershell
cbuild dm_mcV610.csolution.yml --packs --update-rte --rebuild
```

`cbuild`、Arm Compiler 6.24、CMake、Ninja 和设备 Pack 需已安装并可被工具发现。CMSIS 输出为 `out/dm_mcV610/dm_mcV610/dm_mcV610.axf`。

## 烧录

1. 先卸弹、固定并托住机构，准备独立断电开关。烧录后可能启动任务，不要在无防护状态下上电。
2. 通过 SWD 连接匹配的调试器及目标板，并共地。
3. Keil 工程保留了 `.uvoptx` 中的 CMSIS-DAP 调试设置，以及 STM32H72x/73x 1 MB Flash 算法，地址为 `0x08000000`。在 **Options for Target → Debug** 检查并选择本机实际使用的调试器；使用 ST-Link/J-Link 时需选择对应驱动。
4. 在 **Utilities → Settings → Flash Download** 确认 Flash 算法后执行 **Download**。必须先完成本次 Rebuild。
5. CMSIS-DAP / pyOCD 用户可使用保留的 `.vscode` 配置和 `pyocd.yaml`；先构建，再使用 **CMSIS Load**。调试器型号、连接状态和实际烧录结果需要在对应硬件上确认。

不把主机编译或配置检查视为实机安全验收。通电测试步骤与已知限制见 `Shooter/TEST_FLOW.md`、`SAFETY_CAN3_REPORT.md`。

## 本次编译验证

仅导出待提交文件到全新目录，不复制本机旧编译输出：

- Keil / Arm Compiler 6.24：完整 Rebuild 和链接通过，`0 Error(s), 0 Warning(s)`，生成 `.axf` 和 `.hex`。
- CMSIS-Toolbox 2.16 / Arm Compiler 6.24 / CMake 3.31.12：Rebuild 通过，`1 succeeded, 0 failed`。工具会提示建议升级 CMake，以及旧汇编器弃用和汇编阶段未使用依赖参数。
- 未连接硬件，未执行烧录或实机运行。Python 测试脚本移除后未重新运行主机测试。

## Git 文件范围

- 保留业务源码、工程配置、链接脚本、启动文件、RTE 设备配置和依赖源码。
- 编译输出、临时目录、个人窗口布局、本机工具路径和 Python 缓存不纳入版本管理；这些文件可在本机重新生成。
- Python 测试脚本已移除，`tests/` 保留的 C/C++ 文件不参与固件编译，目前没有主机测试的一键运行入口。
