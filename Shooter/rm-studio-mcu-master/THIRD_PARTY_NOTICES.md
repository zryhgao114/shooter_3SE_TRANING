# Third-Party Notices

当前 standalone core 不再包含 V256 原工程中的 `boards/third_party/crc_check`，CRC16 已由 RM Studio MCU 自包含实现，因此公共库没有该源码依赖。

本仓库不包含 STM32 HAL、CMSIS、FreeRTOS、RT-Thread 或其他 MCU SDK。使用者在自己的固件工程中链接/包含这些组件时，应继续遵循相应上游许可证。

Host tests 仅使用标准 C++ / CMake 工具链。
