# Security Policy

RM Studio 可修改真实机器人运行参数，因此安全边界必须在 MCU 端成立。

报告安全问题时请说明版本、受影响 command、复现条件和潜在影响。不要在公开 Issue 中上传真实私钥、Token、设备敏感配置或未脱敏日志。

实现层面请保持：

- 参数写入需要有效 Session；
- Heartbeat 超时自动关闭；
- WritePolicy 由 MCU 决策；
- Flash Save 是明确操作；
- RX payload 长度、CRC、参数范围必须验证；
- 调试链路不得绕过机器人本身的硬安全状态机。
