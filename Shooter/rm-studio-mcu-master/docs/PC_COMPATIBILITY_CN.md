# 与 RM Studio PC 的兼容关系

本仓库来源于 RM Studio V256 MCU 公共层，协议版本保持：

```text
Tune protocol: v2
RM Studio MCU release: 2.5.6
```

UART 与 USB 只是 Transport。只要字节流可靠传输，同一套 MCU 协议可以由不同物理链路承载。

如果后续修改 command、payload ABI、CRC、参数 catalog 编码或 monitor frame，应同步升级 PC 与 MCU，并在 README / CHANGELOG 标记兼容边界。
