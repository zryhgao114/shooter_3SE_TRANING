# Changelog

## 2.5.6

- 从 RM Studio V256 中抽离 MCU 公共层为独立单库；
- Tune / Monitor / Watch / Trace / Runtime 保持 v2.5.6 行为；
- CMake 改为通用 standalone target `rm_studio::mcu`；
- 去除 UICRM / DJI Board 专用构建耦合；
- CRC16 改为库内自包含实现，保持 V256 checksum 兼容；
- Tune / Watch linker section 边界改为 weak，空 registry 可安全链接；
- 增加 Host tests、host minimal example 和 STM32 port skeleton；
- 增加完整中文接入/持久化/资源/协议兼容文档。


## Documentation refresh

- Added exact V256-vs-standalone status report.
- Added full migration guide for existing V256 projects and new STM32 projects.
- Added STM32 integration cheat sheet.
- Public package still contains no `tools/` directory.
