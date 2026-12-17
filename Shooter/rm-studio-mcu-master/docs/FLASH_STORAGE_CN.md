# Flash / EEPROM 模拟配置

RM Studio MCU 不直接操作 STM32 Flash，而是通过 `StorageBackend` 使用你工程现有 Flash API。

## A/B 双 Slot

持久化格式使用两个 slot：

- generation 选择更新版本；
- CRC16 校验完整性；
- 写入失败时旧 slot 仍可保留；
- 保存成功后切换 active slot。

## 固件默认值更新

每个参数保存 factory fingerprint。新固件中某个参数的代码默认值改变时，库可以识别该参数 factory 发生变化，并按当前 schema/factory 逻辑迁移，而不是盲目让旧 EEPROM 永久覆盖新固件默认值。

## 集成注意

- Flash 区域必须与固件镜像区域严格隔离；
- slot_size 至少覆盖 `TUNE_MAX_SNAPSHOT`；
- erase/write 的对齐要求由平台 adapter 处理；
- 掉电安全依赖你的 Flash 写入原子性以及 A/B slot 规划；
- 正式机器人上建议 Save 只在明确用户操作时发生，不做高频自动写 Flash。
