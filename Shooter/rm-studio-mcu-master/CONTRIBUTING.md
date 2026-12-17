# Contributing

欢迎提交 Issue / Merge Request。

请遵守：

1. 不把 HAL / BSP / RTOS 强绑定进公共 core；
2. USB/UART 只作为 Transport，不复制业务协议；
3. 不在 Watch/Trace 路径增加会阻塞车辆实时任务的等待；
4. 修改 protocol / storage ABI 时同步更新文档和测试；
5. 第三方代码必须保留其原始版权与许可证；
6. 原创贡献应能以 `LGPL-3.0-or-later` 发布。

提交前建议：

```bash
cmake -S . -B build -DRM_STUDIO_BUILD_TESTS=ON
cmake --build build
ctest --test-dir build --output-on-failure
```
