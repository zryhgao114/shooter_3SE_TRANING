# 自动 Registry 与链接器

`TUNE_BIND_*`、`RM_WATCH_*`、`RM_TRACE_DECLARE` 使用 ELF section 自动收集描述符。

在 GNU/Clang ELF 工具链中，section 名分别为：

```text
rm_tune_params
rm_studio_watch
rm_studio_trace
```

库通过 `__start_<section>` / `__stop_<section>` 读取边界。当前实现把这些边界声明为 weak，因此即使某类描述符完全没有定义，也会得到空 Registry，而不是因为缺 section 直接链接失败。

推荐工具链：Arm GNU Toolchain / GCC + GNU ld 或兼容 ELF linker。

非 GNU section 工具链可以不使用绑定宏，直接构造 `ParamDescriptor[]` / `WatchDescriptor[]` 并用公开构造函数建立 `Registry(begin,end)`。
