# Tune 参数系统

## 参数绑定

支持：

- `float`
- `int32_t`
- `uint32_t`
- `bool`

主要宏：

```text
TUNE_BIND_F32
TUNE_BIND_F32_UNIT
TUNE_BIND_F32_SAFE
TUNE_BIND_I32
TUNE_BIND_U32
TUNE_BIND_BOOL
TUNE_BIND_*_APPLY
```

每个参数由 `component.name` 生成稳定 FNV-1a 32-bit ID，因此参数在源文件中的排列顺序变化不会改变 ID。

## 写入策略

`WritePolicy`：

| 策略 | 用途 |
|---|---|
| Live | PID 等允许运行期微调的参数 |
| SafeOnly | 需要安全状态修改的限制参数 |
| KillOnly | 方向、几何、危险参数 |
| ReadOnly | 只读展示 |

## Session

PC 必须先 HELLO 建立 session。Heartbeat 超时后：

- session 自动关闭；
- 未保存的临时参数回滚到 committed 值；
- 防止断线后留下不明确的临时配置。

## Apply callback

Apply callback 必须轻量。推荐只置 pending flag，由参数所属控制任务在自己的上下文真正应用，不要在调参通信任务中直接重配电机/外设。
