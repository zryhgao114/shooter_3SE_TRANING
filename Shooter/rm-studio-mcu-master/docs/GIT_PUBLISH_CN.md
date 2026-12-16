# Gitee 首次发布

当前仓库建议名称：

```text
rm-studio-mcu
```

当前 Gitee 远端示例：

```text
https://gitee.com/ZZY-YES/rm-studio-mcu.git
```

如果本地已经执行过 `git init`，先确认工作区根目录就是本仓库内容，然后：

```powershell
git branch -M main
git remote add origin https://gitee.com/ZZY-YES/rm-studio-mcu.git
```

如果 `origin` 已存在：

```powershell
git remote set-url origin https://gitee.com/ZZY-YES/rm-studio-mcu.git
```

检查：

```powershell
git remote -v
git status --short --ignored
```

确认 `.vscode/`、`build/`、编译产物、日志和密钥没有进入待提交列表后：

```powershell
git add -A
git status
git commit -m "feat: initial release of RM Studio MCU v2.5.6" `
  -m "Publish the standalone RM Studio MCU library under GNU LGPL v3 or later (LGPL-3.0-or-later)." `
  -m "Includes tuning, monitoring, watch/trace, runtime integration, persistent configuration, host tests, examples, and integration documentation."

git push -u origin main
```

正式版本 Tag：

```powershell
git tag -a v2.5.6 -m "RM Studio MCU v2.5.6"
git push origin v2.5.6
```

最终检查：

```powershell
git status
git log --oneline --decorate -5
git tag
git remote -v
```
