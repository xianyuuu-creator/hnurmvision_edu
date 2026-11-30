# 2026-11-28 录屏版备份

这是录屏时使用的版本，包含：

- `src/main.cpp`：每张图只发一条命令（`devices.write` 在 `if (input)` 内、画图之前），
  消除空闲时 ~400 Hz 的 LOST_TARGET 流；
- `[main]` / `[track]` / `[assoc]` 临时诊断打印；
- `lesson04_tracking.cpp` 中的关联/马氏门控计数；
- `lesson05_aiming.cpp`：无端点禁射，`kExtraLeadTime = 0.07`。

恢复方法：

```bash
cp backups/recording_2026-11-28/main.cpp src/main.cpp
cp backups/recording_2026-11-28/lesson04_tracking.cpp lessons/lesson04_tracking.cpp
cp backups/recording_2026-11-28/lesson05_aiming.cpp lessons/lesson05_aiming.cpp
./scripts/build_training.sh
```

`recording_version.patch` 是相对最近一次提交的完整 diff，作为补充备份。
