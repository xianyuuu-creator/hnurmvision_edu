# 第四讲实验记录

> 记录日期：2026-11-22
> 环境：Ubuntu 22.04、ROS2 Humble、仿真器 `simulation/simulator/bin/daedalus`
> 配置：`configs/simulation.yaml`，`ROS_DOMAIN_ID=89`
> 说明：这是实现后的实测记录，方便答辩时引用“预期 vs 实际”。

---

## 1. 构建

```bash
./scripts/build_training.sh
```

结果：`[100%] Built target training`，`-Wall -Wextra -Wpedantic` 无警告。

---

## 2. 静止靶（3 号，默认）

### 2.1 图像输入

第三讲输出的四个角点（像素）：

```text
左上 (686, 633)
右上 (755, 633)
右下 (755, 662)
左下 (686, 662)
```

框宽约 69 px，高约 29 px。

### 2.2 PnP

```text
tvec = (0.001, 0.218, 2.645) m
重投影平均误差 = 0.051 px
```

### 2.3 世界系估计

```text
p_world = (2.782, 0.001, -0.066) m
v       = (0.000, 0.000, 0.000) m/s
```

### 2.4 TF 真值

同一时刻 `/tf` 中：

```text
odom（云台位置）      = (0.000, 11.000, -0.009)
armor_4（前装甲中心） = (0.000, 8.2197, -0.0754)
```

相对向量（ROS map）：

```text
p_armor - p_gimbal = (0.000, -2.7803, -0.0660)
```

按 `D * M^T` 换到讲义世界系：

```text
p_world_gt = (2.780, 0.000, -0.066) m
```

### 2.5 误差

```text
|p_world - p_world_gt| ≈ 0.002 m
```

结论：PnP + 相机偏移 + 坐标链正确。

---

## 3. 平移靶（4 号，按 F6 一次）

### 3.1 世界系轨迹

多次采样：

```text
p_world = (2.77 ~ 2.79, -0.50 ~ +0.50, -0.066) m
```

- x 基本不变，约 2.78 m；
- y 在 ±0.5 m 之间往返（仿真器振幅 0.5 m）；
- z 约 -0.066 m，不变。

### 3.2 速度

```text
v_y 峰值约 +0.81 / -0.81 m/s
```

理论值：

```text
v_max = A * 2π / T = 0.5 * 2π / 4 ≈ 0.785 m/s
```

实测接近理论值，方向周期性换向。

### 3.3 250 ms 预测误差

预测时间 n 由 `TrackingState::prediction_horizon` 控制，默认 `0.25 s`（250 ms），
可以运行时修改；预测队列的 `due` 时刻会同步变化。

```text
pred_err = 0.015 ~ 0.080 m
```

理论最小误差（正弦运动、匀速预测）：

```text
≈ 0.5 * A * ω² * 0.25² ≈ 0.039 m
```

实测在同一量级，满足 `< 0.1 m`。

### 3.4 画面

- 绿色：当前检测框；
- 橙色：250 ms 预测框；
- 装甲板中心三条短线：x 红、y 绿、z 蓝，PnP 姿态可视化；
- 左上角：`p`、`v`、`reproj`；
- 左下角：`prediction error: x.xxx m`。

录屏截图显示：平移靶到端点时速度接近 0，预测框与当前框几乎重合；
到中间时预测框沿 y 方向提前约 0.2 m。

---

## 4. 目标丢失

把云台转开或让目标离开画面后：

- 函数返回 `std::nullopt`；
- 预测框和误差文字立即消失；
- 0.2 s 后 `TrackingState::reset()`。

（本项按代码路径验证；录屏时补一段演示。）

---

## 5. 验收清单

- [x] 静止靶 `|position|` 约 2.78 m（前装甲），与 TF 误差约 2 mm；
- [x] 重投影平均误差约 0.05 px，远小于 2 px；
- [x] 静止靶滤波后速度 0.000 m/s；
- [x] 平移靶速度峰值约 0.81 m/s，接近 0.785；
- [x] 预测框橙色，与绿色当前框区分；
- [x] 250 ms 误差显示在左下角；
- [x] 目标丢失返回 `nullopt`，清预测；
- [x] `armors` 为空或 `calibration` 无效时不崩溃；
- [x] 第一帧返回 `nullopt`，第二帧才输出速度；
- [x] 卡尔曼滤波（匀速模型）实现；
- [x] 静止靶 mp4：`lesson04_final_clean.mp4` 前半段（无坐标轴，带 TF 真值/误差）；
- [x] 平移靶 mp4：`lesson04_final_clean.mp4` 后半段（无坐标轴，预测框/左下角误差）；
- [x] 调研笔记：`docs/lesson04_research.md`。

---

## 6. 录像说明

`docs/recordings/` 下有以下文件：

> **提交用：`lesson04_final_clean.mp4`**（无片头/片尾、无坐标轴，静止靶 + 平移靶直接拼接）。
> 下面是分场景原始文件，方便单独查看。

| 文件 | 内容 |
|---|---|
| `lesson04_final_clean.mp4` | **提交用**：静止靶（PnP 位置 + TF 真值 + 误差）+ 平移靶（250 ms 预测框 + 左下角误差），无标题页、无坐标轴 |
| `lesson04_static_no_axes.mp4` | 静止靶无坐标轴原始画面（`final_clean` 前半段，未叠真值） |
| `lesson04_translating_no_axes.mp4` | 平移靶无坐标轴原始画面（`final_clean` 后半段） |
| `lesson04_static_with_gt.mp4` | 静止靶，带位姿轴 + TF 真值/位置误差 |
| `lesson04_translating.mp4` | 平移靶，带位姿轴 + 预测框/左下角误差 |
| `lesson04_final.mp4` | 旧版合集，带标题页和位姿轴 |
| `lesson04_static.mp4` | 静止靶带位姿轴原始画面 |

叠字说明：`2.780, 0.000, -0.066` 是同一场景下用 `/tf` 单独测得的装甲中心真值
（`odom` 与 `armor_4` 相减，再按 `D * M^T` 换到讲义世界系），不是从检测结果反推的。
可以用 `scripts/show_ground_truth.py` 现场复现。

---

## 7. 下一步

1. 提交 `docs/recordings/lesson04_final_clean.mp4`（无片头/片尾、无坐标轴）；
2. 按 `docs/lesson04_walkthrough_kalman.md` 第 10 节准备答辩；
3. 如果老师要求现场演示真值，终端 3 运行：

   ```bash
   source /opt/ros/humble/setup.bash
   source simulation/install_interfaces/setup.bash
   export ROS_DOMAIN_ID=89
   python3 scripts/show_ground_truth.py
   ```
