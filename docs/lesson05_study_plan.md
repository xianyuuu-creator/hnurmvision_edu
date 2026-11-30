# 第五讲学习流程（教练版）

> 目标：让你**自己**写出 `lessons/lesson05_aiming.cpp`，并且能解释、验证、调试每一步。
> 代码由你写，我只做教练：解释合同和坐标、给验证方法、检查数字、review 代码。
>
> 和前四讲一样，**不跳阶段**。每个阶段都有“检查点”，检查点是“关掉文档也能讲出来 /
> 测出来”，不是“看过了”。

---

## 0. 第五讲一句话

> 把第四讲的 `Target`（世界系位置 + 速度）变成 `Command`（绝对 yaw/pitch + 是否开火），
> 让 25 m/s 的弹丸在重力下命中约 2.8 m 外的装甲板中心。

第五讲不碰检测、PnP、卡尔曼；它只消费 `Target`，输出云台角。

### 验收场景

| 场景 | 仿真器操作 | 期望 |
|---|---|---|
| 静止靶（3 号） | 默认就是；`F7` 开始计时 | 云台锁定后持续命中，命中率越高越好 |
| 平移靶（4 号） | 按一次 `F6` 切到平移靶 | 目标左右移动时仍能命中 |
| 失败安全 | 目标消失 / 参数非法 | `control=false`、`shoot=false`，云台放开 |

仿真器计分板：

- `F6`：切换靶车（静止 → 平移 → 旋转）；
- `F7`：开始 / 暂停本轮统计；
- `F8`：清零；
- `F9`：导出 `training_scores.json`（shoot / hit / accuracy / DPS）。

`configs/simulation.yaml` 的 `allow_fire` 默认是 `false`。调云台阶段先保持 `false`；
要打命中时改成 `true`。

---

## 1. 输入输出合同

```cpp
Command lesson05_aiming(const Target& target, TimePoint timestamp, double bullet_speed);
```

| 项目 | 内容 |
|---|---|
| `target.position` | 世界系（x 前、y 左、z 上），**相对云台原点**，单位 m |
| `target.velocity` | 同一世界系，单位 m/s |
| `timestamp` | 该 `Target` 对应的图像时刻（`steady_clock`） |
| `bullet_speed` | 弹丸初速度，m/s，必须是有限正数 |
| `Command::control` | `true` 才请求云台跟随 |
| `Command::shoot` | `true` 请求发射；最终还要过 IO 的 `allow_fire` 门控 |
| `Command::yaw` | 世界/IMU 参考系下的绝对偏航角，rad |
| `Command::pitch` | 世界/IMU 参考系下的绝对俯仰角，rad |

**关键**：`Command.yaw/pitch` 是**云台角**，不是“目标视线角”。IO 会先做单位转换和符号处理：

```text
Command.yaw/pitch (rad)
  → write(): yaw 归一化、pitch 取负、转度
  → VisionSendData.yaw/pitch (deg)
  → 仿真器插件：pitch 再取负，作为云台 YXZ 欧拉角
```

所以第五讲输出的 `pitch` 必须和仿真器云台的 pitch 约定一致；中间的两层符号会互相抵消，
**不要自己在 IO 里再加一次负号**。

---

## 2. 写代码前必须能回答的 7 个问题

1. 子弹从哪里发射？枪口和云台原点是同一个点吗？
2. `configs/simulation.yaml` 里“相机/枪口固定仰角 25°”是什么意思？它应该
   体现在 `Command.pitch` 的哪一边？
3. `Command.pitch` 和目标视线仰角是同一个角吗？静止靶时，如果目标与云台同高，
   `Command.pitch` 大约应该是多少？
4. 25 m/s、2.8 m，飞行时间大约多少？重力下坠大约多少？和装甲板高度比呢？
5. 平移靶为什么要提前量？提前量由哪两段时间组成？
6. `timestamp` 怎么变成“图像年龄”？为什么不能用 ROS 系统时间直接减？
7. 哪些情况必须返回 `control=false`？为什么不能“保持上一帧输出”？

答不上来的，就是阶段 0/1 要补的。

---

## 3. 仿真器专属接缝（先读，能省几小时）

这些不是“通用自瞄理论”，而是本仓库仿真器的固定参数。它们决定你的公式在接缝处对不对。

### 3.1 弹速、重力、阻力

来自 `simulation/simulator/config.toml`：

```text
[projectile]
speed = 25.0              # m/s
[projectile.aerodynamics]
enabled = false           # 没有气动阻力
```

重力 `g = 9.81 m/s²`，方向竖直向下（世界系 `-z`）。
所以本讲的弹道就是标准的**真空抛物线**，不需要数值积分，也不需要查表。

`/vision_receive_data` 的 `bullet_speed` 也是 25；公式里用输入参数，不要写死 25。

### 3.2 相机/枪口固定仰角 25°

`configs/simulation.yaml` 写明：

> `vehicle.glb` 中相机/枪口固定仰角为 25°。

仿真器启动时把云台初始 pitch 设为 `-25°`，让相机水平。也就是说：

```text
枪口实际仰角 = 云台 pitch + 25°
```

因此：

```text
Command.pitch = 目标所需枪口仰角 - 25°
```

**自检**：目标与云台同高时，`Command.pitch ≈ -25°`。如果你算出 0°，云台会高
25°，2.8 m 处高约 1.3 m，必脱靶。

### 3.3 枪口不在云台原点

`Target.position` 是相对**云台原点**的；子弹从**枪口**发射。两者有固定偏移。
`vehicle.glb` 的 `SHOT_DIRECTION` 相对 `GIMBAL` 的局部平移是（模型系）：

```text
(-0.00183, 0.11029, -0.01070) m
```

换到讲义的云台系（x 前、y 左、z 上）约为：

```text
(0.0107, 0.0018, 0.1103) m
```

即：**前 1.07 cm、左 0.18 cm、上 11.03 cm**。

这就是“目标相对云台、子弹从枪口”的接缝。先用世界系常量近似（例如从目标里减掉
`(0.011, 0, 0.110)`），跑通静止靶；如果想把误差再压低，再用求解出的 yaw/pitch
把枪口偏移旋转到世界系，迭代一次。

> 不要用“靶心在画面正中心”当唯一验收：相机光轴和枪口线平行但**不重合**，
> 相机大约在枪口线上方 5~6 cm。真正验收看计分板的命中。

### 3.4 图像年龄

`timestamp` 是图像时刻。主循环调用 `lesson05` 时已经过了检测 + PnP + 跟踪，
所以目标位置对应的是“过去”的一帧。用同一个 `Clock` 算：

```text
age = Clock::now() - timestamp
```

提前量时间 = `age + t_flight`。不要用 `rclcpp::Time` / 系统时间，二者的时钟基准不同。

### 3.5 云台限制

```text
gimbal_pitch_limit = 0.785 rad  (±45°)
gimbal_rotation_speed = 2.5 rad/s
```

`pitch` 超出 ±45° 时要认为“没有安全解”，返回 `control=false`，不要硬发一个
会被仿真器裁剪的角度。

---

## 4. 数据流：六个盒子

```text
Target.position / velocity（世界系，相对云台原点）
        │
        ▼
① 时间预测：p_aim = p + v_target * (age + t_flight)
        │
        ▼
② 枪口修正：p_muzzle = p_aim - muzzle_offset_world
        │
        ▼
③ yaw = atan2(p_muzzle.y, p_muzzle.x)
        │
        ▼
④ 弹道解算：求枪口仰角 φ 和飞行时间 t_flight
        │
        ▼
⑤ 安装角修正：Command.pitch = φ - 25°
        │
        ▼
⑥ 门控：检查有限、可达、pitch 限幅；成功才 control=true
```

① 和 ④ 互相依赖（飞行时间影响提前量，提前量影响弹道），所以需要**迭代 2~3 次**。
迭代收敛很快；不要一次都不迭代，也不要迭代到发散。

---

## 5. 分阶段路线

### 阶段 0：环境与基线自检（30–60 分钟）

**目标**：确认仿真器、主程序、TF 真值都在工作，并且知道当前第五讲是空实现。

**任务**：

1. `./scripts/build_training.sh` 通过；
2. 终端 1 `./scripts/run_simulator.sh`，终端 2 `./scripts/run_training.sh`；
3. 终端 3 用 `scripts/show_ground_truth.py` 看静止靶 `p_world_gt`；
4. 确认 `allow_fire: false`；
5. 跑一次空实现，确认 `Command{}` 不会让程序崩溃，云台不动。

**检查点**：能说出 `p_world_gt` 约 `(2.78, 0.00, -0.07) m`，并解释为什么 x 不是 3.0。

---

### 阶段 1：只做几何对准（1–2 小时）

**目标**：先不算弹道、不算提前量，只让枪口线指向目标。

**任务**：

1. 用 `atan2(target.position.y, target.position.x)` 求 yaw；
2. 用 `atan2(target.position.z, hypot(x, y))` 求**视线仰角**；
3. `Command.pitch = 视线仰角 - 25°`；
4. `shoot=false`，`allow_fire=false`；
5. 每 30 帧打印 `p`、`d`、`age`、`yaw`、`pitch`（或者用 `main.cpp` 已有的占位）。

**验证（静止靶）**：

- 云台应该转向靶车，靶车大致在画面中间（允许相机/枪口视差带来的少量偏移）；
- 目标与云台近似同高时，`pitch ≈ -25°`；
- yaw 的符号：平移靶往左（+y）时，yaw 应该增大（左转为正）。

**常见错误**：

- 忘了 `-25°`：云台高 25°，立刻能看出来；
- 把 `pitch` 当成“视线角”直接发给 IO：同样高 25°；
- 把 y 的符号弄反：云台往反方向转；
- 用 `atan2(z, x)` 而不是 `atan2(z, hypot(x,y))`：侧向目标会算错。

**检查点**：能解释“为什么 `Command.pitch` 不是目标视线角”，并能用启动时的
`VisionRecvData.pitch=+25°` 验证符号。

---

### 阶段 2：重力补偿，静止靶命中（2–3 小时）

**目标**：把枪口仰角从“视线角”修正成“抛物线解”，让静止靶稳定命中。

**任务**：

1. 把目标从“相对云台原点”换到“相对枪口”（阶段 3.3 的偏移）；
2. 解真空抛物线：给定水平距离 `d`、高差 `z`、弹速 `v`、重力 `g`，求仰角 `φ`；
3. `Command.pitch = φ - 25°`；
4. `shoot=true`，把 `allow_fire` 改成 `true`，用 `F7` 开始，打 10 s；
5. `F9` 导出 `training_scores.json`，记录命中率。

**验证**：

- 2.8 m、25 m/s：`t_flight ≈ 0.11 s`，重力下坠 `≈ 6 cm`；
- 静止靶命中率应明显高于“只做阶段 1”；
- 如果总是偏高约 10 cm，检查枪口偏移是否漏了；
- 如果总是偏低约 5~6 cm，检查重力项是否漏了；
- 注意：命中模块比 PnP 用的灯条矩形大（约 135×125 mm），
  纵向容差约 ±7 cm，所以“差几厘米”未必立刻脱靶；不要用“还能中”来证明公式对，
  要用弹着点和命中率说话；
- 如果左右偏，回到阶段 1 检查 yaw。

**常见错误**：

- 只加 `0.5*g*t²` 但 `t` 用错（用了 `d/v` 以外的量）；
- 仰角公式开根号前不检查判别式，目标不可达时 `sqrt` 负数；
- 用了 `asin` 但参数超出 `[-1,1]`；
- 把 mm 当 m；
- 把 `pitch` 的安装角加反（应该是减 25°）。

**检查点**：能手算 2.8 m、25 m/s 的飞行时间和下坠，并解释为什么这个下坠
（6 cm）和装甲板高度（6 cm）同量级，所以不能忽略。

---

### 阶段 3：提前量，平移靶命中（2–3 小时）

**目标**：目标移动时，把瞄准点提前到“子弹到达时目标所在的位置”。

**任务**：

1. 用 `age = Clock::now() - timestamp` 算图像年龄；
2. 先估一个 `t_flight`（例如 `距离 / bullet_speed`）；
3. `p_aim = p + v_target * (age + t_flight)`；
4. 用 `p_aim` 解弹道，得到新的 `t_flight`；
5. 重复 3、4 两到三次；
6. 用最终 `p_aim` 算 yaw/pitch。

**验证（平移靶）**：

- 平移靶振幅 0.5 m、周期 4 s，峰值速度 `v_max = A*2π/T ≈ 0.785 m/s`；
- `t_total ≈ 0.11~0.13 s` 时，提前量约 `0.09~0.10 m`；
- 命中模块宽约 0.135 m、弹丸半径 0.0085 m，横向容差约 ±0.076 m；
  所以不提前会在速度峰值附近脱靶；
- 加上提前量后，命中率应明显回升。

**常见错误**：

- 只提前 `t_flight`，忘了图像年龄；
- 在云台系/相机系做提前量（必须在世界系做）；
- 用位置预测但用错速度方向；
- 迭代时把 `p_aim` 又加了一次 `v*t`（重复累加）；
- 目标切换/丢失时继续用旧速度。

**检查点**：能画出“图像时刻 → 开火时刻 → 命中时刻”的时间轴，并说出每一段
对应哪一项延迟。

---

### 阶段 4：门控、鲁棒性与验收（2–3 小时）

**目标**：让失败往安全方向传播，并完成静止/平移两个场景的记录。

**任务**：

1. 输入检查：`bullet_speed` 有限且为正；`position/velocity` 全部有限；
2. 距离检查：太近（< 0.3 m）、太远（> 15 m）返回 `control=false`；
3. 可达性检查：弹道判别式 < 0 返回 `control=false`；
4. 角度检查：`Command.pitch` 超出 ±45° 返回 `control=false`；
5. 任何失败都返回 `Command{}`，不要保留上一帧角度；
6. 记录静止靶、平移靶各一轮 `training_scores.json`。

**验证**：

- 把目标移出画面 / 用手挡住：`control=false`，云台停住，不发射；
- `allow_fire=false` 时即使 `shoot=true` 也只发 `CONVERGING`；
- 角度非有限时 IO 发 `LOST_TARGET`；
- 静止靶、平移靶都能稳定命中。

**检查点**：能说出门控链的每一层，以及为什么“没有解”比“给一个错角度”安全。

---

## 6. 弹道公式（自己推一遍，再对照）

### 6.1 yaw

```text
yaw = atan2(y, x)
```

世界系 x 向前、y 向左，所以 y > 0（左）时 yaw > 0。IO 会把 yaw 归一化到
`[-π, π]`，你不需要自己加 `2π`。

### 6.2 无提前量的抛物线

设枪口到目标的水平距离为 `d`，高差为 `z`，枪口仰角为 `φ`，飞行时间为 `t`：

```text
d = v * cos(φ) * t
z = v * sin(φ) * t - 0.5 * g * t²
```

消去 `t`，得到关于 `T = tan(φ)` 的二次方程。低伸弹道的解是：

```text
tan(φ) = (v² - sqrt(v⁴ - g*(g*d² + 2*z*v²))) / (g*d)
```

判别式：

```text
disc = v⁴ - g*(g*d² + 2*z*v²)
```

`disc < 0` 表示这个弹速够不到；必须返回无解。
取减号是低伸解（直接瞄准），取加号是高抛解（本课程不用）。

也可以不用闭式公式，用迭代：

```text
t = sqrt(d² + z²) / v
重复 3 次:
    φ = atan2(z + 0.5*g*t², d)
    t = d / (v*cos(φ))
```

两种方法结果应一致；用另一种做交叉验证。

### 6.3 提前量

```text
age = Clock::now() - timestamp
t_total = age + t_flight
p_aim = p_target + v_target * t_total
```

`p_aim` 是“子弹到达时目标会到的位置”。因为 `t_flight` 又依赖 `p_aim`，
所以：

```text
t_flight = |p_aim| / v        // 初始猜测
重复 2~3 次:
    用 p_aim 解弹道，得到新的 t_flight
    p_aim = p_target + v_target * (age + t_flight)
```

平移靶的加速度约 `1.2 m/s²`，在 0.1 s 内用匀速近似带来的位置误差约 1 cm，
可以接受；不需要在第五讲加加速度状态。

### 6.4 枪口修正

先把 `p_target`（相对云台原点）换成相对枪口：

```text
p_muzzle ≈ p_target - (0.011, 0, 0.110)   // 世界系近似
```

如果要做精确版：用最终求出的 yaw/pitch 构造云台到世界的旋转，把云台系枪口偏移
`(0.0107, 0.0018, 0.1103)` 旋转到世界系，再迭代一次。先做近似版，命中稳定后
再决定要不要精确版。

### 6.5 门控

```text
if (!finite(bullet_speed) || bullet_speed <= 0) return Command{};
if (!target.position.allFinite() || !target.velocity.allFinite()) return Command{};
d = hypot(position.x, position.y);
if (d < 0.3 || d > 15.0) return Command{};
if (disc < 0) return Command{};
φ = ...;
cmd.pitch = φ - 25°;
if (!finite(cmd.yaw) || !finite(cmd.pitch)) return Command{};
if (|cmd.pitch| > 45°) return Command{};
cmd.control = true;
cmd.shoot = true;   // 或加自己的收敛门控
```

---

## 7. 关键数字

| 量 | 值 | 用途 |
|---|---|---|
| 弹速 | 25 m/s | 输入参数，别写死 |
| 重力 | 9.81 m/s² | 世界系 `-z` |
| 静止靶距离 | ≈ 2.78 m | 飞行 `≈ 0.11 s`，下坠 `≈ 6 cm` |
| PnP 灯条矩形 | 0.140 × 0.060 m | 第三/四讲解位姿用的外侧灯条长边 |
| 命中模块 | 约 0.135 × 0.125 m | 计分用的装甲模块网格，比灯条矩形大 |
| 横向/纵向容差 | 约 ±7.6 cm / ±7.1 cm | 模块半宽/半高 + 弹丸半径 0.85 cm |
| 弹丸直径 | 0.017 m | 命中判定含半径 |
| 相机/枪口安装仰角 | 25° | `Command.pitch = 枪口仰角 - 25°` |
| 枪口偏移 | 前 1.07 cm、上 11.03 cm | `Target` 相对云台，子弹从枪口 |
| 平移靶 | A=0.5 m, T=4 s | `v_max ≈ 0.785 m/s`，提前量约 9~10 cm |
| 云台 pitch 限幅 | ±45° | 超出返回无解 |
| 云台最大角速度 | 2.5 rad/s | 大角度切换时先别急着开火 |

---

## 8. 常见错误清单

1. 把 `Command.pitch` 当视线角，忘了 25° 安装角；
2. 把 25° 加反（应该是 `φ - 25°`）；
3. 忘了枪口比云台原点高约 11 cm；
4. 重力项 `0.5*g*t²` 漏了；
5. 用 `d / v` 当飞行时间，但 `d` 用错（用了斜距/用了云台距离）；
6. 判别式为负还开根号；
7. 提前量只加 `t_flight`，忘了图像年龄；
8. 提前量在云台系/相机系做；
9. 使用错误的时钟算 `age`；
10. 目标丢失/参数非法时还返回 `control=true`；
11. 没有检查 `pitch` 限幅，仿真器裁剪后仍以为在瞄准；
12. 把“靶心在画面正中”当唯一验收，忽略相机/枪口视差。

---

## 9. 验收清单

- [ ] `./scripts/build_training.sh` 无警告；
- [ ] 静止靶：云台锁定，`F7` 开始后能持续命中；
- [ ] 静止靶：`allow_fire=false` 时只跟不射；
- [ ] 平移靶：`F6` 切换后仍能命中；
- [ ] 目标丢失：`control=false`，云台不追旧目标；
- [ ] `bullet_speed` 非法 / 目标不可达：`control=false`；
- [ ] `pitch` 超出 ±45°：`control=false`；
- [ ] `training_scores.json` 记录静止/平移两轮；
- [ ] 能在纸上推导低伸弹道公式，并解释 6 cm 下坠和 9 cm 提前量；
- [ ] 能解释 25° 安装角和 11 cm 枪口偏移分别来自哪里。

---

## 10. 实验记录模板

新建 `docs/lesson05_lab_notes.md`，每轮记录：

```text
日期：
阶段：
改了什么：
输入：p=(...), v=(...), bullet_speed=..., age=... ms
输出：yaw=...°, pitch=...°, control=..., shoot=...
真值/命中：p_world_gt=(...), hit=..., accuracy=...
结论：
下一个问题：
```

先记录阶段 1 的“对准”数字，再记录阶段 2/3 的命中率。不要只记“感觉能打中”。
