# 第一到第五讲准确率提升：高校开源调研与改进路线

> 日期：2026-11-28
> 定位：这是后续所有开源调研的**主文档**。第五讲强队开源自瞄的代码级拆解仍放在
> [`lesson05_auto_aim_open_source_analysis.md`](lesson05_auto_aim_open_source_analysis.md)，
> 本文件覆盖第一到第五讲：检测、PnP、跟踪、预测、弹道、云台与开火。
>
> 使用方式：每次修改先在本文件"当前状态"和"改进优先级"里找到对应条目，
> 改完按第 5 节的实验规范记录数据，不要凭一轮结果下结论。

---

## 1. 当前状态与实测诊断

### 1.1 成绩

| 场景 | 最近成绩 | 备注 |
|---|---|---|
| 静止靶 | **99.12%**（113/114）；短轮 100% | CA 跟踪 + 静止命令死区后 |
| 平移靶 | **88.15%**（119/135，最终）；历史 78.26%（90/115）、70.18%（153/218） | 最终版：马氏门控 + extra lead 0.07 s |
| 旋转靶 | **28.70%**（33/115） | 单装甲板模型，整车模型未做 |

### 1.2 静止靶的小抖动已经定位并压住

在静止靶上采 10 秒 `/vision_send_data`（视觉发出的云台角）：

```text
修改前 send yaw:   std=0.0247°  maxstep=0.071°  6 次 >0.05°
修改后 send yaw:   std=0.0106°  maxstep=0.0215°  0 次 >0.05°
修改后 send pitch: std=0.0067°  maxstep=0.0277°  0 次 >0.05°
```

仿真器云台命令死区是 **0.05°**。修改后在视觉侧加了一个"目标确实静止时保持上一帧命令"的死区
（`v < 0.05 m/s && |a| < 0.3 m/s²`，yaw 0.10°、pitch 0.08°），静止画面基本不抖了。
这属于**控制/输出层**的滤波，不是跟踪器本身变准。

### 1.3 平移靶为什么低：不是位置跳变，是速度/加速度估计在乱飞

对最近一轮平移靶日志（166 条有速度的打印）统计：

```text
真实平移靶: v_max = 0.785 m/s，a_max = Aω² = 1.23 m/s²
滤波器输出: v_max = 1.315 m/s，a_max = 6.829 m/s²
38/166 条打印的 a 与理论值 -ω²y 差 > 2 m/s²
p_aim.y - p_muzzle.y 最大到 -0.235 / +0.222 m（真实提前量最大约 0.11 m）
```

典型坏帧：

```text
p_muzzle.y = +0.047, v = 1.292, a = 2.774
真实值应约: v ≈ 0.785, a ≈ -0.12（方向还相反）
→ p_aim.y 向 -0.188 飞，和真实提前量差 20+ cm
```

同一批日志里：

- `p_world.x` 很稳定（约 2.76~2.79 m），没有 20 cm 的装甲板切换；
- 重投影误差只有 0.06~1.6 px；
- 所以不是"检测到别的装甲板"，而是**9 维 CA 滤波器的加速度状态在跟随毫米级位置噪声**。

再按弹着点相位分桶（trace 中 `target=1` 的 552 发影响）：

| 命中位置 | Armor 命中 | Body 脱靶 |
|---|---:|---:|
| 靠近中心 `|z|<0.15`（速度最大） | 50 | 71 |
| 中间 `0.15~0.35` | 74 | 136 |
| 两端 `|z|>0.35`（速度小） | 145 | 76 |

**脱靶集中在高速段**，和"速度峰值之前预测乱飞"一致。当前 CA 的 `q=0.5`、`R=5 mm`
对这组 PnP 噪声来说太激进：位置噪声被微分成速度/加速度，`0.5*a*T²` 又把它放大。

### 1.4 结论

- 静止靶：精度已经够，剩余是视觉命令层的小抖动，已用死区处理；
- 平移靶：**跟踪器的运动状态估计**是主要瓶颈，不是弹道、不是 yaw 偏置；
- 旋转靶：单装甲板模型不适合，需要整车模型；
- 下一步优先做**数据关联门控 + 滤波模型/参数**，而不是继续在第五讲加补丁。

### 1.5 P0 实测补充：Body 脱靶是横向的

P0（马氏门控 + q=0.2/R=8 mm）跑完后，`target=1` 的弹着点：

```text
Armor 命中  local y: mean=-0.0902, std=0.0030（竖直非常紧）
Body  脱靶  local y: mean=-0.0931, std=0.0031（竖直同样紧）
Body  脱靶  local x: std=0.1324，全部 |x| > 0.05 m
```

竖直误差只有 **3 mm**，Body 脱靶全部落在横向：弹丸从装甲板左右两侧擦过，打到车体。
这说明俯仰/弹道已经基本正确，剩下的是**高速度段的横向提前量不足**——与
仿真器约 6~7 Hz 的命令/发弹更新周期一致（平均等待约 0.07~0.08 s）。
下一步先补 `kExtraLeadTime=0.07 s`，再按弹着点方向决定加减；不要同时改门控。

---

## 2. 按讲拆解与开源参考

### 2.1 第二讲：IO、时间戳与延迟

**开源做法**

- [pcpengchang/vision-code](https://github.com/pcpengchang/vision-code) 给出完整延迟预算：

| 环节 | 典型耗时 |
|---|---:|
| 相机曝光 | 3–8 ms |
| 装甲板检测 | 传统 1–3 ms；网络 5–20 ms |
| PnP | ≈1 ms |
| 串口收发 | 3–15 ms |
| CAN → 电机 | ≈2 ms |
| 电机响应 | ≈100 ms |
| 发射机构死区 | ≈100 ms |
| 弹丸飞行 | 300–700 ms（最大项） |

  端到端可达 0.5–0.7 s；弹丸飞行至少占 2/3。
- [国防科大 RM2022](https://bbs.robomaster.com/article/8998)：相机触发 + 时间戳，
  视觉和电控**共同**用"系统延迟 + 飞行时间"做预测；云台角速度与目标角速度匹配。
- [HUST 2024](https://github.com/HUSTLYRM/HUST_HeroAim_2024)：实测平均发弹延迟 **165 ms**，
  延迟击打方案把弹速、发弹时间和装甲旋转一起算。
- 图像时间戳与 IMU 插值：视觉 100–200 Hz，IMU 500–1000 Hz，按图像时间戳找最近四元数。

**本仓库对应**

- `IoContext::read()` 已经用 ROS 消息年龄把 `steady_clock` 对齐到图像时刻；
- 第五讲 `age = Clock::now() - timestamp` 用的是同一个时钟，方向正确；
- 但**仿真器软件渲染下 Update 约 7 Hz**，控制/发弹延迟没有显式测量；
  `kExtraLeadTime` 目前为 0，需要按数据调，不要一次给 0.07（试过，过冲）。

**可做的事**

1. 记录每帧 `age`、命令发布时间、仿真器接收时间、开火时间，先量出真实延迟；
2. 把延迟分成"目标运动预测"和"开火门控"两部分，不要把所有延迟都塞进提前量；
3. 丢帧/LED 闪烁处理：命中闪灯会短暂丢检，参考 pcpengchang 的 8 帧阈值。

### 2.2 第三讲：检测与角点

**开源做法**

- [FaterYU/rm_auto_aim](https://github.com/FaterYU/rm_auto_aim)：灯条从旋转外接矩形改为
  **最小二乘直线拟合**，并输出角点信息；专门处理灯条边缘被装甲结构遮挡的问题。
- [VSAG_AUTO_AIM_PRACTICE_27RM](https://git.simba-robotics.com/mzxwww/VSAG_AUTO_AIM_PRACTICE_27RM)：
  HSV 分割 → 灯条 → **PCA 角点精修** → 配对；实测小装甲宽 **131.56 mm**，
  大装甲约 230 mm，高约 55–56 mm；PnP 用 `solvePnPGeneric(IPPE)` 取全部解，
  剔除非有限、`z<=0`、重投影超差（默认 8 px），再选重投影最小解。
- [simple_aim](https://gitcode.com/seu-cx-solaris/simple_aim)：教学项目，
  小装甲 `0.135 × 0.056 m`，大装甲 `0.230 × 0.056 m`。
- [SJTU-RM-CV-2019](https://bbs.robomaster.com/article/6367)：多个二值化阈值同时处理，
  再去重灯条，专门对付反光和阈值难选。
- [HUST 2023](https://github.com/HUSTLYRM/HUST_HeroAim_2023)：NanoDet 四点网络；
  前哨站先用 ROI 提升识别；[HUST 2024](https://github.com/HUSTLYRM/HUST_HeroAim_2024)
  用队列 + 均值滤波压 PnP 抖动。
- [浙师大 RM2025](https://bbs.robomaster.com/article/760845)：两侧灯条 ROI +
  **双装甲反向延伸拟合**估计车体尺寸。
- [T-DT 2024 雷达](https://github.com/T-DT-Algorithm-2024/T-DT-2024-Radar)：YOLO + ResNet
  分类；不是自瞄，但检测/分类链路完整。

**本仓库对应**

- `lesson03` 用 `minAreaRect` 取外侧长边；PnP 尺寸 140×60 mm 来自仿真器实测标定。
- 已加：颜色过滤、宽高比/面积/亮度一致性、画面下半部过滤（去掉右上塔）。
- PnP 当前只取 `solvePnP(IPPE)` 一个解，没有多解/重投影择优；角点没有亚像素修正。

**可做的事（按收益）**

1. **角点精修**：灯条轮廓 PCA/最小二乘拟合，取外侧长边端点；能直接降低 PnP 位置噪声，
   对速度/加速度估计是源头改善；
2. **PnP 多解择优**：`solvePnPGeneric` + 重投影阈值；拒绝退化解；
3. **尺寸/标定核对**：确认 140×60 是"灯条外缘"还是"灯条中心距"；
   开源普遍是 131.5×55 mm 量级，差几毫米会变成厘米级距离误差；
4. **双装甲拟合**：同时看到两块板时估计车体尺寸/朝向，为整车模型做准备。

### 2.3 第四讲：PnP、数据关联与滤波

#### PnP

- 共面点用 `SOLVEPNP_IPPE`；取全部候选解，剔除非有限、`z<=0`、重投影超差，
  选重投影最小；IPPE 退化时回退 `ITERATIVE`（VSAG、rm_auto_aim 都这么做）。
- 角点顺序必须和 3D 模型点顺序严格一致；否则 PnP 会给出明显错误的姿态。
- 距离误差：HUST 2024 README 记录 PnP 距离误差最大 20%、平均约 10%；
  这也是为什么很多队伍最终用整车模型/多观测融合，而不是单帧 PnP。

#### 数据关联（最值得先抄的一篇）

[河北科技大学学报：基于统一卡尔曼滤波与概率数据关联的实时目标跟踪系统](https://keji.hebust.edu.cn/hbgykj/article/abstract/QK20260521001)
在 3200 帧、4 装甲板数据上比较：

| 关联方式 | ID 正确率 | 误关联率 | 耗时 |
|---|---:|---:|---:|
| RMVision 最近邻 | 89.70% | 7.2% | 15 μs |
| **马氏距离硬门控** | **99.65%** | **0.3%** | 18 μs |
| JPDA | 83.99% | 0.8% | — |
| JPDA + Viterbi | 98.50% | 1.4% | 41 μs |

结论：**马氏距离硬门控性价比最高**；JPDA 在强机动/关联模糊时才有明显收益
（InEKF+JPDA 强机动 RMSE 0.630 m vs 硬匹配 1.366 m），陀螺类场景硬匹配已足够。

本仓库 `choose_observation` 现在是"欧氏距离最近 + 固定 0.15 m 门限"，
没有用滤波器的协方差，也没有创新协方差门控；这正是坏观测能把速度/加速度带飞的原因之一。

#### 运动模型

| 模型 | 状态 | 适用 | 开源参考 |
|---|---|---|---|
| CV 匀速 | `[p,v]` | 平移、简单场景 | rm_vision 原版 |
| CA 匀加速 | `[p,v,a]` | 有加速度的目标 | FaterYU 改造版 |
| Singer | `[p,v,a]`，a 带阻尼 | 机动/升降速 | tup-vision-2023 |
| IMM | CV/CA/Singer 混合 | 模式切换 | tup（预留未启用） |
| 整车 EKF | 车心 + yaw + ω + 半径 | 旋转/换板 | tup、WUST、同济 |
| 13 维 ESKF | 车心/速度/SO(3)/ω/半径/高度差 | 高精度多观测 | [WUST awakening](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) |

- [tup / armor_processor](https://index.rosdabbler.com/p/armor_processor/)：
  预测器 4 状态（Tracking/Predicting/Losting/Lost）；Singer + 整车模型
  `[x_c,y_c,z_c,r,θ,ω]`；总延迟 = 发弹 + 飞行 + 串口 + 云台响应；换板只重置 θ。
- [FaterYU/rm_auto_aim](https://github.com/FaterYU/rm_auto_aim)：匀速改匀加速；
  过程噪声里加"平移-旋转负相关"；多目标切换；预测效果评价器。
- [同济 sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)：整车 EKF +
  轨迹规划器；`yaw_shoot(t)=yaw_target(t+t_fly)`；开火门控半装甲板。
- [国防科大](https://bbs.robomaster.com/article/8998)：Current Statistical 模型 +
  视觉/电控联合预测。
- ICRA2018 IHiter 技术报告：强跟踪滤波器 + Singer 模型（[PDF](https://shawlyu.github.io/images/ICRA18/IHiter-tech.pdf)）。

**本仓库对应**

- 已从 CV 6 维改成 CA 9 维，加了 `Target.acceleration`，第五讲用 `p+vT+0.5aT²`；
- 静止靶稳定、命中 99.1%，说明加速度项在静止时没坏事；
- 平移靶 v/a 噪声大，说明 **CA 的 q/R 和关联门控需要重做**，不是模型方向错。
- 当前 `kProcessJerkVariance=0.5`、`kMeasurementVariance=(5 mm)²`、
  `kAssociationGate=0.15 m`（欧氏）、无马氏门控。

**可做的事（P0）**

1. `choose_observation` / `kalman_update` 前加**马氏距离/创新协方差门控**：
   `d² = innovation^T (H P H^T + R)^{-1} innovation`，3 自由度取 99% 卡方门限（约 11.34）；
   先做硬门控，不需要上 JPDA；
2. 重新调 CA：把 `q` 降低、`R` 增大，或换 Singer（加速度阻尼）；
   目标是让平移靶估计满足 `|v| ≤ 0.9 m/s`、`|a| ≤ 2 m/s²`（真实 0.785 / 1.23）；
3. 记录创新 `d²` 和 v/a 到日志，确认坏帧是被关联门控挡掉，还是滤波器自己振荡；
4. 如果 CA 仍然太敏感，退回 CV + `R=5 mm` + 马氏门控，先用稳定版本把平移靶做上 90%。

### 2.4 第五讲：预测、弹道、开火与云台

**开源做法**

- 同济：轨迹视角 `yaw_shoot(t)=yaw_target(t+t_fly)`；云台轨迹规划（TinyMPC <1 ms）；
  换板前提前减速；开火误差 < 半装甲板；赛场最高 39.6%，常规 ≥30%。
- HUST 2024：延迟击打；哨兵 3 m 100%、5 m 92.3%、7 m 81.5%、9 m <50%；赛场 91%。
- [pcpengchang](https://github.com/pcpengchang/vision-code)：三类弹道模型
  （拟合/抛物线/迭代），迭代到竖直误差 <1 cm；17 mm、15 m/s；命中闪灯 8 帧丢帧处理。
- [SolveTrajectory](https://github.com/CodeAlanqian/SolveTrajectory)：重力 + 水平空气阻力，
  迭代 10–20 次；3.2 g、16.8 mm、C=0.47。
- 本仿真器：`aerodynamics.enabled=false`，**真空抛物线是精确解**，不要照搬阻力模型。

**本仓库对应**

- 第五讲已有枪口偏移、重力迭代、CA 提前量、阶段四门控、静止死区；
- 平移靶剩余问题主要在第四讲运动状态，不在第五讲公式；
- 目前没有按预测误差做开火门控（只有连续 3 帧 + 速度/加速度上限）。

**可做的事**

1. 第四讲稳定后，再加**开火门控**：预测射击角与当前云台角误差 < 半装甲板才射；
2. 用 `/vision_send_data` 时间序列测控制延迟，再决定 `kExtraLeadTime`（不要拍脑袋）；
3. 旋转靶：必须整车模型，单板 CA 不适用。

### 2.5 第二/五讲接缝：命令死区与云台控制

- 仿真器 `gimbal_command_deadband_deg=0.05`；
- 视觉侧静止死区（已加）把命令步长压到 0.02° 以内；
- 真实机器人可参考 rm-controls 的云台控制器/`BulletSolver`：
  [DeepWiki](https://deepwiki.com/rm-controls/rm_controllers/2-gimbal-controllers)。

---

## 3. 开源项目对照表

### 3.1 优先参考：比赛名次靠前的队伍

> 名次靠前的队伍通常只开源旧赛季或部分模块。**优先学架构、状态量、门控和调试方法，
> 不要盲目抄参数**；他们的参数对应的是自己的相机、弹速、云台和场地。

优先精读顺序：

1. **东北大学 T-DT**：多次全国/世界冠军。自瞄没有完整开源，但
   [T-DT 2024 雷达](https://github.com/T-DT-Algorithm-2024/T-DT-2024-Radar) 的检测/分类/
   跟踪架构、相机方案和工程组织值得先看；
2. **上海交通大学 交龙**：顶级强队。
   [SJTU-RM-CV-2019](https://bbs.robomaster.com/article/6367) 是传统视觉时代的经典实现，
   适合学检测鲁棒性和工程结构；
3. **华中科技大学 狼牙**：顶级强队。
   [HUST_HeroAim_2024](https://github.com/HUSTLYRM/HUST_HeroAim_2024) 的队列估计、
   发弹延迟实测（165 ms）、哨兵命中率数据非常实用；
4. **同济大学 SuperPower**：顶级强队。
   [sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) 的整车 EKF、
   轨迹规划、半装甲板开火门控，是"高名次 + 完整开源"里最值得读的一份；
5. **华南理工大学 华南虎**：顶级强队。[RMVL](https://cv-rmvl.github.io/docs/1.1.1/d1/dfb/intro.html)
   的 `detector → compensator → predictor → decider` 分层适合学工程结构；
6. **深圳大学 RobotPilots**：强队。
   [HERO 反陀螺](https://git.envs.net/mind-dance/HERO/raw/branch/main/README.md)
   的跳变沿区间法，是单板时代处理小陀螺的经典思路；
7. **国防科技大学**：强队。[NUDT RM2022](https://bbs.robomaster.com/article/8998)
   的相机触发/时间戳/视觉-电控联合预测值得学；
8. **哈尔滨工程大学**：论文给出了 4 m、15 m/s 下匀速靶 95.37%、机动靶 68.27% 的量化数据，
   适合用来校准预期（[论文页](https://bzxb.cqut.edu.cn/paperinfo.aspx?paperid=10633)）。

补充：**武汉科技大学 awakening / 沈阳航空航天 TUP** 不是传统意义上的"名次最靠前"，
但它们的整车 EKF/Singer/多观测文档写得最细，作为实现参考的性价比很高；
**河北科技大学学报的马氏门控对比**虽然不是队伍代码，但给出了 99.65% vs 89.70% 的定量结论。

### 3.2 项目对照表

| 项目 | 学校/队伍 | 最值得借鉴 | 链接 |
|---|---|---|---|
| sp_vision_25 | 同济 SuperPower | 整车 EKF、轨迹规划、半装甲板开火门控 | [GitHub](https://github.com/TongjiSuperPower/sp_vision_25) |
| sp25-nuc | 同济 25 赛季整理 | 轨迹视角推导、延迟分组、MPC | [GitHub](https://github.com/Jit-CR/sp25-nuc) |
| rm_auto_aim | rm_vision 系 | 灯条最小二乘、CA、多目标、预测评价器 | [GitHub](https://github.com/FaterYU/rm_auto_aim) |
| awakening | 武汉科技大学 | 13 维 ESKF 整车、多观测、马氏门控 | [GitHub](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) |
| armor_processor | 沈阳航空航天 TUP | Singer + 整车 EKF + 4 状态预测器 | [ROS index](https://index.rosdabbler.com/p/armor_processor/) |
| HUST_HeroAim_2024 | 华中科技大学 狼牙 | 队列估计、阻力+Newton、165 ms 发弹延迟 | [GitHub](https://github.com/HUSTLYRM/HUST_HeroAim_2024) |
| HUST_HeroAim_2023 | 华中科技大学 狼牙 | NanoDet 四点网络、前哨站延迟击打 | [GitHub](https://github.com/HUSTLYRM/HUST_HeroAim_2023) |
| AutoAim_HUST | 华中科技大学 狼牙 2022 | 反陀螺、强跟踪、SVM | [GitHub](https://github.com/XianMengxi/AutoAim_HUST) |
| RMVL | 华南理工大学 | detector→compensator→predictor→decider；GravityCompensator | [文档](https://cv-rmvl.github.io/docs/1.1.1/d1/dfb/intro.html) |
| SJTU-RM-CV-2019 | 上海交通大学 | 多阈值二值化、灯条去重 | [BBS](https://bbs.robomaster.com/article/6367) |
| SHtech_auto_aim | 上海科技大学 | 检测→角点→预测→规划流水线；换板禁射 | [GitHub](https://github.com/Astra-Whale/SHtech_auto_aim) |
| HERO | 深圳大学 RobotPilots | 反陀螺跳变沿区间法 | [README](https://git.envs.net/mind-dance/HERO/raw/branch/main/README.md) |
| 国防科大 RM2022 | 国防科技大学 | 相机触发/时间戳、视觉-电控联合预测 | [BBS](https://bbs.robomaster.com/article/8998) |
| pcpengchang/vision-code | 社区 | 延迟预算表、反陀螺、丢帧 8 帧 | [GitHub](https://github.com/pcpengchang/vision-code) |
| VSAG 27RM | 社区 | PCA 角点精修、IPPE 多解择优、131.56 mm 实测 | [Git](https://git.simba-robotics.com/mzxwww/VSAG_AUTO_AIM_PRACTICE_27RM) |
| simple_aim | 东南大学教学项目 | 清晰的传统视觉/PnP 教学实现 | [GitCode](https://gitcode.com/seu-cx-solaris/simple_aim) |
| FYT2024_vision | 中南大学 FYT | rm_vision 扩展、ManualCompensator | [GitHub](https://github.com/HYL0924/FYT2024_vision) |
| 浙师大 RM2025 | 浙江师范大学 浙狮 | 双装甲反向拟合、双观测器、按转速选开火策略 | [BBS](https://bbs.robomaster.com/article/760845) |
| 仲恺 RM2026 | 仲恺农业工程学院 奇点 | 移植交龙算法、EKF Q/R 参考同济 | [BBS](https://bbs.robomaster.com/article/1938357) |

---

## 4. 改进优先级（按收益/成本）

### P0：先把平移靶的运动状态稳住（当前最痛）

> **2026-11-28 最终结果：** 马氏硬门控（`d² ≤ 11.34`）+ CA `q=0.2`、`R=(8 mm)²`
> + 第五讲速度/加速度门控 `1.2 / 3.0` + `kExtraLeadTime=0.07 s`
> → 静止靶 99~100%，平移靶 **88.15%（119/135）**。
>
> **反面记录（已回退）：** 曾试过"马氏门控拒绝时放大协方差、强行接受观测"的恢复分支，
> 实测平移靶掉到 **29%**，`pred_err` 到 0.188 m；滤波器被带飞。**不要重复这个改法。**
> 丢目标段需要单独统计"图像到达 / 检测数量 / 关联拒绝"，不能靠改协方差硬顶。
>
> **反面记录（已回退）：端点禁射（2026-11-28）。** 仿真平移靶是
> **4.0 s 正弦**（`A=0.5 m`，`v_max=0.785 m/s`，`a_max=1.23 m/s²`）。原意是在换向
> 端点只跟不射，实现却用 **2.5 s 滑窗的 min/max** 判断"靠近端点"——窗口比一个
> 完整周期（4 s）短，窗口极值不是真实端点：窗口起点/终点落在中间段时，中间位置
> 也会被当成"端点"。禁射那一轮 88 条打印中 40 条 `shoot=0`（45%）；离线复现同一
> 算法（2.5 s / 4 cm）禁射占 **51%**：真正落在端点 ±4 cm 的只有 **24.5%**，
> 另有 **26.5%** 是中间段误禁，端点漏禁仅 **0.5%**（稳态；`>0.2 s` 丢帧会清空
> 历史，复位后的第一段另计，实测见过端点 `y=-0.351, v=0.032` 却 `gate=0`）。
> 这一轮 F9 导出：**41 发 / 23 中 / 56.1%**（7.25 s；10 Hz 上限下触发占空比约
> 57%，与 45% 禁射吻合）；0.07 s 无门控基线最好一轮是 119/135 = **88.15%**。
> 41 发样本偏小，但方向与相位分桶一致。
> 更关键的是前提不成立：已有弹着点相位分桶里**两端低速段命中率最高**
> （Armor 145 / Body 76，约 66%），中心高速段 41%、中间段 35%；禁射删掉的
> 正是高命中段，而真正差的高速段仍在开火，所以命中率反而下降。
> 窗口改到 ≥1 个完整周期（4.5 s）后误禁可降到约 1%，但仍只是"少打"不是"打准"。
> 结论：**开火门控必须与真实运动相位对齐，并且要先证明被禁相位确实低命中；
> 更优先的是修高速段的横向提前量，不要用第五讲的开火补丁掩盖第四讲的状态滞后。**

1. **马氏距离硬门控**
   - 在 `lesson04` 的观测选择/更新前，用 `S = H P H^T + R` 算 `d²`；
   - 3 自由度，99% 卡方门限约 **11.34**；超门限直接丢弃；
   - 参考河北科技大学论文：马氏硬门控 ID 正确率 99.65%，远高于最近邻 89.70%；
   - 保留现有 0.15 m 欧氏粗门控即可，不必上 JPDA。
2. **CA 参数重调 / Singer**
   - 目标：平移靶 `|v| ≤ 0.9 m/s`、`|a| ≤ 2 m/s²`，`p_aim` 不超出目标运动范围；
   - 先试 `kProcessJerkVariance` 0.5 → 0.1，`kMeasurementVariance` 5 mm → 10~15 mm；
   - 如果仍然振荡，把加速度改成 Singer 阻尼（`a` 按 `exp(-dt/τ)` 衰减），
     或退回 CV + 马氏门控，先求稳定。
3. **加创新日志**
   - 打印 `d²`、`v`、`a`、`p_aim`；用 `TRAINING_HIT_LOG` 对齐弹着点；
   - 验收：平移靶 ≥90%，trace 中 Body/Environment 脱靶 <10%，v/a 不再超物理上限。

### P1：降低 PnP 位置噪声（源头）

4. **角点精修**：灯条 PCA/最小二乘拟合，取外侧长边端点；
   - 参考 rm_auto_aim、VSAG；预计 PnP 位置噪声下降，v/a 噪声随之下降；
5. **PnP 多解择优**：`solvePnPGeneric(IPPE)` + 重投影阈值（8 px 起步，按本项目实测调）；
6. **尺寸/标定核对**：确认 140×60 的口径；开源多为 131.5×55 mm 量级；
   差几毫米会变成厘米级距离误差；
7. 双装甲拟合（同时看到两块板时估计车体尺寸/朝向）。

### P2：旋转靶/整车模型

8. 状态：车心 `(x,y,z)` + 速度 + yaw + yaw 角速度 + 装甲半径；
9. 预测：`yaw_pred = yaw + ω*T`，再算装甲位置；换板只重置角度，不重置车心速度；
10. 参考 WUST 13 维 ESKF、tup 整车 EKF、同济轨迹规划；
11. 验收：旋转靶 ≥50%，换板时不出现 20 cm 的预测跳变。

### P3：延迟、开火与云台

12. 测出图像→命令→发弹的真实延迟，再决定 `kExtraLeadTime`；
13. 开火门控：预测误差 < 半装甲板；换板/丢帧禁射；
14. 云台前馈/加减速约束（真实机器人有意义，本仿真可先简化）。

---

## 5. 实验与验收规范

每次改动至少记录：

```text
日期/版本：
改了哪一讲/哪个文件：
静止靶：shots / hits / accuracy
平移靶：shots / hits / accuracy
trace：target1 impact 中 Armor / Body / Environment 数量
v/a 统计：max |v|, max |a|, 超过物理上限的帧数
p_aim 统计：lead 最大绝对值，是否超出目标运动范围
结论：
```

规则：

- 每次只改一个变量（比如先只加马氏门控，再调 q/R）；
- 每个场景跑 **2~3 轮**，不要用一轮 70% 或 78% 下结论；
- 静止靶命令步长必须 < 仿真器 0.05° 死区；
- 平移靶以 **90%+** 为目标，且 v/a 在物理范围内；
- 旋转靶在整车模型完成前不作为验收项。

---

## 6. 参考资料

### 检测 / 角点 / PnP

- [FaterYU/rm_auto_aim](https://github.com/FaterYU/rm_auto_aim)
- [VSAG_AUTO_AIM_PRACTICE_27RM](https://git.simba-robotics.com/mzxwww/VSAG_AUTO_AIM_PRACTICE_27RM)
- [simple_aim](https://gitcode.com/seu-cx-solaris/simple_aim)
- [SJTU-RM-CV-2019 开源公告](https://bbs.robomaster.com/article/6367)
- [HUST_HeroAim_2023](https://github.com/HUSTLYRM/HUST_HeroAim_2023)
- [浙师大 RM2025](https://bbs.robomaster.com/article/760845)
- [LabelRoboMaster 角点标注工具](https://github.com/zh002/LabelRoboMaster)

### 跟踪 / 数据关联 / 状态估计

- [WUST-RM/awakening 状态估计](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)
- [armor_processor / tup-vision-2023](https://index.rosdabbler.com/p/armor_processor/)
- [河北科技大学学报：统一卡尔曼 + 概率数据关联](https://keji.hebust.edu.cn/hbgykj/article/abstract/QK20260521001)
- [ICRA2018 IHiter 技术报告](https://shawlyu.github.io/images/ICRA18/IHiter-tech.pdf)
- [国防科大 RM2022 装甲板跟踪击打](https://bbs.robomaster.com/article/8998)

### 预测 / 弹道 / 控制

- [同济 sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)
- [Jit-CR/sp25-nuc](https://github.com/Jit-CR/sp25-nuc)
- [HUST_HeroAim_2024](https://github.com/HUSTLYRM/HUST_HeroAim_2024)
- [pcpengchang/vision-code](https://github.com/pcpengchang/vision-code)
- [CodeAlanqian/SolveTrajectory](https://github.com/CodeAlanqian/SolveTrajectory)
- [rm-controls BulletSolver](https://deepwiki.com/rm-controls/rm_controllers/2-gimbal-controllers)
- [哈工程论文：卡尔曼 + 弹道补偿](https://bzxb.cqut.edu.cn/paperinfo.aspx?paperid=10633)
- [第五讲强队开源自瞄拆解](lesson05_auto_aim_open_source_analysis.md)

---

## 7. 一句话总结

静止靶的问题已经收敛到"输出死区"；平移靶现在的 70~78% 主要卡在**第四讲运动状态估计**——
先用**马氏门控 + 合适的 CA/Singer 参数**把 v/a 稳住，再谈第五讲的提前量和开火门控。
旋转靶则需要整车模型，不能继续用单装甲板 CA 硬顶。
