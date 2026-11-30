# 总调研：强队开源自瞄程序拆解与移动靶命中率

> 日期：2026-11-29
> 目的：在原有“移动靶为什么掉命中率”的基础上，补一层**代码级**调研：
> 2024–2026 排名靠前的高校里，谁真正公开了自瞄程序、程序怎么分层、
> 估计器和门控怎么写、哪些做法能迁移到本仿真器。
>
> 说明：下面引用的命中率、延迟、帧率来自各队 README、技术报告或论坛帖；
> 测试距离、弹速、目标运动方式、机器人硬件都不同，**不能直接横向比较**，
> 只用于理解方法和量级。排名只作为“队伍水平”的旁证，
> “代码是否公开”与“排名高低”并不一致。
> 检索截止：2026-11-29；仓库/链接可能随赛季更新。

**阅读顺序建议**：0 → 1 → 2.13 → 3 → 6。
如果时间只够读一节，先读 2.7（同济）和 2.8（华科）；
如果要动手改第五讲，直接看 6。

---

## 0. 结论先行

1. 移动靶掉命中率，**主因通常不是弹道公式，而是“总延迟”和“目标未来位置”没对齐**：
   图像有年龄、处理有耗时、指令有通信/云台响应，弹丸还要飞一段时间；这整段时间里目标在动。
2. 对**平移靶**，最小可用解是：
   `p_aim = p + v_target * (图像年龄 + t_flight)`，并对 `t_flight` 迭代 2~3 次。
   不补提前量，在速度峰值附近就会脱靶。
3. 对**旋转靶/小陀螺**，单块装甲板的线性预测会“超调”，甚至预测到车体外；
   主流做法是估计**整车状态**：车心位置/速度、yaw、yaw 角速度、装甲板半径，
   再预测“子弹到达时哪块装甲板在哪里”。
4. 高校开源的共性技术栈：
   **整车 EKF/ESKF → 总延迟预算 → 弹道迭代 → 云台轨迹规划/前馈 → 开火门控**。
   再补一项工程共性：**目标关联/状态机**（换板、丢帧、闪灯、目标丢失）比滤波器本身更影响稳定性。
5. **本仿真器的特殊之处**：弹丸没有空气阻力、云台最大 2.5 rad/s、没有真实机器人
   100 ms 级电机延迟、也没有串口延迟。所以真实机器人的阻力模型、100 ms 延迟补偿
   不能照搬；本仿真里主导项是**图像年龄 + 弹丸飞行时间**。
6. **强队 ≠ 全量开源**：2024/2025 冠军上海交大、2025 亚军中国科大，
   当代完整自瞄代码都没有公开；公开得最完整的是
   同济 `sp_vision_25`、华南理工 `RMVL`、华科 `HUST_HeroAim_2024`、
   上交早期 `CVRM2021-sjtu` / `rm.cv.fans`、武科大 `awakening`、
   上科大 `SHtech_auto_aim`、深大 `RP-26AutoAim-Frame`。
7. **读代码要按“时间链”读，不要按算法名词读**：
   先看时间戳/延迟预算（SJTU CVRM 调参手册、HUST 2024 的 165 ms），
   再看目标状态（WUST/Tongji 的整车 EKF），最后看门控（Tongji 半板、SJTU 角度误差）。
8. 对本项目：平移靶阶段只需要“SJTU 式延迟预算 + 角度误差门控”；
   整车 EKF/MPC 是旋转靶和真实机器人的后续工作，不要一开始就上。

---

## 1. 排名靠前高校的开源地图

### 1.1 排名口径

以 2024、2025 两届全国赛为主（RMUC，超级对抗赛）：

| 赛季 | 前四名                                                                                 | 八强其余队伍（公开报道口径）                                                     |
| ---- | -------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------- |
| 2024 | 冠军 上海交大 交龙；亚军 华南理工 华南虎；季军 东北大学 TDT；殿军 浙江大学 Hello World | 太原理工 TRoMaC、中国石油大学（华东）RPS、深圳大学 RobotPilots、南昌大学 Passion |
| 2025 | 冠军 上海交大 交龙；亚军 中国科大 RoboWalker；季军 华南理工 华南虎；殿军 东北大学 TDT  | 浙江大学 Hello World、中国石油大学（华东）RPS、大连理工 凌BUG、同济 SuperPower   |

> 说明：2024 的 5–8 名、2025 的 5–8 名来自赛事公开报道，具体名次以官方公告为准；
> 本表只用来界定“强队”范围，不用于比较队内算法优劣。
>
> 值得注意：**同济在 2025 首次进入全国八强**，而它恰好是开源自瞄代码最完整的队伍；
> 华中科技狼牙、西安电子科大 IRobot、武科大、上科大、沈航 TUP 不在 2024/2025 八强里，
> 但它们的开源代码质量高，仍是本调研的重点。

### 1.2 开源可得性矩阵

“当代代码”指与最近赛季对应的完整自瞄程序；“可读资产”指能公开拿到的代码/文档/报告。

| 学校/队伍               | 近年成绩             | 当代完整自瞄代码          | 可读资产                                                                                               | 代码层级        |
| ----------------------- | -------------------- | ------------------------- | ------------------------------------------------------------------------------------------------------ | --------------- |
| 上海交大 交龙           | 2024、2025 冠军      | **未公开**                | `CVRM2021-sjtu`（2021 哨兵）、`SJTU-RM-CV-2019`、`rm.cv.fans`（2023，队外作者）、官方调参手册/视觉博客 | 旧版完整 + 文档 |
| 中国科大 RoboWalker     | 2025 亚军            | **未公开**                | 2025 哨兵技术报告、Batch-LIWO 导航                                                                     | 报告 + 导航代码 |
| 华南理工 华南虎         | 2025 季军；2024 亚军 | 赛季代码未公开            | `RMVL` 自瞄库（detector/compensator/predictor/decider）、工程视觉                                      | 库级完整        |
| 东北大学 TDT            | 2024 季军；2025 殿军 | **步兵自瞄未公开**        | 2024/2025 雷达（LiDAR + 单目 + YOLO/ResNet）、2026 哨兵定位                                            | 雷达/定位       |
| 浙江大学 Hello World    | 2024 殿军；2025 八强 | 自瞄标注“稍后开源”        | 2026 能量机关算法（参考同济 EKF + RANSAC）                                                             | 打符            |
| 同济 SuperPower         | 2025 八强            | **完整公开**              | `sp_vision_25`、`Jit-CR/sp25-nuc`、2025 自瞄开源帖                                                     | 完整            |
| 华中科技 狼牙           | 老牌强队             | 2024 英雄/哨兵公开        | `HUST_HeroAim_2024`、`HUST_HeroAim_2023`、`AutoAim_HUST`（2022）                                       | 完整            |
| 深圳大学 RobotPilots    | 2024 八强            | 2026 框架公开，算法未公开 | `RP-26AutoAim-Frame`（插件框架）、`RP-26Rune`、RP24 检测模型、HERO 反陀螺                              | 框架 + 模型     |
| 中国石油大学（华东）RPS | 2024、2025 八强      | 2026 哨兵自瞄公开         | `auto_aim_rps26`（ROS2）                                                                               | 完整            |
| 大连理工 凌BUG          | 2025 六强            | 未公开                    | `openvino-robomaster`（仅检测）、2024 有控飞镖制导                                                     | 检测            |
| 西安电子科大 IRobot     | 2022 全国二等奖      | 2022 完整公开             | `RM2022-Infantry-Vision`（自瞄 + 打符）                                                                | 完整            |
| 武汉科技大学            | —                    | 公开                      | `awakening`（13 维 ESKF 整车估计 + 检测）                                                              | 完整            |
| 上海科技大学            | —                    | 公开                      | `SHtech_auto_aim`                                                                                      | 完整            |
| 沈航 TUP                | —                    | 公开                      | `tup-vision-2023-based`（Singer/整车/IMM）                                                             | 完整            |
| 华南师大 PIONEER        | 2024 视觉开源        | 公开                      | `FaterYU/rm_auto_aim`（CA EKF）                                                                        | 完整            |
| 中南大学 FYT            | 2024 视觉开源        | 公开                      | `FYT2024_vision`（rm_vision 扩展）                                                                     | 完整            |
| 西北工业大学            | 2024 反陀螺/打符开源 | 社区帖                    | 论坛帖，未检索到 GitHub                                                                                | 帖子            |

### 1.3 反直觉结论

1. **冠军/亚军的当代自瞄代码基本不公开**。上交公开的是 2019 步兵、2021 哨兵和 2023 的
   `rm.cv.fans`；中科大公开的是 2025 哨兵报告和导航，不是自瞄代码。
   所以“照着冠军代码抄”这件事，在自瞄上基本不成立。
2. **公开最完整的代码，来自“强队但不是当年冠军”的队伍**：
   同济 2025 八强、华南理工 RMVL、华科狼牙、武科大、上科大、深大。
   这些队伍的开源动机更强，代码/文档反而更适合学习。
3. **强队公开的“报告”比代码更有信息量**：
   中科大 18 rad/s、50% 开火窗口、32.2% 命中；同济 39.6% 峰值、半板门控；
   HUST 165 ms 发弹延迟、3 m 100% → 9 m <50%。
   这些数字定义了“什么叫做得好”，比某个滤波器实现更有参考价值。
4. **排名越靠前，越倾向于公开“架构/报告/工具”，而不是整季代码**：
   雷达、导航、数据集工具、能量机关、工程视觉的公开比例，明显高于步兵自瞄。

### 1.4 高校/队伍项目总表

| 项目                                                                                                             | 学校/队伍                                 | 核心做法                                                                                                                                                                 | 关键数据/备注                                                                                                           | 代码         |
| ---------------------------------------------------------------------------------------------------------------- | ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------- | ------------ |
| [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)                                | 同济 SuperPower（2025 八强）              | 整车 EKF + 轨迹规划器；`yaw_shoot(t)=yaw_target(t+t_fly)`；速度/加速度前馈 + TinyMPC；半装甲板开火门控                                                                   | 赛场最高命中率 **39.6%**，常规 ≥30%；300 HP、2 m、14 rad/s 击杀约 10 s；5 rad/s、3 m 稳态误差 <0.01 rad；C++ 约 100 FPS | 完整         |
| [Jit-CR/sp25-nuc](https://github.com/Jit-CR/sp25-nuc)                                                            | 同济 25 赛季工程整理                      | 轨迹视角自瞄理论；隐式 QP/五次多项式换板；提前减速；开火门控                                                                                                             | 图像/推理延迟实测，其余延迟合并为约 **15 ms** 调参量；射击轨迹提前 **14 ms** 示例                                       | 完整         |
| [Butterfly-Dreaming/CVRM2021-sjtu](https://github.com/Butterfly-Dreaming/CVRM2021-sjtu)                          | 上海交大 交龙（2021 哨兵）                | YOLOv5 四点 + `PredictorAdaptiveEKF`；世界系 CV；反陀螺回退；五层防抖/门控                                                                                               | 1280×768、IMU 100 Hz、115200 波特；发弹延迟 ≤120 ms；反陀螺约 50%                                                       | 完整（2021） |
| [Romitavia/SJTU-RM-CV-2019](https://github.com/Romitavia/SJTU-RM-CV-2019)                                        | 上海交大 交龙（2019 步兵）                | 传统视觉灯条 + 装甲板匹配 + CNN 数字分类 + 串口 yaw/pitch                                                                                                                | 640×480、120 fps、约 8 m；`McuData` 含 `anti_top`/`enemy_color`/`delta_x/y`                                             | 完整（2019） |
| [julyfun/rm.cv.fans](https://github.com/julyfun/rm.cv.fans)                                                      | 上交系/社区（2023）                       | LMTD 运动模型、`top_model` 降自由度、`adaptive_ekf`、Water-gun 火控、`aim_corrector` 弹道校正                                                                            | 约 301★；作者称“兼容性一般，但非常快”；运行时热更新参数                                                                 | 完整         |
| [cv-rmvl/rmvl](https://github.com/cv-rmvl/rmvl) + [文档](https://cv-rmvl.github.io/docs/1.1.1/d1/dfb/intro.html) | 华南理工 华南虎                           | `detector → compensator → predictor → decider`；`ArmorPredictor` 的 B/Kt/Bs；`GyroPredictor` 整车预测                                                                    | 模块低耦合；2.x 有整车状态估计；文档未给命中率                                                                          | 库级完整     |
| [HUSTLYRM/HUST_HeroAim_2024](https://github.com/HUSTLYRM/HUST_HeroAim_2024)                                      | 华中科技 狼牙（2024 英雄/哨兵）           | YOLOv8/v10 + `PoseSolver` + `NormalEKF`/`ExtendedKalman` + Newton 重力+阻力；哨兵队列估计                                                                                | 平均发弹延迟 **165 ms**；哨兵 3 m 100%、5 m 92.3%、7 m 81.5%、9 m <50%；赛场 91%                                        | 完整         |
| [HUSTLYRM/HUST_HeroAim_2023](https://github.com/HUSTLYRM/HUST_HeroAim_2023)                                      | 华中科技 狼牙（2023）                     | NanoDet 四点网络 + PnP + EKF；前哨站循环数组 + 下一块装甲板延迟击打                                                                                                      | 2023 视频预览 **9/13 ≈ 70%**                                                                                            | 完整         |
| [XianMengxi/AutoAim_HUST](https://github.com/XianMengxi/AutoAim_HUST)                                            | 华中科技 狼牙（2022 步兵）                | 传统灯条 + HOG/SVM 数字；`PoseSolver`；`NormalEKF`/STF/自适应 EKF；反陀螺初步                                                                                            | 作者自述反陀螺/测距不稳，无量化命中率                                                                                   | 完整         |
| [SanZoom/RM2022-Infantry-Vision](https://github.com/SanZoom/RM2022-Infantry-Vision)                              | 西安电子科大 IRobot（2022）               | 传统视觉 + 28×28 Eigen CNN 数字；PnP；世界系 CV 卡尔曼 + 弹道；CAN                                                                                                       | 作者自述“实战效果并不是很好”，反小陀螺未完成；无量化数据                                                                | 完整         |
| [WUST-RM/awakening](https://github.com/WUST-RM/awakening)                                                        | 武汉科技大学                              | 13 维误差状态 EKF 整车估计：车心位置/速度、SO(3) 姿态、yaw 角速度、对数半径、高度差；装甲/灯条/深度多观测                                                                | 250 Hz 相机上限；NUC 1240P 6–8 ms、Orin NX 2–6 ms；`UVLMeasure` + `DiffMeasure`                                         | 完整         |
| [Astra-Whale/SHtech_auto_aim](https://github.com/Astra-Whale/SHtech_auto_aim)                                    | 上海科技大学                              | `Sensor→Preprocess→Detect→CornerRefine→Predictor→Planner→TimedSerial`；弹道补偿 + 定时串口                                                                               | 无公开命中率；`armor_jump_interval` 参数有已知 bug                                                                      | 完整         |
| [FaterYU/rm_auto_aim](https://github.com/FaterYU/rm_auto_aim)                                                    | 华南师大 PIONEER（2024 开源）             | 在 rm_vision 上把 EKF 由匀速改匀加速；过程噪声加平移-旋转负相关；多目标切换；预测评价器                                                                                  | 常被当作 ROS2 入门基线；README 未给命中率                                                                               | 完整         |
| [HYL0924/FYT2024_vision](https://github.com/HYL0924/FYT2024_vision)                                              | 中南大学 FYT                              | 在 rm_vision 上扩展 PnP/弹道补偿，加 `ManualCompensator`                                                                                                                 | 社区常用二次开发基线                                                                                                    | 完整         |
| [SZURPVision/RP-26AutoAim-Frame](https://github.com/SZURPVision/RP-26AutoAim-Frame)                              | 深圳大学 RobotPilots（2024 八强）         | 插件式 C++20 框架；`Context` 通信；`REGISTER_PLUGIN`；`runtime_config.json`；默认链 `ReceiveDecoder→CameraManager→Detector→TrackerManager→FireControlSystem→SendEncoder` | MIT；5 线程组；不使用 ROS；算法细节未公开                                                                               | 框架         |
| [broalantaps/RobotDetectionModel](https://github.com/broalantaps/RobotDetectionModel)                            | 深圳大学 RobotPilots                      | YOLOv5 + MobileNetV3；四点 + 颜色 + 数字；OpenVINO                                                                                                                       | NUC12 约 100 FPS；约 15K 图；3 帧锁定确认                                                                               | 模型         |
| [aiyo472/auto_aim_rps26](https://github.com/aiyo472/auto_aim_rps26)                                              | 中国石油大学（华东）RPS（2024/2025 八强） | ROS2：Hik 相机→`armor_detector`→`armor_tracker`→`rm_angle_solver`→`rm_serial_driver`；前哨站 EKF + 方向投票                                                              | 哨兵多岛位 **80%+**；对同济 272–158 发、**82.2%**；最佳 3–5 m                                                           | 完整         |
| [tup-robomaster/tup-vision-2023-based](https://github.com/tup-robomaster/tup-vision-2023-based)                  | 沈航 TUP                                  | 预测器四状态 `Tracking/Predicting/Losting/Lost`；Singer + 整车 `[x_c,y_c,z_c,r,θ,ω]`；IMM 预留                                                                           | 总延迟 = 发弹延迟 + 飞行 + 串口 + 云台；换板只重置 θ；55 发 50 中 **90.1%**                                             | 完整         |
| [T-DT-Algorithm-2025/T-DT_Radar](https://github.com/T-DT-Algorithm-2025/T-DT_Radar)                              | 东北大学 TDT（2024 季军/2025 殿军）       | Livox Avia + 单目；GICP + 聚类 + 卡尔曼；YOLOv5s 机器人/装甲板 + ResNet18 数字                                                                                           | 2023 单场最高识别率 **91%**、雷达 MVP；ROS2、TensorRT                                                                   | 雷达         |
| [Len-Li/openvino-robomaster](https://github.com/Len-Li/openvino-robomaster)                                      | 大连理工 凌BUG（2025 六强）               | SSD-MobileNetV2 + OpenVINO；仅检测，无跟踪/弹道/控制                                                                                                                     | 400×300、mAP 0.537、AP@0.5 0.974；i5-8250U 100+ FPS                                                                     | 检测         |
| [NOMANE-0/QD_Vision2026](https://github.com/NOMANE-0/QD_Vision2026)                                              | 仲恺 奇点（RM2026）                       | 移植上交三分法求 yaw、同济 EKF 前哨适配、深大检测模型；FYT 框架                                                                                                          | 局均 20–29%，最高 40%；说明技术扩散路径                                                                                 | 完整         |
| 浙师大 RM2025 开源                                                                                               | 浙江师范大学 浙狮                         | 双装甲拟合估计车体尺寸、双观测器、按转速选择开火策略                                                                                                                     | [BBS 帖](https://bbs.robomaster.com/article/760845)                                                                     | 帖子         |
| 仲恺 RM2026 开源                                                                                                 | 仲恺 奇点                                 | 移植交龙 `rm.cv.fans`，EKF Q/R 参考同济，改整车模型                                                                                                                      | 局均 20–29%，最高 40%（[BBS 帖](https://bbs.robomaster.com/article/1938357)）                                           | 帖子         |

### 1.5 社区/通用项目（不按排名）

| 项目                                                                                             | 定位         | 可学什么                                                                                   |
| ------------------------------------------------------------------------------------------------ | ------------ | ------------------------------------------------------------------------------------------ |
| [pcpengchang/vision-code](https://github.com/pcpengchang/vision-code)                            | 社区工程笔记 | 完整延迟预算表；IMU/相机时间戳软同步；反陀螺；三类弹道模型；丢帧处理；记录命中率约 **50%** |
| [CodeAlanqian/SolveTrajectory](https://github.com/CodeAlanqian/SolveTrajectory)                  | 弹道解算库   | 重力 + 水平空气阻力；迭代 10–20 次；3.2 g / 16.8 mm、C=0.47；适合真实弹道，不适合本仿真    |
| [rm-controls BulletSolver](https://deepwiki.com/rm-controls/rm_controllers/2-gimbal-controllers) | 电控侧弹道   | 时间步进/迭代；阻力系数、`delay`、`dt`；说明“视觉算角、电控也算弹道”的分工                 |
| 哈工程论文《基于卡尔曼滤波的目标识别跟踪与射击系统设计》                                         | 论文         | 4 m、15 m/s：匀速靶 **95.37%**、机动靶 **68.27%**；说明机动目标的天花板                    |

---

## 2. 逐队代码级拆解

> 这一节按“能读到什么代码”组织，不按排名组织。
> 每队尽量回答四个问题：数据怎么流、状态怎么估、延迟怎么补、开火怎么门控。
> 读的时候重点看**接口和数据结构**，不要先陷进数学。

### 2.1 上海交通大学 交龙（2024、2025 全国冠军）

**开源资产**

- `Romitavia/SJTU-RM-CV-2019`：2019 步兵视觉，传统灯条 + 装甲板 + CNN 数字分类；
- `Butterfly-Dreaming/CVRM2021-sjtu`：2021 哨兵视觉，YOLOv5 四点 + 自适应 EKF + 反陀螺回退；
- `julyfun/rm.cv.fans`：2023 年开源，LMTD 运动模型 + Water-gun 火控 + 自动弹道校正；
  作者 JulyFun 与交龙视觉博客关联，但**不是交龙官方赛季仓库**；
- 交龙视觉博客的 `CVRM 系列自瞄 - 使用说明` 与 `如何调节 rm.cv.std 的自瞄参数？`：
  这是目前能看到的最完整的“调参手册”，包含延迟链、EKF 参数、开火门控参数；
- `SJTU-RoboMaster-Team/rm_auto_aim`：2023 的 ROS2 模块，只有 `armor_detector` /
  `armor_processor`，不是完整火控。

**代码演进（这条线最值得学）**

```text
2019：传统灯条 + 装甲板匹配 + CNN 数字 → yaw/pitch + shoot_delay 串口
2021：YOLOv5 四点 → PnP/测距 → AdaptiveEKF → 反陀螺回退 → 五层门控 → 串口
2022：装甲板运动模型 + 整车反陀螺模型，按转速二选一；完整延迟表 + 调参手册
2023：LMTD + top_model 降自由度 + watergun 火控 + aim_corrector 弹道校正
```

**关键设计**

1. **2019 步兵**：`ArmorFinder::run` 封装检测和发数据；`LightBlob` 存灯条，
   `ArmorBox` 存装甲框/灯条/颜色/数字；串口 `McuData` 含
   `curr_yaw`、`curr_pitch`、`state`（自瞄/大符/小符）、`anti_top`、`enemy_color`、
   `delta_x/y`；发送帧是 `yaw`/`pitch`/`shoot_delay`。640×480、120 fps、约 8 m。
   这一版没有公开 PnP 细节，本质是“像素偏差 + PID + 提前量”。
2. **2021 哨兵**：`UltraMultiThread` 发布/订阅 + pybind11，C++ 跑算法、Python 跑编排；
   `autoaim/detector` 用 YOLOv5 四点，输出 `四个点 + class + confidence`；
   `autoaim/predictor/PredictorAdaptiveEKF` 的状态是 `[x, x_v, y, y_v, z]`，
   世界系匀速直线，观测是 `yaw/pitch/distance`，过程噪声 `Q00–Q44`、观测噪声 `R00–R22`；
   反陀螺是“给下一块板反向速度，让更新把它拉回来”的**回退方案**，作者自评约 50%；
   门控有五层：低置信度邻板、灰板编号、误识别规则、灰板缓冲、几何关系约束。
   双 Jetson NX、1280×768、IMU 100 Hz、115200 波特、发弹延迟 ≤120 ms。
3. **2022 调参手册**（交龙博客）：
   - 同时维护**装甲板运动模型**和**整车反陀螺模型**，按转速选择；
   - 反陀螺需要足够曝光和观测时间：至少约 1 s，2–3 s 半径估计更稳；
   - 关键参数：`TOP_ACTIVE_W`、`TOP_INACTIVE_W`、`TOP_CENTER_R`；
   - EKF：`MOTION_EKF_Q_X`、`MOTION_EKF_Q_V`、`MOTION_EKF_R_YAW`、
     `MOTION_EKF_R_PITCH`、`MOTION_EKF_R_DISTANCE_AT_1M`；
   - 延迟链：感知约 15 ms、预测 3 ms、信号 20 ms、云台响应 30 ms、
     发弹/供弹 60 ms、飞行 150 ms，合计约 **278 ms**；
   - 提前量参数：`ADDITIONAL_PREDICTION_TIME`、`SEND_TO_CONTROL_LATENCY`、
     `DEFAULT_CONTROL_TO_FIRE_LATENCY`；弹道有 `BULLET_RESISTANCE_K`；
   - 枪口标定：`CAMERA_TO_BARREL_Y/YAW/PITCH`；
   - 开火门控：`TOP_AIM_MAX_ORIENTATION_ANGLE`（英雄 0、步兵 30）、
     `TOP_AIM_MAX_OUT_ERROR`（调时临时 0.2）、
     `INFANTRY_AIM_MAX_ERROR`、`SENTRY_AIM_MAX_ERROR`；
   - 目标保持：普通步兵约 0.02 s，前哨站历史 0.8–1.5 s；
   - `PNP_DISTANCE_FIXER_A2` 修正 PnP 测距偏差。
4. **2023 `rm.cv.fans`**：`lmtd_top_model.cpp` 是 LMTD（Linear Modelled Top Detector）
   运动方程；`armor_model.cpp` 是收敛快的平移模型；`top_model.cpp` 降低装甲板旋转的
   自由度，作者称精度显著优于直接用 PnP；`adaptive_ekf.hpp` 是通用 EKF；
   `coord_converter.cpp` 做弹道解算；`aim_corrector.cpp` 做自主弹道校正；
   `watergun` 是火控，强调“每一段延迟都精细考虑”。

**对本项目的启示**

- 交龙的 2022 调参手册就是一份**延迟/门控检查表**：
  我们的 `age + t_flight` 相当于他们的“感知 + 预测 + 飞行”，
  我们的“连续有效帧 + 角度误差”相当于他们的 `*_AIM_MAX_ERROR`；
- 反陀螺“双模型按转速切换”是旋转靶的下一步：先用单板模型，ω 超过阈值再切实车模型；
- 不要照搬 2021 的反陀螺回退——它只是 50% 的过渡方案；
- 当代冠军代码没有公开，引用时要写“参考 2021/2022 的 CVRM”，不要写成“交龙 2025 源码”。

### 2.2 华南理工大学 华南虎（2025 全国季军）

**开源资产**

- `cv-rmvl/rmvl`：RMVL（前身 SRVL），2023 年 9 月开源 4.x；
- 文档站 `cv-rmvl.github.io`：自瞄模块的接口和类说明；
- `scutrobotlab/23AutoEngineer`：2023 工程视觉（自动兑换/取矿），不是步兵自瞄。

**流水线**

```text
Detector → Compensator → Predictor → Decider
   │            │             │           │
DetectInfo  CompensateInfo  PredictInfo  DecideInfo
   └────────────── 共享 std::vector<rm::group::ptr> ──────────────┘
```

- `Detector`：`rm::ArmorDetector::make_detector()`，另有 `GyroDetector`、`TagDetector`、
  `RuneDetector`；无效目标在这一层剔除，输出 `DetectInfo`。
- `Compensator`：`rm::GravityCompensator::make_compensator()`，
  `compensate(groups, shoot_speed, com_flag)` 计算 `tof` 和补偿量，
  输出 `CompensateInfo`；2.x 另有 `GyroCompensator` 做整车状态补偿；
  还带静态 yaw/pitch 偏移。
- `Predictor`：`rm::ArmorPredictor::make_predictor()`；包含
  **位置、角度、目标转角**三类预测对象，每类 9 个 tracker；
  预测分量有三种：
  - **B**：静态响应预测增量（几何/固定偏移）；
  - **Kt**：动态响应预测增量（目标运动）；
  - **Bs**：射击延迟预测量。
    `Info` 里实际暴露的是 `static_prediction`（B）和 `dynamic_prediction`（Kt），
    都是 `unordered_map<tracker::const_ptr, std::array<double,2>>`，
    数组依次是 `[YAW, PITCH]`。
    `GyroPredictor::predict(groups, tof)` 面向整车，输出
    `POS_X/POS_Y/POS_Z/ANG_Y`。
- `Decider`：`rm::TranslationDecider::make_decider()` 在当前时刻从多个候选里选最优目标，
  输出 `DecideInfo`。

**对本项目的启示**

- 这是“**模块边界最干净**”的一份代码：检测、弹道补偿、预测、决策四段，
  每段只读写自己的 Info，非常适合借鉴到 `lesson05_aiming` 的内部拆分；
- B/Kt/Bs 的三分法可以直接映射到我们的实现：
  B ≈ 枪口偏移/安装角补偿，Kt ≈ `v_target * t_total`，Bs ≈ 发弹延迟/开火提前；
- RMVL 是库，不是整季机器人；它不包含云台控制闭环，正好和我们的“只输出角度”接口相似；
- 如果以后要上旋转靶，优先看 2.x 的 `GyroPredictor`，不要从 1.x 的
  `ArmorPredictor` 硬改。

### 2.3 东北大学 TDT（2024 全国季军、2025 全国殿军）

**开源资产**

- `T-DT-Algorithm-2024/T-DT-2024-Radar`：2024 雷达；
- `T-DT-Algorithm-2025/T-DT_Radar`：2025 雷达，ROS2 + TensorRT 10 + Ubuntu 24.04；
- `T-DT-Algorithm-2026/tdt-nav-kit`：2026 哨兵定位；
- **没有公开步兵/英雄自瞄仓库**。

**雷达里的视觉链路**

```text
Livox Avia 激光 + 海康 CH-120-10UC 单目
  → GICP 配准 + 聚类 + 卡尔曼跟踪
  → 视觉：YOLOv5s 1280×1280 机器人
           YOLOv5s 192×192 装甲板
           ResNet18 数字分类
  → TensorRT/ONNX
```

- 2023 赛季单场最高识别率 **91%**，获雷达 MVP；2024、2025 连续入选全明星赛。
- 单目相机分支本身就是一个可用的“检测 + 数字分类”前端；但雷达的融合、定位、
  多目标跟踪和自瞄不是一回事。

**对本项目的启示**

- 学它的**两阶段检测**：先找机器人/装甲板，再对装甲 ROI 做数字分类；
- 学它的**时间戳/融合架构**：雷达、相机、IMU 各有时间戳，融合前先对齐；
- 不要从雷达代码推断 TDT 步兵自瞄的估计器——它没有公开，社区里的转述不可靠。

### 2.4 中国科学技术大学 RoboWalker（2025 全国亚军）

**开源资产**

- 2025 哨兵算法及技术报告：[BBS 803727](https://bbs.robomaster.com/article/803727)；
- 2025 哨兵导航技术报告：[BBS 803740](https://bbs.robomaster.com/article/803740)；
- `ZhangHaopeng-Dino/Batch-LIWO`：导航/建图，已开源；
- **自瞄代码未完整公开**。

**报告里的数字**

- 国赛哨兵 **18 发/s**；
- 目标 **18 rad/s** 小陀螺时，可在 **50% 的开火时间**开火；
- 综合命中率 **32.2%**（哨兵最高）；
- 局均伤害 **1184**（最高），最高单局伤害 **2577**，最高 KDA 6/0/5。

**解读**

- 18 rad/s 大约相当于每 0.35 s 转一圈；50% 开火窗口意味着
  “估计 + 预测 + 云台 + 门控”整条链仍然跟得上；
- 32.2% 是哨兵对高速小陀螺的命中率，不是静止靶命中率；
  它说明“高射速 + 门控”可以在低单发命中率下堆出高伤害；
- 他们没有公开自瞄代码，所以这组数字只能当**性能标尺**，不能当实现参考。

**对本项目的启示**

- 本仿真目标远慢于 18 rad/s、云台 2.5 rad/s，难度低得多；
  不要把“32.2%”当成我们的目标；
- 但“开火窗口占比 × 射速 × 单发伤害 = DPS”这个分解值得记住，
  和同济 README 的 kill time 公式是同一套思路。

### 2.5 浙江大学 Hello World（2024 全国殿军、2025 八强）

**开源资产**

- 2026 能量机关算法开源：[BBS 1938210](https://bbs.robomaster.com/article/1938210)；
- 自瞄在帖中标注“**稍后开源**”；
- 打符算法参考同济 2025 自瞄开源（EKF + RANSAC），小符用卡尔曼滤波，
  ω 精度约 **0.01**。

**解读**

- 强队之间会互相参考：浙大公开说参考同济，仲恺又说参考上交/同济/深大；
  这说明 2024–2026 的开源生态已经形成“同济 EKF + 上交 yaw + 深大模型”的技术扩散链；
- 如果浙大后续开源自瞄，大概率也是整车 EKF + 门控那一套；
- 对本项目没有直接代码可抄，但可以作为“同济方案被强队验证”的旁证。

### 2.6 深圳大学 RobotPilots（2024 全国八强）

**开源资产**

- `SZURPVision/RP-26AutoAim-Frame`：2026 插件式自瞄框架，MIT；
- `SZURPVision/RP-26Rune`：2026 打符；
- `SZURPVision/26_NNDeployment_Lib_and_Detection_Models`：部署库与模型；
- `broalantaps/RobotDetectionModel`：RP24 检测模型；
- HERO 反陀螺：`git.envs.net/mind-dance/HERO`（轻量区间法）。

**框架**

```text
src/core        插件接口、Context 通信、动态库加载、插件工厂、app 运行时
src/app_plugin  各插件编译成 .so，REGISTER_PLUGIN("Name", Type) 注册
config/runtime_config.json  插件名、库名、加载顺序、线程组
默认链：ReceiveDecoder → CameraManager → Detector → TrackerManager
        → FireControlSystem → SendEncoder
```

- 每个插件实现 `process(const app::Context&)`，返回即让出调度；
- `SendEncoder` 用 `"AttachTo": "FireControlSystem"` 并入同一线程组；
- 设计目标：轻量、低耦合、可控，明确**不使用 ROS**；
- README 只给框架，不给 `TrackerManager`/`FireControlSystem` 的算法细节。

**检测模型**

- YOLOv5 + MobileNetV3 主干，输出四点 + 颜色（红/蓝/灰/紫）+ 数字（G/1–5/O/Bs/Bb）；
- NUC12WSKi7 上 OpenVINO 约 **100 FPS**；约 15K 图；3 帧锁定确认；
- 低曝光/高增益、Hik 相机；模型 0526 于 2025-08-09 发布。

**HERO 反陀螺**

- 不用整车 EKF；用装甲切换的跳变沿确定“装甲可能出现区间”，
  预测超出区间就折到另一块板；
- 计算量小，但区间更新慢，移动 + 旋转时仍弱。

**对本项目的启示**

- 插件框架对第五讲是过度设计；但“算法/驱动/通信解耦”的思想可以用在
  `lesson05_aiming` 的内部函数拆分上；
- 检测模型 pipeline（四点 + 颜色 + 数字 + 多帧确认）是标准做法；
- 反陀螺区间法适合作为过渡，不要当最终方案。

### 2.7 同济大学 SuperPower（2025 全国八强，开源自瞄最完整）

**开源资产**

- `TongjiSuperPower/sp_vision_25`：2025 赛季完整视觉系统；
- `Jit-CR/sp25-nuc`：25 赛季工程整理/复现；
- 2025 自瞄开源帖：[BBS 803315](https://bbs.robomaster.com/article/803315)。

**架构**

```text
单进程、非 ROS（ROS 只留给哨兵导航）
io/      硬件抽象（相机、MCU）
src/     应用流程
tasks/   auto_aim、auto_buff、omniperception
tools/   数学/轨迹/工具
主循环：相机线程 → 图像 + 时间戳
        MCU 线程 → 云台四元数
        → 检测 → 估计 → 规划 → 指令
```

`tasks/auto_aim` 下的文件：`detector`、`yolo`、`armor`、`classifier`、`solver`、
`tracker`、`voter`、`planner`、`aimer`、`shooter`、`target`、`multithread`；
`planner/tinympc` 是轨迹规划。

**估计器**

- 整车 EKF：旋转中心位置/速度、yaw 角、yaw 角速度、每块装甲的半径和高度差；
- README 的规划分析假设估计器完美、目标匀速，便于把“规划”单独讲清楚；
- 每时刻选“离云台最近的那块装甲”组成目标轨迹 `yaw_target(t)`。

**轨迹视角**

```text
云台轨迹：yaw_gimbal(t)
射击轨迹：yaw_shoot(t) = yaw_target(t + t_fly)
pitch 同理
```

- `t_fly` 是弹丸飞行时间；提前时间里还包含图像传输、推理、MCU 通信、云台响应，
  这些合并成一个约 **15 ms** 的残差调参量；
- 发弹延迟不放进射击轨迹，而是放进开火门控；
- 弹道解算在 `tools/trajectory.hpp`。

**规划器与门控**

- 最大角加速度 `a_max = τ_max / J`；
- 两种实现：
  - 隐式 QP + TinyMPC，求解 <1 ms，国赛使用；
  - 五次多项式过渡，转移时间为变量，仿真验证；
- 换板前**提前减速**，避免目标角阶跃；
- 规划的速度/加速度作为前馈发给 MCU，MCU 用计算力矩控制，不是级联 PID；
- 开火门控：在 `t_fire` 时刻比较规划云台角与射击轨迹，
  误差在**半个装甲板**以内才开火，否则保持；
- README 明确：命中率的上限是两条轨迹的重合度；
  `kill time = HP / DPS`，`DPS = 开火窗口占比 × 射速 × 单发伤害`。

**数据**

- 赛场最高命中率 **39.6%**，常规 ≥30%；
- 300 HP、2 m：7 rad/s 约 8 s，14 rad/s 约 10 s；
- 5 rad/s、3 m 稳态误差 <0.01 rad；
- C++ 重写后约 100 FPS（Python 版 60 FPS）。

**对本项目的启示**

- 这是“**把自瞄看成两条轨迹的重合**”的最好教材；
- 我们的仿真云台是位置/角度接口 + 2.5 rad/s，做不了力矩级 MPC；
  但可以做简化版门控：预测 `t_fire` 时刻的目标角，和当前云台角比较，
  超过半个装甲板就不开火；
- 整车 EKF 是旋转靶的后续工作；平移靶阶段不必上；
- 不要照搬 TinyMPC/计算力矩；接口不匹配。

### 2.8 华中科技大学 狼牙（老牌强队，开源质量高）

**开源资产**

- `HUSTLYRM/HUST_HeroAim_2024`：2024 英雄/哨兵，MIT；
- `HUSTLYRM/HUST_HeroAim_2023`：2023 英雄；
- `XianMengxi/AutoAim_HUST`：2022 步兵自瞄；
- 论坛帖：2022 步兵 [BBS 9127](https://bbs.robomaster.com/article/9127)、
  2023/2024 英雄视觉开源。

**2024 流水线**

```text
AutoAim.cpp
  ├─ armor_detector：OpenVINO YOLOv8/v10；Inference / ArmorFinder / Detector
  ├─ pose_estimate：PoseSolver / NormalEKF / ExtendedKalman / Predictor / Predictor_main
  └─ driver：串口/UDP/VOFA
```

- 每台机器人参数在 `src/utils/tools/init.json`；glog 日志；UDP/VOFA 可视化。
- 检测：OpenVINO ≥2023，NUC11 + 大恒相机 + 8 mm 镜头；PnP 测距误差最大 20%、
  平均约 10%；斜装甲要做角度检查，避免误分类。
- 哨兵 `antitop`：维护装甲位姿队列，去掉最远/最斜的，剩下的求均值作为车心；
  静止目标用均值滤波压云台抖动。
- 前哨站：用叶片进入“击打区域”的上升沿间隔估角速度，安排延迟击打；
  绿灯吊射只用一块顶灯 + 先验距离/高度。
- 弹道：`solveGimbalPose`，42 mm 弹、15–16 m/s，重力 + 空气阻力，Newton 迭代；
  相机-云台标定含 yaw/pitch/roll 和平移 `t`，高度最敏感，标定约 10 分钟；
  三腿陀螺在坡上时加 roll 终端修正。
- 延迟/门控：平均发弹延迟 **165 ms**（SD 12.7 ms，测到约 5 ms）；
  哨兵把飞行时间 + 发弹延迟 + 拟合旋转一起算，有效窗口约 **80 ms**；
  门控是二维“距离函数”（水平敏感、垂直容忍）+ 防抖缓冲；
  刻意不用先验转速，代价是 5–7 s 拟合。
- 数据：静止靶 90%（roll ±10°、0–10 m、相对高度 ±50 cm）；
  哨兵 3 m 100%、5 m 92.3%、7 m 81.5%、9 m <50%；赛场 91%；
  最快击杀是落地后 15 s、拟合后 11 s。

**2022 步兵**

- 生产者-消费者：`VideoCapture` + `SerialPort` 各自队列，`Detector` 消费；
- 传统视觉：`LightBarFinder` → `ArmorFinder` → `DetectAccelerator` →
  `NumberClassifier`（HOG + SVM）→ `TargetBumper`；
- `PoseSolver`；`NormalEKF`；`NormalKalman`（CV，已弃用）；`CTModel`（反陀螺，已弃用）；
  `STF.hpp` 强跟踪、`AdaptiveEKF.hpp`、`PitchYawFilter`、`SecondFilter`；
- 反陀螺是声明功能，但作者说切换别扭；弹道没有独立模块；无量化数据。

**对本项目的启示**

- 2024 是“工程完整度”最好的参考：检测、位姿、EKF、弹道、标定、门控都有；
- **165 ms 发弹延迟**和“3 m 100% → 9 m <50%”是答辩时最有用的两个量级；
- 哨兵的队列均值法说明：目标中心估计不必上整车 EKF，工程上可以先做简化；
- 2022 的反陀螺不要照抄，它自己都标了“初步/未完成”。

### 2.9 西安电子科技大学 IRobot（2022 全国二等奖）

**开源资产**

- `SanZoom/RM2022-Infantry-Vision`：2022 步兵视觉完整代码；
- 论坛帖：[BBS 9098](https://bbs.robomaster.com/article/9098)。

**流水线**

```text
相机 → ArmorDetector / RuneDetector → Solver(PnP) → Predictor(KF + 弹道) → CanSerial
```

- 模块：`Armor/`（`ArmorBox`、`ArmorDetector`、`Eigen` 数字分类、`SpinDetector`）、
  `Rune/`（`RuneBox`、`RuneDetector`、`Fitting`）、
  `Solver/`（`CoordConvert`、`Predictor`）、`Serial/`（CAN）、`ImageProgress/`（多线程）。
- 装甲 ROI 扩边、灰度、缩放到 **28×28**、gamma 提亮，Eigen CNN 输出 11 类
  （base/hero/engineer/infantry3–5/sentry/outpost + 3 个错误类）。
- 预测：世界系匀速卡尔曼 `p_{k+1} = p_k + v_k t`；作者试过匀加速，效果差；
  Ceres EKF 代码在，但**没有实际使用**；Q/R 在 `Configure/Settings.xml`。
- 反陀螺：`SpinDetector` 存在，但作者明确列为未解决；测距不稳；
  自评“实战效果并不是很好”。

**对本项目的启示**

- 这是最诚实的“基线代码”：PnP + 世界系 CV 卡尔曼 + 串口，能打平移靶，
  但反陀螺必须上整车模型；
- 28×28 数字分类器 + 简单模块划分，适合当教学骨架；
- 作者把“失败经验”写在 README 里，比只报喜的开源更有价值。

### 2.10 武汉科技大学 WUST（整车 ESKF 写得最细）

**开源资产**

- `WUST-RM/awakening`；
- 状态估计文档：`docs/algorithm/estimation.md`；
- 250 Hz 相机上限；NUC 1240P 6–8 ms、Orin NX 2–6 ms。

**13 维误差状态**

```text
x = [cx, vcx, cy, vcy, cz, vcz, rot_z, vyaw,
     log_r1, log_r2, h, rot_y, rot_x]^T
```

- 车心位置/速度；SO(3) 姿态（`rot_x/rot_y/rot_z` 一起消费）；
  绕车体 z 的 `vyaw`；两组装甲半径的对数 `log_r1/log_r2`（保证为正）；
  高度差 `h`。
- 运动：平移匀速，旋转 `R ← R * Exp_SO3([0,0,vyaw*dt])`；
- 装甲几何：`theta_i = i*2π/armor_num`，`r_i = exp(log_r1)` 或 `exp(log_r2)`，
  `p_i_car = [-r_i cos(theta_i), -r_i sin(theta_i), dz_i]^T`；
  偶数组用 `log_r1`、`dz=0`，奇数组用 `log_r2`、`dz=h`；
- 观测：`UVLMeasure = [angle, center_x, center_y, length]`，
  一整块装甲拆成左右灯条两次观测；单块装甲 + PnP 成功时加
  `DiffMeasure`（左右灯条深度差），只约束深度，不做完整 IPPE 位姿更新；
- 多观测 `update_multi`；外点/关联用预测法向可见性 + 投影四点轮廓的
  中心误差/边角误差/周长比，过门后 `greedy_match`；
- 前哨站用 `Voter` 定方向，之后用固定 `OUTPOST_WZ` 预测；基地 `vyaw=0`；
- 过程噪声按车体系定义再旋到 odom：`Q_p_p=1/4 dt^4 Q_accel`、
  `Q_p_v=1/2 dt^3 Q_accel`、`Q_v_v=dt^2 Q_accel`；
- 误差状态用右乘 SO(3) 扰动，雅可比用数值扰动求。

**对本项目的启示**

- 如果第五讲以后要打旋转靶，这是最值得照着的估计器文档；
- 它把“换板”变成几何生成 + 关联，而不是切换滤波器状态，
  解决“换板把速度带飞”的问题；
- 但数学量最大，不建议作为入门第一份代码。

### 2.11 上海科技大学 SHtech（流水线/定时串口的好例子）

**开源资产**

- `Astra-Whale/SHtech_auto_aim`，MIT。

**流水线**

```text
Sensor → Preprocess → Detect → CornerRefine → Predictor → Planner → TimedSerial
```

- 固定 `ThreadDataPack` 在阶段间传递；串口状态经消息桥到 `Sensor`，
  再随包进 `Predictor`/`Planner`，规划输出经另一座桥到 `TimedSerial`；
- `Detector` 支持 AXCL / TensorRT / MIGraphX；
- `Predictor`：颜色过滤、PnP、目标选择、跟踪、运动预测；
  `armor_number` 0/1/8 选大装甲，其余选小装甲；`color_id` 0 红/1 蓝/2 灰；
  `tag_id` 0 无/1–7 机器人/8 前哨/9 基地；
- `Planner`：弹道补偿 + 云台目标 + 定时指令；角度转度给 `TimedSerial`，
  角速度/角加速度保持 rad/s、rad/s²；
- `TimedSerial` 按固定周期发：
  `yaw, pitch, yaw_speed, pitch_speed, yaw_acc, pitch_acc, distance, shoot, target_id`；
- 已知 bug：`armor_jump_interval` 声明为 `int`，却用 `0.1f` 初始化，实际值为 0；
  `dt_since_jump` 是秒，比较结果永远通过，整车模式下的换板禁射失效。

**对本项目的启示**

- “定时串口 + 速度/加速度前馈”是真实机器人常见做法；我们的仿真只需要角度，
  但可以学它把“距离/是否开火/目标 id”一起打包；
- 参数类型 bug 很典型：**门控参数一定要打印实际值并做单元测试**；
- 这是“模块划分清楚，但算法不是最强”的代表，适合学工程结构。

### 2.12 其他值得读的项目

**沈航 TUP（`tup-vision-2023-based`）**

- 预测器四状态：`Tracking / Predicting / Losting / Lost`；
- 模型：Singer + 整车 `[x_c, y_c, z_c, r, θ, ω]`；IMM 参数已留但未启用；
- 总延迟 = 发弹延迟 + 飞行时间 + 串口 + 云台响应；
- 换板只重置 θ，换车才重置滤波器；
- 实测 55 发 50 中，**90.1%**；推理 15–30 ms（不同硬件口径不一）。

**华南师大 PIONEER / `FaterYU/rm_auto_aim`**

- 在 `rm_vision` 上把 EKF 从匀速改匀加速；
- 过程噪声加入平移-旋转负相关，符合“车在转时平移和旋转不会同时很大”的先验；
- 支持视野内多目标切换；带“预测效果评价器”，记录预测位置和实际位置的误差；
- 是 ROS2 入门基线，算法不复杂但工程完整。

**中南大学 FYT / `FYT2024_vision`**

- `rm_vision` 的扩展：PnP、弹道补偿、`ManualCompensator`；
- 适合作“从 rm_vision 到比赛可用”的中间参考。

**中国石油大学（华东）RPS / `aiyo472/auto_aim_rps26`**

- ROS2：Hik 相机 → `armor_detector` → `/detector/armors` →
  `armor_tracker` → `/tracker/target` → `rm_angle_solver` → `SendData` →
  `rm_serial_driver`；
- 前哨站专用：`calDirection()` 收集连续 `orient_yaw`，比较区间变化，
  投票 `anti / clockwise / jump`，排除 jump，用已知 ±0.8π rad/s 作为先验；
- 前哨目标选择避免切到路过的车；不同兵种不同选板规则；
- 哨兵多岛位 **80%+**；对同济 272–158 发、**82.2%**；最佳 3–5 m；
- 2024/2025 八强队伍里少见的完整开源，值得看它的“前哨站工程化”。

**国防科技大学 RM2022**

- 相机触发 + 时间戳对齐；Current Statistical 模型；
- 视觉-电控联合预测：系统延迟 + 弹丸飞行时间一起算，云台角速度匹配；
- 配套 `ArmorPredict` 测试代码；未给量化命中率；
- 适合学“视觉和电控如何分担延迟”，不是完整的现代自瞄框架。

**大连理工 凌BUG / `Len-Li/openvino-robomaster`**

- SSD-MobileNetV2 + OpenVINO，400×300，仅检测；
- mAP 0.537、AP@0.5 0.974；i5-8250U 100+ FPS；
- 说明“纯 CPU 也能做实时检测”，但没有跟踪/弹道/控制；
- 2024 另有有控飞镖制导开源，不是步兵自瞄。

**西北工业大学 RM2024 反陀螺 + 能量机关**

- 论坛开源帖在算法开源专栏里，但未检索到公开 GitHub；
- 可作为“反陀螺 + 打符同一套状态估计”的案例，代码可得性低。

**哈工程论文**

- CV 卡尔曼 + 云台姿态 + 弹道补偿 + 云台控制；
- 4 m、15 m/s：匀速靶 **95.37%**，机动靶 **68.27%**；
- 说明机动目标的天花板，不要拿“移动靶 100%”当目标。

### 2.13 横向对比

| 项目              | 检测              | 位姿/观测      | 估计器                             | 预测/弹道                    | 控制/门控                       | 数据         |
| ----------------- | ----------------- | -------------- | ---------------------------------- | ---------------------------- | ------------------------------- | ------------ |
| 上交 CVRM2021     | YOLOv5 四点       | PnP + 测距     | 世界系 CV EKF `[x,vx,y,vy,z]`      | 提前量 + 抬枪；反陀螺回退    | 五层防抖 + 角度门控             | 反陀螺 ~50%  |
| 上交 2022 调参    | NN 检测           | PnP + 距离修正 | 装甲板模型 / 整车反陀螺双模型      | 延迟链 278 ms + 阻力系数     | `*_AIM_MAX_ERROR` + 保持        | —            |
| 华南理工 RMVL     | 传统/深度学习可插 | PnP            | `ArmorPredictor` / `GyroPredictor` | B + Kt + Bs                  | `TranslationDecider`            | —            |
| 同济 sp_vision_25 | 传统/神经网络四点 | PnP + yaw 优化 | 整车 EKF                           | `yaw_target(t+t_fly)` + 弹道 | TinyMPC/五次多项式 + 半板门控   | 39.6% 峰值   |
| 华科 2024         | YOLOv8/v10        | PoseSolver     | NormalEKF/ExtendedKalman           | Newton 重力+阻力；队列哨兵   | 2D 距离函数 + 防抖              | 赛场 91%     |
| 华科 2022         | 传统 + HOG/SVM    | PoseSolver     | NormalEKF/STF/自适应               | 无独立弹道                   | 初步反陀螺                      | 无           |
| 西电 2022         | 传统 + 28×28 CNN  | PnP            | 世界系 CV KF                       | KF + 弹道                    | 无量化门控                      | 作者自评一般 |
| 武科大 awakening  | 神经网络          | UVL + 深度差   | 13 维 ESKF SO(3)                   | 整车几何 + `tof`             | 关联/多观测                     | 250 Hz       |
| 上科大 SHtech     | AXCL/TRT/MIGraphX | PnP 大小装甲   | Predictor                          | Planner 弹道 + 定时串口      | `armor_jump_interval`（有 bug） | 无           |
| 深大 RP-26        | NN 四点           | 未公开         | 未公开                             | 未公开                       | `FireControlSystem`             | 框架         |
| 沈航 TUP          | 神经网络          | PnP            | Singer/IMM 整车                    | 四状态 + 延迟                | 状态机                          | 90.1%        |
| 中石大 RPS        | 传统/NN 可切      | PnP            | EKF/前哨模型                       | 前哨方向投票 + 先验 ω        | 选板规则                        | 82.2%        |
| 东北大学 TDT      | YOLO + ResNet     | 雷达/单目      | 卡尔曼跟踪                         | 雷达融合                     | 雷达站                          | 91% 识别     |
| 中科大 2025       | 未公开            | 未公开         | 未公开                             | 未公开                       | 高射速 + 门控                   | 32.2%        |
| 浙大 2026 打符    | 未公开            | 未公开         | 参考同济                           | 参考同济                     | 未公开                          | ω 精度 0.01  |

### 2.14 推荐阅读顺序

1. **同济 `sp_vision_25`**：先看 README 的“轨迹视角”和图，再看
   `tasks/auto_aim/planner`、`aimer`、`shooter`。目标是理解
   “为什么命中率 = 两条轨迹的重合度”。
2. **华南理工 RMVL**：看 `Detector/Compensator/Predictor/Decider` 四个接口和
   `ArmorPredictor::Info`。目标是理解模块边界和 B/Kt/Bs。
3. **华科 `HUST_HeroAim_2024`**：看 `AutoAim.cpp`、`pose_estimate`、README 的
   延迟/标定/数据。目标是理解工程完整度和 165 ms 发弹延迟。
4. **上交 `CVRM2021-sjtu` + 交龙博客调参手册**：看 `PredictorAdaptiveEKF`、
   五层门控、延迟表。目标是理解“参数有物理意义”。
5. **武科大 `estimation.md`**：只在要做旋转靶/整车估计时看；
   这是数学量最大的一份，不要作为入门第一份。

---

## 3. 为什么移动靶会掉命中率

### 3.1 总延迟链

真实机器人上，从“图像曝光”到“子弹命中”是一整条延迟链。一个被多支队伍引用的
工程估算（[pcpengchang/vision-code](https://github.com/pcpengchang/vision-code)）：

| 环节                | 典型耗时                          | 备注       |
| ------------------- | ---------------------------------:| ---------- |
| 相机曝光            | 3–8 ms                            | 常被忽略   |
| 装甲板检测          | 传统视觉 1–3 ms；神经网络 5–20 ms | 与硬件有关 |
| PnP / 测距          | ≈1 ms                             |            |
| 串口（收 IMU）      | 3–15 ms                           | 抖动大     |
| 串口（发指令）      | 3–15 ms                           | 抖动大     |
| CAN → 电机          | ≈2 ms                             |            |
| 电机响应            | ≈100 ms                           | **重要**   |
| 摩擦轮/发射机构死区 | ≈100 ms                           | 与弹速有关 |
| 弹丸飞行            | 300–700 ms                        | **最大项** |

该文给的结论：端到端可达 **0.5–0.7 s**，其中弹丸飞行至少占 **2/3**。

对本仿真器，数字要重新算：

```text
静止/平移靶距离 ≈ 2.8 m，弹速 25 m/s
t_flight ≈ 0.11 s
图像年龄 age ≈ 20–40 ms（实测打印）
总提前时间 ≈ age + t_flight ≈ 0.14 s
```

平移靶峰值速度：

```text
v_max = A * 2π / T = 0.5 * 2π / 4 ≈ 0.785 m/s
提前量 ≈ 0.785 * 0.14 ≈ 0.11 m
```

而命中模块横向半宽约 6.75 cm，加弹丸半径约 0.85 cm，容差约 **±7.6 cm**。
**不补提前量，峰值附近 11 cm 的偏差已经超出容差**，这就是移动靶命中率下降的直接原因。

### 3.2 单装甲板模型的“超调”

如果只把装甲板当成一个带速度的点做线性外推：

```text
p_aim = p_armor + v_armor * t
```

对旋转靶，`v_armor` 是切向速度，外推会**离开圆周**，跑到车体外；
在装甲板切换的瞬间，观测位置会从一个板跳到另一块板，速度方向突变，
线性模型会产生很大的预测跳变。

多支队伍的描述：

- [tup-vision-2023-based / armor_processor](https://index.rosdabbler.com/p/armor_processor/)：
  “从小陀螺的整车中心运动状态建模（只有平动），可规避对单个装甲板预测出现超调的问题”。
- [深大 RobotPilots HERO](https://git.envs.net/mind-dance/HERO/raw/branch/main/README.md)：
  “直线运动模型在小陀螺下易使自瞄预测超出车体范围，导致命中率大降”。

所以旋转靶需要**整车模型**；平移靶用单目标 + 速度也能工作，但装甲板切换时同样要小心。

### 3.3 云台动态

真实云台不是“发角度就瞬间到位”：

- 电机响应约 100 ms；
- 摩擦轮发射机构还有约 100 ms 死区；
- 云台有最大角速度、最大角加速度（`a_max = τ_max / J`）；
- 大角度切换时，简单“发目标角”会滞后或过冲。

因此高性能队伍会做**云台轨迹规划**，而不只是给一个目标角：

- 同济 SuperPower：把问题写成“云台轨迹”和“射击轨迹”的重合度，用速度/加速度前馈 + 隐式 QP（TinyMPC，求解 <1 ms）；
- 装甲板切换前“提前减速”，避免目标角不连续导致的超调；
- 用 `yaw_shoot(t) = yaw_target(t + t_fly)` 定义射击轨迹，规划器去追这条未来轨迹。

本仿真器的云台是 2.5 rad/s、50 ms 级响应，比真实机器人快，但
“目标角突变时云台追不上”这个问题仍然存在，尤其换靶/换装甲板时。

### 3.4 开火时机

移动靶不是“瞄准了就一直能中”。真实系统里：

- 按下开火到子弹真正出膛有**发弹延迟**（[HUST 2024](https://github.com/HUSTLYRM/HUST_HeroAim_2024) 实测平均 **165 ms**）；
- 云台在这段时间里还在动；
- 如果开火瞬间的“计划云台角”和“射击轨迹”差超过半个装甲板，这一发大概率不中。

主流做法是**开火门控**：

- 同济：比较 `t_fire` 时刻的射击轨迹和规划云台轨迹，误差在**半个装甲板**以内才开火；
- HUST 2024：发弹延迟 + 弹丸飞行 + 装甲旋转时间一起算，专门打“下一块转过来的装甲板”；
- 多支队伍：装甲板跳变/目标丢失时禁射（[SHtech_auto_aim](https://github.com/Astra-Whale/SHtech_auto_aim) 的 `armor_jump_interval` 就是干这个的，虽然该仓库这个参数有已知 bug）。

### 3.5 装甲板切换、丢帧、灯光闪烁

- 子弹命中装甲板时 LED 会闪，检测可能短暂丢失。pcpengchang 的做法是：统计“闪灯最多持续几帧”，
  设一个略大的阈值（示例 **8 帧**），阈值内用上一帧有效信息继续预测，超过才报丢失。
- 装甲板切换时，观测位置会跳变；如果直接进滤波器，会把速度估计带飞。
  很多队伍在切换时**只重置角度/位置，不重置整车速度和 yaw 角速度**（tup 的整车模型就是这么做的）。

### 3.6 自身运动

如果机器人一边移动一边射击，目标相对云台的位置还会受底盘运动影响。
同济 sp_vision_25 的文档明确说：**自身运动补偿尚未实现**，是后续工作。
这也是“移动中命中率显著降低”的另一个可能原因——先确认是目标在动，还是自己在动。

---

## 4. 分模块拆解：他们具体怎么解决

### 4.1 时间同步与延迟预算

移动靶预测的第一个前提是：**知道这张图是什么时候的**。

- 国防科大：相机触发 + 时间戳，把图像、云台角、IMU 对齐；视觉和电控**共同**承担预测，
  电控用“系统延迟 + 弹丸飞行时间”调整状态转移时间。
- pcpengchang：控制器触发相机，记录时间戳和云台角；视觉返回时带上原始时间戳；
  控制器测出实际耗时，再把状态转移推进相应时间；IMU 500 Hz–1 kHz，视觉 100–200 Hz，
  按图像时间戳找最近的 IMU 四元数。
- 同济/Jit：推理时间实测，其余传输/通信/控制延迟合并成一个约 15 ms 的可调偏移；
  发弹延迟不放进轨迹提前量，而是放进开火门控。

**要点**：不要用“收到图像的系统时间”当图像时刻；要用曝光/采集时间戳，
否则云台一动，静止目标会被算成在动。

### 4.2 状态估计：从单装甲板到整车

| 方案              | 状态                                                          | 适用                  |
| ----------------- | ------------------------------------------------------------- | --------------------- |
| 单装甲板 CV/CA KF | `[p, v]` 或 `[p, v, a]`                                       | 平移靶、简单场景      |
| 单装甲板 yaw KF   | 装甲相对角度/角速度                                           | 小陀螺但不想上整车    |
| 整车 EKF（tup）   | `[x_c, y_c, z_c, r, θ, ω]`，观测 `[x,y,z,θ]`                  | 旋转靶、装甲切换      |
| 整车 ESKF（WUST） | 13 维：车心位置/速度、SO(3)、`v_yaw`、`log r1/log r2`、高度差 | 高精度、多板/灯条融合 |
| 整车 + IMM/Singer | 多模型混合                                                    | 机动/匀速切换、升降速 |

tup 的整车模型（[armor_processor](https://index.rosdabbler.com/p/armor_processor/)）：

```text
x = x_c + r * sin(ωt + θ)
y = y_c - r * cos(ωt + θ)
z = z_c
状态: [x_c, y_c, z_c, r, θ, ω]
观测: [x, y, z, θ]
```

WUST 的 13 维误差状态（[estimation.md](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)）：

```text
x = [cx, vcx, cy, vcy, cz, vcz,
     rot_z, vyaw, log_r1, log_r2, h, rot_y, rot_x]^T
```

- 平移用匀速模型，姿态用 SO(3) 右乘误差；
- 装甲板按 `θ_i = i * 2π / armor_num` 生成，半径 `exp(log_r)`；
- 同时把每块装甲、每根灯条、深度观测堆进一次多观测更新；
- 单板时加“左右灯条深度差”约束，解决平面 PnP 的深度歧义。

**为什么整车模型能提高移动靶命中率**：它把“装甲板在圆周上跳”变成“车心在平移 + 车在转”，
预测时不会因为某块板突然消失而把速度估计带飞；换板时只重置角度，不重置车心速度。

### 4.3 预测：超前时间怎么算

通用形式：

```text
t_total = t_图像年龄 + t_处理 + t_通信 + t_云台响应 + t_飞行
p_aim   = p_target(t + t_total)
```

平移目标（CV）：

```text
p_aim = p + v * t_total
```

旋转目标（整车）：

```text
yaw_pred = yaw + ω * t_total
p_armor_pred = p_center + R(yaw_pred) * offset_armor
```

`t_total` 里的 `t_飞行` 又依赖 `p_aim`，所以要迭代：

```text
t_flight = |p_aim - p_muzzle| / bullet_speed   // 初值
重复 2~3 次:
    p_aim = p_target + v_target * (t_age + t_flight)
    用 p_aim 解弹道，得到新的 t_flight
```

同济的“轨迹视角”把这个思想推到控制层：

```text
yaw_shoot(t) = yaw_target(t + t_fly)
```

不是“现在对准目标”，而是“让云台未来某一时刻的指向，与子弹到达时目标的位置重合”。

### 4.4 弹道补偿

- 真实弹丸有空气阻力，没有通用解析解。常见做法：
  - 只考虑重力（抛物线）：`z = v0 t sinθ - 0.5 g t²`；
  - 重力 + 水平阻力：`f = CρS v²/2`，迭代 10–20 次修正落点
    （[SolveTrajectory](https://github.com/CodeAlanqian/SolveTrajectory)：3.2 g、16.8 mm、C=0.47、ρ=1.293/1.169 kg/m³，k1≈0.038）；
  - 重力 + 阻力 + 目标运动：`rm-controls` 的 `BulletSolver` 用时间步进/迭代，参数含阻力系数、`delay`、`dt`；
  - HUST 2024：重力 + 空气阻力 + Newton 迭代求 pitch，42 mm 弹丸、15–16 m/s。
- **本仿真器**：`[projectile.aerodynamics] enabled = false`，弹道就是真空抛物线。
  所以第五讲**不要**引入阻力模型；真空抛物线 + 枪口偏移 + 弹速反馈就够了。

### 4.5 云台轨迹规划/前馈

- 同济：`a_max = τ_max / J`，在加速度约束下规划未来一段云台轨迹；隐式 QP（TinyMPC，<1 ms）；
  换板前提前减速，用五次多项式过渡。
- 开火门控依赖规划器：在 `t_fire` 时刻比较射击轨迹与规划轨迹，误差 < 半个装甲板才开火。
- 对普通队伍，至少可以做：
  - 速度前馈：把目标角速度乘以一个系数加到云台指令上；
  - 加速度限幅；
  - 换板/换靶时先减速再切，不要瞬间跳目标角。

本仿真器的云台是位置/角度接口 + 2.5 rad/s 限速，做不了力矩级 MPC；
但“开火门控 + 换靶后等待收敛”仍然有效。

### 4.6 开火门控

这是移动靶命中率提升最“便宜”的一招：

- 同济：误差 < **半个装甲板**才开火；
- HUST 2024：把发弹延迟（165 ms）+ 飞行时间 + 装甲旋转时间一起算，打“下一块板”；
- SHtech：装甲板跳变窗口内禁射（`armor_jump_interval`）；
- pcpengchang：命中闪灯/丢帧 **8 帧**内继续用上一帧信息，超过才报丢失；
- 多队：目标丢失、速度方向突变、角度超限时**宁可不发**，不要发一个错角度。

### 4.7 工程细节

- 参数运行时热更新（julyfun），方便调延迟/增益；
- 预测效果评价器（FaterYU）：记录预测位置和实际位置的误差，用来调 `t_total`；
- 图像时间戳 + IMU 插值（pcpengchang、国防科大）；
- 自身运动补偿（同济列为后续工作）；
- 命中反馈/闪灯导致丢帧（pcpengchang）。

---

## 5. 共性结论（按对命中率的收益排序）

1. **整车状态估计**：旋转靶/装甲切换必须；平移靶也能减少换板跳变。
2. **总延迟预算 + 时间戳对齐**：先量清楚每一段延迟，再谈预测；图像时间戳是关键。
3. **开火门控**：误差超过半个装甲板、换板、丢帧、目标丢失时宁可不发；这一条最便宜、收益大。
4. **弹道迭代 + 枪口偏移 + 弹速反馈**：静止靶的厘米级精度靠它。
5. **云台轨迹规划/前馈/提前减速**：真实机器人 100 ms 级响应下必须；本仿真可先做简化版。
6. **装甲切换/丢帧处理**：闪灯 8 帧、换板只重置角度、目标丢失状态机。
7. **自身运动补偿**：移动射击的最后一块拼图；多数开源也还没完全解决。
8. **开火窗口占比**：高射速队伍（中科大 18 发/s、同济 30–40%）把“单发准不准”
   变成“有多少时间允许开火”；门控不是少开火，而是把开火集中到能中的窗口里。

---

## 6. 对第五讲的具体落地

### 6.1 本仓库现状

- 阶段二静止靶：`155 发 / 153 中 / 98.71%`，弹道数值正确：
  `phi ≈ -2.40°`、`t_flight ≈ 0.111 s`、`drop ≈ 60.4 mm`、`pitch ≈ -27.40°`。
- 45 s 实弹 trace：`367/368` 发命中装甲，唯一一发是**仿真器重启后的第一发**打在车体上
  （瞄准/跟踪还没收敛）；稳定段基本 100%。
- 结论：静止靶的 2 发未中更像是**开火时机/收敛门控**问题（跟踪或云台尚未收敛时开了火），
  不是弹道公式问题；移动靶则还缺**提前量**（阶段三）。

### 6.2 阶段三：平移靶最小实现

在现有 `lesson05_aiming` 里：

```text
age = Clock::now() - timestamp
p_muzzle = target.position - muzzle_offset
t_flight ≈ |p_muzzle| / bullet_speed      // 初值
重复 2~3 次:
    p_aim = p_muzzle + target.velocity * (age + t_flight)
    用 p_aim 解真空抛物线，得到新的 t_flight
yaw/pitch 从最终的 p_aim 求
```

注意：

- 提前量必须在**世界系**做，不能在云台/相机系做；
- `age` 用 `steady_clock`，不能用系统时间；
- `target.velocity` 必须是世界系速度；
- 迭代时不要把 `v*t` 重复累加（每轮从原始 `p_muzzle` 重新算）。

预期数字（平移靶 `A=0.5 m, T=4 s`）：

```text
v_max ≈ 0.785 m/s
t_total ≈ 0.14 s
提前量 ≈ 0.11 m
```

不补提前量，速度峰值附近约 11 cm 偏差 > ±7.6 cm 容差，会明显脱靶；
补上后应能明显回升。

### 6.3 阶段四：门控

建议顺序：

1. 输入门控：`bullet_speed` 有限且 >0；`position/velocity` 全部有限；
2. 距离门控：`0.3 m < d < 15 m`；
3. 弹道门控：判别式 <0 返回无解；
4. 角度门控：`|command.pitch| ≤ 45°`；
5. **开火门控**：
   - 连续 N 帧（例如 5 帧）有有效解；
   - `age` 小于阈值（例如 100 ms）；
   - 目标速度没有突变（换板/换靶）；
   - 预测的射击角与当前云台角误差 < 半个装甲板（本仿真可以先简化为“速度稳定 + 连续帧”）。
6. 失败一律返回 `Command{}`，不要保留上一帧。

### 6.4 如果要打旋转靶

需要把第四讲的输出从“单装甲板位置/速度”升级为整车状态：

```text
车心位置 + 速度 + yaw + yaw 角速度 + 装甲半径
```

然后：

```text
yaw_pred = yaw + ω * t_total
p_armor_pred = p_center + R(yaw_pred) * armor_offset
```

换板时只重置角度，不重置车心速度；开火门控在换板窗口内禁射。
这部分可以照 WUST 的 ESKF 或 tup 的整车 EKF 实现；本讲当前接口不够，需要先改第四讲。

### 6.5 本仿真器不要照搬的地方

- **不要加空气阻力**：`config.toml` 里 `aerodynamics.enabled = false`；真空抛物线是精确解。
- **不要照搬 100 ms 电机延迟**：仿真云台 2.5 rad/s，响应快；主导延迟是图像年龄 + 飞行时间。
- **不要照搬串口/发弹延迟**：仿真通过 ROS 话题发指令，发弹由仿真器立即处理（有 0.05 s 冷却）；
  开火门控可以先按“连续有效帧 + 角度误差”做。
- **不要用真实机器人的命中率数字当目标**：本仿真靶距 2.8 m、命中模块 135×125 mm、无阻力，
  静止靶接近 100%，平移靶补提前量后也应很高；真实赛场 30–40% 是不同条件。

### 6.6 验证方法

- 静止靶：`training_scores.json` 的 `shots/hits/accuracy`；开火门控后应接近 100%。
- 平移靶：`F6` 切换，`F7` 计分，`F9` 导出；记录补提前量前后的 accuracy。
- 打印 `age / t_flight / drop / p_aim / yaw / pitch`，和 `p_world` 真值对账。
- 如果平移靶命中率仍低，先看：
  1. `age` 是否用错时钟；
  2. 提前量是否在世界系；
  3. `t_flight` 迭代是否把 `v*t` 重复累加；
  4. 开火时云台是否还在换靶/收敛。

### 6.7 强队做法 → 本项目映射

| 强队做法            | 出处                             | 本项目对应                                          | 现在做吗                         |
| ------------------- | -------------------------------- | --------------------------------------------------- | -------------------------------- |
| 时间戳 + 总延迟预算 | SJTU CVRM、HUST 2024             | `age = now - timestamp`；`t_total = age + t_flight` | **做**（阶段三）                 |
| 角度误差开火门控    | 同济半板、SJTU `*_AIM_MAX_ERROR` | 预测 `t_fire` 角 vs 当前云台角，超阈值禁射          | **做**（阶段四）                 |
| 目标保持/防抖       | SJTU 0.02 s、HUST 防抖缓冲       | 当前静止死区 + 连续有效帧                           | **已做**，可再加换靶禁射         |
| 弹道迭代 + 枪口偏移 | 几乎所有队                       | 真空抛物线 + `muzzle_offset` + 弹速反馈             | **做**（阶段二/三）              |
| 整车 EKF/ESKF       | 同济、WUST、TUP                  | 第四讲输出改为车心 + yaw + ω + 半径                 | 旋转靶再做                       |
| 反陀螺区间法/回退   | 深大 HERO、SJTU 2021             | 过渡方案                                            | 不建议；直接上整车模型           |
| 云台轨迹规划/MPC    | 同济 TinyMPC                     | 仿真云台位置接口 + 2.5 rad/s                        | **不做**；用“换靶后等待收敛”代替 |
| 空气阻力/Newton     | HUST 2024、SolveTrajectory       | 仿真真空                                            | **不做**                         |
| 模块化四段/插件     | 华南理工 RMVL、深大 RP-26        | `lesson05_aiming` 内部拆纯函数                      | 可做，别过度设计                 |

---

## 7. 参考资料

### 赛事与排名

- 2024 全国赛冠军（上海交大交龙）：
  [上海交大新闻网](https://news.sjtu.edu.cn/jdyw/20240813/201046.html)
- 2025 全国赛冠军（上海交大交龙，四冠）：
  [中国新闻网](https://www.chinanews.com/sh/2025/08-03/10458610.shtml)
- 2025 全国八强/同济 SuperPower：
  [同济战报](https://mp.weixin.qq.com/s?__biz=MzA3NjQ5NTc4MA==&mid=2650207311&idx=1&sn=4d467ed11462091e028680448d82f6e7)
- 2025 全国六强/大连理工凌BUG：
  [大工创新学院](https://chuangxin.dlut.edu.cn/info/1017/14766.htm)
- 2024 机器人竞技奖获奖名单：
  [RoboMaster 官方](https://www.robomaster.com/zh-CN/resource/pages/announcement/1761)
- 2024 全国八强/南昌大学 Passion：
  [南昌大学报道](https://mp.weixin.qq.com/s?__biz=MzIxMzIyNTgwMQ==&mid=2650037698&idx=1&sn=3e12ea61b630a23d07d6d746664b70ff)
- 2024 全国八强/中国石油大学（华东）RPS：
  [石大新闻网](https://auto.upc.edu.cn/2024/0827/c17295a438272/page.htm)
- 2025 全国亚军/中国科大 RoboWalker：
  [中科大教务处](https://www.teach.ustc.edu.cn/notice/notice-info/19377.html)

### 高校/队伍仓库

- 同济 SuperPower：
  [sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)、
  [Jit-CR/sp25-nuc](https://github.com/Jit-CR/sp25-nuc)、
  [2025 自瞄开源帖 BBS 803315](https://bbs.robomaster.com/article/803315)
- 上海交大交龙：
  [CVRM2021-sjtu](https://github.com/Butterfly-Dreaming/CVRM2021-sjtu)、
  [SJTU-RM-CV-2019](https://github.com/Romitavia/SJTU-RM-CV-2019)、
  [rm.cv.fans](https://github.com/julyfun/rm.cv.fans)、
  [SJTU-RoboMaster-Team/rm_auto_aim](https://github.com/SJTU-RoboMaster-Team/rm_auto_aim)、
  [官方视觉博客](https://sjtu-robomaster-team.github.io/)、
  [CVRM 使用说明](https://sjtu-robomaster-team.github.io/aimer_readme/)、
  [rm.cv.std 调参](https://sjtu-robomaster-team.github.io/rm-cv-std-how-to-adjust-parameters/)、
  [反陀螺/弹道校正 PPT](https://sjtu-robomaster-team.github.io/antitop/)
- 华南理工 华南虎：
  [RMVL 文档](https://cv-rmvl.github.io/docs/1.1.1/d1/dfb/intro.html)、
  [cv-rmvl/rmvl](https://github.com/cv-rmvl/rmvl)、
  [GyroPredictor API](https://cv-rmvl.github.io/docs/2.1.0/d4/d7b/classrm_1_1GyroPredictor.html)、
  [ArmorPredictor::Info](https://cv-rmvl.github.io/docs/2.4.0/d6/d96/structrm_1_1ArmorPredictor_1_1Info.html)、
  [scutrobotlab/23AutoEngineer](https://github.com/scutrobotlab/23AutoEngineer)
- 华中科技 狼牙：
  [HUST_HeroAim_2024](https://github.com/HUSTLYRM/HUST_HeroAim_2024)、
  [HUST_HeroAim_2023](https://github.com/HUSTLYRM/HUST_HeroAim_2023)、
  [XianMengxi/AutoAim_HUST](https://github.com/XianMengxi/AutoAim_HUST)、
  [2022 开源帖 BBS 9127](https://bbs.robomaster.com/article/9127)、
  [2024 英雄视觉帖 BBS 41998](https://bbs.robomaster.com/article/41998)
- 东北大学 TDT：
  [2024 雷达](https://github.com/T-DT-Algorithm-2024/T-DT-2024-Radar)、
  [2025 雷达](https://github.com/T-DT-Algorithm-2025/T-DT_Radar)、
  [2026 哨兵定位](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit)、
  [2025 雷达开源帖 BBS 803954](https://bbs.robomaster.com/article/803954)
- 中国科大 RoboWalker：
  [2025 哨兵算法/技术报告 BBS 803727](https://bbs.robomaster.com/article/803727)、
  [2025 哨兵导航 BBS 803740](https://bbs.robomaster.com/article/803740)、
  [Batch-LIWO](https://github.com/ZhangHaopeng-Dino/Batch-LIWO)
- 浙江大学 Hello World：
  [2026 能量机关开源 BBS 1938210](https://bbs.robomaster.com/article/1938210)
- 深圳大学 RobotPilots：
  [RP-26AutoAim-Frame](https://github.com/SZURPVision/RP-26AutoAim-Frame)、
  [RP-26Rune](https://github.com/SZURPVision/RP-26Rune)、
  [RP24 检测模型](https://github.com/broalantaps/RobotDetectionModel)、
  [2026 自瞄框架帖 BBS 1939253](https://bbs.robomaster.com/article/1939253)、
  [HERO 反陀螺](https://git.envs.net/mind-dance/HERO/raw/branch/main/README.md)
- 中国石油大学（华东）RPS：
  [auto_aim_rps26](https://github.com/aiyo472/auto_aim_rps26)
- 西安电子科大 IRobot：
  [RM2022-Infantry-Vision](https://github.com/SanZoom/RM2022-Infantry-Vision)、
  [2022 开源帖 BBS 9098](https://bbs.robomaster.com/article/9098)
- 武汉科技大学：
  [awakening](https://github.com/WUST-RM/awakening)、
  [状态估计文档](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)
- 上海科技大学：
  [SHtech_auto_aim](https://github.com/Astra-Whale/SHtech_auto_aim)
- 沈航 TUP：
  [tup-vision-2023-based](https://github.com/tup-robomaster/tup-vision-2023-based)、
  [armor_processor 文档](https://index.rosdabbler.com/p/armor_processor/)
- 华南师大 PIONEER：
  [FaterYU/rm_auto_aim](https://github.com/FaterYU/rm_auto_aim)、
  [2024 视觉算法帖 BBS 9665](https://bbs.robomaster.com/article/9665)
- 中南大学 FYT：
  [FYT2024_vision](https://github.com/HYL0924/FYT2024_vision)
- 国防科技大学：
  [RM2022 装甲板跟踪击打方案 BBS 8998](https://bbs.robomaster.com/article/8998)、
  [ArmorPredict](https://github.com/djfijj/ArmorPredict)
- 大连理工 凌BUG：
  [openvino-robomaster](https://github.com/Len-Li/openvino-robomaster)、
  [2024 有控飞镖 BBS 54237](https://bbs.robomaster.com/article/54237)
- 西北工业大学 RM2024 反陀螺/能量机关：
  [算法开源专栏 BBS 4577](https://bbs.robomaster.com/wiki/4577/)
- 仲恺 奇点：
  [QD_Vision2026](https://github.com/NOMANE-0/QD_Vision2026)、
  [2026 自瞄开源帖 BBS 1938357](https://bbs.robomaster.com/article/1938357)
- 浙师大 浙狮：
  [2025 视觉开源帖 BBS 760845](https://bbs.robomaster.com/article/760845)

### 官方文档/技术报告/论坛帖

- [RoboMaster 算法开源专栏](https://bbs.robomaster.com/wiki/4577/)
- [上海交大交龙 2019 步兵视觉开源 BBS 6367](https://bbs.robomaster.com/article/6367)
- [同济 2025 自瞄开源 BBS 803315](https://bbs.robomaster.com/article/803315)
- [深大 2026 自瞄框架 BBS 1939253](https://bbs.robomaster.com/article/1939253)
- [中科大 2025 哨兵 BBS 803727](https://bbs.robomaster.com/article/803727)
- [东北大学 2025 雷达 BBS 803954](https://bbs.robomaster.com/article/803954)
- [浙大 2026 打符 BBS 1938210](https://bbs.robomaster.com/article/1938210)

### 社区/通用参考

- [FaterYU/rm_auto_aim](https://github.com/FaterYU/rm_auto_aim)
- [julyfun/rm.cv.fans](https://github.com/julyfun/rm.cv.fans)
- [pcpengchang/vision-code](https://github.com/pcpengchang/vision-code)（延迟预算表、反陀螺、丢帧）
- [CodeAlanqian/SolveTrajectory](https://github.com/CodeAlanqian/SolveTrajectory)（空气阻力弹道）
- [rm-controls BulletSolver](https://deepwiki.com/rm-controls/rm_controllers/2-gimbal-controllers)
- 古月居《RoboMaster视觉教程（10）目标预测》：
  [链接](https://guyuehome.com/detail?id=1825476120040796162)
- CSDN《RM-目标预测--卡尔曼滤波》：
  [链接](https://blog.csdn.net/fjn110/article/details/124783421)

### 论文

- 哈尔滨工程大学《基于卡尔曼滤波的目标识别跟踪与射击系统设计》：
  [期刊页](https://bzxb.cqut.edu.cn/paperinfo.aspx?paperid=10633)，
  [DOI](https://www.sciengine.com/JOEE/doi/10.11809/bqzbgcxb2022.11.041)
- 河北科技大学学报相关装甲跟踪论文（JPDA/CKF/InEKF 对比）：
  [PDF](https://keji.hebust.edu.cn/hbgykj/article/pdf/k202605008)

---

## 8. 一句话总结

强队开源自瞄给出的不是某个“神奇滤波器”，而是一条可验证的链：
**时间戳/延迟预算 → 目标状态与关联 → 弹道/预测 → 云台轨迹/门控 → 开火**。

对本项目：平移靶先把 `age + t_flight` 和“角度误差门控”做对；
旋转靶再上整车模型；当代冠军的完整代码没有公开，
真正值得照着读的是同济 `sp_vision_25`、华南理工 `RMVL`、
华科 `HUST_HeroAim_2024`、上交 `CVRM2021-sjtu` 和武科大 `awakening`。
