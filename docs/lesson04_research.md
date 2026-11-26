# 第四讲开源调研

> 目标：对比其他学校的 PnP / 跟踪 / 选板方案，说明本实现借鉴了什么、没做什么。
> 调研日期：2026-11-22。

---

## 项目 A：rm_vision / rm_auto_aim（华南师范大学 PIONEER）

- 链接：
  - `https://github.com/chenjunnn/rm_vision`
  - `https://github.com/chenjunnn/rm_auto_aim`
  - 2024 维护分支：`https://github.com/FaterYU/rm_auto_aim`
- 协议：MIT；ROS2 Humble。

**PnP 方案**

- 传统视觉：二值化 → 灯条检测 → 装甲板配对 → 数字识别；
- 对装甲板四个角点做 `solvePnP`；
- 用重投影误差/几何约束筛选解，部分实现会结合激光测距调参；
- 装甲尺寸按小/大装甲配置。

**跟踪方案**

- EKF，状态量包含装甲板中心位置、yaw、平移速度、yaw 角速度、装甲板半径等；
- 把“整车旋转 + 装甲板绕车中心分布”建模进状态，因此能预测旋转靶的下一个装甲板；
- Q 矩阵对平移和旋转参数分别建模。

**选板/换板**

- 多目标跟踪 + 装甲板切换逻辑；
- 结合跟踪状态、距离、角度和开火策略选择目标；
- 有“暂时丢失/彻底丢失”的状态机。

**我借鉴了什么**

- PnP + 重投影误差筛选；
- 卡尔曼状态机（第一帧只记录、第二帧初始化、丢失超时重置）；
- 最近邻数据关联 + 丢失 fail closed；
- 对旋转靶保持同一块板、避免来回跳。

**我没做什么**

- 没有把 yaw / 半径 / 角速度放进状态，只做平移匀速模型；
- 没有数字识别和多目标全局管理；
- 没有弹道补偿（第五讲再做）。

---

## 项目 B：WUST-RM/awakening

- 链接：`https://github.com/WUST-RM/awakening`
- 文档：`docs/algorithm/estimation.md`

**PnP 方案**

- PnP 只作为观测，不作为最终状态；
- 用整车结构先验（装甲板半径、高度差、yaw）生成各装甲板/灯条的预测，再和图像观测关联。

**跟踪方案**

- “整车级”误差状态 EKF：
  - 车体中心位置、速度；
  - SO(3) 姿态、yaw 角速度；
  - 装甲板半径（对数形式）、高度差等；
- 把旋转靶的多个装甲板作为一个整体建模，而不是只跟当前一块板。

**选板/换板**

- 用结构先验和观测做关联；
- 对多块装甲板的几何关系建模，换板时状态连续。

**我借鉴了什么**

- “跟踪的是整车，不只是当前装甲板”的思路；
- 用预测位置做数据关联，而不是只靠置信度；
- 状态量要有明确物理意义，参数可解释。

**我没做什么**

- 本讲只要求单目标、匀速模型，所以没有上整车 EKF；
- 没有 SO(3) 姿态和半径状态；
- 这是后续升级方向：把 `[p, v]` 扩展为 `[p, v, yaw, yaw_rate, r]`。

---

## 项目 C：HYL0924/FYT2024_vision（中南大学 FYT）

- 链接：`https://github.com/HYL0924/FYT2024_vision`

**特点**

- 基于 rm_vision 扩展；
- 重写 PnP 选解逻辑；
- 把解算放到定时器回调，固定频率；
- 增加能量机关、哨兵定位、导航等模块。

**我借鉴了什么**

- PnP 多解/异常解要筛选，不能只看一个 `tvec`；
- 解算频率和时间戳要稳定，`dt` 异常要处理。

**我没做什么**

- 没有做多解 `solvePnPGeneric` 的完整枚举；
- 本实现用 IPPE + 重投影筛选，失败再回退迭代法，够当前场景用。

---

## 项目 D：Jacob123-p/PlugYourRM

- 链接：`https://github.com/Jacob123-p/PlugYourRM`

**特点**

- Python 可插拔自瞄跟踪器仿真系统；
- 拆成 PnP 位姿解算 / 跟踪器（EKF、多目标关联、选板）/ 弹道解算三层；
- 适合教学和对比不同跟踪器。

**我借鉴了什么**

- 分层思路：PnP、跟踪、可视化/弹道分开；
- 用仿真 ground truth 评估误差；
- 跟踪器输出和可视化数据分离（本讲把预测框数据放在 `TrackingState`，不污染 `Target`）。

**我没做什么**

- 没有做可插拔跟踪器框架；
- 没有多目标关联。

---

## 对比表

| 项目 | PnP | 跟踪 | 选板 | 优点 | 缺点 |
|---|---|---|---|---|---|
| rm_vision / rm_auto_aim | solvePnP + 重投影/几何筛选 | EKF，含 yaw/半径/角速度 | 多目标 + 状态机 | 工程完整、ROS2 生态好 | 状态多、参数多，入门门槛高 |
| awakening | PnP 作观测 + 结构先验 | 整车级 EKF（SO(3)、半径） | 结构先验关联 | 旋转靶建模强 | 数学复杂，调试成本高 |
| FYT2024_vision | 重写 PnP 选解 | 基于 rm_vision | 扩展多模块 | 选解稳、频率固定 | 依赖较多 |
| PlugYourRM | 分层 PnP | 可插拔 EKF | 多目标关联 | 适合教学对比 | Python，实时性有限 |
| **本实现** | IPPE + 重投影筛选 | **线性卡尔曼，匀速模型 [p,v]** | **最近邻 + 门限 + 面积首帧** | 简单、可解释、易验收 | 无 yaw/半径，旋转靶一般 |

---

## 我的选择

**采用：**

- PnP：`cv::solvePnP(..., SOLVEPNP_IPPE)`，失败回退迭代法；重投影误差 > 5 px 丢弃；
- 坐标：相机 → 云台（含相机安装偏移）→ 模型 → map → 世界；
- 跟踪：6 维线性卡尔曼 `[p, v]`，匀速模型；两帧初始化速度；
- 关联：第一帧最大面积，之后最近邻 + 0.5 m 门限；
- 预测：世界系 `p_pred = p + v * 0.25`，投影回图像画橙色框；
- 丢失：返回 `nullopt`，0.2 s 超时重置。

**理由：**

- 任务要求“匀速模型（或 Kalman/EKF）”，线性卡尔曼正好匹配；
- 状态量少，每个参数都能解释，答辩时说得清；
- 训练场单目标、平移为主，最近邻足够稳；
- 先把 PnP/坐标/跟踪主链路做对，再考虑 EKF 扩展。

**还没解决 / 后续方向：**

- 旋转靶的 yaw 和换板：需要把 `yaw / yaw_rate / r` 加入状态，做 EKF；
- 多目标全局关联：现在只做最近邻，目标交叉时可能选错；
- 预测框是平移近似，目标姿态变化大时框会偏；
- 通信、电控响应、弹道延迟：第五讲处理；
- 可插拔跟踪器框架：参考 PlugYourRM，把 PnP/跟踪/可视化彻底分层。

---

## 参考链接

- [chenjunnn/rm_vision](https://github.com/chenjunnn/rm_vision)
- [chenjunnn/rm_auto_aim](https://github.com/chenjunnn/rm_auto_aim)
- [WUST-RM/awakening](https://github.com/WUST-RM/awakening)
- [HYL0924/FYT2024_vision](https://github.com/HYL0924/FYT2024_vision)
- [Jacob123-p/PlugYourRM](https://github.com/Jacob123-p/PlugYourRM)
- [tup-robomaster/tup-vision-2023-based](https://github.com/tup-robomaster/tup-vision-2023-based)
