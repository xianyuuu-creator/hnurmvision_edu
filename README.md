# 跃鹿战队算法组二阶段培训与考核

本仓库是面向学员的自瞄教学骨架。

## 学习文档

**零基础主线（推荐先读这一份）**：
[`docs/lesson01_04_zero_basics_handbook.md`](docs/lesson01_04_zero_basics_handbook.md)
—— 从 C++ 语法、工程骨架、第二讲 IO、第三讲检测到第四讲 PnP + 卡尔曼，
每讲都有“输入输出合同 → 先写什么 → 逐段解释 → 为什么 → 验证数字 → 常见错误 → 检查点”。
**第九部分包含前四讲所有源文件的完整代码（带行号）和逐句讲解，可脱离电脑复习。**

深度参考（按需查，不必先读）：

- [`docs/lessons01_03_code_thinking.md`](docs/lessons01_03_code_thinking.md)：前三讲代码思路与设计取舍；
- [`docs/lesson02_03_walkthrough.md`](docs/lesson02_03_walkthrough.md)：第二、三讲逐段讲解；
- [`docs/lesson04_walkthrough_kalman.md`](docs/lesson04_walkthrough_kalman.md)：第四讲实现说明；
- [`docs/lesson04_lab_notes.md`](docs/lesson04_lab_notes.md)：第四讲实测数据；
- [`docs/lesson04_research.md`](docs/lesson04_research.md)：第四讲开源调研；
- [`docs/lesson05_study_plan.md`](docs/lesson05_study_plan.md)：第五讲教练版学习流程（弹道、提前量、25° 安装角与验收）；
- [`docs/lesson05_auto_aim_open_source_analysis.md`](docs/lesson05_auto_aim_open_source_analysis.md)：第五讲强队开源自瞄程序拆解（2024–2026 排名、SJTU/SCUT/Tongji/HUST 等代码级分析、延迟与门控）；
- [`docs/lesson01_05_accuracy_open_source_research.md`](docs/lesson01_05_accuracy_open_source_research.md)：第一到第五讲准确率提升的开源调研与改进路线（主文档）。

## 目录结构

```text
hnurmvision-training/
├── CMakeLists.txt              # 培训主程序构建配置
├── README.md
├── assets/
│   └── models/                 # 神经网络实验材料（当前第三讲未启用）
├── configs/
│   └── simulation.yaml         # 显示、发射许可、相机内参和坐标变换
├── include/
│   ├── lessons.hpp             # 第二至第五讲函数声明
│   ├── tracking_state.hpp      # 第四讲跨帧状态
│   └── types.hpp               # 各讲之间传递的数据类型
├── io/
│   ├── config.cpp/.hpp         # YAML 读取和校验
│   └── io_context.hpp          # 第二讲 IO 状态与四个操作声明
├── lessons/
│   ├── lesson02_io.cpp         # 第二讲：仿真 IO
│   ├── lesson03_detection.cpp  # 第三讲：装甲板检测（传统视觉，旋转角点）
│   ├── lesson04_tracking.cpp   # 第四讲：位姿与跟踪
│   └── lesson05_aiming.cpp     # 第五讲：弹道与瞄准
├── src/
│   └── main.cpp                # 单线程顺序主循环
├── scripts/                    # 构建和启动入口（含 ONNX 转换脚本）
├── docs/                       # 课程讲义和实现说明
└── simulation/
    ├── simulator/              # Bevy 仿真器源码、资产和 config.toml
    ├── ros2/                   # 仿真通信使用的 hnurm_interfaces
    └── tools/                  # 场地生成辅助工具
```

## 编译

### 环境要求

- Ubuntu 22.04
- ROS2 Humble、colcon、ament_cmake
- CMake、支持 C++17 的编译器
- OpenCV、Eigen3、yaml-cpp
- Rustup 和 Rust 1.95.0（只在编译仿真器时需要）

所有命令都在仓库根目录执行。首次使用时先编译主程序及 ROS2 消息，再编译仿真器。

### 1. 编译培训主程序

```bash
./scripts/build_training.sh
```

该脚本依次完成：

1. 编译 `simulation/ros2/hnurm_interfaces`；
2. 配置根目录 CMake 工程；
3. 生成 `build/training`。

### 2. 编译仿真器

```bash
./scripts/build_simulator.sh
```

该脚本会生成教学场地、以 ROS2 特性编译 Bevy 仿真器，并生成：

```text
simulation/simulator/bin/daedalus
```

首次编译时间较长。修改仿真器 Rust 源码、资产生成逻辑或 ROS2 接口后需要重新执行；只修改
`lessons/`、`io/` 或 `src/` 时，重新执行 `build_training.sh`。

## 运行指南

运行时需要两个终端，并且两个终端都位于仓库根目录。

### 终端 1：启动仿真器

```bash
./scripts/run_simulator.sh
```

看到仿真窗口和训练场地后，再启动培训程序。脚本会自动配置 ROS2 环境、
`ROS_DOMAIN_ID=89`、动态库路径和仿真资产路径。

### 终端 2：启动培训程序

```bash
./scripts/run_training.sh
```

该脚本使用 `configs/simulation.yaml` 启动 `build/training`。程序会订阅相机和
云台反馈，用传统视觉检测装甲板，在图像窗口里绘制装甲板四角点和置信度。
按 `q`、`Esc` 或 `Ctrl+C` 退出。


### 退出

- 完成第二讲并显示图像后，在培训图像窗口按 `q` 或 `Esc`；
- 或在对应终端按 `Ctrl+C`；
- 建议先退出培训程序，再关闭仿真器。

### 常用配置

运行配置位于 `configs/simulation.yaml`。当前仓库已完成第二讲 IO、第三讲传统视觉检测、
第四讲 PnP + 卡尔曼跟踪（CA 9 维 + 马氏门控）和第五讲弹道解算/提前量/阶段四门控；
静止靶与平移靶通过验收，旋转靶仍需要整车模型。

- `display`：是否显示培训图像窗口；
- `allow_fire`：是否允许最终发射；演示命中时设为 `true`；
- 相机内参、畸变参数和相机到云台的坐标变换。

仿真场景和靶车由 `simulation/simulator/config.toml` 配置。`[training] enabled=true` 时生成
教学观察车和训练靶，设为 `false` 时回到手动场景。

### 第三讲：传统视觉

当前第三讲使用**传统视觉 + 旋转矩形外侧长边**，不依赖神经网络模型：

- 先按颜色排除红/橙色背景灯条，再用灰度阈值 120 + 3×3 膨胀提取灯条（覆盖 5~6 m 的暗灯条）；
- 轮廓面积/宽高比过滤；
- 两条灯条配对；
- 用 `minAreaRect` 的四个角点先找外侧长边，再排成左上、右上、右下、左下；
- 配对时检查两条灯条的亮度一致性；宽高比 `< 1.5` 的候选丢弃，避免方形亮块和侧视退化；
- 单灯条兜底已移除（它在当前场景会产生误检）。

`assets/models/` 和 `scripts/convert_armor_pose_onnx.py` 保留了之前的
YOLO26n-Pose 实验材料，但**当前 lesson03 不使用**。实验记录和回退原因见
[`docs/lessons01_03_code_thinking.md`](docs/lessons01_03_code_thinking.md)
和 [`assets/models/README.md`](assets/models/README.md)。

### 第四讲：PnP + 卡尔曼跟踪

当前第四讲已经实现：

- 对每块候选装甲板做 `solvePnP`（IPPE），用重投影误差筛选；
- 相机 → 云台（含相机安装偏移）→ 仿真器模型 → map → 讲义世界系的完整坐标变换；
- 6 维线性卡尔曼滤波（匀速模型，状态为位置 + 速度），两帧初始化速度；
- 最近邻数据关联、丢失 0.2 s 后重置、无观测返回 `nullopt`；
- 世界系预测（n 由 `TrackingState::prediction_horizon` 控制，默认 0.25 s，窗口内按 `[` / `]` 调整），画面橙色预测框 + 左下角预测误差；
- PnP 姿态可视化：装甲板中心画 7 cm 局部坐标轴（x 红、y 绿、z 蓝）；
- 终端每 30 帧打印 `tvec`、`p_world`、`v`、重投影误差。

详细说明见 [`docs/lesson04_walkthrough_kalman.md`](docs/lesson04_walkthrough_kalman.md)，
实测数据见 [`docs/lesson04_lab_notes.md`](docs/lesson04_lab_notes.md)，
开源调研见 [`docs/lesson04_research.md`](docs/lesson04_research.md)。

录屏（需要先打开培训窗口）：

```bash
./scripts/record_training.sh lesson04_static.mp4 20
# 在仿真窗口按 F6 切到平移靶后
./scripts/record_training.sh lesson04_translating.mp4 20
```

真值查看（终端 3）：

```bash
python3 scripts/show_ground_truth.py
```

本次生成的录像在 `docs/recordings/`：
`lesson04_final_clean.mp4`（**提交用**：无片头/片尾、无坐标轴，静止靶 + 平移靶直接拼接）、
`lesson04_final.mp4`（旧版，带标题页和坐标轴）、
`lesson04_static_no_axes.mp4`、`lesson04_translating_no_axes.mp4`（分场景无坐标轴版）。
