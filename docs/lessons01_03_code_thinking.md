# 前三讲代码思路：从工程骨架到装甲板检测

> 零基础主线请看 [`lesson01_04_zero_basics_handbook.md`](lesson01_04_zero_basics_handbook.md)。
> 本文保留作为前三讲的深度参考（设计取舍、历史问题、逐段细节）。

> 配套代码：当前仓库工作区（第二讲 `lesson02_io.cpp`、第三讲 `lesson03_detection.cpp` 已实现，第三讲为传统视觉 + 旋转角点；第四、五讲仍是空骨架）。
>
> 配套讲义：`docs/lesson02_03_walkthrough.md` 已经把这两讲的**语法点**逐条讲过。本文不重复语法表，而是回答另外三个问题：
>
> 1. 这段代码是**怎么想出来的**？
> 2. 为什么是这种结构，而不是别的写法？
> 3. 我怎样证明自己已经达到能独立写出、改对、调好的水平？

> 本文描述的是当前工作区版本。代码、行号和参数以后可能变化；发生冲突时，以代码和接口注释为准。

---

## 本次改动总结（2026-11-17）

| 项目 | 本次改动 |
|---|---|
| 第三讲方案 | 从 YOLO26n-Pose 神经网络回退到传统视觉（灰度阈值 + 灯条配对 + 贪心） |
| 角点 | 从 `boundingRect` 轴对齐角点改为 `minAreaRect` 旋转矩形的**外侧角点**；新增 `side_corners()`、`order_quad()`（2026-11-22 改为 `outer_long_edge()`，见下文更新） |
| 误检 | 删除单灯条兜底分支；它在实时画面里把目标两侧灯条误判成额外装甲板 |
| 车号 | `class_id = -1`；`main.cpp` 不再显示错误的 `id`，只显示 `armor 置信度` |
| 构建 | `CMakeLists.txt` 移除 `dnn` 组件，当前构建不依赖神经网络 |
| 神经网络实验 | 3.2 节、`assets/models/`、ONNX 转换脚本保留为实验记录，当前不启用 |
| 验证 | 编译无警告；实时画面 1 块装甲、角点贴合；`frame_000001.jpg` IoU 约 0.928；检测约 1 ms/帧 |

**回退原因**：神经网络在仿真器实时画面里类别在 `B3/BS` 之间跳动，置信度约
`0.10–0.56`，出现漏检和误检；训练/验证集指标正常，说明是实时画面的域差异，
继续调阈值会放大误检。传统视觉 + 旋转角点在当前场景更稳定。

**当前代码阅读顺序**：第 3 章先读 3.3–3.16（传统视觉当前实现）；
3.2 是神经网络实验记录，想了解“为什么换过又回退”时再读。

## 2026-11-22 更新：侧视三角形 + 远距离漏检

| 项目 | 本次改动 |
|---|---|
| 角点选择 | `side_corners()`（按 axis 投影取两端）改为 `outer_long_edge()`：按 `minAreaRect` 环序找外侧长边；`order_quad()` 改为按左右两组排上下 |
| 远距离 | 先按颜色排除红/橙色背景灯条；阈值 `150 → 120`；阈值后加 3×3 膨胀；面积下限 `30 → 20`、高度下限 `10 → 8`；新增亮度一致性和最终宽高比 `>= 1.5` 检查 |
| 验证 | 864 个透视姿态：旧版 11 帧四边形退化 → 新版 0 帧；仿真 5 m/6 m 检出率 0% → 100% |
| 演示 | `docs/images/lesson03_corner_fix.png`、`docs/images/lesson03_live.png` |

**为什么**：装甲板偏航时灯条被压扁，按投影取到的两个点可能落在同一条短边上
（两点相距几像素 → 三角形）；距离变远时灯条灰度降到 130~140，2~3 px 宽的
轮廓还会断成几段，原阈值和面积下限都把真实灯条筛掉了；降低阈值后背景里的
红/橙色灯会配成假装甲板，所以先按颜色排除暖色灯条。详细推导和验证见
`docs/lesson02_03_walkthrough.md` 的第三讲第 6、7 节。

---

## 阅读说明

### 关于“前三讲”的范围

课程讲义从“第二讲”开始编号，仓库里也没有 `lesson01` 文件。为了让“前三讲”完整，本文把第二讲之前必须掌握的工程骨架（构建、配置、类型、主循环）称为**第一讲**：

| 本文的讲次 | 内容 | 对应代码 |
|---|---|---|
| 第一讲 | 工程骨架、配置、类型契约、主循环 | `CMakeLists.txt`、`include/`、`io/config.*`、`src/main.cpp` |
| 第二讲 | 仿真 IO：Open / Read / Write / Close | `io/io_context.hpp`、`lessons/lesson02_io.cpp` |
| 第三讲 | 装甲板检测（传统视觉 + 旋转角点；神经网络实验已回退） | `lessons/lesson03_detection.cpp` |

第四讲（位姿与跟踪）和第五讲（弹道与瞄准）目前仍是空实现，不在本文范围内。

### 怎么读这篇文档

全文建议读三遍，每一遍目标不同：

- **第一遍：建立地图**。只看第 0 章和每章末尾的检查点，知道每一讲负责什么、接缝在哪里。
- **第二遍：对照代码**。按第 1 → 2 → 3 章顺序读，每读一段就打开对应文件，确认自己能解释那一行。
- **第三遍：关掉文档**。按第 5 章的方法和附录 F 的题目，自己从零写一遍；写不出来再回来查。

每章末尾都有**检查点**。检查点不是“看过了”，而是“能在不看书的情况下讲出来 / 写出来 / 验证出来”。做不到就回到对应小节。

### 文档地图

| 章节 | 内容 |
|---|---|
| 第 0 章 | 全局数据流、五条铁律、读代码的五个问题 |
| 第 1 章 | 构建图、配置、类型契约、主循环 |
| 第 2 章 | IO 的 Open / Read / Write / Close、时间对齐、安全门控 |
| 第 3 章 | 传统视觉灯条/配对/旋转角点；神经网络实验记录与回退原因 |
| 第 4 章 | 三讲之间的合同、失败传播、接缝测试、延迟预算 |
| 第 5 章 | 工作方法、调试、参数选择、AI 使用、七天计划 |
| 附录 A–F | 命令、单位表、参数表、代码地图、术语、练习 |

---

# 第 0 章　先建立一张全局地图

## 0.1 一句话概括自瞄程序

> **自瞄程序，就是把“某一时刻相机看到的画面 + 该时刻云台的姿态 + 弹速”，实时地变成“云台应该指向的绝对角度 + 现在是否开火”。**

这句话里有四个关键词，后面所有代码都在处理它们：

| 关键词 | 对应问题 | 代码里的体现 |
|---|---|---|
| 某一时刻 | 图像和姿态必须来自同一时刻 | `SensorData::timestamp`、`header.stamp` |
| 画面 | 像素怎么变成目标 | `lesson03_detection` |
| 姿态 | 相机坐标系怎么变到世界/云台坐标系 | `SensorData::imu_q`、`CameraCalibration` |
| 实时 | 每一帧都要在预算内算完 | 主循环、`read()` 的等待策略、检测耗时 |

## 0.2 五层结构：每一讲只负责一件事

```text
┌──────────────────────────────────────────────────────────────┐
│                         外部世界                              │
│        仿真器（Rust/Bevy） 或 实车相机 + 电控 + 下位机          │
└───────────────┬──────────────────────────────┬───────────────┘
                │ ROS2 Topic                   │ ROS2 Topic
                │ /image_raw                   │ /vision_send_data
                │ /vision_receive_data         │
                ▼                              ▲
┌──────────────────────────────────────────────────────────────┐
│  IO 层（第二讲）                                              │
│  Open / Read / Write / Close                                 │
│  职责：通信、时间对齐、图像/姿态转换、安全门控                  │
└───────────────┬──────────────────────────────▲───────────────┘
                │ SensorData                   │ Command
                ▼                              │
┌──────────────────────────────────────────────────────────────┐
│  检测（第三讲）  image  ──►  std::vector<Armor>               │
│  定位与跟踪（第四讲） Armor + 姿态 + 标定 ──► Target           │
│  弹道与瞄准（第五讲） Target + 弹速 + 时间 ──► Command         │
└──────────────────────────────────────────────────────────────┘
```

这张图最重要的不是“有几层”，而是**箭头的方向**：

- 算法层只认识 `SensorData`、`Armor`、`Target`、`Command` 这些**纯数据类型**；
- 算法层完全不知道数据来自 ROS2、串口、相机 SDK 还是仿真器；
- IO 层完全不知道检测用的是阈值、轮廓还是神经网络。

这就是“解耦”。它的直接好处是：

- 第三讲换成神经网络，只要仍然输出 `std::vector<Armor>`，第四、五讲一行都不用改；
- 从仿真器换到实车，只要 IO 层仍然产出 `SensorData`，算法层一行都不用改；
- 你可以单独测试检测：喂一张图片，看输出角点，不需要启动 ROS2。

## 0.3 五条“铁律”

这五条贯穿前三讲，也是作者写代码时反复检查的东西。

### 铁律 1：单位在边界统一

- ROS2 消息里的角度是**度**；
- 算法内部统一用**弧度**；
- 距离统一用**米**；
- 时间统一用**秒或纳秒**，并且写清楚类型。

所以你会看到 `lesson02_io.cpp` 里有 `kDegToRad`、`kRadToDeg`，而 `Command` 的注释明确写“绝对角使用 rad”。

> 作者习惯：**任何跨模块的数值，都必须能回答“单位是什么”**。回答不了，就是 bug 的种子。

### 铁律 2：坐标系必须写明

同一个点，在不同坐标系里坐标完全不同。仓库里至少出现：

| 坐标系 | 原点/轴向 | 出现在哪里 |
|---|---|---|
| 图像坐标系 | 左上角，u 向右，v 向下 | `Armor::corners` |
| 相机光学坐标系 | x 向右，y 向下，z 向前 | `CameraCalibration`、PnP |
| 云台坐标系 | x 向前，y 向左，z 向上 | `camera_to_gimbal` |
| IMU 稳定/世界参考系 | x 向前，y 向左，z 向上 | `Target::position/velocity`、`Command` 的绝对角 |

`types.hpp` 的注释不是装饰，是接口合同。**换坐标系不是“改一行”，而是要连带改所有使用它的地方。**

### 铁律 3：时间必须对齐

图像是“过去某一瞬间”的画面，姿态也必须是那一瞬间的姿态。如果用“处理完时的姿态”代替“拍摄时的姿态”，云台一转，目标方向就会偏。

讲义里给过一个估算：云台以 2 rad/s 转动，处理一帧 30 ms，角度误差约 0.06 rad ≈ 3.4°；打 3 m 外的目标，横向偏约 18 cm。这已经超过一块小装甲板的宽度。

所以 `read()` 里花了不少代码做时间戳对齐，见第 2 章。

### 铁律 4：内存所有权必须清楚

`cv::Mat` 有一个容易踩的坑：它可以**不拥有**像素内存，只是“包着别人的指针”。

```cpp
const cv::Mat rgb(height, width, CV_8UC3, msg.data.data(), msg.step);
```

这个 `rgb` 不拥有 `msg` 的像素。一旦 `msg` 被释放，`rgb` 就是悬空指针。所以代码在返回前必须：

- `rgb.clone()`：深拷贝；或者
- `cv::cvtColor(rgb, data.image, ...)`：转换的同时分配新内存。

**谁能保证这块内存在什么时候有效？** 这是读任何图像代码时都要问的问题。

### 铁律 5：失败要显式，安全要默认关闭

- 没有输入：返回 `std::nullopt`，不要返回一张空图或全零 `SensorData`；
- 没有检测到装甲板：返回空 `std::vector`，不要返回一个“假装甲”；
- 没有把握控制：`Command::control = false`；
- 不允许开火：IO 层必须拦住，不能只靠算法层自觉。

这叫 **fail closed**（失败时关闭），而不是 **fail open**（失败时继续乱来）。实车上的电机和发射机构不会原谅“我以为不会出问题”。

## 0.4 读代码的五个问题

以后你拿到任何一个函数，先问这五个问题：

1. **输入合同**：参数的类型、单位、坐标系、有效范围是什么？
2. **输出合同**：返回值的类型、单位、坐标系、失败时是什么？
3. **失败表示**：空？`nullopt`？布尔 false？异常？调用方怎么知道？
4. **时间/坐标系**：这个函数内部假设了哪个时间点、哪个坐标系？
5. **内存/生命周期**：谁拥有数据？返回的引用/指针能活多久？

以 `lesson03_detection` 为例：

| 问题 | 答案 |
|---|---|
| 输入合同 | `const cv::Mat&`，`CV_8UC3`，BGR，不可修改 |
| 输出合同 | `vector<Armor>`，角点顺序左上、右上、右下、左下，像素坐标 |
| 失败表示 | 空 `vector` |
| 时间/坐标系 | 图像坐标系，原点左上，不涉及时间 |
| 内存/生命周期 | 输入不拥有；输出值拷贝，调用方拥有 |

能把这五点说清楚，才算“读懂接口”。

---

# 第 1 章　第一讲：工程骨架

## 1.1 第一讲真正解决的问题

第一讲没有算法，但它决定了后面所有算法能不能顺利写出来。它要解决四件事：

| 目标 | 具体表现 | 对应代码 |
|---|---|---|
| **能跑** | 一条命令编译，一条命令启动 | `CMakeLists.txt`、`scripts/build_training.sh` |
| **能看** | 能看到仿真画面、能查 ROS2 话题 | `src/main.cpp`、`ros2 topic` 命令 |
| **能停** | Ctrl+C、q、Esc 都能干净退出 | 信号处理、`close()` |
| **能改** | 改检测不影响 IO，改 IO 不影响算法 | 分层、纯数据类型、静态库 |

很多初学者一上来就写检测，结果编译不过、话题收不到、程序退不出，最后不知道问题出在哪一层。**先把骨架跑通，再往里面填算法**，是作者最想强调的方法。

## 1.2 目录与构建图

```text
hnurmvision_edu/
├── CMakeLists.txt              # 根工程：三个 target
├── configs/simulation.yaml     # 运行配置（静态）
├── include/
│   ├── types.hpp               # 跨讲的数据契约
│   ├── lessons.hpp             # 第三、四、五讲函数声明
│   └── tracking_state.hpp      # 第四讲跨帧状态（目前空）
├── io/
│   ├── config.hpp/.cpp         # YAML -> Config -> CameraCalibration
│   └── io_context.hpp          # 第二讲 IO 状态与四个操作
├── lessons/
│   ├── lesson02_io.cpp         # 第二讲实现
│   ├── lesson03_detection.cpp  # 第三讲实现
│   ├── lesson04_tracking.cpp   # 第四讲骨架
│   └── lesson05_aiming.cpp     # 第五讲骨架
├── src/main.cpp                # composition root + 主循环
├── scripts/                    # 构建/启动脚本
└── simulation/                 # 仿真器、ROS2 消息、工具
```

### 构建目标的关系

```text
training_io        (静态库：config.cpp + ROS2 + OpenCV + Eigen + yaml-cpp)
      ▲
      │ PUBLIC
training_lessons   (静态库：lesson02/03/04/05)
      ▲
      │ PRIVATE
   training        (可执行文件：src/main.cpp)
```

- `training_io` 负责“跟外部世界有关的事”：配置解析、ROS2 头文件、OpenCV/Eigen 依赖。
- `training_lessons` 负责“算法”：只通过 `training_io` 间接拿到依赖。
- `training` 是最终的 composition root（组装入口）：创建对象、调用 `open()`、跑循环、调用 `close()`。

**为什么拆成三个 target？**

- 编译粒度：改 `main.cpp` 只重编 `main.cpp`，不用重编算法库；
- 依赖方向：算法库依赖 IO 库，而不是反过来；这迫使 IO 不知道算法；
- 链接可见性：`PUBLIC` 让 `training_lessons` 自动获得 `training_io` 的头文件路径和链接库。

### 为什么先编译 `hnurm_interfaces`

`io_context.hpp` 里有：

```cpp
#include <hnurm_interfaces/msg/vision_recv_data.hpp>
#include <hnurm_interfaces/msg/vision_send_data.hpp>
```

这些头文件不是系统自带的，而是 `simulation/ros2/hnurm_interfaces` 里的 `.msg` 文件通过 `rosidl` 生成的。所以必须先：

```bash
colcon build --base-paths ros2 ...
source simulation/install_interfaces/setup.bash
```

然后根工程的 `find_package(hnurm_interfaces REQUIRED)` 才能找到它。

`scripts/build_training.sh` 就是按这个顺序做的：

```bash
cd "$SIM_ROOT"
colcon --log-base log build --base-paths ros2 \
  --build-base build_interfaces --install-base install_interfaces ...
source "$SIM_ROOT/install_interfaces/setup.bash"
cmake -S "$REPO_ROOT" -B "$REPO_ROOT/build" -DCMAKE_BUILD_TYPE=Release ...
cmake --build "$REPO_ROOT/build" -j2
```

**作者视角**：构建脚本不是“随便写的几条命令”，它固定了依赖顺序。跳过 `colcon` 直接 `cmake`，就会出现“找不到 hnurm_interfaces”的经典错误。

## 1.3 配置：把“不会变的东西”移出循环

### 配置分两类

| 类型 | 例子 | 生命周期 | 代码 |
|---|---|---|---|
| 静态配置/标定 | 相机内参、畸变、相机到云台外参、显示开关、开火许可 | 启动时加载，运行中不变 | `Config`、`CameraCalibration` |
| 动态运行时数据 | 图像、时间戳、姿态、弹速 | 每帧更新 | `SensorData` |

**为什么一定要分开？**

- 性能：相机内参每帧重新读 YAML 是浪费；
- 正确性：标定参数在运行中变化，会让跟踪和弹道结果不可复现；
- 可测试性：算法函数只接收 `CameraCalibration`，可以在离线测试里构造任意标定。

### `Config` 与 `load_config`

`io/config.hpp`：

```cpp
struct Config {
  bool display = true;
  bool allow_fire = false;
  std::array<double, 9> camera_matrix{...};
  std::array<double, 5> distort_coeffs{0, 0, 0, 0, 0};
  std::array<double, 9> camera_to_gimbal{...};
  std::array<double, 3> camera_to_gimbal_translation{0, 0, 0};
};
```

`load_config` 做了三件事：

1. 读 YAML；
2. 对必须存在的数组做**长度和有限性校验**；
3. 校验相机内参的基本合法性（`fx > 0`、`fy > 0`、`K[8] == 1`）。

```cpp
template <std::size_t N>
void read_array(const YAML::Node& root, const char* name,
                std::array<double, N>& output) {
  const auto node = root[name];
  if (!node || !node.IsSequence() || node.size() != N)
    throw std::runtime_error(...);
  for (std::size_t i = 0; i < N; ++i) output[i] = node[i].as<double>();
  if (!std::all_of(output.begin(), output.end(),
                   [](double value) { return std::isfinite(value); }))
    throw std::runtime_error(...);
}
```

**为什么抛异常而不是返回默认值？**

标定错了，后面的 PnP、坐标变换、弹道全是错的。启动时直接失败，比运行中“看起来能跑但一直打不中”好得多。这是 **fail fast**（尽早失败）的设计。

### 从 `Config` 到 `CameraCalibration`

```cpp
CameraCalibration load_calibration(const Config& config) {
  CameraCalibration calibration;
  calibration.matrix = cv::Mat(config.camera_matrix).reshape(1, 3).clone();
  calibration.distortion = cv::Mat(config.distort_coeffs).reshape(1, 1).clone();
  calibration.camera_to_gimbal = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
      config.camera_to_gimbal.data());
  calibration.camera_to_gimbal_translation = Eigen::Map<const Eigen::Vector3d>(
      config.camera_to_gimbal_translation.data());
  calibration.width = 1440;
  calibration.height = 1080;
  return calibration;
}
```

几个关键点：

- `cv::Mat(std::array<double,9>)` 得到一个 `9x1` 的 Mat，`reshape(1,3)` 变成 `3x3`；
- `.clone()` 让它**拥有**自己的内存，不依赖 `Config` 里的数组；
- `distortion` 是 `1x5`，OpenCV 的畸变模型通常要求 `1x5` 或 `5x1`；
- `Eigen::Map<..., RowMajor>` 是因为 YAML 里的 9 个数按**行优先**排列；
- `width/height` 目前是硬编码的 1440×1080，对应 `simulation/simulator/config.toml` 的 `[capture.color]`。

**这里有一个隐藏耦合**：如果改仿真分辨率，`CameraCalibration::width/height` 和 `camera_matrix` 的 `cx/cy` 都要跟着改。更稳妥的做法是把 `width/height` 也放进 YAML，或者从第一帧图像消息里读取并校验。作者当前选择硬编码，是因为仿真分辨率固定；你改场景时要记得这一点。

### 相机内参的物理意义

```text
K = [ fx   0  cx ]
    [  0  fy  cy ]
    [  0   0   1 ]
```

- `fx`、`fy`：焦距，单位是像素；
- `cx`、`cy`：主点，通常是图像中心；
- 本仓库：`fx = fy = 1303.675`，`cx = 720`，`cy = 540`。

仿真器的垂直 FOV 是 45°：

```text
fy = (height / 2) / tan(FOV_y / 2)
   = 540 / tan(22.5°)
   ≈ 1303.675
```

你可以自己算一遍，验证这个数不是随便写的。

### 相机到云台的外参怎么读

```text
R_camera2gimbal =
[  0      0.4226   0.9063 ]
[ -1      0        0      ]
[  0     -0.9063   0.4226 ]
```

`p_gimbal = R * p_camera + t`。**读旋转矩阵要按列读**：每一列是相机坐标轴在云台坐标系里的方向。

| 相机轴 | 矩阵列 | 含义 |
|---|---|---|
| 相机 +x（右） | `(0, -1, 0)` | 云台的 -y，即向右（云台 +y 向左） |
| 相机 +y（下） | `(0.4226, 0, -0.9063)` | 向下并略微向前 |
| 相机 +z（前） | `(0.9063, 0, 0.4226)` | 向前并向上 25° |

这正好对应 `configs/simulation.yaml` 的注释：“vehicle.glb 中相机/枪口固定仰角为 25°”。`cos 25° ≈ 0.9063`，`sin 25° ≈ 0.4226`。

**作者视角**：不要死记矩阵。拿到任何一个外参，先做三件事：

1. 按列读，问“相机每个轴指到云台哪里”；
2. 检查正交性（列向量单位长度、两两垂直）；
3. 用一个已知点验证，例如相机正前方 `(0,0,1)` 应该变成云台前上方。

## 1.4 类型：讲与讲之间的合同

`include/types.hpp` 定义了五个结构体。它们不是“随便装数据的桶”，而是**接口合同**。

### `CameraCalibration`：静态标定

```cpp
struct CameraCalibration {
  cv::Mat matrix;       // 3x3 CV_64F，相机光学坐标系
  cv::Mat distortion;
  Eigen::Matrix3d camera_to_gimbal = Eigen::Matrix3d::Identity();
  Eigen::Vector3d camera_to_gimbal_translation = Eigen::Vector3d::Zero();
  unsigned width = 0, height = 0;
  bool valid() const { return !matrix.empty(); }
};
```

- 只在启动时构造一次；
- 算法函数以 `const CameraCalibration&` 接收，不复制；
- `valid()` 只检查矩阵非空，是一个“最低限度”的检查，不是完整校验。

### `SensorData`：每帧动态输入

```cpp
struct SensorData {
  cv::Mat image;  // CV_8UC3 BGR，独立拥有像素内存
  TimePoint timestamp{};
  Eigen::Quaterniond imu_q = Eigen::Quaterniond::Identity();
  double bullet_speed = 0;  // m/s
};
```

逐字段解释：

| 字段 | 设计 | 为什么 |
|---|---|---|
| `image` | BGR、独立拥有内存 | OpenCV 默认 BGR；如果只引用 ROS 消息内存，消息释放后图像失效 |
| `timestamp` | `steady_clock::time_point` | 单调时钟，不受系统改时间影响；适合算时间差 |
| `imu_q` | 四元数 | 无万向锁、插值方便、旋转复合简单 |
| `bullet_speed` | `double`，单位 m/s | 算法内部统一单位；消息里是 `uint8`，精度只有 1 m/s |

**为什么 `image` 一定要独立拥有内存？**

因为 ROS2 消息的生命周期不由你控制。回调收到的 `SharedPtr` 在回调结束后可能被释放；`read()` 里又要把图像交给主循环。如果 `SensorData::image` 只是“包着消息内存的视图”，消息一释放，后面检测就会读非法内存。所以 `read()` 里必须 `clone()` 或 `cvtColor()`。

### `Armor`：第三讲输出

```cpp
struct Armor {
  std::array<cv::Point2f, 4> corners{};  // 左上、右上、右下、左下
  bool large_armor = false;
  int class_id = -1;
  double confidence = 0;
};
```

- `corners` 的顺序是**合同**：第四讲 PnP 会按这个顺序对应装甲板的四个物理角点。顺序错了，PnP 会解出一个翻转的位姿。
- 坐标是**像素坐标**，原点在左上，x 向右，y 向下。
- `class_id`：当前传统视觉版本填 `-1`（不做数字识别）；已回退的神经网络实验版本曾填 0–13（B1–B5、BO、BS、R1–R5、RO、RS）。接口允许“无法识别编号时用 -1”。
- `confidence`：当前传统视觉正常配对给 `1.0`；已删除的兜底分支曾给 `0.5`。神经网络实验版本曾用类别分数（0–1），但已回退。**它不是校准过的概率**，只是一个“可信度排序”。下游不要把它当成“95% 概率是装甲板”。

### `Target`：第四讲输出

```cpp
struct Target {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
};
```

注释明确：位置和速度都在 **IMU 稳定参考系**，相对于**云台原点**，单位 m 和 m/s。

“无目标”不用零向量表示，而是用 `std::optional<Target>` 的 `std::nullopt`。零向量是一个合法的位置（云台原点），不能拿来当“没有目标”。

### `Command`：第五讲输出，IO 的输入

```cpp
struct Command {
  bool control = false;
  bool shoot = false;
  double yaw = 0;
  double pitch = 0;
};
```

- `yaw/pitch` 是**绝对角**，单位 **rad**；
- `control=false` 表示“放开云台”；
- `shoot=true` 只是“请求发射”，最终还要过 IO 的 `allow_fire` 和有效性门控。

**为什么 `Command` 不直接带“目标距离”或“目标 ID”？**

因为 IO 只关心“云台怎么动、是否开火”。目标距离属于协议里的可选字段，当前仿真器也不用它做控制。保持 `Command` 最小，接口就稳。

### 为什么用 `struct` 而不是 `class`

这些类型是**纯数据载体**：

- 没有私有成员；
- 没有复杂的不变量；
- 没有行为（除了 `valid()` 这种简单查询）。

用 `struct` + 公有成员，代码最直接。真正的校验放在边界函数里（`load_config`、`read`、`write`）。

## 1.5 主循环：程序的心跳

`src/main.cpp` 去掉注释后，核心只有这些：

```cpp
int main(int argc, char** argv) {
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  const auto config = training::load_config(argc > 1 ? argv[1] : "configs/simulation.yaml");
  const auto calibration = training::load_calibration(config);
  training::io::IoContext devices{config};
  training::TrackingState tracking;
  devices.open();

  while (!interrupted) {
    auto input = devices.read();
    training::Command command{};
    if (input) {
      const auto armors = training::lesson03_detection(input->image);

      for (const auto& armor : armors) {
        std::vector<cv::Point> points;
        for (const auto& corner : armor.corners) {
          points.emplace_back(cvRound(corner.x), cvRound(corner.y));
        }
        cv::polylines(input->image, points, true, cv::Scalar(0, 255, 0), 2);
      }

      const auto target = training::lesson04_tracking(
          armors, input->timestamp, input->imu_q, calibration, tracking);
      if (target)
        command = training::lesson05_aiming(*target, input->timestamp, input->bullet_speed);
    }
    if (interrupted) break;
    devices.write(command);

    if (input && devices.config.display) {
      cv::imshow("RoboMaster training", input->image);
      const int key = cv::waitKey(1);
      if (key == 27 || key == 'q') break;
    }
  }

  devices.close();
}
```

### 逐段解释

#### 1. 信号处理

```cpp
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }
```

- `std::sig_atomic_t`：信号处理函数里唯一可以安全读写的整数类型；
- `volatile`：防止编译器把它优化进寄存器，保证主循环能看到变化；
- `SIGINT`（Ctrl+C）和 `SIGTERM` 都设置同一个标志。

**为什么不在信号处理函数里直接 `devices.close()`？**

信号处理函数能做的事情非常有限，很多标准库函数在信号上下文里不是异步信号安全的。正确做法是“只设置标志，主循环看到后自己退出”。

#### 2. Composition root

```cpp
const auto config = training::load_config(...);
const auto calibration = training::load_calibration(config);
training::io::IoContext devices{config};
training::TrackingState tracking;
devices.open();
```

`main` 是唯一知道“有哪些对象、怎么组装”的地方。算法函数只接收参数，不自己创建 IO 或配置。这叫 **composition root**（组合根），是依赖注入最简单的形式。

#### 3. 循环顺序

```text
read() -> 检测 -> 画框 -> 跟踪 -> 瞄准 -> write() -> 显示 -> 下一帧
```

为什么是这个顺序？

- **检测在画框之前**：画框会修改图像，不能污染检测输入；
- **跟踪在检测之后**：跟踪需要本帧的 `Armor`；
- **瞄准在跟踪之后**：瞄准需要 `Target`；
- **write 在显示之前**：先发指令，再等待 GUI，减少控制延迟；
- **显示在最后**：`cv::waitKey(1)` 会占用一点时间，不能让它挡住指令发送。

#### 4. `write()` 每轮都调用

注意：即使 `input` 为空，`command` 仍然是默认构造的 `Command{}`（`control=false`），`devices.write(command)` 还是会执行。这样当没有图像/没有反馈时，IO 会持续发送 `LOST_TARGET`，让云台停下。

**这是 fail closed 的体现**：不是“没数据就不发”，而是“没数据就明确发停止”。

#### 5. 退出路径

- 图像窗口按 `q` 或 `Esc`：`break`；
- 终端 `Ctrl+C`：信号处理函数设 `interrupted=1`，主循环下一次判断时 `break`；
- 无论哪种，最后都会执行 `devices.close()`。

**注意一个细节**：`if (interrupted) break;` 在 `write()` 之前。如果收到 Ctrl+C，这一轮不会发指令，直接退出到 `close()`，由 `close()` 发停止指令。

#### 6. 单线程设计

整个程序是单线程的：

- ROS2 回调不是自己跑起来的，而是在 `read()` 调用 `rclcpp::spin_some(node)` 时执行；
- 回调只把消息存到 `latest_image` / `latest_vision`，不做算法；
- 算法在主循环里顺序执行。

所以**不需要锁**。这是作者刻意保持的简单性：单线程 + 最新值缓存，当前传统视觉版本约 1 ms/帧，能满足 35 Hz 的仿真。引入多线程会带来数据竞争和调试成本。

### 主循环的时间观

| 指标 | 含义 | 本程序 |
|---|---|---|
| FPS（吞吐） | 每秒处理多少帧 | 取决于仿真帧率、检测耗时、显示 |
| 延迟 | 从拍摄到指令发出 | 传输 + 排队 + 检测 + 跟踪 + 瞄准 + 发布 |
| 帧预算 | 每帧最多能花多久 | 约 1/35 s ≈ 28.6 ms（仿真 35 Hz） |

> 当前传统视觉检测约 1 ms/帧，远低于 28.6 ms 的帧预算。已回退的神经网络
> 实验版本约 48 ms/帧，只作为对照记录。

初学者常犯的错：只看 FPS，不看延迟。自瞄要的是“现在”的世界；延迟越大，预测越难，打移动靶越不准。

## 1.6 第一讲验收清单

在开始第二讲之前，你应该能独立完成：

- [ ] 从零执行 `./scripts/build_training.sh`，理解每一步在做什么；
- [ ] 解释 `training_io`、`training_lessons`、`training` 三个 target 的依赖关系；
- [ ] 解释为什么必须先 `colcon build` 再 `cmake`；
- [ ] 解释 `configs/simulation.yaml` 里每个字段的单位和用途；
- [ ] 解释 `CameraCalibration` 和 `SensorData` 的区别（静态 vs 动态）；
- [ ] 解释 `Armor` 角点顺序为什么重要；
- [ ] 解释 `std::optional<Target>` 和零向量的区别；
- [ ] 解释主循环为什么先检测后画框、先 write 后显示；
- [ ] 解释 Ctrl+C 为什么只设标志，不直接清理；
- [ ] 能画出“外部世界 -> IO -> 算法 -> IO -> 外部世界”的数据流图。

---

# 第 2 章　第二讲：IO

## 2.1 IO 的角色：边界与状态机

第二讲的任务，用一句话说：

> **把“外部世界的字节流”翻译成“算法能用的 `SensorData`”，再把“算法给出的 `Command`”翻译成“外部世界能懂的指令”，并在中间做时间对齐和安全门控。**

IO 层对外只暴露四个动作：

| 动作 | 做什么 | 失败时 |
|---|---|---|
| `open()` | 建立 ROS2 节点、订阅、发布 | 抛异常或保持未初始化 |
| `read()` | 取一帧对齐好的输入 | 返回 `std::nullopt` |
| `write(command)` | 发出一条指令 | 内部发停止指令 |
| `close()` | 先让云台停下，再释放资源 | 尽力而为 |

### `IoContext` 的状态机

```text
       构造
        │
        ▼
   ┌─────────┐  open()   ┌─────────┐
   │ 未初始化 │ ────────► │ 运行中   │
   └─────────┘           └────┬────┘
                              │ read() / write() 循环
                              ▼
                         ┌─────────┐  close()  ┌─────────┐
                         │ 运行中   │ ────────► │ 已关闭   │
                         └─────────┘           └─────────┘
```

`IoContext` 的成员：

```cpp
struct IoContext {
  Config config;

  rclcpp::Node::SharedPtr node;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  rclcpp::Subscription<hnurm_interfaces::msg::VisionRecvData>::SharedPtr vision_sub;
  rclcpp::Publisher<hnurm_interfaces::msg::VisionSendData>::SharedPtr vision_pub;

  std::optional<sensor_msgs::msg::Image> latest_image;
  std::optional<hnurm_interfaces::msg::VisionRecvData> latest_vision;

  void open();
  std::optional<SensorData> read();
  void write(const Command& command);
  void close();
};
```

**为什么这些成员要放在头文件里，而不是函数里的局部变量？**

因为回调是异步的：`open()` 创建订阅时注册了 lambda，lambda 捕获 `this`，之后每次消息到达都要访问 `latest_image`。如果 `latest_image` 是 `open()` 的局部变量，`open()` 返回后就销毁了，回调会访问悬空内存。

**成员变量 = 和对象活得一样久的状态。** 这是第二讲第一个重要的设计点。

## 2.2 `open()`：建立通信

```cpp
void IoContext::open() {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  node = rclcpp::Node::make_shared("training_io");

  const auto sensor_qos = rclcpp::SensorDataQoS();
  vision_pub = node->create_publisher<hnurm_interfaces::msg::VisionSendData>(
      "/vision_send_data", sensor_qos);

  image_sub = node->create_subscription<sensor_msgs::msg::Image>(
      "/image_raw", sensor_qos,
      [this](sensor_msgs::msg::Image::SharedPtr msg) { latest_image = *msg; });

  vision_sub = node->create_subscription<hnurm_interfaces::msg::VisionRecvData>(
      "/vision_receive_data", sensor_qos,
      [this](hnurm_interfaces::msg::VisionRecvData::SharedPtr msg) {
        latest_vision = *msg;
      });
}
```

### ROS2 的五个概念

| 概念 | 一句话 | 本程序 |
|---|---|---|
| Context | ROS2 的运行环境 | `rclcpp::init` 初始化全局 context |
| Node | 通信参与者 | `training_io` |
| Topic | 有名字的数据通道 | `/image_raw`、`/vision_receive_data`、`/vision_send_data` |
| Message | 通道里的数据结构 | `Image`、`VisionRecvData`、`VisionSendData` |
| QoS | 传输质量策略 | `SensorDataQoS()` |

### 三个话题

| Topic | 方向 | 消息类型 | 内容 |
|---|---|---|---|
| `/image_raw` | 仿真器 → 培训程序 | `sensor_msgs/msg/Image` | 1440×1080，`rgb8` |
| `/vision_receive_data` | 仿真器 → 培训程序 | `hnurm_interfaces/msg/VisionRecvData` | yaw/pitch/roll、弹速、工作模式 |
| `/vision_send_data` | 培训程序 → 仿真器 | `hnurm_interfaces/msg/VisionSendData` | 目标角度、控制/发射状态 |

### `SensorDataQoS` 是什么

```cpp
const auto sensor_qos = rclcpp::SensorDataQoS();
```

它大致等于：

- **best effort**：丢了不重传；
- **keep last 5**：最多保留最近 5 条未处理消息；
- **volatile**：新订阅者不会收到历史消息。

**为什么传感器数据可以丢？**

自瞄要的是“现在”。如果程序卡了 0.5 s，相机发了 50 帧：

- 可靠传输 + 保留全部：恢复后先处理 0.5 s 前的最老帧，越处理越落后，延迟越积越大；
- best effort + keep last：恢复后直接拿最新画面，丢掉的本来就是过时数据。

**QoS 兼容性**：发布端和订阅端的 QoS 必须兼容。比如发布端是 reliable，订阅端是 best effort，可以通；反过来，发布端 best effort、订阅端 reliable，就连不上。遇到“Topic 存在但收不到数据”，先查 QoS。

### 回调为什么只缓存，不处理

```cpp
[this](sensor_msgs::msg::Image::SharedPtr msg) { latest_image = *msg; }
```

回调只做一件事：把消息拷贝到成员变量。原因：

1. **回调运行在 executor 线程里**。如果回调里做检测，会阻塞消息处理；下一帧可能已经在排队。
2. **算法需要完整的一帧上下文**。检测、跟踪、瞄准要按顺序执行，放在主循环里更清晰。
3. **单线程无锁**。回调只写 `latest_image`，主循环只在 `spin_some()` 期间执行回调，二者不会并发。

**代价**：`latest_image = *msg` 会拷贝整条消息，包括 1440×1080×3 ≈ 4.6 MB 的像素。35 Hz 下约 160 MB/s 的拷贝。当前实现能跑，但这是可以优化的点（见 2.6）。

### 回调的生命周期陷阱

lambda 捕获了 `[this]`。这意味着：

- `IoContext` 对象必须比订阅活得久；
- `close()` 里必须先 `image_sub.reset()`、`vision_sub.reset()`，再 `node.reset()`；
- 如果 `IoContext` 先析构，订阅还在，回调就会访问悬空 `this`。

当前 `close()` 的顺序是正确的：

```cpp
image_sub.reset();
vision_sub.reset();
vision_pub.reset();
node.reset();
```

**作者视角**：看到 `[this]` 就要问“这个对象能活多久？谁负责在销毁前取消回调？”

## 2.3 `read()`：取一帧并转换成算法输入

```cpp
std::optional<SensorData> IoContext::read() {
  rclcpp::spin_some(node);

  if (!latest_image || !latest_vision) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return std::nullopt;
  }

  SensorData data;

  auto& image_msg = *latest_image;
  const rclcpp::Time image_ros_time(image_msg.header.stamp);
  const rclcpp::Time now_ros_time = node->now();
  const auto age = std::chrono::nanoseconds(
      (now_ros_time - image_ros_time).nanoseconds());
  data.timestamp = Clock::now() - age;

  data.bullet_speed = latest_vision->bullet_speed.data;

  const cv::Mat rgb(image_msg.height, image_msg.width, CV_8UC3,
                    image_msg.data.data(), image_msg.step);
  if (image_msg.encoding == "bgr8") {
    data.image = rgb.clone();
  } else {
    cv::cvtColor(rgb, data.image, cv::COLOR_RGB2BGR);
  }

  const double yaw = latest_vision->yaw * kDegToRad;
  const double pitch = -latest_vision->pitch * kDegToRad;
  const double roll = latest_vision->roll * kDegToRad;
  const Eigen::AngleAxisd yaw_rotation(yaw, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd pitch_rotation(pitch, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd roll_rotation(roll, Eigen::Vector3d::UnitZ());
  data.imu_q =
      Eigen::Quaterniond(yaw_rotation * pitch_rotation * roll_rotation);
  data.imu_q.normalize();

  latest_image.reset();
  return data;
}
```

### 第一步：`spin_some`

```cpp
rclcpp::spin_some(node);
```

ROS2 不会自动执行回调。你必须让 executor 跑起来：

- `spin()`：一直阻塞，不停处理回调；
- `spin_once(timeout)`：最多等一段时间，处理一个回调；
- `spin_some()`：把当前已经就绪的回调处理一遍，不等待。

这里用 `spin_some()`，因为主循环还要做检测、显示、响应 Ctrl+C，不能阻塞在 `spin()` 里。

### 第二步：没有数据就等

```cpp
if (!latest_image || !latest_vision) {
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  return std::nullopt;
}
```

为什么睡 2 ms？

- 不睡：主循环会以几百万次/秒的速度空转，占满一个 CPU 核；
- 睡太久：增加延迟；
- 2 ms 是一个经验值，既让出 CPU，又不会明显增加延迟。

**为什么两个都要有？**

只有图像没有姿态，无法做坐标转换；只有姿态没有图像，没有检测输入。两者都到齐，才算一帧完整的输入。

### 第三步：时间戳对齐（本讲最容易被忽略的部分）

#### 问题：两个时钟

- ROS2 消息的 `header.stamp` 用的是**系统时钟**（或 ROS 时间）；
- 算法内部的 `SensorData::timestamp` 用的是 `std::chrono::steady_clock`（单调时钟）。

两种时钟的起点不同，不能直接赋值。`steady_clock` 的好处是**单调**：系统时间被 NTP 调整时，它不会跳变，适合算时间差。

#### 解法：用“消息年龄”做映射

```text
ROS 时间轴:     stamp ──────────────── now_ros
                  │◄──── age ────────►│

steady 时间轴:  T_capture? ─────────── now_steady
                  │◄──── age ────────►│
```

```cpp
const rclcpp::Time image_ros_time(image_msg.header.stamp);
const rclcpp::Time now_ros_time = node->now();
const auto age = std::chrono::nanoseconds(
    (now_ros_time - image_ros_time).nanoseconds());
data.timestamp = Clock::now() - age;
```

推导：

1. `age = now_ros - stamp`：这张图从拍摄到现在过了多久；
2. `timestamp = steady_now - age`：在 steady 时间轴上，往前推同样长的时间，就是拍摄时刻对应的 steady 时间点。

这样后续 `lesson04` 和 `lesson05` 可以用 `Clock::now() - timestamp` 算 dt，而不用关心 ROS 时间。

#### 这个方法的假设和误差

它假设：

- 系统时钟在“拍摄到处理”的这段时间内没有跳变；
- ROS 时间和 steady 时间的流逝速度一致（正常情况下是的，微小漂移可忽略）；
- `node->now()` 和 `Clock::now()` 的调用间隔很短。

误差来源：

- 回调排队、调度延迟：`age` 会包含这些时间，映射出的拍摄时刻仍然正确（因为用的是同一个 age）；
- 系统时间被 NTP 调整：`age` 可能突然变大/变小，映射会错；
- `use_sim_time`：如果启用 ROS 仿真时间，`node->now()` 和仿真器时钟的关系要重新检查。

**更稳的写法**：维护一个 ROS 时间与 steady 时间的偏移量，收到消息时用 `offset` 映射，而不是每帧重新算 age。这样可以减少 `node->now()` 的噪声，也更容易处理时钟跳变。当前实现选择了简单版本，够用，但你要知道它的边界。

### 第四步：图像转换

```cpp
auto& image_msg = *latest_image;
const cv::Mat rgb(image_msg.height, image_msg.width, CV_8UC3,
                  image_msg.data.data(), image_msg.step);
if (image_msg.encoding == "bgr8") {
  data.image = rgb.clone();
} else {
  cv::cvtColor(rgb, data.image, cv::COLOR_RGB2BGR);
}
```

#### `cv::Mat` 的构造参数

```cpp
cv::Mat(rows, cols, type, data, step)
```

| 参数 | 本程序 | 说明 |
|---|---|---|
| `rows` | `height` | 图像高 |
| `cols` | `width` | 图像宽 |
| `type` | `CV_8UC3` | 8 位无符号、3 通道 |
| `data` | `image_msg.data.data()` | 外部像素缓冲区 |
| `step` | `image_msg.step` | 每行占多少字节 |

**为什么用 `step` 而不是 `width * 3`？**

因为图像行末可能有对齐填充。`step` 是消息告诉你“下一行从哪里开始”的权威值。用 `width * 3` 在大多数仿真图像上没问题，但在有 padding 的真实相机上会错行。

#### 这个 `cv::Mat` 不拥有内存

它只是“包着 ROS 消息的缓冲区”。所以：

- `bgr8`：`rgb.clone()` 深拷贝；
- `rgb8`：`cvtColor` 在转换时分配新内存。

两种路径都保证了 `data.image` 独立拥有像素。之后 `latest_image.reset()` 释放消息，也不会影响 `data.image`。

#### 为什么 OpenCV 用 BGR

历史原因：`cv::imread`、`cv::imshow` 默认按 BGR 处理。仿真器发的是 `rgb8`，所以必须转换。如果发的是 `bgr8`，直接 `clone()`。

#### 编码的边界

当前代码只区分 `bgr8` 和“其他（默认当 rgb8）”。如果消息是 `mono8`、`rgba8`、`bgr16`，这段代码会错。更严谨的写法是 `if/else if/else`，遇到不支持的编码直接报错或返回 `nullopt`。

### 第五步：弹速

```cpp
data.bullet_speed = latest_vision->bullet_speed.data;
```

消息里的 `BulletSpeed.data` 是 `uint8`，单位 m/s，精度只有 1 m/s。算法内部用 `double` 保存，是为了统一类型；但你要知道它的精度上限。

### 第六步：IMU 四元数

```cpp
const double yaw = latest_vision->yaw * kDegToRad;
const double pitch = -latest_vision->pitch * kDegToRad;
const double roll = latest_vision->roll * kDegToRad;
const Eigen::AngleAxisd yaw_rotation(yaw, Eigen::Vector3d::UnitY());
const Eigen::AngleAxisd pitch_rotation(pitch, Eigen::Vector3d::UnitX());
const Eigen::AngleAxisd roll_rotation(roll, Eigen::Vector3d::UnitZ());
data.imu_q =
    Eigen::Quaterniond(yaw_rotation * pitch_rotation * roll_rotation);
data.imu_q.normalize();
```

#### 为什么是 YXZ

仿真器发布姿态时用的是：

```rust
let rot = gimbal.rotation().to_euler(EulerRot::YXZ);
let yaw_deg = rot.0.to_degrees();
let pitch_deg = -rot.1.to_degrees();
let roll_deg = rot.2.to_degrees();
```

- `rot.0` 是绕 Y 的 yaw；
- `rot.1` 是绕 X 的 pitch；
- `rot.2` 是绕 Z 的 roll；
- 发布时 pitch 取了负号，因为接口约定与 Bevy/Eigen 的右手旋转方向相反。

所以接收端要**反着来**：

```text
q = R_y(yaw) * R_x(-pitch_msg) * R_z(roll)
```

代码里先 `pitch = -latest_vision->pitch`，再构造 `AngleAxisd(pitch, UnitX())`，就是这个意思。

#### 乘法顺序

`AngleAxis * AngleAxis` 是旋转复合。`yaw * pitch * roll` 作用到一个向量上时，从右往左：先 roll，再 pitch，最后 yaw。这和 `EulerRot::YXZ` 的约定一致。

#### 为什么最后要 `normalize()`

数值计算（尤其是多次乘法）会让四元数长度轻微偏离 1。归一化避免后续旋转矩阵缩放或漂移。

#### 一个重要的未验证点

这套代码保证的是：**四元数的重建与消息发送端的欧拉角约定一致**。它**不保证**这个四元数的坐标轴已经和 `types.hpp` 里“x 向前、y 向左、z 向上”的 IMU 稳定系对齐。这个对齐是第四讲的任务，需要用一个已知姿态做自检。

**作者视角**：不要因为 `read()` 里重建了四元数，就假设第四讲的坐标变换已经正确。第三讲完全不用 `imu_q`；第四讲第一件事应该是“姿态方向验证”。

### 第七步：一帧只处理一次

```cpp
latest_image.reset();
return data;
```

- `reset()` 清空 `optional`，释放这一帧的消息内存；
- 下一次 `read()` 在下一帧到达前返回 `nullopt`；
- `latest_vision` **不清空**：工作模式、弹速这些状态要持续保留。

**为什么只清图像，不清反馈？**

图像是“一次性事件”，处理完就没了；反馈是“持续状态”，没有新反馈时，旧的弹速和工作模式仍然有效（虽然要考虑超时，见 2.6）。

### `read()` 的数据流总结

```text
ROS Image ──► cv::Mat 视图 ──► clone/cvtColor ──► SensorData::image (BGR, 自有内存)
ROS stamp ──► age ──► steady_clock 时间点 ──► SensorData::timestamp
ROS yaw/pitch/roll ──► 度转弧度 ──► 轴角 ──► 四元数 ──► SensorData::imu_q
ROS bullet_speed ──► double ──► SensorData::bullet_speed
```

## 2.4 `write()`：把命令发回外部世界

```cpp
void IoContext::write(const Command& command) {
  hnurm_interfaces::msg::VisionSendData msg;
  msg.header.stamp = node->now();
  msg.header.frame_id = "gimbal_link";
  msg.target_distance = 0.0;
  msg.yaw = 0.0f;
  msg.pitch = 0.0f;

  const bool valid_command =
      std::isfinite(command.yaw) && std::isfinite(command.pitch);
  const bool auto_aim =
      latest_vision.has_value() && latest_vision->work_mode.data == 0;
  const bool should_control = auto_aim && valid_command && command.control;

  if (!should_control) {
    msg.target_state.data = 0;  // LOST_TARGET
  } else if (command.shoot && config.allow_fire) {
    msg.target_state.data = 2;  // FIRE
  } else {
    msg.target_state.data = 1;  // CONVERGING
  }

  if (should_control) {
    msg.yaw = static_cast<float>(
        std::remainder(command.yaw, 2.0 * kPi) * kRadToDeg);
    msg.pitch = static_cast<float>(-command.pitch * kRadToDeg);
  }

  vision_pub->publish(msg);
}
```

### 门控链：为什么顺序重要

```text
有反馈？ ──否──► LOST_TARGET
   │是
   ▼
work_mode == AUTO_AIM？ ──否──► LOST_TARGET
   │是
   ▼
角度有限？ ──否──► LOST_TARGET
   │是
   ▼
control == true？ ──否──► LOST_TARGET
   │是
   ▼
shoot && allow_fire？ ──是──► FIRE
   │否
   ▼
CONVERGING
```

这张表就是“安全门控”。任何一项不满足，都退回到“停止”，而不是“继续用上一次的角度”。

### `target_state` 的三个值

| 值 | 含义 | 仿真器行为 |
|---|---|---|
| 0 | `LOST_TARGET` | 停止跟随 |
| 1 | `CONVERGING` | 跟随目标角 |
| 2 | `FIRE` | 跟随并尝试发射 |

**`allow_fire` 是最后一道闸**：即使算法请求开火，只要配置里是 `false`，就只发 `CONVERGING`。这是为了保护实车调试。

### 角度换算

```cpp
msg.yaw = static_cast<float>(
    std::remainder(command.yaw, 2.0 * kPi) * kRadToDeg);
msg.pitch = static_cast<float>(-command.pitch * kRadToDeg);
```

- `std::remainder(x, 2π)`：把 yaw 折到 `[-π, π]`，避免 179° 和 -179° 之间来回跳变；
- `kRadToDeg`：算法弧度 → 消息度；
- `pitch` 取负号：接口方向与算法内部相反；
- `static_cast<float>`：消息字段是 `float32`，显式转换避免窄化警告。

### `target_distance` 的细节

代码里 `msg.target_distance = 0.0`，并且注释没有特别说明。这里有一个**协议与仿真器实现的差异**：

- 课程讲义说“当前未提供测距，可按协议填 -1；停止时填 0”；
- 但仿真器的 `process_subscription` 把 `target_distance == -1.0` 也当作“停止”：

```rust
if cmd.target_state.data == 0 || cmd.target_distance == -1.0 {
    *target_angles = None;
    return;
}
```

所以如果你在“正在控制”时填 `-1.0`，仿真器会直接停止。当前代码填 `0.0`，在这个仿真器里是正确的。**读协议时要同时看发送端和接收端的实现**，这是作者视角的一个典型例子。

### 发布之后

`publish()` 只是把消息交给 ROS2，不保证对方已经收到，也没有“确认”回调。所以：

- 不要假设“publish 了 = 云台已经动了”；
- 控制效果要通过图像/姿态反馈观察；
- 如果发布频率太高，QoS 的 keep_last 会丢旧消息，这是设计允许的。

## 2.5 `close()`：先停再关

```cpp
void IoContext::close() {
  if (vision_pub && node) {
    hnurm_interfaces::msg::VisionSendData msg;
    msg.header.stamp = node->now();
    msg.header.frame_id = "gimbal_link";
    msg.target_state.data = 0;  // LOST_TARGET
    msg.target_distance = 0.0;
    vision_pub->publish(msg);
  }

  image_sub.reset();
  vision_sub.reset();
  vision_pub.reset();
  node.reset();

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
}
```

顺序的理由：

1. **先发停止**：告诉仿真器不要再跟随；
2. **先取消订阅**：防止回调在节点销毁后还访问 `this`；
3. **再释放发布者**：发布者依赖节点；
4. **最后释放节点**；
5. **shutdown**：关闭 ROS2 context。

**一个细节**：`publish()` 是异步的，紧接着销毁发布者，理论上消息可能还没发出去。当前代码在仿真环境里够用；更稳妥的做法是发布后给 executor 一点时间，或者依赖 ROS2 的 QoS/传输层保证。不要在实车上假设“关闭前发的最后一条一定到了”。

## 2.6 第二讲的加固清单

当前实现是“教学版”，能跑，但有一些可以改进的地方。下面按优先级排列：

| 风险 | 症状 | 建议 |
|---|---|---|
| 反馈超时 | 仿真器停了，`latest_vision` 还是旧值，云台继续按旧弹速/模式控制 | 记录每类消息的接收时间，超过 0.1–0.2 s 就视为失效，`write()` 发停止 |
| 图像过期 | 图像先到、反馈后到，图像在缓冲区里等到反馈才被处理，可能已经过时 | 比较图像 `header.stamp` 与当前时间，超过阈值就丢弃并返回 `nullopt` |
| 图像消息拷贝 | 回调 `latest_image = *msg` 拷贝 4.6 MB/帧 | 优先存 `SharedPtr`，减少一次拷贝；只有在确认消息独占时，才考虑移动语义 |
| 编码未穷举 | 遇到 `mono8`/`rgba8` 会错 | 用 `if/else if/else`，不支持就报错/返回 `nullopt` |
| 时间映射噪声 | 系统时钟跳变时 `age` 失真 | 维护 ROS↔steady 偏移量，或使用 `use_sim_time` 时统一时间源 |
| 异常未捕获 | 检测/跟踪抛异常时 `close()` 不执行 | 主循环加 `try/catch`，确保 `close()` 执行 |
| 角度限位 | 只检查有限数，不检查机械限位 | 在 `write()` 加 pitch/yaw 限幅，或从配置读取限位 |
| 无日志 | 出问题不知道是“没发”“没收到”还是“内容不对” | 用 `ros2 topic hz/echo`，并在主循环每 100 帧打印状态 |
| 关闭消息可能丢 | 发布后立即销毁发布者 | 关闭前给 executor 一个短时间片，或确认仿真器收到 |

**作者视角**：这些不是“必须现在改”的 bug，而是“知道边界在哪里”。教学代码优先简单可读；产品代码再逐项加固。

## 2.7 从零复现第二讲

建议按这个顺序写，不要一上来就写完整版：

1. **空壳**：`open()` 只创建节点；`read()` 返回 `nullopt`；`write()` 只打印；`close()` 只 shutdown。编译运行，确认能退出。
2. **订阅图像**：只缓存 `latest_image`；`read()` 里 `spin_some`，有图就返回一张 BGR 图；主循环 `imshow`。确认能看到画面。
3. **订阅反馈**：缓存 `latest_vision`；`read()` 要求两者都有；打印 yaw/pitch/弹速。转动云台，确认数值变化。
4. **时间戳**：先用 `node->now()` 简单赋值，再改成“消息年龄”版本；打印 `age`，观察是否稳定。
5. **四元数**：先只处理 yaw，确认方向；再补 pitch/roll；用已知姿态验证。
6. **写指令**：先只发 `LOST_TARGET`；再发 `CONVERGING`，给一个固定角度，观察云台是否动；最后加 `allow_fire` 门控。

### 验收命令

```bash
# 终端 1
./scripts/run_simulator.sh

# 终端 2
./scripts/run_training.sh

# 终端 3
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
export ROS_DOMAIN_ID=89

ros2 node list
ros2 topic list
ros2 topic info /image_raw -v
ros2 topic hz /image_raw
ros2 topic hz /vision_receive_data
ros2 topic echo /vision_receive_data --once
ros2 topic echo /vision_send_data --once
```

预期：

- `ros2 node list` 里有 `/training_io`；
- 两个输入话题大约 35 Hz；
- `/vision_send_data` 在第五讲未完成、`control=false` 时 `target_state=0`；
- 图像窗口能显示，云台转动时打印的 yaw/pitch 跟着变。

## 2.8 第二讲检查点

- [ ] 能解释 `rclcpp::spin_some` 和 `spin` 的区别；
- [ ] 能解释为什么回调只缓存、不处理；
- [ ] 能解释 `latest_image` 和 `latest_vision` 的生命周期差异；
- [ ] 能推导 `data.timestamp = Clock::now() - age`；
- [ ] 能解释 `cv::Mat(rows, cols, type, data, step)` 的每个参数；
- [ ] 能解释为什么必须 `clone()` 或 `cvtColor()`；
- [ ] 能解释 YXZ 欧拉角、pitch 负号、四元数归一化；
- [ ] 能画出 `write()` 的门控链；
- [ ] 能解释 `target_state` 三个值的含义；
- [ ] 能解释 `std::remainder` 为什么比 `fmod` 适合角度归一化；
- [ ] 能说出至少三个当前实现的加固点。

---

# 第 3 章　第三讲：装甲板检测（传统视觉 + 旋转角点）

## 3.1 检测的任务与合同

### 输入输出

```cpp
std::vector<Armor> lesson03_detection(const cv::Mat& image);
```

- 输入：`CV_8UC3` BGR 图像，不可修改；
- 输出：`Armor` 列表；
- 没有装甲板：空 `vector`；
- 角点顺序：左上、右上、右下、左下；
- 坐标：像素，原点左上。

### 检测不是什么

第三讲只做**图像上的观测**，不做：

- 3D 位姿解算（第四讲 PnP）；
- 目标跟踪/预测（第四讲）；
- 弹道（第五讲）。

当前传统视觉版本不做数字识别，`class_id = -1`；它只给出图像上的四个角点，
不给出距离、速度或开火决策。神经网络实验版本曾尝试输出类别，但实时画面里
类别不稳定，已回退。

**分清边界**，你才不会在检测里塞进“距离”“速度”“开火”这些不属于它的东西。

## 3.2 实验记录：YOLO26n-Pose 神经网络（已回退）

> 2026-11-17 更新：神经网络版本在仿真器实时画面里表现不稳定，已回退到
> 传统视觉 + 旋转角点。本节保留为**实验记录**，不是当前代码。
> 当前实现见 3.3 及之后。

### 3.2.0 为什么回退

在仿真器实时画面上观察到：

- 同一块“3”号装甲，模型类别在 `B3/BS` 之间跳动；
- 置信度在 `0.10–0.56` 之间波动，阈值 `0.35` 下时有时无；
- 出现漏检（目标在画面里但无输出）和误检（错误类别）；
- 训练/验证集指标正常，说明问题主要在**仿真器实时画面的域差异**，
  不是简单的阈值能解决。

如果继续降低阈值，会同时放大误检；重新训练/域适应成本更高。因此回到
传统视觉，并把上一轮要修的**旋转角点**补上。

### 3.2.1 神经网络版本的思路（历史）

上一版传统视觉输出的四个角点，是用两个灯条的 `cv::boundingRect` 拼出来的。
灯条倾斜时，bbox 的角点不在灯条上，画出来的四边形就会和装甲板对不齐；
这个误差还会传给第四讲 PnP。

神经网络版本直接预测**四个角点**（keypoints），不再经过“灯条 bbox → 拼四边形”
这一步。`main.cpp` 仍然只是把 `Armor::corners` 连起来，但这次四个点就是模型
输出的角点，所以画框会和装甲板贴合。

### 3.2.2 数据流

```text
BGR 1440x1080
  │ letterbox: 保持长宽比缩放到 640x640，空白填 114
  ▼
canvas 640x640 BGR
  │ blobFromImage: /255、BGR->RGB、HWC->CHW
  ▼
blob [1, 3, 640, 640] float32
  │ ONNX Runtime / OpenCV DNN
  ▼
output [1, 26, 8400]
  ├─ row 0..3   : 框参数（本实现不使用）
  ├─ row 4..17  : 14 个类别分数（sigmoid）
  └─ row 18..25 : 4 个关键点 (x,y)，共 8 个数
  │ 阈值 + NMS + 关键点重排
  ▼
Armor { corners, class_id, confidence, large_armor }
```

### 3.2.3 模型文件与加载

默认模型：

```text
assets/models/armor_pose_opencv.onnx
```

代码在 `lessons/lesson03_detection.cpp` 里用 `detector()` 做**一次性加载**：

```cpp
cv::dnn::Net& detector() {
  static cv::dnn::Net net = [] {
    const std::string path = resolve_model_path();
    cv::dnn::Net loaded = cv::dnn::readNetFromONNX(path);
    if (loaded.empty()) throw std::runtime_error(...);
    loaded.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    loaded.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    return loaded;
  }();
  return net;
}
```

三个关键点：

1. **只加载一次**：`lesson03_detection` 每秒调用几十次，不能每帧读 11 MB 的
   ONNX 文件。
2. **静态局部变量**：C++11 起，函数内静态变量初始化是线程安全的；本程序单线程，
   更没有问题。
3. **路径可覆盖**：默认找 `assets/models/armor_pose_opencv.onnx`，也兼容从
   `build/` 目录启动；还可以用环境变量 `ARMOR_POSE_MODEL` 指定绝对路径。

如果模型加载失败，会抛出异常并终止程序，而不是静默返回空检测。这是
**fail fast**：模型是第三讲的必要条件，隐藏错误只会让后面更难查。

### 3.2.4 预处理：letterbox 和 blob

```cpp
const float scale = std::min(640.0f / image.cols, 640.0f / image.rows);
const int resized_width  = lround(image.cols * scale);
const int resized_height = lround(image.rows * scale);
const int pad_x = (640 - resized_width) / 2;
const int pad_y = (640 - resized_height) / 2;

cv::Mat canvas(640, 640, CV_8UC3, cv::Scalar(114, 114, 114));
cv::Mat roi = canvas(cv::Rect(pad_x, pad_y, resized_width, resized_height));
cv::resize(image, roi, roi.size(), 0, 0, cv::INTER_LINEAR);

cv::Mat blob = cv::dnn::blobFromImage(
    canvas, 1.0 / 255.0, cv::Size(640, 640), cv::Scalar(),
    /*swapRB=*/true, /*crop=*/false, CV_32F);
```

四个细节：

- **letterbox 不是直接 resize**：直接拉伸会改变装甲板宽高比，模型训练时用的是
  保持比例 + 灰边，所以推理也必须一致。
- **padding 值 114**：Ultralytics 默认的灰边值，和训练时一致。
- **`swapRB=true`**：`SensorData::image` 是 BGR，模型训练输入是 RGB。
- **`scale=1/255`**：模型输入是 `0..1` 的 float，不是 `0..255`。

`scale`、`pad_x`、`pad_y` 在推理之后还要用来把关键点从 640×640 的 letterbox
坐标映射回原图；**这三个数不能只用于预处理**。

### 3.2.5 输出布局：26 行分别是什么

模型输出 `[1, 26, 8400]`：

| 行 | 内容 | 用途 |
|---|---|---|
| 0–3 | 框参数 | **本实现不使用** |
| 4–17 | 14 个类别分数 | 取最大值作为类别和置信度 |
| 18–25 | 4 个关键点 `(x, y)` | 直接作为装甲板四角 |

14 个类别：

```text
0 B1   1 B2   2 B3   3 B4   4 B5   5 BO   6 BS
7 R1   8 R2   9 R3  10 R4  11 R5  12 RO  13 RS
```

`8400 = 80×80 + 40×40 + 20×20`，是三个检测尺度上的 anchor 总数。
每个 anchor 有 26 个数，所以输出是 `26 × 8400`。

**为什么不用 row 0–3？**

Ultralytics 导出的 ONNX 里，框解码分支在 OpenCV 4.5.4 下会因为 3D/4D
广播的 `Mul` 层问题算错；而类别和关键点分支的数值与 ONNX Runtime 一致。
本实现只需要角点，所以干脆忽略框参数，用四个关键点的 min/max 重建 NMS
用的框。这样既避开了 OpenCV 的兼容性问题，也减少了后处理对模型框格式的依赖。

### 3.2.6 类别解码与置信度

```cpp
int best_class = -1;
float best_score = 0.0f;
for (int c = 0; c < 14; ++c) {
  const float score = data[(4 + c) * anchors + i];
  if (score > best_score) {
    best_score = score;
    best_class = c;
  }
}
if (best_score < kConfidenceThreshold) continue;
```

- `kConfidenceThreshold = 0.35f`：低于阈值的 anchor 直接丢弃；
- `best_score` 是经过 sigmoid 的类别分数，范围 `0..1`；
- 它不是“校准过的概率”，只是模型给出的相对置信度；
- 阈值越低召回越高，误检也越多；阈值越高越保守。

为什么不用 0.5？模型在仿真/验证集上的分数分布不是围绕 0.5 校准的；
0.35 是当前场景的折中。实际部署要用数据扫描 `0.2 / 0.3 / 0.35 / 0.5`
看 precision/recall 的权衡。

### 3.2.7 关键点解码与坐标映射

对每个保留的 anchor，取 8 个数：

```cpp
for (int k = 0; k < 4; ++k) {
  const float raw_x = data[(18 + 2*k) * anchors + i];
  const float raw_y = data[(19 + 2*k) * anchors + i];
  const float x = (raw_x - pad_x) / scale;
  const float y = (raw_y - pad_y) / scale;
  keypoints[k] = clamp(x, 0, image_width - 1),
                 clamp(y, 0, image_height - 1);
}
```

- 模型输出的关键点已经是 **640×640 letterbox 图像中的绝对像素坐标**；
- 映射回原图必须减去 `pad_x/pad_y`，再除以 `scale`；
- 不映射会整体偏移，尤其是有灰边的时候；
- clamp 防止模型预测到图像外的点。

模型训练时的关键点顺序是：

```text
0 左上 (left-top)
1 左下 (left-bottom)
2 右下 (right-bottom)
3 右上 (right-top)
```

`Armor::corners` 要求：

```text
0 左上  1 右上  2 右下  3 左下
```

所以代码里重排：

```cpp
constexpr std::array<int, 4> kKeypointReorder{0, 3, 2, 1};
for (int i = 0; i < 4; ++i)
  armor.corners[i] = candidate.keypoints[kKeypointReorder[i]];
```

**这是最容易出错的一步**：顺序错了，画框会交叉，第四讲 PnP 也会解出翻转的位姿。

### 3.2.8 NMS：用关键点重建框

```cpp
std::sort(candidates.begin(), candidates.end(),
          [](const Candidate& a, const Candidate& b) {
            return a.score > b.score;
          });

for (const Candidate& candidate : candidates) {
  bool suppressed = false;
  for (const Candidate& selected : kept) {
    if (iou(candidate.box, selected.box) > kNmsIouThreshold) {
      suppressed = true;
      break;
    }
  }
  if (!suppressed) kept.push_back(candidate);
}
```

- `candidate.box` 是四个关键点的 min/max，不是模型 row 0–3 的框；
- `kNmsIouThreshold = 0.45f`；
- 贪心 NMS：按置信度从高到低，保留与已选框 IoU 不超过阈值的候选；
- 当前是**类别无关** NMS：同一块装甲板如果被预测成多个类别，只保留分数最高的；
- 代价是相邻装甲板如果框重叠很多，可能误抑制；如果发现漏检，可以改成按类别 NMS。

### 3.2.9 `large_armor` 为什么不再用宽高比

传统视觉里用 `width / height > 2.5` 判断大装甲。神经网络版本**不要这样做**：

- 小装甲 135×55 mm，宽高比约 `2.45`；
- 大装甲约 225×55 mm，宽高比约 `4.09`；
- 关键点抖动几个像素，小装甲的比值就可能超过 2.5，被误判成大装甲。

当前代码直接用类别：

```cpp
armor.large_armor = class_id == 0 /* B1 */ || class_id == 7 /* R1 */;
```

B1/R1 是英雄大装甲；B2–B5/R2–R5 是步兵小装甲。BO/RO（前哨站）和
BS/RS（基地）需要按实际规则再确认，不要凭宽高比猜。

### 3.2.10 模型转换：为什么不能直接用 Ultralytics 的 ONNX

系统 OpenCV 是 4.5.4。直接用 `best_opset12.onnx` 会有两个兼容性问题：

1. **3 输出 `Split`**：YOLO26 attention 里有 `Split`，OpenCV 4.5.4 的
   ONNX importer 不支持三输出 Split，导入时直接报错。
2. **3D/4D 广播 `Mul`**：框解码头的 `Mul` 在 forward 时触发
   `shape_utils.hpp` 的断言。

解决方案是 `scripts/convert_armor_pose_onnx.py`：

- 把所有 `Split` 换成等价的 `Slice`（starts/ends/axes 常量）；
- 把 `Mul/Add/Sub/Div` 里非标量的广播常量物化成和输出同形状。

转换后 OpenCV 4.5.4 可以 forward；类别和关键点与 ONNX Runtime 对齐：

| 输出 | 最大误差 |
|---|---:|
| 类别分数 | `~1.5e-6` |
| 关键点 | `~0.0007 px` |
| 框 row 0–3 | 不一致，**代码不使用** |

转换命令和模型来源见 `assets/models/README.md`。

### 3.2.11 性能

在本机（Release，OpenCV 4.5.4，CPU）实测：

| 场景 | 耗时 |
|---|---:|
| 首次调用（含模型加载） | 约 79 ms |
| 加载后单帧推理 + 后处理 | 约 48 ms |
| 传统视觉版本（对照） | 约 0.3–1.3 ms |

48 ms ≈ 20 FPS，低于仿真器的 35 Hz；主循环会丢帧，延迟也会增加。
这是实验版本的性能边界；当前已回退到传统视觉。

如果要提高帧率，按优先级：

1. 换用 ONNX Runtime C++（本机约 8 ms/帧，但需要额外依赖）；
2. 导出更小的输入尺寸（如 480/512），重新验证角点精度；
3. 使用 GPU/TensorRT（依赖更重，课程环境不一定具备）；
4. 降低输入分辨率/帧率，但要接受小目标召回下降。

**不要在没有测量的情况下优化**；先用 `Clock` 给推理和后处理分别计时。

### 3.2.12 验证结果

- 仿真器实时画面（1440×1080）：一帧检出 B3，`confidence ≈ 0.826`，
  四个角点贴合装甲板；
- 20 张验证集图片：匹配到的关键点平均角点误差约 `4.6 px`，中位数约
  `2.6 px`；
- 与 ONNX Runtime 对比：类别/关键点一致（见 3.2.10 表）；
- 训练集验证指标（best.pt）：框 mAP50 约 95.1%，pose mAP50 约 83.7%
  （来自训练项目，数据没有独立测试集，仅作参考）。

但后续在仿真器实时画面上，同一块“3”号装甲出现类别 B3/BS 跳动、置信度
0.10–0.56、漏检和误检，因此最终回退。验证时要注意：模型是在训练项目的
数据分布上训练的；如果仿真器换了场景、光照、相机 FOV 或装甲类型，指标会下降。
**不要拿训练集指标当仿真器验收结果**。

### 3.2.13 神经网络版检查点

- [ ] 能解释为什么模型输出是 `[1, 26, 8400]`；
- [ ] 能解释 row 0–3、4–17、18–25 分别是什么；
- [ ] 能解释 letterbox 的 `scale/pad_x/pad_y` 如何映射回原图；
- [ ] 能解释 `swapRB` 和 `1/255` 的作用；
- [ ] 能解释关键点顺序 `[0,3,2,1]` 的重排；
- [ ] 能解释为什么不用 row 0–3 的框；
- [ ] 能解释 NMS 的输入框从哪来；
- [ ] 能解释 `large_armor` 为什么用类别而不是宽高比；
- [ ] 能解释 OpenCV 4.5.4 的 `Split`/广播兼容问题；
- [ ] 能测一次模型推理耗时，并解释它对帧率的影响。

---

## 3.3 为什么传统视觉在这里可行（当前实现）

> 以下 3.3–3.16 是**当前传统视觉版本**的讲解。与上一版相比：
>
> - 角点从 `boundingRect` 改为 `minAreaRect` 旋转矩形的外侧长边（2026-11-22 修复）；
> - 阈值 120 + 3×3 膨胀，覆盖 5~6 m 的远距离目标；
> - 单灯条兜底已删除，因为它在当前场景会产生误检；
> - `class_id = -1`，不做数字识别。
>
> 3.2 的神经网络版本保留为实验记录，当前代码不使用。

仿真场景有几个非常适合传统视觉的特点：

- 装甲灯条是**自发光的**，灰度值远高于背景；
- 灯条是**竖直细长**的，几何特征明显；
- 一块装甲板有**两条平行灯条**，间距和高度有固定比例；
- 背景较暗，亮色干扰少。

所以“灰度 + 阈值 + 轮廓 + 灯条配对”能工作，而且：

- 不需要训练数据；
- 每一步都可解释、可视化；
- 在 CPU 上很快（实测亚毫秒到几毫秒）。

**代价**：参数依赖场景。换光照、换曝光、换角度、换装甲类型，参数就可能失效。这也是为什么后面要讲“调参方法论”，而不是让你背 150、0.6、2.8。

## 3.4 总流程

```text
BGR 图
  │
  ├─ 1. 灰度化
  ├─ 2. 阈值 120 -> 二值图
  ├─ 3. 3×3 膨胀 -> 远处的细灯条连成一条
  ├─ 4. findContours -> 轮廓
  ├─ 5. 过滤 -> 灯条 LightBar{rect, rotated, quad, angle}
  ├─ 6. 两两配对 -> pair_score
  ├─ 7. 按分数贪心匹配 -> 正常装甲板
  ├─ 8. 用 minAreaRect 外侧长边 -> 旋转四边形（宽高比 < 1.5 丢弃）
  └─ 9. 输出 Armor 列表（角点、大小板、置信度；class_id=-1）
```

## 3.5 第一步：灰度化与阈值

```cpp
cv::Mat gray;
cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

cv::Mat binary;
cv::threshold(gray, binary, 120, 255, cv::THRESH_BINARY);
// 远处灯条只有 2~3 px 宽，先膨胀再找轮廓，避免断成几段。
cv::dilate(binary, binary,
           cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));
```

### 为什么先转灰度

- 灯条是“亮”，不是“某种颜色”；
- 灰度把三通道压成一个通道，计算量小；
- 阈值、轮廓、面积这些操作在单通道上更简单。

如果以后要区分红蓝灯条，才需要 HSV 或颜色通道。

### 阈值为什么从 150 改成 120

150 的来源（历史上）：

- 仿真器 `config.toml` 里 `armor_emissive_scale = 3.0`，把装甲灯的自发光放大；
- 配置注释说，原始灯条灰度峰值约 142，低于队伍传统视觉灯条阶段的 150 阈值，所以放大后峰值约 195；
- 在 3 m 处，150 位于“背景/场地线”和“灯条峰值”之间，留有余量。

但 150 只对 3 m 成立。实测 6 m 时灯条只占 2~3 px 宽，抗锯齿和光照衰减把
灰度峰值压到 `130~140`，150 会把整条灯条漏掉。新代码用 120，并配合：

- 3×3 膨胀：把断成几段的细灯条连起来；
- 灯条宽高比 `>= 2`、面积 `20..5000`、高度 `>= 8`：挡住背景亮块；
- 最终装甲宽高比 `>= 1.5`：挡住降低阈值后出现的方形亮块。

**作者视角**：阈值不是一个魔法数字，它是“亮度的分界线”。而且这个分界线
和**距离**有关：同一盏灯，远处峰值更低。调阈值时必须同时看近处和远处画面，
否则容易出现“3 m 很稳、5 m 全丢”的情况。用直方图确认：

```python
# 离线分析示例
import cv2
img = cv2.imread("frame.jpg", cv2.IMREAD_GRAYSCALE)
hist = cv2.calcHist([img], [0], None, [256], [0, 256])
# 分别看近处/远处帧的直方图，找双峰之间的谷
```

## 3.6 第二步：找轮廓并筛灯条

```cpp
std::vector<std::vector<cv::Point>> contours;
cv::findContours(binary, contours, cv::RETR_EXTERNAL,
                 cv::CHAIN_APPROX_SIMPLE);

std::vector<LightBar> bars;
for (const auto& contour : contours) {
  const cv::Rect box = cv::boundingRect(contour);
  const double area = cv::contourArea(contour);
  if (area < 20.0 || area > 5000.0) continue;
  if (box.width < 2 || box.height < 8) continue;
  if (static_cast<double>(box.height) / box.width < 2.0) continue;

  // 训练场景是蓝方：排除 R 主导的红/橙色灯条
  const cv::Scalar mean_bgr = cv::mean(image(box));
  if (mean_bgr[2] > mean_bgr[0] + 40.0 &&
      mean_bgr[2] > mean_bgr[1] + 40.0) {
    continue;
  }

  const cv::RotatedRect rotated = cv::minAreaRect(contour);
  std::array<cv::Point2f, 4> quad;
  rotated.points(quad.data());
  const double brightness = cv::mean(gray(box))[0];
  bars.push_back(
      LightBar{box, rotated, quad, long_edge_angle(rotated), brightness});
}
```

`LightBar` 现在保存：

```cpp
struct LightBar {
  cv::Rect rect;                    // 配对评分用
  cv::RotatedRect rotated;          // 中心、尺寸、角度
  std::array<cv::Point2f, 4> quad;  // 旋转四角，输出角点用
  double angle;                     // 长边方向
};
```

- `rect` 仍然用于面积/宽高比过滤和配对评分；
- `rotated/quad` 用于最后输出**旋转后的真实角点**，不再用 bbox 拼角点。

### `RETR_EXTERNAL` 和 `CHAIN_APPROX_SIMPLE`

- `RETR_EXTERNAL`：只取最外层轮廓。灯条内部即使有孔洞，也不影响外轮廓。
- `CHAIN_APPROX_SIMPLE`：压缩直线段，只保留拐点。细长灯条的轮廓点会少很多，后续计算更快。

### 四个过滤条件

| 条件 | 值 | 目的 |
|---|---|---|
| 面积 | `20 ~ 5000` px² | 去掉噪点、过大的亮块 |
| 宽度 | `>= 2` px | 太窄的不是灯条 |
| 高度 | `>= 8` px | 太小的没有配对意义 |
| 高宽比 | `height / width >= 2.0` | 灯条是竖直细长的 |

**为什么用 `static_cast<double>(box.height) / box.width`？**

两个 `int` 相除会做整数除法。比如 `60 / 17 = 3`，虽然这里结果碰巧还能过，但小数部分被截断，边界判断会不准。先转 `double` 才是浮点除法。

### 这些数的物理来源

训练场观察位到靶车约 3 m，相机 `fx ≈ 1303.7`。小装甲板灯条在图像上的尺寸大约是：

```text
灯条高度 ≈ 0.055 m × 1303.7 / 3 m ≈ 24 px
灯条宽度 ≈ 0.01 m  × 1303.7 / 3 m ≈ 4.3 px
```

实际渲染/姿态会让数值有波动，但量级是对的：高度几十像素、宽度几像素、面积几十到几百像素²。所以：

- `height >= 8` 能保留 3 m 处的灯条，也给 6 m 留出余量；
- `area >= 20` 能去掉大部分噪点，同时不误杀 6 m 的小灯条；
- `area <= 5000` 能去掉大块白色物体/场地反光；
- `aspect >= 2` 能去掉近似方形的亮块。

**注意**：这些是像素阈值，和分辨率、距离强相关。换 720p 或换更远距离，
数值都要重算。6 m 处灯条只有 `2~3 px × 15~20 px`，`contourArea` 对斜着
排的细条只有 10~35，所以面积下限不能设太高；另外阈值后先做 3×3 膨胀，
把断成几段的灯条连起来，否则 `findContours` 会得到两个面积更小的碎片。

## 3.7 第三步：灯条角度

```cpp
double long_edge_angle(const cv::RotatedRect& rotated) {
  double angle = rotated.angle;
  if (rotated.size.width < rotated.size.height) {
    angle += 90.0;
  }
  return std::fmod(angle + 180.0, 180.0);
}
```

### `minAreaRect` 的 `angle` 是什么

`cv::minAreaRect` 返回一个旋转矩形：

- `center`：中心；
- `size`：两条边的长度；
- `angle`：**`size.width` 那条边的方向**。

灯条是细长的，我们要的是**长边**方向：

- 如果 `width >= height`，长边就是 width 边，`angle` 已经是长边方向；
- 如果 `width < height`，长边是 height 边，方向要加 90°。

### 为什么 `fmod 180`

一条直线没有“正反”：

- 方向 10° 和 190° 是同一条线；
- 方向 170° 和 -10° 也是同一条线。

所以直线方向是 **mod 180°** 的。`std::fmod(angle + 180.0, 180.0)` 把任意角度映射到 `[0, 180)`。

### 配对时怎么用

```cpp
double angle_diff = std::abs(left.angle - right.angle);
if (angle_diff > 90.0) angle_diff = 180.0 - angle_diff;
if (angle_diff > 20.0) return -1.0;
```

因为方向是 mod 180 的，差值超过 90° 时，实际夹角是 `180 - diff`。例如 170° 和 10°：直接差 160°，但实际只差 20°。

### 一个局限

`boundingRect` 是**轴对齐**的。如果灯条倾斜 45°，它的外接矩形会接近正方形，`height / width` 可能小于 2，被过滤掉。当前检测器假设灯条接近竖直；如果云台大幅 roll 或目标倾斜，需要改用 `minAreaRect` 的尺寸来判断长宽比。

另外一个容易踩的坑：**不同 OpenCV 版本的 `minAreaRect` 角度约定可能不同**。本仓库使用 OpenCV 4.5.4；换版本后，先用一个已知矩形验证 `long_edge_angle` 的输出，再相信配对结果。

## 3.8 第四步：两两配对与打分

### 左右排序

```cpp
const bool i_is_left = bars[i].rect.x <= bars[j].rect.x;
const std::size_t left = i_is_left ? i : j;
const std::size_t right = i_is_left ? j : i;
```

配对函数需要知道谁是左灯条、谁是右灯条，因为 `gap = right.x - (left.x + left.width)` 是有方向的。

### 五个硬性检查（含亮度一致性）

颜色门限在筛选灯条时已经做过（见 3.6）；配对阶段再加五个检查：

```cpp
double pair_score(const LightBar& left, const LightBar& right) {
  const double h1 = left.rect.height;
  const double h2 = right.rect.height;
  const double hmax = std::max(h1, h2);
  const double hmin = std::min(h1, h2);
  if (hmax <= 0.0) return -1.0;

  const double height_ratio = hmin / hmax;
  if (height_ratio < 0.6) return -1.0;          // 1. 高度比

  const double bmax = std::max(left.brightness, right.brightness);
  const double bmin = std::min(left.brightness, right.brightness);
  if (bmax <= 1.0 || bmin / bmax < 0.55) return -1.0;  // 2. 亮度比

  const double cy1 = left.rect.y + h1 / 2.0;
  const double cy2 = right.rect.y + h2 / 2.0;
  const double dy = std::abs(cy1 - cy2);
  if (dy > 0.45 * hmax) return -1.0;            // 3. 中心高度差

  const double gap = right.rect.x - (left.rect.x + left.width);
  if (gap <= 0.0) return -1.0;
  const double gap_ratio = gap / hmax;
  if (gap_ratio < 0.8 || gap_ratio > 2.8) return -1.0;  // 4. 间距比

  double angle_diff = std::abs(left.angle - right.angle);
  if (angle_diff > 90.0) angle_diff = 180.0 - angle_diff;
  if (angle_diff > 20.0) return -1.0;           // 5. 角度差

  return height_ratio + (1.0 - dy / hmax) +
         0.2 * (1.0 - std::abs(gap_ratio - 2.0) / 2.0) +
         0.8 * (1.0 - angle_diff / 20.0);
}
```

| 检查 | 阈值 | 物理含义 | 不满足说明 |
|---|---|---|---|
| 高度比 | `>= 0.6` | 两条灯条离相机距离接近，透视后高度应接近 | 一条太远/太近，可能不是同一块板 |
| 亮度比 | `>= 0.55` | 同一块装甲的两条灯是同一批灯，亮度应接近 | 背景里一明一暗的灯光组合，不是装甲 |
| 中心高度差 | `<= 0.45 * hmax` | 两条灯条应在同一水平线上 | 一上一下，不是同一块板 |
| 间距比 | `0.8 ~ 2.8` | 小装甲板两条灯条的间距约为灯条高度的 2 倍 | 太近可能是同一亮块拆开；太远可能不是同一块 |
| 角度差 | `<= 20°` | 两条灯条应近似平行 | 透视/倾斜太大，或不是同一块板 |

### 间距比为什么以 2.0 为中心

小装甲板的物理尺寸大致是：

```text
装甲板总宽 ≈ 135 mm
灯条宽   ≈ 10 mm
两条灯条之间的净间距 ≈ 135 - 2×10 = 115 mm
灯条高   ≈ 55 mm
gap / height ≈ 115 / 55 ≈ 2.09
```

所以评分公式里用 `2.0` 作为“最理想间距比”，是**从物理尺寸推出来的**，不是随便选的。

> **注意**：如果大装甲板的总宽接近 225 mm，`gap / height` 会接近 3.7，超过当前 `2.8` 的上限，会被直接拒绝。也就是说，当前配对参数是为**小装甲**调的；要支持大装甲，需要先确认实际像素几何，再放宽上限或按 `large_armor` 分支处理。

### 打分公式在做什么

```cpp
return height_ratio + (1.0 - dy / hmax) +
       0.2 * (1.0 - std::abs(gap_ratio - 2.0) / 2.0) +
       0.8 * (1.0 - angle_diff / 20.0);
```

| 项 | 范围 | 权重 | 含义 |
|---|---|---|---|
| `height_ratio` | `[0.6, 1]` | 1.0 | 高度越接近越好 |
| `1 - dy/hmax` | `[0.55, 1]` | 1.0 | 中心越对齐越好 |
| `1 - |gap_ratio-2|/2` | `[0.4, 1]` | 间距越接近 2 倍高度越好 |
| `1 - angle_diff/20` | `[0, 1]` | 0.8 | 角度越平行越好 |

**为什么既有硬阈值又有分数？**

- 硬阈值负责“排除明显不可能的组合”；
- 分数负责“在多个候选中排序，选最可信的”。

这比“只用阈值”更稳：阈值边界附近的组合仍然可以参与排序，只是分数较低。

## 3.9 第五步：贪心匹配

```cpp
std::sort(pairs.begin(), pairs.end(),
          [](const Pair& a, const Pair& b) { return a.score > b.score; });

std::vector<bool> used(bars.size(), false);
for (const auto& pair : pairs) {
  if (used[pair.left] || used[pair.right]) continue;
  used[pair.left] = true;
  used[pair.right] = true;
  // 生成 Armor ...
}
```

### 为什么贪心

- 一条灯条只能属于一块装甲板；
- 按分数从高到低选，分数最高的配对先占用灯条；
- 后面的配对如果碰到已占用的灯条就跳过。

复杂度：`O(n²)` 枚举 + `O(P log P)` 排序，`n` 是灯条数（通常个位数），完全够用。

### 贪心什么时候会错

如果真实的最优匹配需要“牺牲一个高分配对，换取两个中分配对”，贪心可能不是全局最优。例如：

```text
A-B: 3.0
B-C: 2.9
C-D: 2.8
```

贪心选 A-B，剩下 C-D 可以用，结果还不错。但如果：

```text
A-B: 3.0
B-C: 2.9
A-D: 2.8
```

贪心选 A-B，C、D 各自落单；全局最优可能是 B-C + A-D。当前场景灯条少、真实配对分数明显高，贪心足够。要更稳，可以用匈牙利算法/全局最大权匹配，但代码复杂度会上升。

**作者视角**：先问“这个场景需不需要全局最优”，再决定要不要引入更复杂的算法。不要为了“更高级”而增加维护成本。

## 3.10 第六步：用旋转矩形外侧长边输出

上一版用 `boundingRect` 拼角点，灯条一斜，bbox 的角就不在灯条上。现在改成
`minAreaRect` 的四个角点。但“取外侧角点”不能简单理解成“按 `axis` 投影取
最小/最大的两个点”——侧视时这会把四边形画成三角形。

### 为什么会退化成三角形

旧版 `side_corners()` 把灯条四角按 `axis` 投影排序，取最小/最大两个：

- 正面看时，排序是“左长边两点、右长边两点”，取两端没问题；
- 装甲板偏航后，灯条在图像里被压扁（宽度只剩 2~3 px），而透视/滚转让灯条
  上下端的投影差更大。排序可能变成“上短边两点、下短边两点”，取到的就是
  一条短边；
- 两个短边端点相距只有几像素，`cv::polylines(..., true)` 闭合后看起来就是
  三角形或一条斜线。

核心错误：**投影最小/最大的两个点，不一定是同一条边上的两个点**。

### 新 `outer_long_edge`：先找整条外侧长边

`minAreaRect::points()` 的四个点是环序，`(0,1)(2,3)` 和 `(1,2)(3,0)` 是两组
对边。先比较两组对边的长度和，长的那组是两条长边；再取中点离另一条灯条
中心更远的一条：

```cpp
std::array<cv::Point2f, 2> outer_long_edge(const LightBar& bar,
                                           const cv::Point2f& partner_center) {
  const auto& q = bar.quad;
  const double pair_a = cv::norm(q[0] - q[1]) + cv::norm(q[2] - q[3]);
  const double pair_b = cv::norm(q[1] - q[2]) + cv::norm(q[3] - q[0]);

  std::array<cv::Point2f, 2> edge_a;
  std::array<cv::Point2f, 2> edge_b;
  if (pair_a >= pair_b) {
    edge_a = {q[0], q[1]};
    edge_b = {q[2], q[3]};
  } else {
    edge_a = {q[1], q[2]};
    edge_b = {q[3], q[0]};
  }

  const cv::Point2f mid_a = 0.5f * (edge_a[0] + edge_a[1]);
  const cv::Point2f mid_b = 0.5f * (edge_b[0] + edge_b[1]);
  return cv::norm(mid_a - partner_center) >= cv::norm(mid_b - partner_center)
             ? edge_a
             : edge_b;
}
```

- 返回的两个点一定在同一条长边上，间距约等于灯条/装甲高度；
- 判断“朝外”用的是到伙伴灯条中心的距离，不依赖左右方向或投影符号。

### 新 `order_quad`：左右两组各自排上下

```cpp
std::array<cv::Point2f, 4> order_quad(std::array<cv::Point2f, 2> left,
                                      std::array<cv::Point2f, 2> right,
                                      const cv::Point2f& axis) {
  cv::Point2f down(-axis.y, axis.x);
  if (down.y < 0.0f) down = -down;

  if (left[0].dot(down) > left[1].dot(down)) {
    std::swap(left[0], left[1]);
  }
  if (right[0].dot(down) > right[1].dot(down)) {
    std::swap(right[0], right[1]);
  }

  return {left[0], right[0], right[1], left[1]};
}
```

- 不再对四个点全局排序，避免把同一条边的两点拆进上下两组；
- `{left[0], right[0], right[1], left[1]}` 就是左上、右上、右下、左下。

调用处：

```cpp
const auto left_outer = outer_long_edge(left_bar, right_bar.rotated.center);
const auto right_outer = outer_long_edge(right_bar, left_bar.rotated.center);

Armor armor;
armor.corners = order_quad(left_outer, right_outer, axis);
```

### 作者视角

- 先问“这两个点是不是同一条边”，再谈排序；几何算法里“取极值”经常把
  结构信息丢掉。
- 用 `yaw/roll` 扫描做回归：864 个姿态里旧版 11 帧退化、新版 0 帧。
  只看正面画面是发现不了这个 bug 的。
- 对比图：`docs/images/lesson03_corner_fix.png`。

### 和旧版的差别

| 项目 | 旧版 | 当前 |
|---|---|---|
| 角点来源 | `boundingRect` 的轴对齐角 | `minAreaRect` 的旋转角 |
| 倾斜灯条 | 角点不在灯条上 | 角点跟着灯条转 |
| 输出形状 | 轴对齐近似 | 可以是倾斜四边形/梯形 |
| `class_id` | -1 | -1 |
| 单灯条兜底 | 有 | 已删除（误检多） |

### `large_armor` 与 `confidence`

```cpp
const double armor_width =
    0.5 * (cv::norm(armor.corners[0] - armor.corners[1]) +
           cv::norm(armor.corners[3] - armor.corners[2]));
const double armor_height =
    0.5 * (cv::norm(armor.corners[0] - armor.corners[3]) +
           cv::norm(armor.corners[1] - armor.corners[2]));
// 降低阈值后，方形亮块（宽高比约 1.2）也能通过配对评分
if (armor_height < 1e-3 || armor_width / armor_height < 1.5) continue;
armor.large_armor =
    armor_height > 1e-3 && armor_width / armor_height > 2.5;
armor.class_id = -1;
armor.confidence = 1.0;
```

- `large_armor` 仍然只是粗略启发式：小装甲宽高比约 2.45，接近 2.5；
- `class_id=-1`：传统视觉不做车号识别；
- `confidence=1.0`：正常配对；当前已没有兜底分支，所以不会出现 0.5。

### 角点顺序是合同

```text
0 ───────── 1     左上 -> 右上
│           │
│  装甲板    │
│           │
3 ───────── 2     左下 -> 右下
```

顺序错了会画框交叉，第四讲 PnP 也会解出翻转的位姿。`order_quad` 的存在就是
为了把任意来源的四个点稳定地排成这个顺序。

## 3.11 第七步：单灯条兜底（已删除）

> **当前代码已删除这一分支。** 在仿真器实时画面里，目标两侧的灯条会被误当成
> 两块“单灯条装甲”，产生误检；用户反馈的误检主要来自这里。为了精度，当前
> 只保留正常双灯条配对，侧向只剩一条灯条时不输出。
>
> 下面保留旧实现，作为“为什么兜底需要谨慎”的记录。

```cpp
for (std::size_t i = 0; i < bars.size(); ++i) {
  if (used[i]) continue;
  const cv::Rect& bar = bars[i].rect;

  double nearest_left = 1e9;
  double nearest_right = 1e9;
  for (std::size_t j = 0; j < bars.size(); ++j) {
    if (!used[j] || j == i) continue;
    const cv::Rect& other = bars[j].rect;
    if (other.x + other.width <= bar.x) {
      nearest_left = std::min(
          nearest_left, static_cast<double>(bar.x - (other.x + other.width)));
    } else if (other.x >= bar.x + bar.width) {
      nearest_right = std::min(
          nearest_right, static_cast<double>(other.x - (bar.x + bar.width)));
    }
  }

  const bool has_left = nearest_left < 1e8;
  const bool has_right = nearest_right < 1e8;
  if (has_left == has_right) continue;

  const double height = bar.height;
  if (height < 15.0) continue;

  int x0 = bar.x;
  int x1 = bar.x + bar.width;
  if (has_left) {
    x1 = bar.x + static_cast<int>(2.2 * height);
  } else {
    x0 = bar.x + bar.width - static_cast<int>(2.2 * height);
  }
  int y0 = bar.y - static_cast<int>(0.35 * height);
  int y1 = bar.y + bar.height + static_cast<int>(0.45 * height);
  x0 = std::max(0, x0);
  y0 = std::max(0, y0);
  x1 = std::min(image.cols, x1);
  y1 = std::min(image.rows, y1);
  if (x1 - x0 < 10 || y1 - y0 < 10) continue;

  const cv::Rect box(x0, y0, x1 - x0, y1 - y0);
  const cv::Scalar mean = cv::mean(gray(box));
  double max_value = 0.0;
  cv::minMaxLoc(gray(box), nullptr, &max_value);
  if (mean[0] < 45.0 || max_value < 100.0) continue;

  Armor armor;
  armor.corners[0] = cv::Point2f(x0, y0);
  armor.corners[1] = cv::Point2f(x1, y0);
  armor.corners[2] = cv::Point2f(x1, y1);
  armor.corners[3] = cv::Point2f(x0, y1);
  armor.large_armor = false;
  armor.class_id = -1;
  armor.confidence = 0.5;
  armors.push_back(armor);
}
```

### 为什么需要兜底

侧面装甲只剩一条灯条可见时（被遮挡、在画面边缘、另一条灯条太暗），正常配对找不到第二条。如果没有兜底，这一帧就完全丢失目标。

### 逻辑拆解

1. 只看**未配对**的灯条；
2. 找它左右两侧最近的**已配对**灯条；
3. 只有一侧有已配对灯条时，才向另一侧扩展：
   - 如果左侧有，说明右侧是“空闲”的，向右扩展 `2.2 * height`；
   - 如果右侧有，向左扩展；
4. 上下各留 `0.35 * height` 和 `0.45 * height` 的边距；
5. 把框裁到图像范围内；
6. 用亮度均值和最大值确认不是纯黑背景；
7. 输出 `confidence = 0.5`。

### 风险和局限

- 这是**启发式**：扩展方向、扩展比例、亮度阈值都是为训练场调的；
- 可能把背景/别的装甲的一部分框进来；
- `confidence=0.5` 提醒下游“这是低可信候选”；
- 如果下游不做筛选，兜底会增加误检。

**作者视角**：兜底不是“免费的召回率”。它用误检换召回，必须让下游知道这个 trade-off。

## 3.12 一个可复现的实验：在 dataset 帧上验证

> 这一节验证当前传统视觉 + 旋转角点版本；单灯条兜底已删除。

仓库自带 5 帧仿真数据：

```text
simulation/simulator/dataset/images/frame_000001.jpg
simulation/simulator/dataset/label/frame_000001.txt
```

用传统视觉检测器跑 `frame_000001.jpg`，结果是：

- 二值图产生约 **1178** 个轮廓；
- 过滤后剩 **4** 条灯条：

| 灯条 | x | y | w | h | 长边角度 |
|---|---:|---:|---:|---:|---:|
| A | 583 | 204 | 9 | 60 | 92.44° |
| B | 718 | 206 | 11 | 64 | 92.86° |
| C | 880 | 207 | 17 | 60 | 77.66° |
| D | 495 | 203 | 10 | 36 | 101.31° |

- 候选配对及分数：

| 配对 | 分数 | 说明 |
|---|---:|---|
| A-B | 2.85 | 正常装甲板的两条灯条 |
| B-C | 2.28 | 几何上勉强通过，但不是同一块板 |
| A-D | 1.96 | D 太矮，分数低 |

- 贪心选择 A-B，生成一块正常装甲板；
- C、D 没有配对，当前版本**不做兜底**，直接忽略；
- 最终输出 **1 个 Armor**。

与标签对比：

```text
标签多边形（像素）:  x 584..726, y 205..267
检测角点（像素）:
  (585.0, 203.9)  (728.8, 206.1)
  (582.5, 262.9)  (725.7, 269.1)
多边形 IoU ≈ 0.928
```

这组角点来自两个灯条的 `minAreaRect` 外侧角，四条边会跟着灯条倾斜。
旧版用 `boundingRect` 时 IoU 约 0.90，且倾斜越大差异越明显；旋转角点
在近竖直帧上只是小幅改善，在大角度帧上才是关键。

> 这个实验你可以在本地复现。它比“看代码觉得对”更有说服力：**用数据验证**。

## 3.13 调参方法论

### 不要一上来调最终参数

正确顺序：

1. **可视化中间结果**：把 `binary`、轮廓框、灯条中心、配对连线分别显示出来；
2. **确认每一步的输入输出**：灯条有没有被漏掉？是不是被面积/宽高比过滤了？
3. **收集多帧数据**：不同距离、角度、光照、遮挡；
4. **一次只改一个参数**：否则不知道是哪个参数起的作用；
5. **记录指标**：检出率、误检率、角点误差、耗时；
6. **留验证集**：不要在所有帧上调到完美，然后在下一帧崩掉。

### 参数表

| 参数 | 当前值 | 含义 | 怎么推 |
|---|---|---|---|
| 灰度阈值 | 150 | 亮/暗分界 | 看直方图，取双峰之间的谷 |
| 最小面积 | 30 | 去噪点 | 预期最小灯条面积的一半左右 |
| 最大面积 | 5000 | 去大亮块 | 预期最大灯条面积的数倍 |
| 最小宽度 | 2 | 灯条宽度下限 | 远距离灯条至少 2 px |
| 最小高度 | 10 | 灯条高度下限 | 远距离灯条至少 10 px |
| 最小高宽比 | 2.0 | 竖直细长 | 物理灯条的高宽比 |
| 高度比下限 | 0.6 | 两灯条高度接近 | 透视/距离差的容忍度 |
| 中心高度差 | 0.45×hmax | 同一水平线 | 安装/透视误差 |
| 间距比范围 | 0.8~2.8 | 同一块板 | 小装甲物理尺寸 |
| 间距比理想值 | 2.0 | 评分峰值 | `(135-20)/55 ≈ 2.09` |
| 角度差上限 | 20° | 两条灯条平行 | 透视/倾斜容忍度 |
| 兜底 | — | 已删除 | 当前场景误检多；只保留正常双灯条配对 |

### 一个实用的调参脚本思路

```python
# 伪代码
for threshold in [120, 130, 140, 150, 160, 170]:
    for frame in frames:
        armors = detect(frame, threshold=threshold)
        # 记录：检出数、与标签的 IoU、误检数
    print(threshold, precision, recall)
```

不要只调一个参数看一帧；要做**参数 × 数据**的矩阵。

## 3.14 性能：先测量，再优化

> 当前传统视觉 + 旋转角点版本实测约 `1.0–1.3 ms/帧`。3.2.11 的
> 48 ms/帧是已回退的神经网络实验数据，仅作对照。

### 实测结果

在作者机器上，用旧版传统视觉 `lesson03_detection`，对 5 张 1440×1080 dataset 帧，Release 编译，50 次平均：

| 帧 | 耗时 |
|---|---:|
| frame_000001 | 1.263 ms（首次/缓存影响） |
| frame_000002 | 0.315 ms |
| frame_000003 | 0.352 ms |
| frame_000004 | 0.377 ms |
| frame_000005 | 0.419 ms |

同一台机器上：

| 操作 | 耗时 |
|---|---:|
| `cv::cvtColor` RGB→BGR（1440×1080） | 0.043 ms |
| 4.6 MB `vector` 拷贝 | 0.129 ms |
| `cv::Mat::clone` | 0.138 ms |

**结论**：

- 检测本身是亚毫秒到毫秒级，远低于 28 ms 的帧预算；
- 图像拷贝/颜色转换也是亚毫秒级；
- 真正的延迟更可能来自 ROS2 传输、回调调度、显示、等待下一帧；
- 你的机器/编译选项/图像内容不同，数值会变，**以你自己的测量为准**。

### 怎么测

```cpp
const auto t0 = Clock::now();
const auto armors = training::lesson03_detection(input->image);
const auto t1 = Clock::now();
std::cout << "detect "
          << std::chrono::duration<double, std::milli>(t1 - t0).count()
          << " ms\n";
```

不要每帧都打印（打印本身很慢），可以每 100 帧统计一次平均/最大/最小。

### 可能的优化

- **ROI**：如果目标总在画面中心附近，只处理中间区域；但会降低视野覆盖，需权衡；
- **降采样**：先缩小图像找灯条，再在原图精细定位角点；
- **减少分配**：复用 `gray`、`binary` 缓冲区；
- **避免每帧重新创建 `std::vector`**：可以复用；
- **提前退出**：没有亮像素时直接返回空。

**不要在没有测量的情况下优化**。作者见过太多“把代码改复杂了，结果更慢”的例子。

## 3.15 失败模式与升级路径

> 下表是当前传统视觉版本的失败模式；神经网络实验的记录见 3.2。

| 现象 | 可能原因 | 处理 |
|---|---|---|
| 灯条完全检不到 | 阈值太高、曝光变化、灯条不亮 | 看直方图，调阈值/曝光 |
| 灯条被拆成多个 | 阈值太高、灯条中间暗 | 形态学闭运算、降低阈值 |
| 灯条被合并 | 阈值太低、背景亮 | 提高阈值、加形态学开运算 |
| 正常装甲板配对失败 | 间距/角度超阈值、灯条倾斜 | 打印候选对，检查是哪一项拒绝 |
| 同一块板被配成多个 | 贪心/阈值太松 | 收紧几何约束、加 NMS |
| 大装甲板检不到 | 间距比超 2.8 | 放宽上限或按大装甲分支 |
| 小装甲板被标成 large | 宽高比接近 2.5 | 重新标定阈值或不用该字段 |
| 兜底误检多 | 扩展区域有亮背景 | 当前已删除兜底分支，优先保证精度 |
| 倾斜时漏检 | bbox 宽高比失真 | 用 minAreaRect 的尺寸 |
| 数字识别缺失 | 本实现不做 | `class_id=-1`；需要时加分类器 |

### 什么时候换神经网络（本仓库已经换了）

传统视觉的假设是“灯条亮、竖直、成对、背景暗”。如果场景不满足：

- 强光/反光/复杂背景；
- 大角度倾斜；
- 灯条颜色/亮度变化；
- 需要同时识别数字/装甲类型；
- 需要更高的召回率；

神经网络更合适。本仓库当前已经换成 3.2 的 YOLO26n-Pose 版本。换网络时**接口不变**：

```cpp
std::vector<Armor> lesson03_detection(const cv::Mat& image);
```

只要仍然输出四个有序角点、`large_armor`、`class_id`、`confidence`，第四、五讲不用改。这就是分层设计的价值。

## 3.16 第三讲检查点（当前传统视觉）

> 神经网络实验的检查点见 3.2.13。

- [ ] 能画出检测的完整流程；
- [ ] 能解释阈值从 150 改成 120 的原因，并会用直方图分别验证近处/远处帧；
- [ ] 能解释四个灯条过滤条件；
- [ ] 能解释 `minAreaRect` 的 `angle` 和长边方向；
- [ ] 能解释四个配对约束的物理含义；
- [ ] 能推导间距比为什么以 2.0 为中心；
- [ ] 能解释贪心匹配的步骤和局限；
- [ ] 能解释 `boundingRect` 角点和 `minAreaRect` 外侧长边的区别；
- [ ] 能解释 `outer_long_edge`/`order_quad` 如何保证角点顺序、为什么侧视不会再退化成三角形；
- [ ] 能解释角点顺序为什么重要；
- [ ] 能解释 `large_armor` 和 `confidence` 的可靠性边界；
- [ ] 能解释为什么删除单灯条兜底；
- [ ] 能复现 3.12 的实验，并说出结果；
- [ ] 能自己测一次检测耗时。

---

# 第 4 章　三讲之间的接缝

前面三讲不是三个孤立的练习，而是一条流水线。作者水平的一个重要标志，是**知道接缝在哪里、接缝坏了会怎样**。

## 4.1 合同表

| 生产者 | 消费者 | 数据 | 关键合同 |
|---|---|---|---|
| IO `read()` | 第三讲 | `SensorData::image` | BGR、`CV_8UC3`、自有内存 |
| IO `read()` | 第四讲 | `timestamp`、`imu_q`、`bullet_speed` | steady_clock、四元数、m/s |
| 配置 | 第四讲 | `CameraCalibration` | 3x3 内参、畸变、相机→云台外参 |
| 第三讲 | 第四讲 | `vector<Armor>` | 四角有序（旋转矩形外侧长边）、像素坐标、空表示无目标、class_id=-1 |
| 第四讲 | 第五讲 | `optional<Target>` | IMU 稳定系、m、m/s、nullopt 表示无目标 |
| 第五讲 | IO `write()` | `Command` | 绝对角、rad、control/shoot |
| IO `write()` | 仿真器 | `VisionSendData` | 度、target_state、target_distance |

## 4.2 时间与坐标的流动

```text
仿真器时间戳（系统时钟）
   │  read(): age 映射
   ▼
SensorData::timestamp（steady_clock）
   │  第四讲：计算 dt、预测
   ▼
Target（IMU 稳定系）
   │  第五讲：弹道解算
   ▼
Command（绝对角，rad）
   │  write(): 度、符号、归一化
   ▼
VisionSendData（度）
```

任何一段的单位/坐标系错了，后面全错。**接缝处的 bug 最难查**，因为每一层单独看都“没问题”。

## 4.3 失败如何传播

| 失败点 | 表现 | 下游应该怎么做 |
|---|---|---|
| `read()` 返回 `nullopt` | 主循环不检测，`command` 默认 false | `write()` 发 `LOST_TARGET` |
| 检测返回空 | 第四讲拿不到 `Armor` | 返回 `nullopt`，第五讲不控制 |
| PnP 失败 | 第四讲无法解出位姿 | 返回 `nullopt` |
| 跟踪未建立 | 第四讲没有稳定目标 | 返回 `nullopt` |
| 弹道无解 | 第五讲无法产生安全解 | `Command::control=false` |
| 角度非有限 | IO 门控 | 发 `LOST_TARGET` |
| 非自瞄模式 | IO 门控 | 发 `LOST_TARGET` |
| `allow_fire=false` | IO 门控 | 只发 `CONVERGING` |

**原则**：失败要往“更安全”的方向传播，而不是“保持上一次的输出”。

## 4.4 如何独立测试每一段接缝

### 测试 IO 的 `SensorData`

- 启动仿真器；
- 在 `read()` 后打印 `image.cols/rows/type/channels`、`timestamp`、`imu_q`、`bullet_speed`；
- 转云台，确认 `imu_q` 变化；
- 用 `cv::imshow` 确认图像方向/颜色正确。

### 测试检测

- 用仿真器实时画面或 `simulation/simulator/dataset/images/frame_000001.jpg`；
- 调用 `lesson03_detection`；
- 把 `Armor::corners` 画回图像，检查四个角点是否贴合装甲板；
- 与标签对比角点误差/IoU；
- 倾斜目标要重点看：旧版 `boundingRect` 角点在大角度下会明显偏离，
  新版旋转角点应跟着灯条走。

### 测试第四讲（未来）

- 构造一个已知位姿的合成装甲板；
- 用 `solvePnP` 解算；
- 检查解出的位置/姿态是否回到合成值。

### 测试第五讲（未来）

- 构造静止目标、匀速目标；
- 检查 `Command` 的角度是否收敛；
- 检查 `control/shoot` 的门控。

## 4.5 端到端延迟预算

```text
拍摄
  │  传输 + 回调排队          ?
  ▼
read()
  │  图像转换 + 姿态转换       ~0.2 ms
  ▼
检测（传统视觉）             ~1.0–1.3 ms（神经网络实验 ~48 ms，未启用）
  │
  ▼
跟踪（未来）                ?
  │
  ▼
瞄准（未来）                ?
  │
  ▼
write() + 发布               ?
  ▼
云台收到
```

你要做的不是猜，而是**在每一段加计时**，找到最大项。当前检测不是瓶颈；IO 的图像拷贝和 ROS2 传输更值得关注。

---

# 第 5 章　作者是怎么工作的

这一章不讲代码，讲“写代码的方法”。如果你想达到和作者相同的水平，真正要练的是这些。

## 5.1 八步工作法

```text
1. 明确目标        自瞄最终输出什么？
2. 定义合同        输入/输出/单位/坐标系/失败表示
3. 画数据流        谁产生、谁消费、谁拥有
4. 搭最小骨架      能编译、能运行、能退出
5. 打通端到端      先显示图像，再做检测
6. 加可观测性      打印、可视化、ros2 topic
7. 调正确性        用数据验证，不靠感觉
8. 优化与加固      先测量，再优化；先 fail closed，再 fail fast
```

### 每一步的“完成标准”

| 步骤 | 完成标准 |
|---|---|
| 明确目标 | 能一句话说清“输入什么、输出什么” |
| 定义合同 | 能填出第 0.4 节的五问表 |
| 画数据流 | 能画出箭头和所有权 |
| 最小骨架 | 一条命令编译、一条命令运行、Ctrl+C 退出 |
| 端到端 | 图像窗口出现，话题能 echo |
| 可观测性 | 每个中间结果都能看到 |
| 正确性 | 至少有一个可复现的测试用例 |
| 优化与加固 | 有测量数据，有失败路径 |

## 5.2 怎么读陌生代码

作者读代码通常做五遍：

1. **看接口**：头文件、函数签名、结构体注释；先不关心实现。
2. **看数据流**：谁调用谁，数据从哪里来、到哪里去。
3. **看失败路径**：空值、错误、超时、退出。
4. **看边界**：单位、坐标系、时间、内存所有权。
5. **看实现**：这时候才逐行读算法。

对应到本仓库：

- 第一遍：`include/types.hpp`、`include/lessons.hpp`、`io/io_context.hpp`；
- 第二遍：`src/main.cpp`；
- 第三遍：`lesson02_io.cpp` 的 `nullopt`/门控、`lesson03_detection.cpp` 的空图保护；
- 第四遍：`config.cpp`、`types.hpp` 注释；
- 第五遍：检测算法细节。

## 5.3 怎么调试

### 先分层，再定位

```text
没有图像？
  ├─ 仿真器在跑吗？
  ├─ ROS_DOMAIN_ID 一致吗？
  ├─ source 了两个 setup.bash 吗？
  ├─ 话题存在吗？ros2 topic list
  ├─ 有数据吗？ros2 topic hz
  └─ 数据内容对吗？ros2 topic echo
```

### 二分法

- 怀疑检测：喂一张静态图，绕过 ROS2；
- 怀疑 IO：打印 `read()` 的输出，不调用检测；
- 怀疑坐标：用已知点/已知姿态验证；
- 怀疑时间：打印 `age`、`timestamp`、`dt`。

### 可观测性优先

作者写算法时，通常先写“能看见”的版本：

- 传统视觉：二值图 `imshow`、轮廓框 `rectangle`、灯条中心 `circle`、
  配对连线 `line`、最终角点 `polylines`；
- 神经网络：letterbox 后的 640×640 canvas、类别分数、映射回原图的关键点、
  NMS 前后的框、最终角点。

**看不到中间结果，就只能猜。**

## 5.4 怎么选参数/算法

### 从物理量推导

- 传统视觉阈值：看直方图，找双峰之间的谷；
- 传统视觉面积/宽高比：用物理尺寸 × 焦距 / 距离估算像素尺寸；
- 传统视觉间距比：用装甲板总宽、灯条宽、灯条高算；
- 神经网络置信度阈值：在验证集上扫描 precision/recall，不要照抄 0.35；
- NMS 阈值：用相邻装甲板和重复检测的实际 IoU 分布来选；
- 输入尺寸：在角点精度和推理耗时之间做权衡，改尺寸要重新验证。

### 用数据验证

- 收集多帧；
- 标注/对比；
- 计算 precision/recall/IoU；
- 做参数扫描；
- 留出验证集。

### 不要过拟合

如果你把参数调到“这 5 帧完美”，下一帧可能就崩。参数应该有物理意义，而不是“试出来的魔法数”。

## 5.5 怎么使用 AI（重要）

课程允许使用 AI，但作者的建议是：

1. **让 AI 解释，不要让它替你理解**：问“为什么”，而不是只问“帮我写完”。
2. **要求给替代方案**：例如“贪心和匈牙利算法在这个场景的取舍是什么？”
3. **要求给验证方法**：例如“我怎么证明时间戳映射是对的？”
4. **自己跑测试**：AI 说“应该可以”不等于可以；编译、运行、看数据。
5. **自己复述**：关掉对话，用自己的话讲一遍；讲不出来就是没懂。
6. **保留判断**：AI 可能给出看似合理但坐标系错误的代码；用已知点验证。

## 5.6 代码审查清单

提交前逐条检查：

- [ ] 每个函数都有明确的输入/输出合同（至少注释里写清楚）；
- [ ] 单位在边界转换，算法内部统一；
- [ ] 坐标系写清楚，不混用；
- [ ] 失败路径明确（`nullopt`/空/`control=false`）；
- [ ] 内存所有权清楚（`clone`/`cvtColor`/`Mat` 视图）；
- [ ] 时间戳单调、可比较；
- [ ] 没有魔法数，或者魔法数有注释/来源；
- [ ] 没有每帧重复加载配置/模型；
- [ ] 神经网络：letterbox 的 `scale/pad` 在前后处理中一致；
- [ ] 神经网络：关键点顺序已经按 `Armor::corners` 重排；
- [ ] 神经网络：没有误用 OpenCV 4.5.4 下不可靠的框输出；
- [ ] 没有无界阻塞；
- [ ] 退出路径清理资源；
- [ ] 编译无警告（`-Wall -Wextra -Wpedantic`）；
- [ ] 至少有一个可复现的测试/验证。

## 5.7 七天学习计划

| 天 | 目标 | 产出 |
|---|---|---|
| Day 1 | 跑通构建/仿真/主循环 | 能解释三个 target、能看到图像 |
| Day 2 | 读懂 `read()` | 能画出时间戳映射、图像所有权 |
| Day 3 | 读懂 `write()`/`close()` | 能画出门控链、能解释退出流程 |
| Day 4 | 复现传统视觉检测 | 能解释灯条、配对、贪心和旋转角点；有时间再对照神经网络实验 |
| Day 5 | 调参实验 | 参数扫描表 + 可视化 |
| Day 6 | 加固 IO | 加超时/编码检查/日志 |
| Day 7 | 独立验收 | 从零写一个最小 IO + 检测，跑通 |

## 5.8 自测评分表

| 能力 | 1 分 | 3 分 | 5 分 |
|---|---|---|---|
| 解释代码 | 能说出大概 | 能逐行解释 | 能解释为什么不是别的写法 |
| 复现 | 能抄 | 能不看书写出 | 能改接口/换场景 |
| 调试 | 会加打印 | 会分层定位 | 能用数据证明根因 |
| 调参 | 会改数 | 能解释参数来源 | 能做参数扫描/权衡 |
| 性能 | 知道要测 | 会测单步 | 能找到瓶颈并优化 |
| 安全 | 知道 fail closed | 能画门控链 | 能设计完整失效策略 |

如果你每一项都能到 4–5 分，就已经具备“独立写前三讲”的水平。

## 5.9 常见陷阱

1. **把 `cv::Mat` 视图当拥有内存**：消息释放后图像失效。
2. **用 `width * 3` 代替 `step`**：有 padding 时错行。
3. **用处理完时的姿态代替拍摄时姿态**：云台一转就偏。
4. **`int / int` 整数除法**：高宽比判断失真。
5. **角度不归一化**：179° 和 -179° 来回跳。
6. **`target_distance=-1` 在仿真器里等于停止**：协议和实现不一致。
7. **`latest_vision` 不超时**：反馈断了还在用旧数据。
8. **检测参数过拟合**：只在一帧上完美。
9. **把 `confidence` 当概率**：它不是校准过的。
10. **没测就优化**：把代码改复杂了，结果更慢。
11. **忘记 letterbox 的 `pad_x/pad_y/scale`**：关键点整体偏移。
12. **关键点顺序没重排**：画框交叉，PnP 姿态翻转。
13. **用模型 row 0–3 的框**：OpenCV 4.5.4 下数值不对；用关键点重建框。
14. **用宽高比 2.5 判断大装甲**：小装甲比值本来就接近 2.45。
15. **每帧重新加载 ONNX**：一帧几十毫秒变成几百毫秒。

---

# 附录 A　命令速查

## 构建与运行

```bash
# 编译主程序 + 消息
./scripts/build_training.sh

# 编译仿真器（首次较慢）
./scripts/build_simulator.sh

# 终端 1：仿真器
./scripts/run_simulator.sh

# 终端 2：培训程序
./scripts/run_training.sh
```

## ROS2 观察

```bash
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
export ROS_DOMAIN_ID=89

ros2 node list
ros2 topic list
ros2 topic info /image_raw -v
ros2 topic hz /image_raw
ros2 topic hz /vision_receive_data
ros2 topic echo /vision_receive_data --once
ros2 topic echo /vision_send_data --once
```

## 离线检测

不启动 ROS2，直接把一张图喂给第三讲，验证检测结果。注意：神经网络模型只对
训练分布内的图像有效；下面用 `<your-test-image>` 表示一张包含装甲板的测试图：

```cpp
// /tmp/offline_detect.cpp
#include "lessons.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <cstdio>

int main() {
  cv::Mat image = cv::imread("<your-test-image>");
  if (image.empty()) return 1;

  const auto armors = training::lesson03_detection(image);
  std::printf("detected %zu armors\n", armors.size());

  for (const auto& armor : armors) {
    std::vector<cv::Point> points;
    for (const auto& p : armor.corners) {
      points.emplace_back(cvRound(p.x), cvRound(p.y));
    }
    cv::polylines(image, points, true, cv::Scalar(0, 255, 0), 2);
  }
  cv::imwrite("/tmp/offline_detected.jpg", image);
}
```

编译并运行（利用已经编译好的检测对象文件，避免重新链接整个 ROS2 工程）：

```bash
g++ -O3 -std=c++17 -Iinclude -I/usr/include/eigen3 \
  /tmp/offline_detect.cpp \
  build/CMakeFiles/training_lessons.dir/lessons/lesson03_detection.cpp.o \
  $(pkg-config --cflags --libs opencv4) \
  -o /tmp/offline_detect

/tmp/offline_detect
```

如果 `pkg-config --libs opencv4` 不可用，可以把上面命令里的
`$(pkg-config --cflags --libs opencv4)` 换成：

```bash
-I/usr/include/opencv4 -lopencv_core -lopencv_imgproc -lopencv_imgcodecs
```

## 计时

```cpp
const auto t0 = Clock::now();
const auto armors = training::lesson03_detection(image);
const auto t1 = Clock::now();
std::cout << std::chrono::duration<double, std::milli>(t1 - t0).count()
          << " ms\n";
```

---

# 附录 B　单位、坐标系与所有权

| 数据 | 单位 | 坐标系 | 所有权 |
|---|---|---|---|
| `SensorData::image` | 像素 | 图像（左上原点，u 右，v 下） | `cv::Mat` 自有 |
| `SensorData::timestamp` | steady_clock | 时间轴 | 值 |
| `SensorData::imu_q` | 无量纲 | 消息发送端的姿态约定 | 值 |
| `SensorData::bullet_speed` | m/s | 标量 | 值 |
| `Armor::corners` | 像素 | 图像 | 值 |
| `Target::position` | m | IMU 稳定系，相对云台原点 | 值 |
| `Target::velocity` | m/s | IMU 稳定系 | 值 |
| `Command::yaw/pitch` | rad | 绝对角 | 值 |
| 消息 `yaw/pitch` | deg | 协议约定 | 值 |

---

# 附录 C　检测参数表

## 神经网络版（实验记录，当前未启用）

| 参数 | 当前值 | 说明 |
|---|---|---|
| 输入尺寸 | 640×640 | 训练 `imgsz=640`；改尺寸需要重新导出并验证 |
| padding | 114 | Ultralytics letterbox 默认灰边 |
| 类别数 | 14 | B1–B5、BO、BS、R1–R5、RO、RS |
| 输出 | `[1, 26, 8400]` | 4 框 + 14 类 + 8 关键点 |
| 置信度阈值 | 0.35 | 按数据扫描 precision/recall 调整 |
| NMS IoU | 0.45 | 类别无关的贪心 NMS |
| 关键点顺序 | 模型 LT/LB/RB/RT | C++ 重排为 `[0,3,2,1]` |
| 大装甲 | class 0/7 | B1/R1；不要用宽高比 2.5 |
| 模型路径 | `assets/models/armor_pose_opencv.onnx` | 可用 `ARMOR_POSE_MODEL` 覆盖 |

## 传统视觉版（当前实现）

| 参数 | 当前值 | 来源/推导 | 换场景时要做什么 |
|---|---|---|---|
| 灰度阈值 | 150 | 灯条峰值 ~195，背景更低 | 看直方图重新取谷 |
| 最小面积 | 30 | 远距离灯条面积 | 按距离/分辨率重算 |
| 最大面积 | 5000 | 近距离灯条面积上限 | 按分辨率重算 |
| 最小宽度 | 2 | 远距离灯条宽度 | 按分辨率重算 |
| 最小高度 | 10 | 远距离灯条高度 | 按分辨率重算 |
| 最小高宽比 | 2.0 | 灯条几何 | 倾斜场景改用 minAreaRect |
| 高度比 | 0.6 | 透视容忍 | 大角度时放宽 |
| 中心高度差 | 0.45×hmax | 安装/透视误差 | 大角度时放宽 |
| 间距比 | 0.8~2.8 | 小装甲尺寸 | 大装甲需放宽 |
| 间距比理想值 | 2.0 | `(135-20)/55` | 按实际装甲尺寸 |
| 角度差 | 20° | 倾斜容忍 | 大角度时放宽 |
| 兜底 | — | 已删除 | 当前场景误检多，只保留双灯条配对 |

---

# 附录 D　代码地图

| 文件 | 关键内容 | 建议阅读顺序 |
|---|---|---|
| `include/types.hpp` | 五个数据契约 | 1 |
| `include/lessons.hpp` | 第三/四/五讲签名 | 2 |
| `io/config.hpp/.cpp` | YAML、标定、校验 | 3 |
| `io/io_context.hpp` | IO 状态与生命周期 | 4 |
| `src/main.cpp` | 主循环、组装 | 5 |
| `lessons/lesson02_io.cpp` | Open/Read/Write/Close | 6 |
| `lessons/lesson03_detection.cpp` | 传统视觉 + 旋转角点 | 7 |
| `assets/models/armor_pose_opencv.onnx` | 神经网络实验模型（未启用） | 7.1 |
| `assets/models/README.md` | 实验记录、回退原因、转换说明 | 7.2 |
| `scripts/convert_armor_pose_onnx.py` | ONNX 转换实验脚本（未启用） | 7.3 |
| `configs/simulation.yaml` | 运行配置 | 随时 |
| `simulation/simulator/config.toml` | 仿真场景/视觉参数 | 调参时 |

---

# 附录 E　术语表

| 术语 | 含义 |
|---|---|
| IO | Input/Output，程序与外部世界的数据交换边界 |
| QoS | Quality of Service，ROS2 的传输质量策略 |
| best effort | 尽力投递，丢了不重传 |
| executor | 回调调度器，驱动 ROS2 回调执行 |
| `spin_some` | 处理当前已就绪的回调，不阻塞 |
| PnP | Perspective-n-Point，用 2D 点 + 3D 点解相机位姿 |
| 内参 | 焦距、主点等相机内部参数 |
| 外参 | 相机到云台/世界的旋转和平移 |
| 四元数 | 表示三维旋转的四个数，无万向锁 |
| 万向锁 | 欧拉角在某些姿态下丢失一个自由度 |
| 单应 | 平面到平面的投影变换 |
| IoU | Intersection over Union，两个框的重叠度 |
| ROI | Region of Interest，感兴趣区域 |
| ONNX | Open Neural Network Exchange，跨框架的模型交换格式 |
| DNN | Deep Neural Network；这里指 OpenCV 的 `cv::dnn` 推理模块 |
| letterbox | 保持长宽比缩放并补边，避免图像被拉伸 |
| blob | 神经网络输入张量，通常为 `NCHW` 布局 |
| anchor | 检测头在每个网格位置上的候选预测 |
| keypoint | 模型直接回归的关键点；本项目的四个装甲板角点 |
| NMS | Non-Maximum Suppression，抑制重叠的重复检测 |
| sigmoid | 把 logits 压到 `0..1` 的函数 |
| fail closed | 失败时进入安全状态（停止/不控制） |
| fail fast | 错误尽早暴露（启动时抛异常） |

---

# 附录 F　练习与提示

## 练习 1：时间戳

证明：如果 `age = now_ros - stamp`，那么 `steady_now - age` 就是拍摄时刻对应的 steady 时间点。说明这个证明依赖哪些假设。

**提示**：画两条时间轴，假设两钟速率一致，只在起点不同。

## 练习 2：图像所有权

如果 `read()` 里写成：

```cpp
data.image = cv::Mat(image_msg.height, image_msg.width, CV_8UC3,
                     image_msg.data.data(), image_msg.step);
latest_image.reset();
return data;
```

会发生什么？为什么？

**提示**：`cv::Mat` 的构造函数不会复制 `data`；`reset()` 会释放消息。

## 练习 3：角度归一化

比较 `std::fmod(yaw, 2π)` 和 `std::remainder(yaw, 2π)` 在 `yaw = 3π/2`、`yaw = -3π/2` 时的结果。哪个更适合云台角度？为什么？

**提示**：`fmod` 的符号跟随被除数；`remainder` 的结果在 `[-π, π]`。

## 练习 4：传统视觉参数

用 `frame_000001.jpg` 的直方图，找一个你认为合理的阈值，并解释它和 150 的差异。

**提示**：看灯条峰值、背景峰值、场地线灰度。

## 练习 5：传统视觉配对

手动计算 A-B、B-C、A-D 的分数，验证 3.12 的表。

**提示**：按公式逐项算，注意 `angle_diff` 要折叠到 `[0, 90]`。

## 练习 6：失败路径

如果 `latest_vision` 一直有值，但仿真器已经停止发布新反馈，`write()` 会怎样？怎么加超时？

**提示**：记录 `last_vision_time`，在 `read()`/`write()` 里比较 `Clock::now()`。

## 练习 7：换场景

如果把分辨率从 1440×1080 改成 720×540，哪些参数必须改？为什么？

**提示**：像素尺寸减半；阈值不一定变，面积/宽度/高度要变。

## 练习 8：从零实现传统视觉检测

不调用 `lesson03_detection`，自己写一个最小版本：

1. 灰度 + 阈值；
2. 找轮廓，筛选灯条；
3. 两两配对、打分、贪心；
4. 用 `minAreaRect` 的四个角点先找外侧长边，再取这一侧的两个端点；
5. 按左上、右上、右下、左下排序，画回原图。

然后和 `lesson03_detection.cpp` 对比，找出差异。

### 练习 8.1：旋转角点

把 `outer_long_edge` 改成直接使用 `boundingRect` 的四个角，观察倾斜目标上的
差异。解释为什么 `minAreaRect` 更贴合。

### 练习 8.2：为什么删除兜底

在实时画面上打开旧版单灯条兜底，观察目标两侧的灯条是否被误判成额外装甲板。
统计误检数，解释“召回 vs 精度”的取舍。

### 练习 8.3：神经网络实验（可选）

用 `assets/models/armor_pose_opencv.onnx` 复现 3.2 的流程：letterbox、
输出解析、关键点重排、NMS。然后在实时画面上观察类别跳变/漏检/误检，
解释为什么当前回退到传统视觉。

## 练习 9：输出布局（神经网络实验，可选）

给定输出 `[1, 26, 8400]`，写出：

- 第 `i` 个 anchor 的第 `c` 个类别分数怎么索引；
- 第 `i` 个 anchor 的第 `k` 个关键点的 x、y 怎么索引；
- 为什么 `26 = 4 + 14 + 8`。

**提示**：内存布局是 `row * anchors + i`。

## 练习 10：letterbox 映射（神经网络实验，可选）

一张 1440×1080 的图 letterbox 到 640×640。求 `scale`、`pad_x`、`pad_y`。
如果模型输出的关键点是 `(400, 300)`，它对应原图的哪个像素？

**提示**：`scale = min(640/1440, 640/1080)`；先减 pad，再除以 scale。

## 练习 11：关键点顺序（神经网络实验，可选）

模型输出四个点 `p0..p3`，顺序是左上、左下、右下、右上。写出
`Armor::corners` 的四个赋值，并解释为什么不能直接 `corners[i] = p[i]`。

**提示**：`Armor` 的顺序是左上、右上、右下、左下。

## 练习 12：NMS（神经网络实验，可选）

把 `kNmsIouThreshold` 从 0.45 改成 0.2 和 0.7，观察：
- 同一块装甲板会不会重复输出？
- 相邻装甲板会不会被误抑制？

**提示**：阈值越小，抑制越激进；越小越容易漏掉相邻目标。

## 练习 13：模型转换（神经网络实验，可选）

解释 `scripts/convert_armor_pose_onnx.py` 为什么要把 `Split` 换成 `Slice`，
以及为什么要物化广播常量。如果不做，OpenCV 4.5.4 会在哪一步失败？

**提示**：分别对应 import 阶段的 3 输出 Split，和 forward 阶段的 3D/4D
广播 `Mul`。

---

# 结语

如果你读完了这篇文档，记住三句话：

1. **接口比实现重要**：先把输入/输出/单位/坐标系/失败表示定清楚，再写算法。
2. **验证比感觉重要**：用数据、用已知点、用可视化证明你的代码是对的。
3. **边界比技巧重要**：时间、内存、安全门控、失败路径，才是工程代码和“能跑的实验代码”的区别。

做到这三点，你就不只是“看懂了这段代码”，而是具备了在新场景里重新写出它的能力。
