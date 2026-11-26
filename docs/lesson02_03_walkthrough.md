# 第二、三讲：检查、优化与代码讲解

> 零基础主线请看 [`lesson01_04_zero_basics_handbook.md`](lesson01_04_zero_basics_handbook.md)。
> 本文保留作为第二、三讲的逐段深度参考。

> 本文由上一轮对话中的最终回答整理保存，记录 `lesson02_io.cpp`、`lesson03_detection.cpp` 及相关构建配置的改动与讲解。
>
> **2026-11-17 第二次更新**：YOLO26n-Pose 实验版本在仿真器实时画面里出现
> 类别错误（B3/BS 跳动）、置信度低、漏检和误检，已回退到传统视觉。
> 当前第三讲是**传统视觉 + 旋转矩形外侧长边**；“二、第三讲”讲当前实现，
> “二·补”保留神经网络实验记录。`main.cpp`、`CMakeLists.txt` 也已同步回退。

> **2026-11-22 更新（本轮）：修了两个问题。**
>
> 1. **侧视时四边形退化成三角形**：旧 `side_corners()` 把灯条四个角按
>    `axis` 投影取两端，装甲板偏航时可能取到短边的两个角点，两点只差
>    几像素，闭合折线就画成三角形。现在改为按 `minAreaRect` 的环序找
>    外侧长边；`order_quad()` 也改成按左右两条边分别排上下。
> 2. **距离稍远就漏检**：6 m 处灯条灰度只有 `130~140`，低于原来的阈值
>    `150`；灯条只有 2~3 px 宽，轮廓还会断成几段，面积小于 30。
>    现在先加颜色门限排除红/橙色背景灯条，再把阈值降到 `120`、阈值后加
>    3×3 膨胀、面积下限降到 20、高度下限降到 8，并增加最终装甲宽高比
>    `>= 1.5` 和两条灯条亮度一致性的检查。仿真数据上 5~6 m 从 0% 提升到
>    100%，背景左上方的红灯误检也消失。
>
> 详细原理和验证数据见“二、第三讲”的 6、7 节；演示图见
> `docs/images/lesson03_corner_fix.png` 和 `docs/images/lesson03_live.png`。

## 本次改动总结（2026-11-17）

| 项目 | 本次改动 |
|---|---|
| 第三讲方案 | 从 YOLO26n-Pose 神经网络回退到传统视觉（灰度阈值 + 灯条配对 + 贪心） |
| 角点 | 从 `boundingRect` 轴对齐角点改为 `minAreaRect` 旋转矩形的**外侧角点**；新增 `side_corners()`、`order_quad()` |
| 误检 | 删除单灯条兜底分支；它在实时画面里把目标两侧灯条误判成额外装甲板 |
| 车号 | `class_id = -1`；`main.cpp` 不再显示错误的 `id`，只显示 `armor 置信度` |
| 构建 | `CMakeLists.txt` 移除 `dnn` 组件，当前构建不依赖神经网络 |
| 神经网络实验 | 模型、ONNX 转换脚本、实验讲解保留在 `assets/models/` 和“二·补”，当前不启用 |
| 验证 | 编译无警告；实时画面 1 块装甲、角点贴合；`frame_000001.jpg` IoU 约 0.928；检测约 1 ms/帧 |

**回退原因**：神经网络在仿真器实时画面里类别在 `B3/BS` 之间跳动，置信度约
`0.10–0.56`，出现漏检和误检；训练/验证集指标正常，说明是实时画面的域差异，
继续调阈值会放大误检。传统视觉 + 旋转角点在当前场景更稳定。

---

上一轮的“检查并优化第二、三讲”在权限确认处被打断；这一轮已经完成，并重新编译验证。

## 验证结果

- `./scripts/build_training.sh` 编译通过，`-Wall -Wextra -Wpedantic` 无警告。
- 当前传统视觉 + 旋转角点：仿真器实时画面稳定检出目标装甲板，四个角点贴合
  （`docs/images/lesson03_live.png`）；`frame_000001.jpg` 输出 1 块装甲板，
  与标签多边形 IoU 约 `0.928`。
- 2026-11-22 新增验证：864 个透视姿态扫描里，旧角点选择有 11 帧四边形
  退化，新实现 0 帧；仿真 5 m / 6 m 的检出率从 0% 提升到 100%，近处 5 帧
  数据集结果不变。
- 单灯条兜底已删除：它在实时画面里把目标两侧灯条误判成额外装甲板。
- 神经网络实验历史结果：实时画面类别在 B3/BS 之间跳动，置信度约 0.10–0.56，
  出现漏检/误检，因此回退。

## 改动清单

| 文件 | 改动 |
|---|---|
| `lessons/lesson02_io.cpp` | 重新整理结构；无数据时休眠避免空转；按 `step` 和 `rgb8/bgr8` 正确取图；角度统一用 `kPi` 和度/弧度常量；四元数归一化；`write()` 逻辑和注释整理 |
| `lessons/lesson03_detection.cpp` | **传统视觉 + 旋转角点**：灯条、配对、贪心；用 `minAreaRect` 外侧长边输出四边形；阈值 120 + 3×3 膨胀覆盖远距离；删除单灯条兜底；`class_id=-1` |
| `assets/models/armor_pose_opencv.onnx` | 保留神经网络实验模型（当前未启用）；来源和回退原因见 `assets/models/README.md` |
| `scripts/convert_armor_pose_onnx.py` | 保留 ONNX 转换实验脚本（当前未启用） |
| `src/main.cpp` | 画装甲板四边形、四个角点圆点、置信度文字（不再显示车号 id） |
| `CMakeLists.txt` | 保持 `core imgproc highgui calib3d`；给 `training_lessons` 打开警告 |
| `io/io_context.hpp` | 仅整理空行和声明顺序 |

---

# 一、第二讲：`lessons/lesson02_io.cpp`

## 1. 头文件、命名空间和常量

```cpp
#include "io_context.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include <opencv2/imgproc.hpp>

namespace training::io {
namespace {
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
}  // namespace
```

### 语法点

- `#include "..."`：项目自己的头文件用引号；`<...>` 给系统/第三方头文件。
- `namespace training::io { ... }`：C++17 的嵌套命名空间写法，等价于：

  ```cpp
  namespace training {
  namespace io {
  ...
  }
  }
  ```

- 匿名命名空间 `namespace { ... }`：里面的内容只在本 `.cpp` 文件可见，相当于“文件私有”。`kDegToRad`、`kRadToDeg` 不会和其他文件的同名变量冲突。
- `constexpr`：编译期常量。它比 `const` 更强，能在编译期参与计算。
- `kPi` 来自 `include/types.hpp`，值为 `3.14159265358979323846`。不再使用 `M_PI`，因为 `M_PI` 不是标准 C++ 的一部分。

## 2. `open()`：初始化 ROS2 节点和话题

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

### 语法点

- `rclcpp::ok()`：ROS2 上下文是否仍然有效。
- `rclcpp::init(0, nullptr)`：初始化 ROS2。参数本来是命令行参数，我们不需要转发，所以传 `0` 和空指针。
- `rclcpp::Node::make_shared("training_io")`：创建节点，返回 `std::shared_ptr<rclcpp::Node>`。`auto` 自动推导类型。
- `const auto sensor_qos = rclcpp::SensorDataQoS();`：
  - `SensorDataQoS()` 是一个临时的 QoS 配置对象。
  - `auto` 把它推导为 `rclcpp::SensorDataQoS`。
  - 这个 QoS 是“best effort”，适合高频传感器数据；仿真器两端用的也是这个配置，所以能通。
- `create_publisher<消息类型>(话题名, QoS)`：函数模板，尖括号里显式给出消息类型，返回发布者的 `shared_ptr`。
- `create_subscription<消息类型>(话题名, QoS, 回调)`：收到消息时自动调用回调。
- Lambda 表达式：

  ```cpp
  [this](sensor_msgs::msg::Image::SharedPtr msg) { latest_image = *msg; }
  ```

  - `[this]`：捕获当前 `IoContext` 对象指针，否则回调里访问不到 `latest_image`。
  - `(参数)`：ROS 传给回调的消息指针。
  - `*msg`：解引用 `shared_ptr`，得到消息对象；赋值给 `std::optional<消息>` 会拷贝一份消息。
  - 回调在 `spin_some()` 里执行，和 `read()` 在同一个线程，所以不需要加锁。

`/image_raw` 由仿真器发布，编码是 `rgb8`，分辨率 1440×1080；`/vision_receive_data` 提供 yaw/pitch/roll、弹速和工作模式。

## 3. `read()`：取一帧并转换成算法输入

```cpp
std::optional<SensorData> IoContext::read() {
  rclcpp::spin_some(node);

  if (!latest_image || !latest_vision) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return std::nullopt;
  }
  ...
}
```

### 语法点

- `std::optional<SensorData>`：返回值“可能有，也可能没有”。
  - `return std::nullopt;`：返回空。
  - `return data;`：返回一个实际值。
- `std::optional` 可以直接放在 `if` 里：`if (!latest_image)` 等价于 `if (!latest_image.has_value())`。
- `rclcpp::spin_some(node)`：执行当前已经排队的回调，然后立刻返回。ROS2 不会自动执行回调，必须由某个 executor 驱动；这里用的是手动循环。
- `std::this_thread::sleep_for(std::chrono::milliseconds(2))`：当前线程睡 2ms。
  - 不加这一句，主循环在没图像时会疯狂空转，占满一个 CPU 核。
  - `std::chrono::milliseconds` 是时间长度类型（duration）。

### 时间戳对齐

```cpp
auto& image_msg = *latest_image;
const rclcpp::Time image_ros_time(image_msg.header.stamp);
const rclcpp::Time now_ros_time = node->now();
const auto age = std::chrono::nanoseconds(
    (now_ros_time - image_ros_time).nanoseconds());
data.timestamp = Clock::now() - age;
```

### 语法点

- `auto& image_msg = *latest_image;`：拿到消息的**非 const 引用**，这样 `image_msg.data.data()` 返回可写指针。如果写 `const auto&`，后面构造 `cv::Mat` 会拿到 const 指针。
- `rclcpp::Time(...)`：从 ROS 的 `builtin_interfaces/msg/Time`（秒 + 纳秒）构造时间对象。
- `now_ros_time - image_ros_time`：两个 `rclcpp::Time` 相减得到 `rclcpp::Duration`。
- `.nanoseconds()`：把时长换算成 `int64_t` 纳秒。
- `std::chrono::nanoseconds(...)`：转成标准库的时长类型。
- `Clock::now() - age`：`steady_clock::time_point` 减去一个 duration，得到另一个 time_point。

为什么要绕这一圈？ROS 时间戳用的是系统时钟，而 `SensorData::timestamp` 和后续跟踪用的是 `steady_clock`。先算“这张图从采集到现在过了多久”，再用 `steady_clock::now()` 减掉这个年龄，就把两者对齐了。

### 图像转换

```cpp
const cv::Mat rgb(image_msg.height, image_msg.width, CV_8UC3,
                  image_msg.data.data(), image_msg.step);
if (image_msg.encoding == "bgr8") {
  data.image = rgb.clone();
} else {
  cv::cvtColor(rgb, data.image, cv::COLOR_RGB2BGR);
}
```

### 语法点

- `cv::Mat(rows, cols, type, data, step)`：
  - `rows = height`，`cols = width`。
  - `CV_8UC3`：8 位无符号、3 通道。
  - `data`：外部像素缓冲区。
  - `step`：每一行占多少字节。用消息里的 `step` 而不是 `width * 3`，可以兼容行末对齐填充。
  - 这个 `cv::Mat` **不拥有内存**，它只是包装 ROS 消息里的缓冲区。所以后面必须立刻 `clone()` 或 `cvtColor()` 生成自己拥有的 `data.image`。
- `image_msg.encoding == "bgr8"`：`std::string` 比较。仿真器发的是 `rgb8`。
- `rgb.clone()`：深拷贝。
- `cv::cvtColor(src, dst, code)`：颜色空间转换；这里把 RGB 转成 OpenCV 惯用的 BGR。
- 为什么 OpenCV 默认 BGR：历史原因，`cv::imread`、`imshow` 都按 BGR 处理；算法里保持 BGR 最省事。

### IMU 四元数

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

### 语法点

- 接口里的角度是**度**，Eigen 用**弧度**，所以乘 `kDegToRad`。
- `Eigen::AngleAxisd(angle, axis)`：轴角表示，`d` 表示 `double`。
- `Eigen::Vector3d::UnitY()` / `UnitX()` / `UnitZ()`：坐标轴单位向量。
- `AngleAxis * AngleAxis`：旋转复合。写成 `yaw * pitch * roll` 表示先 roll、再 pitch、再 yaw（作用到向量时从右往左）。
- `Eigen::Quaterniond(...)`：从旋转对象构造四元数。
- `normalize()`：数值计算后四元数可能轻微偏离单位长度，归一化避免后续旋转矩阵漂移。
- 这里的负号来自接口约定：`VisionRecvData.pitch` 的方向和 Eigen 右手旋转相反。仿真器发布时本身也做了 `pitch = -rot.1`。

### 为什么最后要 `latest_image.reset()`

```cpp
latest_image.reset();
return data;
```

- `reset()` 清空 `optional`，释放这一帧的消息内存。
- 下一次 `read()` 在下一帧到达前会返回 `nullopt`，保证**一帧只处理一次**。
- `latest_vision` 不清空，因为工作模式、弹速这些状态要持续保留。

## 4. `write()`：把算法命令发回仿真器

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
  ...
}
```

### 语法点

- ROS 消息是普通结构体，字段直接赋值。
- `msg.target_state` 是一个嵌套消息，里面还有 `data` 字段，所以要写 `msg.target_state.data`。
- `std::isfinite(x)`：判断 `x` 不是 NaN、也不是正负无穷。`<cmath>` 提供。
- `&&` 是**短路求值**：

  ```cpp
  latest_vision.has_value() && latest_vision->work_mode.data == 0
  ```

  如果 `latest_vision` 为空，右边不会执行，避免对空 `optional` 解引用。
- `latest_vision->` 是 `std::optional` 的 `operator->`，等价于 `(*latest_vision).`。

### 状态机和开火门控

```cpp
if (!should_control) {
  msg.target_state.data = 0;  // LOST_TARGET
} else if (command.shoot && config.allow_fire) {
  msg.target_state.data = 2;  // FIRE
} else {
  msg.target_state.data = 1;  // CONVERGING
}
```

- `0` = 丢失目标，仿真器收到后会停止跟随。
- `1` = 正在收敛/跟随。
- `2` = 开火。
- `config.allow_fire` 是配置文件里的安全开关，默认 `false`；即使算法请求开火，IO 层也必须拦住。

### 角度换算

```cpp
if (should_control) {
  msg.yaw = static_cast<float>(
      std::remainder(command.yaw, 2.0 * kPi) * kRadToDeg);
  msg.pitch = static_cast<float>(-command.pitch * kRadToDeg);
}
```

- `std::remainder(x, y)`：IEEE 余数，结果落在 `[-y/2, y/2]`。这里把 yaw 折到 `[-π, π]`，避免 180° 附近从 +179° 跳到 -179°。
  - 对比 `std::fmod(x, y)`：`fmod` 的符号跟随被除数，结果在 `(-y, y)`，不适合角度归一化。
- `static_cast<float>(...)`：消息字段是 `float32`，显式转换避免隐式窄化警告。
- pitch 取负号：接口的 pitch 方向与算法内部相反。

## 5. `close()`

```cpp
void IoContext::close() {
  if (vision_pub && node) {
    hnurm_interfaces::msg::VisionSendData msg;
    msg.header.stamp = node->now();
    msg.header.frame_id = "gimbal_link";
    msg.target_state.data = 0;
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

- 退出前先发一条 `LOST_TARGET`，告诉仿真器不要继续跟随。
- `shared_ptr.reset()` 释放订阅/发布者/节点。
- `rclcpp::shutdown()` 关闭 ROS2 上下文。
- `if (vision_pub && node)`：`shared_ptr` 可以直接当 `bool` 用，判断是否为空。

---

# 二、第三讲：`lessons/lesson03_detection.cpp`（当前实现）

> 下面这一章是**当前传统视觉版本**的逐行讲解。与旧版相比：角点从
> `boundingRect` 改为 `minAreaRect` 的旋转外侧长边；单灯条兜底已删除；
> `class_id=-1`。“二·补”的神经网络版本是实验记录，当前未启用。

## 1. 总体流程

```text
BGR 图
  → 灰度图
  → 阈值 120 得到二值图
  → 3x3 膨胀，把远处细灯条连成一条
  → 找外轮廓
  → 筛选竖直细长灯条
  → 两两配对，几何打分
  → 按分数贪心匹配
  → 用 minAreaRect 外侧长边输出四边形
  → 宽高比 < 1.5 的候选丢弃
  → （单灯条兜底已删除）
```

## 2. `LightBar` 和长边角度

```cpp
struct LightBar {
  cv::Rect rect;                    // 配对评分用
  cv::RotatedRect rotated;          // 中心、尺寸、角度
  std::array<cv::Point2f, 4> quad;  // 旋转四角，输出角点用
  double angle;                     // 长边方向，范围 [0, 180)
};

double long_edge_angle(const cv::RotatedRect& rotated) {
  double angle = rotated.angle;
  if (rotated.size.width < rotated.size.height) {
    angle += 90.0;
  }
  return std::fmod(angle + 180.0, 180.0);
}
```

### 语法点

- `struct` 默认成员是 `public`，适合这种简单数据聚合。
- `cv::Rect`：轴对齐矩形，成员是 `x, y, width, height`（都是 `int`）。
- `cv::RotatedRect`：旋转矩形，成员是 `center`、`size`、`angle`。
- `rotated.size.width` / `height`：`cv::Size2f` 的宽高。
- `std::fmod(a, b)`：浮点取余。
- `angle + 180.0` 再 `fmod 180`：把角度映射到 `[0, 180)`。

### 为什么这样算

OpenCV 4.5.4 的 `minAreaRect` 返回的 `angle` 描述的是 `size.width` 那条边的方向。灯条是细长的，我们想要**长边**方向：

- 如果 `width >= height`，长边就是 width 边，`angle` 已经是长边方向；
- 如果 `width < height`，长边是 height 边，方向要加 90°。

这个改动主要是让变量含义和注释一致。实际上配对时只比较两个角度的**差值**，而直线方向是 mod 180 的；所以即使之前写成反的，配对结果也基本不变——但现在的写法更清楚，也不容易在以后复用时踩坑。

## 3. `pair_score()`：两条灯条能不能组成装甲板

```cpp
double pair_score(const LightBar& left, const LightBar& right) {
  const double h1 = left.rect.height;
  const double h2 = right.rect.height;
  const double hmax = std::max(h1, h2);
  const double hmin = std::min(h1, h2);
  if (hmax <= 0.0) return -1.0;

  const double height_ratio = hmin / hmax;
  if (height_ratio < 0.6) return -1.0;

  // 两条灯条亮度应该接近，挡掉背景里一明一暗的灯光组合
  const double bmax = std::max(left.brightness, right.brightness);
  const double bmin = std::min(left.brightness, right.brightness);
  if (bmax <= 1.0 || bmin / bmax < 0.55) return -1.0;
  ...
}
```

### 语法点

- `int` 赋给 `double` 会自动提升（implicit conversion），不需要 `static_cast`。
- `std::max` / `std::min` 要求两个参数类型一致；这里都是 `double`。
- 返回 `-1.0` 表示“不合法”，调用方用 `if (score > 0.0)` 过滤。

### 五个检查

1. **高度比 `hmin / hmax >= 0.6`**
   同一块装甲板的两条灯条离相机距离接近，透视后高度也应该接近。

2. **亮度比 `bmin / bmax >= 0.55`**
   同一块装甲的两条灯条是同一批灯，亮度应该接近。`brightness` 在筛选灯条时
   用 `cv::mean(gray(box))[0]` 存下来。仿真背景里有一组一明一暗的灯，比值约
   0.49，会在这里被挡掉；远处两条灯条一起变暗时，比值仍然接近 1，不影响
   远距离检测。

3. **中心高度差 `dy <= 0.45 * hmax`**
   两条灯条应该在同一水平线上，不能一上一下。

4. **间距比 `0.8 <= gap / hmax <= 2.8`**
   `gap` 是左灯条右边缘到右灯条左边缘的距离。太小可能是同一个亮块被拆开，太大可能不是同一块板。

5. **角度差 `<= 20°`**
   两条灯条应该近似平行。直线方向是 mod 180 的，所以：

   ```cpp
   double angle_diff = std::abs(left.angle - right.angle);
   if (angle_diff > 90.0) angle_diff = 180.0 - angle_diff;
   ```

### 评分公式

```cpp
return height_ratio + (1.0 - dy / hmax) +
       0.2 * (1.0 - std::abs(gap_ratio - 2.0) / 2.0) +
       0.8 * (1.0 - angle_diff / 20.0);
```

- 高度越接近、中心越对齐、间距越接近 2 倍灯条高度、角度越平行，分数越高。
- 权重是调出来的，不是唯一正确答案；重点是理解每一项在约束什么。

## 4. 提取灯条

```cpp
cv::Mat gray;
cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

cv::Mat binary;
cv::threshold(gray, binary, 120, 255, cv::THRESH_BINARY);
// 远处灯条只有 2~3 px 宽，先膨胀再找轮廓，避免断成几段。
cv::dilate(binary, binary,
           cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));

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

  // 颜色门限：训练场景的目标灯条是蓝/青色；背景里的红/橙色灯条不参与配对。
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

### 语法点

- `std::vector<std::vector<cv::Point>>`：每个轮廓是一个点集。
- `cv::findContours`：
  - `RETR_EXTERNAL`：只取最外层轮廓，不关心灯条内部的孔洞。
  - `CHAIN_APPROX_SIMPLE`：压缩直线段，只保留拐点。
- `cv::boundingRect`：轴对齐外接矩形。
- `cv::contourArea`：轮廓面积（像素²）。
- `static_cast<double>(box.height) / box.width`：
  - 如果直接写 `box.height / box.width`，两个 `int` 相除会做整数除法，小数部分被截断。
  - 先转成 `double`，结果才是浮点。
- `cv::mean(image(box))`：返回一个 `cv::Scalar`，四个分量依次是 B、G、R、A；
  这里用 BGR 判断颜色。`mean_bgr[2]` 是红色通道，`[0]` 是蓝色，`[1]` 是绿色。
- `LightBar{box, rotated, quad, long_edge_angle(rotated), brightness}`：
  聚合初始化，按成员声明顺序赋值。
- `cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3))`：生成 3×3 椭圆核。
- `cv::dilate(src, dst, kernel)`：把白色区域向外扩张一圈。灯条会变粗 1~2 px，断开的几段也会连起来。
- `rotated.points(quad.data())`：把旋转矩形的四个角点写进 `quad`。OpenCV 给出的四个点是**环序**（相邻点才是一条边），后面靠这个顺序把灯条拆成两组对边。
- `push_back` 会拷贝；也可以写 `bars.emplace_back(LightBar{...})`，但这里对象很小，差别不大。

### 参数为什么是这些数

- **颜色门限**：训练场景里目标装甲是蓝方，灯条颜色是蓝/青色（`B`、`G` 高、`R` 低）；
  背景里误检的红/橙色灯条 `R` 明显高于 `B`、`G`。只要 `R > B + 40` 且
  `R > G + 40` 就跳过。这是**场景假设**：如果以后要打红方，这条规则要反过来
  （蓝方背景灯被排除）或者直接去掉，改用别的约束。
- 阈值 `120`：3 m 时灯条峰值约 195，150 足够；但 6 m 时灯条只占 2~3 px 宽，
  抗锯齿和光照衰减会把灰度峰值压到 `130~140`，150 会整条漏掉。120 是能覆盖
  远处暗灯条、又不至于把背景噪声全放进来的折中。
- `dilate` 3×3：远处 2~3 px 宽的灯条用 `findContours` 容易断成几段，`contourArea`
  也会因为像素是斜着排的而算得很小。膨胀把灯条连成一条，代价是角点外扩约 1 px。
- 面积 `20..5000`：下限从 30 降到 20，因为远处灯条面积本来就小；上限挡大块亮面。
- 宽高比 `>= 2.0`：灯条是竖长条，这条在远处也不能放松，否则方形亮块会混进来。
- `height >= 8`：下限从 10 降到 8；再小就只剩几个像素，配对和角点都没有意义。

## 5. 配对和贪心

```cpp
struct Pair {
  std::size_t left;
  std::size_t right;
  double score;
};
std::vector<Pair> pairs;
for (std::size_t i = 0; i < bars.size(); ++i) {
  for (std::size_t j = i + 1; j < bars.size(); ++j) {
    const bool i_is_left = bars[i].rect.x <= bars[j].rect.x;
    const std::size_t left = i_is_left ? i : j;
    const std::size_t right = i_is_left ? j : i;
    const double score = pair_score(bars[left], bars[right]);
    if (score > 0.0) pairs.push_back(Pair{left, right, score});
  }
}
```

### 语法点

- `std::size_t`：无符号整数类型，专门用来表示大小/下标；`bars.size()` 返回的就是它。
- 内层从 `j = i + 1` 开始，避免自己和自己配对、也避免重复配对。
- `i_is_left ? i : j`：三目运算符，选下标更小的作为左灯条。
- `Pair{left, right, score}`：聚合初始化。

```cpp
std::sort(pairs.begin(), pairs.end(),
          [](const Pair& a, const Pair& b) { return a.score > b.score; });

std::vector<bool> used(bars.size(), false);
for (const auto& pair : pairs) {
  if (used[pair.left] || used[pair.right]) continue;
  used[pair.left] = true;
  used[pair.right] = true;
  ...
}
```

- `std::sort(begin, end, comp)`：第三个参数是比较函数，返回 `true` 表示 `a` 应该排在 `b` 前面。`a.score > b.score` 得到降序。
- 比较函数必须满足“严格弱序”，不能随手写 `>=`。
- `std::vector<bool> used(n, false)`：构造 `n` 个 `false`。
  - `std::vector<bool>` 是特化版本，按位存储；`used[i]` 返回一个代理对象，能当 `bool` 用。
- 贪心的含义：分数最高的配对先占用两条灯条；后面的配对只要碰到已占用的灯条就跳过。这样一块装甲板不会重复使用同一条灯条。

## 6. 输出角点（旋转矩形外侧长边）

> **2026-11-22 修复。** 旧版把灯条四个角直接按 `axis` 投影取两端；装甲板
> 偏航时可能取到同一条短边的两个角点，两点只差几个像素，四边形会退化成
> 三角形。现在改成先找“外侧长边”，再按左右两组排角点。

### 6.1 现象与复现

用透视投影生成装甲板图像，扫 `yaw = ±60°`、`roll = 0~15°`，共 864 个姿态。
旧实现 270 次检出里有 **11 帧退化**：四边形最短边约 4 px，最长边 30~50 px。

一个具体例子（`yaw = 45°`、`roll = 5°`）：

```text
左灯条取到：(530.0, 653.9)  (534.1, 654.1)   // 相距 4.1 px，是同一条短边
右灯条取到：另一条短边的两点
```

`cv::polylines(..., true)` 把四个点闭合起来，看起来就是一条斜线或三角形。

![角点修复前后对比](images/lesson03_corner_fix.png)

> 左列旧版，右列新版；蓝线是真实的投影角点，绿线是检测输出。旧版两组角点
> 各自重合、连线穿过装甲板；新版贴住两侧真实长边。

### 6.2 根因：投影极值点不等于同一条边

旧 `side_corners()`：

```cpp
std::array<cv::Point2f, 2> side_corners(const LightBar& bar,
                                        const cv::Point2f& direction,
                                        bool take_min) {
  std::array<cv::Point2f, 4> points = bar.quad;
  std::sort(points.begin(), points.end(),
            [&](const cv::Point2f& a, const cv::Point2f& b) {
              return (a - bar.rotated.center).dot(direction) <
                     (b - bar.rotated.center).dot(direction);
            });
  return take_min ? std::array<cv::Point2f, 2>{points[0], points[1]}
                  : std::array<cv::Point2f, 2>{points[2], points[3]};
}
```

- 正面看时，四个角按 `axis` 投影的排序是“左长边两点、右长边两点”，取两端没问题。
- 装甲板偏航后，灯条在图像里被压扁（宽度只剩 2~3 px）；透视和滚转又会让
  灯条上下端沿 `axis` 的投影差变大。排序可能变成“上短边两点、下短边两点”，
  这时取最小/最大的两个点，取到的就是一条**短边**。
- 核心错误：**“投影最小/最大的两个点”不等于“同一条边”**。

旧 `order_quad()` 也建立在同一个假设上：它把四个点全局按 `down` 排序，默认
前两个是上边、后两个是下边。一旦输入不是左右各一条完整长边，就会把同一灯条
上的两个点拆进上下两组，顺序错乱，甚至自交。

### 6.3 新实现第一步：找朝外的长边

`minAreaRect::points()` 给出的四个点是**环序**，所以 `(0,1)(2,3)` 和
`(1,2)(3,0)` 是两组对边：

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

- `pair_a` / `pair_b` 是两组对边的长度和；灯条 `height > width`，长的那组就是长边组。
- 两条长边里，中点离**另一条灯条中心**更远的一条朝外。
- 返回的两个点必然在同一条长边上，间距约等于灯条/装甲高度，不可能再出现 4 px 的边。

### 6.4 新实现第二步：按左右两组排合同顺序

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

- `axis` 从左灯条指向右灯条；`down` 是 `axis` 的垂直方向，并统一翻到图像下方。
- 左组、右组各自按 `down` 排序，分别得到这一侧的上、下两点。
- `{left[0], right[0], right[1], left[1]}` 正好是左上、右上、右下、左下。
- 不再对四个点做全局排序，避免把同一条边的两点拆开。

调用处：

```cpp
const LightBar& left_bar = bars[pair.left];
const LightBar& right_bar = bars[pair.right];

cv::Point2f axis = right_bar.rotated.center - left_bar.rotated.center;
const float length = std::hypot(axis.x, axis.y);
if (length < 1e-3f) continue;
axis *= 1.0f / length;   // 从左灯条指向右灯条

const auto left_outer = outer_long_edge(left_bar, right_bar.rotated.center);
const auto right_outer = outer_long_edge(right_bar, left_bar.rotated.center);

Armor armor;
armor.corners = order_quad(left_outer, right_outer, axis);
```

### 6.5 知识点

1. **`minAreaRect::points()` 是环序**：实现按矩形四条边依次生成，相邻点才是
   一条边。这是“按对边分组”的前提。
2. **对边分组不要看 `size.width/height` 谁大**：OpenCV 4.5.4 的 `angle` 约定和
   新版本不同，直接比较尺寸或角度容易踩版本坑；比较两组对边的实际长度更稳。
3. **外侧判定用边的中点**：不要只按 `axis` 投影选点；先选出整条边，再用
   “哪条边的中点离伙伴灯条中心更远”判断朝外。与左右顺序、方向符号都无关。
4. **顺序是合同**：`Armor::corners` 必须是左上、右上、右下、左下。第四讲 PnP
   会直接按这个顺序对应 3D 物体点，顺序错了会解出翻转位姿。
5. **退化保护**：接近侧视的装甲板投影会非常扁，这是几何事实；检测至少保证
   四个点不重合、不交叉，再由宽高比检查决定要不要输出。
6. **验证方法**：用 `yaw/roll` 扫描比只看一两帧可靠；对每个四边形检查凸性、
   自交、最短边/最长边比，才能量化“卡成三角形”这类问题。

### 6.6 和旧版 bbox 的区别

```text
旧版：left.rect.x/y + right.rect.x+width/y  -> 轴对齐 bbox 角点
新版：minAreaRect 的四角 -> 取外侧长边 -> order_quad
```

灯条倾斜时，bbox 的角不在灯条上；旋转角点跟着灯条走。`frame_000001.jpg`
上两者差异较小（近竖直），倾斜越大差异越明显。

### 6.7 `large_armor` 说明

`armor_width / armor_height > 2.5` 是粗略启发式：小装甲宽高比约 2.45，
接近阈值；训练场都是小装甲。如果第四讲要用它选物理宽度，需要重新标定。

## 7. 远距离检测（2026-11-22 新增）

### 7.1 问题

原实现只在 3 m 左右稳定；靶车稍微远一点（5 m、6 m）就 0 检出。

### 7.2 测量：远处到底差在哪

在仿真器里把靶车放到不同距离，用 ROS2 订阅 `/image_raw` 存帧，再离线跑
`lesson03_detection()`。6 m 的一帧里，两条灯条的真实数据是：

```text
灯条宽高：2~3 px × 15~20 px
灰度峰值：132~140          // 原来的阈值 150 一个像素都不过
轮廓面积：10~35（斜着排的细条，contourArea 比像素个数小）
5 m 时其中一条灯条只有 2 px 宽，面积约 14，低于原来的面积下限 30
6 m 时左灯条还被切成 10 + 8.5 两段
```

对比结果：

| 距离 | 旧实现 | 新实现 |
|---|---|---|
| 3 m | 9/9* | 9/9* |
| 5 m | 0/10 | 10/10 |
| 6 m | 0/10 | 10/10 |
| 8 m | 靶车被场地中央台子挡住，未验证 | 未验证 |

\* 3 m 每组 10 帧里第一帧是仿真器刚启动的黑图，不计入。

> 8 m 以上在仿真训练场里靶车会被台子遮挡，不能直接验证。把 3 m 的靶车区域
> 按比例缩小来模拟远处像素尺寸：新实现能检到约 7.5 m（缩小 2.5 倍），缩小
> 3 倍（约 9 m）后灯条只剩 1~2 px，传统视觉开始不稳定。

### 7.3 五处改动

**第一步先做颜色排除**：训练场景的目标装甲是蓝方，灯条是蓝/青色；背景里
误检的那组灯是红色/橙色。先按颜色把暖色灯条挡掉，再调灰度：

```cpp
// 1) 颜色门限：R 明显高于 B、G 的灯条不参与配对
const cv::Scalar mean_bgr = cv::mean(image(box));
if (mean_bgr[2] > mean_bgr[0] + 40.0 &&
    mean_bgr[2] > mean_bgr[1] + 40.0) {
  continue;
}
```

然后再调灰度、膨胀和尺寸：

```cpp
// 2) 阈值：远处灯条灰度只有 130~140
cv::threshold(gray, binary, 120, 255, cv::THRESH_BINARY);

// 3) 膨胀：2~3 px 宽的灯条容易断成几段
cv::dilate(binary, binary,
           cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));

// 4) 尺寸下限：远处灯条本来就小
if (area < 20.0 || area > 5000.0) continue;
if (box.width < 2 || box.height < 8) continue;

// 5) 亮度一致性：同一块装甲的两条灯条亮度应该接近
const double brightness = cv::mean(gray(box))[0];
// pair_score 里：
if (bmin / bmax < 0.55) return -1.0;
```

以及配对完成后的宽高比检查：

```cpp
// 阈值降低后，场景里一些方形亮块（宽高比约 1.2）也能通过配对评分
if (armor_height < 1e-3 || armor_width / armor_height < 1.5) continue;
```

**颜色门限的取值**：真实目标灯条的 `R` 只有个位数，`B`、`G` 约 140~165；
误检红/橙灯的 `R` 约 85~158，`G` 约 30~63，`B` 约 3~13。所以
`R > B + 40` 且 `R > G + 40` 能干净地区分。这个规则是**蓝方场景假设**：
打红方时要把规则反过来（或去掉），否则会把真实红方灯条也排除掉。

**亮度检查是第二条保险**：背景里一组灯可能颜色相近但一明一暗。实测误检
组合的亮度比只有 `0.49`，真实装甲板两条灯约 `0.77`（远处一起变暗时接近 1），
所以再用 `bmin / bmax >= 0.55` 兜一层。颜色门限已经能挡掉本次的红灯误检，
亮度检查用于防止别的“同色但亮度不一致”的组合。

- 小装甲真实宽高比约 2.45，大装甲约 4；侧视 60° 时投影会降到约 1.2，
  这种视角 PnP 本来就不可靠，不如不输出。
- 3×3 膨胀会让角点外扩约 1 px；相比配对角点选错，这个误差可以接受。

### 7.4 取舍与边界

- **颜色门限是本场景假设**：当前训练目标都是蓝方，所以排除 `R` 主导的
  暖色灯条。如果以后要检测红方装甲，必须把规则反过来（排除蓝/青色背景灯）
  或者去掉，改用运动/形状等与时序有关的约束。
- 降低阈值 + 膨胀会增加候选，靠颜色门限、灯条宽高比 `>= 2`、配对评分
  （含高度比、亮度比、间距比、角度差）、最终宽高比 `>= 1.5` 多层约束兜底。
- 仿真 3 m/5 m 偶尔会多检出画面右侧停放机器人的**真实装甲**（不是误检）；
  第四讲做目标选择/跟踪时再处理。
- 8 m 以后灯条只有 1~2 px 宽，传统视觉已到物理极限。要再远可以：
  先 2× 上采样再检测、只对 ROI 检测，或者换神经网络。本课选择保持实现简单。

### 7.5 为什么以前是阈值 150

`simulation/simulator/config.toml` 的注释记录了队伍的配置：观察位到靶车 3 m，
是历史检测能力反推出来的。阈值 150 在 3 m 足够；现在通过 120 + 膨胀把
可用距离拉到 5~6 m。阈值不是越高越好，也不是越低越好，关键看**远处目标
的实际灰度**和**误检的代价**。

## 8. 单灯条兜底（已删除）

旧版在侧面只剩一条灯条时，会向空闲侧扩展一个近似框，`confidence=0.5`。
在仿真器实时画面里，这个分支会把目标两侧的灯条误判成额外装甲板，造成误检。
当前版本已删除它，只保留正常双灯条配对；侧向只剩一条灯条时不输出。

> 取舍：牺牲部分召回，换取更低的误检。第三讲验收优先保证画面里的正常装甲板
> 稳定、角点对齐；如果以后确实需要侧面单灯条，应该用更强的几何/时序约束，
> 而不是简单的亮度扩展。

---

# 二·补、第三讲（神经网络实验，已回退）

> **状态：实验记录，当前未启用。** 该版本在仿真器实时画面里类别在 B3/BS
> 之间跳动、置信度低、漏检和误检，已回退到“二、第三讲”的传统视觉 + 旋转角点。
> 保留本节是为了记录实现方式和失败原因；`lesson03_detection.cpp` 当前不再是
> 下面的神经网络代码。
>
> 设计取舍见 `docs/lessons01_03_code_thinking.md` 第 3.2 节；这里重点是**代码和语法**。

## 1. 文件结构

```text
lessons/lesson03_detection.cpp
├── 常量：输入尺寸、类别数、阈值、关键点重排
├── resolve_model_path()      找模型文件
├── detector()                加载一次 ONNX
├── iou()                     NMS 用的 IoU
├── decode_output()           解析 [1, 26, 8400]
├── lesson03_detection()      letterbox -> forward -> NMS -> Armor
└── 匿名 namespace            以上辅助函数只在本文件可见
```

## 2. 头文件和常量

```cpp
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
```

- `<opencv2/dnn.hpp>`：OpenCV 的推理模块，提供 `cv::dnn::Net`、
  `readNetFromONNX`、`blobFromImage`。
- `<fstream>`：检查模型文件是否存在。
- `<cstdlib>`：`std::getenv`。
- `<stdexcept>`：`std::runtime_error`。

```cpp
constexpr int kInputSize = 640;
constexpr int kNumClasses = 14;
constexpr int kBoxRows = 4;
constexpr int kKeypointRows = 8;
constexpr int kOutputRows = kBoxRows + kNumClasses + kKeypointRows;  // 26
constexpr int kNumKeypoints = 4;

constexpr float kConfidenceThreshold = 0.35f;
constexpr float kNmsIouThreshold = 0.45f;

constexpr std::array<int, kNumKeypoints> kKeypointReorder{0, 3, 2, 1};
```

- `constexpr`：编译期常量，比 `const` 更强。
- `std::array<int, 4>`：固定长度数组；`kKeypointReorder` 表示
  `Armor[i] = model_keypoints[kKeypointReorder[i]]`。
- `26 = 4 + 14 + 8`：框 4 行、14 类、4 个关键点各 2 个数。

## 3. 找模型和加载模型

### `resolve_model_path()`

```cpp
std::string resolve_model_path() {
  if (const char* env = std::getenv("ARMOR_POSE_MODEL")) {
    return env;
  }

  const std::array<const char*, 3> candidates{
      "assets/models/armor_pose_opencv.onnx",
      "../assets/models/armor_pose_opencv.onnx",
      "../../assets/models/armor_pose_opencv.onnx"};
  for (const char* path : candidates) {
    std::ifstream file(path);
    if (file.good()) return path;
  }

  throw std::runtime_error("找不到装甲板模型...");
}
```

- `std::getenv("ARMOR_POSE_MODEL")`：读环境变量；如果设置了，优先使用。
- `std::ifstream file(path); if (file.good())`：检查文件是否存在且可读。
- 三个候选路径分别对应“从仓库根目录启动”“从 `build/` 启动”“从更深一级目录启动”。
- `throw std::runtime_error`：找不到模型时立刻失败，避免后面每帧都返回空检测。

### `detector()`

```cpp
cv::dnn::Net& detector() {
  static cv::dnn::Net net = [] {
    const std::string path = resolve_model_path();
    cv::dnn::Net loaded = cv::dnn::readNetFromONNX(path);
    if (loaded.empty()) {
      throw std::runtime_error("无法加载装甲板模型: " + path);
    }
    loaded.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    loaded.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    std::fprintf(stderr, "[lesson03] loaded model: %s\n", path.c_str());
    return loaded;
  }();
  return net;
}
```

语法点：

- **函数内 `static` 局部变量**：第一次调用时初始化，之后一直复用。模型只加载一次，
  不会每帧读 11 MB 的文件。
- **立即调用的 lambda**：`[] { ... }()` 创建一个临时 lambda 并马上执行，用它的返回值
  初始化 `static net`。
- `cv::dnn::Net`：OpenCV 的推理网络对象；`readNetFromONNX` 返回它。
- `setPreferableBackend(DNN_BACKEND_OPENCV)`：使用 OpenCV 自带后端。
- `setPreferableTarget(DNN_TARGET_CPU)`：CPU 推理；这台机器上 OpenCV 的 OpenCL
  目标反而更慢，所以明确选 CPU。
- `loaded.empty()`：判断网络是否为空。
- `std::fprintf(stderr, ...)`：只在加载时打印一次，方便确认模型路径。

## 4. 预处理：letterbox

```cpp
const float scale = std::min(
    static_cast<float>(kInputSize) / image.cols,
    static_cast<float>(kInputSize) / image.rows);
const int resized_width = std::max(
    1, static_cast<int>(std::lround(image.cols * scale)));
const int resized_height = std::max(
    1, static_cast<int>(std::lround(image.rows * scale)));
const int pad_x = (kInputSize - resized_width) / 2;
const int pad_y = (kInputSize - resized_height) / 2;

cv::Mat canvas(kInputSize, kInputSize, CV_8UC3, cv::Scalar(114, 114, 114));
cv::Mat roi = canvas(cv::Rect(pad_x, pad_y, resized_width, resized_height));
cv::resize(image, roi, roi.size(), 0.0, 0.0, cv::INTER_LINEAR);
```

- `scale`：取宽高缩放比例的较小值，保证整张图都能放进 640×640。
- `std::lround`：四舍五入到最近的整数，返回 `long`，再 `static_cast<int>`。
- `std::max(1, ...)`：防止极端情况下 resize 到 0。
- `pad_x/pad_y`：左右/上下灰边的宽度。
- `cv::Mat canvas(rows, cols, type, Scalar)`：创建 640×640、3 通道、填充 114 的画布。
- `canvas(cv::Rect(...))`：ROI **视图**，不是拷贝；`cv::resize` 写入 ROI 就是写入
  `canvas` 的对应区域。
- `cv::INTER_LINEAR`：双线性插值，和训练时的 resize 保持一致。

例：1440×1080 的图：

```text
scale = min(640/1440, 640/1080) = 0.4444
resized = 640×480
pad_x = 0, pad_y = 80
```

### `blobFromImage`

```cpp
cv::Mat blob = cv::dnn::blobFromImage(
    canvas, 1.0 / 255.0, cv::Size(kInputSize, kInputSize), cv::Scalar(),
    /*swapRB=*/true, /*crop=*/false, CV_32F);
```

参数依次是：

| 参数 | 本代码 | 作用 |
|---|---|---|
| `image` | `canvas` | 输入图 |
| `scalefactor` | `1/255` | 像素值压到 `0..1` |
| `size` | `640×640` | 输出尺寸 |
| `mean` | 空 `Scalar()` | 不额外减均值 |
| `swapRB` | `true` | BGR → RGB |
| `crop` | `false` | 不裁剪 |
| `ddepth` | `CV_32F` | 输出 float32 |

输出 blob 的布局是 `NCHW`：`[1, 3, 640, 640]`。模型训练时就是这种布局。

## 5. 前向推理

```cpp
cv::dnn::Net& net = detector();
net.setInput(blob);
cv::Mat output = net.forward();
if (!output.isContinuous()) output = output.clone();
```

- `setInput(blob)`：把输入张量交给网络。
- `forward()`：执行一次推理，返回输出 `cv::Mat`。
- `isContinuous()`：如果内存不连续，`ptr<float>()` 的线性索引会错；先 clone 成连续内存。

输出形状：

```text
[1, 26, 8400]
```

- `8400` 是三个尺度（80×80 + 40×40 + 20×20）的 anchor 总数；
- `26` 是每个 anchor 的 26 个数。

## 6. `decode_output()`：解析输出

### 6.1 取维度

```cpp
const int dims = output.dims;
const int anchors = output.size[dims - 1];
const int rows = static_cast<int>(output.total()) / anchors;
if (rows < kOutputRows) {
  throw std::runtime_error("模型输出行数不符合 YOLO26-Pose 布局");
}
const float* data = output.ptr<float>();
```

- `output.dims`：OpenCV Mat 的维数，可能是 3（`[1,26,8400]`）或 2（`[26,8400]`）。
- `output.size[dims - 1]`：最后一维，即 `8400`。
- `output.total()`：所有元素个数；除以 `anchors` 得到行数 `26`。
- `output.ptr<float>()`：拿到首元素指针；后续用线性索引访问。

### 6.2 线性索引

输出是行优先存储：

```text
data[row * anchors + anchor_index]
```

例如第 `i` 个 anchor 的第 `c` 个类别分数：

```cpp
data[(kBoxRows + c) * anchors + i]
```

第 `k` 个关键点的 x、y：

```cpp
data[(kBoxRows + kNumClasses + 2 * k) * anchors + i]      // x
data[(kBoxRows + kNumClasses + 2 * k + 1) * anchors + i]  // y
```

### 6.3 类别分数

```cpp
int best_class = -1;
float best_score = 0.0f;
for (int c = 0; c < kNumClasses; ++c) {
  const float score = data[(kBoxRows + c) * anchors + i];
  if (score > best_score) {
    best_score = score;
    best_class = c;
  }
}
if (best_score < kConfidenceThreshold) continue;
```

- 14 个类别分数已经是 sigmoid 后的 `0..1`；
- 取最大值的类别作为 `class_id`，最大值作为 `confidence`；
- 低于 `0.35` 的 anchor 直接丢弃。

### 6.4 关键点

```cpp
for (int k = 0; k < kNumKeypoints; ++k) {
  const float raw_x = data[(kBoxRows + kNumClasses + 2 * k) * anchors + i];
  const float raw_y =
      data[(kBoxRows + kNumClasses + 2 * k + 1) * anchors + i];
  if (!std::isfinite(raw_x) || !std::isfinite(raw_y)) { ... }

  const float x = (raw_x - pad_x) / scale;
  const float y = (raw_y - pad_y) / scale;
  ...
}
```

- 关键点是 letterbox 图像中的**绝对像素坐标**；
- 映射回原图：先减 `pad_x/pad_y`，再除以 `scale`；
- `std::isfinite`：排除 NaN/Inf；
- 范围检查：允许略超出图像，但太远的点直接丢弃；
- `std::clamp(x, 0, width-1)`：把点裁到图像内。

同时用四个点的 min/max 构造 `cv::Rect2f box`，供 NMS 使用。

## 7. NMS

```cpp
std::sort(candidates.begin(), candidates.end(),
          [](const Candidate& a, const Candidate& b) {
            return a.score > b.score;
          });

std::vector<Candidate> kept;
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

- `std::sort` + lambda：按 `score` 降序。
- `iou()`：两个 `cv::Rect2f` 的交并比。
- 贪心：分数最高的先保留；后续与已保留框 IoU 超过 0.45 的丢弃。
- 当前是类别无关 NMS：同一块装甲板被预测成不同类别时，只保留分数最高的。

`iou()` 的写法：

```cpp
const float x1 = std::max(a.x, b.x);
const float y1 = std::max(a.y, b.y);
const float x2 = std::min(a.x + a.width, b.x + b.width);
const float y2 = std::min(a.y + a.height, b.y + b.height);
const float intersection =
    std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
const float uni = a.width * a.height + b.width * b.height - intersection;
return uni > 0.0f ? intersection / uni : 0.0f;
```

## 8. 转成 `Armor`

```cpp
Armor armor;
for (int i = 0; i < kNumKeypoints; ++i) {
  armor.corners[i] = candidate.keypoints[kKeypointReorder[i]];
}
armor.class_id = candidate.class_id;
armor.confidence = candidate.score;

armor.large_armor = candidate.class_id == 0 || candidate.class_id == 7;
```

### 关键点重排

```text
模型：0 左上, 1 左下, 2 右下, 3 右上
Armor：0 左上, 1 右上, 2 右下, 3 左下

kKeypointReorder = {0, 3, 2, 1}
Armor[0] = model[0]  // 左上
Armor[1] = model[3]  // 右上
Armor[2] = model[2]  // 右下
Armor[3] = model[1]  // 左下
```

顺序错了会画框交叉，第四讲 PnP 也会解出翻转的位姿。

### `class_id` 与 `large_armor`

14 类：

```text
0 B1   1 B2   2 B3   3 B4   4 B5   5 BO   6 BS
7 R1   8 R2   9 R3  10 R4  11 R5  12 RO  13 RS
```

- B1/R1（0/7）是英雄大装甲，`large_armor=true`；
- B2–B5/R2–R5 是步兵小装甲，`large_armor=false`；
- BO/RO/BS/RS 需要按实际规则再确认。

**不要用 `width/height > 2.5` 判断大装甲**：小装甲的物理宽高比约 2.45，
关键点抖动几个像素就会超过 2.5，把 B3 误判成大装甲。

## 9. 模型转换：OpenCV 4.5.4 的兼容性

Ultralytics 导出的 `best_opset12.onnx` 不能直接被 OpenCV 4.5.4 使用：

1. **3 输出 `Split`**：YOLO26 attention 里有 `Split`，OpenCV 4.5.4 的 ONNX
   importer 不支持三输出 Split，导入时报错。
2. **3D/4D 广播 `Mul`**：框解码头的 `Mul` 在 forward 时触发
   `shape_utils.hpp` 断言。

`scripts/convert_armor_pose_onnx.py` 做两件事：

- 把所有 `Split` 换成等价的 `Slice`（显式 `starts/ends/axes`）；
- 把 `Mul/Add/Sub/Div` 里非标量的广播常量物化成与输出同形状。

转换命令：

```bash
python3 scripts/convert_armor_pose_onnx.py \
  <best_opset12.onnx> \
  assets/models/armor_pose_opencv.onnx
```

转换后：

- OpenCV 4.5.4 能 forward；
- 类别分数与 ONNX Runtime 最大误差约 `1.5e-6`；
- 关键点与 ONNX Runtime 最大误差约 `0.0007 px`；
- 框的 row 0–3 与 ONNX Runtime 不一致，所以代码**不使用**它们，而是用关键点
  重建 NMS 框。

## 10. `main.cpp` 的画框变化

```cpp
const cv::Scalar color = armor.confidence >= 0.5
                             ? cv::Scalar(0, 255, 0)
                             : cv::Scalar(0, 255, 255);
cv::polylines(input->image, points, true, color, 2);

for (const auto& point : points) {
  cv::circle(input->image, point, 3, cv::Scalar(0, 0, 255), -1);
}

cv::putText(input->image,
            cv::format("id=%d %.2f", armor.class_id, armor.confidence),
            points[0] + cv::Point(-20, -8), cv::FONT_HERSHEY_SIMPLEX,
            0.5, color, 1, cv::LINE_AA);
```

- `cv::circle(image, center, radius, color, thickness)`：`thickness=-1` 表示实心圆；
- `cv::putText`：在图像上写文字；
- `cv::format`：类似 printf，返回 `cv::String`；
- `points[0] + cv::Point(-20, -8)`：文字位置稍微往左上偏，避免压住角点；
- 绿色表示 `confidence > 0.5`，黄色表示低置信度。

这一步直接展示模型预测的四个角点，方便检查是否贴合装甲板。

## 11. 构建配置

`CMakeLists.txt`：

```cmake
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui calib3d dnn)
```

新增 `dnn` 组件。`training_io` 已经链接 `${OpenCV_LIBS}`，`training_lessons`
通过 `PUBLIC` 依赖拿到 `dnn` 库和头文件。

模型文件不参与编译；运行时从 `assets/models/` 读取。

## 12. 性能与验证

本机 Release、OpenCV 4.5.4、CPU：

| 场景 | 耗时 |
|---|---:|
| 首次调用（含加载模型） | 约 79 ms |
| 加载后推理 + 后处理 | 约 48 ms |
| 传统视觉版本（历史对照） | 约 0.3–1.3 ms |

48 ms ≈ 20 FPS，低于仿真器的 35 Hz；主循环会丢帧。想要更高帧率，
可以换 ONNX Runtime C++（本机约 8 ms/帧，但需要额外依赖）、缩小输入尺寸、
或使用 GPU/TensorRT。**先测量再优化**。

验证结果：

- 仿真器实时画面：一帧 B3，`confidence ≈ 0.826`，四个角点贴合装甲板；
- 20 张验证集图片：平均角点误差约 `4.6 px`，中位数约 `2.6 px`；
- 类别/关键点与 ONNX Runtime 一致（见第 9 节）。

## 13. 神经网络版语法速查

| 语法/API | 含义 | 位置 |
|---|---|---|
| `cv::dnn::Net` | OpenCV 推理网络对象 | `detector()` |
| `cv::dnn::readNetFromONNX` | 加载 ONNX | `detector()` |
| `net.setInput` / `net.forward` | 设置输入/前向推理 | `lesson03_detection` |
| `cv::dnn::blobFromImage` | 图像转 NCHW blob | 预处理 |
| `output.ptr<float>()` | 取 float 首指针 | 解码 |
| `output.size[dims-1]` | 最后一维大小 | 解码 |
| `std::clamp` | 限制到区间 | 关键点映射 |
| `std::lround` | 四舍五入到 long | letterbox |
| `std::getenv` | 读环境变量 | 模型路径 |
| 函数内 `static` 变量 | 只初始化一次 | `detector()` |
| `cv::Rect2f` | float 矩形 | NMS 框 |
| `cv::norm(Point2f)` | 两点距离 | 可选尺寸计算 |
| `cv::circle` / `cv::putText` | 画点和文字 | `main.cpp` |
| `cv::format` | 格式化字符串 | `main.cpp` |

## 14. 神经网络版常见错误

1. **忘记 letterbox 映射**：`raw_x/pad_x/scale` 用错，关键点整体偏移。
2. **关键点顺序没有重排**：画框交叉，PnP 姿态翻转。
3. **使用模型 row 0–3 的框**：OpenCV 4.5.4 下数值不对；用关键点重建框。
4. **用宽高比 2.5 判断大装甲**：小装甲比值接近 2.45，容易误判。
5. **每帧重新加载 ONNX**：模型加载很慢，必须用 `static` 缓存。
6. **模型路径不对**：默认从仓库根目录找 `assets/models/`；换目录时用
   `ARMOR_POSE_MODEL`。
7. **把 `confidence` 当概率**：它只是类别分数，不是校准过的概率。
8. **在训练分布外测试**：仓库里的旧 dataset 帧模型可能不响应；用仿真器
   实时画面或训练项目的验证集图片。

---

# 三、`src/main.cpp` 和构建配置

## `main.cpp` 的关键语法

```cpp
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }
```

- `std::sig_atomic_t`：信号处理函数里唯一可以安全读写的整数类型。
- `volatile`：防止编译器把这个变量优化进寄存器，保证信号处理函数写入后主循环能看到。
- `std::signal(SIGINT, on_signal)`：注册 Ctrl+C 的处理函数。

```cpp
auto input = devices.read();
```

- 之前是 `const auto input`。改成非 const，是因为后面 `cv::polylines(input->image, ...)` 要修改图像；这样语义更直接，不依赖 OpenCV 对 const Mat 的内部转换。

```cpp
for (const auto& armor : armors) {
  std::vector<cv::Point> points;
  for (const auto& corner : armor.corners) {
    points.emplace_back(cvRound(corner.x), cvRound(corner.y));
  }

  const cv::Scalar color = armor.confidence > 0.5
                               ? cv::Scalar(0, 255, 0)
                               : cv::Scalar(0, 255, 255);
  cv::polylines(input->image, points, true, color, 2);

  for (const auto& point : points) {
    cv::circle(input->image, point, 3, cv::Scalar(0, 0, 255), -1);
  }

  cv::putText(input->image,
              cv::format("armor %.2f", armor.confidence),
              points[0] + cv::Point(-20, -8), cv::FONT_HERSHEY_SIMPLEX,
              0.5, color, 1, cv::LINE_AA);
}
```

- `range-for` 遍历 `std::array`。
- `cvRound`：把浮点坐标四舍五入成整数（OpenCV 函数）。
- `cv::polylines(image, points, isClosed, color, thickness)`：画闭合折线。
- `cv::circle(..., thickness=-1)`：画实心圆，标出检测输出的四个角点。
- `cv::putText` + `cv::format`：显示置信度；不再显示车号 id。
- `cv::Scalar(0, 255, 0)`：BGR 绿色；低置信度用黄色。
- `cv::waitKey(1)`：处理 GUI 事件 1ms，返回按键；`27` 是 Esc，`'q'` 是 q。

## `CMakeLists.txt`

```cmake
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui calib3d)
...
target_compile_options(training_lessons PRIVATE -Wall -Wextra -Wpedantic)
```

- 当前传统视觉只用 `core`、`imgproc`；`highgui` 给 `main.cpp` 显示图像；
  `calib3d` 留给第四讲 `solvePnP`。
- 神经网络实验版本曾加过 `dnn`；回退后已移除，当前构建不依赖它。
- 给 `training_lessons` 打开警告，和 `training_io` 保持一致。

---

# 四、语法速查表

| 语法 | 含义 | 出现位置 |
|---|---|---|
| `namespace training::io` | C++17 嵌套命名空间 | lesson02 |
| `namespace { ... }` | 文件私有，内部链接 | lesson02/03 |
| `constexpr` | 编译期常量 | lesson02 |
| `auto` / `auto&` / `const auto&` | 自动推导类型/引用 | 全文件 |
| `[this](...) { ... }` | Lambda，捕获 this | lesson02 回调 |
| `std::optional<T>` | 可能有值/可能为空 | lesson02 |
| `std::nullopt` | 空 optional | lesson02 |
| `has_value()` / `reset()` | 判空/清空 | lesson02 |
| `std::chrono::milliseconds` | 时长类型 | lesson02 |
| `static_cast<T>(x)` | 显式类型转换 | lesson02/03 |
| `std::remainder` | IEEE 余数，适合角度归一化 | lesson02 |
| `std::fmod` | 浮点取余 | lesson03 |
| `std::isfinite` | 是否有限数 | lesson02 |
| `Eigen::AngleAxisd` | 轴角旋转 | lesson02 |
| `Eigen::Quaterniond` | 四元数 | lesson02 |
| `std::size_t` | 无符号下标类型 | lesson03 |
| `T{a, b, c}` | 聚合初始化 | lesson03 |
| `std::sort` + Lambda | 自定义排序 | lesson03 |
| `std::vector<bool>` | 位压缩 bool 数组 | lesson03 |
| `gray(box)` | Mat ROI 视图 | lesson03 |
| `cv::minMaxLoc(..., nullptr, &max)` | 指针输出参数 | lesson03 |
| `volatile sig_atomic_t` | 信号安全标志 | main |

---

# 五、如果让你自己写，建议按这个顺序

## 第二讲

1. 先写 `open()`：初始化 ROS、建节点、建发布者、建两个订阅。
2. 写 `read()` 的空壳：`spin_some`，没数据就返回 `nullopt`。
3. 加时间戳：先用 `node->now()` 简单对齐，再改成“消息年龄”版本。
4. 加图像转换：先假设 `rgb8`，验证窗口能显示，再补 `step` 和 `bgr8`。
5. 加 IMU 四元数：先只写 yaw，确认方向，再补 pitch/roll。
6. 最后写 `write()`：先只打印，再发 `LOST_TARGET`，最后加 `target_state` 和角度换算。

## 第三讲（神经网络实验，可选）

1. 先用 OpenCV DNN 加载模型，喂一张测试图，只看 `output.shape` 是不是
   `[1, 26, 8400]`。
2. 加 letterbox，把 640×640 的 canvas 用 `imshow` 显示出来，确认图像没有被拉伸。
3. 只解析类别分数，打印 `argmax` 和分数，确认模型能报出装甲板类别。
4. 解析四个关键点，映射回原图，只画点，不画框，确认点和装甲板对齐。
5. 按 `[0,3,2,1]` 重排，画四边形，检查顺序没有交叉。
6. 加 NMS，观察同一块板是否重复输出、相邻板是否被误抑制。
7. 最后接入 `main.cpp`，画角点和类别/置信度文字。

调试时最有用的中间结果：letterbox 后的 canvas、原始类别分数、映射回原图的
关键点。不要一上来就调阈值和 NMS。

## 第三讲（传统视觉版，当前）

1. 先只做灰度 + 阈值（现在用 120），把 `binary` 用 `imshow` 显示出来，
   确认近处、远处的灯条都是白的；远处偏低就调阈值，不要只看 3 m。
2. 加 3×3 膨胀，再 `findContours`，把每个轮廓的 `boundingRect` 画出来，
   调面积/宽高比。重点看远处灯条有没有连成一条。
3. 先不做配对，把筛选后的灯条中心画成点，确认近处和远处灯条检测都稳定。
4. 加配对和评分，先只画连线，看看哪两条被配在一起。
5. 加贪心；用 `minAreaRect` 的四个角点，先按对边分组找**外侧长边**，
   不要直接按 axis 投影取两个点。
6. 左、右两组各按 `down` 排序，拼成左上、右上、右下、左下；画四边形。
   用侧视姿态检查有没有三角形/自交。
7. 加最终宽高比 `>= 1.5` 的检查，挡掉方形亮块。
8. 单灯条兜底先不要加：它在当前场景会产生误检；确认正常配对稳定后再评估。

---

# 六、注意事项和下一步

1. **第三讲当前是传统视觉 + 旋转角点。** 灰度阈值 120、3×3 膨胀、灯条配对、
   贪心；角点来自 `minAreaRect` 的**外侧长边**，不再用 bbox 拼角点，也不会
   在侧视时退化成三角形。5~6 m 的检出率从 0% 提升到 100%（仿真数据）。
2. **`class_id` 恒为 -1。** 传统视觉不做车号识别；界面上也不再显示 id。
3. **单灯条兜底已删除。** 它在实时画面里把目标两侧灯条误判成额外装甲板；
   当前只保留正常双灯条配对，优先保证精度。
4. **神经网络实验已回退。** `assets/models/armor_pose_opencv.onnx` 和
   `scripts/convert_armor_pose_onnx.py` 保留为实验记录；实时画面里类别在
   B3/BS 之间跳动、置信度低、漏检/误检，当前不启用。
5. **性能：** 传统视觉约 1 ms/帧，满足 35 Hz 仿真；神经网络实验约 40–50 ms/帧。
6. **第四讲会第一次真正使用 `imu_q`。** 当前代码按仿真器 `VisionRecvData` 的
   YXZ 约定重建（yaw 绕 Y、pitch 绕 X、roll 绕 Z），与
   `simulator/src/ros2/plugin.rs` 一致；而 `types.hpp` 约定目标坐标用
   x 向前、y 向左、z 向上。做第四讲时需要先用一个已知姿态验证这两套轴怎么
   对齐，再写 PnP 和坐标变换。这一轮没有擅自改坐标系，因为改了必须连
   `write()` 的角度换算一起改。
7. **可选加固：** `latest_vision` 目前不会超时。真实系统里可以记录收到时间，
   超过 0.2s 就认为输入失效，`write()` 发 `LOST_TARGET`。
8. 仓库根目录有一个 `ensor data reading"` 文件，是一次 `git diff` 重定向事故
   留下的彩色 diff 文本，不是代码。没有动它，建议确认后删除。

本轮改动都在工作区，尚未提交。下一步如果要继续做第四讲，可以从
“坐标轴自检 + PnP 解算”开始推导。
