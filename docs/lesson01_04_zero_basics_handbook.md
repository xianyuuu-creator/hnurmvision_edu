# 前四讲零基础通关手册

> 从“看不懂 C++”到能自己写出 IO、装甲板检测、PnP 和卡尔曼跟踪。
>
> 这份手册是前四讲的**唯一主线**。以前的 `lessons01_03_code_thinking.md`、
> `lesson02_03_walkthrough.md`、`lesson04_study_plan.md` 保留作为深度参考，
> 但你不需要先读完它们。
>
> **第九部分包含前四讲所有源文件的完整代码（带行号）和逐句讲解**，
> 可以不打开电脑、不打开源文件，只读这一部分复习。
>
> 阅读方式：**不要一次读完**。每一节都有“现在动手”和“检查点”。
> 先让程序跑起来，再理解为什么，最后合上文档自己重写。

---

## 0. 先说你现在的状态

“啥也不会”通常不是智力问题，而是三件事同时缺：

1. **语法**：不知道 `std::vector`、`const&`、`std::optional` 在干什么；
2. **工程**：不知道一个函数应该放在哪个文件、怎么编译、怎么运行；
3. **思路**：不知道从空白文件开始，第一行该写什么。

这份手册按这个顺序补：**先语法，再工程，再每一讲的思路**。
每一讲都按同一个模板：

```text
这一讲解决什么问题
→ 输入输出合同
→ 先写什么、后写什么
→ 关键代码逐段解释
→ 为什么这么写
→ 怎么验证（预期 vs 实际）
→ 常见错误
→ 检查点
```

### 0.1 三条学习原则

1. **小步可运行**：每加 3~10 行就编译一次，不要一次写 200 行。
2. **先打印再计算**：不确定的数字，先 `std::cout` 打出来。
3. **预期 vs 实际**：运行前先写下“我应该看到什么”，对不上就停在这一步。

### 0.2 你需要准备的东西

- Ubuntu 22.04 + ROS2 Humble；
- 仓库能编译：`./scripts/build_training.sh`；
- 仿真器能启动：`./scripts/run_simulator.sh`；
- 培训程序能启动：`./scripts/run_training.sh`；
- 一个编辑器（VS Code 即可）。

如果这三条命令还没跑通，先停在“环境”这一节，不要往下看算法。

### 0.3 怎么配合仓库代码读

每一讲都按这个顺序：

1. 先读 `include/types.hpp` 里的**数据合同**（输入/输出长什么样）；
2. 再读 `include/lessons.hpp` 里的**函数声明**（参数和返回值）；
3. 再读 `lessons/lesson0X_*.cpp` 的实现，但**不要从第一行读到最后一行**；
4. 按手册里的“从零写”顺序，一段一段看，每段运行一次；
5. 遇到不认识的语法，回第一部分查，不要停在那里硬背。

查函数位置：

```bash
grep -n "lesson04_tracking" -r include lessons src
grep -n "solvePnP" -r lessons
```

### 0.4 本手册地图

| 部分 | 内容 | 什么时候读 |
|---|---|---|
| 第一部分 | C++ 语法急救 | 现在先读 1.1~1.8 |
| 第二部分 | 全局地图、数据合同 | 开始第一讲前 |
| 第三部分 | 第一讲：工程骨架 | 第 1~2 天 |
| 第四部分 | 第二讲：IO | 第 3~4 天 |
| 第五部分 | 第三讲：检测 | 第 5~7 天 |
| 第六部分 | 第四讲：PnP + 卡尔曼 | 第 8~10 天 |
| 第七部分 | 第四讲开源参考 | 做第四讲时 |
| 第八部分 | 总验收、调试、学习节奏 | 最后 |
| 第九部分 | **完整源码逐句讲解（离线手册）** | 写每一讲时对照，或脱离电脑复习 |

如果你现在完全不会 C++：先只读 1.1~1.8，然后直接开始第一讲；
1.9~1.14 当字典，用到再查。**不要试图一次背完语法。**

### 0.5 每讲要写的代码清单

| 讲 | 文件 | 你要写的函数/内容 |
|---|---|---|
| 第一讲 | `include/types.hpp` | 五个 struct |
| 第一讲 | `io/config.cpp` | `load_config`、`load_calibration`、`read_array` |
| 第一讲 | `src/main.cpp` | 主循环骨架 |
| 第二讲 | `include/io_context.hpp` | `IoContext` 成员和四个函数声明 |
| 第二讲 | `lessons/lesson02_io.cpp` | `open`、`read`、`write`、`close` |
| 第三讲 | `lessons/lesson03_detection.cpp` | `long_edge_angle`、`outer_long_edge`、`order_quad`、`pair_score`、`lesson03_detection` |
| 第四讲 | `include/tracking_state.hpp` | 卡尔曼状态、预测队列、可视化字段 |
| 第四讲 | `lessons/lesson04_tracking.cpp` | `observe_armor`、`world_to_camera`、`project_camera_point`、`project_pose_axes`、`kalman_predict`、`kalman_update`、`initialize_filter`、`choose_observation`、`mark_missed`、`lesson04_tracking` |
| 第四讲 | `src/main.cpp` | 画当前框、预测框、位姿轴、左下角误差 |

**注意**：第二讲的文件名是 `lesson02_io.cpp`，但 `IoContext` 的声明在
`include/io_context.hpp`；第一讲的配置实现在 `io/config.cpp`。
不要把所有东西都塞进 `main.cpp`。

### 0.6 第一晚怎么开始（30~40 分钟）

不要一上来写算法。今晚只做三件事：

1. 跑通环境：

   ```bash
   ./scripts/build_training.sh
   ./scripts/run_simulator.sh    # 终端 1
   ./scripts/run_training.sh     # 终端 2
   ```

   看到仿真窗口和培训窗口，按 `q` 退出培训程序。

2. 打开 `include/types.hpp`，把五个 struct 抄到笔记里，每个写一句
   “谁产生、谁使用、单位/坐标系是什么”。

3. 打开 `src/main.cpp`，只看 `while` 循环，回答：
   - 哪一行是“取一帧”？
   - 哪一行是“检测”？
   - 哪一行是“跟踪”？
   - 哪一行是“发回去”？

这三件事做完，你已经有了全局地图。明天再从第一讲的
`load_config` / `load_calibration` 开始写。

---

# 第一部分　C++ 语法急救包

> 只讲前四讲真正用到的语法。看不懂的可以先跳，用到时回来查。

## 1.1 一个 C++ 程序长什么样

```cpp
#include <iostream>   // 引入“打印”工具

int main() {          // 程序入口
  std::cout << "hello\n";
  return 0;
}
```

- `#include`：把别人写好的工具箱拿进来；
- `int main()`：程序从这里开始，返回 0 表示正常结束；
- `std::cout << ...`：往终端输出；
- `\n`：换行；
- `std::`：标准库的命名空间，暂时理解为“标准库的姓氏”。

本仓库不是从 `main` 开始讲，而是先看 `include/types.hpp` 里的数据，
再看 `src/main.cpp` 怎么把它们串起来。

## 1.2 变量、类型、const

```cpp
int count = 3;          // 整数
double distance = 3.0;  // 小数（双精度）
float width = 0.135f;   // 小数（单精度，f 不能省）
bool ok = true;         // 真/假
const double kPi = 3.1415926;  // 只读，后面不能改
auto x = 3.0;           // 让编译器推断类型，x 是 double
```

**为什么单位要写进名字/注释**：`0.135` 是米，`135` 是毫米。
本仓库统一用 **米**，所以装甲板宽度写 `0.140`，不是 `140`。

## 1.3 函数、参数、引用

```cpp
double add(double a, double b) { return a + b; }

void print_armor(const Armor& armor) {  // const&：只读引用，不复制
  std::cout << armor.confidence << '\n';
}
```

- `double add(...)`：返回 `double`；
- `void`：不返回；
- `Armor armor`：按值传递，会复制一份；
- `Armor& armor`：引用，不复制，能改原对象；
- `const Armor& armor`：只读引用，不复制也不能改，最常用。

**为什么用 `const&`**：图像、装甲板列表很大，复制浪费时间；
`const` 保证函数不会偷偷改你的数据。

## 1.4 struct：把一组数据打包

```cpp
struct Armor {
  std::array<cv::Point2f, 4> corners{};  // 四个角点
  bool large_armor = false;
  int class_id = -1;
  double confidence = 0.0;
};
```

- `struct` 就是“自定义类型”；
- `{}` 和 `= false` 是**默认值**，不写就可能读到垃圾值；
- 访问成员用 `.`：`armor.confidence`。

`include/types.hpp` 里的 `CameraCalibration`、`SensorData`、`Target`、`Command`
都是这种结构。它们是“讲与讲之间的合同”。

## 1.5 vector、array、下标、range-for

```cpp
std::vector<Armor> armors;       // 可变长数组
std::array<cv::Point2f, 4> corners{};  // 固定 4 个

armors.push_back(armor);         // 追加
std::size_t n = armors.size();   // 元素个数
Armor first = armors[0];         // 第 0 个（C++ 从 0 开始）

for (const Armor& armor : armors) {  // range-for：逐个取
  std::cout << armor.confidence << '\n';
}
```

- `std::vector<T>`：像一排可以变长的盒子；
- `std::array<T, N>`：固定 N 个盒子；
- `[0]`：拿第 0 个；`[3]` 是第 4 个；
- `for (const auto& x : list)`：遍历，不复制。

## 1.6 if、for、continue、break

```cpp
if (armors.empty()) return std::nullopt;  // 空就提前返回

for (std::size_t i = 0; i < bars.size(); ++i) {
  if (used[i]) continue;   // 跳过本次循环
  if (i > 100) break;      // 结束整个循环
}
```

## 1.7 std::optional：可能没有值

第四讲经常“失败就返回空”：

```cpp
std::optional<Target> result;  // 可能有一个 Target，也可能没有
if (!result) {
  // 没有值
}
Target t = *result;            // 取值（确定有时才用）
return std::nullopt;           // 返回“空”
```

**为什么不用 `Target{}` 表示失败**：全 0 的 `Target` 是一个合法目标，
第五讲会真的去瞄它。`nullopt` 才能明确表示“没有目标”。

## 1.8 lambda：临时小函数

```cpp
std::sort(pairs.begin(), pairs.end(),
          [](const Pair& a, const Pair& b) {
            return a.score > b.score;  // 从大到小
          });
```

`[](...) { ... }` 就是匿名函数。第三讲排序、第四讲找最近邻会用到。
`[&reference]` 表示按引用捕获外面的变量。

## 1.9 Eigen 和 OpenCV 的最小知识

### Eigen

```cpp
Eigen::Vector3d p(1.0, 2.0, 3.0);  // 3 维 double 向量
Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
Eigen::Vector3d q = R * p;         // 矩阵乘向量
Eigen::Quaterniond quat = ...;
Eigen::Vector3d rotated = quat * p;  // 四元数乘向量
quat.normalize();
R.transpose();
quat.conjugate();                  // 归一化四元数的逆
```

记住：**矩阵/四元数在左边，向量在右边**。`q * p` 不是 `p * q`。

### OpenCV

```cpp
cv::Mat image;                     // 图像
cv::Point2f p(3.0f, 4.0f);         // 2D 点
cv::Point3f P(0.1f, 0.2f, 0.0f);   // 3D 点
cv::Vec3d v(0.0, 0.0, 1.0);        // 3 个 double
double d = cv::norm(a - b);        // 两点距离
cv::projectPoints(...);            // 3D 投到 2D
cv::solvePnP(...);                 // PnP
```

## 1.10 编译错误怎么读

| 报错 | 通常原因 | 怎么改 |
|---|---|---|
| `No such file or directory: 'xxx.hpp'` | 头文件路径/名字错 | 检查 `#include` 和 CMake 包含目录 |
| `'cv::solvePnP' was not declared` | 少 include | 加 `#include <opencv2/calib3d.hpp>` |
| `no member named 'corners'` | 类型不对/拼写错 | 看结构体定义 |
| `cannot convert 'cv::Mat' to 'Eigen::Matrix3d'` | 类型不兼容 | 用 `.at<double>()` 或 `Eigen::Map` |
| `undefined reference to ...` | 只声明没实现/没链接库 | 检查 .cpp 是否加入 CMake，库是否链接 |
| `expected ';'` | 上一行少分号 | 看上一行 |
| `unused parameter` | 参数没用到 | 暂时 `(void)x;` 或真正使用 |

**读报错只看第一条**。后面的错误经常是第一条引起的连锁反应。

## 1.11 调试的笨办法（最有效）

1. 在关键位置 `std::cout << "x=" << x << '\n';`
2. 先打印输入（`armors.size()`），再打印中间量（`tvec`），最后打印输出；
3. 和预期数字比，不对就停在这一层；
4. 不要同时改三个地方。

## 1.12 符号速查

| 符号/关键字 | 意思 | 例子 |
|---|---|---|
| `#include` | 引入头文件 | `#include <vector>` |
| `#pragma once` | 头文件只编译一次 | 每个 `.hpp` 第一行 |
| `namespace` | 名字空间，避免重名 | `namespace training { ... }` |
| `::` | “里面的” | `training::lesson03_detection` |
| `std::` | 标准库名字空间 | `std::vector` |
| `{}` | 初始化/代码块 | `Armor armor{};` |
| `;` | 语句结束 | 每行末尾 |
| `&` | 引用（别名） | `const Armor& armor` |
| `*` | 解引用/乘法 | `*optional`、`a * b` |
| `.` | 对象成员 | `armor.corners` |
| `->` | 指针/optional 成员 | `input->image` |
| `[]` | 下标/数组 | `armors[0]` |
| `const` | 只读 | `const double kPi` |
| `constexpr` | 编译期常量 | `constexpr double kMaxDt = 0.5;` |
| `static` | 函数内只初始化一次/文件内可见 | `static int counter` |
| `template` | 泛型，类型由调用者推断 | `read_array<N>` |
| `using` | 类型别名 | `using StateVector = ...` |
| `auto` | 让编译器推断类型 | `auto input = devices.read();` |
| `static_cast<T>` | 显式类型转换 | `static_cast<float>(x)` |
| `std::size_t` | 无符号整数，常表示下标/大小 | `for (std::size_t i=0; ...)` |
| `nullptr` | 空指针 | `rclcpp::init(0, nullptr)` |
| `std::nullopt` | 空 optional | `return std::nullopt;` |

## 1.13 常用 API 速查

### 容器

| API | 作用 |
|---|---|
| `std::vector<T>` | 可变长数组 |
| `v.push_back(x)` | 追加 |
| `v.size()` / `v.empty()` | 大小/是否为空 |
| `v[i]` | 第 i 个（不检查越界） |
| `std::array<T,N>` | 固定长度数组 |
| `a.fill(x)` | 全部填 x |
| `for (const auto& x : v)` | 遍历 |

### optional / chrono / deque

| API | 作用 |
|---|---|
| `std::optional<T>` | 可能有值，也可能为空 |
| `opt.has_value()` / `if (opt)` | 是否有值 |
| `*opt` / `opt->field` | 取值/取成员 |
| `opt.reset()` | 置空 |
| `Clock::now()` | 当前 steady_clock 时间 |
| `std::chrono::duration<double>(a-b).count()` | 两个时间点相差多少秒 |
| `std::chrono::duration_cast<T>(d)` | 时间单位转换 |
| `std::deque<T>` | 双端队列；`push_back/front/pop_front` |
| `std::chrono::milliseconds(250)` | 250 ms |

### 算法 / 数学

| API | 作用 |
|---|---|
| `std::sort(begin, end, cmp)` | 排序 |
| `std::min_element` / `max_element` | 找最小/最大 |
| `std::clamp(x, lo, hi)` | 限制在 [lo, hi] |
| `std::all_of(begin, end, pred)` | 是否全部满足 |
| `std::swap(a,b)` | 交换 |
| `std::isfinite(x)` | 不是 NaN/Inf |
| `std::fmod(x,y)` | 浮点取余 |
| `std::hypot(x,y)` | `sqrt(x²+y²)` |
| `std::abs(x)` | 绝对值 |
| `std::remainder(x,y)` | 归一化余数（角度用） |
| `std::cout << std::fixed << std::setprecision(3)` | 固定 3 位小数 |

### OpenCV

| API | 作用 |
|---|---|
| `cv::Mat` | 图像/矩阵 |
| `img.empty()` | 是否为空 |
| `img.clone()` | 深拷贝 |
| `cv::cvtColor(src,dst,code)` | 颜色空间转换 |
| `cv::threshold(src,dst,thr,max,type)` | 二值化 |
| `cv::dilate(src,dst,kernel)` | 膨胀 |
| `cv::getStructuringElement(shape,size)` | 构造核 |
| `cv::findContours(binary,contours,mode,method)` | 找轮廓 |
| `cv::boundingRect(contour)` | 正矩形框 |
| `cv::contourArea(contour)` | 轮廓面积 |
| `cv::mean(img(roi))` | ROI 平均颜色 |
| `cv::minAreaRect(contour)` | 最小外接旋转矩形 |
| `rotated.points(ptr)` | 旋转矩形四个角 |
| `cv::norm(a-b)` | 两点距离 |
| `cv::solvePnP(...)` | 解 PnP |
| `cv::projectPoints(...)` | 3D 投回 2D |
| `cv::Rodrigues(rvec,R)` | 旋转向量→旋转矩阵 |
| `cv::putText` / `polylines` / `circle` / `line` | 画图 |
| `cv::imshow` / `cv::waitKey(1)` | 显示/读键 |
| `cv::format("...", ...)` | 格式化字符串 |
| `cvRound(x)` | 四舍五入到 int |

### Eigen

| API | 作用 |
|---|---|
| `Eigen::Vector3d` | 3 维 double 向量 |
| `Eigen::Matrix3d` | 3×3 double 矩阵 |
| `Eigen::Matrix<double,6,1>` | 6 维向量 |
| `Eigen::Quaterniond` | 四元数 |
| `Eigen::AngleAxisd(angle, axis)` | 轴角旋转 |
| `Eigen::Matrix3d::Identity()` | 单位矩阵 |
| `Vector3d::Zero()` | 零向量 |
| `R.transpose()` | 转置 |
| `q.conjugate()` | 共轭（归一化四元数的逆） |
| `q.normalize()` / `q.normalized()` | 归一化（原地/返回新值） |
| `v.norm()` | 长度 |
| `v.allFinite()` | 每个分量都有限 |
| `x.head<3>()` / `x.tail<3>()` | 前 3/后 3 个 |
| `P.block<3,3>(r,c)` | 取子矩阵 |
| `P.topLeftCorner<3,3>()` | 左上 3×3 |
| `P.bottomRightCorner<3,3>()` | 右下 3×3 |
| `P.setIdentity()` / `P.setZero()` | 单位/零矩阵 |
| `S.inverse()` | 逆矩阵 |

### ROS2

| API | 作用 |
|---|---|
| `rclcpp::init` / `ok` / `shutdown` | 初始化/检查/关闭 |
| `rclcpp::Node::make_shared("name")` | 创建节点 |
| `node->create_publisher<T>(topic,qos)` | 创建发布者 |
| `node->create_subscription<T>(topic,qos,cb)` | 创建订阅者 |
| `node->now()` | ROS 当前时间 |
| `rclcpp::spin_some(node)` | 处理待处理消息 |
| `pub->publish(msg)` | 发布 |
| `rclcpp::SensorDataQoS()` | 传感器 QoS |

## 1.14 怎么读一个陌生函数

看到不认识的函数，先问四个问题：

1. **输入是什么？** 参数类型和含义；
2. **输出是什么？** 返回值/输出参数；
3. **单位是什么？** 米/像素/弧度/度；
4. **失败怎么表示？** 返回 `false`、空 `optional`、抛异常，还是返回空列表。

这四问答出来，函数就会用了，不需要背实现。

---

# 第二部分　全局地图

## 2.1 自瞄程序在做什么

```text
相机图像（像素）
   │
   ▼
第三讲：检测装甲板 → 四个角点
   │
   ▼
第四讲：PnP → 相机系 3D 点 → 云台系 → 世界系 → 卡尔曼 → 位置/速度
   │
   ▼
第五讲：弹道 → 云台 yaw/pitch
   │
   ▼
第二讲 IO：发布给仿真器/电控
```

- **第一讲**：工程骨架（配置、类型、主循环）；
- **第二讲**：IO（ROS2 收发、图像、四元数、时间戳）；
- **第三讲**：检测（灯条、配对、角点）；
- **第四讲**：PnP + 坐标变换 + 卡尔曼跟踪 + 250 ms 预测；
- **第五讲**：弹道与瞄准（本手册不展开）。

## 2.2 五条铁律

1. **单位在边界统一**：本仓库全部用米、秒、弧度；接口用度的地方在 IO 转换。
2. **坐标系写清楚**：相机系、云台系、世界系，每转一次都要写注释。
3. **时间对齐**：图像时间戳是 `steady_clock`，不要拿 ROS 系统时间直接减。
4. **内存所有权清楚**：ROS 消息里的图像只是借用，必须 `clone()` 或 `cvtColor()`。
5. **失败要显式**：没有观测就返回 `nullopt`，不要输出旧目标。

## 2.3 数据合同

| 类型 | 谁产生 | 谁使用 | 关键字段 |
|---|---|---|---|
| `CameraCalibration` | 第一讲配置 | 第四讲 | `matrix`、`distortion`、`camera_to_gimbal`、`translation` |
| `SensorData` | 第二讲 IO | 第三、四讲 | `image`、`timestamp`、`imu_q`、`bullet_speed` |
| `Armor` | 第三讲 | 第四讲 | `corners`（左上、右上、右下、左下） |
| `Target` | 第四讲 | 第五讲 | `position`、`velocity`（世界系，米/米每秒） |
| `Command` | 第五讲 | 第二讲 IO | `control`、`shoot`、`yaw`、`pitch` |

---

# 第三部分　第一讲：工程骨架

## 3.1 这一讲解决什么问题

让程序**能编译、能运行、能读配置、能看懂数据**。
不涉及图像算法，也不涉及 ROS 通信。你写的是“骨架”。

## 3.2 目录和构建

```text
include/types.hpp        各讲之间的数据合同
include/lessons.hpp      第二~五讲函数声明
include/tracking_state.hpp  第四讲状态
io/config.cpp/.hpp       配置读取
io/io_context.hpp        第二讲 IO 接口
lessons/lesson02_io.cpp  第二讲实现
lessons/lesson03_detection.cpp  第三讲
lessons/lesson04_tracking.cpp   第四讲
lessons/lesson05_aiming.cpp     第五讲
src/main.cpp             主循环
configs/simulation.yaml  配置
```

构建关系：

```text
training_io（配置 + ROS 基础库）
   ↑
training_lessons（四讲实现）
   ↑
training（main）
```

**为什么先编译 `hnurm_interfaces`**：第二讲要用的 ROS 消息类型
（`VisionRecvData`、`VisionSendData`）由它生成；没有它，C++ 找不到类型。

## 3.3 配置：把不变的东西移出循环

`configs/simulation.yaml`：

```yaml
display: true
allow_fire: false
camera_matrix: [1303.6753, 0.0, 720.0,
                0.0, 1303.6753, 540.0,
                0.0, 0.0, 1.0]
distort_coeffs: [0, 0, 0, 0, 0]
R_camera2gimbal: [0.0, 0.4226, 0.9063,
                  -1.0, 0.0, 0.0,
                  0.0, -0.9063, 0.4226]
t_camera2gimbal: [0.060, 0.002, 0.196]
```

`io/config.hpp` 把它变成 `Config` 结构；`load_config()` 读取并校验。
下面是为了看懂流程的简化版，`...` 表示省掉的具体数值，校验也省略了：

```cpp
struct Config {
  bool display = true;
  bool allow_fire = false;
  std::array<double, 9> camera_matrix{...};
  std::array<double, 5> distort_coeffs{...};
  std::array<double, 9> camera_to_gimbal{...};
  std::array<double, 3> camera_to_gimbal_translation{...};
};

Config load_config(const std::string& path) {
  const auto y = YAML::LoadFile(path);
  Config c;
  if (y["display"]) c.display = y["display"].as<bool>();
  if (y["allow_fire"]) c.allow_fire = y["allow_fire"].as<bool>();
  read_array(y, "camera_matrix", c.camera_matrix);
  read_array(y, "distort_coeffs", c.distort_coeffs);
  read_array(y, "R_camera2gimbal", c.camera_to_gimbal);
  read_array(y, "t_camera2gimbal", c.camera_to_gimbal_translation);
  return c;
}
```

### 语法点：std::array

```cpp
std::array<double, 9> camera_matrix{...};
camera_matrix[0];  // 第 0 个
```

### 语法点：模板函数（看懂即可）

```cpp
template <std::size_t N>
void read_array(const YAML::Node& root, const char* name,
                std::array<double, N>& output);
```

`N` 是数组长度，编译器根据传入的 `std::array` 自动推断。
你暂时只需要会调用它，不需要会写模板。

### 相机内参是什么

```text
fx, 0, cx
0, fy, cy
0,  0,  1
```

- `fx/fy`：焦距，单位像素；
- `cx/cy`：光心在图像上的位置（近似图像中心）。

它回答：**相机把 3D 点投影到哪个像素**。

### 外参怎么读

`R_camera2gimbal` 的**第 j 列** = 相机第 j 个轴在云台系里的方向。
`t_camera2gimbal` = 相机光心在云台系里的位置（米）。

**为什么相机偏移不能省**：仿真器相机装在云台前方 0.060 m、上方 0.196 m。
忽略它，静止靶位置会差约 0.2 m，直接超过 0.1 m 验收线。

### 语法点：cv::Mat 与 Eigen::Map

`load_calibration()` 把 YAML 里的 9 个数变成 OpenCV 的 3×3 内参：

```cpp
calibration.matrix = cv::Mat(config.camera_matrix).reshape(1, 3).clone();
calibration.distortion = cv::Mat(config.distort_coeffs).reshape(1, 1).clone();
calibration.camera_to_gimbal =
    Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
        config.camera_to_gimbal.data());
```

- `std::array` 在内存里是连续的一行数；
- `cv::Mat(array).reshape(1, 3)` 把它解释成 3 行 1 列；
- `.clone()` 让 Mat 拥有自己的内存；
- `Eigen::Map<...>` 不复制，只是把同一块内存解释成 3×3 矩阵；
- `RowMajor` 表示按行存放，和 YAML 里的写法一致。

**为什么要 clone**：不 clone 的 Mat 只是借用 `std::array` 的内存；
配置对象销毁后，Mat 就悬空了。

### 语法点：异常和校验

```cpp
if (!node || !node.IsSequence() || node.size() != N)
  throw std::runtime_error("配置项 ... 必须包含 N 个数");
```

`throw` 表示“配置错了，程序不应该继续跑”。
`read_array` 还会用 `std::all_of` 检查每个数是不是有限值（不是 NaN/Inf）。

## 3.4 类型：讲与讲之间的合同

打开 `include/types.hpp`，重点看五个结构：

- `CameraCalibration`：内参、畸变、相机到云台；
- `SensorData`：一帧图像 + 时间 + 四元数 + 弹速；
- `Armor`：四个角点 + 大/小装甲 + 类别 + 置信度；
- `Target`：世界系位置/速度；
- `Command`：控制/开火/yaw/pitch。

**为什么用 struct 不用 class**：这些只是数据包，没有复杂行为；
`struct` 默认 public，写起来短。

## 3.5 主循环：程序的心跳

`src/main.cpp` 的核心：

```cpp
while (!interrupted) {
  auto input = devices.read();          // 取一帧
  training::Command command{};
  if (input) {
    const auto armors = training::lesson03_detection(input->image);
    const auto target = training::lesson04_tracking(
        armors, input->timestamp, input->imu_q, calibration, tracking);
    if (target)
      command = training::lesson05_aiming(*target, input->timestamp,
                                          input->bullet_speed);
  }
  devices.write(command);               // 发回去
  if (input && devices.config.display) {
    cv::imshow("RoboMaster training", input->image);
    if (cv::waitKey(1) == 'q') break;
  }
}
```

每一讲的边界：

- `read()` 没有新帧 → `input` 为空 → 这一轮什么都不算；
- 第三讲只负责图像 → 角点；
- 第四讲只负责角点 + 姿态 + 时间 → `Target`；
- 第五讲只负责 `Target` → `Command`；
- `write()` 负责把 `Command` 变成 ROS 消息。

### 语法点：std::optional

`devices.read()` 返回 `std::optional<SensorData>`，所以 `if (input)` 判断有没有帧；
`input->image` 取里面的图像。

### 语法点：信号

```cpp
volatile std::sig_atomic_t interrupted = 0;
std::signal(SIGINT, on_signal);
```

按 Ctrl+C 时把 `interrupted` 置 1，主循环下一轮退出。
现在只需要知道它让程序能优雅退出。

## 3.6 第一讲“从零写”的顺序

1. 写 `include/types.hpp` 的五个 struct（先照抄字段，理解含义）；
2. 写 `configs/simulation.yaml`；
3. 写 `io/config.cpp` 的 `load_config` / `load_calibration`；
4. 写 `src/main.cpp` 的空循环：只 `read`、`write`、`imshow`；
5. 编译运行，确认窗口能出图（检测和跟踪先留空）。

## 3.7 检查点

- 能说出 `Armor::corners` 的顺序；
- 能说出 `Target::position` 在哪个坐标系、单位是什么；
- 能解释为什么配置要放在 YAML 而不是写死在循环里；
- 能解释 `std::optional` 和“空结构体”的区别。

---

# 第四部分　第二讲：IO

## 4.1 这一讲解决什么问题

把 ROS2 的话题变成 C++ 的 `SensorData`，再把 `Command` 发回去。
你写的是**边界**，不是算法。

## 4.2 ROS2 五个概念（够用版）

| 概念 | 类比 | 本仓库 |
|---|---|---|
| Node | 一个进程里的通信端点 | `training_io` |
| Topic | 一条广播频道 | `/image_raw` |
| Publisher | 往频道发消息 | `/vision_send_data` |
| Subscription | 订阅频道 | `/image_raw`、`/vision_receive_data` |
| Callback | 收到消息时自动调用的函数 | 只缓存最新消息 |
| `spin_some` | 处理一下待处理消息 | 每轮 `read()` 调用 |

**QoS**：`SensorDataQoS()` 是传感器常用的“尽力而为”策略。
图像丢一两帧没关系，不要堵住队列。

## 4.3 IoContext 有哪些状态

```cpp
struct IoContext {
  Config config;
  rclcpp::Node::SharedPtr node;
  rclcpp::Subscription<...Image>::SharedPtr image_sub;
  rclcpp::Subscription<...VisionRecvData>::SharedPtr vision_sub;
  rclcpp::Publisher<...VisionSendData>::SharedPtr vision_pub;
  std::optional<...Image> latest_image;
  std::optional<...VisionRecvData> latest_vision;
  void open();
  std::optional<SensorData> read();
  void write(const Command&);
  void close();
};
```

**为什么回调只缓存，不处理**：ROS 回调运行在通信线程/执行器里，
在里面做检测会阻塞收包。正确做法是：回调只保存最新消息，`read()` 里处理。

## 4.4 open()：建立通信

```cpp
if (!rclcpp::ok()) rclcpp::init(0, nullptr);
node = rclcpp::Node::make_shared("training_io");
const auto sensor_qos = rclcpp::SensorDataQoS();
vision_pub = node->create_publisher<...>("/vision_send_data", sensor_qos);
image_sub = node->create_subscription<...>(
    "/image_raw", sensor_qos,
    [this](sensor_msgs::msg::Image::SharedPtr msg) { latest_image = *msg; });
vision_sub = node->create_subscription<...>(
    "/vision_receive_data", sensor_qos,
    [this](...::SharedPtr msg) { latest_vision = *msg; });
```

### 语法点：lambda 捕获 this

`[this]` 表示回调里能访问 `IoContext` 的成员 `latest_image`。
`SharedPtr msg` 是 ROS 消息的共享指针；`*msg` 取对象，复制到 `optional`。

## 4.5 read()：取一帧并转换

### 第一步：处理消息

```cpp
rclcpp::spin_some(node);
```

没有它，回调永远不会执行，`latest_image` 一直是空的。

### 第二步：没数据就等

```cpp
if (!latest_image || !latest_vision) {
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  return std::nullopt;
}
```

**为什么 sleep**：不 sleep 的话主循环会空转，占满一个 CPU 核。

### 第三步：时间戳对齐（最容易忽略）

```cpp
const rclcpp::Time image_ros_time(image_msg.header.stamp);
const rclcpp::Time now_ros_time = node->now();
const auto age = std::chrono::nanoseconds(
    (now_ros_time - image_ros_time).nanoseconds());
data.timestamp = Clock::now() - age;
```

图像的时间戳是 ROS 系统时钟；后续跟踪用 `steady_clock`。
先算“这张图从采集到现在过了多久”，再用 `steady_clock::now()` 减掉，
就得到图像时刻的 `steady_clock` 时间。

### 第四步：图像转换（所有权！）

```cpp
const cv::Mat rgb(image_msg.height, image_msg.width, CV_8UC3,
                  image_msg.data.data(), image_msg.step);
if (image_msg.encoding == "bgr8") {
  data.image = rgb.clone();
} else {
  cv::cvtColor(rgb, data.image, cv::COLOR_RGB2BGR);
}
```

- `cv::Mat(rows, cols, type, data, step)` 只是**借用** ROS 消息的内存；
- 回调返回后消息可能被释放，所以必须 `clone()` 或 `cvtColor()` 生成自己的图像；
- `step` 是每行字节数，兼容行末填充；
- 仿真器发 `rgb8`，OpenCV 习惯 `BGR`，所以 `RGB2BGR`。

### 第五步：弹速

```cpp
data.bullet_speed = latest_vision->bullet_speed.data;
```

### 第六步：IMU 四元数

```cpp
const double yaw = latest_vision->yaw * kDegToRad;
const double pitch = -latest_vision->pitch * kDegToRad;
const double roll = latest_vision->roll * kDegToRad;
const Eigen::AngleAxisd yaw_rotation(yaw, Eigen::Vector3d::UnitY());
const Eigen::AngleAxisd pitch_rotation(pitch, Eigen::Vector3d::UnitX());
const Eigen::AngleAxisd roll_rotation(roll, Eigen::Vector3d::UnitZ());
data.imu_q = Eigen::Quaterniond(yaw_rotation * pitch_rotation * roll_rotation);
data.imu_q.normalize();
```

- 接口单位是度，Eigen 用弧度；
- 接口是 YXZ 欧拉角：yaw 绕 Y、pitch 绕 X、roll 绕 Z；
- 接口的 pitch 方向和 Eigen 右手旋转相反，所以取负号；
- 乘法从右往左作用：先 roll，再 pitch，再 yaw；
- `normalize()` 防止数值漂移。

### 第七步：一帧只处理一次

```cpp
latest_image.reset();
return data;
```

`reset()` 把 `optional` 置空；下一帧到来前 `read()` 返回 `nullopt`。
**为什么**：否则同一张图会被反复处理，跟踪的 `dt` 变成 0。

## 4.6 write()：把命令发回去

```cpp
hnurm_interfaces::msg::VisionSendData msg;
msg.header.stamp = node->now();
msg.header.frame_id = "gimbal_link";
msg.target_state.data = 0;  // LOST_TARGET
...
const bool should_control = auto_aim && valid_command && command.control;
```

门控链：**自动瞄准模式 + 角度有限 + 算法请求控制**，三者都满足才控制。
`target_state`：0 丢失、1 收敛、2 开火。

角度接口用度：

```cpp
msg.yaw = static_cast<float>(
    std::remainder(command.yaw, 2.0 * kPi) * kRadToDeg);
msg.pitch = static_cast<float>(-command.pitch * kRadToDeg);
```

`std::remainder` 把 yaw 归一化到 `[-π, π]`，避免 ±180° 跳变。

## 4.7 close()

先发一条 `LOST_TARGET`，再 `reset()` 订阅/发布/节点，最后 `rclcpp::shutdown()`。
顺序不能反：节点关了就没法发消息。

## 4.8 第二讲验证

```bash
# 终端 1
./scripts/run_simulator.sh
# 终端 2
./scripts/run_training.sh
# 终端 3
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
export ROS_DOMAIN_ID=89
ros2 topic hz /image_raw
ros2 topic echo /vision_receive_data --once
```

预期：

```text
/image_raw 约 30~60 Hz
vision_receive_data：yaw 约 -90°，pitch 约 25°，roll 约 0，bullet_speed 25
```

## 4.9 第二讲“从零写”的顺序

1. 写 `IoContext` 的成员和四个函数声明；
2. 写 `open()`，先只建节点和订阅，回调里打印“收到一帧”；
3. 写 `read()`，先只返回时间戳和图像，`main` 里 `imshow`；
4. 加图像转换、弹速、四元数；
5. 写 `write()`，先只发 `LOST_TARGET`，再加快门控；
6. 写 `close()`。

## 4.10 检查点

- 能解释为什么回调里不做检测；
- 能解释 `clone()` 和 `cvtColor()` 的所有权区别；
- 能解释 `data.timestamp` 是怎么从 ROS 时间对齐到 `steady_clock` 的；
- 能解释 pitch 为什么要取负号。

---

# 第五部分　第三讲：装甲板检测

## 5.1 这一讲解决什么问题

输入一张 BGR 图像，输出若干块装甲板的四个角点：

```text
Armor::corners = {左上, 右上, 右下, 左下}，单位像素
```

只做检测，不做 PnP。

## 5.2 总体流程

```text
灰度图
→ 阈值 120
→ 3×3 膨胀
→ 找轮廓
→ 过滤：面积、宽高、宽高比、颜色、亮度
→ minAreaRect 得到灯条四角
→ 两两配对评分
→ 按分数贪心配对
→ 每条灯条取“朝外的长边”
→ 排成左上、右上、右下、左下
→ 最终宽高比检查
```

## 5.3 灰度、阈值、膨胀

```cpp
cv::Mat gray;
cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
cv::Mat binary;
cv::threshold(gray, binary, 120, 255, cv::THRESH_BINARY);
cv::dilate(binary, binary,
           cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));
```

**为什么阈值是 120**：3 m 时 150 够用；远距离灯条只有几个像素，
抗锯齿和光照衰减会把灰度峰值压到 130~140。120 覆盖暗灯条，
再靠形状/面积/宽高比过滤背景。

**为什么膨胀**：远距离灯条只有 2~3 px 宽，轮廓容易断；3×3 膨胀把它们连起来。

## 5.4 找灯条并过滤

```cpp
std::vector<std::vector<cv::Point>> contours;
cv::findContours(binary, contours, cv::RETR_EXTERNAL,
                 cv::CHAIN_APPROX_SIMPLE);

for (const auto& contour : contours) {
  const cv::Rect box = cv::boundingRect(contour);
  const double area = cv::contourArea(contour);
  if (area < 20.0 || area > 5000.0) continue;
  if (box.width < 2 || box.height < 8) continue;
  if (static_cast<double>(box.height) / box.width < 2.0) continue;
  ...
}
```

- 面积太小：噪声；太大：背景亮块；
- 宽度 <2 或高度 <8：不可能是一条竖直灯条；
- 高/宽 <2：不够“细长”。

### 颜色门限

```cpp
const cv::Scalar mean_bgr = cv::mean(image(box));
if (mean_bgr[2] > mean_bgr[0] + 40.0 &&
    mean_bgr[2] > mean_bgr[1] + 40.0) {
  continue;
}
```

仿真器里目标灯条是蓝/青色，背景里有红/橙色灯条。
`mean_bgr[2]` 是红色通道；红色明显高于蓝/绿就跳过。
**如果打红方，要反过来或去掉这条规则。**

### 旋转矩形

```cpp
const cv::RotatedRect rotated = cv::minAreaRect(contour);
std::array<cv::Point2f, 4> quad;
rotated.points(quad.data());
const double brightness = cv::mean(gray(box))[0];
```

`minAreaRect` 给出最小外接旋转矩形；`points()` 给出四个角（环序）。
亮度和矩形的四角一起存进 `LightBar`。

### 长边角度

```cpp
double angle = rotated.angle;
if (rotated.size.width < rotated.size.height) angle += 90.0;
return std::fmod(angle + 180.0, 180.0);
```

OpenCV 的 `angle` 描述 `size.width` 那条边；长边是另一条边时加 90°，
最后归一化到 `[0, 180)`，方便比较两条灯条是否平行。

## 5.5 两条灯条能不能配对

```cpp
double pair_score(const LightBar& left, const LightBar& right);
```

返回 `<=0` 表示不能配对；分数越大越可信。检查五项：

| 检查 | 条件 | 为什么 |
|---|---|---|
| 高度比 | `hmin/hmax >= 0.6` | 两条灯条高度应接近 |
| 亮度比 | `bmin/bmax >= 0.55` | 同一块装甲的灯条亮度接近 |
| 中心高度差 | `dy <= 0.45*hmax` | 两条灯条应大致在同一水平线 |
| 水平间距 | `gap/hmax` 在 0.8~2.8 | 装甲板宽度/灯条高度约 2.4 |
| 角度差 | `<= 20°` | 同一块板的两条灯条应平行 |

评分公式：

```text
height_ratio + (1 - dy/hmax)
+ 0.2 * (1 - |gap_ratio - 2|/2)
+ 0.8 * (1 - angle_diff/20)
```

高度、对齐、间距、平行各占一定权重；具体系数是经验值，能区分候选即可。

## 5.6 贪心配对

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

**为什么贪心**：一条灯条只能属于一块装甲板。按分数从高到低选，
选过的灯条标记 `used`，避免重复。简单、够用、可解释。

## 5.7 取外侧长边（本讲最容易写错的地方）

```cpp
std::array<cv::Point2f, 2> outer_long_edge(const LightBar& bar,
                                           const cv::Point2f& partner_center);
```

`minAreaRect::points()` 给的四个点是环序：

```text
q0 ---- q1
 |       |
q3 ---- q2
```

- `(q0,q1)` 和 `(q2,q3)` 是一组对边；
- `(q1,q2)` 和 `(q3,q0)` 是另一组对边；
- 比较两组边长之和，长的那组是灯条的两条长边；
- 再比较两条长边的中点，离**另一条灯条中心**更远的那条是外侧长边。

**为什么不能直接按 axis 投影取最小/最大两个点**：
装甲板偏航时，短边的两个角点可能恰好落在投影两端，
取回来的是一条只有几像素的短边，四边形会退化成三角形。

### 语法点：这段用到的语法

```cpp
const auto& q = bar.quad;  // auto 推断类型；& 不复制；const 只读
double d = cv::norm(q[0] - q[1]);  // 两点距离
std::array<cv::Point2f, 2> edge_a; // 固定两个点
return condition ? a : b;          // 三目运算符
```

- `const auto&`：不写具体类型，编译器推断；`&` 表示引用，不复制；
- `cv::norm(a - b)`：二维/三维点距离；
- `std::array<T,2>`：固定长度 2 的数组；
- `cond ? a : b`：条件为真取 a，否则取 b。

## 5.8 排成左上、右上、右下、左下

```cpp
std::array<cv::Point2f, 4> order_quad(
    std::array<cv::Point2f, 2> left,
    std::array<cv::Point2f, 2> right,
    const cv::Point2f& axis);
```

1. `axis` 是左灯条中心指向右灯条中心的单位向量；
2. `down = (-axis.y, axis.x)`，如果 `down.y < 0` 就取反，保证朝下；
3. 左侧两个点按 `dot(down)` 排序，上小下大；
4. 右侧同理；
5. 返回 `{left[0], right[0], right[1], left[1]}`。

**为什么先定 down 再排序**：图像坐标 y 向下；用点与 down 的点积
判断谁更靠下，比直接比较 y 更稳（装甲板可能旋转）。

### 语法点：点积和 swap

```cpp
cv::Point2f down(-axis.y, axis.x);  // 构造新点
float d = p.dot(down);              // 点积
if (a.dot(down) > b.dot(down)) std::swap(a, b);
```

- `.dot()`：两个向量的点积；点积越大，说明该点越靠 down 方向；
- `std::swap(a,b)`：交换两个值；
- `cv::Point2f(x,y)`：构造二维点。

## 5.9 最终检查

```cpp
const double armor_width = ...;
const double armor_height = ...;
if (armor_height < 1e-3 || armor_width / armor_height < 1.5) continue;
armor.large_armor = armor_width / armor_height > 2.5;
armor.class_id = -1;
armor.confidence = 1.0;
```

- 宽高比 <1.5：侧视/方形亮块，PnP 不可靠，直接不输出；
- `large_armor` 只是启发式，第四讲**不用它**选尺寸；
- `class_id = -1`：传统视觉不做数字识别；
- `confidence = 1.0`：传统视觉没有概率，固定 1。

## 5.10 第三讲“从零写”的顺序

1. 灰度 + 阈值，`imshow` 看二值图；
2. 加膨胀，看远处灯条是否连起来；
3. `findContours` + `boundingRect`，把所有轮廓画出来；
4. 加面积/宽高/宽高比过滤，画灯条框；
5. 加颜色/亮度过滤；
6. `minAreaRect` + `points`，画旋转矩形；
7. 两两配对，先只画连线；
8. 加 `pair_score`，看哪些配对通过；
9. 贪心配对，画装甲板四边形；
10. 加 `outer_long_edge` 和 `order_quad`，检查角点顺序；
11. 加最终宽高比检查。

**每一步都编译、运行、看图**。不要一次把 10 步写完。

## 5.11 第三讲验证

静止靶在 3 m 时，检测框大约：

```text
左上 (686, 633)  右上 (755, 633)
左下 (686, 662)  右下 (755, 662)
宽约 69 px，高约 29 px
```

如果框明显不贴合，按顺序检查：二值图 → 灯条 → 配对 → 外侧边 → 角点顺序。

## 5.12 常见错误

- 阈值太高 → 远处灯条消失；
- 膨胀太大 → 两条灯条粘在一起；
- 面积/宽高比过滤太严 → 远距离漏检；
- 配对间距范围不对 → 大/小装甲混配；
- 角点顺序错 → 第四讲 PnP 解出翻转姿态；
- 用 `large_armor` 选物理尺寸 → 距离错误。

## 5.13 检查点

- 能在纸上画出 `minAreaRect` 的四个点和对边分组；
- 能解释为什么取外侧长边，而不是投影极值；
- 能解释 `down` 向量和角点排序；
- 能说出五个配对检查各自的物理意义。

---

# 第六部分　第四讲：PnP + 卡尔曼跟踪

## 6.1 这一讲解决什么问题

第三讲给四个像素角点；第四讲要回答：

```text
这块板在云台前方多远、偏左还是偏右、多高、往哪走、250 ms 后在哪？
```

输出：

```cpp
Target {
  position;  // m，世界系，相对云台原点
  velocity;  // m/s，同一坐标系
}
```

## 6.2 数据流

```text
四个角点（像素）
→ solvePnP → tvec（相机系，m）
→ R_camera2gimbal * tvec + t_camera2gimbal → p_gimbal（云台系）
→ C → p_model（仿真器模型系）
→ imu_q → p_map
→ D → p_world（世界系）
→ 卡尔曼 → position / velocity
→ 250 ms 预测 → 橙色框 + 左下角误差
```

## 6.3 PnP：四个点为什么能算 3D

### 近大远小

已知物体真实宽度 `W`、图像里的像素宽度 `w`、焦距 `fx`：

```text
Z ≈ fx * W / w
```

例子：`W=0.14 m`、`w=66 px`、`fx=1303.7`：

```text
Z ≈ 1303.7 * 0.14 / 66 ≈ 2.77 m
```

### 为什么用四个角

只量一条边有两个问题：板子一转，边会变短；只知道距离，不知道方向。
四个角同时提供距离、左右、高低、姿态。

### 物体点和图像点必须一一对应

| 下标 | 图像点 | 物体点（板中心为原点，x 右、y 下、z 向外） |
|---|---|---|
| 0 | 左上 | `(-w/2, -h/2, 0)` |
| 1 | 右上 | `(+w/2, -h/2, 0)` |
| 2 | 右下 | `(+w/2, +h/2, 0)` |
| 3 | 左下 | `(-w/2, +h/2, 0)` |

### 尺寸为什么是 140×60 mm

标准小装甲标称 135×55 mm，但第三讲的角点是**灯条外侧长边**。
实测用 140×60 时重投影 0.05 px，且和 TF 真值距离一致；
用 135×55 距离偏短约 0.16 m。**这是按检测角点定义标定的，不是改标准。**

### 代码骨架

```cpp
const std::vector<cv::Point3f> object_points = {
    {-0.070f, -0.030f, 0.0f},
    { 0.070f, -0.030f, 0.0f},
    { 0.070f,  0.030f, 0.0f},
    {-0.070f,  0.030f, 0.0f},
};
std::vector<cv::Point2f> image_points(armor.corners.begin(),
                                      armor.corners.end());
cv::Mat rvec, tvec;
cv::solvePnP(object_points, image_points, calibration.matrix,
             calibration.distortion, rvec, tvec, false,
             cv::SOLVEPNP_IPPE);
```

### 重投影自检（必须做）

```cpp
std::vector<cv::Point2f> reprojected;
cv::projectPoints(object_points, rvec, tvec, calibration.matrix,
                  calibration.distortion, reprojected);
// 每个角点误差 = cv::norm(reprojected[i] - image_points[i])
// 平均值 > 5 px 就丢弃
```

**为什么**：平面 PnP 有两解，一个解可能“看起来像”。重投影误差是作业检查。
实测 0.05~0.5 px。

### 语法点：cv::Mat::at、Vec3d、IPPE

`tvec` 是 `cv::Mat`（3×1，`CV_64F`）。取第 i 个分量：

```cpp
double x = tvec.at<double>(0);
double y = tvec.at<double>(1);
double z = tvec.at<double>(2);
```

取出来后再构造 `Eigen::Vector3d`，因为后面的矩阵运算用 Eigen：

```cpp
const Eigen::Vector3d p_cam(tvec.at<double>(0), tvec.at<double>(1),
                            tvec.at<double>(2));
```

`solvePnP` 的最后一个参数是解法：

- `cv::SOLVEPNP_IPPE`：适合平面四点，快；
- `cv::SOLVEPNP_ITERATIVE`：通用迭代解。

代码先试 IPPE；如果失败或深度为负，再回退迭代法。
**失败要显式处理**：`if (!ok || tvec.empty()) return std::nullopt;`。

## 6.4 坐标链：为什么不是直接乘 imu_q

### 相机 → 云台

```cpp
p_gimbal = calibration.camera_to_gimbal * p_cam
         + calibration.camera_to_gimbal_translation;
```

`R_camera2gimbal` 第 j 列 = 相机第 j 个轴在云台系里的方向。
当前配置：

```text
相机 x（右） → 云台 -y（右）
相机 y（下） → 云台 前下方
相机 z（前） → 云台 前上方（相机上仰 25°）
```

### 云台 → 世界

`imu_q` 是仿真器模型系到 map 系的旋转，不是讲义云台系到世界系。
需要两个固定换基：

```text
讲义云台系 --C--> 仿真器模型系 --q--> map --D--> 讲义世界系
```

```cpp
C = [ 0  -1   0 ]    // 讲义 x 前  = 模型 (0,0,-1)
    [ 0   0   1 ]    // 讲义 y 左  = 模型 (-1,0,0)
    [-1   0   0 ]    // 讲义 z 上  = 模型 (0,1,0)

D = [ 1   0   0 ]    // map x（指向靶车） = 世界 x 前
    [ 0   0  -1 ]    // map y（上）      = 世界 z 上
    [ 0   1   0 ]    // map z（右）      = 世界 -y 左
```

```cpp
p_world = D * (q * (C * p_gimbal));
```

反变换（画预测框用）：

```cpp
p_gimbal = C.transpose() * (q.conjugate() * (D.transpose() * p_world));
p_cam = R_camera2gimbal.transpose() *
        (p_gimbal - t_camera2gimbal);
```

**验证**：静止靶实测 `p_world=(2.782, 0.001, -0.066)`，
TF 真值 `(2.780, 0, -0.066)`，误差约 0.002 m。

> 为什么静止靶是 2.78 m 不是 3.0 m：3.0 m 是靶车中心，前装甲中心
> 在车体前方约 0.22 m，离观察者更近。

## 6.5 卡尔曼滤波：为什么不用简单差分

```text
v = (p_now - p_last) / dt
```

位置噪声 1 cm、`dt≈0.02 s` 时，速度噪声约 0.5 m/s，静止靶会“抖”。
卡尔曼滤波 = **用运动模型预测 + 用测量修正**，自动权衡。

### 状态和匀速模型

```text
x = [px, py, pz, vx, vy, vz]^T
p_new = p_old + v_old * dt
v_new = v_old

F = [ I   dt*I ]
    [ 0    I  ]
```

### 语法点：6 维状态和块操作

```cpp
using StateVector = Eigen::Matrix<double, 6, 1>;
using StateCovariance = Eigen::Matrix<double, 6, 6>;
StateVector x = StateVector::Zero();
StateCovariance P = StateCovariance::Identity();

x.head<3>() = position;   // 前 3 个 = 位置
x.tail<3>() = velocity;   // 后 3 个 = 速度
P.block<3,3>(0,0) = ...;  // 左上 3×3 子块
```

- `Matrix<double,6,1>` 是固定 6 行 1 列；
- `head<3>()` / `tail<3>()` 取前/后 3 个；
- `block<3,3>(r,c)` 取从第 r 行第 c 列开始的 3×3 子块；
- `Zero()` / `Identity()` 是静态函数，返回零/单位矩阵。

### 语法点：std::deque

预测队列用 `std::deque<PendingPrediction>`：

```cpp
queue.push_back(item);   // 放到队尾
queue.front();           // 看队首
queue.pop_front();       // 弹掉队首
queue.empty();           // 是否为空
```

用 `deque` 而不是 `vector`，是因为只需要在两端操作，不需要随机访问。

### 预测

```text
x⁻ = F x
P⁻ = F P Fᵀ + Q
```

`P` 是“我有多不确定”；`Q` 是过程噪声（目标可能不按匀速走）。
本实现：

```text
Q = q * [ dt³/3 I   dt²/2 I ]
        [ dt²/2 I   dt I    ]
q = 0.5 (m/s²)²
```

### 更新

测量只有位置：

```text
z = [px, py, pz]^T
H = [ I   0 ]
```

五步：

```text
1. 新息 y = z - H x⁻
2. S = H P⁻ Hᵀ + R
3. K = P⁻ Hᵀ S⁻¹
4. x = x⁻ + K y
5. P = (I - K H) P⁻
```

`R = σ² I`，`σ = 0.02 m`。

**直观理解**：`K` 是“这次测量占多少权重”。
`R` 大 → 更信模型，速度平滑但滞后；`R` 小 → 更信测量，响应快但抖。
`Q` 大 → 更信测量，机动跟得快；`Q` 小 → 更平滑但转弯滞后。

### 初始化：第一帧不算速度

- 第一帧：只记录位置，返回 `nullopt`（ARMED）；
- 第二帧：用两帧位置差算初始速度，初始化卡尔曼，返回第一个 `Target`；
- 之后：predict → update。

**为什么**：只有一帧没有 `dt`，算不出速度；硬填 0 会让第五讲误以为目标静止。

### 状态机

```text
IDLE --第一帧--> ARMED --第二帧--> TRACKING
  ↑                                  │
  └──────── 丢失超时 0.2 s ───────────┘
```

无观测：返回 `nullopt`，清预测框和误差；0.2 s 后 reset。

### 数据关联

- 第一帧：选图像面积最大的候选；
- 有历史：用预测位置选最近的候选；
- 距离 > 0.5 m：认为换了目标，丢弃这一帧；
- 每块候选先过 PnP 重投影筛选（>5 px 丢弃）。

**为什么**：一帧可能检测到多块板；`confidence` 全是 1.0，不能靠它区分。

## 6.6 250 ms 预测与误差

```cpp
double horizon = state.prediction_horizon;  // 默认 0.25 s
predicted = target.position + target.velocity * horizon;
```

`n` 是变量：改 `prediction_horizon` 即可；培训窗口按 `[` / `]`
以 50 ms 为步长调整（50~1000 ms），标签显示当前 `+xxx ms`。

### 画预测框（简单版）

1. 用当前 `tvec` 投影出当前中心像素；
2. 把 `predicted` 反变换回相机系，投影出预测中心像素；
3. 两个像素相减得到 2D 位移；
4. 当前四个角点加位移，就是橙色预测框。

**不能把速度直接乘像素**：速度是 m/s，必须经过投影。

### 延迟比对

```text
due = timestamp + n
queue.push({due, predicted});
```

当 `timestamp >= due`：

```text
error = |p_measured_now - predicted|
```

存到 `last_prediction_error`，`main.cpp` 画在左下角。
实测误差 0.015~0.080 m，满足 <0.1 m。

### 位姿可视化

用 `rvec` 把装甲板局部坐标轴投回图像：

- x 红、y 绿、z 蓝，轴长 7 cm；
- 静止靶正对相机时，红线水平、绿线竖直、蓝线缩成一点；
- 这说明姿态解合理；重投影误差同时验证位置和姿态。

## 6.7 第四讲“从零写”的顺序

1. 打印 `armors.size()` 和四个角点；
2. 写物体点、图像点、`solvePnP`，打印 `tvec` 和重投影；
3. 加 `p_gimbal`，验证 `x≈3`、`y≈0`、`z≈高度差`；
4. 加 `C/q/D`，打印 `p_world`，和 TF 真值比；
5. 第一帧记录、第二帧初始化速度；
6. 加卡尔曼 predict/update，打印 `position/velocity`；
7. 加数据关联和丢失处理；
8. 加 250 ms 预测队列和左下角误差；
9. 加橙色预测框和位姿轴。

每一步都要有预期数字，对不上不要往下走。

## 6.8 第四讲验证

```bash
./scripts/build_training.sh
./scripts/run_simulator.sh   # 终端 1
./scripts/run_training.sh    # 终端 2
```

静止靶预期：

```text
tvec ≈ (0.001, 0.218, 2.645)
p_world ≈ (2.782, 0.001, -0.066)
TF 真值 ≈ (2.780, 0, -0.066)
误差 ≈ 0.002 m
重投影 ≈ 0.05 px
```

平移靶（按 F6 一次）：

```text
p_world.x ≈ 2.78，p_world.y 在 ±0.5 m 往返，p_world.z ≈ -0.066
v_y 峰值 ≈ 0.81 m/s（理论 0.785）
预测误差 0.015~0.080 m
```

目标丢失：橙色框和误差立即消失，0.2 s 后 reset。

### 用 TF 看真值

终端 3：

```bash
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
export ROS_DOMAIN_ID=89
python3 scripts/show_ground_truth.py
```

脚本从同一个 `/tf` 消息里取 `odom`（云台位置）和最近的装甲板，
按下面的换基算世界系真值：

```text
p_ros = p_armor - p_gimbal
p_world_gt = B * p_ros
B = D * M^T = [ 0  -1   0 ]
              [ 1   0   0 ]
              [ 0   0   1 ]
```

也就是 `p_world_gt = (-p_ros.y, p_ros.x, p_ros.z)`。
静止靶实测 `p_world_gt=(2.780, 0.000, -0.066)`。
**装甲 ID 每次启动可能变化**，脚本选“最近的装甲板”，不要写死 `armor_4`。

## 6.9 第四讲常见错误

1. 物体点顺序和 `corners` 不一致 → 姿态翻转；
2. 毫米当米 → 距离差 1000 倍；
3. 宽高写反 → 距离/姿态错；
4. 忘记 `t_camera2gimbal` → 位置差约 0.2 m；
5. 直接把 `imu_q` 乘 `p_gimbal` → 方向整体错；
6. `q * v` 写成 `v * q`；
7. 四元数没归一化；
8. 第一帧就输出速度 0；
9. 无观测继续输出旧 Target；
10. 预测在相机系做，或速度直接乘像素；
11. 拿当前帧和任意旧预测比，不按 `due` 时间匹配；
12. 目标丢失后还画旧预测框；
13. 期望静止靶 3.0 m，实际前装甲 2.78 m；
14. 改检测角点定义后不重新标定 140×60。

## 6.10 答辩速答

**Q：为什么 `tvec` 不直接当世界坐标？**
它在相机光学系；要经过相机→云台→世界，并加相机安装偏移。

**Q：为什么用 `D q C` 不直接用 `q`？**
`imu_q` 是模型系到 map 系；讲义云台系/世界系的轴与它们不一致。
`C` 换到模型系，`D` 换到讲义世界系；静止靶验证误差 2 mm。

**Q：为什么尺寸 140×60？**
第三讲角点是灯条外侧长边，不是标称板边；140×60 重投影 0.05 px，
且和 TF 距离一致。

**Q：卡尔曼比差分好在哪？**
差分把位置噪声放大 1/dt；卡尔曼用匀速模型预测 + 测量修正，
通过 Q/R 权衡平滑和响应。

**Q：Q/R 调大调小会怎样？**
Q 大更信测量、机动快但抖；Q 小更平滑但滞后。
R 大更信模型、平滑但滞后；R 小更信测量、快但抖。

**Q：第一帧为什么返回 nullopt？**
没有 dt，算不出速度；填 0 会让第五讲误判静止。

**Q：目标丢了为什么不能继续输出？**
没有观测就没有当前目标；继续输出会让第五讲瞄准/开火一个可能已经消失的目标。

---

# 第七部分　第四讲开源参考

> 调研的目的不是照抄，而是知道别人怎么分工、我们为什么选简单方案。

## 7.1 rm_vision / rm_auto_aim（华南师范大学 PIONEER）

- 链接：
  - `https://github.com/chenjunnn/rm_vision`
  - `https://github.com/chenjunnn/rm_auto_aim`
  - 2024 维护分支：`https://github.com/FaterYU/rm_auto_aim`
- PnP：传统视觉灯条 + 数字识别；四个角点 `solvePnP`；重投影/几何筛选。
- 跟踪：EKF，状态含位置、yaw、平移速度、yaw 角速度、装甲板半径。
- 选板：多目标 + 装甲板切换逻辑 + 丢失状态机。
- 借鉴：PnP + 重投影筛选；两帧初始化；丢失 fail closed；保持同一块板。
- 未做：yaw/半径/角速度状态、数字识别、多目标全局管理。

## 7.2 WUST-RM/awakening

- 链接：`https://github.com/WUST-RM/awakening`
- 文档：`docs/algorithm/estimation.md`
- PnP 只作观测；整车结构先验生成各装甲板/灯条预测；
- 整车级误差状态 EKF：车体中心位置/速度、SO(3) 姿态、yaw 角速度、
  装甲板半径（对数）、高度差。
- 借鉴：跟踪整车而非单板；用预测位置做关联；状态量有物理意义。
- 未做：本讲只要求单目标匀速，所以不上整车 EKF。

## 7.3 HYL0924/FYT2024_vision（中南大学 FYT）

- 链接：`https://github.com/HYL0924/FYT2024_vision`
- 基于 rm_vision 扩展；重写 PnP 选解；定时器固定频率；
- 增加能量机关、哨兵定位、导航。
- 借鉴：PnP 多解/异常解要筛选；`dt` 异常要处理。
- 未做：`solvePnPGeneric` 多解枚举；本实现用 IPPE + 重投影 + 迭代回退。

## 7.4 Jacob123-p/PlugYourRM

- 链接：`https://github.com/Jacob123-p/PlugYourRM`
- Python 可插拔自瞄仿真；PnP / 跟踪器（EKF、多目标关联、选板）/ 弹道分层。
- 借鉴：分层；用仿真真值评估；跟踪输出和可视化数据分离。
- 未做：可插拔框架、多目标关联。

## 7.5 tup-robomaster/tup-vision-2023-based

- 链接：`https://github.com/tup-robomaster/tup-vision-2023-based`
- 小陀螺检测、双阈值防抖、旋转约束、预测发散评价。
- 借鉴：旋转靶要防抖；预测要有评价。
- 未做：小陀螺模型和专用防抖。

## 7.6 对比表

| 项目 | PnP | 跟踪 | 选板 | 优点 | 缺点 |
|---|---|---|---|---|---|
| rm_vision / rm_auto_aim | solvePnP + 重投影/几何筛选 | EKF（yaw/半径/角速度） | 多目标 + 状态机 | 工程完整、ROS2 生态好 | 状态多、参数多 |
| awakening | PnP 作观测 + 结构先验 | 整车级 EKF（SO(3)） | 结构先验关联 | 旋转靶建模强 | 数学复杂 |
| FYT2024_vision | 重写 PnP 选解 | 基于 rm_vision | 扩展多模块 | 选解稳、频率固定 | 依赖多 |
| PlugYourRM | 分层 PnP | 可插拔 EKF | 多目标关联 | 适合教学对比 | Python 实时性有限 |
| **本实现** | IPPE + 重投影筛选 | **线性卡尔曼 [p,v]** | **最近邻 + 0.5 m 门限** | 简单、可解释、易验收 | 无 yaw/半径，旋转靶一般 |

## 7.7 我们的选择

- PnP：`SOLVEPNP_IPPE`，失败回退迭代法；重投影 >5 px 丢弃；
- 坐标：相机 → 云台（含偏移）→ 模型 → map → 世界；
- 跟踪：6 维线性卡尔曼，匀速模型；两帧初始化；
- 关联：第一帧最大面积，之后最近邻 + 0.5 m 门限；
- 预测：世界系 `p + v*n`，投影画橙色框；
- 丢失：`nullopt`，0.2 s 超时 reset。

**后续升级方向**：EKF 加 yaw/半径/角速度；多目标全局关联；
目标姿态变化时用完整 3D 角点画预测框；第五讲加弹道/延迟补偿。

---

# 第八部分　总验收与调试路线

## 8.1 总验收清单

### 第一讲

- [ ] `./scripts/build_training.sh` 成功，无警告；
- [ ] `configs/simulation.yaml` 能改 `display`；
- [ ] 能解释 `CameraCalibration`、`SensorData`、`Armor`、`Target`、`Command`；
- [ ] 能解释主循环每一步。

### 第二讲

- [ ] `/image_raw` 有数据；
- [ ] `vision_receive_data` 的 yaw/pitch/roll/bullet_speed 能读出来；
- [ ] 能解释时间戳对齐、图像所有权、四元数构造；
- [ ] `write()` 能发 `LOST_TARGET`/`CONVERGING`。

### 第三讲

- [ ] 二值图里灯条清楚；
- [ ] 检测框贴合装甲板；
- [ ] 角点顺序左上、右上、右下、左下；
- [ ] 静止靶 3 m 时框约 69×29 px；
- [ ] 旋转/侧视不输出退化四边形。

### 第四讲

- [ ] 静止靶 `p_world≈(2.78,0,-0.07)`，重投影 <2 px；
- [ ] 静止靶速度 <0.1 m/s；
- [ ] 平移靶速度峰值 ≈0.785 m/s，主要在 y 轴；
- [ ] 橙色预测框 + 左下角误差；
- [ ] 目标丢失返回 `nullopt`，清预测；
- [ ] 第一帧不输出 Target；
- [ ] 能解释每一行代码和答辩问题。

## 8.2 调试路线（从下往上）

```text
1. 图像有没有？          ros2 topic hz /image_raw
2. 检测有没有？          armors.size()、画框
3. PnP 对不对？          tvec、重投影
4. 坐标链对不对？        p_gimbal、p_world、TF
5. 跟踪对不对？          v、预测误差
6. 可视化对不对？        绿框/橙框/左下角
```

**不要跳层**：第 3 层错了，第 5 层调参数没有意义。

## 8.3 常见编译错误速查

| 报错 | 原因 | 修复 |
|---|---|---|
| `fatal error: opencv2/... No such file` | 没装 OpenCV 或 CMake 没 find_package | 检查环境/CMake |
| `'cv::solvePnP' not declared` | 少 include | `#include <opencv2/calib3d.hpp>` |
| `no matching function for call` | 参数类型/个数不对 | 看函数签名 |
| `cannot convert 'cv::Mat' to 'Eigen::...'` | 类型不兼容 | 逐元素取或 `Eigen::Map` |
| `undefined reference` | 实现没编译/没链接 | 检查 CMake 源文件/库 |
| `expected ';'` | 上一行少分号 | 看上一行 |
| `segmentation fault` | 空 vector 取 `[0]`、空指针 | 先判空 |

## 8.4 卡住时的提问模板

```text
阶段：第几讲 / 第几步
我改了哪个文件/函数：
我期望看到：
我实际看到（完整输出/报错）：
我已经试过：
我卡住的那一行/概念：
```

不要发“帮我写一下”。把预期和实际贴出来，问题通常已经解决一半。

## 8.5 建议的学习节奏

| 单元 | 内容 | 时间 |
|---|---|---|
| 1 | 语法急救 + 第一讲骨架 | 2~3 h |
| 2 | 第二讲 open/read | 2~3 h |
| 3 | 第二讲 write/close + 验证 | 1~2 h |
| 4 | 第三讲 预处理/灯条 | 2~3 h |
| 5 | 第三讲 配对/角点 | 3~4 h |
| 6 | 第四讲 PnP | 3~4 h |
| 7 | 第四讲 坐标链 | 3~4 h |
| 8 | 第四讲 卡尔曼 | 3~4 h |
| 9 | 第四讲 预测/可视化 | 2~3 h |
| 10 | 总验收/答辩 | 2~3 h |

**没完成就顺延，不要带着错误数字进入下一讲。**

---

# 附录 A　术语速查

| 术语 | 一句话解释 |
|---|---|
| Node | ROS2 的一个通信端点 |
| Topic | 一条广播频道 |
| QoS | 消息传输策略（可靠/尽力而为） |
| TF | ROS 的坐标变换树 |
| IMU | 惯性测量单元；本仓库用它提供云台姿态 |
| yaw / pitch / roll | 偏航/俯仰/横滚 |
| 四元数 | 表示 3D 旋转的 4 个数，避免万向锁 |
| PnP | 已知 3D 点和 2D 像素，反求相机位姿 |
| 重投影误差 | 把 3D 点投回图像，和原像素的差 |
| 相机光学系 | x 右、y 下、z 前 |
| 云台系 | x 前、y 左、z 上（讲义约定） |
| 世界系 / IMU 稳定系 | x 前、y 左、z 上，不随云台转 |
| EKF | 扩展卡尔曼滤波，非线性模型 |
| KF | 线性卡尔曼滤波 |
| 协方差 P | 状态有多不确定 |
| Q | 过程噪声（模型有多不信任） |
| R | 测量噪声（测量有多不信任） |
| K | 卡尔曼增益（测量占多少权重） |
| 状态机 | IDLE/ARMED/TRACKING 等状态切换 |
| fail closed | 没有可靠观测就不输出目标 |
| ROI | 图像里的一个矩形区域 |
| 阈值 | 灰度大于它的像素变白 |
| 轮廓 | 二值图里连在一起的白色区域边界 |
| 灯条 | 装甲板两侧的细长亮条 |
| minAreaRect | 最小外接旋转矩形 |
| 数据关联 | 这一帧的哪块板和上一帧是同一个目标 |

---

# 附录 B　常用命令

```bash
# 编译
./scripts/build_training.sh

# 终端 1：仿真器
./scripts/run_simulator.sh

# 终端 2：培训程序
./scripts/run_training.sh

# 终端 3：ROS2 环境
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
export ROS_DOMAIN_ID=89

# 看话题
ros2 topic list
ros2 topic hz /image_raw
ros2 topic echo /vision_receive_data --once

# 看 TF 真值
ros2 run tf2_ros tf2_echo map armor_4
ros2 run tf2_ros tf2_echo map gimbal_link
python3 scripts/show_ground_truth.py

# 录屏（需要培训窗口已打开）
./scripts/record_training.sh lesson04_static.mp4 20
./scripts/record_training.sh lesson04_translating.mp4 20
```

**窗口快捷键**：

- 仿真窗口：`F6` 循环切换静止靶 → 平移靶 → 旋转靶；
- 培训窗口：`q` / `Esc` 退出；`[` / `]` 调整预测时间 n；
- 终端：`Ctrl+C` 退出程序。

---

# 第九部分　完整源码逐句讲解（离线手册）

> 这一部分把前四讲用到的所有源文件**完整写进文档**，并逐段/逐句解释。
> 你可以不打开电脑、不打开源文件，只读这一部分复习。
>
> 阅读约定：
>
> - 代码块前面的 `1 |`、`2 |` 是**源文件行号**，方便和仓库对照；
> - “翻译”表解释每个变量/函数名里的英文单词；
> - “逐句讲解”按逻辑块解释每一行在干什么、为什么这么写；
> - 相同的语法模式（如 `const auto&`）第一次出现时详细讲，后面只提醒；
> - 代码是当前仓库的快照，若以后改了代码，以源文件为准。

### 源码索引

| 章节 | 文件 | 作用 |
|---|---|---|
| 9.1 | `include/types.hpp` | 五讲之间的数据合同 |
| 9.2 | `include/lessons.hpp` | 第二~五讲函数声明 |
| 9.3 | `io/config.hpp` | 配置结构 |
| 9.4 | `io/config.cpp` | 读 YAML、构造标定 |
| 9.5 | `io/io_context.hpp` | IO 状态和四个操作 |
| 9.6 | `lessons/lesson02_io.cpp` | ROS2 收发实现 |
| 9.7 | `lessons/lesson03_detection.cpp` | 装甲板检测完整实现 |
| 9.8 | `include/tracking_state.hpp` | 第四讲跨帧状态 |
| 9.9 | `lessons/lesson04_tracking.cpp` | PnP + 卡尔曼完整实现 |
| 9.10 | `src/main.cpp` | 主循环与可视化 |
| 9.11 | `CMakeLists.txt` | 构建配置 |
| 9.12 | `configs/simulation.yaml` | 运行配置 |
| 9.13 | `scripts/build_training.sh` 等 | 构建/启动脚本 |
| 9.14 | `scripts/show_ground_truth.py` | TF 真值查看 |

**建议读法**：第一次写某一讲时，先读对应章节的“完整代码”跟着写，
再读“逐句讲解”；复习时只看“逐句讲解”和代码注释。

### 命名规律（先看，后面就不迷路）

| 前缀/写法 | 含义 | 例子 |
|---|---|---|
| `k` | constant，常量 | `kMaxDt`、`kArmorWidth` |
| `p_` | position，位置 | `p_world`、`p_gimbal`、`p_cam` |
| `R_` | rotation matrix，旋转矩阵 | `R_camera2gimbal` |
| `t_` / `tvec` | translation，平移 | `t_camera2gimbal`、`tvec` |
| `rvec` | rotation vector，旋转向量 | OpenCV PnP 输出 |
| `q` / `imu_q` | quaternion，四元数 | `imu_q` |
| `dt` | delta time，时间差 | `kMaxDt`、`prediction_dt` |
| `has_` | 是否拥有/是否发生 | `has_prediction`、`has_previous` |
| `last_` | 上一次/最近一次 | `last_update`、`last_seen` |
| `is_` / `valid` | 是否是/是否有效 | `valid()`、`is_left` |
| `i, j` | 循环下标 | `for (i...)` |
| `idx` | index，下标 | `pair.left` |
| `min/max` | 最小/最大 | `hmin`、`hmax` |
| `num` / `size` | 数量/大小 | `armors.size()` |

**命名风格**：

- 类型用 `PascalCase`：`CameraCalibration`、`TrackingState`；
- 函数/变量用 `snake_case`：`load_config`、`previous_position`；
- 常量用 `kPascalCase`：`kPi`、`kMaxDt`；
- 结构体成员不加前缀：`armor.corners`，不是 `armor.m_corners`。

**为什么统一命名**：读代码时先看名字就知道“这是位置/矩阵/常量/布尔”，
不用每次都翻定义。

## 9.1 文件：`include/types.hpp`

**这一文件的作用**：第一讲：讲与讲之间的数据合同

**完整代码（带源文件行号）**：

```cpp
   1 | #pragma once
   2 | #include <Eigen/Geometry>
   3 | #include <opencv2/core.hpp>
   4 | #include <array>
   5 | #include <chrono>
   6 | 
   7 | namespace training {
   8 | using Clock = std::chrono::steady_clock;
   9 | using TimePoint = Clock::time_point;
  10 | constexpr double kPi = 3.14159265358979323846;
  11 | 
  12 | // IO 提供的算法输入；错误、连接状态和设备模式留在 IO 层。
  13 | struct CameraCalibration {
  14 |   cv::Mat matrix; // 3x3 CV_64F，相机光学坐标系
  15 |   cv::Mat distortion;
  16 |   Eigen::Matrix3d camera_to_gimbal = Eigen::Matrix3d::Identity();
  17 |   Eigen::Vector3d camera_to_gimbal_translation = Eigen::Vector3d::Zero();
  18 |   unsigned width=0, height=0;
  19 |   bool valid() const { return !matrix.empty(); }
  20 | };
  21 | 
  22 | struct SensorData {
  23 |   cv::Mat image;  // CV_8UC3，BGR，独立拥有像素内存
  24 |   TimePoint timestamp{};
  25 |   Eigen::Quaterniond imu_q = Eigen::Quaterniond::Identity();
  26 |   double bullet_speed = 0;  // m/s
  27 | };
  28 | 
  29 | // 第三讲输出：一块装甲板的图像观测。
  30 | struct Armor {
  31 |   std::array<cv::Point2f, 4> corners{};  // 左上、右上、右下、左下
  32 |   bool large_armor = false;
  33 |   int class_id = -1;
  34 |   double confidence = 0;
  35 | };
  36 | 
  37 | // 第四讲输出：当前观测时刻的单目标状态。无目标用 std::nullopt 表示。
  38 | struct Target {
  39 |   Eigen::Vector3d position = Eigen::Vector3d::Zero();  // m，IMU稳定系中相对云台原点的目标向量
  40 |   Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // m/s，同一坐标系
  41 | };
  42 | 
  43 | // 第五讲输出：绝对角使用 rad，IO 边界统一转换单位和方向。
  44 | struct Command {
  45 |   bool control = false;
  46 |   bool shoot = false;
  47 |   double yaw = 0;
  48 |   double pitch = 0;
  49 | };
  50 | }  // namespace training
```

### 9.1 逐句讲解：`include/types.hpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `CameraCalibration` | camera + calibration | 相机标定 |
| `matrix` | — | 内参矩阵 |
| `distortion` | — | 畸变系数 |
| `camera_to_gimbal` | camera + to + gimbal | 相机 → 云台的旋转 |
| `translation` | — | 平移 |
| `width` / `height` | — | 宽 / 高 |
| `valid` | — | 有效的 |
| `SensorData` | sensor + data | 传感器数据 |
| `image` | — | 图像 |
| `timestamp` | time + stamp | 时间戳 |
| `imu_q` | IMU + q(uaternion) | IMU 四元数 |
| `bullet_speed` | bullet + speed | 弹丸速度 |
| `Armor` | — | 装甲板 |
| `corners` | — | 角点 |
| `large_armor` | large + armor | 大装甲 |
| `class_id` | class + id | 类别编号 |
| `confidence` | — | 置信度 |
| `Target` | — | 目标 |
| `position` | — | 位置 |
| `velocity` | — | 速度 |
| `Command` | — | 命令 |
| `control` | — | 控制 |
| `shoot` | — | 开火 |
| `yaw` | — | 偏航角 |
| `pitch` | — | 俯仰角 |

#### 逐句讲解

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `#pragma once` | 头文件保护：同一个 `.hpp` 在一个 `.cpp` 里只展开一次，防止重复定义。 |
| 2-5 | `#include <Eigen/Geometry>` 等 | 引入 Eigen 的几何类型（四元数/旋转）、OpenCV 的 `cv::Mat`/`cv::Point2f`、`std::array`、`std::chrono`。 |
| 8-9 | `using Clock = std::chrono::steady_clock;` | 给 `steady_clock` 起别名 `Clock`；`steady_clock` 是单调时钟，适合算时间差，不受系统时间调整影响。 |
| 9 | `using TimePoint = Clock::time_point;` | `TimePoint` 表示“某个时刻”，只能和另一个 `TimePoint` 相减得到时长。 |
| 10 | `constexpr double kPi = 3.14159...;` | 编译期常量；`k` 前缀是本仓库常量的命名习惯（k = constant）。 |
| 13 | `struct CameraCalibration {` | 相机标定数据包；`struct` 默认 public，适合纯数据。 |
| 14 | `cv::Mat matrix;` | 3×3 相机内参。`cv::Mat` 是 OpenCV 的矩阵/图像类型，这里存 `CV_64F`。 |
| 15 | `cv::Mat distortion;` | 畸变系数，当前是 1×5 全 0。 |
| 16 | `Eigen::Matrix3d camera_to_gimbal = Eigen::Matrix3d::Identity();` | 相机光学系 → 云台系的 3×3 旋转；`3d` 表示 3×3 double；默认单位矩阵。 |
| 17 | `Eigen::Vector3d camera_to_gimbal_translation = Eigen::Vector3d::Zero();` | 相机光心在云台系里的位置，单位 m；默认 0，实际配置会覆盖。 |
| 18 | `unsigned width=0, height=0;` | 图像宽高，目前只在调试/扩展时用。 |
| 19 | `bool valid() const { return !matrix.empty(); }` | “标定是否有效”：内参矩阵非空就算有效；`const` 表示不修改对象。 |
| 20 | `};` | 结构体结束，**分号不能省**。 |
| 22-27 | `struct SensorData { ... };` | 第二讲每帧输出的数据包。 |
| 23 | `cv::Mat image;` | BGR 图像，`CV_8UC3`，独立拥有像素内存（第二讲会 `clone`/`cvtColor`）。 |
| 24 | `TimePoint timestamp{};` | 图像时刻的 `steady_clock` 时间；`{}` 表示默认初始化。 |
| 25 | `Eigen::Quaterniond imu_q = Eigen::Quaterniond::Identity();` | 云台姿态四元数，默认单位四元数（不旋转）。 |
| 26 | `double bullet_speed = 0;` | 弹丸初速，m/s；第五讲用。 |
| 30-35 | `struct Armor { ... };` | 第三讲输出的一块装甲板观测。 |
| 31 | `std::array<cv::Point2f, 4> corners{};` | 固定 4 个二维点，顺序**左上、右上、右下、左下**，单位像素。 |
| 32 | `bool large_armor = false;` | 大/小装甲标记；当前传统视觉用宽高比猜测，第四讲**不用它**选尺寸。 |
| 33 | `int class_id = -1;` | 数字识别类别；传统视觉不做识别，固定 -1。 |
| 34 | `double confidence = 0;` | 置信度；传统视觉固定 1.0。 |
| 38-41 | `struct Target { ... };` | 第四讲输出：当前时刻单目标状态。 |
| 39 | `Eigen::Vector3d position = Eigen::Vector3d::Zero();` | 目标位置，m，世界系（x 前、y 左、z 上），相对云台原点。 |
| 40 | `Eigen::Vector3d velocity = Eigen::Vector3d::Zero();` | 目标速度，m/s，同一坐标系。 |
| 44-49 | `struct Command { ... };` | 第五讲输出、第二讲 IO 输入。 |
| 45 | `bool control = false;` | 是否请求云台跟随。 |
| 46 | `bool shoot = false;` | 是否请求开火；最终还受 IO 层 `allow_fire` 门控。 |
| 47 | `double yaw = 0;` | 绝对偏航角，rad。 |
| 48 | `double pitch = 0;` | 绝对俯仰角，rad。 |

#### 为什么这样设计

- **每个结构只放一个边界的数据**：`SensorData` 是 IO 的输出，`Armor` 是检测的输出，
  `Target` 是跟踪的输出，`Command` 是控制的输出。讲与讲之间只通过这些结构耦合。
- **单位和坐标系写在注释里**：`position/velocity` 是世界系米/米每秒；
  `corners` 是像素；`yaw/pitch` 是弧度。读代码先看单位，能避免一半的 bug。
- **默认值**：`= Eigen::Vector3d::Zero()`、`= false`、`= -1` 保证默认构造时不会读到垃圾值。
- **为什么 `valid()` 只检查 `matrix`**：内参是 PnP 的硬依赖；没有内参，后面全错。

#### 检查点

- 能说出 `Armor::corners` 的四个下标分别对应哪个角；
- 能说出 `Target::position` 在哪个坐标系、单位是什么；
- 能解释 `TimePoint` 为什么不能和 `double` 直接相加。

## 9.2 文件：`include/lessons.hpp`

**这一文件的作用**：第一讲：四讲函数的声明

**完整代码（带源文件行号）**：

```cpp
   1 | #pragma once
   2 | #include "types.hpp"
   3 | #include "tracking_state.hpp"
   4 | #include <optional>
   5 | #include <vector>
   6 | 
   7 | namespace training {
   8 | std::vector<Armor> lesson03_detection(const cv::Mat& image);
   9 | std::optional<Target> lesson04_tracking(const std::vector<Armor>& armors,
  10 |     TimePoint timestamp, const Eigen::Quaterniond& imu_q, const CameraCalibration& calibration, TrackingState& state);
  11 | Command lesson05_aiming(const Target& target, TimePoint timestamp, double bullet_speed);
  12 | }  // namespace training
```

### 9.2 逐句讲解：`include/lessons.hpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `lessons` | — | 各讲 |
| `lesson03_detection` | lesson + detection | 第三讲：检测 |
| `lesson04_tracking` | lesson + tracking | 第四讲：跟踪 |
| `lesson05_aiming` | lesson + aiming | 第五讲：瞄准 |
| `std::vector` | vector | 向量/可变长数组 |
| `std::optional` | optional | 可选的（可能有值） |

#### 逐句讲解

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `#pragma once` | 头文件保护。 |
| 2-4 | `#include "types.hpp"` 等 | 引入数据合同、`TrackingState`、`optional`、`vector`。 |
| 6 | `namespace training {` | 所有课程代码放在 `training` 命名空间，避免和 ROS/OpenCV 重名。 |
| 8 | `std::vector<Armor> lesson03_detection(const cv::Mat& image);` | 第三讲声明：输入只读图像引用，返回装甲板列表。 |
| 9-10 | `std::optional<Target> lesson04_tracking(...);` | 第四讲声明：返回“可能有 Target”；参数依次是装甲板、时间戳、姿态、标定、跨帧状态。 |
| 11 | `Command lesson05_aiming(const Target& target, TimePoint timestamp, double bullet_speed);` | 第五讲声明：输入目标和弹速，返回控制命令。 |

#### 为什么这样设计

- **声明和实现分开**：`lessons.hpp` 只写函数签名，主循环 include 它就能调用；
  实现放在 `lessons/*.cpp`，改实现不用改主循环。
- **`const&` 传大对象**：`std::vector<Armor>` 和 `CameraCalibration` 都很大，
  用只读引用避免复制。
- **`std::optional<Target>`**：第四讲可能失败（无检测、PnP 失败、跟踪未建立），
  用 `nullopt` 表达“没有目标”，而不是返回一个全 0 的 Target。
- **参数顺序**：先输入（armors/timestamp/imu_q/calibration），最后是“要原地更新”的
  `TrackingState&`；这是 C++ 里常见的“输入在前、输出在后”风格。

#### 检查点

- 能说出 `lesson04_tracking` 每个参数的类型和含义；
- 能解释为什么 `TrackingState&` 不是 `const&`（因为函数要改它）。

## 9.3 文件：`io/config.hpp`

**这一文件的作用**：第一讲：配置结构

**完整代码（带源文件行号）**：

```cpp
   1 | #pragma once
   2 | #include "types.hpp"
   3 | #include <array>
   4 | #include <string>
   5 | namespace training {
   6 | struct Config {
   7 |   bool display = true;
   8 |   bool allow_fire = false;
   9 |   std::array<double, 9> camera_matrix{
  10 |       1303.6753236814714, 0, 720, 0, 1303.6753236814714, 540, 0, 0, 1};
  11 |   std::array<double, 5> distort_coeffs{0, 0, 0, 0, 0};
  12 |   std::array<double, 9> camera_to_gimbal{
  13 |       0, 0.4226182617, 0.9063077870, -1, 0, 0,
  14 |       0, -0.9063077870, 0.4226182617};
  15 |   std::array<double, 3> camera_to_gimbal_translation{0, 0, 0};
  16 | };
  17 | Config load_config(const std::string& path);
  18 | CameraCalibration load_calibration(const Config& config);
  19 | }
```

### 9.3 逐句讲解：`io/config.hpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `Config` | — | 配置 |
| `display` | — | 显示 |
| `allow_fire` | allow + fire | 允许开火 |
| `camera_matrix` | camera + matrix | 相机内参矩阵 |
| `distort_coeffs` | distort + coefficients | 畸变系数 |
| `camera_to_gimbal` | camera + to + gimbal | 相机到云台旋转 |
| `camera_to_gimbal_translation` | — | 相机到云台平移 |
| `load_config` | load + config | 加载配置 |
| `load_calibration` | load + calibration | 加载标定 |

#### 逐句讲解

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `#pragma once` | 头文件保护。 |
| 2-4 | includes | `types.hpp` 提供 `CameraCalibration`；`<array>` 提供固定数组；`<string>` 提供 `std::string`。 |
| 5 | `namespace training {` | 命名空间。 |
| 6-14 | `struct Config { ... };` | 配置数据包；每个字段都有默认值，YAML 缺项时不会读垃圾。 |
| 7 | `bool display = true;` | 是否显示培训窗口。 |
| 8 | `bool allow_fire = false;` | 是否允许最终开火；默认关闭，安全默认。 |
| 9-10 | `std::array<double, 9> camera_matrix{...};` | 3×3 内参按**行优先**摊平成 9 个数；默认值与 YAML 一致。 |
| 11 | `std::array<double, 5> distort_coeffs{...};` | OpenCV 的 5 个畸变系数 k1,k2,p1,p2,k3。 |
| 12-13 | `std::array<double, 9> camera_to_gimbal{...};` | 3×3 旋转按行摊平。 |
| 14 | `std::array<double, 3> camera_to_gimbal_translation{...};` | 相机光心在云台系的位置。 |
| 15 | `Config load_config(const std::string& path);` | 从 YAML 路径读配置；`const std::string&` 避免复制字符串。 |
| 16 | `CameraCalibration load_calibration(const Config& config);` | 把 `Config` 转成 OpenCV/Eigen 类型；`const&` 只读。 |
| 17-18 | `}` | 命名空间结束。 |

#### 为什么配置要单独成结构

- **不在循环里读 YAML**：每帧读文件会慢且可能失败；启动时读一次。
- **默认值 + 校验**：YAML 缺项或 NaN 时，`load_config` 抛异常，程序不会带着坏参数跑。
- **配置和标定分开**：`Config` 是“文件里的原始数字”，`CameraCalibration` 是
  “算法直接能用的 `cv::Mat`/`Eigen` 类型”。转换只做一次。

#### 检查点

- 能说出 `camera_matrix` 的 9 个数按什么顺序排列；
- 能解释 `allow_fire = false` 的意义（安全默认关闭）。

## 9.4 文件：`io/config.cpp`

**这一文件的作用**：第一讲：读取 YAML、构造标定

**完整代码（带源文件行号）**：

```cpp
   1 | #include "config.hpp"
   2 | #include <yaml-cpp/yaml.h>
   3 | #include <algorithm>
   4 | #include <cmath>
   5 | #include <stdexcept>
   6 | namespace training {
   7 | namespace {
   8 | template <std::size_t N>
   9 | void read_array(const YAML::Node& root, const char* name,
  10 |                 std::array<double, N>& output) {
  11 |   const auto node = root[name];
  12 |   if (!node || !node.IsSequence() || node.size() != N)
  13 |     throw std::runtime_error(std::string("配置项 ") + name + " 必须包含 " +
  14 |                              std::to_string(N) + " 个数");
  15 |   for (std::size_t i = 0; i < N; ++i) output[i] = node[i].as<double>();
  16 |   if (!std::all_of(output.begin(), output.end(),
  17 |                    [](double value) { return std::isfinite(value); }))
  18 |     throw std::runtime_error(std::string("配置项 ") + name + " 含非有限数值");
  19 | }
  20 | }
  21 | 
  22 | Config load_config(const std::string& path) {
  23 |   const auto y = YAML::LoadFile(path);
  24 |   Config c;
  25 |   if (y["display"]) c.display = y["display"].as<bool>();
  26 |   if (y["allow_fire"]) c.allow_fire = y["allow_fire"].as<bool>();
  27 |   read_array(y, "camera_matrix", c.camera_matrix);
  28 |   read_array(y, "distort_coeffs", c.distort_coeffs);
  29 |   read_array(y, "R_camera2gimbal", c.camera_to_gimbal);
  30 |   read_array(y, "t_camera2gimbal", c.camera_to_gimbal_translation);
  31 |   if (c.camera_matrix[0] <= 0 || c.camera_matrix[4] <= 0 ||
  32 |       std::abs(c.camera_matrix[8] - 1.0) > 1e-9)
  33 |     throw std::runtime_error("无效的仿真 IO 配置");
  34 |   return c;
  35 | }
  36 | }
  37 | 
  38 | namespace training {
  39 | CameraCalibration load_calibration(const Config& config) {
  40 |   CameraCalibration calibration;
  41 |   calibration.matrix = cv::Mat(config.camera_matrix).reshape(1, 3).clone();
  42 |   calibration.distortion = cv::Mat(config.distort_coeffs).reshape(1, 1).clone();
  43 |   calibration.camera_to_gimbal = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
  44 |       config.camera_to_gimbal.data());
  45 |   calibration.camera_to_gimbal_translation = Eigen::Map<const Eigen::Vector3d>(
  46 |       config.camera_to_gimbal_translation.data());
  47 |   calibration.width = 1440;
  48 |   calibration.height = 1080;
  49 |   return calibration;
  50 | }
  51 | }
```

### 9.4 逐句讲解：`io/config.cpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `read_array` | read + array | 读一个数组 |
| `root` | — | YAML 根节点 |
| `name` | — | 配置项名字 |
| `output` | — | 输出数组 |
| `node` | — | YAML 节点 |
| `IsSequence` | is + sequence | 是否是序列（数组） |
| `as<double>` | as + double | 转换成 double |
| `all_of` | all + of | 是否全部满足 |
| `isfinite` | is + finite | 是否有限（非 NaN/Inf） |
| `runtime_error` | runtime + error | 运行时错误 |
| `reshape` | re + shape | 重新解释矩阵形状 |
| `clone` | — | 深拷贝 |
| `Map` | — | 把一块内存映射成 Eigen 矩阵 |
| `RowMajor` | row + major | 行优先 |

#### 逐句讲解

| 行 | 代码 | 解释 |
|---|---|---|
| 1-6 | includes | `config.hpp`、`yaml-cpp`、`algorithm`（all_of）、`cmath`（isfinite）、`stdexcept`（runtime_error）。 |
| 8 | `namespace training {` | 命名空间。 |
| 9 | `namespace {` | 匿名命名空间：里面的函数只在本文件可见（内部链接）。 |
| 10-11 | `template <std::size_t N> void read_array(...)` | 模板函数，`N` 是数组长度，编译器根据 `std::array<double,N>` 自动推断。 |
| 12-13 | `const auto node = root[name];` | 按名字取 YAML 节点；`auto` 推断为 `YAML::Node`。 |
| 14-16 | `if (!node || !node.IsSequence() || node.size() != N) throw ...` | 节点不存在/不是数组/长度不对，直接抛异常；错误信息带配置项名字。 |
| 17-18 | `for (...) output[i] = node[i].as<double>();` | 逐个转成 double 存进数组。 |
| 19-21 | `if (!std::all_of(... isfinite ...)) throw ...` | 检查每个数都是有限值；NaN/Inf 会让后面的矩阵运算全部失效。 |
| 22 | `}` | 匿名命名空间结束。 |
| 24-27 | `Config load_config(const std::string& path)` | 读 YAML 文件，构造 `Config`。 |
| 25 | `const auto y = YAML::LoadFile(path);` | 加载整个 YAML；`auto` 是 `YAML::Node`。 |
| 26 | `Config c;` | 用默认值构造；YAML 缺项时保留默认。 |
| 27-28 | `if (y["display"]) c.display = ...;` | 可选字段：存在才覆盖。 |
| 29-32 | `read_array(...)` | 读取四个必填数组；长度/数值不合法会抛异常。 |
| 33-36 | `if (c.camera_matrix[0] <= 0 || ... ) throw ...` | 内参基本校验：fx/fy 必须正，矩阵最后一格必须是 1。 |
| 37 | `return c;` | 返回配置。 |
| 40-50 | `CameraCalibration load_calibration(const Config& config)` | 把原始数组转成算法类型。 |
| 41 | `CameraCalibration calibration;` | 默认构造。 |
| 42 | `calibration.matrix = cv::Mat(config.camera_matrix).reshape(1, 3).clone();` | `std::array` → 1 通道 3 行矩阵；`clone` 让 Mat 拥有自己的内存。 |
| 43 | `calibration.distortion = cv::Mat(config.distort_coeffs).reshape(1, 1).clone();` | 1×5 畸变系数。 |
| 44-45 | `Eigen::Map<const Eigen::Matrix<double,3,3,RowMajor>>(...)` | 不复制，把 9 个数解释成 3×3 行优先矩阵。 |
| 46-47 | `Eigen::Map<const Eigen::Vector3d>(...)` | 把 3 个数解释成 3 维向量。 |
| 48-49 | `calibration.width = 1440; height = 1080;` | 当前仿真固定分辨率；如果以后换相机要改。 |
| 50 | `return calibration;` | 返回标定。 |

#### 为什么这么写

- **模板 `read_array`**：四个数组长度不同（9/5/9/3），写模板避免复制四遍读取逻辑。
- **`throw` 而不是返回空**：配置错误是启动阶段的硬错误，继续跑只会得到莫名其妙的数字。
- **`Eigen::Map` 不复制**：`Config` 在 `main` 里活到程序结束，映射是安全的；
  如果 `Config` 是临时对象，不能用 Map，必须复制。
- **`RowMajor`**：YAML 是逐行写的，Eigen 默认列优先；不写 `RowMajor` 会转置。

#### 常见错误

- 把 `std::array` 直接赋给 `cv::Mat`：类型不兼容，要 `cv::Mat(array).reshape(...)`；
- 忘记 `clone()`：Mat 借用数组内存，配置销毁后悬空；
- 忘记 `RowMajor`：矩阵被转置，PnP 结果完全错。

#### 检查点

- 能解释 `template <std::size_t N>` 里的 `N` 从哪来；
- 能解释 `Eigen::Map<const ..., RowMajor>` 的每个部分；
- 能说出为什么配置错误要抛异常而不是返回默认值。

## 9.5 文件：`io/io_context.hpp`

**这一文件的作用**：第二讲：IO 状态和四个操作

**完整代码（带源文件行号）**：

```cpp
   1 | #pragma once
   2 | #include "config.hpp"
   3 | #include "types.hpp"
   4 | #include <optional>
   5 | #include <rclcpp/rclcpp.hpp>
   6 | #include <sensor_msgs/msg/image.hpp>
   7 | #include <hnurm_interfaces/msg/vision_recv_data.hpp>
   8 | #include <hnurm_interfaces/msg/vision_send_data.hpp>
   9 | 
  10 | namespace training::io {
  11 | struct IoContext {
  12 |   Config config;
  13 | 
  14 |   rclcpp::Node::SharedPtr node;
  15 |   rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  16 |   rclcpp::Subscription<hnurm_interfaces::msg::VisionRecvData>::SharedPtr vision_sub;
  17 |   rclcpp::Publisher<hnurm_interfaces::msg::VisionSendData>::SharedPtr vision_pub;
  18 | 
  19 |   std::optional<sensor_msgs::msg::Image> latest_image;
  20 |   std::optional<hnurm_interfaces::msg::VisionRecvData> latest_vision;
  21 | 
  22 |   void open();
  23 |   std::optional<SensorData> read();
  24 |   void write(const Command& command);
  25 |   void close();
  26 | };
  27 | }  // namespace training::io
```

### 9.5 逐句讲解：`io/io_context.hpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `IoContext` | I/O + context | 输入输出上下文 |
| `node` | — | ROS2 节点 |
| `image_sub` | image + subscription | 图像订阅者 |
| `vision_sub` | vision + subscription | 视觉反馈订阅者 |
| `vision_pub` | vision + publisher | 视觉命令发布者 |
| `latest_image` | latest + image | 最新一帧图像 |
| `latest_vision` | latest + vision | 最新一条视觉反馈 |
| `open` | — | 打开/初始化 |
| `read` | — | 读取一帧 |
| `write` | — | 写出命令 |
| `close` | — | 关闭 |
| `SharedPtr` | shared + pointer | 共享指针 |

#### 逐句讲解

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `#pragma once` | 头文件保护。 |
| 2-3 | `#include "config.hpp"`、`"types.hpp"` | 配置和数据类型。 |
| 4 | `#include <optional>` | `std::optional`。 |
| 5-8 | ROS2 头文件 | `rclcpp`、图像消息、`VisionRecvData`、`VisionSendData`。 |
| 10 | `namespace training::io {` | C++17 嵌套命名空间，等价于 `namespace training { namespace io {`。 |
| 11-30 | `struct IoContext { ... };` | IO 上下文。 |
| 12 | `Config config;` | 配置副本。 |
| 14 | `rclcpp::Node::SharedPtr node;` | ROS2 节点；`SharedPtr` 是引用计数智能指针，离开作用域自动释放。 |
| 15 | `rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;` | 图像订阅者。 |
| 16 | `rclcpp::Subscription<hnurm_interfaces::msg::VisionRecvData>::SharedPtr vision_sub;` | 云台反馈订阅者。 |
| 17 | `rclcpp::Publisher<hnurm_interfaces::msg::VisionSendData>::SharedPtr vision_pub;` | 命令发布者。 |
| 19-20 | `std::optional<...> latest_image/latest_vision;` | 回调只保存最新消息；`optional` 表示“可能还没收到”。 |
| 22-25 | `void open(); ...` | 四个操作：初始化、读、写、关。 |
| 26-27 | `}` | 结构体/命名空间结束。 |

#### 为什么用 `optional` 保存最新消息

- ROS 回调随时可能来；主循环 `read()` 只看“当前有没有”；
- `std::optional` 的 `reset()` 可以明确表示“这一帧已经被取走”；
- 如果直接用消息对象，无法区分“没收到”和“收到但内容为空”。

#### 为什么订阅/发布者用 `SharedPtr`

ROS2 的 `create_subscription` / `create_publisher` 返回共享指针；
保存它们是为了让订阅/发布在 `IoContext` 生命周期内一直有效。
`close()` 里 `reset()` 会释放它们。

#### 检查点

- 能说出四个函数各自的责任；
- 能解释 `latest_image.reset()` 在 `read()` 里的作用；
- 能解释 `SharedPtr` 和裸指针的区别（自动释放、引用计数）。

## 9.6 文件：`lessons/lesson02_io.cpp`

**这一文件的作用**：第二讲：ROS2 收发实现

**完整代码（带源文件行号）**：

```cpp
   1 | #include "io_context.hpp"
   2 | 
   3 | #include <chrono>
   4 | #include <cmath>
   5 | #include <thread>
   6 | 
   7 | #include <opencv2/imgproc.hpp>
   8 | 
   9 | namespace training::io {
  10 | namespace {
  11 | constexpr double kDegToRad = kPi / 180.0;
  12 | constexpr double kRadToDeg = 180.0 / kPi;
  13 | }  // namespace
  14 | 
  15 | void IoContext::open() {
  16 |   if (!rclcpp::ok()) {
  17 |     rclcpp::init(0, nullptr);
  18 |   }
  19 | 
  20 |   node = rclcpp::Node::make_shared("training_io");
  21 | 
  22 |   const auto sensor_qos = rclcpp::SensorDataQoS();
  23 |   vision_pub = node->create_publisher<hnurm_interfaces::msg::VisionSendData>(
  24 |       "/vision_send_data", sensor_qos);
  25 | 
  26 |   // 回调只保存最新一帧，真正的处理放在 read() 里，避免占用 ROS 线程。
  27 |   image_sub = node->create_subscription<sensor_msgs::msg::Image>(
  28 |       "/image_raw", sensor_qos,
  29 |       [this](sensor_msgs::msg::Image::SharedPtr msg) { latest_image = *msg; });
  30 | 
  31 |   vision_sub = node->create_subscription<hnurm_interfaces::msg::VisionRecvData>(
  32 |       "/vision_receive_data", sensor_qos,
  33 |       [this](hnurm_interfaces::msg::VisionRecvData::SharedPtr msg) {
  34 |         latest_vision = *msg;
  35 |       });
  36 | }
  37 | 
  38 | std::optional<SensorData> IoContext::read() {
  39 |   rclcpp::spin_some(node);
  40 | 
  41 |   if (!latest_image || !latest_vision) {
  42 |     // 没有新数据时让出 CPU，否则主循环会空转占满一个核。
  43 |     std::this_thread::sleep_for(std::chrono::milliseconds(2));
  44 |     return std::nullopt;
  45 |   }
  46 | 
  47 |   SensorData data;
  48 | 
  49 |   // ROS 消息里的时间戳是系统时钟；用“消息年龄”把 steady_clock 对齐到图像时刻，
  50 |   // 这样后续跟踪/弹道计算才能和 Clock::now() 比较。
  51 |   auto& image_msg = *latest_image;
  52 |   const rclcpp::Time image_ros_time(image_msg.header.stamp);
  53 |   const rclcpp::Time now_ros_time = node->now();
  54 |   const auto age = std::chrono::nanoseconds(
  55 |       (now_ros_time - image_ros_time).nanoseconds());
  56 |   data.timestamp = Clock::now() - age;
  57 | 
  58 |   data.bullet_speed = latest_vision->bullet_speed.data;
  59 | 
  60 |   // 仿真器发布 rgb8；step 是每一行的字节数，用它构造可以兼容行末填充。
  61 |   const cv::Mat rgb(image_msg.height, image_msg.width, CV_8UC3,
  62 |                     image_msg.data.data(), image_msg.step);
  63 |   if (image_msg.encoding == "bgr8") {
  64 |     data.image = rgb.clone();
  65 |   } else {
  66 |     cv::cvtColor(rgb, data.image, cv::COLOR_RGB2BGR);
  67 |   }
  68 | 
  69 |   // 仿真接口的 roll/pitch/yaw 是 YXZ 欧拉角：yaw 绕 Y、pitch 绕 X、roll 绕 Z。
  70 |   // 接口中的 pitch 方向与 Eigen 的右手旋转相反，所以这里取负号。
  71 |   const double yaw = latest_vision->yaw * kDegToRad;
  72 |   const double pitch = -latest_vision->pitch * kDegToRad;
  73 |   const double roll = latest_vision->roll * kDegToRad;
  74 |   const Eigen::AngleAxisd yaw_rotation(yaw, Eigen::Vector3d::UnitY());
  75 |   const Eigen::AngleAxisd pitch_rotation(pitch, Eigen::Vector3d::UnitX());
  76 |   const Eigen::AngleAxisd roll_rotation(roll, Eigen::Vector3d::UnitZ());
  77 |   data.imu_q =
  78 |       Eigen::Quaterniond(yaw_rotation * pitch_rotation * roll_rotation);
  79 |   data.imu_q.normalize();
  80 | 
  81 |   // 一帧只处理一次；下一帧到来前 read() 返回 nullopt。
  82 |   latest_image.reset();
  83 |   return data;
  84 | }
  85 | 
  86 | void IoContext::write(const Command& command) {
  87 |   hnurm_interfaces::msg::VisionSendData msg;
  88 |   msg.header.stamp = node->now();
  89 |   msg.header.frame_id = "gimbal_link";
  90 |   msg.target_distance = 0.0;
  91 |   msg.yaw = 0.0f;
  92 |   msg.pitch = 0.0f;
  93 | 
  94 |   const bool valid_command =
  95 |       std::isfinite(command.yaw) && std::isfinite(command.pitch);
  96 |   const bool auto_aim =
  97 |       latest_vision.has_value() && latest_vision->work_mode.data == 0;
  98 |   const bool should_control = auto_aim && valid_command && command.control;
  99 | 
 100 |   if (!should_control) {
 101 |     msg.target_state.data = 0;  // LOST_TARGET
 102 |   } else if (command.shoot && config.allow_fire) {
 103 |     msg.target_state.data = 2;  // FIRE
 104 |   } else {
 105 |     msg.target_state.data = 1;  // CONVERGING
 106 |   }
 107 | 
 108 |   if (should_control) {
 109 |     // 角度接口使用度；yaw 先归一化到 [-π, π]，避免 180° 附近来回跳变。
 110 |     msg.yaw = static_cast<float>(
 111 |         std::remainder(command.yaw, 2.0 * kPi) * kRadToDeg);
 112 |     msg.pitch = static_cast<float>(-command.pitch * kRadToDeg);
 113 |   }
 114 | 
 115 |   vision_pub->publish(msg);
 116 | }
 117 | 
 118 | void IoContext::close() {
 119 |   if (vision_pub && node) {
 120 |     hnurm_interfaces::msg::VisionSendData msg;
 121 |     msg.header.stamp = node->now();
 122 |     msg.header.frame_id = "gimbal_link";
 123 |     msg.target_state.data = 0;  // LOST_TARGET
 124 |     msg.target_distance = 0.0;
 125 |     vision_pub->publish(msg);
 126 |   }
 127 | 
 128 |   image_sub.reset();
 129 |   vision_sub.reset();
 130 |   vision_pub.reset();
 131 |   node.reset();
 132 | 
 133 |   if (rclcpp::ok()) {
 134 |     rclcpp::shutdown();
 135 |   }
 136 | }
 137 | 
 138 | }  // namespace training::io
```

### 9.6 逐句讲解：`lessons/lesson02_io.cpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `kDegToRad` | k + deg + to + rad | 度转弧度常量 |
| `kRadToDeg` | k + rad + to + deg | 弧度转度常量 |
| `open` | — | 初始化通信 |
| `read` | — | 读一帧传感器数据 |
| `write` | — | 发一条命令 |
| `close` | — | 关闭通信 |
| `sensor_qos` | sensor + QoS | 传感器服务质量 |
| `latest_image` | latest + image | 最新图像 |
| `latest_vision` | latest + vision | 最新云台反馈 |
| `image_ros_time` | image + ROS + time | 图像 ROS 时间 |
| `now_ros_time` | now + ROS + time | 当前 ROS 时间 |
| `age` | — | 消息年龄 |
| `rgb` | — | RGB 图像 |
| `encoding` | — | 编码格式 |
| `yaw_rotation` | yaw + rotation | 偏航旋转 |
| `pitch_rotation` | pitch + rotation | 俯仰旋转 |
| `roll_rotation` | roll + rotation | 横滚旋转 |
| `valid_command` | valid + command | 命令是否有效 |
| `auto_aim` | auto + aim | 自动瞄准模式 |
| `should_control` | should + control | 是否应该控制 |
| `target_state` | target + state | 目标状态 |
| `remainder` | — | 归一化余数 |

#### 第 1~13 行：头文件和常量

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `#include "io_context.hpp"` | 拿到 `IoContext` 声明。 |
| 3-5 | `<chrono>`、`<cmath>`、`<thread>` | 时间、数学、sleep。 |
| 7 | `<opencv2/imgproc.hpp>` | `cv::cvtColor`。 |
| 9 | `namespace training::io {` | 命名空间。 |
| 10 | `namespace {` | 匿名命名空间，常量只在本文件可见。 |
| 11 | `constexpr double kDegToRad = kPi / 180.0;` | 度 → 弧度。 |
| 12 | `constexpr double kRadToDeg = 180.0 / kPi;` | 弧度 → 度。 |

#### 第 15~36 行：`open()` 建立通信

| 行 | 代码 | 解释 |
|---|---|---|
| 15 | `void IoContext::open() {` | 定义 `IoContext` 的成员函数；`::` 表示“属于”。 |
| 16-18 | `if (!rclcpp::ok()) rclcpp::init(0, nullptr);` | 如果 ROS2 还没初始化，就初始化；`nullptr` 表示不传命令行参数。 |
| 20 | `node = rclcpp::Node::make_shared("training_io");` | 创建名为 `training_io` 的节点。 |
| 22 | `const auto sensor_qos = rclcpp::SensorDataQoS();` | 传感器 QoS：尽力而为，适合高频图像。 |
| 23-24 | `create_publisher<VisionSendData>("/vision_send_data", sensor_qos);` | 创建命令发布者。 |
| 26-29 | `create_subscription<Image>("/image_raw", sensor_qos, lambda);` | 订阅图像；回调把消息复制到 `latest_image`。 |
| 31-35 | `create_subscription<VisionRecvData>("/vision_receive_data", ...);` | 订阅云台反馈，复制到 `latest_vision`。 |

**语法点：lambda 捕获 `this`**

```cpp
[this](sensor_msgs::msg::Image::SharedPtr msg) { latest_image = *msg; }
```

- `[this]`：回调里能访问当前 `IoContext` 的成员；
- `SharedPtr msg`：ROS 消息的共享指针；
- `*msg`：取对象，复制给 `optional`。

**为什么回调只缓存**：回调运行在 ROS 执行器里；在里面做检测会阻塞收包。
`read()` 在主循环里做真正处理。

#### 第 38~84 行：`read()` 取一帧

| 行 | 代码 | 解释 |
|---|---|---|
| 38 | `std::optional<SensorData> IoContext::read() {` | 返回“可能有”的传感器数据。 |
| 39 | `rclcpp::spin_some(node);` | 处理一下待处理消息；不调用回调不会执行。 |
| 41-45 | `if (!latest_image || !latest_vision) { sleep 2ms; return nullopt; }` | 没有图像或没有云台反馈，就等 2 ms 再返回空；避免空转占满 CPU。 |
| 47 | `SensorData data;` | 准备输出。 |
| 51 | `auto& image_msg = *latest_image;` | 取图像消息的引用；`auto&` 不复制。 |
| 52-53 | `rclcpp::Time image_ros_time(image_msg.header.stamp);` | 把消息头里的时间戳转成 ROS 时间。 |
| 54-55 | `const auto age = nanoseconds((now_ros_time - image_ros_time).nanoseconds());` | 计算“这张图从采集到现在过了多久”。 |
| 56 | `data.timestamp = Clock::now() - age;` | 用 `steady_clock::now()` 减年龄，得到图像时刻的 `steady_clock` 时间。 |
| 58 | `data.bullet_speed = latest_vision->bullet_speed.data;` | 取弹速。 |
| 61-62 | `const cv::Mat rgb(rows, cols, CV_8UC3, data, step);` | 用 ROS 消息内存构造 Mat，**不拥有**内存。 |
| 63-67 | `if encoding == "bgr8" clone else cvtColor RGB2BGR` | 生成自己的图像内存；ROS 回调返回后原消息会释放。 |
| 71-73 | `yaw/pitch/roll` 转弧度 | 接口是度，Eigen 用弧度；pitch 取负号。 |
| 74-76 | `AngleAxisd` 构造三个轴角旋转 | yaw 绕 Y、pitch 绕 X、roll 绕 Z。 |
| 77-79 | `Quaterniond(yaw * pitch * roll); normalize();` | 复合旋转并归一化。 |
| 82 | `latest_image.reset();` | 这一帧已处理，置空；下一帧到来前 `read()` 返回空。 |
| 83 | `return data;` | 返回这一帧。 |

**为什么时间戳要绕一圈**：ROS 时间戳是系统时钟；跟踪用 `steady_clock`。
直接混用会在系统时间调整时跳变。用“消息年龄”对齐是最稳的做法。

**为什么图像要 `clone`/`cvtColor`**：`cv::Mat` 只是包装 ROS 消息的缓冲区；
回调返回后缓冲区可能被释放，必须复制。

**为什么 pitch 取负号**：接口约定与 Eigen 右手旋转方向相反；仿真器发布时也取负。
两边约定一致，才能在第四讲得到正确姿态。

#### 第 86~116 行：`write()` 发命令

| 行 | 代码 | 解释 |
|---|---|---|
| 87-89 | 构造 `VisionSendData`，填时间戳和 frame_id | `gimbal_link` 是云台坐标系。 |
| 90-92 | `target_distance/yaw/pitch` 先置 0 | 默认不控制。 |
| 94-95 | `valid_command = isfinite(yaw) && isfinite(pitch)` | 角度必须是有限值，NaN/Inf 不能发。 |
| 96-97 | `auto_aim = latest_vision.has_value() && work_mode == 0` | 云台反馈存在且处于自动瞄准模式。 |
| 98 | `should_control = auto_aim && valid_command && command.control` | 三者都满足才控制。 |
| 100-106 | `target_state = 0/1/2` | 0 丢失、1 收敛、2 开火；开火还要 `allow_fire`。 |
| 108-113 | 角度转度并归一化 | `std::remainder` 把 yaw 归一到 `[-π,π]`；pitch 再取负号。 |
| 115 | `vision_pub->publish(msg);` | 发布。 |

**门控链为什么顺序重要**：先判断模式，再判断角度有效，最后看算法是否请求控制。
任何一步失败都发 `LOST_TARGET`，保证安全。

#### 第 118~136 行：`close()`

| 行 | 代码 | 解释 |
|---|---|---|
| 119-126 | 发一条 `LOST_TARGET` | 退出前告诉外部“我不再控制”。 |
| 128-131 | `reset()` 订阅/发布/节点 | 释放 ROS 资源。 |
| 133-135 | `if (rclcpp::ok()) rclcpp::shutdown();` | 关闭 ROS 上下文。 |

**顺序不能反**：节点关了就没法发消息。

#### 常见错误

- 忘记 `spin_some`：回调永远不执行，`read()` 一直空；
- 忘记 `clone`：图像花屏/崩溃；
- 时间戳混用：跟踪 `dt` 变成负数或巨大；
- 忘记 `latest_image.reset()`：同一帧反复处理；
- pitch 不取负号：第四讲姿态反向。

#### 检查点

- 能画出 `read()` 的七步；
- 能解释 `rclcpp::Time` 和 `Clock::now()` 的区别；
- 能解释 `should_control` 的三个条件；
- 能解释 `std::remainder` 为什么适合角度归一化。

## 9.7 文件：`lessons/lesson03_detection.cpp`

**这一文件的作用**：第三讲：装甲板检测完整实现

**完整代码（带源文件行号）**：

```cpp
   1 | #include "lessons.hpp"
   2 | 
   3 | #include <algorithm>
   4 | #include <array>
   5 | #include <cmath>
   6 | 
   7 | #include <opencv2/imgproc.hpp>
   8 | 
   9 | namespace training {
  10 | namespace {
  11 | 
  12 | // 一条点亮的灯条。rect 用于配对评分；rotated/quad 用于输出真实角点。
  13 | struct LightBar {
  14 |   cv::Rect rect;
  15 |   cv::RotatedRect rotated;
  16 |   std::array<cv::Point2f, 4> quad{};
  17 |   double angle = 0.0;     // 长边方向，范围 [0, 180)
  18 |   double brightness = 0;  // 灯条区域平均灰度，用于配对时的一致性检查
  19 | };
  20 | 
  21 | double long_edge_angle(const cv::RotatedRect& rotated) {
  22 |   double angle = rotated.angle;
  23 |   // OpenCV 的 angle 描述 size.width 那条边的方向；长边是另一条边时加 90°。
  24 |   if (rotated.size.width < rotated.size.height) {
  25 |     angle += 90.0;
  26 |   }
  27 |   return std::fmod(angle + 180.0, 180.0);
  28 | }
  29 | 
  30 | // 取灯条朝外（远离另一条灯条）的那条长边的两个端点。
  31 | //
  32 | // minAreaRect::points() 给出的四个点是环序，所以 (0,1)(2,3) 与 (1,2)(3,0)
  33 | // 分别是两组对边。先比较两组边长之和，长的那组是灯条的两条长边；再比较
  34 | // 两条长边的中点，离另一条灯条中心更远的一条就是外侧长边。
  35 | //
  36 | // 不能像旧版那样把四个角直接按 axis 投影取最小/最大两个：装甲板偏航时
  37 | // 灯条在图像里被压扁，短边的两个角点可能恰好落在投影两端，取回来的是
  38 | // 一条只有几像素的短边，四边形画出来会退化成三角形。
  39 | std::array<cv::Point2f, 2> outer_long_edge(const LightBar& bar,
  40 |                                            const cv::Point2f& partner_center) {
  41 |   const auto& q = bar.quad;
  42 |   const double pair_a = cv::norm(q[0] - q[1]) + cv::norm(q[2] - q[3]);
  43 |   const double pair_b = cv::norm(q[1] - q[2]) + cv::norm(q[3] - q[0]);
  44 | 
  45 |   std::array<cv::Point2f, 2> edge_a;
  46 |   std::array<cv::Point2f, 2> edge_b;
  47 |   if (pair_a >= pair_b) {
  48 |     edge_a = {q[0], q[1]};
  49 |     edge_b = {q[2], q[3]};
  50 |   } else {
  51 |     edge_a = {q[1], q[2]};
  52 |     edge_b = {q[3], q[0]};
  53 |   }
  54 | 
  55 |   const cv::Point2f mid_a = 0.5f * (edge_a[0] + edge_a[1]);
  56 |   const cv::Point2f mid_b = 0.5f * (edge_b[0] + edge_b[1]);
  57 |   return cv::norm(mid_a - partner_center) >= cv::norm(mid_b - partner_center)
  58 |              ? edge_a
  59 |              : edge_b;
  60 | }
  61 | 
  62 | // 把两条外侧长边各自按装甲板的“下”方向排成上、下两点，再拼成
  63 | // Armor 合同要求的顺序：左上、右上、右下、左下。
  64 | std::array<cv::Point2f, 4> order_quad(std::array<cv::Point2f, 2> left,
  65 |                                       std::array<cv::Point2f, 2> right,
  66 |                                       const cv::Point2f& axis) {
  67 |   cv::Point2f down(-axis.y, axis.x);
  68 |   if (down.y < 0.0f) down = -down;
  69 | 
  70 |   if (left[0].dot(down) > left[1].dot(down)) {
  71 |     std::swap(left[0], left[1]);
  72 |   }
  73 |   if (right[0].dot(down) > right[1].dot(down)) {
  74 |     std::swap(right[0], right[1]);
  75 |   }
  76 | 
  77 |   return {left[0], right[0], right[1], left[1]};
  78 | }
  79 | 
  80 | // 返回 <=0 表示两条灯条不能组成装甲板；分数越大越可信。
  81 | double pair_score(const LightBar& left, const LightBar& right) {
  82 |   const double h1 = left.rect.height;
  83 |   const double h2 = right.rect.height;
  84 |   const double hmax = std::max(h1, h2);
  85 |   const double hmin = std::min(h1, h2);
  86 |   if (hmax <= 0.0) return -1.0;
  87 | 
  88 |   const double height_ratio = hmin / hmax;
  89 |   if (height_ratio < 0.6) return -1.0;
  90 | 
  91 |   // 同一块装甲的两条灯条亮度应该接近。背景里一组一明一暗的灯（比值约
  92 |   // 0.49）会被这条挡掉；远处两条灯条一起变暗时比值仍然接近 1。
  93 |   const double bmax = std::max(left.brightness, right.brightness);
  94 |   const double bmin = std::min(left.brightness, right.brightness);
  95 |   if (bmax <= 1.0 || bmin / bmax < 0.55) return -1.0;
  96 | 
  97 |   const double cy1 = left.rect.y + h1 / 2.0;
  98 |   const double cy2 = right.rect.y + h2 / 2.0;
  99 |   const double dy = std::abs(cy1 - cy2);
 100 |   if (dy > 0.45 * hmax) return -1.0;
 101 | 
 102 |   const double gap = right.rect.x - (left.rect.x + left.rect.width);
 103 |   if (gap <= 0.0) return -1.0;
 104 |   const double gap_ratio = gap / hmax;
 105 |   if (gap_ratio < 0.8 || gap_ratio > 2.8) return -1.0;
 106 | 
 107 |   double angle_diff = std::abs(left.angle - right.angle);
 108 |   if (angle_diff > 90.0) angle_diff = 180.0 - angle_diff;
 109 |   if (angle_diff > 20.0) return -1.0;
 110 | 
 111 |   return height_ratio + (1.0 - dy / hmax) +
 112 |          0.2 * (1.0 - std::abs(gap_ratio - 2.0) / 2.0) +
 113 |          0.8 * (1.0 - angle_diff / 20.0);
 114 | }
 115 | 
 116 | }  // namespace
 117 | 
 118 | // 第三讲：装甲板检测
 119 | //
 120 | // 输入：不可修改的 CV_8UC3 BGR 图像。
 121 | // 输出：Armor 列表；角点顺序为左上、右上、右下、左下，单位为像素。
 122 | // 实现：颜色门限 + 灯条 + 配对 + 旋转矩形外侧长边。
 123 | std::vector<Armor> lesson03_detection(const cv::Mat& image) {
 124 |   std::vector<Armor> armors;
 125 |   if (image.empty()) return armors;
 126 | 
 127 |   cv::Mat gray;
 128 |   cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
 129 | 
 130 |   // 阈值 150 只在 3 m 左右够用：离得远时灯条只占几个像素，抗锯齿和
 131 |   // 光照衰减会把灰度峰值压到 130~140。120 能覆盖这些暗灯条，同时
 132 |   // 靠后面的形状、面积和宽高比把背景亮块筛掉。
 133 |   cv::Mat binary;
 134 |   cv::threshold(gray, binary, 120, 255, cv::THRESH_BINARY);
 135 | 
 136 |   // 膨胀 3x3：远距离灯条只有 2~3 px 宽，轮廓容易断成几段，面积也被
 137 |   // contourArea 算得很小。先膨胀把灯条连成一条，再提取轮廓。
 138 |   cv::dilate(binary, binary,
 139 |              cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));
 140 | 
 141 |   std::vector<std::vector<cv::Point>> contours;
 142 |   cv::findContours(binary, contours, cv::RETR_EXTERNAL,
 143 |                    cv::CHAIN_APPROX_SIMPLE);
 144 | 
 145 |   // 1. 找出所有竖直细长的亮色灯条，并保存旋转矩形的四个角点。
 146 |   std::vector<LightBar> bars;
 147 |   for (const auto& contour : contours) {
 148 |     const cv::Rect box = cv::boundingRect(contour);
 149 |     const double area = cv::contourArea(contour);
 150 |     // 远距离灯条很小，面积下限从 30 降到 20、高度从 10 降到 8；
 151 |     // 宽高比仍然要求 >= 2，避免把方形亮块当成灯条。
 152 |     if (area < 20.0 || area > 5000.0) continue;
 153 |     if (box.width < 2 || box.height < 8) continue;
 154 |     if (static_cast<double>(box.height) / box.width < 2.0) continue;
 155 | 
 156 |     // 颜色门限：训练场景里目标灯条是蓝/青色（B、G 高，R 低），背景里的
 157 |     // 红色/橙色灯条（R 明显高于 B、G）不参与配对，避免它们拼成假装甲板。
 158 |     // 如果用这套代码打红方，需要把这条规则反过来或去掉。
 159 |     const cv::Scalar mean_bgr = cv::mean(image(box));
 160 |     if (mean_bgr[2] > mean_bgr[0] + 40.0 &&
 161 |         mean_bgr[2] > mean_bgr[1] + 40.0) {
 162 |       continue;
 163 |     }
 164 | 
 165 |     const cv::RotatedRect rotated = cv::minAreaRect(contour);
 166 |     std::array<cv::Point2f, 4> quad;
 167 |     rotated.points(quad.data());
 168 |     const double brightness = cv::mean(gray(box))[0];
 169 |     bars.push_back(
 170 |         LightBar{box, rotated, quad, long_edge_angle(rotated), brightness});
 171 |   }
 172 | 
 173 |   // 2. 两两尝试配对，保留所有通过几何检查的组合。
 174 |   struct Pair {
 175 |     std::size_t left;
 176 |     std::size_t right;
 177 |     double score;
 178 |   };
 179 |   std::vector<Pair> pairs;
 180 |   for (std::size_t i = 0; i < bars.size(); ++i) {
 181 |     for (std::size_t j = i + 1; j < bars.size(); ++j) {
 182 |       const bool i_is_left = bars[i].rect.x <= bars[j].rect.x;
 183 |       const std::size_t left = i_is_left ? i : j;
 184 |       const std::size_t right = i_is_left ? j : i;
 185 |       const double score = pair_score(bars[left], bars[right]);
 186 |       if (score > 0.0) pairs.push_back(Pair{left, right, score});
 187 |     }
 188 |   }
 189 | 
 190 |   // 3. 按分数从高到低贪心配对，一条灯条只能属于一块装甲板。
 191 |   std::sort(pairs.begin(), pairs.end(),
 192 |             [](const Pair& a, const Pair& b) { return a.score > b.score; });
 193 | 
 194 |   std::vector<bool> used(bars.size(), false);
 195 |   for (const auto& pair : pairs) {
 196 |     if (used[pair.left] || used[pair.right]) continue;
 197 |     used[pair.left] = true;
 198 |     used[pair.right] = true;
 199 | 
 200 |     const LightBar& left_bar = bars[pair.left];
 201 |     const LightBar& right_bar = bars[pair.right];
 202 | 
 203 |     cv::Point2f axis = right_bar.rotated.center - left_bar.rotated.center;
 204 |     const float length = std::hypot(axis.x, axis.y);
 205 |     if (length < 1e-3f) continue;
 206 |     axis *= 1.0f / length;
 207 | 
 208 |     // 每条灯条取朝外的那条长边；返回的两个端点就是装甲板这一侧的上下角。
 209 |     const auto left_outer =
 210 |         outer_long_edge(left_bar, right_bar.rotated.center);
 211 |     const auto right_outer =
 212 |         outer_long_edge(right_bar, left_bar.rotated.center);
 213 | 
 214 |     Armor armor;
 215 |     armor.corners = order_quad(left_outer, right_outer, axis);
 216 | 
 217 |     const double armor_width =
 218 |         0.5 * (cv::norm(armor.corners[0] - armor.corners[1]) +
 219 |                cv::norm(armor.corners[3] - armor.corners[2]));
 220 |     const double armor_height =
 221 |         0.5 * (cv::norm(armor.corners[0] - armor.corners[3]) +
 222 |                cv::norm(armor.corners[1] - armor.corners[2]));
 223 |     // 小装甲宽高比约 2.45，大装甲约 4；阈值降低后场景里一些方形亮块
 224 |     // （宽高比约 1.2）也能通过配对评分。低于 1.5 的“装甲板”按侧视
 225 |     // 处理：pnp 也不可靠，不如不输出。
 226 |     if (armor_height < 1e-3 || armor_width / armor_height < 1.5) continue;
 227 |     armor.large_armor =
 228 |         armor_height > 1e-3 && armor_width / armor_height > 2.5;
 229 |     armor.class_id = -1;  // 传统视觉不做数字识别。
 230 |     armor.confidence = 1.0;
 231 |     armors.push_back(armor);
 232 |   }
 233 | 
 234 |   return armors;
 235 | }
 236 | }  // namespace training
```

### 9.7 逐句讲解：`lessons/lesson03_detection.cpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `LightBar` | light + bar | 灯条 |
| `rect` | rectangle | 正矩形框 |
| `rotated` | — | 旋转矩形 |
| `quad` | — | 四边形四个角 |
| `angle` | — | 角度 |
| `brightness` | — | 亮度 |
| `long_edge_angle` | long + edge + angle | 长边角度 |
| `outer_long_edge` | outer + long + edge | 朝外的长边 |
| `partner_center` | partner + center | 配对灯条的中心 |
| `order_quad` | order + quad | 把四边形角点排序 |
| `pair_score` | pair + score | 配对评分 |
| `contours` | — | 轮廓列表 |
| `area` | — | 面积 |
| `box` | — | 包围框 |
| `bars` | — | 灯条列表 |
| `pairs` | — | 配对候选 |
| `used` | — | 是否已被使用 |
| `axis` | — | 左灯条指向右灯条的方向 |
| `armor` | — | 装甲板 |
| `armor_width/height` | — | 装甲板宽/高（像素） |

#### 第 1~19 行：头文件、命名空间、灯条结构

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `#include "lessons.hpp"` | 函数声明和数据类型。 |
| 3-5 | `<algorithm>`、`<array>`、`<cmath>` | sort/max/min、std::array、fmod/abs。 |
| 7 | `<opencv2/imgproc.hpp>` | 图像处理函数。 |
| 9-10 | `namespace training { namespace {` | 内部实现只在本文件可见。 |
| 13-19 | `struct LightBar { ... };` | 一条灯条的完整信息。 |
| 14 | `cv::Rect rect;` | 正矩形框，用于快速比较位置/宽高。 |
| 15 | `cv::RotatedRect rotated;` | 旋转矩形，用于取真实角点。 |
| 16 | `std::array<cv::Point2f, 4> quad{};` | 旋转矩形的四个角，环序。 |
| 17 | `double angle = 0.0;` | 长边方向，范围 `[0,180)`。 |
| 18 | `double brightness = 0;` | 灯条区域平均灰度，用于配对一致性。 |

**为什么同时存 `rect` 和 `rotated`**：
`rect` 的坐标/宽高做配对评分很方便；`rotated` 的四个点才是真实角点。
只用 `rect` 会在侧视时退化。

#### 第 21~28 行：`long_edge_angle`

| 行 | 代码 | 解释 |
|---|---|---|
| 21 | `double long_edge_angle(const cv::RotatedRect& rotated)` | 输入旋转矩形，返回长边角度。 |
| 22 | `double angle = rotated.angle;` | OpenCV 的 `angle` 描述 `size.width` 那条边。 |
| 24-26 | `if (width < height) angle += 90;` | 长边是另一条边时加 90°。 |
| 27 | `return std::fmod(angle + 180.0, 180.0);` | 归一化到 `[0,180)`，方便比较平行。 |

**为什么归一化到 180**：角度 0° 和 180° 是同一条直线；不归一化会误判角度差。

#### 第 30~60 行：`outer_long_edge`

| 行 | 代码 | 解释 |
|---|---|---|
| 39-40 | 函数签名 | 输入一条灯条和“另一条灯条的中心”，返回外侧长边的两个端点。 |
| 42-43 | `pair_a = norm(q0-q1)+norm(q2-q3)` | 第一组对边的长度和。 |
| 43 | `pair_b = norm(q1-q2)+norm(q3-q0)` | 第二组对边的长度和。 |
| 45-53 | `if (pair_a >= pair_b) edge_a={q0,q1}, edge_b={q2,q3}; else ...` | 长的那组是灯条的两条长边。 |
| 55-56 | `mid_a/mid_b = 两条长边中点` | 比较哪条长边更靠外。 |
| 57-59 | `return 离 partner_center 更远的 edge` | 外侧长边。 |

**为什么不能按 axis 投影取极值**：装甲板偏航时，短边的两个角点可能落在投影两端，
取回来的是短边，四边形退化成三角形。

**语法点**：
- `const auto& q = bar.quad;`：引用，不复制；
- `cv::norm(a-b)`：两点距离；
- `cond ? a : b`：三目运算符。

#### 第 62~78 行：`order_quad`

| 行 | 代码 | 解释 |
|---|---|---|
| 64-66 | 函数签名 | 输入左、右两组各两个点，以及 axis。 |
| 67 | `cv::Point2f down(-axis.y, axis.x);` | 把 axis 逆时针转 90°，得到“下”方向。 |
| 68 | `if (down.y < 0) down = -down;` | 保证 down 朝下（图像 y 向下）。 |
| 70-72 | `if (left[0].dot(down) > left[1].dot(down)) swap;` | 点积大 = 更靠下；排序成上、下。 |
| 73-75 | 右侧同理 | 右侧也排成上、下。 |
| 77 | `return {left[0], right[0], right[1], left[1]};` | 左上、右上、右下、左下。 |

**语法点**：
- `p.dot(down)`：点积；
- `std::swap(a,b)`：交换；
- `cv::Point2f(x,y)`：构造点。

#### 第 80~114 行：`pair_score`

| 行 | 代码 | 解释 |
|---|---|---|
| 82-85 | 取两条灯条高度，算 hmax/hmin | 高度接近是第一条检查。 |
| 86 | `if (hmax <= 0) return -1;` | 防止除 0。 |
| 88-89 | `height_ratio = hmin/hmax; if <0.6 return -1;` | 高度差太大，不是同一块板。 |
| 93-95 | 亮度比：`bmin/bmax <0.55` 拒绝 | 同一块装甲的灯条亮度接近；一明一暗是背景。 |
| 97-100 | `dy = |cy1-cy2|; if >0.45*hmax return -1;` | 两条灯条应大致同一水平线。 |
| 102-105 | `gap = right.x - (left.x+left.width); if gap/hmax not in 0.8~2.8 return -1;` | 间距应约等于装甲宽度。 |
| 107-109 | 角度差；>20° 拒绝 | 两条灯条应平行。 |
| 111-113 | 综合评分 | 高度、对齐、间距、平行各占权重。 |

**为什么返回 `-1` 而不是 `0`**：调用方用 `score > 0` 判断有效；
负数明确表示“不能配对”。

#### 第 116~143 行：检测入口、灰度/阈值/膨胀

| 行 | 代码 | 解释 |
|---|---|---|
| 123 | `std::vector<Armor> lesson03_detection(const cv::Mat& image)` | 输入只读图像，返回装甲板列表。 |
| 124-125 | `std::vector<Armor> armors; if (image.empty()) return armors;` | 空图像直接返回空列表。 |
| 127-128 | `cvtColor(image, gray, COLOR_BGR2GRAY)` | 转灰度。 |
| 133-134 | `threshold(gray, binary, 120, 255, THRESH_BINARY)` | 灰度 >120 变白；120 覆盖远距离暗灯条。 |
| 138-139 | `dilate(binary, binary, 3x3 ellipse)` | 3×3 膨胀，把断开的灯条连起来。 |
| 141-143 | `findContours(binary, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE)` | 找外轮廓。 |

**为什么阈值 120 而不是 150**：远距离灯条灰度峰值被压到 130~140；
150 会漏检。120 的误检靠后面的形状/面积/宽高比过滤。

**为什么膨胀**：远距离灯条只有 2~3 px 宽，轮廓容易断；膨胀后面积和形状更稳定。

#### 第 145~171 行：遍历轮廓、过滤、构造 `LightBar`

| 行 | 代码 | 解释 |
|---|---|---|
| 147 | `for (const auto& contour : contours)` | range-for 遍历轮廓。 |
| 148 | `cv::Rect box = cv::boundingRect(contour);` | 正矩形框。 |
| 149 | `double area = cv::contourArea(contour);` | 轮廓面积。 |
| 152 | `if (area < 20 || area > 5000) continue;` | 太小是噪声，太大是背景。 |
| 153 | `if (box.width < 2 || box.height < 8) continue;` | 太扁/太小不是灯条。 |
| 154 | `if (height/width < 2.0) continue;` | 灯条应细长。 |
| 159-163 | 颜色门限：红色明显高于蓝/绿就跳过 | 当前目标是蓝/青灯条；红色背景灯条不参与。 |
| 165-167 | `minAreaRect` + `points(quad.data())` | 最小外接旋转矩形和四个角。 |
| 168 | `brightness = cv::mean(gray(box))[0];` | 灯条区域平均灰度。 |
| 169-170 | `bars.push_back(LightBar{...});` | 收集灯条。 |

**语法点**：
- `image(box)` 是 ROI（感兴趣区域）；
- `cv::mean(...)` 返回 `Scalar`，`[0]` 是第一通道均值；
- `rotated.points(quad.data())` 把四个点写进 `std::array` 的底层内存。

#### 第 173~188 行：两两配对

| 行 | 代码 | 解释 |
|---|---|---|
| 174-178 | `struct Pair { left; right; score; };` | 配对候选：两条灯条下标 + 分数。 |
| 180-181 | 双重循环 `i<j` | 每两条灯条只试一次。 |
| 182-184 | 按 `rect.x` 决定左右 | 左灯条 x 更小。 |
| 185 | `score = pair_score(...)` | 评分；<=0 表示不能配对。 |
| 186 | `if (score > 0) pairs.push_back(...)` | 保留有效候选。 |

#### 第 190~198 行：按分数贪心

| 行 | 代码 | 解释 |
|---|---|---|
| 191-192 | `std::sort(pairs..., [](a,b){ return a.score > b.score; })` | 从高到低排序。 |
| 194 | `std::vector<bool> used(bars.size(), false);` | 每条灯条是否已被占用。 |
| 195-198 | 遍历；`if (used[left]||used[right]) continue;` 然后标记 | 一条灯条只能属于一块板。 |

**为什么贪心**：简单、可解释；先选最可信的配对，避免复杂优化。
在训练场景里足够稳定。

#### 第 200~232 行：生成装甲板角点

| 行 | 代码 | 解释 |
|---|---|---|
| 200-201 | 取左右灯条引用 | 方便后面使用。 |
| 203-206 | `axis = right.center - left.center;` 归一化 | 左 → 右的单位方向。 |
| 209-212 | `outer_long_edge` 取两侧外侧长边 | 每条灯条两个端点。 |
| 214-215 | `armor.corners = order_quad(left_outer, right_outer, axis);` | 排成左上、右上、右下、左下。 |
| 217-222 | 计算 `armor_width/height` | 两条对边长度平均。 |
| 226 | `if (height < 1e-3 || width/height < 1.5) continue;` | 侧视/方形亮块，PnP 不可靠，不输出。 |
| 227-228 | `large_armor = width/height > 2.5;` | 只是启发式；第四讲不用它。 |
| 229 | `class_id = -1;` | 传统视觉不做数字识别。 |
| 230 | `confidence = 1.0;` | 固定置信度。 |
| 231 | `armors.push_back(armor);` | 收集结果。 |

#### 为什么角点顺序如此重要

第四讲 PnP 要求图像点和物体点**一一对应**。如果这里顺序错了，
第四讲会把左上配到右下，解出翻转/旋转的姿态。
所以 `order_quad` 的返回值必须严格是左上、右上、右下、左下。

#### 常见错误

- 阈值太高：远距离灯条消失；
- 膨胀太大：两条灯条粘在一起；
- 面积/宽高比过滤太严：远距离漏检；
- 间距范围不对：大/小装甲混配；
- 角点顺序错：第四讲 PnP 姿态翻转；
- 用 `large_armor` 选物理尺寸：距离错误。

#### 检查点

- 能在纸上画出 `minAreaRect` 的四个点和对边分组；
- 能解释 `outer_long_edge` 为什么取“离另一条灯条更远”的长边；
- 能解释 `down` 向量和角点排序；
- 能说出五个配对检查的物理意义。

## 9.8 文件：`include/tracking_state.hpp`

**这一文件的作用**：第四讲：跨帧状态

**完整代码（带源文件行号）**：

```cpp
   1 | #pragma once
   2 | 
   3 | #include "types.hpp"
   4 | 
   5 | #include <array>
   6 | #include <chrono>
   7 | #include <deque>
   8 | 
   9 | #include <Eigen/Core>
  10 | #include <Eigen/Geometry>
  11 | #include <opencv2/core.hpp>
  12 | 
  13 | namespace training {
  14 | // 仅第四讲使用；由学员设计跨帧状态，其余讲不接收它。
  15 | //
  16 | // 状态分三块：
  17 | //   1. 卡尔曼滤波：匀速模型，状态 x = [位置(3), 速度(3)]，世界系；
  18 | //   2. 两帧初始化：第一帧只记录，第二帧用位置差算出初始速度；
  19 | //   3. 可视化：250 ms 预测框、预测误差。main.cpp 只读这些字段画图。
  20 | struct TrackingState {
  21 |   // Kalman 状态：[px, py, pz, vx, vy, vz]^T，世界系（x 前、y 左、z 上）。
  22 |   using StateVector = Eigen::Matrix<double, 6, 1>;
  23 |   using StateCovariance = Eigen::Matrix<double, 6, 6>;
  24 | 
  25 |   // --- 卡尔曼滤波 ---
  26 |   bool initialized = false;
  27 |   TimePoint last_update{};  // 上一次测量更新的图像时刻
  28 |   StateVector x = StateVector::Zero();
  29 |   StateCovariance P = StateCovariance::Identity();
  30 | 
  31 |   // --- 第一帧 -> 第二帧的初始化 ---
  32 |   bool has_previous = false;
  33 |   Eigen::Vector3d previous_position = Eigen::Vector3d::Zero();
  34 |   TimePoint previous_time{};
  35 | 
  36 |   // --- 丢失判定 ---
  37 |   bool has_last_seen = false;
  38 |   TimePoint last_seen{};
  39 | 
  40 |   // --- 250 ms 预测可视化 ---
  41 |   // 预测时间 n（秒）。默认 0.25 s = 250 ms；可以在 main/config 里改成变量。
  42 |   double prediction_horizon = 0.25;
  43 |   bool has_prediction = false;
  44 |   std::array<cv::Point2f, 4> predicted_corners{};
  45 |   bool has_prediction_error = false;
  46 |   double last_prediction_error = 0.0;  // m，预测位置与 250 ms 后测量位置的差
  47 | 
  48 |   // --- 录屏/答辩用的 PnP 自检数据 ---
  49 |   bool has_reprojection_error = false;
  50 |   double last_reprojection_error = 0.0;  // px
  51 | 
  52 |   // --- PnP 位姿可视化：原点 + 三个局部轴端点，像素 ---
  53 |   bool has_pose = false;
  54 |   std::array<cv::Point2f, 4> pose_axes{};
  55 | 
  56 |   struct PendingPrediction {
  57 |     TimePoint due{};                          // 这条预测应该在哪个时刻被检验
  58 |     Eigen::Vector3d position = Eigen::Vector3d::Zero();  // 世界系预测位置
  59 |   };
  60 |   std::deque<PendingPrediction> pending_predictions;
  61 | 
  62 |   void reset() {
  63 |     initialized = false;
  64 |     last_update = TimePoint{};
  65 |     x.setZero();
  66 |     P.setIdentity();
  67 | 
  68 |     has_previous = false;
  69 |     previous_position.setZero();
  70 |     previous_time = TimePoint{};
  71 | 
  72 |     has_last_seen = false;
  73 |     last_seen = TimePoint{};
  74 | 
  75 |     has_prediction = false;
  76 |     predicted_corners.fill(cv::Point2f(0.0f, 0.0f));
  77 |     has_prediction_error = false;
  78 |     last_prediction_error = 0.0;
  79 |     has_reprojection_error = false;
  80 |     last_reprojection_error = 0.0;
  81 |     has_pose = false;
  82 |     pose_axes.fill(cv::Point2f(0.0f, 0.0f));
  83 |     pending_predictions.clear();
  84 |   }
  85 | };
  86 | }  // namespace training
```

### 9.8 逐句讲解：`include/tracking_state.hpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `TrackingState` | tracking + state | 跟踪状态 |
| `StateVector` | state + vector | 状态向量 |
| `StateCovariance` | state + covariance | 状态协方差 |
| `initialized` | — | 滤波器是否已初始化 |
| `last_update` | last + update | 上次测量更新时刻 |
| `has_previous` | has + previous | 是否已有上一帧 |
| `previous_position` | previous + position | 上一帧位置 |
| `previous_time` | previous + time | 上一帧时间 |
| `has_last_seen` | has + last + seen | 是否曾经见过目标 |
| `last_seen` | last + seen | 最后一次见到目标的时刻 |
| `prediction_horizon` | prediction + horizon | 预测时间 n |
| `has_prediction` | has + prediction | 是否有预测框 |
| `predicted_corners` | predicted + corners | 预测框角点 |
| `has_prediction_error` | — | 是否有预测误差 |
| `last_prediction_error` | — | 最近一次预测误差 |
| `has_reprojection_error` | — | 是否有重投影误差 |
| `last_reprojection_error` | — | 最近一次重投影误差 |
| `has_pose` | has + pose | 是否有位姿 |
| `pose_axes` | pose + axes | 位姿轴端点 |
| `PendingPrediction` | pending + prediction | 待检验的预测 |
| `due` | — | 到期时刻 |
| `pending_predictions` | pending + predictions | 待检验预测队列 |
| `reset` | — | 重置 |

#### 逐句讲解

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `#pragma once` | 头文件保护。 |
| 3 | `#include "types.hpp"` | 需要 `TimePoint`、`Target` 等。 |
| 5-7 | `<array>`、`<chrono>`、`<deque>` | 固定数组、时间、双端队列。 |
| 9-11 | Eigen/OpenCV 头文件 | 向量/矩阵/四元数、`cv::Point2f`。 |
| 13-14 | 命名空间 + 注释 | 这个状态只给第四讲用。 |
| 20-23 | `using StateVector = Eigen::Matrix<double,6,1>;` | 6 维状态：位置 3 + 速度 3。 |
| 23 | `using StateCovariance = Eigen::Matrix<double,6,6>;` | 6×6 协方差。 |
| 26 | `bool initialized = false;` | 滤波器是否已启动。 |
| 27 | `TimePoint last_update{};` | 上次测量更新的时间。 |
| 28 | `StateVector x = StateVector::Zero();` | 状态向量，默认全 0。 |
| 29 | `StateCovariance P = StateCovariance::Identity();` | 协方差，默认单位矩阵。 |
| 32-34 | 第一帧记录 | `has_previous`、`previous_position`、`previous_time`。 |
| 37-38 | 丢失判定 | `has_last_seen`、`last_seen`。 |
| 42 | `double prediction_horizon = 0.25;` | 预测时间 n，默认 250 ms。 |
| 43-46 | 预测可视化 | 是否有预测、四个角、是否有误差、误差值。 |
| 49-50 | PnP 自检数据 | 重投影误差，录像/答辩用。 |
| 53-54 | 位姿可视化 | `has_pose` 和四个投影点（原点+三轴）。 |
| 56-59 | `PendingPrediction` | 每条预测的到期时刻和位置。 |
| 60 | `std::deque<PendingPrediction> pending_predictions;` | 预测队列。 |
| 62-84 | `reset()` | 把所有状态恢复到初始值。 |
| 63-66 | 清滤波器 | 未初始化、时间清零、x/P 重置。 |
| 68-70 | 清第一帧 | 没有上一帧。 |
| 72-73 | 清丢失判定 | 没见过的目标。 |
| 75-80 | 清预测/重投影 | 框和误差都失效。 |
| 81-82 | 清位姿 | 轴端点清零。 |
| 83 | `pending_predictions.clear();` | 清队列。 |

#### 为什么 `TrackingState` 要单独一个头文件

- `lessons.hpp` 需要它作为第四讲参数；
- `main.cpp` 需要读它的可视化字段；
- 它只属于第四讲，不放进 `types.hpp`，避免其他讲依赖跟踪细节。

#### 为什么用 `std::deque` 存预测

预测按时间先进先出，只需要队首/队尾操作；`deque` 的 `push_back`/`front`/`pop_front`
正好合适。`vector` 也能用，但 `deque` 语义更清楚。

#### 检查点

- 能说出 6 维状态每个分量是什么；
- 能解释 `has_previous` 和 `initialized` 的区别：
  `has_previous` 是“有一帧位置”，`initialized` 是“卡尔曼已启动”；
- 能解释 `reset()` 为什么要清预测队列和可视化字段。

## 9.9 文件：`lessons/lesson04_tracking.cpp`

**这一文件的作用**：第四讲：PnP + 卡尔曼完整实现

**完整代码（带源文件行号）**：

```cpp
   1 | #include "lessons.hpp"
   2 | 
   3 | #include <algorithm>
   4 | #include <array>
   5 | #include <chrono>
   6 | #include <cmath>
   7 | #include <cstddef>
   8 | #include <iomanip>
   9 | #include <iostream>
  10 | #include <limits>
  11 | #include <optional>
  12 | #include <vector>
  13 | 
  14 | #include <Eigen/Geometry>
  15 | #include <opencv2/calib3d.hpp>
  16 | #include <opencv2/core.hpp>
  17 | 
  18 | namespace training {
  19 | namespace {
  20 | 
  21 | // 装甲板四角在现实中的尺寸（m）。标准小装甲标称 135x55 mm；但第三讲输出的
  22 | // 四边形取的是两条灯条的外侧长边，仿真器实际几何测得约 140x60 mm。
  23 | // 用 140x60 时重投影误差约 0.05 px，且与 TF 真值的距离一致。
  24 | constexpr double kArmorWidth = 0.140;
  25 | constexpr double kArmorHeight = 0.060;
  26 | 
  27 | constexpr double kMaxDt = 0.5;               // s，超过就认为跟踪断掉
  28 | constexpr double kLostTimeout = 0.2;         // s，无观测超过它彻底重置
  29 | constexpr double kReprojectionLimit = 5.0;   // px，PnP 自检门槛
  30 | constexpr double kMaxTargetRange = 15.0;     // m，明显跑飞的结果直接丢弃
  31 | constexpr double kAssociationGate = 0.5;     // m，和预测位置差太远就认为换了目标
  32 | 
  33 | // 卡尔曼参数。Q 由“目标加速度”刻画，R 由“PnP 位置噪声”刻画。
  34 | constexpr double kProcessAccelVariance = 0.5;          // (m/s^2)^2
  35 | constexpr double kMeasurementVariance = 0.02 * 0.02;   // m^2
  36 | constexpr double kInitialPositionVariance = 0.10 * 0.10;  // m^2
  37 | constexpr double kInitialVelocityVariance = 1.0 * 1.0;    // (m/s)^2
  38 | 
  39 | constexpr bool kDebugPrint = true;
  40 | 
  41 | // 讲义的云台系（x 前、y 左、z 上） -> 仿真器模型系（+x 右、+y 上、-z 前）。
  42 | // 每一列 = 讲义的一个轴在模型系里的方向。
  43 | const Eigen::Matrix3d& gimbal_to_model() {
  44 |   static const Eigen::Matrix3d matrix = (Eigen::Matrix3d() <<
  45 |       0.0, -1.0, 0.0,
  46 |       0.0, 0.0, 1.0,
  47 |       -1.0, 0.0, 0.0).finished();
  48 |   return matrix;
  49 | }
  50 | 
  51 | // 仿真器 map 系（+x 指向靶车、+y 向上、+z 观察者右侧） -> 讲义世界系。
  52 | // 每一列 = map 的一个轴在世界系里的方向。
  53 | const Eigen::Matrix3d& map_to_world() {
  54 |   static const Eigen::Matrix3d matrix = (Eigen::Matrix3d() <<
  55 |       1.0, 0.0, 0.0,
  56 |       0.0, 0.0, -1.0,
  57 |       0.0, 1.0, 0.0).finished();
  58 |   return matrix;
  59 | }
  60 | 
  61 | const std::vector<cv::Point3f>& armor_object_points() {
  62 |   static const std::vector<cv::Point3f> points = {
  63 |       {-kArmorWidth / 2.0f, -kArmorHeight / 2.0f, 0.0f},  // 左上
  64 |       {kArmorWidth / 2.0f, -kArmorHeight / 2.0f, 0.0f},   // 右上
  65 |       {kArmorWidth / 2.0f, kArmorHeight / 2.0f, 0.0f},    // 右下
  66 |       {-kArmorWidth / 2.0f, kArmorHeight / 2.0f, 0.0f},   // 左下
  67 |   };
  68 |   return points;
  69 | }
  70 | 
  71 | double seconds_between(TimePoint newer, TimePoint older) {
  72 |   return std::chrono::duration<double>(newer - older).count();
  73 | }
  74 | 
  75 | Eigen::Vector3d to_eigen(const cv::Vec3d& value) {
  76 |   return Eigen::Vector3d(value[0], value[1], value[2]);
  77 | }
  78 | 
  79 | double polygon_area(const std::array<cv::Point2f, 4>& corners) {
  80 |   double twice_area = 0.0;
  81 |   for (std::size_t i = 0; i < corners.size(); ++i) {
  82 |     const cv::Point2f& a = corners[i];
  83 |     const cv::Point2f& b = corners[(i + 1) % corners.size()];
  84 |     twice_area += static_cast<double>(a.x) * b.y -
  85 |                   static_cast<double>(b.x) * a.y;
  86 |   }
  87 |   return std::abs(twice_area) * 0.5;
  88 | }
  89 | 
  90 | struct Observation {
  91 |   cv::Vec3d rvec{};                  // 装甲板相对相机的姿态
  92 |   cv::Vec3d tvec{};                  // 装甲板中心，相机光学系，m
  93 |   Eigen::Vector3d p_gimbal = Eigen::Vector3d::Zero();
  94 |   Eigen::Vector3d p_world = Eigen::Vector3d::Zero();
  95 |   std::array<cv::Point2f, 4> corners{};
  96 |   double reprojection_error = 0.0;   // px
  97 |   double area = 0.0;                 // px^2，用于第一帧选最大目标
  98 | };
  99 | 
 100 | // PnP + 相机 -> 云台 -> 模型 -> map -> 世界系。返回 nullopt 表示这块板不可用。
 101 | std::optional<Observation> observe_armor(const Armor& armor,
 102 |                                          const Eigen::Quaterniond& q,
 103 |                                          const CameraCalibration& calibration) {
 104 |   const std::vector<cv::Point3f>& object_points = armor_object_points();
 105 |   const std::vector<cv::Point2f> image_points(armor.corners.begin(),
 106 |                                               armor.corners.end());
 107 | 
 108 |   cv::Mat rvec;
 109 |   cv::Mat tvec;
 110 |   bool ok = cv::solvePnP(object_points, image_points, calibration.matrix,
 111 |                          calibration.distortion, rvec, tvec, false,
 112 |                          cv::SOLVEPNP_IPPE);
 113 |   if (!ok || tvec.empty() || !std::isfinite(tvec.at<double>(2)) ||
 114 |       tvec.at<double>(2) <= 0.0) {
 115 |     ok = cv::solvePnP(object_points, image_points, calibration.matrix,
 116 |                       calibration.distortion, rvec, tvec, false,
 117 |                       cv::SOLVEPNP_ITERATIVE);
 118 |   }
 119 |   if (!ok || tvec.empty()) return std::nullopt;
 120 | 
 121 |   const Eigen::Vector3d p_cam(tvec.at<double>(0), tvec.at<double>(1),
 122 |                               tvec.at<double>(2));
 123 |   if (!p_cam.allFinite()) return std::nullopt;
 124 | 
 125 |   // 重投影误差：把四个物体点投回图像，和检测角点比较。平面 PnP 必须检查它。
 126 |   std::vector<cv::Point2f> reprojected;
 127 |   cv::projectPoints(object_points, rvec, tvec, calibration.matrix,
 128 |                     calibration.distortion, reprojected);
 129 |   if (reprojected.size() != image_points.size()) return std::nullopt;
 130 |   double sum_error = 0.0;
 131 |   for (std::size_t i = 0; i < image_points.size(); ++i) {
 132 |     sum_error += cv::norm(reprojected[i] - image_points[i]);
 133 |   }
 134 |   const double reprojection_error =
 135 |       sum_error / static_cast<double>(image_points.size());
 136 |   if (!std::isfinite(reprojection_error) ||
 137 |       reprojection_error > kReprojectionLimit) {
 138 |     return std::nullopt;
 139 |   }
 140 | 
 141 |   Observation observation;
 142 |   observation.rvec = cv::Vec3d(rvec.at<double>(0), rvec.at<double>(1),
 143 |                                rvec.at<double>(2));
 144 |   observation.tvec = cv::Vec3d(p_cam.x(), p_cam.y(), p_cam.z());
 145 |   observation.corners = armor.corners;
 146 |   observation.reprojection_error = reprojection_error;
 147 |   observation.area = polygon_area(armor.corners);
 148 | 
 149 |   // p_gimbal = R_camera2gimbal * p_cam + t_camera2gimbal
 150 |   observation.p_gimbal =
 151 |       calibration.camera_to_gimbal * p_cam +
 152 |       calibration.camera_to_gimbal_translation;
 153 | 
 154 |   // 讲义云台系 -> 仿真器模型系 -> imu_q -> 仿真器 map -> 讲义世界系
 155 |   const Eigen::Vector3d p_model = gimbal_to_model() * observation.p_gimbal;
 156 |   const Eigen::Vector3d p_map = q * p_model;
 157 |   observation.p_world = map_to_world() * p_map;
 158 | 
 159 |   if (!observation.p_world.allFinite()) return std::nullopt;
 160 |   const double range = observation.p_world.norm();
 161 |   if (range < 0.3 || range > kMaxTargetRange) return std::nullopt;
 162 | 
 163 |   return observation;
 164 | }
 165 | 
 166 | // 世界系 -> 相机光学系，用于把 250 ms 后的预测位置投影成像素。
 167 | Eigen::Vector3d world_to_camera(const Eigen::Vector3d& p_world,
 168 |                                 const Eigen::Quaterniond& q,
 169 |                                 const CameraCalibration& calibration) {
 170 |   const Eigen::Vector3d p_map = map_to_world().transpose() * p_world;
 171 |   const Eigen::Vector3d p_model = q.conjugate() * p_map;
 172 |   const Eigen::Vector3d p_gimbal = gimbal_to_model().transpose() * p_model;
 173 |   return calibration.camera_to_gimbal.transpose() *
 174 |          (p_gimbal - calibration.camera_to_gimbal_translation);
 175 | }
 176 | 
 177 | cv::Point2f project_camera_point(const Eigen::Vector3d& p_cam,
 178 |                                  const CameraCalibration& calibration) {
 179 |   std::vector<cv::Point3f> points = {
 180 |       {static_cast<float>(p_cam.x()), static_cast<float>(p_cam.y()),
 181 |        static_cast<float>(p_cam.z())}};
 182 |   std::vector<cv::Point2f> projected;
 183 |   cv::projectPoints(points, cv::Vec3d(0.0, 0.0, 0.0),
 184 |                     cv::Vec3d(0.0, 0.0, 0.0), calibration.matrix,
 185 |                     calibration.distortion, projected);
 186 |   if (projected.empty()) return cv::Point2f(0.0f, 0.0f);
 187 |   return projected.front();
 188 | }
 189 | 
 190 | // 位姿可视化用的物体点：原点 + 三个 7 cm 轴端点。
 191 | const std::vector<cv::Point3f>& pose_axis_object_points() {
 192 |   static const std::vector<cv::Point3f> points = {
 193 |       {0.0f, 0.0f, 0.0f},
 194 |       {0.07f, 0.0f, 0.0f},
 195 |       {0.0f, 0.07f, 0.0f},
 196 |       {0.0f, 0.0f, 0.07f},
 197 |   };
 198 |   return points;
 199 | }
 200 | 
 201 | std::array<cv::Point2f, 4> project_pose_axes(
 202 |     const cv::Vec3d& rvec, const cv::Vec3d& tvec,
 203 |     const CameraCalibration& calibration) {
 204 |   std::vector<cv::Point2f> projected;
 205 |   cv::projectPoints(pose_axis_object_points(), rvec, tvec,
 206 |                     calibration.matrix, calibration.distortion, projected);
 207 |   std::array<cv::Point2f, 4> axes{};
 208 |   if (projected.size() == axes.size()) {
 209 |     std::copy(projected.begin(), projected.end(), axes.begin());
 210 |   }
 211 |   return axes;
 212 | }
 213 | 
 214 | Eigen::Matrix<double, 6, 6> transition_matrix(double dt) {
 215 |   Eigen::Matrix<double, 6, 6> f = Eigen::Matrix<double, 6, 6>::Identity();
 216 |   f.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
 217 |   return f;
 218 | }
 219 | 
 220 | Eigen::Matrix<double, 6, 6> process_noise(double dt) {
 221 |   Eigen::Matrix<double, 6, 6> q = Eigen::Matrix<double, 6, 6>::Zero();
 222 |   const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
 223 |   q.block<3, 3>(0, 0) =
 224 |       kProcessAccelVariance * (dt * dt * dt / 3.0) * identity;
 225 |   q.block<3, 3>(0, 3) =
 226 |       kProcessAccelVariance * (dt * dt / 2.0) * identity;
 227 |   q.block<3, 3>(3, 0) = q.block<3, 3>(0, 3);
 228 |   q.block<3, 3>(3, 3) = kProcessAccelVariance * dt * identity;
 229 |   return q;
 230 | }
 231 | 
 232 | void kalman_predict(TrackingState& state, double dt) {
 233 |   const Eigen::Matrix<double, 6, 6> f = transition_matrix(dt);
 234 |   state.x = f * state.x;
 235 |   state.P = f * state.P * f.transpose() + process_noise(dt);
 236 | }
 237 | 
 238 | void kalman_update(TrackingState& state, const Eigen::Vector3d& position) {
 239 |   Eigen::Matrix<double, 3, 6> h = Eigen::Matrix<double, 3, 6>::Zero();
 240 |   h.block<3, 3>(0, 0).setIdentity();
 241 | 
 242 |   const Eigen::Matrix3d r =
 243 |       kMeasurementVariance * Eigen::Matrix3d::Identity();
 244 |   const Eigen::Matrix3d s = h * state.P * h.transpose() + r;
 245 |   const Eigen::Matrix<double, 6, 3> k =
 246 |       state.P * h.transpose() * s.inverse();
 247 | 
 248 |   const Eigen::Vector3d innovation = position - h * state.x;
 249 |   state.x += k * innovation;
 250 |   state.P = (Eigen::Matrix<double, 6, 6>::Identity() - k * h) * state.P;
 251 | }
 252 | 
 253 | void initialize_filter(TrackingState& state, const Eigen::Vector3d& position,
 254 |                        const Eigen::Vector3d& velocity, TimePoint timestamp) {
 255 |   state.initialized = true;
 256 |   state.x.head<3>() = position;
 257 |   state.x.tail<3>() = velocity;
 258 |   state.P.setZero();
 259 |   state.P.topLeftCorner<3, 3>() =
 260 |       kInitialPositionVariance * Eigen::Matrix3d::Identity();
 261 |   state.P.bottomRightCorner<3, 3>() =
 262 |       kInitialVelocityVariance * Eigen::Matrix3d::Identity();
 263 |   state.last_update = timestamp;
 264 | }
 265 | 
 266 | // 数据关联：有历史就选“离预测位置最近”的候选，第一帧选面积最大的。
 267 | std::optional<Observation> choose_observation(
 268 |     const std::vector<Observation>& observations, const TrackingState& state,
 269 |     double prediction_dt) {
 270 |   if (observations.empty()) return std::nullopt;
 271 | 
 272 |   Eigen::Vector3d reference = Eigen::Vector3d::Zero();
 273 |   bool has_reference = false;
 274 |   if (state.initialized) {
 275 |     reference = state.x.head<3>() + state.x.tail<3>() * prediction_dt;
 276 |     has_reference = true;
 277 |   } else if (state.has_previous) {
 278 |     reference = state.previous_position;
 279 |     has_reference = true;
 280 |   }
 281 | 
 282 |   if (!has_reference) {
 283 |     return *std::max_element(
 284 |         observations.begin(), observations.end(),
 285 |         [](const Observation& a, const Observation& b) {
 286 |           return a.area < b.area;
 287 |         });
 288 |   }
 289 | 
 290 |   const auto best = std::min_element(
 291 |       observations.begin(), observations.end(),
 292 |       [&reference](const Observation& a, const Observation& b) {
 293 |         return (a.p_world - reference).squaredNorm() <
 294 |                (b.p_world - reference).squaredNorm();
 295 |       });
 296 |   if (best == observations.end()) return std::nullopt;
 297 |   if ((best->p_world - reference).norm() > kAssociationGate) {
 298 |     return std::nullopt;
 299 |   }
 300 |   return *best;
 301 | }
 302 | 
 303 | // 没有可用观测时的统一处理：预测框和误差立即失效，超时则重置滤波器。
 304 | void mark_missed(TrackingState& state, TimePoint timestamp) {
 305 |   state.has_prediction = false;
 306 |   state.has_prediction_error = false;
 307 |   state.has_reprojection_error = false;
 308 |   state.has_pose = false;
 309 |   state.pending_predictions.clear();
 310 |   if (state.has_last_seen &&
 311 |       seconds_between(timestamp, state.last_seen) > kLostTimeout) {
 312 |     state.reset();
 313 |   }
 314 | }
 315 | 
 316 | void print_debug(const std::vector<Armor>& armors,
 317 |                  const std::vector<Observation>& observations,
 318 |                  const Observation& selected, const Target& target,
 319 |                  double prediction_error, bool has_prediction_error) {
 320 |   static int counter = 0;
 321 |   if (++counter % 30 != 0) return;
 322 | 
 323 |   std::cout << std::fixed << std::setprecision(3)
 324 |             << "[lesson04] armors=" << armors.size()
 325 |             << " obs=" << observations.size()
 326 |             << " reproj=" << selected.reprojection_error << "px"
 327 |             << " tvec=(" << selected.tvec[0] << ", " << selected.tvec[1]
 328 |             << ", " << selected.tvec[2] << ")"
 329 |             << " p_world=(" << target.position.x() << ", "
 330 |             << target.position.y() << ", " << target.position.z() << ")"
 331 |             << " v=(" << target.velocity.x() << ", " << target.velocity.y()
 332 |             << ", " << target.velocity.z() << ")";
 333 |   if (has_prediction_error) {
 334 |     std::cout << " pred_err=" << prediction_error << "m";
 335 |   }
 336 |   std::cout << " corners=";
 337 |   for (const auto& corner : selected.corners) {
 338 |     std::cout << "(" << corner.x << "," << corner.y << ")";
 339 |   }
 340 |   std::cout << '\n';
 341 | }
 342 | 
 343 | }  // namespace
 344 | 
 345 | // 第四讲：位姿、坐标与基础跟踪
 346 | //
 347 | // 输入格式：
 348 | //   armors     : const std::vector<Armor>&，第三讲输出的本帧装甲板观测。
 349 | //   timestamp  : TimePoint，本帧图像时刻；只能与其他 TimePoint 求时间差。
 350 | //   imu_q      : const Eigen::Quaterniond&，图像时刻的归一化姿态四元数。
 351 | //   calibration: const CameraCalibration&：
 352 | //                matrix=3x3 CV_64F 相机内参；distortion=1x5 CV_64F 畸变；
 353 | //                camera_to_gimbal=相机到云台的 3x3 旋转矩阵；
 354 | //                camera_to_gimbal_translation=相机到云台平移，单位 m。
 355 | //   state      : TrackingState&，仅本讲使用的跨帧状态；函数需要原地更新。
 356 | // 输出格式：
 357 | //   std::optional<Target>。有目标时：
 358 | //   - position : IMU 稳定参考系中、相对云台原点的目标向量，单位 m；
 359 | //   - velocity : 同一参考坐标系中的目标速度，单位 m/s。
 360 | //   本课程统一使用 x 向前、y 向左、z 向上的右手坐标系。
 361 | //   无有效观测、PnP 失败或跟踪未建立时返回 std::nullopt。
 362 | std::optional<Target> lesson04_tracking(
 363 |     const std::vector<Armor>& armors, TimePoint timestamp,
 364 |     const Eigen::Quaterniond& imu_q, const CameraCalibration& calibration,
 365 |     TrackingState& state) {
 366 |   if (!calibration.valid()) {
 367 |     mark_missed(state, timestamp);
 368 |     return std::nullopt;
 369 |   }
 370 | 
 371 |   Eigen::Quaterniond q = imu_q;
 372 |   if (!q.coeffs().allFinite() || q.norm() < 1e-6) {
 373 |     mark_missed(state, timestamp);
 374 |     return std::nullopt;
 375 |   }
 376 |   q.normalize();
 377 | 
 378 |   // 1. 对所有候选装甲板做 PnP，剔除重投影误差大/距离异常的结果。
 379 |   std::vector<Observation> observations;
 380 |   observations.reserve(armors.size());
 381 |   for (const Armor& armor : armors) {
 382 |     if (auto observation = observe_armor(armor, q, calibration)) {
 383 |       observations.push_back(*observation);
 384 |     }
 385 |   }
 386 | 
 387 |   if (observations.empty()) {
 388 |     mark_missed(state, timestamp);
 389 |     return std::nullopt;
 390 |   }
 391 | 
 392 |   // 2. 数据关联：用上一帧位置/速度预测当前位置，选最近的候选。
 393 |   double prediction_dt = 0.0;
 394 |   if (state.initialized) {
 395 |     prediction_dt = seconds_between(timestamp, state.last_update);
 396 |     prediction_dt = std::clamp(prediction_dt, 0.0, kLostTimeout);
 397 |   }
 398 |   const std::optional<Observation> selected =
 399 |       choose_observation(observations, state, prediction_dt);
 400 |   if (!selected) {
 401 |     mark_missed(state, timestamp);
 402 |     return std::nullopt;
 403 |   }
 404 |   const Observation& observation = *selected;
 405 |   state.has_reprojection_error = true;
 406 |   state.last_reprojection_error = observation.reprojection_error;
 407 |   state.pose_axes =
 408 |       project_pose_axes(observation.rvec, observation.tvec, calibration);
 409 |   state.has_pose = true;
 410 | 
 411 |   // 3. 第一帧：只记录位置，不输出速度 0（速度 0 会被第五讲当成“目标静止”）。
 412 |   if (!state.initialized) {
 413 |     if (!state.has_previous) {
 414 |       state.has_previous = true;
 415 |       state.previous_position = observation.p_world;
 416 |       state.previous_time = timestamp;
 417 |       state.has_last_seen = true;
 418 |       state.last_seen = timestamp;
 419 |       state.has_prediction = false;
 420 |       state.has_prediction_error = false;
 421 |       return std::nullopt;
 422 |     }
 423 | 
 424 |     const double dt = seconds_between(timestamp, state.previous_time);
 425 |     if (!(dt > 0.0) || dt > kMaxDt) {
 426 |       state.previous_position = observation.p_world;
 427 |       state.previous_time = timestamp;
 428 |       state.has_last_seen = true;
 429 |       state.last_seen = timestamp;
 430 |       state.has_prediction = false;
 431 |       state.has_prediction_error = false;
 432 |       return std::nullopt;
 433 |     }
 434 | 
 435 |     // 第二帧：两帧位置差作为初始速度，初始化匀速卡尔曼滤波器。
 436 |     const Eigen::Vector3d initial_velocity =
 437 |         (observation.p_world - state.previous_position) / dt;
 438 |     initialize_filter(state, observation.p_world, initial_velocity, timestamp);
 439 |     state.has_previous = false;
 440 |     state.has_last_seen = true;
 441 |     state.last_seen = timestamp;
 442 |     state.has_prediction = false;
 443 |     state.has_prediction_error = false;
 444 | 
 445 |     Target target;
 446 |     target.position = state.x.head<3>();
 447 |     target.velocity = state.x.tail<3>();
 448 |     if (kDebugPrint) {
 449 |       print_debug(armors, observations, observation, target, 0.0, false);
 450 |     }
 451 |     return target;
 452 |   }
 453 | 
 454 |   // 4. 后续帧：先预测到当前时刻，再用 PnP 测量更新。
 455 |   const double dt = seconds_between(timestamp, state.last_update);
 456 |   if (!(dt > 0.0) || dt > kMaxDt) {
 457 |     // 时间戳重复/倒退或间隔太大：重置，回到“第一帧”状态。
 458 |     state.reset();
 459 |     state.has_previous = true;
 460 |     state.previous_position = observation.p_world;
 461 |     state.previous_time = timestamp;
 462 |     state.has_last_seen = true;
 463 |     state.last_seen = timestamp;
 464 |     return std::nullopt;
 465 |   }
 466 | 
 467 |   kalman_predict(state, dt);
 468 |   kalman_update(state, observation.p_world);
 469 |   state.last_update = timestamp;
 470 |   state.has_last_seen = true;
 471 |   state.last_seen = timestamp;
 472 | 
 473 |   Target target;
 474 |   target.position = state.x.head<3>();
 475 |   target.velocity = state.x.tail<3>();
 476 | 
 477 |   // 5. n ms 预测：p_pred = p_now + v * n，必须在世界系做。
 478 |   // n 默认 250 ms，由 TrackingState::prediction_horizon 提供，可运行时修改。
 479 |   state.has_prediction = false;
 480 |   double horizon = state.prediction_horizon;
 481 |   if (!std::isfinite(horizon) || horizon <= 0.0) horizon = 0.25;
 482 |   const Eigen::Vector3d predicted_position =
 483 |       target.position + target.velocity * horizon;
 484 |   if (predicted_position.allFinite()) {
 485 |     const Eigen::Vector3d predicted_camera =
 486 |         world_to_camera(predicted_position, q, calibration);
 487 |     const cv::Point2f current_pixel =
 488 |         project_camera_point(to_eigen(observation.tvec), calibration);
 489 |     if (predicted_camera.z() > 0.05) {
 490 |       const cv::Point2f predicted_pixel =
 491 |           project_camera_point(predicted_camera, calibration);
 492 |       const cv::Point2f shift = predicted_pixel - current_pixel;
 493 |       if (std::isfinite(shift.x) && std::isfinite(shift.y)) {
 494 |         for (std::size_t i = 0; i < observation.corners.size(); ++i) {
 495 |           state.predicted_corners[i] = observation.corners[i] + shift;
 496 |         }
 497 |         state.has_prediction = true;
 498 |         state.pending_predictions.push_back(
 499 |             TrackingState::PendingPrediction{
 500 |                 timestamp +
 501 |                     std::chrono::duration_cast<TimePoint::duration>(
 502 |                         std::chrono::duration<double>(horizon)),
 503 |                 predicted_position});
 504 |       }
 505 |     }
 506 |   }
 507 | 
 508 |   // 6. 到了预测检验时刻：用当前 PnP 测量位置和当时的预测位置比较。
 509 |   while (!state.pending_predictions.empty() &&
 510 |          state.pending_predictions.front().due <= timestamp) {
 511 |     state.last_prediction_error =
 512 |         (observation.p_world - state.pending_predictions.front().position)
 513 |             .norm();
 514 |     state.has_prediction_error = true;
 515 |     state.pending_predictions.pop_front();
 516 |   }
 517 |   while (state.pending_predictions.size() > 64) {
 518 |     state.pending_predictions.pop_front();
 519 |   }
 520 | 
 521 |   if (kDebugPrint) {
 522 |     print_debug(armors, observations, observation, target,
 523 |                 state.last_prediction_error, state.has_prediction_error);
 524 |   }
 525 |   return target;
 526 | }
 527 | }  // namespace training
```

### 9.9 逐句讲解：`lessons/lesson04_tracking.cpp`

#### 命名翻译（先看这一张表，读代码会轻松很多）

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `kArmorWidth` / `kArmorHeight` | armor + width/height | 装甲板宽/高（米） |
| `kMaxDt` | max + dt | 最大时间间隔 |
| `kLostTimeout` | lost + timeout | 丢失超时 |
| `kReprojectionLimit` | reprojection + limit | 重投影误差上限 |
| `kMaxTargetRange` | max + target + range | 目标最大距离 |
| `kAssociationGate` | association + gate | 数据关联门限 |
| `kProcessAccelVariance` | process + acceleration + variance | 过程噪声（加速度方差） |
| `kMeasurementVariance` | measurement + variance | 测量噪声方差 |
| `kInitialPositionVariance` | initial + position + variance | 初始位置方差 |
| `kInitialVelocityVariance` | initial + velocity + variance | 初始速度方差 |
| `gimbal_to_model` | gimbal + to + model | 云台系 → 模型系 |
| `map_to_world` | map + to + world | map → 世界系 |
| `armor_object_points` | armor + object + points | 装甲板物体点 |
| `seconds_between` | seconds + between | 两个时间点相差秒数 |
| `to_eigen` | to + Eigen | 转成 Eigen 向量 |
| `polygon_area` | polygon + area | 多边形面积 |
| `Observation` | — | 一次观测 |
| `observe_armor` | observe + armor | 观测一块装甲板 |
| `solvePnP` | solve + PnP | 解 PnP |
| `reprojection_error` | reprojection + error | 重投影误差 |
| `p_gimbal` | p + gimbal | 云台系位置 |
| `p_world` | p + world | 世界系位置 |
| `world_to_camera` | world + to + camera | 世界系 → 相机系 |
| `project_camera_point` | project + camera + point | 相机点投影成像素 |
| `pose_axis_object_points` | pose + axis + object + points | 位姿轴物体点 |
| `project_pose_axes` | project + pose + axes | 投影位姿轴 |
| `transition_matrix` | transition + matrix | 状态转移矩阵 F |
| `process_noise` | process + noise | 过程噪声 Q |
| `kalman_predict` | Kalman + predict | 卡尔曼预测 |
| `kalman_update` | Kalman + update | 卡尔曼更新 |
| `initialize_filter` | initialize + filter | 初始化滤波器 |
| `choose_observation` | choose + observation | 选择观测 |
| `mark_missed` | mark + missed | 标记丢失 |
| `print_debug` | print + debug | 打印调试 |
| `prediction_dt` | prediction + dt | 关联用的预测时间 |
| `pending_predictions` | pending + predictions | 待检验预测 |
| `innovation` | — | 新息（测量 - 预测） |

#### 第 1~40 行：头文件和常量

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `#include "lessons.hpp"` | 函数声明和类型。 |
| 3-12 | 标准库 | algorithm、array、chrono、cmath、cstddef、iomanip、iostream、limits、optional、vector。 |
| 14-16 | Eigen/OpenCV | 几何、`calib3d.hpp`（solvePnP）、core。 |
| 18-19 | 命名空间 | `training` + 匿名命名空间。 |
| 24-25 | `kArmorWidth = 0.140; kArmorHeight = 0.060;` | 第三讲角点对应的物体尺寸，米。 |
| 27 | `kMaxDt = 0.5;` | 两帧间隔超过 0.5 s 就重置。 |
| 28 | `kLostTimeout = 0.2;` | 无观测超过 0.2 s 彻底重置。 |
| 29 | `kReprojectionLimit = 5.0;` | 重投影误差 >5 px 丢弃。 |
| 30 | `kMaxTargetRange = 15.0;` | 距离 >15 m 明显跑飞。 |
| 31 | `kAssociationGate = 0.5;` | 和预测位置差 >0.5 m 认为换目标。 |
| 34-37 | 卡尔曼参数 | Q、R、初始 P；注释里写了单位。 |
| 39 | `kDebugPrint = true;` | 是否每 30 帧打印一行调试。 |

**为什么这些常量放在文件顶部**：调参时只改这里；不要散落在函数里。

#### 第 42~60 行：两个固定换基矩阵

| 行 | 代码 | 解释 |
|---|---|---|
| 43-50 | `gimbal_to_model()` | 返回 `C`：讲义云台系 → 仿真器模型系。 |
| 45-48 | `C` 的九个数 | 每一列是讲义一个轴在模型系里的方向。 |
| 53-60 | `map_to_world()` | 返回 `D`：仿真器 map → 讲义世界系。 |
| 55-58 | `D` 的九个数 | 每一列是 map 一个轴在世界系里的方向。 |

**语法点**：`static const Eigen::Matrix3d matrix = (...).finished();`
- `static`：函数内只初始化一次；
- `const`：只读；
- `(...).finished()`：Eigen 的逗号初始化器结束符。

**为什么用函数返回矩阵**：避免全局变量初始化顺序问题；第一次调用时构造。

#### 第 62~69 行：物体点

| 行 | 代码 | 解释 |
|---|---|---|
| 62-69 | `armor_object_points()` | 返回四个 3D 点，顺序左上、右上、右下、左下。 |
| 64 | `(-w/2, -h/2, 0)` | 左上。 |
| 65 | `(+w/2, -h/2, 0)` | 右上。 |
| 66 | `(+w/2, +h/2, 0)` | 右下。 |
| 67 | `(-w/2, +h/2, 0)` | 左下。 |

**为什么以板中心为原点**：这样 `tvec` 直接就是板中心位置。
**为什么 z=0**：物体点描述的是板平面；姿态由 `rvec` 表示。

#### 第 71~88 行：三个小工具

| 行 | 代码 | 解释 |
|---|---|---|
| 71-73 | `seconds_between(newer, older)` | 两个 `TimePoint` 相减，转成秒。 |
| 75-77 | `to_eigen(cv::Vec3d)` | OpenCV 的 3 个数 → Eigen 向量。 |
| 79-88 | `polygon_area(corners)` | 鞋带公式算四边形面积；用于第一帧选最大目标。 |

**语法点**：`std::chrono::duration<double>(newer - older).count()`
把时长转成 `double` 秒。

#### 第 90~99 行：`Observation`

| 行 | 代码 | 解释 |
|---|---|---|
| 91 | `rvec` | 装甲板相对相机的姿态旋转向量。 |
| 92 | `tvec` | 装甲板中心在相机系的位置。 |
| 93 | `p_gimbal` | 云台系位置。 |
| 94 | `p_world` | 世界系位置。 |
| 95 | `corners` | 原始四个像素角点。 |
| 96 | `reprojection_error` | 重投影平均像素误差。 |
| 97 | `area` | 像素面积，第一帧选最大。 |

**为什么把中间量都存下来**：数据关联、可视化、调试都要用；
一次算完，避免重复 PnP。

#### 第 101~165 行：`observe_armor()`（PnP 核心）

| 行 | 代码 | 解释 |
|---|---|---|
| 101-103 | 函数签名 | 输入一块装甲板、四元数 q、标定。 |
| 104-106 | 取物体点/图像点 | 图像点是 `armor.corners` 的拷贝。 |
| 108-112 | `solvePnP(..., SOLVEPNP_IPPE)` | 先试平面 IPPE 解。 |
| 113-118 | 失败/深度为负/空 → 回退 `ITERATIVE` | 显式处理失败。 |
| 119 | `if (!ok || tvec.empty()) return nullopt;` | 解不出来就丢弃。 |
| 121-123 | `p_cam` | 从 `tvec` 取三个 double，构造 Eigen 向量。 |
| 126-133 | `projectPoints` + 逐点误差 | 重投影自检。 |
| 134-139 | 平均误差 >5 px → 丢弃 | 平面 PnP 可能解错，必须检查。 |
| 141-145 | 填 `Observation` | tvec/corners/误差/面积。 |
| 147-150 | `p_gimbal = R*p_cam + t` | 相机 → 云台；加安装偏移。 |
| 152-155 | `p_model = C*p_gimbal; p_map = q*p_model; p_world = D*p_map` | 完整坐标链。 |
| 157-159 | 有限性 + 距离范围检查 | 跑飞的结果直接丢弃。 |
| 161 | `return observation;` | 成功。 |

**为什么先 IPPE 再迭代**：IPPE 专门解平面四点，快且稳；
失败时再回退通用迭代法。

**为什么必须加 `t_camera2gimbal`**：相机不在云台旋转中心；
忽略它，静止靶位置差约 0.2 m。

**为什么检查 `range < 0.3`**：太近的目标可能是误检/自身装甲；
`>15 m` 可能是远处背景。

#### 第 167~186 行：反变换和投影

| 行 | 代码 | 解释 |
|---|---|---|
| 165-173 | `world_to_camera` | 世界 → map → 模型 → 云台 → 相机；用于画预测框。 |
| 168 | `D.transpose() * p_world` | 世界 → map。 |
| 169 | `q.conjugate() * p_map` | map → 模型（归一化四元数的逆）。 |
| 170 | `C.transpose() * p_model` | 模型 → 云台。 |
| 171-172 | `R.transpose() * (p_gimbal - t)` | 云台 → 相机。 |
| 175-186 | `project_camera_point` | 用零旋转/零平移把单个相机点投成像素。 |

**为什么反变换顺序反过来**：矩阵乘法的逆是“反过来乘转置”；
`D q C` 的逆是 `C^T q^{-1} D^T`。

#### 第 188~211 行：位姿轴

| 行 | 代码 | 解释 |
|---|---|---|
| 189-197 | `pose_axis_object_points()` | 原点 + 三个 7 cm 轴端点。 |
| 199-211 | `project_pose_axes()` | 用 `rvec/tvec` 把四个点投到图像。 |
| 205-207 | `if (projected.size() == axes.size()) copy` | 防止尺寸异常。 |

**为什么轴长 7 cm**：装甲板宽 14 cm，7 cm 是半宽，画出来大约 20~30 px，够看清。

#### 第 214~230 行：F 和 Q

| 行 | 代码 | 解释 |
|---|---|---|
| 214-218 | `transition_matrix(dt)` | 构造 6×6 `F`：左上 I，右上 `dt*I`，其余 0。 |
| 220-230 | `process_noise(dt)` | 构造连续白噪声加速度模型的 `Q`。 |
| 225-226 | `q.block<3,3>(0,0) = ...` | 左上块 `dt³/3 * q`。 |
| 227-228 | `q.block<3,3>(0,3) = ...` | 右上块 `dt²/2 * q`。 |
| 229 | `q.block<3,3>(3,0) = q.block<3,3>(0,3);` | 左下块 = 右上块转置（这里对称）。 |
| 230 | `q.block<3,3>(3,3) = ...` | 右下块 `dt * q`。 |

**为什么 Q 长这样**：它来自“加速度是白噪声”的连续模型；
`q` 越大，越不信任匀速假设。

#### 第 232~251 行：预测和更新

| 行 | 代码 | 解释 |
|---|---|---|
| 232-236 | `kalman_predict(state, dt)` | `x = F x`；`P = F P Fᵀ + Q`。 |
| 238-251 | `kalman_update(state, position)` | 用位置测量更新。 |
| 239-240 | `H = [I 0]` | 测量只取位置。 |
| 242-243 | `R = σ² I` | 测量噪声协方差。 |
| 244 | `S = H P Hᵀ + R` | 新息协方差。 |
| 245-246 | `K = P Hᵀ S⁻¹` | 卡尔曼增益。 |
| 248-249 | `innovation = z - H x` | 新息。 |
| 250 | `x += K * innovation` | 修正状态。 |
| 251 | `P = (I - K H) P` | 修正协方差。 |

**直观理解**：`K` 是“这次测量占多少权重”。
`R` 大 → K 小 → 更信模型；`R` 小 → K 大 → 更信测量。

#### 第 253~265 行：初始化

| 行 | 代码 | 解释 |
|---|---|---|
| 253-255 | `initialize_filter(state, position, velocity, timestamp)` | 用第二帧的位置和两帧速度初始化。 |
| 256 | `state.initialized = true;` | 标记滤波器启动。 |
| 257-258 | `x.head<3>() = position; x.tail<3>() = velocity;` | 填状态。 |
| 259 | `P.setZero();` | 先清零。 |
| 260-263 | 左上/右下块设初始方差 | 位置 0.1²，速度 1.0²。 |
| 264 | `last_update = timestamp;` | 记录更新时间。 |

**为什么速度初始方差大**：两帧差分得到的速度噪声较大；
给滤波器更大的不确定性，让它更快相信后续测量。

#### 第 267~302 行：数据关联

| 行 | 代码 | 解释 |
|---|---|---|
| 267-269 | 函数签名 | 输入候选观测、状态、预测时间。 |
| 270 | `if (observations.empty()) return nullopt;` | 没有候选。 |
| 272-280 | 构造参考位置 | 已初始化 → `x + v*dt`；否则用上一帧位置。 |
| 282-289 | 没有参考 → 选面积最大 | 第一帧策略。 |
| 291-298 | `std::min_element` + lambda | 选离参考位置最近的候选。 |
| 299-301 | 距离 > `kAssociationGate` → nullopt | 认为换目标，丢弃这一帧。 |
| 302 | `return *best;` | 返回选中的观测。 |

**为什么第一帧选面积最大**：没有历史，面积最大的通常是最近的装甲板，
误检的小亮块概率更低。

**为什么用预测位置而不是上一帧位置**：目标在动，预测位置更接近当前；
`prediction_dt` 由调用方根据 `last_update` 算。

#### 第 304~314 行：`mark_missed`

| 行 | 代码 | 解释 |
|---|---|---|
| 304-314 | `mark_missed(state, timestamp)` | 没有观测时的统一处理。 |
| 305-307 | 清预测/误差/重投影 | 画面立即失效。 |
| 308 | `pending_predictions.clear();` | 不再检验旧预测。 |
| 309-312 | 超过 `kLostTimeout` → `state.reset()` | 彻底重置。 |

**为什么丢失要清预测框**：不能拿旧预测冒充当前预测；
目标可能已经消失或换位置。

#### 第 316~360 行：调试打印

| 行 | 代码 | 解释 |
|---|---|---|
| 316-321 | 函数签名 | 输入 armors、observations、selected、target、误差。 |
| 322-323 | `static int counter = 0; if (++counter % 30 != 0) return;` | 每 30 帧打印一次，避免刷屏。 |
| 325-330 | `std::cout << fixed << setprecision(3)` | 固定 3 位小数。 |
| 331-340 | 打印 tvec/p_world/v/误差 | 方便和预期数字对比。 |
| 341-347 | 打印四个角点 | 检查角点顺序/贴合。 |

**语法点**：`std::fixed` / `std::setprecision(3)` 会一直影响后续 `cout`；
如果后面要改回默认格式，用 `std::defaultfloat`。

#### 第 362~527 行：`lesson04_tracking()` 主函数

| 行 | 代码 | 解释 |
|---|---|---|
| 362-366 | 函数签名 | 输入 armors、timestamp、imu_q、calibration、state。 |
| 367-370 | `if (!calibration.valid()) { mark_missed; return nullopt; }` | 标定无效：安全失败，清显示。 |
| 372-376 | `q = imu_q; if (!finite/norm) { mark_missed; return nullopt; } q.normalize();` | 四元数检查/归一化。 |
| 378-385 | `for (const Armor& armor : armors) { if (auto observation = observe_armor(...)) observations.push_back(*observation); }` | 每块候选做 PnP，成功的收集。 |
| 387-390 | `if (observations.empty()) { mark_missed; return nullopt; }` | 没有有效观测。 |
| 392-398 | 计算 `prediction_dt` 并 `std::clamp` 到 [0, 0.2] | 数据关联用的预测时间。 |
| 399-402 | `choose_observation(...)` | 选一块。 |
| 403-406 | 没选中 → `mark_missed` | 关联失败。 |
| 408-412 | 存重投影误差、投影位姿轴 | 可视化/答辩用。 |
| 414-425 | 第一帧分支 | 只记录，返回 nullopt。 |
| 416-423 | `has_previous` 为假 → 记录位置/时间，返回 nullopt | 不输出速度 0。 |
| 425-434 | 已有第一帧但 dt 不合法 | 用当前帧替换上一帧，返回 nullopt。 |
| 436-447 | 第二帧：`initial_velocity = (p_now - p_prev)/dt`，`initialize_filter` | 启动卡尔曼。 |
| 449-460 | 返回第一个 Target（位置=测量，速度=两帧差） | 跟踪建立。 |
| 462-470 | 后续帧：算 dt；非法则 reset 并回到第一帧状态 | 时间戳重复/倒退/间隔太大。 |
| 472-475 | `kalman_predict(state, dt); kalman_update(state, p_world);` | 预测 + 测量更新。 |
| 477-481 | `Target target; position=x.head<3>(); velocity=x.tail<3>();` | 输出滤波后的位置/速度。 |
| 483-500 | 预测块 | 取 horizon、算 `p_pred`、反变换到相机、投影、平移当前框、入队。 |
| 486-487 | `double horizon = state.prediction_horizon; if (!finite/<=0) horizon=0.25;` | n 是变量，默认 0.25。 |
| 488-489 | `predicted_position = target.position + target.velocity * horizon;` | 世界系匀速预测。 |
| 490-493 | `predicted_camera = world_to_camera(...)` | 世界 → 相机。 |
| 494-498 | `current_pixel = project_camera_point(tvec)` | 当前中心像素。 |
| 499-505 | `if (predicted_camera.z() > 0.05)` | 预测点在相机前方才投影。 |
| 506-510 | `shift = predicted_pixel - current_pixel; predicted_corners = corners + shift` | 简单版预测框。 |
| 511-516 | `has_prediction = true; pending_predictions.push_back({due, p_pred})` | 入队，due = timestamp + n。 |
| 518-525 | `while (front.due <= timestamp) { error = |p_meas - front.position|; pop; }` | 到期比对。 |
| 526-528 | 队列长度上限 64 | 防止异常情况下无限增长。 |
| 530-535 | 调试打印 + 返回 target | 正常输出。 |

#### 为什么第一帧返回 `nullopt`

只有一帧位置，没有 `dt`，算不出速度。硬填 `velocity=0` 会让第五讲
误以为目标静止；所以第一帧只记录（ARMED），第二帧才输出。

#### 为什么第二帧用两帧差初始化速度

两帧位置差是最直接的初始速度估计；之后卡尔曼会用它和后续测量修正。
初始速度协方差给大一点（1.0²），表示“我还不确定”。

#### 为什么 `dt <= 0` 要重置

时间戳重复/倒退会导致除法得到 inf/NaN；间隔太大（>0.5 s）目标可能
已经丢失。两种情况都回到“第一帧”状态，不让错误状态继续传播。

#### 为什么预测必须在世界系做

速度是世界系定义的；在相机系/云台系做，云台一转方向就变了。
预测完再反变换回相机系投影，才能画在图像上。

#### 为什么预测框用“平移当前框”而不是重新解姿态

任务场景以平移为主，目标姿态变化小；平移近似足够，而且不需要
重新用 `rvec` 构造四个 3D 角点。代码简单、可解释。

#### 为什么误差用 `|p_measured - p_pred|`

`p_measured` 是 due 时刻的 PnP 测量值（最小可行版的“真实值”）；
`p_pred` 是当时存下的预测位置；两者相减取模就是位置误差。

#### 为什么无观测要 `mark_missed`

没有观测就没有当前目标；继续输出旧 `Target` 会让第五讲瞄准/开火
一个可能已经消失的目标。`mark_missed` 立即清预测框/误差，超时 reset。

#### 常见错误

- 忘记 `t_camera2gimbal`：位置差约 0.2 m；
- `C/q/D` 顺序错：方向整体错；
- 第一帧就输出 Target：速度 0 误导第五讲；
- `dt` 不检查：除 0/NaN；
- 预测在相机系做：云台一转就错；
- 目标丢失仍画旧预测框：违反 fail closed；
- 数据关联门限太大/太小：换目标或频繁丢失。

#### 检查点

- 能画出 `lesson04_tracking` 的完整流程图；
- 能解释第一帧、第二帧、后续帧三个分支；
- 能解释 `prediction_dt`、`horizon`、`due` 三个时间量的区别；
- 能解释为什么预测框要反变换回相机系。

## 9.10 文件：`src/main.cpp`

**这一文件的作用**：第四讲：主循环与可视化

**完整代码（带源文件行号）**：

```cpp
   1 | #include "lessons.hpp"
   2 | #include "io_context.hpp"
   3 | #include <opencv2/highgui.hpp>
   4 | #include <opencv2/imgproc.hpp>
   5 | #include <algorithm>
   6 | #include <csignal>
   7 | 
   8 | namespace {
   9 | volatile std::sig_atomic_t interrupted = 0;
  10 | void on_signal(int) { interrupted = 1; }
  11 | }
  12 | 
  13 | int main(int argc, char** argv) {
  14 |   std::signal(SIGINT, on_signal);
  15 |   std::signal(SIGTERM, on_signal);
  16 |   const auto config = training::load_config(argc > 1 ? argv[1] : "configs/simulation.yaml");
  17 |   const auto calibration = training::load_calibration(config);
  18 |   training::io::IoContext devices{config};
  19 |   training::TrackingState tracking;
  20 |   devices.open();
  21 | 
  22 |   while (!interrupted) {
  23 |     auto input = devices.read();
  24 |     training::Command command{};
  25 |     if (input) {
  26 |       const auto armors = training::lesson03_detection(input->image);
  27 | 
  28 |       for (const auto& armor : armors) {
  29 |         std::vector<cv::Point> points;
  30 |         for (const auto& corner : armor.corners) {
  31 |           points.emplace_back(cvRound(corner.x), cvRound(corner.y));
  32 |         }
  33 | 
  34 |         // 低置信度用黄色，方便和正常检测区分。
  35 |         const cv::Scalar color = armor.confidence > 0.5
  36 |                                      ? cv::Scalar(0, 255, 0)
  37 |                                      : cv::Scalar(0, 255, 255);
  38 |         cv::polylines(input->image, points, true, color, 2);
  39 | 
  40 |         // 把检测输出的四个角点标出来，便于检查是否贴合装甲板。
  41 |         for (const auto& point : points) {
  42 |           cv::circle(input->image, point, 3, cv::Scalar(0, 0, 255), -1);
  43 |         }
  44 | 
  45 |         cv::putText(input->image,
  46 |                     cv::format("armor %.2f", armor.confidence),
  47 |                     points[0] + cv::Point(-20, -8), cv::FONT_HERSHEY_SIMPLEX,
  48 |                     0.5, color, 1, cv::LINE_AA);
  49 |       }
  50 | 
  51 |       // PnP 位姿：从装甲板中心画三条 7 cm 的局部坐标轴（x 红、y 绿、z 蓝）。
  52 |       if (tracking.has_pose) {
  53 |         const auto& axes = tracking.pose_axes;
  54 |         const cv::Point origin(cvRound(axes[0].x), cvRound(axes[0].y));
  55 |         cv::line(input->image, origin,
  56 |                  cv::Point(cvRound(axes[1].x), cvRound(axes[1].y)),
  57 |                  cv::Scalar(0, 0, 255), 2);
  58 |         cv::line(input->image, origin,
  59 |                  cv::Point(cvRound(axes[2].x), cvRound(axes[2].y)),
  60 |                  cv::Scalar(0, 255, 0), 2);
  61 |         cv::line(input->image, origin,
  62 |                  cv::Point(cvRound(axes[3].x), cvRound(axes[3].y)),
  63 |                  cv::Scalar(255, 0, 0), 2);
  64 |       }
  65 | 
  66 |       const auto target = training::lesson04_tracking(
  67 |           armors, input->timestamp, input->imu_q, calibration, tracking);
  68 |       if (target)
  69 |         command = training::lesson05_aiming(*target, input->timestamp, input->bullet_speed);
  70 | 
  71 |       // 250 ms 预测框：和当前检测框不同颜色，方便录屏对比。
  72 |       if (tracking.has_prediction) {
  73 |         std::vector<cv::Point> predicted_points;
  74 |         predicted_points.reserve(tracking.predicted_corners.size());
  75 |         for (const auto& corner : tracking.predicted_corners) {
  76 |           predicted_points.emplace_back(cvRound(corner.x), cvRound(corner.y));
  77 |         }
  78 |         cv::polylines(input->image, predicted_points, true,
  79 |                       cv::Scalar(0, 165, 255), 2);
  80 |         cv::putText(input->image,
  81 |                     cv::format("predicted +%.0f ms",
  82 |                                tracking.prediction_horizon * 1000.0),
  83 |                     predicted_points[1] + cv::Point(10, -8),
  84 |                     cv::FONT_HERSHEY_SIMPLEX, 0.5,
  85 |                     cv::Scalar(0, 165, 255), 1, cv::LINE_AA);
  86 |       }
  87 | 
  88 |       // 任务要求：预测误差显示在画面左下角。
  89 |       if (tracking.has_prediction_error) {
  90 |         cv::putText(input->image,
  91 |                     cv::format("prediction error: %.3f m",
  92 |                                tracking.last_prediction_error),
  93 |                     cv::Point(20, input->image.rows - 20),
  94 |                     cv::FONT_HERSHEY_SIMPLEX, 0.7,
  95 |                     cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
  96 |       }
  97 | 
  98 |       // 估计值与速度，录静止靶视频时和 TF 真值对比用。
  99 |       if (target) {
 100 |         cv::putText(
 101 |             input->image,
 102 |             cv::format("p=(%.2f, %.2f, %.2f) m", target->position.x(),
 103 |                        target->position.y(), target->position.z()),
 104 |             cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6,
 105 |             cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
 106 |         cv::putText(
 107 |             input->image,
 108 |             cv::format("v=(%.2f, %.2f, %.2f) m/s", target->velocity.x(),
 109 |                        target->velocity.y(), target->velocity.z()),
 110 |             cv::Point(20, 58), cv::FONT_HERSHEY_SIMPLEX, 0.6,
 111 |             cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
 112 |       }
 113 |       if (tracking.has_reprojection_error) {
 114 |         cv::putText(input->image,
 115 |                     cv::format("reproj=%.2f px",
 116 |                                tracking.last_reprojection_error),
 117 |                     cv::Point(20, 86), cv::FONT_HERSHEY_SIMPLEX, 0.6,
 118 |                     cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
 119 |       }
 120 |     }
 121 |     if (interrupted) break;
 122 |     devices.write(command);
 123 | 
 124 |     if (input && devices.config.display) {
 125 |       cv::imshow("RoboMaster training", input->image);
 126 |       const int key = cv::waitKey(1);
 127 |       // n 是变量：按 [ / ] 以 50 ms 为步长调整预测时间。
 128 |       if (key == '[') {
 129 |         tracking.prediction_horizon =
 130 |             std::clamp(tracking.prediction_horizon - 0.05, 0.05, 1.0);
 131 |       } else if (key == ']') {
 132 |         tracking.prediction_horizon =
 133 |             std::clamp(tracking.prediction_horizon + 0.05, 0.05, 1.0);
 134 |       }
 135 |       if (key == 27 || key == 'q') break;
 136 |     }
 137 |   }
 138 | 
 139 |   devices.close();
 140 | }
```

### 9.10 逐句讲解：`src/main.cpp`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `interrupted` | — | 是否收到退出信号 |
| `on_signal` | on + signal | 信号处理函数 |
| `argc` | argument + count | 命令行参数个数 |
| `argv` | argument + vector | 命令行参数数组 |
| `config` | — | 配置 |
| `calibration` | — | 标定 |
| `devices` | — | IO 设备集合 |
| `tracking` | — | 跟踪状态 |
| `input` | — | 一帧输入 |
| `command` | — | 输出命令 |
| `armors` | — | 装甲板列表 |
| `target` | — | 跟踪目标 |
| `points` | — | 像素点列表 |
| `color` | — | 颜色 |
| `predicted_points` | predicted + points | 预测框点 |
| `key` | — | 键盘按键 |

#### 第 1~20 行：初始化

| 行 | 代码 | 解释 |
|---|---|---|
| 1-6 | includes | 课程声明、IO、highgui/imgproc、algorithm、csignal。 |
| 8-11 | 匿名命名空间 + `interrupted` + `on_signal` | Ctrl+C/SIGTERM 时把标志置 1。 |
| 13 | `int main(int argc, char** argv)` | 程序入口；`argc/argv` 接收命令行参数。 |
| 14-15 | `std::signal(SIGINT, on_signal); ...` | 注册信号处理。 |
| 16 | `load_config(argc > 1 ? argv[1] : "configs/simulation.yaml")` | 有参数用参数，否则用默认配置。 |
| 17 | `load_calibration(config)` | 配置 → OpenCV/Eigen 标定。 |
| 18 | `training::io::IoContext devices{config};` | 构造 IO 上下文；`{}` 初始化。 |
| 19 | `training::TrackingState tracking;` | 第四讲跨帧状态。 |
| 20 | `devices.open();` | 建立 ROS2 通信。 |

#### 第 22~26 行：主循环开头

| 行 | 代码 | 解释 |
|---|---|---|
| 22 | `while (!interrupted) {` | 没收到退出信号就循环。 |
| 23 | `auto input = devices.read();` | 取一帧；可能为空。 |
| 24 | `training::Command command{};` | 默认命令：不控制、不开火。 |
| 25 | `if (input) {` | 有帧才处理。 |
| 26 | `const auto armors = lesson03_detection(input->image);` | 第三讲检测。 |

#### 第 28~49 行：画检测框

| 行 | 代码 | 解释 |
|---|---|---|
| 28 | `for (const auto& armor : armors)` | 遍历每块板。 |
| 29 | `std::vector<cv::Point> points;` | 存四个整数像素点。 |
| 30-32 | `for (const auto& corner : armor.corners) points.emplace_back(cvRound(...));` | float 角点转 int。 |
| 35-37 | `color = confidence > 0.5 ? green : yellow` | 高置信度绿色，低置信度黄色。 |
| 38 | `cv::polylines(..., true, color, 2);` | 画闭合四边形，线宽 2。 |
| 41-43 | `cv::circle(..., 3, red, -1);` | 标出四个角点；`-1` 表示实心。 |
| 45-48 | `cv::putText("armor %.2f", ...)` | 在左上角写置信度。 |

**语法点**：
- `cvRound(x)`：四舍五入到 int；
- `cv::Scalar(b,g,r)`：颜色顺序是 BGR，不是 RGB；
- `cv::format` 类似 `printf`，返回 `std::string`。

#### 第 51~64 行：画位姿轴

| 行 | 代码 | 解释 |
|---|---|---|
| 52 | `if (tracking.has_pose)` | 有 PnP 位姿才画。 |
| 53 | `const auto& axes = tracking.pose_axes;` | 四个像素点：原点 + 三轴。 |
| 54 | `origin = (axes[0].x, axes[0].y)` | 原点。 |
| 55-57 | `cv::line(origin, axes[1], red)` | x 轴红色。 |
| 58-60 | `cv::line(origin, axes[2], green)` | y 轴绿色。 |
| 61-63 | `cv::line(origin, axes[3], blue)` | z 轴蓝色。 |

**为什么画轴**：任务要求“位姿”，轴的方向就是 `rvec` 的可视化；
静止靶正对相机时，红线水平、绿线竖直、蓝线几乎缩成点。

#### 第 66~69 行：调用第四、五讲

| 行 | 代码 | 解释 |
|---|---|---|
| 66-67 | `lesson04_tracking(armors, timestamp, imu_q, calibration, tracking)` | 第四讲输出 `optional<Target>`。 |
| 68-69 | `if (target) command = lesson05_aiming(*target, ...);` | 有目标才调用第五讲。 |

**为什么 `*target`**：`target` 是 `optional<Target>`，`*` 取出里面的 `Target`。
只有在 `if (target)` 为真时才能取，否则是未定义行为。

#### 第 71~86 行：画预测框

| 行 | 代码 | 解释 |
|---|---|---|
| 72 | `if (tracking.has_prediction)` | 有预测才画。 |
| 73-77 | 把 `predicted_corners` 转成 `std::vector<cv::Point>` | 和检测框一样。 |
| 78-79 | `cv::polylines(..., orange, 2)` | 橙色预测框。 |
| 80-85 | `putText("predicted +%.0f ms", horizon*1000)` | 标签显示当前 n。 |

**为什么用橙色**：和绿色当前框区分；任务要求“另一种颜色”。

#### 第 88~96 行：左下角误差

| 行 | 代码 | 解释 |
|---|---|---|
| 89 | `if (tracking.has_prediction_error)` | 有误差才画。 |
| 90-95 | `putText("prediction error: %.3f m", (20, rows-20))` | 左下角，黄色。 |

**为什么 `rows - 20`**：`(0,0)` 在左上；y 越大越靠下，所以用图像高度减 20。

#### 第 98~119 行：左上角调试信息

| 行 | 代码 | 解释 |
|---|---|---|
| 99-105 | `p=(x,y,z) m` | 估计位置。 |
| 106-112 | `v=(x,y,z) m/s` | 估计速度。 |
| 113-119 | `reproj=%.2f px` | PnP 重投影误差。 |

#### 第 121~139 行：写命令、显示、按键

| 行 | 代码 | 解释 |
|---|---|---|
| 121 | `if (interrupted) break;` | 收到信号就退出。 |
| 122 | `devices.write(command);` | 把命令发回仿真器/电控。 |
| 124 | `if (input && devices.config.display)` | 有帧且配置允许显示。 |
| 125 | `cv::imshow("RoboMaster training", input->image);` | 显示图像。 |
| 126 | `const int key = cv::waitKey(1);` | 等 1 ms，读键盘。 |
| 128-134 | `[` / `]` 调整 `prediction_horizon` | 步长 50 ms，范围 0.05~1.0。 |
| 135 | `if (key == 27 || key == 'q') break;` | Esc/ q 退出。 |
| 139 | `devices.close();` | 释放 ROS 资源。 |

**语法点**：
- `std::clamp(x, lo, hi)`：把 x 限制在 [lo, hi]；
- `cv::waitKey(1)` 返回按键 ASCII；没有按键返回 -1；
- `27` 是 Esc 的 ASCII。

#### 常见错误

- `points[0]` 在空 vector 上访问：先确保 `armors` 非空；
- 忘记 `*target`：类型不匹配；
- `cv::Scalar` 顺序写成 RGB：颜色不对；
- 预测框在目标丢失后还画：`has_prediction` 已被 `mark_missed` 清掉；
- 忘记 `devices.close()`：ROS 资源不释放。

#### 检查点

- 能说出主循环的七个步骤；
- 能解释 `optional<Target>` 的 `if (target)` 和 `*target`；
- 能解释预测框和当前框的颜色/位置；
- 能解释 `[` / `]` 如何改变 n。

## 9.11 文件：`CMakeLists.txt`

**这一文件的作用**：构建配置

**完整代码（带源文件行号）**：

```cmake
   1 | cmake_minimum_required(VERSION 3.16)
   2 | project(hnurmvision_training LANGUAGES CXX)
   3 | set(CMAKE_CXX_STANDARD 17)
   4 | set(CMAKE_CXX_STANDARD_REQUIRED ON)
   5 | find_package(ament_cmake REQUIRED)
   6 | find_package(rclcpp REQUIRED)
   7 | find_package(sensor_msgs REQUIRED)
   8 | find_package(hnurm_interfaces REQUIRED)
   9 | find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui calib3d)
  10 | find_package(Eigen3 REQUIRED)
  11 | find_package(yaml-cpp REQUIRED)
  12 | add_library(training_io io/config.cpp)
  13 | target_include_directories(training_io PUBLIC include io ${OpenCV_INCLUDE_DIRS})
  14 | target_link_libraries(training_io Eigen3::Eigen yaml-cpp ${OpenCV_LIBS})
  15 | ament_target_dependencies(training_io rclcpp sensor_msgs hnurm_interfaces)
  16 | target_compile_options(training_io PRIVATE -Wall -Wextra -Wpedantic)
  17 | add_library(training_lessons lessons/lesson02_io.cpp
  18 |  lessons/lesson03_detection.cpp lessons/lesson04_tracking.cpp
  19 |  lessons/lesson05_aiming.cpp)
  20 | target_link_libraries(training_lessons PUBLIC training_io)
  21 | target_compile_options(training_lessons PRIVATE -Wall -Wextra -Wpedantic)
  22 | add_executable(training src/main.cpp)
  23 | target_link_libraries(training PRIVATE training_lessons)
```

### 9.11 逐句讲解：`CMakeLists.txt`

#### 命名翻译

| 名字 | 拆词 | 中文意思 |
|---|---|---|
| `cmake_minimum_required` | minimum + required | 最低 CMake 版本 |
| `project` | — | 工程名 |
| `CMAKE_CXX_STANDARD` | C++ standard | C++ 标准版本 |
| `find_package` | find + package | 找依赖包 |
| `add_library` | add + library | 生成库 |
| `target_include_directories` | include + directories | 头文件目录 |
| `target_link_libraries` | link + libraries | 链接库 |
| `ament_target_dependencies` | ament + dependencies | ROS2 依赖 |
| `add_executable` | add + executable | 生成可执行文件 |
| `target_compile_options` | compile + options | 编译选项 |

#### 逐句讲解

| 行 | 代码 | 解释 |
|---|---|---|
| 1 | `cmake_minimum_required(VERSION 3.16)` | 最低 CMake 3.16。 |
| 2 | `project(hnurmvision_training LANGUAGES CXX)` | 工程名，只编 C++。 |
| 3-4 | `CMAKE_CXX_STANDARD 17` / `REQUIRED` | 用 C++17，必须支持。 |
| 5 | `find_package(ament_cmake REQUIRED)` | ROS2 构建基础。 |
| 6-8 | `rclcpp`、`sensor_msgs`、`hnurm_interfaces` | ROS2 客户端、图像消息、自定义消息。 |
| 9 | `find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui calib3d)` | OpenCV 四个模块。 |
| 10-11 | `Eigen3`、`yaml-cpp` | 矩阵/四元数、YAML。 |
| 12-15 | `training_io` | 配置 + ROS 基础库；`config.cpp`；include 目录；链接。 |
| 16 | `ament_target_dependencies(training_io rclcpp sensor_msgs hnurm_interfaces)` | 把 ROS2 依赖加到 target。 |
| 17 | `target_compile_options(training_io PRIVATE -Wall -Wextra -Wpedantic)` | 打开警告。 |
| 18-20 | `training_lessons` | 四讲实现；链接 `training_io`。 |
| 21 | 警告选项 | 同上。 |
| 22-23 | `add_executable(training src/main.cpp)` + 链接 | 主程序。 |

**为什么分三个 target**：
`training_io` 只依赖配置/ROS；`training_lessons` 依赖 IO；`main` 只依赖 lessons。
改一讲不会重编无关部分，依赖关系也清楚。

**为什么有 `-Wall -Wextra -Wpedantic`**：让编译器帮你找未使用参数、
类型不匹配、隐式转换等问题；前四讲要求无警告。

## 9.12 文件：`configs/simulation.yaml`

**这一文件的作用**：运行配置

**完整代码（带源文件行号）**：

```yaml
   1 | # 只需要修改显示、发射许可和相机标定。
   2 | display: true
   3 | allow_fire: false
   4 | 
   5 | # 仿真环境下的相机内参
   6 | camera_matrix: [1303.6753236814714, 0.0, 720.0,
   7 |                 0.0, 1303.6753236814714, 540.0,
   8 |                 0.0, 0.0, 1.0]
   9 | distort_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]
  10 | 
  11 | # 相机光学坐标系到云台坐标系：p_gimbal = R * p_camera + t。
  12 | # vehicle.glb 中相机/枪口固定仰角为 25°。
  13 | R_camera2gimbal: [0.0, 0.4226182617, 0.9063077870,
  14 |                   -1.0, 0.0, 0.0,
  15 |                   0.0, -0.9063077870, 0.4226182617]
  16 | # 相机光心在云台系中的位置（m）：前 0.060、左 0.002、上 0.196。
  17 | # 这个值来自 vehicle.glb 的 CAM_DIRECTION 节点（模型系 (-0.002, 0.196, -0.060)）
  18 | # 和 TF 的 camera_link 平移；忽略它会让静止靶位置误差达到约 0.2 m。
  19 | t_camera2gimbal: [0.060, 0.002, 0.196]
```

### 9.12 逐句讲解：`configs/simulation.yaml`

#### 命名翻译

| 键 | 拆词 | 中文意思 |
|---|---|---|
| `display` | — | 是否显示窗口 |
| `allow_fire` | allow + fire | 是否允许开火 |
| `camera_matrix` | camera + matrix | 相机内参 |
| `distort_coeffs` | distortion + coefficients | 畸变系数 |
| `R_camera2gimbal` | R + camera + to + gimbal | 相机到云台旋转 |
| `t_camera2gimbal` | t + camera + to + gimbal | 相机到云台平移 |

#### 逐句讲解

| 行 | 内容 | 解释 |
|---|---|---|
| 2 | `display: true` | 打开培训窗口。 |
| 3 | `allow_fire: false` | 默认不允许开火，安全。 |
| 6-8 | `camera_matrix: [1303.675..., 0, 720, 0, 1303.675..., 540, 0,0,1]` | `fx=1303.675`、`cx=720`、`fy=1303.675`、`cy=540`；图像 1440×1080，光心在中心。 |
| 9 | `distort_coeffs: [0,0,0,0,0]` | 仿真无畸变；实车要标定。 |
| 13-15 | `R_camera2gimbal` | 相机上仰 25° 的旋转；每行 3 个数，共 3 行。 |
| 16-19 | `t_camera2gimbal: [0.060,0.002,0.196]` | 相机在云台前 0.060 m、左 0.002 m、上 0.196 m。 |

**为什么内参是这组数**：仿真器相机 FOV/分辨率固定；实车要用标定板重新标。
**为什么 R 里有 0.4226/0.9063**：这是 `sin25°`/`cos25°`；
相机相对云台上仰 25°。
**为什么 t 不是 0**：相机装在云台前方/上方；忽略会让静止靶位置差约 0.2 m。

#### 怎么改配置

- 只想关窗口：`display: false`；
- 想允许开火：`allow_fire: true`（仍受第五讲 `command.shoot` 门控）；
- 换相机：重新标定 `camera_matrix`/`distort_coeffs`；
- 换安装：重新标定 `R_camera2gimbal`/`t_camera2gimbal`。

#### 检查点

- 能说出 `fx/fy/cx/cy` 各是什么；
- 能解释 `R_camera2gimbal` 为什么有 25°；
- 能解释 `t_camera2gimbal` 的三个分量方向。

### 9.13 运行脚本（完整代码）

#### `scripts/build_training.sh`

```bash
#!/usr/bin/env bash
set -eo pipefail
REPO_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SIM_ROOT="$REPO_ROOT/simulation"
source /opt/ros/humble/setup.bash
cd "$SIM_ROOT"
colcon --log-base log build --base-paths ros2 --build-base build_interfaces --install-base install_interfaces --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source "$SIM_ROOT/install_interfaces/setup.bash"
cmake -S "$REPO_ROOT" -B "$REPO_ROOT/build" -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$REPO_ROOT/build" -j2
```

| 行 | 解释 |
|---|---|
| `set -eo pipefail` | 出错就停；管道中任一命令失败也算失败。 |
| `REPO_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)` | 不管从哪里执行，都定位到仓库根目录。 |
| `source /opt/ros/humble/setup.bash` | 加载 ROS2 环境。 |
| `colcon ...` | 先编译 `hnurm_interfaces` 消息包。 |
| `source .../install_interfaces/setup.bash` | 让 CMake 找到刚生成的消息。 |
| `cmake -S ... -B ...` | 配置主工程，Release。 |
| `cmake --build ... -j2` | 编译，2 个并行任务。 |

#### `scripts/run_simulator.sh`

```bash
#!/usr/bin/env bash
set -eo pipefail
REPO_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SIM_ROOT="$REPO_ROOT/simulation"
source /opt/ros/humble/setup.bash
source "$SIM_ROOT/install_interfaces/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89}
export WINIT_UNIX_BACKEND=${WINIT_UNIX_BACKEND:-x11}
if [[ "$WINIT_UNIX_BACKEND" == x11 ]]; then
    unset WAYLAND_DISPLAY WAYLAND_SOCKET
fi
export RUST_LOG="${RUST_LOG:-warn},daedalus::training=info"
export BEVY_ASSET_ROOT="$SIM_ROOT/simulator"
export LD_LIBRARY_PATH="$SIM_ROOT/simulator/bin/lib:${LD_LIBRARY_PATH:-}"
cd "$SIM_ROOT/simulator"
exec ./bin/daedalus
```

| 行 | 解释 |
|---|---|
| `ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89}` | 没设置就用 89；两个终端必须一致。 |
| `WINIT_UNIX_BACKEND=x11` | 指定 X11 窗口后端。 |
| `unset WAYLAND_DISPLAY...` | 防止 winit 误选 Wayland。 |
| `RUST_LOG=...,daedalus::training=info` | 每秒打印训练靶位置，调试用。 |
| `BEVY_ASSET_ROOT` | 告诉 Bevy 去哪里找 `assets/`。 |
| `LD_LIBRARY_PATH` | 找仿真器的动态库。 |
| `exec ./bin/daedalus` | 用仿真器进程替换当前 shell。 |

#### `scripts/run_training.sh`

```bash
#!/usr/bin/env bash
set -eo pipefail
REPO_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SIM_ROOT="$REPO_ROOT/simulation"
source /opt/ros/humble/setup.bash
source "$SIM_ROOT/install_interfaces/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89}
cd "$REPO_ROOT"
exec ./build/training configs/simulation.yaml
```

| 行 | 解释 |
|---|---|
| `source ...` | 加载 ROS2 和消息环境。 |
| `ROS_DOMAIN_ID` | 和仿真器一致。 |
| `exec ./build/training ...` | 用培训程序替换当前 shell；参数是配置文件。 |

**为什么三个脚本都要 `source`**：每个新终端都是独立环境；
不 source 就找不到 ROS2/消息/库。

### 9.14 真值脚本：`scripts/show_ground_truth.py`

这个脚本不是前四讲算法的一部分，但第四讲验收要用它看 TF 真值。

```python
#!/usr/bin/env python3
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

M = np.array([[0.0, 0.0, -1.0],
              [-1.0, 0.0, 0.0],
              [0.0, 1.0, 0.0]])
D = np.array([[1.0, 0.0, 0.0],
              [0.0, 0.0, -1.0],
              [0.0, 1.0, 0.0]])
D_MT = D @ M.T


class GroundTruth(Node):
    def __init__(self):
        super().__init__('lesson04_ground_truth')
        self.last_print = 0.0
        self.create_subscription(TFMessage, '/tf', self.on_tf, 10)

    def on_tf(self, msg):
        now = time.time()
        if now - self.last_print < 0.5:
            return

        frames = {t.child_frame_id: t.transform.translation
                  for t in msg.transforms}
        if 'odom' not in frames:
            return
        gimbal = np.array([frames['odom'].x, frames['odom'].y, frames['odom'].z])

        best = None
        for name, tr in frames.items():
            if not name.startswith('armor_'):
                continue
            p = np.array([tr.x, tr.y, tr.z])
            rel = p - gimbal
            r = float(np.linalg.norm(rel))
            if 0.5 <= r <= 5.0:
                if best is None or r < best[0]:
                    best = (r, name, rel)

        if best is None:
            return
        r, name, rel = best
        p_world = D_MT @ rel
        print(f'[gt] {name} p_world_gt=({p_world[0]:.3f}, '
              f'{p_world[1]:.3f}, {p_world[2]:.3f}) m range={r:.3f}',
              flush=True)
        self.last_print = now


def main():
    rclpy.init()
    node = GroundTruth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

| 代码 | 解释 |
|---|---|
| `M` | 仿真器 map 系 → ROS map 系的换基矩阵（来自仿真器 `M_ALIGN_MAT3`）。 |
| `D` | 仿真器 map → 讲义世界系。 |
| `D_MT = D @ M.T` | 合成：ROS map → 讲义世界系。 |
| `create_subscription(TFMessage, '/tf', ...)` | 订阅所有 TF。 |
| `frames = {child_frame_id: translation}` | 把一条消息里的所有 frame 做成字典。 |
| `if 'odom' not in frames: return` | 没有云台位置就跳过。 |
| `gimbal = ...` | 云台在 ROS map 里的位置。 |
| `for name ... startswith('armor_')` | 只看装甲板 frame。 |
| `0.5 <= r <= 5.0` | 排除自身装甲（<0.5 m）和停放的靶（>5 m）。 |
| `best = 最近的一块` | 当前可见目标。 |
| `p_world = D_MT @ rel` | ROS 相对向量 → 讲义世界系。 |
| `print(..., flush=True)` | 立即输出，方便管道/录屏。 |

**怎么运行**：

```bash
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
export ROS_DOMAIN_ID=89
python3 scripts/show_ground_truth.py
```

输出示例：

```text
[gt] armor_4 p_world_gt=(2.780, 0.000, -0.066) m range=2.781
```

**注意**：装甲 ID 每次启动可能变化；脚本选“最近的装甲板”，不要写死 `armor_4`。

# 结语

你不需要一次记住所有语法。你需要的是：

1. 知道每一层输入输出是什么；
2. 知道每一步的预期数字；
3. 出错时能定位到哪一层；
4. 能用自己的话解释为什么这么写。

做到这四点，代码就是你写出来的，而不是抄出来的。
