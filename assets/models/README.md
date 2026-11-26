# 装甲板检测模型

> **状态：实验材料，当前 lesson03 不使用。**
> 这份 YOLO26n-Pose 模型在训练/验证集上指标正常，但在仿真器实时画面里出现
> 类别在 B3/BS 之间跳动、置信度低（约 0.10–0.56）、漏检和误检。第三讲已回退到
> 传统视觉 + 旋转矩形外侧角点。保留本目录和转换脚本，作为神经网络实验记录。

`armor_pose_opencv.onnx` 是第三讲神经网络实验版本曾使用的 YOLO26n-Pose
模型，直接从训练产物 `best_opset12.onnx` 转换而来。

## 来源

- 训练项目：`~/robomaster-yolo-pose`
- 原始权重：`training_artifacts/weights/best.pt`（或 `deliverables/training/best.pt`）
- 原始导出：`best_opset12.onnx`
- 训练配置：`imgsz=640`，4 个关键点，14 个类别

模型来自 Ultralytics YOLO26，遵循其 AGPL-3.0 许可，仅用于课程学习与仿真验证。

## 输入输出

| 项目 | 内容 |
|---|---|
| 输入 | `float32[1, 3, 640, 640]`，RGB，`0..1` |
| 预处理 | letterbox 到 640×640，空白填 `114`，BGR→RGB |
| 输出 | `float32[1, 26, 8400]` |
| 行 0–3 | 框参数（本实现不使用） |
| 行 4–17 | 14 个类别分数（sigmoid，`0..1`） |
| 行 18–25 | 4 个关键点 `(x, y)`，共 8 个数，单位是 640×640 图像中的像素 |
| 关键点顺序 | 左上、左下、右下、右上 |

`Armor::corners` 要求左上、右上、右下、左下，因此 C++ 中按
`[0, 3, 2, 1]` 重排。

类别编号：

```text
0 B1   1 B2   2 B3   3 B4   4 B5   5 BO   6 BS
7 R1   8 R2   9 R3  10 R4  11 R5  12 RO  13 RS
```

B1/R1 是英雄大装甲；B2–B5/R2–R5 是步兵小装甲。BO/RO/BS/RS 的大小
装甲属性需要按实际规则再确认。

## 为什么要转换

系统 OpenCV 是 4.5.4，直接加载 Ultralytics 导出的 ONNX 会遇到两个问题：

1. YOLO26 attention 里有 3 输出 `Split`，OpenCV 4.5.4 的 ONNX importer
   不支持；转换成等价的 `Slice` 后可以导入。
2. 框解码头里有两个 3D/4D 广播的 `Mul`，OpenCV 4.5.4 在 forward 时会
   在 shape 推导处断言失败；把常量物化成与输出同形状后可以通过。

转换脚本：

```bash
python3 scripts/convert_armor_pose_onnx.py \
  <path-to-best_opset12.onnx> \
  assets/models/armor_pose_opencv.onnx
```

脚本需要 `onnx` 和 `numpy`；可以直接使用训练项目的虚拟环境：

```bash
~/robomaster-yolo-pose/.venv/bin/python \
  scripts/convert_armor_pose_onnx.py \
  ~/robomaster-yolo-pose/reference/yolo26_pose_rmvision/runs/pose/my_full_run/weights/best_opset12.onnx \
  assets/models/armor_pose_opencv.onnx
```

## 已做的验证

- OpenCV 4.5.4 能加载并 forward；输出 `[1, 26, 8400]`。
- 与 ONNX Runtime 对比：类别分数最大误差约 `1.5e-6`，关键点最大误差
  约 `0.0007 px`。
- 框的 4 行在 OpenCV 4.5.4 下与 ONNX Runtime 不一致，因此 C++ 代码
  不使用它们，而是用四个关键点重建 NMS 用的框。
- 在 20 张验证集图片上，匹配到的关键点平均角点误差约 `4.6 px`，中位数
  约 `2.6 px`（含少量漏检/低置信样本，仅作量级参考）。
- 仿真器实时画面（1440×1080）能检出装甲板，例如一帧 B3、置信度约
  `0.83`。

## 实验使用方式（当前未启用）

默认路径：

```text
assets/models/armor_pose_opencv.onnx
```

也可以设置环境变量覆盖：

```bash
export ARMOR_POSE_MODEL=/absolute/path/to/armor_pose_opencv.onnx
```

模型文件较大（约 11 MB），但只加载一次；`lesson03_detection` 每帧只做
前向推理和 NMS。
