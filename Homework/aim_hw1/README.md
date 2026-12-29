# Aim T1 课后作业：相机去畸变 & YOLO × 传统混合装甲板角点精修

本次作业承接 **Aim T1（OpenCV 基础、传统/YOLO-Pose 装甲板识别、工业相机成像与内参标定）**，无需实体相机即可在虚拟机里直接运行，拆成两个独立可执行程序，分别巩固 **离线标定与去畸变** 和 **RM 自瞄实战经典混合检测管线（YOLO 粗定位 ROI + 传统灯条端点精修）**。

---

## 目录结构

| 文件 | 作用 |
| --- | --- |
| `CMakeLists.txt` | 一键构建 `calib_task` 与 `hybrid_task`（直接复用 `Lecture/Aim_L1/2_hello_detector/yolo_detector/` 的 OpenVINO 封装） |
| `assets/calib_imgs/` | 10 张带明显桶形畸变的 9×7 棋盘格标定图（8×6 内角点，每格 25 mm） |
| `config/camera.yaml` | 对应 `video.avi` 的相机内参矩阵 `K` 与畸变系数 `D` |
| `src/calib_task.cpp` | **Part 1 作业骨架**（补全 `Task 01 ~ Task 03`） |
| `src/hybrid_task.cpp` | **Part 2 作业骨架**（补全 `Task 01 ~ Task 04`） |
| `output/` | 运行产物输出目录（`undistort_compare.png`、可选录屏等） |

---

## 构建与运行

前置依赖与课堂 `Lecture/Aim_L1/` 完全相同（OpenCV 4 + OpenVINO Runtime）：

```bash
cd ~/tuto/Homework/aim_hw1
cmake -B build && cmake --build build -j

# Part 1：离线棋盘格标定与去畸变对比
./build/calib_task                 # 弹窗查看原图 vs 去畸变对比，并保存 output/undistort_compare.png
./build/calib_task --no-gui        # 无界面运行并打印自动验收结果

# Part 2：实时去畸变 + YOLO 粗定位 + 传统 ROI 灯条角点精修
./build/hybrid_task                # 弹窗实时查看（按 q 或 ESC 退出）
./build/hybrid_task --no-gui       # 无界面跑完前 300 帧并打印自动验收统计
./build/hybrid_task --save output/my_demo.mp4 --no-gui --max-frames 300
```

> 注意：请在 `Homework/aim_hw1/` 目录下直接执行 `./build/calib_task` / `./build/hybrid_task`（程序内部使用相对路径读取 `assets/`、`config/` 与 `../../Lecture/Aim_L1/2_hello_detector/assets/`）。

---

## 任务清单与验收标准

### Part 1：离线棋盘格标定与去畸变（`src/calib_task.cpp`）

打开 `src/calib_task.cpp`，依次补全 3 处 `TODO(student)`：

1. **`Task 01`（棋盘格内角点检测与亚像素精修）**：读取 10 张 `calib_00.png ~ calib_09.png`，调用 `cv::findChessboardCorners`（`8×6`）与 `cv::cornerSubPix` 提取高精度角点。
2. **`Task 02`（反解内参 `K` 与畸变 `D`）**：调用 `cv::calibrateCamera` 求解相机内参矩阵 `K`、畸变系数 `D` 与 RMS 重投影误差。
3. **`Task 03`（图像去畸变）**：调用 `cv::undistort(sample_distorted, undistorted, K, D)` 生成去畸变图，输出左右拼接对比图 `output/undistort_compare.png`。

**Part 1 验收**：所有 5 项自动检查打印 `[PASS]`（10/10 张检出、`RMS < 0.5 px`、`fx/fy/k1` 与真值一致、去畸变生效），且对比图右侧弯曲的棋盘格边缘拉直。

### Part 2：去畸变 + YOLO ROI 传统灯条端点精修（`src/hybrid_task.cpp`）

为什么实战里常常把两者结合？YOLO-Pose 抗光照变化、远距离和大 Roll 倾角极强，但在大 Yaw/Pitch 偏角下角点常有几像素偏移；而传统方法在整图跑容易进杂光，但在 YOLO 框出的局部 ROI 里却能死死咬住发光灯条的真实端点。打开 `src/hybrid_task.cpp`，依次补全 4 处 `TODO(student)`：

1. **`Task 01`（视频逐帧去畸变）**：从 `config/camera.yaml` 读入 `K, D`，在主循环中调用 `cv::undistort(raw, undist, K, D)` 对每帧做去畸变。
2. **`Task 02`（安全 ROI 裁剪）**：围绕 YOLO 输出的 4 角点适当外扩边界，并用 `& cv::Rect(0, 0, w, h)` 截断防越界。
3. **`Task 03`（ROI 内自适应阈值 + 灯条精修 + 失败兜底）**：
   - 在局部 ROI 灰度图上用局部最大亮度比例自适应设阈值（解决全图固定阈值远近失效问题）；
   - 通过 `cv::findContours` + `cv::minAreaRect` 提取候选灯条上下端点，分别匹配离 YOLO 左右灯条中心最近的合格灯条；
   - 按 **`0 左上 → 1 右上 → 2 右下 → 3 左下`** 输出精修 4 点；若局部精修失败（如遮挡/过暗），自动回退保留 YOLO 原始 4 点。
4. **`Task 04`（对比绘制 + 4× 局部放大镜）**：同屏画出 YOLO 原始黄框与精修绿框，并在画面右上角叠加主目标的局部放大视窗，肉眼对比精修效果。

**Part 2 验收**：`./build/hybrid_task --no-gui` 全部 4 项检查打印 `[PASS]`（去畸变生效、YOLO 检出正常、ROI 精修成功率 `≥ 70%`、平均角点修正量在合理区间），且弹窗右上角放大镜能清晰看到绿框紧贴灯条端点。

---

## Bonus（可选进阶）

- **Bonus 1（高速查表去畸变提速）**：在视频流高频场景下，`cv::undistort` 每帧都会重算整张图的映射表；将 `Task 01` 改为循环外预计算 `cv::initUndistortRectifyMap` + 循环内每帧 `cv::remap`，并对比优化前后的单帧去畸变耗时。
- **Bonus 2（真机海康标定）**：前往实验室连接海康 USB3 工业相机，使用 `ros2 run camera_calibration cameracalibrator` 实拍棋盘格标定出真实内参 `K, D`，填入 `config/camera.yaml` 并结合 `Lecture/Aim_L1/3_hello_camera/` 跑通实拍去畸变与混合检测。
- **Bonus 3（ROS 2 识别节点封装）**：结合 Tutorial 2 的 OOP 节点与 `cv_bridge`，将你的混合检测器封装为订阅 `/image_raw`、发布可视化调试图 `/detector/debug_image` 的 ROS 2 节点。
