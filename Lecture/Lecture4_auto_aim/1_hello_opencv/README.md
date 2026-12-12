# OpenCV 和 YOLOv5 视频例程

前两个例程介绍图片读取、显示和绘制，`yolov5_video` 在此基础上读取视频并识别装甲板

## 1 准备 OpenVINO

除了 OpenCV，还需要 OpenVINO C++ Runtime，如果本机已经准备了教程用的隔离运行库，可直接设置：

```bash
export OpenVINO_DIR="$HOME/.local/opt/rm-tutorial-openvino-2025.4.0/openvino/cmake"
```

如果这个目录不存在，可以在 Ubuntu 上使用下面的独立虚拟环境安装，不会修改系统 Python 环境：

```bash
sudo apt install python3-venv
python3 -m venv ~/.venvs/rm-openvino
source ~/.venvs/rm-openvino/bin/activate
python -m pip install openvino==2025.4.0
export OpenVINO_DIR="$(python -c 'import pathlib, openvino; print(pathlib.Path(openvino.__file__).parent / "cmake")')"
```

如果已经安装 OpenVINO，也可以将 `OpenVINO_DIR` 设置为包含 `OpenVINOConfig.cmake` 的目录

## 2 编译并运行

在当前目录执行：

```bash
cmake -S . -B build/yolov5 -DOpenVINO_DIR="$OpenVINO_DIR"
cmake --build build/yolov5 --target yolov5_video -j2

./build/yolov5/yolov5_video \
  ../2_hello_solver/reference/class/assets/yolov5.xml \
  ../2_hello_solver/reference/class/assets/video.avi
```

需要图形桌面，按 `q` 或 `Esc` 退出，按空格暂停，再按任意键继续

这里直接使用参考目录里的模型和视频，不复制大文件，模型的 `.xml` 和 `.bin` 必须放在一起

## 3 阅读代码

1. `src/yolov5_video.cpp` 使用 `VideoCapture` 逐帧读取视频，调用检测器并显示结果
2. `src/armor_detector.cpp` 等比例缩放图像、运行模型、筛选结果并用 NMS 去除重复框
3. 窗口中的绿色框是检测范围，黄色点是模型输出的灯条端点，紫色数字显示点序
4. 四点顺序为左上、右上、右下、左下，后续 PnP 的三维点必须按同一顺序排列

这是参考项目训练的**装甲板关键点模型**，输出格式不同于普通只输出矩形框的 YOLOv5，不要直接替换成普通 YOLOv5 模型，也不能把矩形框的四个角当成装甲板真实角点

下一步见 [PnP 例程](../2_hello_solver/README.md)
