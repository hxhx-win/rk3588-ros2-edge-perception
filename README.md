# 基于 RK3588 与 ROS2 的机器人端侧视觉感知部署系统

## 1. 项目定位

项目目标是基于 RK3588 构建机器人端侧视觉感知部署系统，完成从摄像头或视频流输入、RKNN NPU 推理、ROS2 感知节点封装，到 RViz2 / MoveIt2 / NERO 仿真链路对接的完整闭环。

核心链路：

```text
Camera / RTSP / Video
        ↓
RK3588 端侧视频采集
        ↓
RGA / OpenCV 预处理
        ↓
RKNN YOLO 推理
        ↓
ROS2 topic 发布检测结果
        ↓
RViz2 / MoveIt2 / NERO 仿真链路消费检测结果
        ↓
可选：RTSP 低延迟回传 / 目标跟随 / 抓取目标点生成
```

项目重点不是完整实机抓取，而是证明以下能力：

- RK3588 端侧 AI 部署能力
- RKNN 模型转换与板端推理能力
- C++ 视频推理 pipeline 设计能力
- ROS2 机器人感知节点封装能力
- 检测结果到机器人规划输入的接口设计能力
- 端侧性能统计与优化能力

---

## 2. 最终项目成果

最终需要产出：

1. RK3588 上运行的 YOLO RKNN 推理程序
2. ROS2 Humble 感知节点 `rknn_yolo_node`
3. 支持 USB Camera / 视频文件 / RTSP 输入
4. 发布 `/detections` 检测结果 topic
5. 发布 `/debug_image` 可视化图像 topic
6. 发布 `/perception/perf` 性能统计 topic
7. RViz2 可视化检测结果
8. 可选接入 NERO MoveIt2 仿真，生成目标位姿
9. 可选接入 RTSP 推流，远程查看端侧视觉结果
10. README、架构图、部署文档、性能报告、演示视频

---

## 3. 推荐开源底座与参考资料

### 3.1 RKNN 官方工具链

仓库：<https://github.com/airockchip/rknn-toolkit2>

用途：

- ONNX 转 RKNN
- INT8 / FP16 量化
- `eval_perf` 性能评估
- `eval_memory` 内存评估
- RKNN C API 推理
- RKNN Lite2 Python API 推理

这是 RK3588 NPU 部署的主线工具链。

### 3.2 rknn_model_zoo

仓库：<https://github.com/airockchip/rknn_model_zoo>

用途：

- 官方模型样例
- YOLOv8 / YOLO11 / OCR / RetinaFace 等模型部署参考
- Python API 与 C API 推理流程
- 模型导出与转换流程参考

优先关注：

```text
examples/yolov8
examples/yolo11
examples/ppocr
examples/retinaface
```

### 3.3 kaylorchen/rk3588-yolo-demo

仓库：<https://github.com/kaylorchen/rk3588-yolo-demo>

用途：

- 作为主要二次开发底座
- RK3588 + YOLOv8 + C++ 多线程推理 demo
- 支持摄像头与视频文件输入

计划改造方向：

- 封装为 ROS2 节点
- 增加 detection topic
- 增加 debug image topic
- 增加 FPS / latency 性能统计
- 增加配置文件与 launch 文件

### 3.4 yuunnn-w/rknn-cpp-yolo

仓库：<https://github.com/yuunnn-w/rknn-cpp-yolo>

用途：

- 参考 YOLOv11 + RKNN C++ 部署
- 参考 RGA 硬件预处理
- 参考 C++ 工程结构与性能优化方式

适合作为第二阶段优化参考，不一定作为主仓库。

### 3.5 mgonzs13/yolo_ros

仓库：<https://github.com/mgonzs13/yolo_ros>

用途：

- 参考 ROS2 YOLO wrapper 的 topic 设计
- 参考 detection、debug image、tracking 等接口组织方式

本项目不直接使用其推理后端，而是将其 ROS2 接口设计思路迁移到 RK3588 RKNN 推理后端。

### 3.6 AgileX / NERO 资料

AgileX GitHub：<https://github.com/agilexrobotics>

NERO + MoveIt2 教程：<https://discourse.openrobotics.org/t/control-nero-s-7-dof-effortlessly-with-moveit-2-part-i/53123>

用途：

- NERO 机械臂 URDF / SDK / ROS package 参考
- MoveIt2 仿真规划链路参考
- 后续实机控制与夹爪控制参考

前期不依赖真实机械臂，只需要完成 MoveIt2 / RViz2 仿真闭环。

### 3.7 ROS2 Humble 官方资料

ROS2 Humble 文档：<https://docs.ros.org/en/humble/Installation.html>

建议使用：

```text
Ubuntu 22.04 + ROS2 Humble
```

### 3.8 Rockchip MPP / RGA / 推流参考

MPP 仓库：<https://github.com/rockchip-linux/mpp>

ffmpeg-rockchip：<https://github.com/nyanmisaka/ffmpeg-rockchip>

用途：

- 后期扩展 MPP 硬件编码
- 后期扩展 RTSP 低延迟回传
- 参考 RGA / MPP 硬件链路

推流不是第一阶段主线，优先级低于 RKNN + ROS2 感知节点。

---

## 4. 总体架构

```text
┌─────────────────────────────────────────────┐
│                  Camera Input                │
│ USB Camera / RTSP / Video File / ROS Image   │
└─────────────────────┬───────────────────────┘
                      │
                      ▼
┌─────────────────────────────────────────────┐
│              Capture Module                  │
│ OpenCV / GStreamer / V4L2                    │
└─────────────────────┬───────────────────────┘
                      │
                      ▼
┌─────────────────────────────────────────────┐
│             Preprocess Module                │
│ resize / letterbox / color convert           │
│ first: OpenCV                                │
│ later: RGA                                   │
└─────────────────────┬───────────────────────┘
                      │
                      ▼
┌─────────────────────────────────────────────┐
│              RKNN Inference                  │
│ YOLOv8 / YOLO11                              │
│ RKNN Runtime C API                           │
└─────────────────────┬───────────────────────┘
                      │
                      ▼
┌─────────────────────────────────────────────┐
│             Postprocess Module               │
│ decode / NMS / bbox mapping                  │
└─────────────────────┬───────────────────────┘
                      │
                      ▼
┌─────────────────────────────────────────────┐
│                ROS2 Wrapper                  │
│ /detections                                  │
│ /debug_image                                 │
│ /target_pose                                 │
│ /perception/perf                             │
└─────────────────────┬───────────────────────┘
                      │
                      ▼
┌─────────────────────────────────────────────┐
│             Robot Application                │
│ RViz2 / MoveIt2 / NERO Simulation            │
│ optional: target following / grasp target    │
└─────────────────────────────────────────────┘
```

---

## 5. 所需硬件

### 5.1 最小必备硬件

1. RK3588 / RK3588S 开发板  
   推荐 16GB 内存起步，预算允许则选择 32GB。

2. 主动散热  
   RK3588 长时间运行 NPU 推理时需要关注温度，建议风扇 + 散热片。

3. 稳定电源  
   按开发板规格选择，避免摄像头、NPU、NVMe 同时工作时掉电。

4. USB 摄像头  
   推荐 USB3.0 UVC 摄像头，前期优先使用普通 USB 摄像头降低调试难度。

5. NVMe SSD  
   推荐 512GB 起，用于系统、模型、日志、视频测试数据。

6. 网线 / 千兆交换机  
   用于 SSH、ROS2 多机通信、RTSP 测试。

7. USB 串口模块  
   用于系统启动失败、网络异常、内核日志排查。

### 5.2 推荐硬件

1. RK3588 16GB / 32GB 板卡  
   可选 Rock 5B、Orange Pi 5 Plus、Firefly RK3588 系列。

2. USB3 工业相机或普通 UVC 摄像头

3. MIPI 摄像头，可选  
   后期更贴近真实产品，但前期调试成本高，不建议第一阶段使用。

4. 深度相机，可选  
   RealSense / Orbbec，用于 2D bbox 到 3D pose 的目标定位。

5. NERO 机械臂，可选  
   前期不需要真实机械臂，后期做实机闭环再使用。

6. x86 Ubuntu 开发机  
   用于模型转换、ROS2 可视化、MoveIt2 仿真。

### 5.3 是否需要真实机械臂

前期不需要。

前期主要验证：

- RK3588 端侧视觉部署能力
- ROS2 感知节点封装能力
- 检测结果接入机器人软件栈能力
- 性能优化和工程化能力

真实 NERO 机械臂主要用于后期验证：

- 手眼标定
- 真实抓取误差
- MoveIt2 轨迹执行
- 夹爪控制
- 安全限位
- 碰撞风险

秋招项目第一版做到 RK3588 + ROS2 + MoveIt2 仿真闭环即可。

---

## 6. 软件环境

### 6.1 PC 开发机

建议环境：

```text
OS: Ubuntu 22.04
ROS2: Humble
Python: 3.10
C++: C++14 / C++17
Build: CMake + colcon
```

模型工具：

```text
RKNN-Toolkit2
PyTorch
ONNX
onnxsim
Netron
```

机器人工具：

```text
MoveIt2
RViz2
xacro
robot_state_publisher
tf2
```

PC 主要负责：

- ONNX 导出
- RKNN 转换
- 模型精度验证
- ROS2 package 编译
- RViz2 可视化
- MoveIt2 仿真

### 6.2 RK3588 板端

建议环境：

```text
OS: Ubuntu 22.04 / Debian 11 / vendor Linux
Runtime:
  - rknpu2
  - RKNN Runtime
  - RKNN Toolkit Lite2，可选
  - librga
  - mpp，可选
  - OpenCV
  - GStreamer，可选
  - ROS2 Humble，推荐
Build:
  - gcc / g++
  - cmake
  - colcon
  - make
  - pkg-config
Debug:
  - ssh
  - htop
  - perf
  - dmesg
  - journalctl
```

板端主要负责：

- 摄像头采集
- RKNN 推理
- ROS2 节点运行
- 性能统计
- 可选 RTSP 推流

---

## 7. 推荐项目目录结构

```text
rk3588_ros2_edge_perception/
├── README.md
├── docs/
│   ├── 01_environment_setup.md
│   ├── 02_model_convert.md
│   ├── 03_rknn_runtime.md
│   ├── 04_ros2_node_design.md
│   ├── 05_moveit2_integration.md
│   ├── 06_performance_report.md
│   └── 07_troubleshooting.md
├── models/
│   ├── onnx/
│   ├── rknn/
│   └── dataset/
├── scripts/
│   ├── export_onnx.py
│   ├── convert_to_rknn.py
│   ├── benchmark_rknn.py
│   └── collect_calib_data.py
├── src/
│   ├── rknn_engine/
│   │   ├── rknn_engine.cpp
│   │   ├── rknn_engine.hpp
│   │   └── tensor_utils.hpp
│   ├── yolo_postprocess/
│   │   ├── yolo_decode.cpp
│   │   ├── nms.cpp
│   │   └── yolo_types.hpp
│   ├── video_pipeline/
│   │   ├── camera_reader.cpp
│   │   ├── rtsp_reader.cpp
│   │   ├── preprocess.cpp
│   │   └── blocking_queue.hpp
│   └── ros2_node/
│       ├── rknn_yolo_node.cpp
│       ├── target_pose_node.cpp
│       └── performance_node.cpp
├── launch/
│   ├── rknn_yolo.launch.py
│   ├── camera_demo.launch.py
│   └── nero_moveit_demo.launch.py
├── config/
│   ├── yolo.yaml
│   ├── camera.yaml
│   └── robot.yaml
├── msg/
│   └── PerceptionPerf.msg
├── systemd/
│   └── rknn_perception.service
└── tools/
    ├── draw_architecture.py
    └── latency_analyzer.py
```

---

## 8. 分阶段开发计划

### 第 0 阶段：项目选型与环境搭建

周期：2~3 天

目标：确认板子、系统、工具链能用。

任务：

1. RK3588 刷系统
2. SSH 连接
3. 摄像头可用性测试
4. 安装 RKNN Runtime / rknpu2
5. PC 安装 RKNN-Toolkit2
6. PC 和板端安装 ROS2 Humble
7. 跑通 ROS2 talker/listener

验收标准：

- RK3588 能识别摄像头
- 板端能运行一个最简单 RKNN demo
- PC 和 RK3588 能进行 ROS2 topic 通信

---

### 第 1 阶段：跑通 RKNN YOLO

周期：3~5 天

目标：先不碰 ROS2，先把 RKNN 推理跑通。

任务：

1. 从 rknn_model_zoo 跑 YOLOv8 / YOLO11
2. 完成 ONNX 转 RKNN
3. 板端 Python 推理
4. 板端 C++ 推理
5. 单图输出检测框
6. 记录 inference time

验收标准：

- 能在 RK3588 上跑 YOLO RKNN
- 能输出 bbox、class、score
- 有一份 `model_convert.md`

---

### 第 2 阶段：视频输入与 C++ pipeline

周期：5~7 天

目标：从单图 demo 变成实时视频检测。

任务：

1. 接入 USB Camera
2. 接入视频文件
3. 可选接入 RTSP
4. 封装 capture / preprocess / inference / postprocess
5. 使用多线程队列
6. 输出 FPS、preprocess、inference、postprocess 时间

初版可以先用 OpenCV，不要一开始就追求全链路 DMA-BUF 零拷贝。先做出闭环，再替换优化。

验收标准：

- 摄像头实时检测
- 视频文件实时检测
- 控制台持续输出性能指标

---

### 第 3 阶段：ROS2 节点封装

周期：5~7 天

目标：让项目从检测 demo 变成机器人感知节点。

任务：

1. 创建 ROS2 package: `rknn_yolo_ros2`
2. 封装 `rknn_yolo_node`
3. 支持参数：
   - `model_path`
   - `input_type`
   - `camera_id`
   - `rtsp_url`
   - `conf_threshold`
   - `nms_threshold`
   - `image_width`
   - `image_height`
4. 发布：
   - `/rk3588_yolo/detections`
   - `/rk3588_yolo/debug_image`
   - `/rk3588_yolo/perf`
5. RViz2 显示 `debug_image`
6. `ros2 topic echo` 查看检测结果

消息类型建议：

第一版优先使用 `vision_msgs/Detection2DArray`。如果 `vision_msgs` 编译或依赖处理较麻烦，先用自定义 `DetectionArray.msg`。

验收标准：

- `ros2 run` 能启动节点
- RViz2 能看到检测图像
- `ros2 topic echo` 能看到检测结果
- 性能 topic 能看到 FPS / latency

---

### 第 4 阶段：接入 NERO / MoveIt2 仿真

周期：5~7 天

目标：让项目变成机器人相关，而不是普通视觉项目。

任务：

1. 加载 NERO URDF / MoveIt2 配置
2. RViz2 中显示机械臂
3. 写 `target_pose_node`
4. 将 bbox 中心点转换为目标点
5. 暂时假设固定深度 z
6. 发布 `/target_pose`
7. MoveIt2 规划到目标点附近

第一版可以不做真实抓取，只做：

```text
检测 cup / bottle / person
        ↓
生成 target pose
        ↓
RViz2 中 NERO 机械臂规划到目标附近
```

验收标准：

- 检测结果能生成目标 pose
- MoveIt2 能接收目标并规划
- RViz2 中能看到规划轨迹

---

### 第 5 阶段：性能优化

周期：5~7 天

目标：把项目做成能面试讲的工程项目。

优化方向：

P0：

1. 统计 capture / preprocess / inference / postprocess / publish 时间
2. 单线程 vs 多线程对比
3. 队列积压和丢帧策略
4. CPU / memory / temperature 统计

P1：

1. OpenCV resize 替换为 RGA resize
2. YOLOv8n vs YOLO11n 对比
3. FP16 vs INT8 对比
4. 不同输入分辨率对比

P2：

1. V4L2 DMABUF
2. MPP 编码
3. RTSP 低延迟回传

验收标准：

- 有 `performance_report.md`
- 有表格和图
- 能讲清楚瓶颈在哪里，优化后提升多少

---

### 第 6 阶段：服务化与部署

周期：3~5 天

目标：提高项目完整度。

任务：

1. systemd 开机自启
2. 配置文件 yaml
3. 日志输出
4. crash 自动重启
5. 模型路径配置化
6. 一键启动 launch 文件
7. README 完善

验收标准：

- 开机自动启动感知节点
- 崩溃后自动拉起
- 修改配置无需重新编译

---

## 9. 秋招压缩版时间表

### 第 1 周

完成：

- RK3588 环境
- RKNN YOLO 单图推理
- 摄像头实时检测

产出：

- 环境文档
- 单图检测截图
- 摄像头检测视频

### 第 2 周

完成：

- C++ pipeline
- 多线程队列
- FPS / latency 统计

产出：

- C++ demo
- 性能初版报告

### 第 3 周

完成：

- ROS2 节点封装
- `/detections`
- `/debug_image`
- RViz2 可视化

产出：

- ROS2 package
- RViz2 演示视频

### 第 4 周

完成：

- NERO MoveIt2 仿真接入
- `target_pose_node`
- `performance_report.md`
- README
- 简历项目描述

产出：

- GitHub 项目
- 架构图
- 性能报告
- 1 分钟演示视频

---

## 10. 关键技术点与面试问题

### 10.1 RKNN 部署

1. ONNX 转 RKNN 的流程是什么？
2. INT8 量化为什么需要 calibration dataset？
3. RKNN C API 推理流程是什么？
4. RKNN 输入输出 tensor 怎么管理？
5. 模型精度下降怎么排查？

### 10.2 视频 pipeline

1. 摄像头输入是什么格式？
2. 为什么要 resize / letterbox？
3. RGB / BGR / NV12 有什么区别？
4. 预处理耗时占比多少？
5. 为什么后处理 NMS 可能成为瓶颈？

### 10.3 ROS2

1. 为什么发布 Detection2DArray？
2. debug_image 和 detection topic 如何同步？
3. QoS 怎么选？
4. 节点参数如何配置？
5. 多机 ROS2 通信怎么排查？

### 10.4 机器人

1. bbox 怎么变成机械臂目标点？
2. 没有深度相机时怎么处理？
3. camera frame 到 base_link 怎么转换？
4. MoveIt2 在这里负责什么？
5. 实机阶段还缺什么？

### 10.5 性能优化

1. FPS 和 latency 有什么区别？
2. 单帧耗时如何拆分？
3. 多线程为什么不一定提升端到端延迟？
4. 队列积压怎么处理？
5. RGA 相比 CPU resize 的收益在哪里？

---

## 11. 简历项目描述

```text
基于 RK3588 与 ROS2 的机器人端侧视觉感知部署系统

- 基于 RK3588 NPU 与 RKNN Runtime 完成 YOLO 系列模型端侧部署，打通 ONNX→RKNN 转换、量化、板端 C++ 推理和性能评估流程；
- 设计端侧视频推理 pipeline，支持 USB Camera / 视频文件 / RTSP 输入，完成图像采集、预处理、RKNN 推理、YOLO 后处理和检测结果输出；
- 将 C++ 推理模块封装为 ROS2 Humble 感知节点，发布目标检测结果、调试图像和 FPS/latency 性能指标，并在 RViz2 中完成可视化；
- 对接 NERO 机械臂 MoveIt2 仿真链路，将检测目标转换为机器人目标点，完成端侧视觉感知到机器人运动规划输入的闭环验证；
- 设计多线程生产者-消费者流水线，统计 capture、preprocess、inference、postprocess 和 ROS publish 各阶段耗时，针对队列积压、预处理开销和端到端延迟进行优化。
```

---

## 12. 项目边界

第一版不要承诺：

- 全链路 DMA-BUF 零拷贝
- 真实 NERO 抓取成功率
- 完整手眼标定
- 多路 RTSP 工业级稳定运行
- RKLLM / VLM 多模态部署

第一版项目边界：

```text
RK3588 端侧视觉推理 + ROS2 感知节点 + MoveIt2 仿真闭环 + 性能报告
```

---

## 13. 推荐开发顺序

1. `rknn_model_zoo` 跑通 YOLO
2. `kaylorchen/rk3588-yolo-demo` 跑通摄像头实时检测
3. 把 C++ 推理模块封装成 ROS2 节点
4. 参考 `yolo_ros` 设计 topic 和 debug image
5. 接 NERO MoveIt2 仿真
6. 做性能统计和优化报告
7. 最后再考虑 RGA、MPP、RTSP、DMA-BUF

这条路线的优点是每一周都有可展示结果，不会一开始卡死在底层零拷贝或机械臂实机调试上。