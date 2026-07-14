# 基于 RK3588 与 ROS2 的机器人端侧视觉感知部署系统

## 1. 项目目标

本项目面向端侧 AI 部署、嵌入式视觉与机器人感知岗位，基于 RK3588、RKNN Runtime 和 ROS2 Humble，构建一套从视频输入、NPU 推理、机器人感知消息发布，到三维目标定位和 NERO / MoveIt2 运动规划输入的完整系统。

第一版不追求真实机械臂抓取，而是优先完成一个可复现、可测试、可扩展的闭环：

```text
Camera / Video / RTSP
        ↓
RK3588 视频采集与预处理
        ↓
RKNN YOLO11 NPU 推理
        ↓
ROS2 Detection2DArray / Debug Image / Perf
        ↓
双目或深度信息生成目标三维位置
        ↓
TF2 转换到 base_link
        ↓
NERO + MoveIt2 仿真规划
```

项目需要证明的核心能力：

- ONNX 到 RKNN 的模型转换、量化和精度验证
- RK3588 板端 C++ 推理与资源管理
- 实时视频推理流水线和最新帧调度策略
- ROS2 感知节点、消息、参数、QoS 和 launch 设计
- 2D 检测结果与深度信息融合生成 3D 目标位置
- TF2 坐标变换和 MoveIt2 规划接口
- FPS、吞吐量、端到端延迟、数据年龄、CPU、内存和温度分析
- RGA、DMA-BUF、MPP 和 RTSP 等硬件链路优化扩展

---

## 2. 技术路线与项目组合

本项目不从单一仓库直接照搬，而是采用四层组合方案。

### 2.1 官方模型与部署基线

使用以下官方项目完成模型转换、RKNN C API 推理和性能基线：

- [airockchip/rknn-toolkit2](https://github.com/airockchip/rknn-toolkit2)
- [airockchip/rknn_model_zoo](https://github.com/airockchip/rknn_model_zoo)

重点使用：

```text
examples/yolo11
examples/yolov8
examples/yolov8_pose
examples/yolov8_seg
```

这一层负责：

- PyTorch / ONNX 到 RKNN
- FP16 与 INT8 模型生成
- 量化校准数据准备
- Python 与 C API 结果对齐
- RK3588 推理性能和内存基线

### 2.2 RK3588 底层视频流水线

可参考已购买的付费项目，学习和复用其允许二次开发的部分：

```text
V4L2
  ↓
DRM / DMA-BUF
  ↓
RGA
  ├── RKNN NPU 推理
  └── MPP 硬件编码 → RTSP / RTP
```

该部分定位为底层视频与推理基础设施参考，而不是最终机器人项目。

需要重点理解并重新验证：

- V4L2 缓冲区模式和帧格式
- DMA-BUF fd 的所有权、传递和生命周期
- RGA 输入输出格式、stride 和对齐
- RKNN 普通输入与 zero-copy 输入差异
- MPP 编码输入缓冲区管理
- 采集、推理、编码和发送线程之间的背压
- 吞吐量与端到端延迟的区别

> 注意：未经授权，不将付费项目原始源码、文档或模型直接提交到公开仓库。公开仓库只保留自己编写、允许再发布或来自兼容许可证开源项目的代码。

### 2.3 ROS2 机器人感知主线

#### 主要参考：YOLO11 + RKNN + ROS2 + 双目测距

- [catlitter111/yolo11_rknn_ROS2](https://github.com/catlitter111/yolo11_rknn_ROS2)

适合参考：

- ROS2 Humble 功能包结构
- RKNN YOLO11 节点
- `vision_msgs/Detection2DArray`
- 调试图像发布
- 双目距离服务
- 参数文件与 launch 文件

本项目在此基础上补齐：

- 标准化时间戳和 frame_id
- 检测与深度数据同步
- CameraInfo 和内参管理
- TF2 坐标转换
- 性能消息和数据年龄统计
- 更严格的线程退出、错误处理和长稳测试

#### 实时调度参考：只保留最新帧

- [JalenLv/ros2_rknn_yolo](https://github.com/JalenLv/ros2_rknn_yolo)

重点借鉴其专用推理工作线程和“新帧覆盖旧待处理帧”的策略：

```text
ROS2 Image Callback
        ↓
仅保留最新待处理帧
        ↓
独立推理线程
        ↓
发布检测结果
```

机器人控制更关注最新感知结果，而不是完整处理已经过时的历史帧。因此需要同时统计：

- 推理 FPS
- 单帧推理时间
- 端到端延迟
- 发布结果对应图像的数据年龄
- 丢帧数和待处理帧覆盖次数

#### ROS2 接口与三维检测设计参考

- [mgonzs13/yolo_ros](https://github.com/mgonzs13/yolo_ros)

重点参考：

- `/yolo/detections`
- `/yolo/detections_3d`
- `/yolo/debug_image`
- 深度图与检测框融合
- TF2 转换到 `base_link`
- Lifecycle Node
- 检测启停服务和参数化设计

本项目不直接使用其 Ultralytics 推理后端，而是将其 ROS2 工程设计迁移到 RKNN C++ 后端。

### 2.4 机器人应用层

参考：

- [AgileX Robotics GitHub](https://github.com/agilexrobotics)
- [NERO + MoveIt2 教程](https://discourse.openrobotics.org/t/control-nero-s-7-dof-effortlessly-with-moveit-2-part-i/53123)
- [ROS2 Humble 文档](https://docs.ros.org/en/humble/Installation.html)
- [MoveIt2 文档](https://moveit.picknik.ai/)

第一版机器人闭环：

```text
检测 cup / bottle
        ↓
选择目标并获得像素中心
        ↓
使用双目 / 深度相机获得深度
        ↓
反投影到 camera_frame
        ↓
TF2 转换到 base_link
        ↓
生成 PoseStamped
        ↓
MoveIt2 规划至目标附近
```

---

## 3. 总体架构

```text
┌───────────────────────────────────────────────────────────┐
│ 输入层                                                     │
│ USB UVC Camera / Stereo Camera / Video File / RTSP         │
└───────────────────────────┬───────────────────────────────┘
                            │
                            ▼
┌───────────────────────────────────────────────────────────┐
│ 视频采集层                                                 │
│ 基线：OpenCV / ROS2 Image                                  │
│ 优化：V4L2 + DMA-BUF                                       │
└───────────────────────────┬───────────────────────────────┘
                            │
                            ▼
┌───────────────────────────────────────────────────────────┐
│ 预处理层                                                   │
│ resize / letterbox / color convert / normalize             │
│ 基线：CPU / OpenCV                                         │
│ 优化：RGA                                                  │
└───────────────────────────┬───────────────────────────────┘
                            │
                            ▼
┌───────────────────────────────────────────────────────────┐
│ 推理层                                                     │
│ YOLO11 RKNN Runtime C API                                  │
│ INT8 / FP16 / NPU core mask / 多上下文对比                 │
└───────────────────────────┬───────────────────────────────┘
                            │
                            ▼
┌───────────────────────────────────────────────────────────┐
│ 后处理与实时调度层                                         │
│ decode / confidence filter / NMS / bbox restore            │
│ 最新帧覆盖 / 有界队列 / 超时和丢帧统计                     │
└───────────────────────────┬───────────────────────────────┘
                            │
              ┌─────────────┴──────────────┐
              ▼                            ▼
┌──────────────────────────┐  ┌─────────────────────────────┐
│ ROS2 机器人感知接口       │  │ 可选视频回传                │
│ Detection2DArray          │  │ OSD → MPP H.264 → RTSP      │
│ Detection3DArray          │  └─────────────────────────────┘
│ Debug Image / Perf        │
└─────────────┬────────────┘
              │
              ▼
┌───────────────────────────────────────────────────────────┐
│ 三维定位与机器人接口                                       │
│ Depth / Stereo + CameraInfo → camera_frame → TF2           │
│ → base_link → PoseStamped                                  │
└───────────────────────────┬───────────────────────────────┘
                            │
                            ▼
┌───────────────────────────────────────────────────────────┐
│ NERO / MoveIt2                                             │
│ RViz2 仿真规划，后期扩展真实机械臂和手眼标定               │
└───────────────────────────────────────────────────────────┘
```

---

## 4. 项目边界

### 4.1 第一版必须完成

- YOLO11 ONNX 到 RKNN 转换
- RK3588 C++ 单图与视频推理
- ROS2 Humble RKNN 感知节点
- `Detection2DArray` 和调试图像发布
- 最新帧调度和有界队列
- 性能分段统计
- RViz2 可视化
- 双目或深度相机目标距离获取
- `camera_frame` 到 `base_link` 的 TF2 转换
- NERO + MoveIt2 仿真目标规划
- 环境、部署、测试和问题复盘文档

### 4.2 第二阶段优化

- OpenCV 预处理替换为 RGA
- ROS2 intra-process communication
- 减少 `sensor_msgs/Image` 与 `cv::Mat` 的额外复制
- V4L2 + DMA-BUF 采集
- RKNN zero-copy 输入
- MPP 编码和 RTSP 回传
- Lifecycle Node
- systemd 启动与异常恢复
- 24 小时长稳测试

### 4.3 暂不承诺

- 全链路严格意义上的单缓冲区零拷贝
- 真实 NERO 抓取成功率
- 完整眼在手 / 眼在外手眼标定
- 多路 1080p 工业级视频分析
- RKLLM / VLM 多模态部署
- 未实测的 FPS、延迟或性能提升数字

---

## 5. 所需硬件

### 5.1 必备硬件

| 硬件 | 建议配置 | 用途 |
|---|---|---|
| RK3588 开发板 | 16GB RAM + 128GB eMMC | 板端采集、RKNN 推理和 ROS2 节点 |
| 主动散热 | 散热片 + 风扇 | 避免长时间 NPU 运行降频 |
| 稳定电源 | 按板卡官方规格 | 避免摄像头、NPU、NVMe 同时工作掉电 |
| USB 摄像头 | UVC，优先 USB3.0 | 第一阶段视频输入 |
| 网线 | 千兆以太网 | SSH、ROS2 多机通信和 RTSP 测试 |
| USB 串口模块 | 3.3V TTL | 系统和驱动故障排查 |
| x86 开发机 | Ubuntu 22.04 | RKNN 转换、RViz2 和 MoveIt2 仿真 |

说明：

- `16GB` 是运行内存，`128GB` 是 eMMC 存储。
- 16GB RAM 足够完成 YOLO11 + RKNN + ROS2 感知节点。
- RViz2、MoveIt2 和 NERO 仿真优先放在 PC 端运行，减少 RK3588 图形和内存负担。

### 5.2 推荐扩展硬件

| 硬件 | 优先级 | 用途 |
|---|---:|---|
| NVMe SSD 512GB | P1 | 视频数据、模型版本、日志和编译缓存 |
| 双目相机或深度相机 | P1 | 2D 检测结果转三维位置 |
| 功耗计 | P2 | 功耗和能效测试 |
| 真实 NERO 机械臂 | P2 | 后期实机轨迹、标定和抓取验证 |
| MIPI CSI 相机 | P3 | 后期产品化视频链路验证 |

前期不需要真实机械臂。第一版只需通过 RViz2 / MoveIt2 完成从感知结果到规划目标的仿真闭环。

---

## 6. 软件环境

### 6.1 PC 开发机

```text
OS: Ubuntu 22.04 x86_64
ROS2: Humble
Python: 3.10
C++: C++17
Build: CMake + colcon
```

模型工具：

```text
RKNN-Toolkit2
PyTorch
ONNX
onnxsim
Netron
NumPy
OpenCV
```

机器人软件：

```text
ROS2 Humble
MoveIt2
RViz2
vision_msgs
sensor_msgs
geometry_msgs
cv_bridge
image_transport
message_filters
tf2_ros
tf2_geometry_msgs
robot_state_publisher
xacro
```

PC 负责：

- 模型导出与 RKNN 转换
- PC 端基准结果生成
- RViz2 显示
- NERO / MoveIt2 仿真
- 性能数据整理和报告生成

### 6.2 RK3588 板端

```text
OS: 板卡官方 Ubuntu 22.04 / Debian 或已验证 Vendor Linux
Architecture: aarch64
ROS2: Humble
Build: GCC/G++ + CMake + colcon
```

板端依赖：

```text
rknpu2 / librknnrt
RKNN Runtime C API
OpenCV
ROS2 Humble
vision_msgs
cv_bridge
image_transport
librga（第二阶段）
MPP（第二阶段）
GStreamer 或自定义 RTSP 模块（第二阶段）
```

调试工具：

```text
ssh
v4l2-ctl
media-ctl
top / htop
pidstat
perf
dmesg
journalctl
tegrastats 不适用于 RK3588，需使用板卡提供的 NPU/温度节点
```

必须记录并固定：

- Kernel 版本
- rknpu 驱动版本
- RKNN Runtime 版本
- RKNN-Toolkit2 版本
- librga 版本
- MPP 版本
- ROS2 版本
- 编译器版本

---

## 7. 推荐仓库结构

```text
rk3588-ros2-edge-perception/
├── README.md
├── LICENSE
├── docs/
│   ├── 01_environment.md
│   ├── 02_model_conversion.md
│   ├── 03_rknn_cpp_runtime.md
│   ├── 04_ros2_architecture.md
│   ├── 05_stereo_depth.md
│   ├── 06_tf2_moveit2.md
│   ├── 07_performance.md
│   ├── 08_long_run_test.md
│   └── 09_troubleshooting.md
├── third_party/
│   └── README.md
├── models/
│   ├── README.md
│   ├── onnx/
│   ├── rknn/
│   └── calibration/
├── tools/
│   ├── export_onnx.py
│   ├── convert_rknn.py
│   ├── compare_outputs.py
│   ├── collect_calibration.py
│   └── analyze_latency.py
├── rknn_yolo_core/
│   ├── include/
│   ├── src/
│   ├── CMakeLists.txt
│   └── tests/
├── rknn_yolo_ros2/
│   ├── include/
│   ├── src/
│   ├── config/
│   ├── launch/
│   ├── CMakeLists.txt
│   └── package.xml
├── target_localization/
│   ├── include/
│   ├── src/
│   ├── config/
│   ├── launch/
│   ├── CMakeLists.txt
│   └── package.xml
├── nero_moveit_bridge/
│   ├── src/
│   ├── config/
│   ├── launch/
│   ├── CMakeLists.txt
│   └── package.xml
├── benchmark/
│   ├── configs/
│   ├── scripts/
│   └── results/
└── deploy/
    ├── systemd/
    └── scripts/
```

`third_party/README.md` 记录参考项目、许可证、版本和修改来源。付费项目源码不直接放入公开仓库。

---

## 8. ROS2 接口设计

### 8.1 输入

| Topic | 类型 | 说明 |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | RGB 图像输入 |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | 相机内参 |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 可选深度图 |

对于板端直采模式，也可以由节点内部直接打开 V4L2 设备，但必须保留 ROS2 Image 输入模式以便仿真和回归测试。

### 8.2 输出

| Topic | 类型 | 说明 |
|---|---|---|
| `/perception/detections_2d` | `vision_msgs/msg/Detection2DArray` | 二维检测结果 |
| `/perception/detections_3d` | `vision_msgs/msg/Detection3DArray` | 三维检测结果 |
| `/perception/debug_image` | `sensor_msgs/msg/Image` | 检测可视化 |
| `/perception/target_pose` | `geometry_msgs/msg/PoseStamped` | 机器人目标位姿 |
| `/perception/perf` | 自定义消息 | 性能统计 |

### 8.3 性能消息建议

```text
std_msgs/Header header
float32 capture_ms
float32 preprocess_ms
float32 inference_ms
float32 postprocess_ms
float32 publish_ms
float32 end_to_end_ms
float32 data_age_ms
float32 fps
uint64 received_frames
uint64 inferred_frames
uint64 replaced_frames
uint64 dropped_frames
float32 cpu_percent
float32 memory_mb
float32 npu_load
float32 temperature_c
```

### 8.4 QoS 原则

- 图像输入：`SensorDataQoS`，Best Effort，Keep Last 1~2
- 检测输出：Reliable 或 Best Effort，根据控制链路需求选择
- 调试图像：Best Effort，Keep Last 1
- 目标位姿：Reliable，Keep Last 1
- 禁止无界队列积累历史帧

---

## 9. 分阶段开发计划

## 阶段 0：环境基线与版本冻结

周期：2~3 天

任务：

1. RK3588 刷写和启动系统
2. 核对 NPU 驱动、RKNN Runtime 和系统版本
3. 使用 `v4l2-ctl` 验证摄像头格式和帧率
4. PC 安装 RKNN-Toolkit2
5. PC 与 RK3588 安装 ROS2 Humble
6. 跑通跨设备 talker/listener 和图像 topic
7. 建立 `docs/01_environment.md`

验收：

- 摄像头可稳定采集
- 官方 RKNN demo 可运行
- PC 与 RK3588 ROS2 通信正常
- 所有软件版本已记录

失败处理：

- 优先切回板卡官方镜像和官方 Runtime 组合
- 不在版本未冻结前同时升级 Kernel、rknpu 和 Toolkit

---

## 阶段 1：YOLO11 RKNN 基线

周期：3~5 天

任务：

1. 使用官方 YOLO11 ONNX 模型
2. 转换 FP16 和 INT8 RKNN
3. 准备量化校准图像
4. 对比 ONNX、RKNN Python 和 RKNN C++ 输出
5. 完成单图 benchmark
6. 输出转换和精度说明

验收：

- 输出类别、置信度和 bbox 与基线基本一致
- 能记录单次推理时间和模型内存
- 不虚构未完成的精度或性能数据

产出：

```text
docs/02_model_conversion.md
docs/03_rknn_cpp_runtime.md
tools/convert_rknn.py
tools/compare_outputs.py
```

---

## 阶段 2：C++ 实时视频推理

周期：5~7 天

第一版：

```text
OpenCV / ROS Image
        ↓
CPU preprocess
        ↓
RKNN C++ inference
        ↓
YOLO postprocess
```

任务：

1. 支持视频文件和 USB Camera
2. 拆分采集、推理和输出模块
3. 建立有界队列
4. 推理线程只处理最新帧
5. 正确处理退出、异常和资源释放
6. 分段统计耗时

验收：

- 连续运行 30 分钟无明显内存增长
- 推理忙时不会无限积压
- 输出结果时间戳与输入帧一致
- 可统计被替换和丢弃的帧数

---

## 阶段 3：ROS2 感知节点

周期：5~7 天

任务：

1. 创建 `rknn_yolo_core` 与 `rknn_yolo_ros2`
2. 订阅 `sensor_msgs/Image`
3. 发布 `Detection2DArray`
4. 发布调试图像和性能消息
5. 参数化模型路径、阈值、NMS、输入尺寸和最大推理 FPS
6. 增加 launch 和 yaml
7. RViz2 / rqt_image_view 验证

验收：

- topic、frame_id 和 timestamp 正确
- 节点停止时推理线程可安全退出
- 推理异常不导致资源泄漏
- 可以在 PC 端回放 rosbag 做回归测试

---

## 阶段 4：双目 / 深度目标三维定位

周期：5~7 天

优先顺序：

1. 先使用成熟深度相机或现有双目节点
2. 再研究双目匹配参数和性能优化

任务：

1. 获取 CameraInfo
2. 同步 Detection2D 与 depth image
3. 对 bbox 中心或区域进行深度鲁棒估计
4. 由像素和深度反投影到 camera frame
5. 发布 Detection3DArray 和 PoseStamped
6. 处理无效深度、遮挡和越界

验收：

- 静态目标重复定位结果稳定
- 无效深度不会生成错误目标
- 三维点 frame_id 和时间戳正确

限制：

- 固定深度只能用于接口联调，不能作为真实抓取定位结果
- 需要在文档中明确双目基线、内参和误差来源

---

## 阶段 5：NERO + MoveIt2 仿真闭环

周期：5~7 天

任务：

1. 加载 NERO URDF 和 MoveIt2 配置
2. 建立 camera frame 到 base_link 的 TF
3. 目标筛选：类别、置信度和工作空间约束
4. 生成目标 PoseStamped
5. MoveIt2 规划至目标附近的预抓取位姿
6. RViz2 显示目标点和轨迹

验收：

- 检测目标可转换到 `base_link`
- 目标越界时拒绝规划
- MoveIt2 能生成无碰撞仿真轨迹
- 不宣称已完成真实机械臂抓取

---

## 阶段 6：RK3588 硬件链路优化

周期：5~10 天，按秋招时间选择完成范围

优化优先级：

### P0：必须完成

- CPU 预处理、推理和后处理分段统计
- 最新帧调度
- 有界队列和背压
- 单线程与异步线程对比
- INT8 与 FP16 对比

### P1：建议完成

- OpenCV resize 替换为 RGA
- 减少 Image 到 cv::Mat 的复制
- ROS2 intra-process communication
- NPU core mask 与上下文数量对比

### P2：时间充足再做

- V4L2 DMABUF
- RKNN zero-copy
- MPP H.264 编码
- RTSP 远程监看
- systemd 和 watchdog

每个优化必须提供：

```text
现象与基线
候选瓶颈
验证实验
修改点
优化前后指标
限制和副作用
```

---

## 阶段 7：测试、文档和秋招材料

周期：3~5 天

测试：

- 单元测试：letterbox、bbox restore、NMS、坐标反投影
- 回归测试：固定输入图像与 rosbag
- 压力测试：30 分钟、2 小时、可选 24 小时
- 异常测试：摄像头断开、RTSP 断流、模型路径错误、深度缺失
- 资源测试：CPU、内存、NPU、温度和线程数量

最终产出：

```text
README.md
docs/ 环境与设计文档
performance_report.md
troubleshooting.md
1~2 分钟演示视频
架构图
简历项目描述
面试问题与真实数据
```

---

## 10. 四周秋招压缩计划

### 第 1 周：模型与板端闭环

- 冻结环境版本
- YOLO11 ONNX 转 RKNN
- C++ 单图推理
- USB Camera 实时检测
- 输出模型转换文档

### 第 2 周：ROS2 工程化

- 拆分 `rknn_yolo_core` 和 ROS2 wrapper
- `Detection2DArray`
- 调试图像
- 最新帧线程模型
- 性能消息和 rosbag 回归

### 第 3 周：机器人三维定位

- 接入双目或深度相机
- Detection2D + depth → 3D point
- TF2 到 `base_link`
- 发布目标 PoseStamped

### 第 4 周：MoveIt2 与性能报告

- NERO / MoveIt2 仿真
- 工作空间约束
- 完成 P0 性能优化
- 整理 README、架构图、报告和演示视频

RGA、DMA-BUF、MPP 和 RTSP 根据剩余时间作为增强项，不阻塞主线交付。

---

## 11. 性能测试规范

禁止只报告一个“FPS”。至少报告：

| 指标 | 说明 |
|---|---|
| 输入帧率 | 摄像头实际输出帧率 |
| 推理吞吐量 | 每秒完成的推理次数 |
| 单帧推理时间 | RKNN run 的耗时 |
| 预处理时间 | resize、颜色转换等耗时 |
| 后处理时间 | decode、过滤、NMS 耗时 |
| 端到端延迟 | 采集时间戳到结果发布时间 |
| 数据年龄 | 控制节点收到结果时原始图像已过去多久 |
| 丢帧 / 替换帧 | 实时调度导致的帧舍弃数量 |
| CPU / 内存 | 进程资源占用 |
| NPU 利用率 | 在可获取时记录 |
| 温度 / 降频 | 长时间运行稳定性 |

测试记录必须包含：

- 模型名称
- 输入分辨率
- FP16 / INT8
- RKNN Toolkit 与 Runtime 版本
- NPU core mask
- 推理线程或上下文数
- 是否包含采集、预处理、后处理、显示、编码和推流
- 测试时长

---

## 12. 风险与应对

### 12.1 版本不兼容

风险：Toolkit、Runtime、NPU 驱动版本不匹配。

应对：

- 优先使用官方推荐组合
- 冻结版本并记录
- 每次只升级一个组件

### 12.2 开源项目可复现性不足

风险：README 完整但源码依赖缺失或路径硬编码。

应对：

- 先审查 CMake、package.xml、模型和第三方库
- 在干净工作空间验证
- 不直接依赖未维护的私有服务或绝对路径

### 12.3 付费项目版权

风险：将付费源码公开可能违反授权。

应对：

- 只作为本地参考
- 自行重构接口和机器人模块
- 公开仓库保留来源和许可证说明

### 12.4 高吞吐但高延迟

风险：增加线程和上下文提升 FPS，却导致数据年龄增大。

应对：

- 有界队列
- 只保留最新帧
- 同时报告吞吐量、端到端延迟和数据年龄

### 12.5 机器人三维定位误差

风险：bbox 中心不代表抓取点，深度和 TF 误差叠加。

应对：

- 第一版只做目标规划输入
- 记录误差和适用距离
- 实机阶段补手眼标定、抓取点估计和闭环校正

---

## 13. 简历项目描述模板

> 以下内容必须根据真实完成情况和实测数据修改，不能提前写入未完成能力。

```text
基于 RK3588 与 ROS2 的机器人端侧视觉感知部署系统

- 基于 RK3588 NPU 和 RKNN Runtime 完成 YOLO11 模型从 ONNX 转换、INT8 量化到板端 C++ 推理的部署链路，并建立 ONNX、RKNN Python 与 C++ 输出一致性验证；
- 将 RKNN 推理引擎封装为 ROS2 Humble 感知节点，发布 Detection2DArray、调试图像和性能指标，采用独立推理线程与最新帧覆盖策略避免历史图像积压；
- 融合双目 / 深度图与相机内参，将二维检测结果反投影到 camera frame，并通过 TF2 转换到 base_link，生成机器人目标 PoseStamped；
- 对接 NERO 机械臂 MoveIt2 仿真，完成目标筛选、工作空间约束和预抓取位姿规划，打通端侧感知到运动规划输入的闭环；
- 拆分采集、预处理、推理、后处理和 ROS 发布耗时，统计 FPS、端到端延迟、数据年龄、丢帧、CPU、内存和温度，并针对队列调度和 RGA 预处理进行优化。
```

---

## 14. 推荐执行顺序

```text
1. 官方 rknn_model_zoo 跑通 YOLO11
2. 建立 RKNN C++ 推理核心库
3. 封装 ROS2 Detection2D 节点
4. 引入最新帧推理线程模型
5. 接入双目 / 深度三维定位
6. TF2 转换到 base_link
7. NERO + MoveIt2 仿真规划
8. 完成性能基线和 P0 优化
9. 时间允许再接 RGA、DMA-BUF、MPP 和 RTSP
```

主线优先级始终是：

```text
可复现 > 闭环完整 > 指标可信 > 底层优化数量
```
