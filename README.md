# RDKX5 SLAM 导航与机械臂抓取项目

面向 RDKX5 的 SLAM 导航与机械臂抓取项目：底盘采用 ros2_control 架构驱动麦轮底盘，搭载 IMU 与超声波传感器，通过 robot_localization 进行多传感器融合，Nav2 导航 + RTAB-Map 视觉 SLAM，视觉侧使用 BPU 推理的 YOLOv8 与 OpenCV 形状识别，机械臂采用幻尔 LeArm 并已接入 MoveIt。

## 目录结构

```
├── bbot_arm_conifg/            # 机械臂 MoveIt 配置与启动文件
│   ├── config/
│   │   ├── generated_robot.ros2_control.xacro   # MoveIt 控制实际机械臂模型的硬件组件清单
│   │   └── ros2_controllers.yaml                # 与 MoveIt 控制器相关的配置
│   └── launch/                 # MoveIt 启动文件
├── bbot_robot_arm/             # 机械臂 URDF 模型
│   └── description/
│       └── robot/             # Gazebo 仿真（目前存在问题，不建议参考）
├── robot_arm/                  # 机械臂面向硬件的组件
│   └── src/                    # MoveIt 配置的控制器对应硬件组件实现
├── robot_bringup/              # 老代码，与 robot/ 同期，不建议参考
├── robot_camera_node/          # 通过 V4L2 接口启动相机
│   └── src/
│       └── mobile_base_hardware_camera.cpp     # V4L2 相关实现
├── robot_chassis/              # 底盘 URDF 模型、ros2_control 硬件组件及 Nav2/SLAM 配置
│   ├── config/
│   │   ├── base.yaml           # 底盘麦轮、IMU、超声波控制器硬件组件清单
│   │   ├── ekf.yaml            # robot_localization 多传感器融合配置
│   │   └── nav2_params.yaml    # Nav2 导航栈功能包配置
│   ├── description/
│   │   ├── origintank_base_interface.xacro    # 底盘硬件接口列表
│   │   └── origintank_base.xacro               # 底盘 URDF 模型
│   ├── launch/
│   │   ├── origintank.launch.py    # 拉起底盘麦轮、IMU、超声波控制器和 EKF 融合节点
│   │   └── rtab.launch.py         # 按选择启动 RTAB 定位或建图模式（注意修改路径）
│   └── src/                    # 底盘相关硬件组件实现
├── robot_shape_recogeniton/    # OpenCV 多边形识别（练手用，未优化）
│   └── robot_shape_recognition/
│       └── shape_recognizer_node.py            # OpenCV 图像多边形检测节点
├── robot_yolo_detection/       # 面向 RDKX5 BPU 的 YOLOv8 识别
│   ├── models/                 # 已训练的量化模型，支持 BPU 推理
│   ├── robot_yolo_detection/
│   │   └── yolo_detector_node.py               # YOLO 图像识别节点
│   └── yolo_checkself/
│       └── coco_classes.names   # COCO 匹配名称
└── images/
```

> 使用视觉相关节点时注意：`shape_recognizer_node.py` 建议按自己的需求改写为独立节点；`yolo_detector_node.py` 使用自己的模型时需修改模型路径与 COCO 匹配名称。

## 软件架构

### 控制器（ros2_control 官方控制器）

| 控制器 | 用途 |
|---|---|
| `mecanum_drive_controller` | 底盘麦轮控制器 |
| `imu_sensor_broadcaster` | IMU 传感器广播 |
| `range_sensor_broadcaster` | 超声波传感器广播 |

机械臂相关控制器在 MoveIt 中配置。

### 传感器融合与导航

- **多传感器融合**：robot_localization（EKF），融合 IMU 与底盘编码器；
- **避障**：超声波 + 视觉；
- **SLAM**：RTAB-Map（支持定位 / 建图两种模式）；
- **导航**：Nav2 导航栈。

### 机械臂

下位机采用幻尔 LeArm 机械臂：MoveIt 发布关节角，经串口控制每个关节电机的角度。已接入 MoveIt，尚未优化，处于快速迭代阶段。

### 视觉

- **YOLOv8**：在 RDKX5 的 BPU 上推理（模型训练数据不多）；
- **形状识别**：OpenCV 多边形检测，未限制多边形形状，目前练手用、未优化。

## 效果展示

NAV2 导航和视觉 SLAM 识别效果：

![导航状态](./images/01.jpg)
![导航状态](./images/02.jpg)
![导航视频](https://b23.tv/By9Ctb6)

YOLO 识别效果（BPU 推理）：

![识别效果](./images/03.jpg)

YOLO 识别抓取状态（此阶段模型尚未接入 MoveIt，均为单一节点）：

[早期抓取演示](https://b23.tv/oYTCDQw)

## 当前状态与后续计划

- **现状**：处于快速迭代阶段；
- **后续**：通过 Nav2 插件将 MoveIt 接入导航系统，实现指定目标路径点的抓取与导航。
