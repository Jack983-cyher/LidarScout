# 自动避障机器人 — 开发说明文档

基于 ROS2 Humble 的轮式自主导航机器人系统，集成 LD19 激光雷达环境感知、STM32 底盘串口控制、自主避障算法及 ORB-SLAM3 视觉建图。

| 技术栈 | 规格 |
|---------|------|
| ROS2 | Humble (Ubuntu 22.04) |
| 激光雷达 | LDROBOT LD19 (12m, 360°) |
| 底盘控制器 | STM32 (串口 115200 bps) |
| 主控板 | Orange Pi / 树莓派 |
| 机器人底盘 | Wheeltec X5 / C50X |
| SLAM | ORB-SLAM3 (视觉/视觉惯性) |
| 开发语言 | Python 3 (底盘+避障) / C++ (雷达+SLAM) |

---

## 目录

- [项目结构](#项目结构)
- [系统架构](#系统架构)
- [环境搭建](#环境搭建)
- [编译与构建](#编译与构建)
- [模块详解](#模块详解)
  - [底盘驱动模块 (chassis_driver)](#底盘驱动模块-chassis_driver)
  - [激光雷达模块 (ldlidar_ros2)](#激光雷达模块-ldlidar_ros2)
  - [自主避障模块 (obstacle_avoidance)](#自主避障模块-obstacle_avoidance)
  - [运动演示模块 (move_demo / move_sequence)](#运动演示模块)
  - [雷达辅助脚本](#雷达辅助脚本)
  - [ORB-SLAM3 集成](#orb-slam3-集成)
- [串口通信协议](#串口通信协议)
- [ROS2 话题一览](#ros2-话题一览)
- [启动流程](#启动流程)
- [测试与调试](#测试与调试)
- [开发指南](#开发指南)
- [常见问题](#常见问题)

---

## 项目结构

```
Automatic obstacle-avoiding car/
├── chassis_driver/                  # 底盘驱动 ROS2 包 (Python, ament_python)
│   ├── chassis_driver/
│   │   ├── __init__.py
│   │   └── chassis_node.py          # 主节点：串口通信 + 速度控制 + 状态发布
│   ├── test/                         # 代码规范测试 (flake8, pep257, copyright)
│   ├── package.xml                   # 包依赖声明
│   ├── setup.py                      # 入口点注册 (chassis_node)
│   └── setup.cfg                    # 脚本安装路径配置
│
├── src/
│   └── ldlidar_ros2/                # 激光雷达 ROS2 包 (C++, ament_cmake)
│       ├── sdk/                      # LDLiDAR 官方 SDK (静态库)
│       ├── include/
│       │   └── ros2_api.h            # LaserScanSetting 配置结构体
│       ├── src/
│       │   └── demo.cpp             # 雷达节点：数据采集与发布
│       ├── launch/
│       │   ├── ld19.launch.py        # LD19 启动文件
│       │   ├── viewer_ld19.launch.py # LD19 + RViZ2 可视化
│       │   ├── ld06.launch.py        # LD06 启动文件
│       │   └── ...
│       ├── rviz2/
│       │   └── ldlidar.rviz          # RViZ2 预置配置
│       ├── CMakeLists.txt
│       └── package.xml
│
├── ORB-SLAM3/                        # ORB-SLAM3 视觉 SLAM 库
│   ├── src/                          # SLAM 核心源码
│   ├── include/                      # 头文件 (System, Tracking, Atlas, ...)
│   ├── Examples/                     # 单目/双目/RGB-D/视觉惯性 示例
│   ├── Examples_old/ROS/             # ROS 集成节点
│   ├── Thirdparty/                   # DBoW2, Sophus, g2o 第三方库
│   ├── Vocabulary/                   # ORB 词典 (ORBvoc.txt)
│   ├── build_ros.sh                  # ROS 构建脚本
│   └── CMakeLists.txt
│
├── Pangolin/                        # Pangolin 可视化库 (ORB-SLAM3 依赖)
│
├── scripts/                          # 独立脚本工具集
│   ├── navigation/                   # 自主导航与运动控制
│   │   ├── obstacle_avoidance.py     # 自主避障节点 (LiDAR + 状态机)
│   │   ├── move_demo.py              # 运动模式演示 (方形/圆形/8字/直线)
│   │   └── move_sequence.py          # 顺序运动演示 (前进→停止→旋转)
│   ├── lidar/                        # 雷达辅助工具
│   │   ├── lidar_simple.py           # 雷达数据文本监控
│   │   └── lidar_visualizer.py       # 雷达数据极坐标可视化
│   └── tools/                        # 测试与工具脚本
│       ├── 测试串口.py               # 串口通信验证脚本
│       ├── test_send.py              # 底盘速度指令测试
│       ├── stop.py                   # 紧急停车脚本 (直连串口)
│       └── start_car.sh              # 底盘系统启动脚本
├── .gitignore                        # Git 忽略规则
└── README.md                         # 本文档
```

---

## 系统架构

系统采用 ROS2 分布式节点架构，各模块通过 Topic 解耦通信。

```
                    ┌─────────────────────────────────────────────┐
                    │              ROS2 通信层                      │
                    │                                             │
  键盘/手柄          │  /cmd_vel (Twist)                           │
     │              │     │                                       │
     ▼              │     ▼                                       │
  teleop_twist  ───► │  ┌──────────────┐    ┌──────────────────┐  │
                    │  │chassis_driver │───►│  STM32 底盘       │  │
                    │  │  (chassis_node)│◄───│  (串口 115200)    │  │
                    │  └──────┬───────┘    └──────────────────┘  │
                    │         │ 发布                             │
                    │    /odom /imu/data                         │
                    │    /battery_voltage /emergency_stop        │
                    │                                           │
  LD19 雷达          │  ┌──────────────┐    /scan  /pointcloud2d │
     │              │  │ldlidar_ros2  │─────────────────────────│
     └──串口230400──► │  │  (demo.cpp)  │                          │
                    │  └──────┬───────┘                          │
                    │         │                                   │
                    │    /scan (LaserScan)                         │
                    │         │                                   │
                    │         ▼                                   │
                    │  ┌──────────────────┐   /cmd_vel (Twist)    │
                    │  │obstacle_avoidance│────────────────────────│
                    │  │  (状态机避障)     │                       │
                    │  └──────────────────┘                       │
                    └─────────────────────────────────────────────┘
```

**数据流说明：**

1. **运动控制**：键盘/手柄 → `/cmd_vel` (Twist) → chassis_driver → STM32 底盘 (串口)
2. **雷达感知**：LD19 → ldlidar_ros2_node → `/scan` & `/pointcloud2d` → RViZ2 / obstacle_avoidance
3. **自主避障**：obstacle_avoidance 订阅 `/scan` → 检测障碍物 → 发布 `/cmd_vel` → chassis_driver
4. **状态反馈**：STM32 → chassis_driver → `/odom`, `/imu/data`, `/battery_voltage`, `/emergency_stop`

---

## 环境搭建

### 1. 操作系统与 ROS2

```bash
# Ubuntu 22.04 + ROS2 Humble
# 参考: https://docs.ros.org/en/humble/Installation.html
sudo apt update && sudo apt install -y \
  ros-humble-desktop \
  ros-humble-teleop-twist-keyboard \
  ros-humble-geometry-msgs \
  ros-humble-nav-msgs \
  ros-humble-sensor-msgs \
  ros-humble-std-msgs
```

### 2. Python 依赖

```bash
pip3 install pyserial matplotlib
```

### 3. 串口权限配置

```bash
# 将当前用户加入 dialout 组，免 sudo 访问串口设备
sudo usermod -a -G dialout $USER
# 重新登录或执行 newgrp dialout 使生效
```

### 4. 创建工作空间

```bash
mkdir -p ~/Desktop/"Automatic obstacle-avoiding car"
cd ~/Desktop/"Automatic obstacle-avoiding car"
# 将项目文件放入此目录
```

---

## 编译与构建

### 编译底盘驱动包

```bash
cd ~/Desktop/"Automatic obstacle-avoiding car"
source /opt/ros/humble/setup.bash
colcon build --packages-select chassis_driver
```

### 编译激光雷达包

```bash
colcon build --packages-select ldlidar_ros2
```

### 编译全部包

```bash
colcon build
```

### 加载工作空间环境

```bash
# 每个新终端都需要执行
source /opt/ros/humble/setup.bash
source ~/Desktop/"Automatic obstacle-avoiding car"/install/setup.bash
```

> **注意**：ORB-SLAM3 需单独编译，见 [ORB-SLAM3 集成](#orb-slam3-集成) 章节。

---

## 模块详解

### 底盘驱动模块 (chassis_driver)

**包类型**：`ament_python`  
**入口点**：`chassis_node` → `chassis_driver.chassis_node:main`  
**依赖**：`rclpy`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`

#### 节点参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `port` | string | `/dev/wheeltec_chassis` | 串口设备路径 |
| `baud` | int | `115200` | 串口波特率 |
| `watchdog_timeout` | float | `0.5` | 看门狗超时秒数，超时自动停车 |
| `send_rate` | int | `50` | 指令发送频率 (Hz) |
| `reconnect_interval` | float | `2.0` | 串口重连最小间隔 (秒) |

#### 核心类 `ChassisDriver(Node)`

| 方法 | 功能 |
|------|------|
| `connect_serial()` | 打开/重连串口，失败时按 `reconnect_interval` 间隔重试 |
| `send_speed(vx, vy, vz)` | 将 m/s 转为 mm/s，构建 24 字节协议帧并发送 |
| `send_loop()` | 50Hz 定时器回调：发送速度指令或看门狗触发自动停车 |
| `recv_loop()` | 后台线程：持续接收并解析 24 字节反馈帧 |
| `parse_feedback(data)` | 解包反馈数据：速度、IMU 六轴、电池电压、急停状态 |

#### 关键实现细节

- **速度转换**：`vx_mm = int(vx * 1000)`，大端 int16 编码
- **BCC 校验**：帧前 22 字节异或，填入第 23 字节
- **看门狗**：超过 `watchdog_timeout` 未收到 `/cmd_vel` → 自动发送零速度
- **IMU 量程换算**：
  - 陀螺仪：`raw / 32768.0 * 250.0 * π / 180.0` (±250°/s)
  - 加速度计：`raw / 32768.0 * 2.0 * 9.81` (±2g)
- **里程计**：基于反馈速度进行航迹推算 (Dead Reckoning)，无编码器反馈

#### ROS2 接口

| Topic | 消息类型 | 方向 | 说明 |
|-------|---------|------|------|
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 | 速度控制指令 |
| `/odom` | `nav_msgs/Odometry` | 发布 | 里程计 (位置+速度) |
| `/imu/data` | `sensor_msgs/Imu` | 发布 | IMU 六轴姿态 |
| `/battery_voltage` | `std_msgs/Float32` | 发布 | 电池电压 (V) |
| `/emergency_stop` | `std_msgs/Bool` | 发布 | 急停状态标志 |

---

### 激光雷达模块 (ldlidar_ros2)

**包类型**：`ament_cmake`  
**入口点**：`ldlidar_ros2_node` → `src/demo.cpp`  
**依赖**：`rclcpp`, `sensor_msgs`, `geometry_msgs`, `ros2launch`  
**许可**：MIT

#### 支持的雷达型号

| 参数值 | 雷达型号 | 波特率 | 最大测距 |
|--------|---------|--------|---------|
| `LDLiDAR_LD06` | LD06 | 230400 | 12 m |
| `LDLiDAR_LD14` | LD14 | 115200 | 12 m |
| `LDLiDAR_LD14P` | LD14P | 230400 | 12 m |
| `LDLiDAR_LD19` | LD19 | 230400 | 12 m |

#### Launch 文件参数 (以 ld19.launch.py 为例)

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `product_name` | `LDLiDAR_LD19` | 雷达型号标识 |
| `laser_scan_topic_name` | `scan` | LaserScan 话题名 |
| `point_cloud_2d_topic_name` | `pointcloud2d` | PointCloud 话题名 |
| `frame_id` | `base_laser` | 雷达坐标系 ID |
| `port_name` | `/dev/ttyUSB0` | 雷达串口端口 |
| `serial_baudrate` | `230400` | 串口波特率 |
| `laser_scan_dir` | `True` | 扫描方向 (True=逆时针) |
| `enable_angle_crop_func` | `False` | 是否启用角度裁剪 |
| `angle_crop_min` | `135.0` | 裁剪最小角度 (°) |
| `angle_crop_max` | `225.0` | 裁剪最大角度 (°) |
| `range_min` | `0.02` | 最小检测距离 (m) |
| `range_max` | `12.0` | 最大检测距离 (m) |

#### TF 坐标变换

Launch 文件内置静态 TF 变换，将 `base_laser` 相对于 `base_link` 定位：

```
# 参数: x y z roll pitch yaw parent child
# LD19 安装在底盘上方 0.18m 处
static_transform_publisher: 0 0 0.18 0 0 0 base_link → base_laser
```

#### ROS2 接口

| Topic | 消息类型 | 方向 | 说明 |
|-------|---------|------|------|
| `/scan` | `sensor_msgs/LaserScan` | 发布 | 360° 激光扫描数据 |
| `/pointcloud2d` | `sensor_msgs/PointCloud` | 发布 | 二维点云数据 |

---

### 自主避障模块 (obstacle_avoidance)

**文件**：`scripts/navigation/obstacle_avoidance.py`  
**节点名**：`obstacle_avoidance`

该模块订阅雷达 `/scan` 数据，通过状态机实现实时自主避障。

#### 节点参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `safe_distance` | `0.50` | 触发避障的安全距离 (m) |
| `front_angle` | `60` | 前方检测锥半角 (°) |
| `front_offset` | `90` | 雷达正前方偏移角 (°) |
| `linear_speed` | `0.08` | 前进速度 (m/s) |
| `rotate_speed` | `0.5` | 旋转避障速度 (rad/s) |
| `avoid_rotate_time` | `2.0` | 避障旋转持续时间 (s) |
| `confirm_time` | `1.0` | 安全确认窗口 (s) |
| `min_obstacle_frames` | `3` | 触发避障的最小连续检测帧数 |

#### 状态机

```
FORWARD ──(前方检测到障碍物)──► AVOIDING ──(旋转完成)──► CONFIRM
   ▲                                                          │
   └──────────────(前方无障碍物)──────────────────────────────┘
```

| 状态 | 行为 |
|------|------|
| `FORWARD` | 以 `linear_speed` 匀速前进，每帧检测前方扇形区域 |
| `AVOIDING` | 停止前进，选择更宽敞的一侧以 `rotate_speed` 旋转 `avoid_rotate_time` 秒 |
| `CONFIRM` | 停止 1 秒，确认前方是否已清除障碍物 |

#### 关键算法

- **方向选择**：`choose_direction()` 比较左右两侧 60° 范围内最近障碍物距离，选择更宽的一侧旋转
- **多帧滤波**：需连续 `min_obstacle_frames` 帧检测到障碍物才触发，防止传感器噪声误判
- **角度处理**：使用 `atan2` 计算相对角度，正确处理 0°/360° 边界

---

### 运动演示模块

#### move_demo.py

**文件**：`scripts/navigation/move_demo.py`  
**节点名**：`move_demo`

通过步骤式状态机驱动机器人执行预设运动模式。

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `linear_speed` | `0.1` | 前进速度 (m/s) |
| `rotate_speed` | `0.5` | 旋转速度 (rad/s) |
| `stop_duration` | `0.3` | 动作间停顿 (s) |
| `mode` | `square` | 运动模式：`square` / `circle` / `figure8` / `straight` |

| 模式 | 运动序列 |
|------|---------|
| `square` | 前进1m → 转90° × 4 (走方形) |
| `circle` | 持续前进+旋转 (走圆) |
| `figure8` | 正向圆 + 反向圆 (走8字) |
| `straight` | 前进30s → 转180° |

#### move_sequence.py

**文件**：`scripts/navigation/move_sequence.py`  
**节点名**：`move_sequence`

基于绝对时间的简单三阶段运动：前进 → 停止缓冲 → 旋转180° → 停止。

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `forward_speed` | `0.1` | 前进速度 (m/s) |
| `forward_duration` | `30.0` | 前进持续时间 (s) |
| `stop_duration` | `0.5` | 停止缓冲 (s) |
| `rotate_speed` | `0.5` | 旋转速度 (rad/s) |
| `rotate_duration` | `12.56` | 旋转持续时间 (s，约180°) |

---

### 雷达辅助脚本

#### lidar_simple.py

**文件**：`scripts/lidar/lidar_simple.py`  
**节点名**：`lidar_simple`

订阅 `/scan`，在 12 个角度（0°/30°/60°/.../330°）打印距离读数，并标注最近障碍物。用于终端快速排查雷达是否正常输出。

#### lidar_visualizer.py

**文件**：`scripts/lidar/lidar_visualizer.py`  
**节点名**：`lidar_visualizer`

订阅 `/scan`，使用 Matplotlib 极坐标散点图实时可视化雷达数据，过滤无效值（`inf`/超出量程），将图像保存至 `/tmp/lidar_scan.png`。

#### 测试串口.py

**文件**：`scripts/tools/测试串口.py`

独立串口测试脚本（非 ROS2 节点），连接 `/dev/ttyACM0` @ 115200，3 秒内接收并验证 24 字节反馈帧（校验帧头 `0x7B`、帧尾 `0x7D`、BCC），解析速度与电压，报告有效帧数。

---

### ORB-SLAM3 集成

项目包含完整的 ORB-SLAM3 库，支持单目、双目、RGB-D 及视觉惯性 SLAM。

#### 构建步骤

```bash
cd ~/Desktop/"Automatic obstacle-avoiding car"/ORB-SLAM3
chmod +x build.sh build_ros.sh
./build.sh          # 构建核心库 + 示例
./build_ros.sh      # 构建 ROS 集成节点 (可选)
```

#### 第三方依赖

- **DBoW2**：词袋模型库 (`Thirdparty/DBoW2/`)
- **Sophus**：李群/李代数库 (`Thirdparty/Sophus/`)
- **g2o**：图优化库 (`Thirdparty/g2o/`)
- **Pangolin**：3D 可视化库（项目根目录 `Pangolin/`）

#### ROS 集成节点

位于 `Examples_old/ROS/ORB_SLAM3/`，提供以下节点：

| 节点 | 说明 |
|------|------|
| `Mono` | 单目 SLAM |
| `Stereo` | 双目 SLAM |
| `RGBD` | RGB-D SLAM |
| `Mono_Inertial` | 单目视觉惯性 SLAM |
| `Stereo_Inertial` | 双目视觉惯性 SLAM |

#### 相机配置

配置文件位于 `Examples/*/` 目录下，例如 `Examples/Monocular/RealSense_D435i.yaml`：

```yaml
Camera.type: PinHole
Camera1.fx: 382.613
Camera1.fy: 382.613
Camera1.cx: 320.183
Camera1.cy: 236.455
Camera.fps: 30
ORBextractor.nFeatures: 1250
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
```

---

## 串口通信协议

底盘驱动节点与 STM32 之间通过自定义串口协议通信，波特率 115200。

### 指令帧（主控 → STM32，24 字节）

| 偏移 | 长度 | 内容 | 说明 |
|------|------|------|------|
| 0 | 1 | `0x7B` | 帧头 |
| 1 | 1 | 模式 | `0x00` = 速度控制 |
| 2 | 1 | 保留 | 预留字节 |
| 3-4 | 2 | Vx | X 向线速度 (大端 int16, mm/s) |
| 5-6 | 2 | Vy | Y 向线速度 (大端 int16, mm/s) |
| 7-8 | 2 | Vz | Z 向角速度 (大端 int16, mm/s) |
| 9-10 | 2 | AccX | X 轴加速度 |
| 11-12 | 2 | AccY | Y 轴加速度 |
| 13-14 | 2 | AccZ | Z 轴加速度 |
| 15-16 | 2 | GyroX | X 轴角速度 |
| 17-18 | 2 | GyroY | Y 轴角速度 |
| 19-20 | 2 | GyroZ | Z 轴角速度 |
| 21-22 | 2 | 电压 | 电池电压 (大端 int16, mV) |
| 23 | 1 | BCC | 前 22 字节异或校验 |
| 24 | 1 | `0x7D` | 帧尾 |

> 实际指令帧使用前 9 字节数据 + BCC + 帧尾 = 11 字节发送，24 字节为反馈帧接收格式。

### 反馈帧（STM32 → 主控）

包含速度反馈、IMU 六轴数据、电池电压、急停状态。IMU 原始值为 int16，需按量程换算：

- **陀螺仪**：`raw / 32768.0 * 250.0` (°/s)，再转弧度
- **加速度计**：`raw / 32768.0 * 2.0` (g)，再乘 9.81 转为 m/s²

---

## ROS2 话题一览

| Topic | 消息类型 | 发布者 | 订阅者 | 说明 |
|-------|---------|--------|--------|------|
| `/cmd_vel` | `geometry_msgs/Twist` | teleop / obstacle_avoidance / move_* | chassis_driver | 速度指令 |
| `/odom` | `nav_msgs/Odometry` | chassis_driver | — | 里程计 |
| `/imu/data` | `sensor_msgs/Imu` | chassis_driver | — | IMU 六轴 |
| `/battery_voltage` | `std_msgs/Float32` | chassis_driver | — | 电池电压 |
| `/emergency_stop` | `std_msgs/Bool` | chassis_driver | — | 急停状态 |
| `/scan` | `sensor_msgs/LaserScan` | ldlidar_ros2 | obstacle_avoidance / lidar_simple / lidar_visualizer | 雷达扫描 |
| `/pointcloud2d` | `sensor_msgs/PointCloud` | ldlidar_ros2 | RViZ2 | 二维点云 |

---

## 启动流程

### 步骤一：启动底盘系统

```bash
cd ~/Desktop/"Automatic obstacle-avoiding car"
bash scripts/tools/start_car.sh
# 该脚本加载 ROS2 环境，启动 turn_on_wheeltec_robot 包
```

### 步骤二：启动底盘驱动节点

```bash
# 新终端
source /opt/ros/humble/setup.bash
source ~/Desktop/"Automatic obstacle-avoiding car"/install/setup.bash

# 根据实际串口端口调整参数
ros2 run chassis_driver chassis_node --ros-args -p port:=/dev/ttyACM1
```

成功输出：
```
[INFO] [chassis_driver]: 串口已打开: /dev/ttyACM1 @ 115200
[INFO] [chassis_driver]: 底盘驱动节点启动完成
```

### 步骤三：启动激光雷达

```bash
# 新终端
source /opt/ros/humble/setup.bash
source ~/Desktop/"Automatic obstacle-avoiding car"/install/setup.bash

ros2 launch ldlidar_ros2 ld19.launch.py
```

### 步骤四（可选）：启动自主避障

```bash
# 新终端
source /opt/ros/humble/setup.bash
source ~/Desktop/"Automatic obstacle-avoiding car"/install/setup.bash

python3 scripts/navigation/obstacle_avoidance.py
```

> **安全提示**：启动避障前确保机器人处于开阔区域，`safe_distance` 参数根据环境调整。

### 步骤五（可选）：键盘遥控

```bash
sudo apt install ros-humble-teleop-twist-keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| 按键 | 动作 |
|------|------|
| `i` / `↑` | 前进 |
| `k` / `↓` | 后退 |
| `j` / `←` | 左转 |
| `l` / `→` | 右转 |
| `Space` | 急停 |

### 步骤六（可选）：RViZ2 可视化

```bash
ros2 launch ldlidar_ros2 viewer_ld19.launch.py
# 同时启动雷达节点和 RViZ2，自动加载预置配置
```

### 步骤七：远程点云可视化 (Foxglove)

```bash
# 香橙派端
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765

# PC端打开 Foxglove，输入香橙派 IP 地址连接
```

### 紧急停止

```bash
python3 scripts/tools/stop.py
# 直连串口连续发送 5 次停止帧，绕过 ROS2
```

---

## 测试与调试

### 串口通信测试

```bash
python3 scripts/tools/测试串口.py
# 3 秒内接收反馈帧，>=50 帧表示通信正常
```

### 雷达数据测试

```bash
python3 scripts/lidar/lidar_simple.py     # 文本监控
python3 scripts/lidar/lidar_visualizer.py # 极坐标图保存到 /tmp/lidar_scan.png
```

### 底盘速度测试

```bash
python3 scripts/tools/test_send.py
# 3 秒倒计时后发送 0.3 m/s 前进，再 3 秒后停止
```

### 常用调试命令

```bash
# 查看串口设备
ls /dev/tty*

# 查看活跃节点
ros2 node list

# 查看话题列表
ros2 topic list -t

# 查看话题频率
ros2 topic hz /scan
ros2 topic hz /odom

# 查看话题带宽
ros2 topic bw /scan

# 实时查看话题数据
ros2 topic echo /battery_voltage
ros2 topic echo /emergency_stop

# 查看节点信息
ros2 node info /chassis_driver

# 命令行发送速度指令
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

---

## 开发指南

### 添加新的 ROS2 Python 节点

1. 在 `chassis_driver/chassis_driver/` 下创建新文件（或新建独立包）
2. 继承 `rclpy.node.Node`，声明参数和订阅/发布
3. 在 `setup.py` 的 `entry_points` 中注册入口点
4. 重新 `colcon build --packages-select chassis_driver`

```python
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')
        self.declare_parameter('speed', 0.1)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        msg = Twist()
        msg.linear.x = self.get_parameter('speed').value
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 修改避障参数

所有避障行为参数均通过 ROS2 参数声明，支持运行时动态配置：

```bash
# 调整安全距离为 0.3m
python3 scripts/navigation/obstacle_avoidance.py --ros-args -p safe_distance:=0.3

# 调整前进速度
python3 scripts/navigation/obstacle_avoidance.py --ros-args -p linear_speed:=0.12
```

### 修改串口协议

如需适配不同底盘固件，修改 `chassis_node.py` 中的 `send_speed()` 和 `parse_feedback()` 方法：

- `send_speed()`：指令帧构建逻辑（速度转换、帧结构）
- `parse_feedback()`：反馈帧解析逻辑（字段偏移、量程换算）

### 代码规范

底盘驱动包内置 lint 测试，确保代码质量：

```bash
colcon test --packages-select chassis_driver
# 测试项: ament_flake8 (风格), ament_pep257 (文档字符串), ament_copyright (版权)
```

### 扩展建议

| 扩展方向 | 建议方法 |
|---------|---------|
| 导航建图 | 集成 Nav2 + SLAM Toolbox，订阅 `/scan` 和 `/odom` |
| 路径规划 | 使用 Nav2 的 BT 行为树替代简单状态机 |
| 多传感器融合 | 用 `robot_localization` 融合 `/odom` + `/imu/data` |
| 摄像头 SLAM | 通过 ORB-SLAM3 的 ROS 节点接入相机话题 |
| Web 监控 | 用 Foxglove Studio 或 web_video_server 远程查看 |

---

## 常见问题

### 串口打开失败

**原因**：端口号错误、权限不足或设备未连接。

**解决**：
```bash
ls /dev/tty*                              # 确认端口号
sudo chmod 666 /dev/ttyACM0               # 临时赋权
sudo usermod -a -G dialout $USER          # 永久授权（需重新登录）
```

### 节点找不到

**原因**：未加载工作空间环境变量。

**解决**：每个新终端执行：
```bash
source ~/Desktop/"Automatic obstacle-avoiding car"/install/setup.bash
```

### 雷达无数据

**原因**：串口端口不正确、波特率不匹配或雷达未上电。

**解决**：检查 `port_name` 和 `serial_baudrate`（LD19 为 230400），确认雷达指示灯正常闪烁。

### 机器人不响应指令

**原因**：看门狗超时自动停车，或底盘节点未正确启动。

**解决**：
```bash
ros2 topic list                    # 确认 /cmd_vel 存在
# 持续发送指令（去掉 --once 参数）
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

### 编译错误

**原因**：依赖包缺失或 ROS2 环境未加载。

**解决**：
```bash
sudo apt install \
  ros-humble-rclcpp \
  ros-humble-sensor-msgs \
  ros-humble-geometry-msgs \
  ros-humble-nav-msgs \
  ros-humble-std-msgs
```

### ORB-SLAM3 编译失败

**原因**：第三方库（DBoW2/g2o/Sophus/Pangolin）未构建或 OpenCV/Eigen3 版本不匹配。

**解决**：
```bash
# 先构建第三方库
cd ORB-SLAM3/Thirdparty/DBoW2 && mkdir build && cd build && cmake .. && make -j
cd ../../g2o && mkdir build && cd build && cmake .. && make -j
cd ../../Sophus && mkdir build && cd build && cmake .. && make -j
# 再构建 Pangolin
cd ../../Pangolin && mkdir build && cd build && cmake .. && make -j
# 最后构建 ORB-SLAM3
cd ../../../ && ./build.sh
```
