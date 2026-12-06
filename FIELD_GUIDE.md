# Scout + Piper + Mid‑360 真机操作指南

首轮用一台车跑通健康定位，再在近似路线做可重复的物理遮挡。低速人工操作，Piper 保持同一姿态，实验位姿不接控制。第二台车按同版复测，分别记录硬件、布置和变量。

## 1. 确认板卡和系统

```bash
tr -d '\0' </proc/device-tree/model; echo
uname -m
cat /etc/os-release
head -1 /etc/nv_tegra_release
ls /opt/ros
ip -br addr
df -h .
free -h
```

- **Ubuntu 20.04、ROS Noetic**。按后续步骤安装。若在 ARM64 上本机编译，先用 `-j1 -l1`。
- **Jetson Nano 原厂 JetPack 4、Ubuntu 18.04**。保留现有系统，先用 Livox 的 Melodic 路线采集原始 bag，在 Noetic 机器上完成首次适配和评分。这样的结果归为真机采集、离板估计。要测机载估计，需先验证可运行 Noetic 的 ARM64 用户空间。这一分支未在 Nano 上验证容器。Jetson Orin Nano 是不同平台，按实机型号和现有 ROS 版本判定。ROS 2 可采集原始传感器数据，本文启动文件面向 ROS 1。

参考 [NVIDIA 系统支持](https://developer.nvidia.com/embedded/faq) 和 [Livox ROS 驱动要求](https://github.com/Livox-SDK/livox_ros_driver2#11-os-requirements)。

## 2. 搭建专用 Noetic 工作区

在已装 Noetic 的 Ubuntu 20.04 环境，从克隆的 `scout-field` 根目录执行。按官方说明先安装 [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) 和 [Livox-SDK](https://github.com/Livox-SDK/Livox-SDK)。旧驱动包提供原版 FAST‑LIO2 依赖的消息类型，实际连接 Mid‑360 的只有 Driver 2。Driver 2 编译时间视板卡与内存而定。

```bash
source /opt/ros/noetic/setup.bash
sudo apt-get install git build-essential cmake python3-numpy python3-dev \
  libeigen3-dev libpcl-dev ros-noetic-pcl-ros ros-noetic-tf \
  ros-noetic-eigen-conversions ros-noetic-topic-tools ros-noetic-rosbag
mkdir -p ~/field_driver_ws/src ~/field_lio_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git \
  ~/field_driver_ws/src/livox_ros_driver2
(cd ~/field_driver_ws/src/livox_ros_driver2 && ./build.sh ROS1)
source ~/field_driver_ws/devel/setup.bash

git clone https://github.com/hku-mars/FAST_LIO.git ~/field_lio_ws/src/FAST_LIO
git -C ~/field_lio_ws/src/FAST_LIO checkout --detach 7cc4175de6f8ba2edf34bab02a42195b141027e9
git -C ~/field_lio_ws/src/FAST_LIO submodule update --init --recursive
git clone https://github.com/Livox-SDK/livox_ros_driver.git \
  ~/field_lio_ws/src/livox_ros_driver_source
ln -s "$PWD/ros/scout_lio_field" ~/field_lio_ws/src/scout_lio_field
(cd ~/field_lio_ws && catkin_make -j1 -l1)
source ~/field_lio_ws/devel/setup.bash
rosmsg md5 livox_ros_driver2/CustomMsg
rosmsg md5 livox_ros_driver/CustomMsg
git -C ~/field_lio_ws/src/FAST_LIO diff --exit-code
```

两个消息 MD5 必须一致。完成后为每台车记录 SDK 和驱动提交、FAST‑LIO2 提交与子模块、ROS/Ubuntu 版本和板卡。若已有工作区，可使用其经过核对的依赖；保留仓库分支和运行身份。

## 3. 连雷达并启动

把示例 IP 替换为这台车雷达有线网口的 IPv4 和这只雷达的当前地址。用 `ip route get` 核对实际接口和源 IP。生成独立配置，保留 Driver 2 SDK 官方模板的端口和物理坐标。

```bash
source ~/field_lio_ws/devel/setup.bash
HOST_IP=192.168.1.5
LIDAR_IP=192.168.1.12
ip route get "$LIDAR_IP"
mkdir -p ~/field-runs
python3 tools/configure_mid360.py \
  --template "$(rospack find livox_ros_driver2)/config/MID360_config.json" \
  --host-ip "$HOST_IP" --lidar-ip "$LIDAR_IP" \
  --output ~/field-runs/scout-a-mid360.json
```

同机运行时在每个终端先执行 `source ~/field_lio_ws/devel/setup.bash` 和 `export ROS_MASTER_URI=http://127.0.0.1:11321`。选空闲端口。若跨机，使用同一个可达的 ROS master 和对端可达的 ROS 网络地址。下列命令依次在四个终端启动。

```bash
roscore -p 11321
roslaunch scout_lio_field mid360_driver.launch config:="$HOME/field-runs/scout-a-mid360.json"
roslaunch scout_lio_field mid360_bridge.launch
roslaunch scout_lio_field stock_fastlio_mid360.launch
```

开跑前核对话题类型、频率和实际订阅：

```bash
rostopic type /livox/lidar
rostopic type /field/lidar_legacy
rostopic type /livox/imu
rostopic hz /livox/lidar
rostopic hz /livox/imu
rostopic hz /Odometry
rosnode info /laserMapping
```

| 话题 | 用途 |
| --- | --- |
| `/livox/lidar` | Driver 2 原始点云与每点时间 |
| `/livox/imu` | Mid‑360 内置 IMU，送原版 |
| `/field/lidar_legacy` | 原版兼容 CustomMsg，ROS 发布序号可变化 |
| `/field/lidar_geometry` | 共享几何观测，ring 来自原生 line |
| `/Odometry` | 原版公开位姿 |

启动保持静止，随后小范围移动验证方向。原版使用 Mid‑360 配置中的 LiDAR–内置 IMU 外参。底盘、参考装置或第二台车的外参须独立测量。不要将底盘外参载入原版去畸变配置。无输出先查设备与类型、源时间单调性、IMU/LiDAR 时间重叠和订阅。

## 4. 记录时钟、原始包和资源

在本仓库根目录启动观察器，运转完成后用 Ctrl-C 正常收尾。

```bash
RUN=~/field-runs/scout-a-clean-01
bash tools/observe.sh "$RUN"
```

观察器生成输入／位姿独立回执、几何资格与扫描间断三份 JSONL。给原版精简对照使用 `bash tools/observe.sh "$RUN" --wire-only`，此时关闭几何和间断诊断并保留独立收据。换终端在事件前录制同一窗口，优先写入外置 SSD。只录原始话题和原版位姿。独立参考若走 ROS，另把实际参考话题加入清单。

```bash
RUN=~/field-runs/scout-a-clean-01
rosbag record --lz4 --duration=60 -O "$RUN/field.bag" \
  /livox/lidar /livox/imu /Odometry
rosbag info "$RUN/field.bag"
rosparam dump "$RUN/ros-params.yaml"
```

从 `rosnode info /laserMapping`、`rosnode info /mid360_bridge` 等终端读本机实际 PID。替换下面的示例值，最好覆盖适配器、估计器、驱动与观测进程。

```bash
python3 tools/sample_resources.py "$RUN/resources.jsonl" estimator=1234 adapter=5678
```

采样保存 CPU tick、单调时间、RSS 及系统提供时的 PSS/SwapPss。报告 CPU 比例使用相邻样本的 tick 差除以 tick 频率，再除以实际时间差。PID 起始 tick 变化时分开计。报告哪些进程进入统计并标记写盘是否同时进行。

## 5. 真机证据和对照

1. **健康对照**。核验输入完整、独立位姿实收、几何布防。布防失败单独保留。重复运行用新目录，逐车登记配置、温度、路线和操作次数。
2. **真实退化**。固定遮挡方式、持续时间、路线和观察时段。用独立记录标记遮挡起止，并记录时间同步误差。固定车臂位置，以便区分环境遮挡和平台自身遮挡。
3. **同输入对照**。保存原始包，之后在全新专用会话、无同时真实 driver 的情况下原速重播，只播原始 LiDAR 和 IMU。先比较原版公开流与检测观察；机载研究版需要单独通过 MID360 私有重放和历史签收接口后再比较。

```bash
rosbag play --rate=1 "$RUN/field.bag" --topics /livox/lidar /livox/imu
```

4. **独立评分**。用外部位置参考和事前时间窗区分新位姿发布与有效位姿。保留缺失、迟到、超误差门、漏检及未布防。每个源键取第一次独立实收。只有起终点测量时报告闭合差与发布断档，连续有效位姿需要有覆盖故障窗口的独立参考。地图差异需要共同坐标、共同裁剪和同一取图时刻。
5. **论文产物**。每台车给出一张含遮挡、告警、实时实收、历史实收的时间线，一张同框架轨迹或局部图，以及一张资源和服务表。原版没有本项目历史流，缺项如实记缺测。保存短包、参考、逐次配置与关键回执摘要，避免保留重复 bag 和缓存。真机上估计和离板估计要分别标记。闭环影响另行验证。
