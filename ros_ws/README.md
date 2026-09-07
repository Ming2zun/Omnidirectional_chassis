# CottonSim ROS 2

在外层项目目录运行 `./start.sh --ros`，打开 **http://127.0.0.1:3000/**。首次会编译 ROS 工作区；改代码后用 `./start.sh --ros --build`。Ctrl+C 停止全部进程。普通 `./start.sh` 仍是独立网页模式。ROS 启动时首页自动连接后台核心，不需要 `?ros=1`；页面显示「ROS 仿真已同步」后即可操作。晚开页面或刷新会接收当前车辆状态，不会重置车辆。连接中断时禁用控制，不会切换到独立仿真。

新 ROS 终端先执行（从外层项目目录）：

```bash
source ros_ws/env.sh
```

默认 `ROS_DOMAIN_ID=77`、只使用本机网络，与本机其他 ROS 项目隔离。需要另一个域时，在启动前设置 `COTTON_ROS_DOMAIN_ID`，所有联调终端保持一致。使用 ROS 2 Humble 和系统时间，不发布 `/clock`，不设置 `use_sim_time=true`。

## 控车

网页点击「ROS 控制」，或执行：

```bash
ros2 service call /sim/ros_control std_srvs/srv/SetBool '{data: true}'
ros2 topic pub -r 20 /sim/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 1.0, y: 0.0}, angular: {z: 0.0}}'
```

x 前进、y 左横移（m/s），z 左转角速度（rad/s）。停止发布后自动停车。网页点击「手动接管」切回手动。

独立四轮接口沿用参考项目的消息定义，顺序 **FL、FR、RL、RR**：

```bash
ros2 topic pub -r 20 /four_ws_joint_commands four_ws_msgs/msg/FourWsCommand '{steering_angles: [0.0, 0.0, 0.0, 0.0], wheel_velocities: [1.0, 0.0, 0.0, 0.0]}'
```

角度用 rad，轮速用 rad/s。上例仅驱动左前轮；此接口一次给出全部四轮目标。范围 ±π/2、±2π rad/s（60 rpm）。四轮正方向相同，不沿用参考 Gazebo 模型的右轮反号，也不接受超出 ±90° 的连续关节角。

`cotton_four_ws_controller` 参考 `four_ws_controller.py` 的命令/反馈结构，以实际轮角做转向对齐、监测指令和反馈超时。当前动力学代替 Gazebo 关节执行器，执行器限速只在 JS 中处理一次；本版没有启动 ros2_control controller_manager 或 Gazebo 插件。

急停锁存，必须显式解除。以下服务返回“已排队”；执行结果见 `/sim/command_status` 和 `/sim/status`。

```bash
ros2 service call /sim/emergency_stop std_srvs/srv/Trigger '{}'
ros2 service call /sim/clear_emergency std_srvs/srv/Trigger '{}'
ros2 service call /sim/pause std_srvs/srv/SetBool '{data: true}'
ros2 service call /sim/reset std_srvs/srv/Trigger '{}'
```

暂停、重置需要 ROS 控制权。重置不回拨系统时间，急停不会被重置解除。控制输入超过 0.3 秒、关节反馈超过 0.3 秒，ROS 控制器停车；核心另有 0.5 秒单调时钟看门狗。丢失桥接或调度长时间阻塞时停车并回到手动，重连不重放旧指令。

## 数据

| 话题 | 类型 | 配置频率 |
|---|---|---|
| `/sim/imu/data_raw` | sensor_msgs/Imu | 100 Hz |
| `/sim/rtk/front/fix`、`/sim/rtk/rear/fix` | sensor_msgs/NavSatFix | 各 10 Hz |
| `/sim/lidar/points` | sensor_msgs/PointCloud2 | 10 Hz |
| `/sim/camera/{front,rear,left,right}/image_raw` | sensor_msgs/Image，rgb8，320×180 | 各最高 5 Hz，取决于渲染性能 |
| `/sim/camera/{方向}/camera_info` | sensor_msgs/CameraInfo | 与图像同步 |
| `/joint_states` | sensor_msgs/JointState | 50 Hz |
| `/sim/ground_truth/odom` | nav_msgs/Odometry | 50 Hz，仅真值验证 |
| `/sim/status`、`/sim/command_status`、`/sim/config` | std_msgs/String（JSON） | 状态、执行确认、配置 |

传感器和真值使用 SensorData QoS；订阅端可选 best effort。不要把真值里程计当成真实定位输出。

配置唯一入口是 `../simworld/app/sensor-config.mjs` 和 `vehicle-config.mjs`，桥接从核心握手获取外参、尺寸，不维护第二份车型配置。物理 200 Hz，控制器 50 Hz。传感器使用测量时刻的系统时间，网络到达时不重盖时间戳；暂停不重复发布旧测量。

初始车辆原点对应纬度 31.241423、经度 119.23123、高度 2 m，车头默认正北。`sim_world` 为该点的局部 ENU；场景 +X 东、-Z 北。导航 TF 为 `map → base_link → 传感器/车轮`；`map → sim_world` 为恒等静态变换，仅用于真值对照。`map` 与 `sim_world` 共享固定 ENU 原点，相机另有光学坐标系。

高度 2 m 目前作为 WGS84 椭球高配置（未做大地水准面改正）；两个 RTK 天线叠加 3.03 m 安装高度，静止读数约 5.03 m。IMU 为理想六轴比力和角速度，静止 z≈+9.80665，姿态字段标记不可用，不把真值姿态当作 IMU 测量。

雷达是明确的 `ideal_36_snapshot`：36 线、垂直 -20° 至 +15°、水平每 2°、30 m 量程；地面及植株/设施采用简化几何，非网格精确碰撞、非厂家标定。PointCloud2 字段 x/y/z/intensity/ring/time，所有点的 time=0（瞬时快照），尚未模拟逐点扫描运动畸变，不能作为实物 LIO 性能依据。

四路图像需要保持 ROS 模式网页打开；异步读回图像并保留采样时间，超过配置的 maxLatencyMs 丢弃。软件渲染可能远低于 5 Hz，并有秒级延迟；不要把配置频率当作实测结果。RTK、IMU、点云不依赖网页是否打开。

## 可选路径跟踪

提供 `path_follower` 节点，借鉴参考项目的前视点和四向行驶选择；`start_ros2.sh` 自动启动。订阅 `/sim/path`（nav_msgs/Path）和 `/sim/localization/odom`，输出 `/sim/cmd_vel`。两者默认在 `map`；控制订阅不接收历史保留路径，避免重启后重放。尚未接入避障规划。

仅做真值闭环试验时可显式重映射：

```bash
ros2 run cotton_sim_bridge path_follower --ros-args -p frame_id:=sim_world -r /sim/localization/odom:=/sim/ground_truth/odom
```

## 检查

```bash
# 从外层目录执行；后两项需要服务运行，运动验收会移动车辆。
source ros_ws/env.sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest ros_ws/src/cotton_sim_bridge/test -q
python3 ros_ws/scripts/check_integration.py
python3 ros_ws/scripts/check_cameras.py  # 运行期间保持 ROS 模式网页打开
```

Node 回归：在内层 simworld 中执行 `pnpm test`；结果与截图保存在 `simworld/outputs/linux/`。新的 Linux 机器需安装 requirements.txt 中的 WebSocket 依赖，以及 package.xml 声明的 ROS 依赖。本机 Python WebSocket 库隔离在 vendor/，不更改系统包。


## RViz / map 定位 / 激光建图

外层运行 `./start_ros2.sh`，启动网页、仿真、ROS 桥接、双 RTK 里程计、KISS-ICP、四轮控制器、路径跟踪和 RViz。更新源码或首次安装运行 `./start_ros2.sh --build`。Ctrl+C 或关闭 RViz 结束整组服务。

网页查看同一辆车：<http://127.0.0.1:3000/>。

RViz 使用参考项目的 **test_c/LineDrawTool** 插件，左侧 **LineDraw 控制** 面板：

1. 点 **打点**，在地图上连续左键添加航点（建议从车附近开始）。
2. 点 **发布**，或在视图内右键，生成带圆角和插值的路径并申请 ROS 控制，开始跟踪。
3. 点 **清除** 清除路径并停车；也可另开终端执行 `./start_ros2.sh --stop-path`。网页急停始终有效。

拐角半径默认 1.5 m，采样间距 0.2 m，在 Tool Properties 的 Click Path Tool 下调整。边长不足以容纳圆角时插件会说明原因；缩小半径或拉大航点间距。路径通过 `/test_c/click_path_request` → `/sim/path` → `/sim/cmd_vel` → 四轮控制器。使用地图 XY 平面投影，点击点云也不会把地面路径抬高。没有复用参考项目的农具控制或自定义 Lane 消息。

车辆、规划路径、RTK/ICP 轨迹、配准点云和局部点云地图全部显示在 **map**。车辆 MarkerArray 使用实际车轮 TF 显示四轮转向及滚动。

| 话题 | 类型 / 含义 |
|---|---|
| `/sim/rtk/odom` | nav_msgs/Odometry，双 RTK 解算车辆原点，10 Hz，map / base_link |
| `/sim/localization/odom` | nav_msgs/Odometry，当前控制器采用的 RTK 定位 |
| `/sim/rtk/path` | nav_msgs/Path，RTK 行驶轨迹 |
| `/sim/slam/odom` | nav_msgs/Odometry，RTK 辅助 ICP 位姿，map / slam_base_link |
| `/sim/slam/registered_points` | sensor_msgs/PointCloud2，当前扫描配准到 map |
| `/sim/slam/local_map` | sensor_msgs/PointCloud2，map 下滚动局部地图，1 Hz |
| `/sim/slam/path` | nav_msgs/Path，ICP 轨迹 |
| `/sim/vehicle_markers` | visualization_msgs/MarkerArray，车辆显示 |

定位参考 odomtra.py 的 ENU 和杆臂补偿思路，使用标准 Odometry。原点固定为配置中的纬度 **31.241423**、经度 **119.23123**、椭球高 **2 m**，不会重新平均启动位置。map 的 x 东、y 北、z 上，初始车头正北（yaw=π/2）。WGS84 ECEF→ENU 转换与仿真生成经纬度的算法互逆。前后 RTK 同时间戳配对，基线求航向，并按实际安装位置补偿天线到车体原点的偏移；不继承参考实车的 -2.7° 航向偏置。

导航和车辆 TF 使用 RTK，不订阅真值里程计。`/sim/ground_truth/odom` 保留在 sim_world 供验收；不再发布竞争的 sim_world→base_link。ICP 使用独立 slam_base_link 消息，不争用车辆 TF。

本地算法选用 `/home/boxing/lg/test/src/kiss-icp` 中已有 RTK 先验的 KISS-ICP 核心；依赖源码和许可已复制到本工作区，不依赖原目录的构建缓存。当前雷达是瞬时快照，所以关闭去畸变；未接入 IMU/视觉融合，未提供回环闭合。这是 RTK 辅助激光配准和局部建图，不能当作纯激光或 GNSS 失锁下的定位能力验收。细节见 [建图包说明](src/cotton_sim_slam/README.md)。

控制默认最高 1 m/s，使用固定车头的几何前视跟踪：FL/FR 始终为前轮，路径跟踪不再自动选择横移或倒退方向，linear.y 恒为 0、linear.x 非负。目标偏离车头超过 60° 时先原地转动车头，再向前跟踪；普通转弯按曲率降速，使角速度不超过 0.5 rad/s。四轮仍协调转向。手动横移及直接速度/四轮接口继续可用。仍无绕障，急弯会有切弯误差。手动接管、急停、暂停、重置或定位反馈中断取消旧路径，恢复后需要重新发布。重置同时清除点云局部地图和轨迹。

验收（保持启动脚本运行）：

```bash
source ros_ws/env.sh
python3 ros_ws/scripts/check_map.py
python3 ros_ws/scripts/check_rviz_path.py
```

本轮 Linux 验收：4 个 ROS 包编译成功，14 项 Python 测试通过；RTK/ICP 里程计及配准点云实测 10 Hz，局部地图 1 Hz。带拐角路径终点误差约 0.14 m，RTK 对时间插值真值最大差小于 1 mm。实际鼠标操作 LineDraw 发布 25 点路径，到点停车及清除入口通过。原有 9 组传感器/运动/急停/暂停回归通过。记录：`../simworld/outputs/linux/ros-map.json`、`ros-plugin-gui.json` 和 `ros-map-rviz.png`。这些是理想传感器仿真下的接口验收数据，不代表实车定位精度。

生长阶段默认吐絮期（白色棉花）。阶段切换增加 sceneRevision，丢弃旧版本雷达任务，并清空 ICP 配准点云和局部地图；暂停时切换也会清空，恢复后采集新阶段。切换保持车辆位置和控制权，ROS 控车期间也可从网页切换环境。联调需打开 `http://127.0.0.1:3000/`，首页自动连接 ROS 后台车辆；稍后打开或刷新页面会同步最新状态。回归脚本：`python3 ros_ws/scripts/check_growth_cloud.py`。

## 高度分割与 80 m 累积点云

当前静止吐絮期实测 `/sim/slam/registered_points` 的最低 Z 为约 `9.5e-8 m`，即 map 地面 Z≈0；采样中约 77% 点低于 0.15 m。

新增 `/sim/segmentation/accumulated_points`（sensor_msgs/PointCloud2，map）：订阅每帧 SLAM 配准点云，删除 **Z < 0.15 m** 的点，以 **0.2 m 体素**去重并累积。以车辆当前定位为圆心，保留**水平半径 80 m** 内的历史点，移出范围后删除；这是随车移动的范围，Z 阈值则是 map 绝对高度。80 m 是累积保留范围，雷达单帧量程仍为 30 m，因此需要行驶扫描后逐步覆盖。

RViz 默认仅开启这份累积点云，关闭原来的 Registered lidar / ICP local map 显示；车辆和路径照常显示。输出频率 1 Hz，RViz Decay Time=0（累积在节点内完成），使用 transient-local QoS，重新打开显示时能获取最新结果。

参数文件：[config/segmentation.yaml](src/cotton_sim_bridge/config/segmentation.yaml)。修改 `min_z_m`、`radius_m`、`voxel_size_m` 或 `publish_hz` 后重启 `./start_ros2.sh` 生效。最多保留 500000 个体素，达到容量时淘汰最早加入的体素，参数 `max_voxels` 可调整。

切换生长阶段、车辆重置和仿真会话改变时同步清空累积云，防止历史环境残留。此处是简单高度阈值分割，适用于当前平坦地面，不是斜坡地形分割或避障算法。

验收：`source ros_ws/env.sh` 后运行 `python3 ros_ws/scripts/check_segmentation.py`。结果保存在 `../simworld/outputs/linux/ros-segmentation.json`。

浏览器同步回归（会驱动车辆并暂停）：先启动 ROS 服务，在外层 source ros_ws/env.sh 后运行 `python3 ros_ws/scripts/check_browser_pose.py`，再在内层运行 `node scripts/check-browser-sync.mjs ros`，验证行驶后打开首页、刷新与 ROS 位置一致。

### 横移转向连续性

`config/controller.yaml`（源码目录 `src/cotton_sim_bridge` 下）的 `boundary_hold_deg` 默认 5°，启动时读取，修改后重启 ROS 服务；设为 0 可关闭。速度控制接近 ±90° 时沿用上一次目标转角分支，在窄范围内将目标夹到同侧机械限位，轮速按目标接地点速度在该方向上的投影计算，避免微小纠偏反复触发近 180° 翻转。此时允许小幅运动学近似（未饱和时单轮接地点速度误差上限为目标速度的 sin(5°)，约 8.7%），并非突破机械限位或完全等效的轮角解。超过保持范围仍使用原来的精确解，误差大于 3° 仍停车等待对齐。单轮直接指令不做近似；超时、控制权切换后清除分支记忆。

无需启动服务即可执行闭环回放：外层 `source ros_ws/env.sh` 后运行 `python3 ros_ws/scripts/check_steering_continuity.py`，调用真实 Python 控制器与 JS 动力学，比较横移纠偏过零时的停车帧数，并验证大角度转向保护。

控制器仅在 ROS 拥有控制权、未暂停/急停且状态新鲜时接收运动指令。控制权变化、重置或反馈/指令超时会清除目标，恢复后需新指令；非法轮角反馈不能解除对齐保护。位于瞬时转弯中心的零速轮保留目标角，避免无谓回正。

核心调度滞后超过 50 ms 时丢弃积压步数并计入 droppedSteps；低于 500 ms 的短暂调度延迟不撤销控制权，原有 500 ms 指令看门狗继续生效。滞后达到 500 ms 时仍停车、清除命令并切回手动，需要重新取得控制权。这是非实时系统的容错处理，不保证过载时仍保持传感器标称频率。

固定车头闭环回放：`python3 ros_ws/scripts/check_fixed_front.py`（先 source ros_ws/env.sh），覆盖直角弯与后方目标，使用实际路径跟踪器、四轮控制器和 JS 动力学。
