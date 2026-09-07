# Omnidirectional_chassis · 棉田四轮仿真

## 1. 下载

```bash
git clone https://github.com/Ming2zun/Omnidirectional_chassis.git
cd Omnidirectional_chassis
```

也可以在 GitHub 页面点击 **Code → Download ZIP**，解压后进入项目目录。

## 2. 启动

推荐 Ubuntu 22.04；先安装 **Node.js 24**，再安装 pnpm：

```bash
npm install -g pnpm@11.19.0
```

**只运行网页：**

```bash
./setup.sh       # 首次安装依赖、测试并构建
./start.sh       # 启动服务
```

打开 **http://127.0.0.1:3000/**。保持终端运行，按 **Ctrl+C** 停止。

**连接 ROS 2 和 RViz：**

先安装 ROS 2 Humble Desktop 及构建依赖，步骤见 [Linux 安装说明](simworld/LINUX.md#ros-依赖安装)，然后运行：

```bash
./setup.sh --ros     # 首次安装与构建
./start_ros2.sh      # 启动网页、ROS 和 RViz
```

打开同一个网页地址，等待“ROS 仿真已同步”。RViz 中点击 **打点 → 发布** 开始路径跟踪，**清除**停车。

- 修改代码后：停止服务，再运行 `./start.sh --build` 或 `./start_ros2.sh --build`。
- 画面卡顿：选择“低画质”；右下角小眼睛可隐藏操作面板。
- 其他 ROS 终端：先执行 `source ros_ws/env.sh`，默认域 ID 为 77。

## 3. 项目介绍

🎬 [观看 B 站演示视频](https://www.bilibili.com/video/BV1psbW6LEYy/)

使用 React、Three.js、Vinext 和自建 JavaScript 动力学，不需要 Gazebo。

- 高地隙四轮独立转向、独立驱动，转角 ±90°、轮速 ±60 rpm。
- 五个棉花生长阶段、六个视角，支持前后行驶、横移、转弯与原地旋转。
- ROS 模式后台动力学 200 Hz；双 RTK 10 Hz、IMU 100 Hz、36 线雷达 10 Hz，四路相机按渲染能力输出。
- RTK 定位、辅助 KISS-ICP 配准、80 m 范围点云累积过滤、RViz 路径跟踪。

![仿真界面](docs/preview.png)

车辆与传感器均为简化模型，尚未实车标定；当前建图依赖 RTK，控制器没有绕障功能。

[ROS 话题与控制接口](ros_ws/README.md) · [网页配置与 API](simworld/README.md) · [开发说明](CONTRIBUTING.md)

许可证见 [LICENSE](LICENSE)，第三方代码和素材说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。仓库只分发源码和本地素材，不包含依赖、缓存、日志或 Codex 配置。
