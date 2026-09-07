# Linux 安装与排查

完整安装命令见[根目录 README](../README.md)。推荐 Ubuntu 22.04 / ROS 2 Humble，Node.js 24，pnpm 11.19.0。

## 安装后启动

在仓库根目录运行 `./setup.sh`，再执行 `./start.sh`；ROS 模式使用 `./setup.sh --ros` 和 `./start_ros2.sh`。原项目从 Windows 迁移而来，不要复制 Windows 的 node_modules 或构建缓存到 Linux。

必须保留 pnpm-lock.yaml 和 public/assets/farm 内全部素材。本地运行不需要 OpenAI、Cloudflare 或 Poly Haven 的账号/密钥。

## 常见问题

- **端口占用**：先用 Ctrl+C 停止已有服务，再启动；网页为 3000，桥接为 8765。不要同时启动独立网页与 ROS 网页服务器。
- **网页与 RViz 车辆不同步**：通过 `./start_ros2.sh` 启动，打开首页后应显示“ROS 仿真已同步”。单独 `./start.sh` 是独立仿真。
- **ROS 话题不可见**：新终端先 `source ros_ws/env.sh`，核对 ROS_DOMAIN_ID（默认 77）。
- **画面卡顿**：选择低画质并启用浏览器硬件加速；软件渲染会大幅降低帧率，相机输出也受影响。
- **缺少 ROS**：安装 Humble Desktop；其他安装位置可通过 COTTON_ROS_SETUP 指定 setup.bash，但其他 ROS 发行版尚未验收。
- **修改后未生效**：停止服务后执行 `./start_ros2.sh --build` 或 `./start.sh --build`，再刷新页面。
- **可选 linux-tools 目录**：仅供本地工具使用，不随仓库分发；正常安装使用 PATH 中的 Node/pnpm。

固定步长并不代表硬实时。CPU 过载会丢弃积压步数；长时间卡顿、指令中断、定位中断可能触发停车。不要为了消除停车现象直接关闭看门狗。

## ROS 依赖安装

先按 [ROS 官方说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)安装 Humble Desktop，然后在仓库根目录执行：

```bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-pip
# 未初始化过 rosdep 的机器先运行：sudo rosdep init
rosdep update
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros_ws/src --ignore-src -r -y --rosdistro humble
./setup.sh --ros
```

启动：`./start_ros2.sh`。仅网页模式不需要安装 ROS。
