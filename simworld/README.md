# CottonSim 网页与仿真核心

安装和一键启动见[根目录 README](../README.md)，排查见 [LINUX.md](LINUX.md)，ROS 话题见[ROS 文档](../ros_ws/README.md)。

## 开发

在此目录运行：

```bash
pnpm install --frozen-lockfile
pnpm dev --hostname 127.0.0.1 --port 3000
pnpm test
pnpm exec tsc --noEmit --incremental false
pnpm build
```

独立开发服务器默认在浏览器中运行动力学；ROS 模式由根目录启动脚本配置，后台核心在 Node 中运行。不要同时启动多个 3000 端口服务。

## 操作

W/S 前后，A/D 旋转，Q/E 横移，空格急停。按钮按住行驶、松开停车；单轮模式只修改指定轮子。右下角小眼睛隐藏/恢复界面；视角下方切换高/低画质，浏览器记住选择。

低画质降低像素比例、关闭实时阴影与环境遮蔽，主画面上限约 30 fps；保留农场几何和传感器配置。相机图像的视觉效果随画质变化，实际采集频率取决于渲染能力。

## 配置入口

| 文件 | 内容 |
| --- | --- |
| `app/vehicle-config.mjs` | 尺寸、轮布局、质量、转角/轮速限制、200 Hz 步长 |
| `app/sensor-config.mjs` | 双 RTK、六轴 IMU、四相机、36 线雷达及地理原点 |
| `app/dynamics.mjs` | 惯性、摩擦、滑移、碰撞与车轮执行器 |
| `app/growth-stages.mjs` | 五个棉花阶段 |
| `app/world.ts` | 三维视图、交互、画质与浏览器控制 API |
| `runtime/core.mjs` | ROS 模式后台调度、控制权与看门狗 |

车辆局部坐标 +X 左、+Y 上、+Z 前，转换到 ROS FLU：`[x_ros,y_ros,z_ros]=[z_scene,x_scene,y_scene]`。前左、前右、后左、后右分别为 FL、FR、RL、RR；每轮 ±90°、±60 rpm。固定前轮路径跟踪由 ROS 节点完成。

## 浏览器控制 API

```js
window.cottonSim.state();
window.cottonSim.drive({forwardMps: 1, leftMps: 0, yawRate: 0.2});
window.cottonSim.command({fl: {steerDeg: 20, rpm: 15}});
window.cottonSim.stop();
window.cottonSim.emergencyStop();
window.cottonSim.pause(true);
window.cottonSim.step(); // 暂停状态下单步
window.cottonSim.reset();
window.cottonSim.growthStage('opening');
window.cottonSim.view('front'); // orbit/follow/front/rear/left/right
window.cottonSim.quality('low'); // high/low，仅改变渲染
```

阶段值：seedling、squaring、flowering、boll、opening。ROS 模式需要先有对应控制权；画质和视角是本地显示设置。切换阶段保留车辆状态，并使后台雷达与地图清空旧阶段数据。

`state()` 包含位置、航向、速度、车轮目标/反馈、暂停状态、视角和画质；ROS 模式还包含控制权、连接状态和场景版本。仿真是未标定原型，具体限制见根目录 README。
