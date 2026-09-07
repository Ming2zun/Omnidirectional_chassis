#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source env.sh
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != '--build' ) ]]; then echo '用法：./start.sh --ros [--build]'; exit 1; fi
node -e 'const n=require("node:net");let left=2;for(const port of [3000,8765]){const s=n.createServer();s.once("error",e=>{console.error(`端口 ${port} 不可用，请停止已有服务：${e.message}`);process.exit(1)});s.listen(port,"127.0.0.1",()=>s.close(()=>{if(!--left)process.exit(0)}))}'
python3 -c 'import websockets' || { echo '请先执行：python3 -m pip install --target vendor -r requirements.txt'; exit 1; }
if [[ "${1:-}" == '--build' || ! -f install/cotton_sim_bridge/share/cotton_sim_bridge/package.xml || ( "${COTTON_RVIZ:-false}" == true && ! -f install/cotton_sim_bridge/lib/cotton_sim_bridge/segmented_cloud ) ]]; then
 colcon build --symlink-install --parallel-workers 2 --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
 source env.sh
fi
cd "$COTTON_ROOT/simworld"
if [[ "${1:-}" == '--build' || ! -f dist/server/index.js ]]; then pnpm build; fi
echo '[ROS 联调] http://127.0.0.1:3000/'
echo "[ROS 域] $ROS_DOMAIN_ID；另一个 ROS 终端先 source $COTTON_ROOT/ros_ws/env.sh"
if [[ "${COTTON_RVIZ:-false}" == true ]]; then echo '[RViz] LineDraw 控制面板：打点 → 发布开始跟踪；清除停车；./start_ros2.sh --stop-path 清除并停车。'; fi
echo '[控制] 网页点击 ROS 控制或调用 /sim/ros_control；Ctrl+C 关闭全部进程。'
exec ros2 launch cotton_sim_bridge sim.launch.py rviz:="${COTTON_RVIZ:-false}"
