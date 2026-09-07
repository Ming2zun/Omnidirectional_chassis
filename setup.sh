#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != '--ros' ) ]]; then
  echo '用法：./setup.sh [--ros]'; exit 1
fi
source simworld/scripts/linux-env.sh
(cd simworld && pnpm install --frozen-lockfile)
if [[ "${1:-}" == '--ros' ]]; then
  set +u
  source ros_ws/env.sh
  python3 -m pip install --target ros_ws/vendor --requirement ros_ws/requirements.txt
  python3 -c 'import websockets, numpy'
  command -v colcon >/dev/null || { echo '请安装 python3-colcon-common-extensions'; exit 1; }
  (cd ros_ws && colcon build --symlink-install --parallel-workers 2 --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3)
fi
(cd simworld && pnpm test && pnpm build)
echo '准备完成：./start.sh 启动网页，./start_ros2.sh 启动 ROS + RViz。'
