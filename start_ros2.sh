#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ "${1:-}" == '--stop-path' ]]; then
  source ros_ws/env.sh
  exec ros2 service call /sim/path/clear std_srvs/srv/Trigger '{}'
fi
export COTTON_RVIZ=true
exec ./ros_ws/start.sh "$@"
