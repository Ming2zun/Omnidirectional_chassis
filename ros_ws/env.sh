#!/usr/bin/env bash
_cotton_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
_cotton_ros_setup="${COTTON_ROS_SETUP:-/opt/ros/humble/setup.bash}"
if [[ ! -f "$_cotton_ros_setup" ]]; then
  echo "ROS 2 未安装：$_cotton_ros_setup；请先安装 Humble，或设置 COTTON_ROS_SETUP。" >&2
  unset _cotton_ws _cotton_ros_setup
  return 1 2>/dev/null || exit 1
fi
source "$_cotton_ros_setup"
unset _cotton_ros_setup
if [[ -f "$_cotton_ws/install/setup.bash" ]]; then source "$_cotton_ws/install/setup.bash"; fi
export PYTHONPATH="$_cotton_ws/vendor${PYTHONPATH:+:$PYTHONPATH}"
export COTTON_ROOT="$(dirname "$_cotton_ws")"
export ROS_DOMAIN_ID="${COTTON_ROS_DOMAIN_ID:-77}"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$_cotton_ws/log/ros"
source "$COTTON_ROOT/simworld/scripts/linux-env.sh"
unset _cotton_ws
