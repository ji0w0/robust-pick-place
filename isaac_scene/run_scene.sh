#!/usr/bin/env bash
# pick_scene.py를 Isaac Sim의 Python 3.11로 실행한다. 인자는 그대로 넘긴다.
# 시스템 ROS 2(Python 3.12)의 rclpy는 3.11에서 불러올 수 없어, Isaac Sim에 든 ROS 2 라이브러리만 쓴다.
# 그래서 셸에서 이미 source한 ROS 경로를 지운다.
set -euo pipefail
venv="${ISAAC_VENV:-$HOME/isaac/env_isaaclab}"
bridge="$("$venv/bin/python" -c 'import isaacsim, os; print(os.path.dirname(isaacsim.__file__))')/exts/isaacsim.ros2.bridge"
here="$(dirname "$(readlink -f "$0")")"
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH \
  ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH="$bridge/jazzy/lib" \
  FASTRTPS_DEFAULT_PROFILES_FILE="$here/fastdds.xml" \
  "$venv/bin/python" "$here/pick_scene.py" "$@"
