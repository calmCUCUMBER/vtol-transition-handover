#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
set -u
p="${PX4_MSG_PREFIX:-${CH3_PX4_ROOT:?Set CH3_PX4_ROOT or PX4_MSG_PREFIX}/ros2_ws/install_ca/px4_msgs}"
export PYTHONPATH="$p/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$p/lib:${LD_LIBRARY_PATH:-}"
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1
exec /usr/bin/python3 -u "$(dirname "$0")/pitot.py" "$@"
