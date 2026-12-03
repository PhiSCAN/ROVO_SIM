#!/usr/bin/env bash
# Attach a local Gazebo GUI to the headless simulation running on the Orin.
# Run this on the client PC, on the same LAN as the Orin.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "${SCRIPT_DIR}")"
GZ_PARTITION="${GZ_PARTITION:-rovo_sim}"
export GZ_PARTITION

# Source the requested ROS environment when available. The GUI itself uses
# Gazebo Transport and does not require ROS nodes to be launched on this PC.
if [[ -n "${ROS_SETUP:-}" ]]; then
  if [[ ! -f "${ROS_SETUP}" ]]; then
    echo "ERROR: ROS_SETUP does not exist: ${ROS_SETUP}" >&2
    exit 1
  fi
  # shellcheck source=/dev/null
  source "${ROS_SETUP}"
elif [[ -f "/opt/ros/${ROS_DISTRO:-rolling}/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "/opt/ros/${ROS_DISTRO:-rolling}/setup.bash"
fi

# If this checkout has been built on the client, source its Gazebo resources
# and plugins so custom models and visuals are available to the GUI.
if [[ -f "${PROJECT_DIR}/ros2_ws/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${PROJECT_DIR}/ros2_ws/install/setup.bash"
fi

# Resolve the terrain mesh and repository models if the client GUI requests
# them while rendering the server's scene.
export GZ_SIM_RESOURCE_PATH="${PROJECT_DIR}/models:${PROJECT_DIR}/ros2_ws/src/veera_simulator/meshes${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"

if ! command -v gz >/dev/null 2>&1; then
  echo "ERROR: Gazebo command 'gz' is not installed or not on PATH." >&2
  echo "Install a Gazebo Sim version compatible with the Orin server." >&2
  exit 1
fi

echo "[attach_gazebo_gui] Gazebo Transport partition=${GZ_PARTITION}"
if [[ -n "${GZ_IP:-}" ]]; then
  echo "[attach_gazebo_gui] binding advertised transport endpoints to ${GZ_IP}"
fi
echo "[attach_gazebo_gui] connecting to the discovered Gazebo server; Ctrl-C detaches the GUI"

exec gz sim -g "$@"
