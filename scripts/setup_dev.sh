#!/usr/bin/env bash
# Phase-2 development environment (BUILD_PLAN 2.1): Ubuntu 24.04 + ROS 2 Jazzy + PX4 v1.15 SITL.
# Idempotent. Prints every sudo command and asks before running it. NOT RUN on the Windows dev machine.
set -euo pipefail
PX4_TAG=v1.15.4
WS="$(cd "$(dirname "$0")/.." && pwd)"
SRC="${HOME}/src"
ask() { echo; echo "About to run with sudo:"; printf '  %s\n' "$@"; read -r -p "Proceed? [y/N] " a; [[ "$a" == "y" ]]; }

. /etc/os-release
[[ "${VERSION_ID}" == "24.04" ]] || { echo "Expected Ubuntu 24.04, found ${VERSION_ID}"; exit 1; }

if ! dpkg -s ros-jazzy-ros-base >/dev/null 2>&1; then
  CMDS=("apt-get update" "apt-get install -y software-properties-common curl"
        "add-apt-repository -y universe"
        "curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg"
        "sh -c 'echo deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main > /etc/apt/sources.list.d/ros2.list'"
        "apt-get update" "apt-get install -y ros-jazzy-ros-base ros-dev-tools python3-colcon-common-extensions")
  ask "${CMDS[@]}" && for c in "${CMDS[@]}"; do sudo bash -c "$c"; done
fi

mkdir -p "${SRC}"
if [[ ! -d "${SRC}/PX4-Autopilot" ]]; then
  git clone --recursive --branch "${PX4_TAG}" https://github.com/PX4/PX4-Autopilot.git "${SRC}/PX4-Autopilot"
  echo "PX4's ubuntu.sh installs the toolchain and the Gazebo version this tag expects (sudo inside):"
  ask "bash ${SRC}/PX4-Autopilot/Tools/setup/ubuntu.sh" && bash "${SRC}/PX4-Autopilot/Tools/setup/ubuntu.sh"
fi

if ! command -v MicroXRCEAgent >/dev/null; then
  git clone --branch v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "${SRC}/Micro-XRCE-DDS-Agent" || true
  cmake -S "${SRC}/Micro-XRCE-DDS-Agent" -B "${SRC}/Micro-XRCE-DDS-Agent/build"
  make -C "${SRC}/Micro-XRCE-DDS-Agent/build" -j"$(nproc)"
  ask "make -C ${SRC}/Micro-XRCE-DDS-Agent/build install" "ldconfig" \
    && sudo make -C "${SRC}/Micro-XRCE-DDS-Agent/build" install && sudo ldconfig
fi

[[ -d "${WS}/ros2_ws/src/px4_msgs" ]] || \
  git clone --branch release/1.15 https://github.com/PX4/px4_msgs.git "${WS}/ros2_ws/src/px4_msgs"

python3 -m venv --system-site-packages "${WS}/.venv-ros" && "${WS}/.venv-ros/bin/pip" install -e "${WS}[dev]"
( source /opt/ros/jazzy/setup.bash && cd "${WS}/ros2_ws" && colcon build --symlink-install )
echo "Done. Start SITL with:  make px4-sitl   (HEADLESS=1, one vehicle)"
