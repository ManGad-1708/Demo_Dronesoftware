#!/usr/bin/env bash
# Phase-2 development environment (BUILD_PLAN 2.1): Ubuntu 24.04 + ROS 2 Jazzy + PX4 v1.17 SITL
# + Gazebo Harmonic + Micro XRCE-DDS Agent. Run as your normal user from the repo root:
#
#     bash scripts/setup_dev.sh          # prints every privileged command and asks first
#     bash scripts/setup_dev.sh --yes    # same commands, no prompts (you approved them already)
#
# Idempotent: finished steps are skipped. Privileged steps use sudo, or run directly when
# already root. Tested in WSL 2 (Ubuntu-24.04 distro) on 2026-12-02.
#
# Why PX4 v1.17.0: v1.15's Tools/setup/ubuntu.sh does not support 24.04 (it tries Gazebo
# Classic 11 and `pip --user`); v1.17 targets 24.04 + Gazebo Harmonic. v1.18.0 was only days old.
set -euo pipefail
PX4_TAG=v1.17.0
PX4_MSGS_BRANCH=release/1.17
XRCE_TAG=v2.4.3
WS="$(cd "$(dirname "$0")/.." && pwd)"
SRC="${HOME}/src"
YES=false; [[ "${1:-}" == "--yes" ]] && YES=true
SUDO=""; [[ $EUID -ne 0 ]] && SUDO="sudo"

ask() {
  echo; echo "About to run as root:"; printf '  %s\n' "$@"
  $YES && return 0
  read -r -p "Proceed? [y/N] " a; [[ "$a" == "y" ]]
}
root() { for c in "$@"; do $SUDO bash -c "$c"; done; }

. /etc/os-release
[[ "${VERSION_ID}" == "24.04" ]] || { echo "Expected Ubuntu 24.04, found ${VERSION_ID} (PX4 ${PX4_TAG} supports 22.04/24.04)"; exit 1; }

# 0. Networks with broken IPv6 (common on campus networks) hang curl/apt: prefer IPv4.
if ! timeout 15 curl -6 -sfI https://github.com >/dev/null 2>&1; then
  CMDS=("grep -q '^precedence ::ffff:0:0/96  100' /etc/gai.conf || echo 'precedence ::ffff:0:0/96  100' >> /etc/gai.conf"
        "echo 'Acquire::ForceIPv4 \"true\";' > /etc/apt/apt.conf.d/99force-ipv4")
  ask "${CMDS[@]}" && root "${CMDS[@]}"
fi

# 1. ROS 2 Jazzy (docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html; ros2-apt-source
#    replaced the old ros.key in 2025)
if ! dpkg -s ros-jazzy-ros-base >/dev/null 2>&1; then
  CMDS=("apt-get update" "DEBIAN_FRONTEND=noninteractive apt-get install -y software-properties-common curl git locales build-essential cmake python3-pip python3-venv"
        "locale-gen en_US en_US.UTF-8 && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8"
        "add-apt-repository -y universe"
        "V=\$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '\"tag_name\"' | awk -F'\"' '{print \$4}'); curl -L -o /tmp/ros2-apt-source.deb https://github.com/ros-infrastructure/ros-apt-source/releases/download/\$V/ros2-apt-source_\$V.noble_all.deb && dpkg -i /tmp/ros2-apt-source.deb"
        "apt-get update" "DEBIAN_FRONTEND=noninteractive apt-get install -y ros-jazzy-ros-base ros-dev-tools python3-colcon-common-extensions")
  ask "${CMDS[@]}" && root "${CMDS[@]}"
fi

# 2. PX4 source + its own setup script (toolchain, Python deps, Gazebo Harmonic). --no-nuttx:
#    SITL only, no flight-controller cross-compiler.
mkdir -p "${SRC}"
if [[ ! -d "${SRC}/PX4-Autopilot" ]]; then
  git clone --recursive --depth 1 --shallow-submodules --branch "${PX4_TAG}" \
    https://github.com/PX4/PX4-Autopilot.git "${SRC}/PX4-Autopilot"
fi
# PIP_CONSTRAINT keeps Ubuntu's numpy 1.26 (ROS 2 Jazzy's Python is built against it, and pip
# cannot uninstall the Debian package, so ubuntu.sh fails without it).
if ! command -v gz >/dev/null; then
  printf 'numpy==1.26.4\npandas<3\n' > /tmp/px4-constraints.txt
  ask "PIP_CONSTRAINT=/tmp/px4-constraints.txt bash ${SRC}/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx   (apt: build tools, gz-harmonic, gstreamer, opencv; pip: PX4 Python deps)" \
    && root "PIP_CONSTRAINT=/tmp/px4-constraints.txt bash ${SRC}/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx"
fi

# 3. Micro XRCE-DDS Agent (PX4 uORB <-> ROS 2 DDS)
if ! command -v MicroXRCEAgent >/dev/null; then
  [[ -d "${SRC}/Micro-XRCE-DDS-Agent" ]] || \
    git clone --branch "${XRCE_TAG}" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "${SRC}/Micro-XRCE-DDS-Agent"
  cmake -S "${SRC}/Micro-XRCE-DDS-Agent" -B "${SRC}/Micro-XRCE-DDS-Agent/build"
  make -C "${SRC}/Micro-XRCE-DDS-Agent/build" -j"$(( $(nproc) / 2 ))"
  ask "make -C ${SRC}/Micro-XRCE-DDS-Agent/build install" "ldconfig" \
    && root "make -C ${SRC}/Micro-XRCE-DDS-Agent/build install" "ldconfig"
fi

# 4. px4_msgs matching the PX4 release, then the ROS 2 workspace
[[ -d "${WS}/ros2_ws/src/px4_msgs" ]] || \
  git clone --depth 1 --branch "${PX4_MSGS_BRANCH}" https://github.com/PX4/px4_msgs.git "${WS}/ros2_ws/src/px4_msgs"
python3 -m venv --system-site-packages "${WS}/.venv-ros" && "${WS}/.venv-ros/bin/pip" install -q -e "${WS}[dev]"
( set +u; source /opt/ros/jazzy/setup.bash && cd "${WS}/ros2_ws" && MAKEFLAGS=-j4 colcon build --symlink-install --parallel-workers 2 )

# 5. Build PX4 SITL once (the first build takes ~10-20 min)
( cd "${SRC}/PX4-Autopilot" && make px4_sitl -j"$(( $(nproc) / 2 ))" )

# 6. The two-drone trial's Gazebo models (generated hexacopter + payload variant), wind world and
#    PX4 airframes 4050/4051, written into the PX4 tree (no rebuild needed)
python3 "${WS}/scripts/px4_sitl_assets.py" --px4 "${SRC}/PX4-Autopilot"
echo "Done. Hover test: make sitl-hover    Two-drone trial on PX4: make trial-px4"
