#!/usr/bin/env bash
# Task 2.3 acceptance on PX4 SITL: headless Gazebo x500 + uXRCE-DDS agent + our CTBR hover test.
# Run from the repo root inside Ubuntu 24.04 after scripts/setup_dev.sh:
#
#     bash scripts/px4_sitl_hover.sh
#
# Starts MicroXRCEAgent and PX4 SITL (gz_x500, HEADLESS), sets the two parameters an
# automated offboard test needs (no ground station, no RC), lists the /fmu topics, runs
# `ros2 run flight_interface_px4 hover_test`, and shuts everything down. Logs: /tmp/sar_sitl/.
set -uo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/src/PX4-Autopilot}"
BUILD="${PX4_DIR}/build/px4_sitl_default"
LOG=/tmp/sar_sitl; mkdir -p "$LOG"

cleanup() {
  pkill -f "bin/px4 -d" 2>/dev/null; pkill -f "gz sim" 2>/dev/null; pkill -f MicroXRCEAgent 2>/dev/null
}
trap cleanup EXIT
cleanup; sleep 1

MicroXRCEAgent udp4 -p 8888 > "$LOG/agent.log" 2>&1 &
( cd "$BUILD" && rm -rf rootfs/parameters* && \
  HEADLESS=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./bin/px4 -d > "$LOG/px4.log" 2>&1 ) &

echo "waiting for PX4 + Gazebo..."
for _ in $(seq 60); do grep -q "Startup script returned successfully" "$LOG/px4.log" 2>/dev/null && break; sleep 1; done
sleep 5
( cd "$BUILD" && ./bin/px4-param set NAV_DLL_ACT 0 && ./bin/px4-param set COM_RC_IN_MODE 4 ) | grep -E "NAV_DLL_ACT|COM_RC_IN_MODE"

set +u; source /opt/ros/jazzy/setup.bash; source "$WS/ros2_ws/install/setup.bash"; set -u
export PYTHONPATH="$WS:${PYTHONPATH:-}"
echo "--- /fmu topics:"; timeout 10 ros2 topic list | grep -E "^/fmu/(in|out)/(offboard_control_mode|vehicle_rates_setpoint|vehicle_command|vehicle_odometry|vehicle_status|sensor_combined)"
echo "--- hover test:"
timeout 120 ros2 run flight_interface_px4 hover_test 2>&1 | tee "$LOG/hover.log"
echo "--- PX4 events:"; grep -iE "arm|offboard|takeoff|land|failsafe|reject|denied" "$LOG/px4.log" | tail -15
