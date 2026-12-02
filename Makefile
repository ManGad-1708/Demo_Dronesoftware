# Phase-2 helpers (Linux only; see scripts/setup_dev.sh)
PX4_DIR ?= $(HOME)/src/PX4-Autopilot
.PHONY: px4-sitl px4-sitl-hex sitl-hover trial-px4 test trial
px4-sitl:          ## headless PX4 SITL with the stock x500 quad + XRCE-DDS agent
	(MicroXRCEAgent udp4 -p 8888 &) ; cd $(PX4_DIR) && HEADLESS=1 make px4_sitl gz_x500
px4-sitl-hex:      ## drone B: the generated 4.2 kg hexacopter (after scripts/px4_sitl_assets.py)
	(MicroXRCEAgent udp4 -p 8888 &) ; cd $(PX4_DIR)/build/px4_sitl_default && HEADLESS=1 PX4_SYS_AUTOSTART=4051 PX4_SIM_MODEL=gz_sar_hex ./bin/px4
sitl-hover:        ## headless SITL + agent + our CTBR hover test
	bash scripts/px4_sitl_hover.sh
trial-px4:         ## the two-drone trial on PX4 SITL + Gazebo (fresh SITL per flight)
	bash -c 'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && PYTHONPATH=$$PWD:$$PYTHONPATH python3 -u experiments/two_drone_trial.py --backend px4'
test:
	python -m pytest -q
trial:
	python experiments/two_drone_trial.py && python experiments/two_drone_trial.py --backend mujoco
