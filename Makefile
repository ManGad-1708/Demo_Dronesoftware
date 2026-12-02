# Phase-2 helpers (Linux only; see scripts/setup_dev.sh)
PX4_DIR ?= $(HOME)/src/PX4-Autopilot
.PHONY: px4-sitl px4-sitl-hex sitl-hover test trial
px4-sitl:          ## headless PX4 SITL with the stock x500 quad + XRCE-DDS agent
	(MicroXRCEAgent udp4 -p 8888 &) ; cd $(PX4_DIR) && HEADLESS=1 make px4_sitl gz_x500
px4-sitl-hex:      ## the second airframe (a hexacopter model; check PX4's list for gz_*hex*)
	(MicroXRCEAgent udp4 -p 8888 &) ; cd $(PX4_DIR) && HEADLESS=1 make px4_sitl gz_x500_hex || echo "add a hex model: see BUILD_PLAN 2.6"
sitl-hover:        ## headless SITL + agent + our CTBR hover test
	bash scripts/px4_sitl_hover.sh
test:
	python -m pytest -q
trial:
	python experiments/two_drone_trial.py && python experiments/two_drone_trial.py --backend mujoco
