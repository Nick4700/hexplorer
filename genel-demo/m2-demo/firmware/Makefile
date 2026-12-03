# Host builds: unit tests and the simulator. The firmware itself builds with PlatformIO (platformio.ini).
CXX      ?= g++
CXXFLAGS ?= -std=gnu++17 -O1 -g -Wall -Wextra -Werror -Isrc -I../interfaces
PYTHON   ?= python3
TABLES   := src/generated/hex_tables.h
CORE     := src/comms/comms.cpp src/safety/safety.cpp src/hal/servo_out.cpp src/fsm/controller.cpp src/host/mock_hal.cpp

build/test_core: test/test_core.cpp $(CORE) $(TABLES)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ test/test_core.cpp $(CORE)

build/m2_sim: src/host/sim_main.cpp $(CORE) $(TABLES)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ src/host/sim_main.cpp $(CORE)

test: build/test_core
	./build/test_core

.PHONY: test

# The generated header is git-ignored (repo rule **/generated/): a fresh checkout makes it here.
# Needs pyyaml and numpy; the stand pose comes from M1's reference kinematics (../geometry/python), so no other module is needed.
$(TABLES): ../tools/gen_tables.py ../interfaces/calibration.yaml ../geometry/geometry.yaml ../config/gait_params.yaml ../config/network.yaml ../config/battery.yaml
	$(PYTHON) ../tools/gen_tables.py
