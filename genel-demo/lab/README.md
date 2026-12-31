# Lab: all simulation testing in one place

One program, `hexlab`, runs every MuJoCo test of the robot. A test is a short YAML file in `scenarios/`.
Every robot number comes from `geometry/geometry.yaml` and `geometry/models/hexplorer.xml` when the program starts,
so a design change is a YAML edit, not a code change.

## Build and test
    ./run_tests.sh                       # builds, then runs the 34 tests
Needs cmake, a C++17 compiler, GoogleTest, and MuJoCo (the folder of the MuJoCo python package works:
`cmake -S . -B build -DMUJOCO_DIR=/path/to/mujoco`). yaml-cpp is downloaded by CMake if the system has none.

## Use
    build/hexlab gui                                 # the Lab as a web page: sliders, robot design from geometry.yaml, 3D robot, plots
    build/hexlab check                               # does geometry.yaml keep its own promises? names the yaml key that breaks
    build/hexlab run scenarios/step_climb.yaml
    build/hexlab sweep scenarios/step_climb.yaml terrain.step_height=0.01:0.05:5 robot.payload_kg=0:0.4:3 --csv out.csv
    build/hexlab limit scenarios/ramp_climb.yaml terrain.ramp_angle_deg 5 35     # where does pass turn into fail?
    build/hexlab params                                                          # numbers a sweep can change
    build/hexlab prices scenarios ../nav/config/energy_lab.yaml                  # measure the energy prices that hexnav uses

## Scenario file
    name: step_climb
    robot: {payload_kg: 0.2, mass_scale: 1.0, stall_torque: 0.18}   # optional overrides of the yaml
    gait:  {name: tripod, step_length: 0.04, step_height: 0.026, speed: 0.5, body_height: 0.055, turn_deg_per_step: 0}
    terrain:
      friction: 0.8
      steps: [{x: 0.14, height: 0.023}]
      ramps: [{x: 0.14, angle_deg: 10}]
      walls: [[0.25, -0.5, 0.25, 0.5]]                              # x1 y1 x2 y2
    run:  {seconds: 18}
    pass: {min_forward_m: 0.3, max_tilt_deg: 15, min_speed_ratio: 0.85, max_wall_contacts: 0}

## Why a run failed (named reasons)
flipped (tilt over 45 deg), blew_up (physics diverged), joint_limit (gait asked for a pose outside the yaml limits),
torque_limit (a servo sat at its cap over 30% of the time), stuck, too_slow (slipping or blocked), tilted, wall_hit.
