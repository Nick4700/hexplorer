# Lab guide: how to run `hexlab` step by step

`hexlab` runs the robot in the MuJoCo physics simulator and says **pass or fail, and why**.
A test is a short YAML file called a **scenario**. All robot numbers (leg lengths, servo torque, mass) are read from
`geometry/geometry.yaml` when the program starts: a design change is a YAML edit, never a code change.

Run every command below from this folder (`genel-demo/lab`).

## 1. Install (once)
You need: `cmake` (3.16+), a C++17 compiler, GoogleTest, and MuJoCo. yaml-cpp is downloaded by CMake if missing.

Linux (Arch): `sudo pacman -S cmake gcc gtest`. MuJoCo: the folder of the `mujoco` Python package works, or a release from
github.com/google-deepmind/mujoco. Tell CMake where it is (only the first time):

    cmake -S . -B build -DMUJOCO_DIR=/path/to/mujoco

## 2. Build and test
    ./run_tests.sh

It ends with `100% tests passed out of 3` (3 test programs, 20 tests). If a test fails, the output says which one and why.

## 2b. The Lab as a web page (start here)

```
cd genel-demo/lab
build/hexlab gui
```

Your browser opens `http://localhost:8800`. No terminal commands after that:

- **Left side:** sliders for the gait (step length, height, speed, turn, body height), the robot (extra weight, servo torque limit), the floor (friction, ramp angle, step height) and the pass rules. "Start from" loads one of the scenarios in `scenarios/`.
- **Robot design tab (left, top):** the numbers from `geometry/geometry.yaml` as sliders: servo (stall torque, speed, stiffness), leg lengths, joint limits, link masses, battery mass. Each has the file's own status tag (`cad`, `estimate`, `placeholder`...). Move one to ask "what if the design were different?" and the Lab rebuilds the robot with it. A blue number means it differs from the yaml (the yaml value is shown under it). **The yaml file itself is never changed.** "Back to the yaml values" resets them.
- **Centre:** the 3D robot walking, drawn from the same STL parts as the MuJoCo model (the files listed under `visual:` in geometry.yaml, placed by the simulation's body poses). Drag to turn the view, wheel to zoom. If the browser has no WebGL, or the parts cannot be loaded, a simple stick-figure view is shown instead.
- **Right:** PASS or FAIL in words, with the numbers (distance, speed, tilt, torque, energy).
- **Plots:** eight live plots (joint angles, foot height, foot path, roll/pitch, servo torque, servo work, gait phase, forward position). Change a slider and the plots redraw; the run before stays in grey so you can see the difference.
- **Where does it stop working?** "Find the limit" does what `hexlab limit` does. "Run them all" does what `hexlab sweep` does and shows a green/red cell per value.
- **Save as YAML** writes the current settings, design changes included (a `design:` section), as a scenario file for `hexlab run`.

Other computers or phones on the same network: `build/hexlab gui --everyone`. A different port: `build/hexlab gui 9000`.

### The robot follows geometry.yaml

The Lab builds its robot from `geometry/geometry.yaml` every time: lengths, hip positions, joint limits, servo numbers, link and battery masses. The 3D robot is drawn from the same file (the two plates, the battery and the other boxes, the foot ball).

`geometry/models/hexplorer.xml` is generated from the yaml by M1's tool, and can be older than the yaml. When it is, the Lab still follows the **yaml**, and says so: a yellow note under the result lists each number by its yaml name, for example `leg_chain.femur_length: yaml 0.044, model file 0.036`.

`build/hexlab check` (and the "Does it keep the yaml's promises?" list in the Robot design tab) asks whether the design keeps the promises the yaml itself makes. The checks are built from the yaml's numbers, so when the yaml changes they change with it:

| Promise (yaml key) | How it is checked |
|---|---|
| `hexplorer.xml` is made from this yaml | every number compared |
| `mass_total` | torso + 6 x (coxa + femur + tibia) agrees within 0.5% |
| `operating_envelope.femur_axis_height_range` | all 6 legs stand at the lowest, nominal and tallest height, 5 degrees inside their joint limits |
| `servo.stall_torque` | holds the robot on 3 legs: (mass x 9.81 / 3) x stance reach, with 1.5x to spare; and the robot stands in the simulation |
| `operating_envelope.max_stance_reach_for_torque` | the nominal reach is inside it, and the torque at it is within the servo |
| `joint_limits.coupled_femur_tibia` | the table lies inside the femur and tibia limits |
| `operating_envelope.step_height_capability` | the simulation climbs the lower step height |
| `leg_chain` | the simulated walk matches the gait maths within 10% |

After M1 publishes a new yaml (new servos, longer legs), run `build/hexlab check`. Every FAIL line names the yaml key and shows the numbers. `./run_tests.sh` runs the same checks as a test (`test_yaml`), so a design that breaks its promises turns the tests red, by yaml name.

A design what-if in a scenario file looks like this (SI units: metres, kilograms, N*m, radians):

```
design: {servo_stall_torque: 0.10, battery_mass: 0.225, femur_length: 0.040}
```

The names are in the Robot design tab; `hexlab params` lists them as `design.<name>` for `sweep` and `limit`, for example
`build/hexlab limit scenarios/flat_walk.yaml design.servo_stall_torque 0.04 0.216` answers "how weak can the servo be?" (about 0.084 N*m).

### Saved designs (top left of the page)
The **Design** menu switches between robot designs. The first entry is `geometry.yaml` as it is. To keep a what-if, set the numbers in the Robot design tab and press **Save design...**. It writes `lab/designs/<name>.yaml` with only the numbers that differ from `geometry.yaml` (the same `design:` section a scenario file uses). `geometry.yaml` is never written. A short loading animation appears only when something takes longer than half a second (find the limit, run them all).

## 3. Run one scenario (terminal)
    build/hexlab run scenarios/step_climb.yaml

You get:

    scenario step_climb: PASS
      end position  x 0.568 m, y 0.058 m, turned 5.8 deg
      speed         37.0 mm/s (gait maths predicts 40.0 mm/s)
      body tilt     up to 12.3 deg
      servo torque  femur peak 0.160 N*m, tibia peak 0.126 N*m, stall 0.216 N*m, at the cap 0% of the time
      poses outside the yaml limits: 0, wall contacts: 0

The first line is the answer. If it says `FAIL (reason)`, see section 7. The exit code is 0 for pass and 1 for fail,
so a script can use it.

Ready scenarios (`scenarios/`): `stand`, `flat_walk`, `wave_walk`, `backward_walk`, `turn_in_place`, `step_climb`,
`ramp_climb`, `wall_ahead`, `slippery_floor`.

## 4. Write your own scenario
Copy one, change numbers, run it:

    cp scenarios/ramp_climb.yaml scenarios/my_ramp.yaml
    nano scenarios/my_ramp.yaml
    build/hexlab run scenarios/my_ramp.yaml

What the keys mean:

    name: my_ramp
    robot: {payload_kg: 0.2, mass_scale: 1.0, stall_torque: 0.18}   # optional: overrides of the yaml numbers
    gait:  {name: tripod, step_length: 0.04, step_height: 0.02, speed: 0.5, body_height: 0.05, turn_deg_per_step: 0}
    terrain:
      friction: 0.8                                  # floor grip
      steps: [{x: 0.14, height: 0.023}]              # a step 23 mm high, 0.14 m in front of the robot
      ramps: [{x: 0.14, angle_deg: 10}]
      walls: [[0.25, -0.5, 0.25, 0.5]]               # x1 y1 x2 y2 (metres)
    run:  {seconds: 18}
    pass: {min_forward_m: 0.3, max_tilt_deg: 15, min_speed_ratio: 0.85, max_wall_contacts: 0}

`gait.name` is `tripod` or `wave`. A missing `terrain` means flat floor. Lengths are metres, angles degrees.

## 5. Sweep: many runs, one table
    build/hexlab params                       # the numbers a sweep can change
    build/hexlab sweep scenarios/step_climb.yaml terrain.step_height=0.01:0.05:5 robot.payload_kg=0:0.4:3 --csv out.csv

`name=from:to:count` is one axis: `0.01:0.05:5` means 5 values from 0.01 to 0.05. Use one or two axes. The terminal shows a
grid (ok or the failure reason in each cell); `--csv out.csv` saves it for a spreadsheet.

## 6. Limit: where does pass turn into fail?
    build/hexlab limit scenarios/ramp_climb.yaml terrain.ramp_angle_deg 5 35

It halves the range again and again (bisection) and prints, for example,
`passes up to about 21.17, fails from about 21.29`. Give a low value that passes and a high value that fails.
If both ends give the same result it says so.

Note: `run` takes only the scenario file and ignores extra arguments. To change a number for one run, edit a copy of the file.

## 6b. Energy and prices
Every run also reports the **servo work**: the sum of |torque x joint speed| x time, in joules, and joules per metre. It is counted over
the steady walking window, or, if the scenario says `run: {measure_from_x: 0.24}`, from the moment the body is past that x to the end.
It does not include holding current (a servo standing still draws current but does no work), so it is a lower bound of the battery energy.

    build/hexlab prices scenarios ../nav/config/energy_lab.yaml

Runs flat_walk, ramp_climb (5 to 35 degrees), step_climb and turn_in_place, and writes the energy file that `hexnav` reads
(about 4 seconds): flat price, slope factors, steepest ramp, highest step, turn price. Climb price is mass x 9.81 from geometry.yaml.
`rough_factor` is NOT measured (the Lab has no rough ground yet). Run it again after every design change.

## 7. Failure reasons
| Reason | Meaning |
|---|---|
| `flipped` | body tilted over 45 degrees |
| `blew_up` | the physics became unstable |
| `joint_limit` | the gait asked for a pose outside the yaml joint limits |
| `torque_limit` | a servo sat at its torque cap over 30% of the time |
| `stuck` | the robot did not move |
| `too_slow` | slipping or blocked: speed far below the gait maths |
| `tilted` | tilt over the scenario's `max_tilt_deg` |
| `wall_hit` | touched a wall when the scenario allows none |

There is no separate "slipped": slipping shows up as `too_slow` (or `flipped` at friction 0).

## 8. After a design change (new servo, battery, mass)
1. Edit the number in `geometry/geometry.yaml` (for servos: the `servo:` block, `stall_torque`, and `servo_model_sim`).
2. `./run_tests.sh` (the tests read the same yaml, so they tell you if something no longer fits).
3. Run `limit` and `sweep` again for the new numbers, and `hexlab prices` to refresh the prices for `hexnav`.
Use `HX_GEOMETRY=/path/other.yaml build/hexlab run ...` to try a different yaml without changing the main one.

## 9. Windows
The code has no Linux-only calls and uses CMake, but it has only been built on Linux. On Windows install CMake, Visual Studio
Build Tools (or MinGW), GoogleTest and a MuJoCo release (`mujoco.dll`), then
`cmake -S . -B build -DMUJOCO_DIR=C:\path\to\mujoco` and `cmake --build build --config Release`. Report what breaks.
