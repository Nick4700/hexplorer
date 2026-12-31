# hexnav: map and best path

Scan an area, build a map, pick two points, find the **shortest** path and the path that uses the **least energy**.
The map is **2.5D**: a grid seen from above, where each square also has a **height**. A* runs on the grid; the heights decide
the price of each move (slope, climbing) and which moves are impossible (too high, too steep). No full 3D map is needed.
Written in C++17. Prices, limits and sensors come from YAML files, not from the code.

## Build and test
    ./run_tests.sh          # builds, then runs the 23 tests
Needs cmake, a C++17 compiler and GoogleTest. yaml-cpp is downloaded by CMake if the system has none. No Linux-only calls.

## Use
    build/hexnav plan maps/rough_strip.yaml                       # plan on a known map (start and goal are in the file)
    build/hexnav plan maps/hill.yaml                              # heights: the shortest path goes over the hill, the cheapest goes round
    build/hexnav plan maps/plateau.yaml                           # a 30 mm plateau is too high to climb: both paths go round
    build/hexnav plan maps/steep_hill.yaml --energy config/energy_lab.yaml   # same, with prices measured by the Lab
    build/hexnav plan maps/rough_strip.yaml 2,8 27,8              # other start and goal (column,row)
    build/hexnav demo maps/rough_strip.yaml                       # scan with the 7 ToF sensors, build the map, plan
    build/hexnav demo maps/rough_strip.yaml --sensor lidar_2d     # same with a (simulated) 2D lidar
    build/hexnav plan maps/rough_strip.yaml --json out.json       # also write the map and both paths for the Map screen

Output: a picture (`o` shortest only, `*` cheapest only, `+` both, `~` rough, digits = height levels, `#` wall, `?` unknown) and the length and
energy of both paths.

## Parts (src/)
| File | What it does |
|---|---|
| `grid` | the map: each square free, blocked or unknown, plus ground type (flat, rough) and height. Reads map YAML files |
| `cost` | the energy prices and climbing limits (`config/energy.yaml`) |
| `planner` | A* with 8 directions. The same code finds the shortest path or the cheapest one. Turning has a price |
| `range_source` | anything that measures distances. `SimulatedRays` is the virtual sensor; a real one plugs in through the same interface |
| `occupancy` | builds the map from measurements: squares a beam crosses get freer, the square it ends in gets fuller |
| `pose` | the position guess: counts steps and turns (drifts), and snaps back when a floor marker is seen |
| `report` | text picture, summary lines, JSON |

## Settings (config/)
- `energy_lab.yaml`: the same file, but MEASURED by the Lab (`hexlab prices`, joules of servo work). Use it with `--energy config/energy_lab.yaml`.
  Remake it after any design change: `../lab/build/hexlab prices ../lab/scenarios config/energy_lab.yaml`.
- `energy.yaml`: flat price, rough factor, slope factor table, climb price, highest step and steepest slope the robot can do, turn price. **Estimates.**
  After the new servos are in `geometry/geometry.yaml`, refill them from the Lab: `hexlab sweep` on the ramp angle gives `slope_factor`,
  `hexlab limit` on step height and ramp angle gives `max_step_m` and `max_slope_deg` (commands are written in the yaml header).
- `sensors.yaml`: `tof_ring` reads its beams from `geometry.yaml` (`sensors.tof`). `lidar_2d` is a **placeholder** until the
  lidar model is known: put its datasheet numbers in.

## Map files (maps/)
    cell_size: 0.1                 # metres per square
    start: [4, 8]                  # column, row (optional)
    goal: [25, 8]
    scan_from: [[4, 8], [9, 3]]    # where the demo scans from (optional)
    height_unit_m: 0.01            # one height digit = 10 mm (optional)
    rows: ["#####", "#...#", ...]  # . flat  ~ rough  # wall  ? unknown
    heights: ["....." , ".333.", ...]  # same size; 0-9 times the unit, . = 0 (optional)

## Estimated prices or measured prices?
On the same maps the two files give different answers, and the measured one is the one to trust:

| map | estimated prices | measured (Lab) prices |
|---|---|---|
| `hill` (50 mm, gentle) | round saves 41% | over is already cheapest (0%) |
| `steep_hill` (100 mm, 11 deg) | round saves 63% | round saves 3% |
| `rough_strip` | round saves 25% | round saves 22% (rough factor is still an estimate) |

For this robot, climbing a gentle hill costs little compared with walking an extra 0.4 m. The estimates overpriced climbing.
Caution: the Lab counts servo work only. The real battery also pays holding current for every second of walking, which favours shorter paths.
The current sensor (INA226) on the real robot can measure that; until then the Lab numbers are the best we have.

## Limits (honest)
- The sensor beam is a thin line; the real 25 degree cone of a VL53L0X is not modelled.
- The ground type and the height are not measured by the scan (the 2D sensors cannot see them). The demo copies them from the simulated world.
  A real robot needs a height source (downward ToF sensor, IMU tilt, camera): left for later.
- The position guess is dead reckoning plus marker fixes only; there is no scan matching yet.
