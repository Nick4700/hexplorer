# 08 — Sensors: ToF, IMU, camera (mainly for M3)

![sensor layout](../images/sensor_layout.png)

**Status: placeholder.** The sensor and camera mounts are not designed yet. The poses below are M1's intended layout, and they're what the generated files contain. Always read them from `geometry.yaml` → `sensors`, because they'll change when the mounts exist (`09`).

## ToF distance sensors: 7 × VL53L0X
- 25° full field of view.
- Range 0.03–1.2 m in default mode (up to ~2 m in long-range mode).
- **Slot** = the order in telemetry. The I²C addresses are reassigned at boot (M2).

| Slot | Name | I²C | Position (body frame, mm) | Looks along | Purpose |
|---|---|---|---|---|---|
| 0 | front_high | 0x30 | (95, 20, 30) | +x | front classifier: high beam |
| 1 | front_low | 0x31 | (62, 0, −32) | +x | front classifier: low beam, just above the bottom plate |
| 2 | front_angled | 0x32 | (95, −20, 20) | +x, tilted 30° down | step height / ground ahead (standing: reads ~176 mm, hitting the floor ~153 mm ahead of the sensor) |
| 3 | left_front | 0x33 | (50, 60, 40) | +y | left wall pair |
| 4 | left_rear | 0x34 | (−50, 60, 40) | +y | left wall pair |
| 5 | right_front | 0x35 | (50, −60, 40) | −y | right wall pair |
| 6 | right_rear | 0x36 | (−50, −60, 40) | −y | right wall pair |

- **Side pairs:** baseline **b = 100 mm** (`side_pair_baseline_m`), both sensors parallel. Wall estimate as in M3's design: `θ = atan2(d_front − d_rear, b)` and `d_wall = ½ (d_front + d_rear) cos θ`. The distances are measured from the sensor faces, which sit **60 mm from the body centreline**. Add that for the distance from the body centre to the wall.
- **Height:** the side sensors sit 40 mm above the top plate on brackets, so their cones pass **over the legs**. `validate.py` checks all 7 cones against stance, walking swing (±29°), crouch, tall and high-step poses; none sees a leg. If the poses change, that check must still pass.
- **Front trio:** high + low near = wall or tall obstacle. Low near + high far = step (height from the angled sensor). High near + low far = overhang to crawl under. In the `stand` pose:
  - front_low is 36 mm above the ground
  - front_high is 98 mm above the ground
  - front_angled reads ~176 mm along its beam (the floor point is ~153 mm ahead of the sensor)

  These change with the body height: sensor height above the ground = (height of the body origin above the ground) + `pos.z`.

## IMU: MPU6050 (0x68)
Placeholder pose: body centre, 10 mm below the top-plate top, axes aligned with the body frame. M3's orientation estimator runs on the ESP32. The mount will be stiff (bolted to the body plate) to limit servo vibration. The real orientation of the chip's axes is to be confirmed when it's mounted.

## Camera: ESP32-CAM (OV2640)
- **Placeholder pose:** (84, 0, 13.5) mm, looking forward (+x), level.
- **Field of view:** fovy 50° is an estimate for the stock lens. M3 calibrates the real camera for the ArUco marker.
- **Stream:** MJPEG at `hexcam.local:81`, at least 320×240 and 10 fps.

## Simulation
The MuJoCo model has every ToF as a `rangefinder` (`tof<slot>_<name>`, along the sensor's viewing direction, −1 = nothing within 1.2 m), the IMU (`imu_acc`, `imu_gyro` at site `imu`) and the camera `esp32cam`. These feed M3's planned work on recorded and simulated data. `python/demo_mujoco.py --csv` logs all 7 ToF readings while walking.
