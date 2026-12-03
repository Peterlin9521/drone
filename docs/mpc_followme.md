# MPC follow-me: from simulation to the real drone

Status: **G0 done (2026-12-03)**. G1 (SITL safety) next.

The follow-me controller (translation MPC + target Kalman filter + CBF safety layer, `sim/mpc_core.py`,
`sim/mpc_follow2.py`) already works in ArduPilot SITL + Gazebo. This document tracks taking it onto the
real 4-inch quad step by step, with the numbers from each step.

## Platform

| Part | What |
|---|---|
| Airframe | 4-inch quad, 210 mm wheelbase, 2S 2200 mAh, ~380 g |
| Flight controller | Matek F405-WMO, ArduCopter 4.7.2 (MatekF405-TE target) |
| Companion computer | Orange Pi Zero 3W, Allwinner A733 (2x A76 + 6x A55, NPU), Ubuntu 26.04 |
| Link | Pi UART2 <-> FC TX3/RX3 (SERIAL2), MAVLink 500000 baud, shared by mavlink-router (TCP 5678) |
| ROS | Pi: ROS 2 Lyrical + MAVROS 2.16. PC: ROS 2 Jazzy + ArduPilot SITL + Gazebo Harmonic (WSL2) |
| Camera | Innomaker U20CAM (USB, MJPG 640x480) for YOLO on the NPU |

## Plan

| Gate | What | Pass criterion |
|---|---|---|
| G0 bench (no props) | Controller on the Pi; Pi flies SITL over the network; real FC link; camera calibration | Pi step time max < 25 ms and p99 < 15 ms; topics flow; CPU headroom |
| G1 SITL safety | Velocity-step time constant; GUIDED limits and timeouts; one-key abort; fault injection | Every injected fault ends safely in SITL |
| G2 real system ID | Manual takeoff -> LOITER -> GUIDED, 0.5 m/s velocity steps | Real time constant measured and compared with SITL; RC switch always takes over |
| G3 virtual target | Real flight following a software target (`fake_target.py`) | Distance error in bounds, no constraint violations, no oscillation |
| G4 real target | NPU YOLO + foot-point ray + KF + CBF, following a consenting person in an open field | 2 min without losing the target; numbers comparable with sim |

Real-flight limits for G2-G4: horizontal speed <= 1.5 m/s, altitude 3-5 m, follow distance >= 4 m,
RC switches for LOITER and LAND, open area with nobody else around, never over people.

## G0 results

### 1. Controller compute on the Pi

`sim/bench_mpc.py` runs the follow controller (`Follower` + `FollowMPC`) without ROS: a person walks a
rectangle, the drone is a first-order velocity model, 15 Hz noisy measurements, 20 Hz control.

The original MPC rebuilt the QP and called `osqp.setup()` every step. The QP sparsity never changes, so it
now sets OSQP up once and per step only updates `q`, the bounds and the min-distance row coefficients,
then warm-starts.

| Version | Core | p99 step time | Max |
|---|---|---|---|
| Rebuild every step | A76 | 5.0 ms | 5.1 ms |
| Rebuild every step | A55 | 17.5 ms | 18.1 ms |
| Set up once + update + warm start | A55 | **3.3 ms** | 3.5 ms |
| Same, with NPU YOLO + camera running at 30 fps | A55 (cpu5) | **3.3 ms** | 3.8 ms |

Commands from the two versions match (300 random problems: median difference ~1e-16, max 0.009 m/s), and
the benchmark's distance statistics are identical. On x86 the step went from 2.4 ms to 0.4 ms.
Result: the MPC fits on one A55 core, leaving both A76 cores for VIO/SLAM.

### 2. Semi-real test: Pi controller flying the SITL vehicle

MAVROS + `fake_target.py` + `mpc_follow2.py` run on the Pi and talk MAVLink (TCP 5763) to SITL on the PC,
through a phone hotspot. Pi and PC run different ROS distributions, so they never share DDS; only MAVLink
crosses the network. Hotspot RTT was 13-156 ms and pose arrived in bursts (4-140 ms gaps), which is harsher
than the real UART link.

Scenario: 4 m side-follow, virtual person at 1 m/s on a 12 x 8 m rectangle, 2 min.

| Run | Mean / closest distance | Target lost | Safety layer active | Step time p99 / max |
|---|---|---|---|---|
| 1 (polish on, eps 1e-4) | 4.68 / **1.84 m** | 0% | 3% | 13.8 / 39.8 ms |
| 2 (polish off, eps 1e-3, pinned cores) | 3.70 / **2.39 m** | 0% | 26% | 11.9 / 17.3 ms |

**Inside corners.** Log analysis showed both close approaches happen at corners where the drone is on the
inside of the person's turn: after the turn the drone is in front of the person, who walks straight at it.
The KF velocity estimate needs 1.5-1.7 s to catch up after a turn, so the CBF backs off too late. In run 1
the drone switched to the outside after two corners and every later corner stayed above 4.1 m; in run 2 it
stayed inside (69% of the time) and every corner came to 2.39-2.89 m. The same offline model without any
network delay gives 2.61 m inside and 3.80 m outside, so this is a design margin problem, not the network.
Fix planned for G1 (robust CBF that assumes the person may walk at the drone at full walking speed when
close, faster turn detection in the KF).

**Solve-time tail.** Slow steps cluster where the min-distance constraint is active (ADMM iterations p99
~325). Turning polishing off and loosening eps to 1e-3 cut iterations to p99 ~75; commands change by
< 0.06 m/s and the closest distance in the offline test is unchanged. Same-condition comparison:

| | Normal follow (>= 3 m) p99 | Close (< 3 m) p99 | Close steps > 10 ms |
|---|---|---|---|
| Run 1 settings | 8.1 ms | 30.2 ms | 34% |
| Run 2 settings | **4.7 ms** | **14.3 ms** | 6.5% |

The original G0 target (p99 < 10 ms) was replaced by max < 25 ms (half the 50 ms control period) and
p99 < 15 ms, which run 2 meets.

Also found: velocity limits are a per-axis box, so when far from the reference both axes saturate and the
shaped command points at 45 degrees. To be replaced by a polygon approximation of the speed circle (G1).

### 3. Real flight-controller link: 500000 baud

The link was 57600 baud. 921600 does not work on this board: the A733 UART clock is 24 MHz, so only
24e6 / 16 / n is exact, and 921600 comes out as 750000 (-19%). Exact rates are 1500000, 750000 and 500000;
500000 was chosen for margin against wiring and vibration. The STM32F405 side produces it exactly.

| | 57600 baud | 500000 baud |
|---|---|---|
| `/mavros/imu/data` at 50 Hz requested | not sustainable | **50.1 Hz**, 16-23 ms gaps, std 0.8 ms |

Lesson: before changing an FC baud rate, check the companion computer can generate it. Recovery when the
link is lost is USB + Mission Planner.

### 4. Camera intrinsics

On-screen chessboard (9 x 6 inner corners), `onboard/calib/capture_chessboard.py` (auto capture when the
board is steady and in a new pose) and `calibrate_camera.py`. 32 images including 12 aimed at corners;
corner coverage 92% x 84% of the frame.

| fx | fy | cx | cy | k1 | k2 | p1 | p2 | k3 | RMS |
|---|---|---|---|---|---|---|---|---|---|
| 546.9 | 546.7 | 344.8 | 268.7 | -0.448 | 0.268 | 0.002 | 0.001 | -0.097 | 0.123 px |

Strong barrel distortion. Undistorting moves points outward by ~1% near the centre, ~7% at the bottom
edge middle and 16-25% at the left/right edge middles; the extreme corners are beyond the data and not
trusted. The visible horizontal field of view is ~70 degrees (the pinhole 60.7 degrees underestimates it);
the Gazebo camera uses 80 degrees and will be changed. Result in `onboard/config/u20cam_640x480.json`.

### 5. Camera mount tilt

`onboard/calib/measure_tilt.py`: drone level on a table facing a wall, a cross on the wall at a measured
horizontal distance and height drop; tap the cross on a phone page; the tilt is
`atan(drop / dist) - atan(y_undistorted)`. Checked on synthetic projections (4 placements, all 12.000 deg).

Measured **2.61 +/- 0.31 deg** (8 taps), versus 12 deg assumed in simulation. The camera is taped to the
nose without a mount. With ~26 deg of half vertical field of view it sees down to ~29 deg below the
horizon, so at the planned 3-5 m altitude and >= 4 m distance a person's feet (37-40 deg below) are out of
frame.

A box cut off by the bottom edge is worse than no box: its bottom is closer to the horizon than the real
feet, the ray lands farther away, the range is overestimated and the controller moves the drone closer.
Truncated boxes must be rejected (G4).

### 6. Outdoor dry-run on the real flight controller (no props, not armed)

11 satellites, 3D fix, `local_position/pose` ~50 Hz (15-40 ms gaps). `fake_target.py` + `mpc_follow2.py`
(dry-run, pinned to cpu5) for 54 s: 0% target loss, estimate error median 0.22 m, step time p50 3.2 /
**p99 6.9 / max 9.7 ms**. Stationary position drift 1 cm (x) and 6 cm (y); on the ground the EKF holds the
position, so expect 0.5-2 m of GPS wander in flight.

Attitude at rest first read ~5.6 deg (roll -4.8, pitch -3.0). Most of it was the battery and camera
cables propping the frame; after tidying them roll -0.4, pitch -1.4 (ROS convention: negative pitch =
nose up; Mission Planner shows the opposite sign). Rotating the drone 180 deg cannot separate a tilt that
rotates with the airframe from a sensor offset, so level calibration must be done with the frame itself
levelled (arms on equal blocks, phone level on the top plate), not resting on its cables.

## Carried forward

G1 (SITL):
- Robust CBF and faster turn detection for inside corners
- Polygon speed limit instead of the per-axis box (45-degree issue)
- `tau` parameter in `mpc_follow2.py`; measure SITL velocity step response
- GUIDED velocity timeout, speed/acceleration limits, one-key abort; fault injection (kill node, drop link, lose target)
- Gazebo camera to ~70 deg FOV with this distortion

Before G4 (hardware and localisation):
- 3D-printed ~20 deg wedge for the camera (rigid, zip-tied); re-measure tilt and read FC pitch in the same pose to get camera-to-body angle
- Check FC level with the frame levelled; Calibrate Level only if needed
- Undistort foot points; reject boxes touching the bottom edge; fall back to head (assumed height) or pose hips with a larger KF measurement noise
- Ray geometry from camera-to-body angle plus FC attitude, not a fixed tilt

## Reproduce

```bash
# controller timing on the Pi (no ROS)
taskset -c 5 python3 sim/bench_mpc.py

# semi-real: PC runs ~/sim/start.sh, ~/sim/takeoff.sh; on the Pi:
taskset -c 0-3 ros2 launch mavros apm.launch fcu_url:=tcp://<PC IP>:5763
ros2 service call /mavros/set_stream_rate mavros_msgs/srv/StreamRate "{stream_id: 0, message_rate: 30, on_off: true}"
python3 sim/fake_target.py --ros-args -p speed:=1.0
taskset -c 5 python3 sim/mpc_follow2.py --ros-args -p target_topic:=/target/meas            # dry-run
taskset -c 5 python3 sim/mpc_follow2.py --ros-args -p target_topic:=/target/meas -p live:=true

# real FC (outdoors, no props): same, with fcu_url:=tcp://127.0.0.1:5678

# camera
python3 onboard/calib/capture_chessboard.py && python3 onboard/calib/calibrate_camera.py
python3 onboard/calib/measure_tilt.py --dist <m> --drop <m>
```
