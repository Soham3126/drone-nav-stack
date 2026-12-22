# ROS 2 Jazzy port

This version runs on **Ubuntu 24.04 + ROS 2 Jazzy**, the guidebook's own target, so that it can run on the Raspberry
Pi 5 (Ubuntu 22.04 does not support the Pi 5). It is a port of `ws-c/planner` at commit `4675cab`. That branch and
`main` stay as they are for Ubuntu 22.04 + Humble. The first table of [`HUMBLE_NOTES.md`](HUMBLE_NOTES.md) (machine
set-up) no longer applies here; its other tables do.

## What changed
| File | Change | Why |
|---|---|---|
| `scripts/*.sh`, `drone_sim/tests/{B5,B6,B7,I1,c_common}.py`, `setup/env.sh` | `/opt/ros/humble` -> `/opt/ros/jazzy` | |
| `drone_nav/config/planner.yaml` | plugin `nav2_smac_planner/SmacPlanner2D` -> `nav2_smac_planner::SmacPlanner2D` | Nav2 1.3 renamed it; with the old name the planner server refuses to start (checked) |
| `setup/env.sh`, `scripts/carto_replay.sh` | `ROS_LOCALHOST_ONLY` -> `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, now on by default as in the book | replaced in Jazzy. **Ground station:** set it to `SUBNET` first, or no other computer sees the drone's topics |
| `setup/env.sh` | NVIDIA variables only when the NVIDIA driver is installed | on a computer without it (the Pi) they break rendering |
| `drone_sim/tests/C1.py` | "no path" passes only with Nav2's error codes 205, 206 or 208 | Humble had no codes, so a crash or timeout looked like a correct refusal |
| `drone_mission/.../mission_brain.py` | a refused plan is written to `/mission/events` as `plan_error` with Nav2's code | diagnosis only: the decisions are unchanged |
| `drone_sim/tools/fault_planner.py` | its injected refusals carry code 208 | same as the real planner |
| `setup/INSTALL.md`, `setup/INSTALL_PI5.md` | rewritten for 24.04; new guide for the Pi | Gazebo comes with ROS; scipy from Ubuntu; MAVProxy only in ArduPilot's environment (from pip it brings numpy 2) |

Not changed: Cartographer's settings, the bridge, the frontier server, the mission logic, the ArduPilot parameters,
the worlds and every pass limit.

## Re-tested on Jazzy (22 Dec 2026)
Official `osrf/ros:jazzy-simulation` image (Ubuntu 24.04, Gazebo Harmonic 8), Copter 4.7.2, on a 4-core x86 cloud
machine without a graphics card. Cartographer (2.0.9004, cartographer_ros 2.0.9003) and Nav2 (1.3.14) were compiled from
the source of the released Jazzy versions instead of installed from the ROS package server.

| Test | Jazzy | Humble |
|---|---|---|
| Build, unit tests | 9 packages; 105 of 105 tests | same tests, total not recorded |
| C0 fixtures | PASS, 87 of 87 | PASS, 87 of 87 |
| C1 planner | PASS, 36 of 36; 0.45 m gap refused with code 208; W8 planning p95 27 ms | PASS, 36 of 36; p95 19 ms (other computer) |
| C2 wall threshold | PASS, 0 leaks | PASS, 0 leaks |
| C3 frontiers | PASS, 0 false, max 8.4 ms | PASS, 0 false, max 3.6 ms (other computer) |
| B8 take-off and landing | PASS 7/7, hover within 3.6 cm | PASS 7/7, within 4 cm |
| B5 path following (0.5 m/s, lookahead 0.5 m) | PASS, 1 run: lateral <= 5.9 cm, clearance >= 14.4 cm | PASS 27/27 over the speed and lookahead sweep |
| I2 full mission, W3 | PASS, 1 run: coverage 100 %, 0 contacts, landing 0.08 m, ATE 6.8 cm, 444 s | PASS 10/10: ATE 4.9-12.5 cm, landing 0.01-0.26 m, 304-443 s |
| C4 missions on the stub | 13 of 14 (2 per world, not the full 10). W8 start 0 was 3 m from home at the 1200 s limit; repeated twice alone: 807 s and 791 s, both DONE. Cause of the slow run not found | PASS 70/70, W8 median 827 s, longest 937 s |
| C6 injected failures | 4 of 5 fault types 3/3; `gap` 0/3, see below | PASS 15/15, with older mission logic |

**C6 `gap` is an outdated check, not a Jazzy problem.** In all three runs the drone gave up the room behind the 0.45 m
gap, mapped everything else (100 %) and came home. The test wants the reason "no progress", but since I2's fix 5 the
brain rejects that goal earlier, with the reason "no path". With the mission code C6 passed with on Humble (`e82f4a9`),
the same check passes 3/3 on Jazzy. The check is left as it is for the team to decide.

**How the Gazebo flights were run.** That machine cannot simulate in real time, so Gazebo ran at 0.2-0.3 x and the
clock seen by the bridge, the rangefinder relay and the test scripts was slowed by the same factor (a test aid
outside this repository). The flights therefore say nothing about CPU load or real-time delays. Repeat B8, B5 and I2
at normal speed on a computer with a graphics card before relying on them.

**Not re-run on Jazzy:** A0-A1 (SLAM accuracy series), B1-B4, B6, B7, B9, C5, C7, I1, I3-I7. Nothing has run on a
Raspberry Pi yet.

**Compiling Cartographer yourself:** use the released source (`ros2-gbp/cartographer_ros-release`, 2.0.9003). The `ros2`
branch at `7433452` builds, but its `cartographer_node` stops at start-up with "flag 'collect_metrics' was defined more
than once".
