# Failure-Aware Self-Replanning for Vision-Guided Robotic Manipulation

**Robot:** Elephant Robotics myCobot 280 Pi with suction pump · **Stack:** Ubuntu 22.04, ROS 2 Humble,
Gazebo Fortress, MoveIt 2, OpenCV, RGB-D camera (simulation) / calibrated phone camera (hardware), A* / LPA* ·
**Failures handled:** trajectory deviation and dynamic obstacle (see [Acceptance report](ACCEPTANCE_REPORT.md)).

The robot perceives objects with a camera and plans collision-free routes on a 3-D task-space graph
(A* / incremental LPA*). It executes them through MoveIt and **continuously monitors itself and the scene**.
Two failure types are detected by independent monitors:

* **Trajectory deviation**: the arm is pushed (or lags) off its planned path;
* **Dynamic obstacle**: an object appears on the arm's remaining route.

A recovery manager chooses a bounded recovery strategy for each, and a supervisor state machine executes it by
re-planning from the *measured* state with the *freshest* perception. A stale command is never executed.

The ROS 2 structure used for these two failures (packages, nodes, topics, services, actions, interfaces and
parameters) is summarised in [docs/ROS2_Structure_Guide_Deviation_Obstacle.pdf](docs/ROS2_Structure_Guide_Deviation_Obstacle.pdf).

All numbers quoted below are copied from generated result files
(`results/benchmark_summary.md`, `results/perception_eval.json`, `results/scenarios_*/scenarios.csv`,
[ACCEPTANCE_REPORT.md](ACCEPTANCE_REPORT.md)). They are simulation measurements on a 2-vCPU VM without a GPU.

---

## Contents
1. [Overview](#1-overview) · 2. [System architecture](#2-system-architecture) · 3. [Hardware architecture](#3-hardware-architecture)
· 4. [Software architecture](#4-software-architecture) · 5. [ROS node graph](#5-ros-node-graph) · 6. [Packages](#6-packages)
· 7. [Topics](#7-topics) · 8. [Actions and services](#8-actions-and-services) · 9. [TF frames](#9-tf-frames)
· 10. [Planning algorithms](#10-planning-algorithms) · 11. [Failure detection](#11-failure-detection)
· 12. [Recovery state machine](#12-recovery-state-machine) · 13. [Gazebo setup](#13-gazebo-setup)
· 14. [Installation](#14-installation) · 15. [Build](#15-build) · 16. [Launching the simulation](#16-launching-the-simulation)
· 17. [Scenarios](#17-scenarios) · 18. [Benchmarks](#18-benchmarks)
· 19. [Hardware integration](#19-hardware-integration) · 20. [Troubleshooting](#20-troubleshooting)
· [Key engineering decisions](#key-engineering-decisions) · [Test results](#test-results)

---

## 1. Overview

| Capability | Implementation |
|---|---|
| Robot model | vendor meshes/joints/limits, estimated inertials, primitive collision geometry fitted to the meshes, suction TCP frame, eye-to-hand camera in the URDF |
| Simulation | Gazebo Fortress lab world generated from `scene.yaml`; `gz_ros2_control` JointTrajectoryController; simulated suction (DetachableJoint, seal only on the top face) |
| Perception | HSV segmentation + depth back-projection + TF → 3-D object poses, size-library classification, confidence; tracker with occlusion reasoning (TENTATIVE/TRACKED/OCCLUDED/LOST/HELD); unknown blobs become obstacles |
| Planning | 26-connected 3-D lattice over the reachable workspace; **A\*** (fresh) and **LPA\*** (goal-rooted, incremental); route simplification; MoveIt Cartesian execution, OMPL fallback; trajectory safety check before execution |
| Failure detection | **trajectory deviation** (planned vs measured joints, FK TCP error) and **dynamic obstacle** (perceived obstacle vs remaining route); execution timeouts / unsafe plans as a safety net |
| Recovery | stop → re-plan from the measured state (deviation) or LPA* route repair (obstacle); deduplication, bounded retries, task budget → controlled stop |
| Supervision | explicit state machine with a transition table, one task at a time, single motion-command owner, event history |
| Hardware | `hardware_adapter_node` (pymycobot serial/socket, or mock) with the **same** ROS interfaces as the simulation; disabled at start-up, e-stop, watchdog, trajectory validation |

## 2. System architecture

```mermaid
flowchart LR
  subgraph SIM["Simulation layer (sim.launch.py) / Hardware layer (hardware.launch.py)"]
    GZ[Gazebo Fortress<br/>lab world + myCobot] --- JTC[JointTrajectoryController]
    GZ --- CAM[RGB-D camera]
    GZ --- SUC[suction_gripper_sim]
    INJ[failure_injector<br/>sim only]
    HW[hardware_adapter_node<br/>pymycobot / mock]
  end
  subgraph SYS["Hardware-neutral layers (system.launch.py)"]
    VIS[vision_detector_node] --> PER[perception_node]
    PER -->|/perception/objects| GP[graph_planner_node<br/>A* / LPA*]
    PER --> MON[monitors_node<br/>deviation · obstacle]
    MON -->|/failure_event| REC[recovery_manager_node]
    REC -->|/recovery/directive| SUP[supervisor_node<br/>FSM]
    SUP -->|/recovery/report| REC
    SUP -->|GraphPlan| GP
    SUP --> MG[MoveIt move_group]
    SUP -->|CheckTrajectorySafety| MON
  end
  CAM -->|/camera/*| VIS
  SUP -->|FollowJointTrajectory| JTC
  SUP -->|/gripper/suction| SUC
  JTC -->|/joint_states| MON
```

The failure flow uses **topics only**: detectors → `/failure_event` → recovery manager → `/recovery/directive`
→ supervisor → `/recovery/report`. There are no service calls between the recovery manager and the supervisor,
so no circular waits are possible.

## 3. Hardware architecture

```mermaid
flowchart LR
  PC["Laptop<br/>MoveIt, perception, supervisor"] -- "pymycobot serial /dev/ttyAMA0 @1 Mbaud<br/>(on the Pi) or TCP socket" --> MC[myCobot 280 Pi<br/>6 servos + ATOM]
  MC -- "GPIO 5 (pump), GPIO 2 (vent valve)" --> PUMP[suction pump]
  CAMR["Phone camera (IP Webcam, Wi-Fi),<br/>calibrated, pose from scene.yaml/URDF"] -- video --> PC
```

The deviation monitor only needs `/joint_states` and the planned trajectory, so it works identically on the
hardware adapter. The obstacle monitor needs the calibrated camera: on the real setup the phone stream is
remapped to the camera topics (`rgb_topic`, `info_topic`).

## 4. Software architecture

| Layer | Contents | Swapped between sim and hardware? |
|---|---|---|
| Robot I/O | Gazebo + JTC + simulated suction **or** hardware adapter | yes (the only difference) |
| Description | URDF/xacro (`use_sim` arg), SRDF, `scene.yaml` | shared |
| Motion | MoveIt `move_group` (KDL IK, OMPL, Cartesian), `MoveItClient` | shared |
| Perception | `vision_detector_node`, `perception_node` | shared (HSV ranges must be re-measured on a real camera) |
| Planning | `graph_planner_node` (lattice, A*, LPA*) | shared |
| Monitoring | `monitors_node` (deviation, obstacles) | shared |
| Decision | `recovery_manager_node`, `supervisor_node` | shared |

## 5. ROS node graph

```mermaid
flowchart TB
  cam[/camera/color/image_raw<br/>/camera/depth/image_raw<br/>/camera/color/camera_info/] --> vd[vision_detector_node]
  vd -- /perception/detections --> pn[perception_node]
  pn -- /perception/objects --> gp[graph_planner_node]
  pn -- /perception/objects --> mon[monitors_node]
  pn -- /perception/objects --> sup[supervisor_node]
  js[/joint_states/] --> mon & sup & mg[move_group]
  sup -- /system_state --> pn & mon & rec[recovery_manager_node]
  sup -- /supervisor/active_trajectory<br/>/supervisor/active_route --> mon
  mon & sup -- /failure_event --> rec
  rec -- /recovery/directive --> sup
  sup -- /recovery/report --> rec
  sup -- /graph_plan action --> gp
  sup -- /check_trajectory_safety --> mon
  sup -- FollowJointTrajectory --> ctrl[arm_group_controller / hardware_adapter]
  sup -- /gripper/suction --> grip[suction_gripper_sim / hardware_adapter]
  clk[clock_throttle C++] -- /clock --> all((all sim-time nodes))
```

## 6. Packages

Nine packages are used for the two failures; `failure_aware_benchmarks` (A* vs LPA* timing) and
`failure_aware_tools` (Gazebo clock helper) support testing and simulation speed.

| Package | Type | Contents |
|---|---|---|
| `failure_aware_interfaces` | ament_cmake | messages `FailureEvent`, `PerceptionObject/Array`, `RecoveryDirective`, `SystemState`; services `CheckTrajectorySafety`, `TriggerFailure` (sim test trigger); actions `ExecuteManipulation`, `GraphPlan` |
| `failure_aware_bringup` | python | URDF/xacro, SRDF, MoveIt + controller configs, `scene.yaml` (single source of truth), world generator, launch files, RViz config, `check_srdf` |
| `failure_aware_core` | python | `supervisor_node`, `run_task`, FSM, MoveIt client, planning-scene sync, FK, event helpers |
| `failure_aware_perception` | python | `vision_detector_node`, `perception_node`, `detector.py`, `tracker.py` (unit-tested on a recorded Gazebo frame) |
| `failure_aware_planning` | python | `graph_planner_node`, `workspace_graph.py`, `astar_planner.py`, `lpa_star_planner.py`, `moveit_bridge.py` |
| `failure_aware_monitors` | python | `monitors_node` (= `deviation_monitor_node` + `dynamic_obstacle_monitor_node`, which also run standalone) |
| `failure_aware_recovery` | python | `recovery_manager_node`, `policy.py` |
| `failure_aware_sim_scenarios` | python | `suction_gripper_sim`, `failure_injector`, `scenario_runner` (simulation only) |
| `failure_aware_hardware` | python | `hardware_adapter_node`, serial/socket/mock backends |
| `failure_aware_benchmarks` | python | `benchmark_runner` (A* vs LPA*), `plot_benchmarks` |
| `failure_aware_tools` | **C++** | `clock_throttle` (bounded-rate `/clock` relay) |

## 7. Topics

| Topic | Type | Publisher → subscribers |
|---|---|---|
| `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/color/camera_info` | sensor_msgs | camera → vision_detector, perception |
| `/perception/detections` | PerceptionArray | vision_detector → perception |
| `/perception/objects` | PerceptionArray | perception → planner, monitors, supervisor |
| `/perception/markers`, `/perception/debug_image`, `/perception/stats` | viz / JSON | perception → RViz, benchmarks |
| `/joint_states` | JointState | controller / hardware adapter → deviation monitor, supervisor, MoveIt |
| `/system_state` (latched) | SystemState | supervisor → all |
| `/supervisor/active_trajectory` | JointTrajectory | supervisor → deviation monitor (the plan to compare with) |
| `/supervisor/active_route` | PoseArray | supervisor → obstacle monitor (the route to keep clear) |
| `/failure_event` | FailureEvent | monitors, supervisor → recovery manager |
| `/recovery/directive` | RecoveryDirective | recovery manager → supervisor |
| `/recovery/report` | FailureEvent (recovery_status) | supervisor → recovery manager |
| `/monitors/tracking_error`, `/monitors/obstacle_status` | String (JSON) | monitors → logs (live deviation in mm, obstacle checks) |
| `/supervisor/events`, `/recovery/status` | String (JSON) | logs / metrics |
| `/graph_planner/markers`, `/supervisor/markers` | MarkerArray | RViz (routes, replanned routes, TCP target, status) |
| `/emergency_stop` | std_msgs/Bool | operator → hardware adapter |
| `/sim/*` | various | **simulation only** (ground truth for grading, raw clock) |

## 8. Actions and services

| Name | Type | Server |
|---|---|---|
| `/execute_manipulation` | ExecuteManipulation | supervisor (one task at a time) |
| `/graph_plan` | GraphPlan | graph_planner_node |
| `/arm_group_controller/follow_joint_trajectory` | control_msgs/FollowJointTrajectory | JTC (sim) / hardware adapter |
| `/check_trajectory_safety` | CheckTrajectorySafety | dynamic_obstacle_monitor_node |
| `/compute_ik`, `/compute_cartesian_path`, `/plan_kinematic_path`, `/check_state_validity`, `/apply_planning_scene` | moveit_msgs | MoveIt move_group |
| `/gripper/suction` | std_srvs/SetBool | suction_gripper_sim / hardware adapter |
| `/hardware/enable` | std_srvs/SetBool | hardware adapter |
| `/trigger_failure`, `/sim/reset_scene` | TriggerFailure, Trigger | failure_injector (sim only) |

## 9. TF frames

```
world
├── mount_plate ── g_base ── joint1 ── … ── joint6 ── joint6_flange ── suction_tcp   (+z = approach, points down)
│                     └── pump_box
└── camera_pole
└── camera_link ── camera_color_optical_frame      (REP-103: z forward, x right, y down)
```
`world` is the floor origin, with +x pointing from the robot towards the camera. The camera is part of the URDF,
so `robot_state_publisher` is the single source of the eye-to-hand extrinsics.

## 10. Planning algorithms

* **Lattice:** 0.02 m, 26-connected; x ∈ [0.04, 0.30], y ∈ [-0.26, 0.26], z from 3 to 20 cm above the table
  (3402 vertices); restricted to the IK-reachable annulus r ∈ [0.09, 0.26] m (measured reachability map).
  Obstacles are inflated by 3 cm. Edge cost is Euclidean length (∞ if blocked; edge-midpoint test). Edge costs are
  cached and invalidated exactly over the vertex set returned by each obstacle update.
* **A\*:** Euclidean heuristic (admissible and consistent); used as the fresh-search baseline.
* **LPA\*** (Koenig, Likhachev & Furcy 2004): rooted at the **goal**, so that
  - a moved start (robot stopped mid-route) only re-keys the open list, and all g/rhs values stay valid;
  - an obstacle change updates only the vertices whose incident edges changed;
  - a goal change resets the search (it is a new problem);
  - an O(1) rhs update is used when g decreases.
  It is unit-tested against Dijkstra and against fresh A* on random event sequences (identical costs).
* **Execution:** route → line-of-sight simplification (annulus-aware) → densified Cartesian path in MoveIt
  (fraction ≥ 0.98) → fallback OMPL RRTConnect to IK(goal) → `/check_trajectory_safety` → FollowJointTrajectory.
* **Snapping:** start/goal points further than 6 cm / 3 cm from a free vertex are *rejected*, never silently moved.

## 11. Failure detection

| Failure | Detector | Evidence | Threshold |
|---|---|---|---|
| **Trajectory deviation** (`failure_type` 2) | deviation monitor | joint state vs planned trajectory at (t − start − latency); FK TCP error | TCP 20 mm or joint 0.15 rad for 0.1 s (sim) (nominal max 5.7 mm / 0.030 rad) |
| **Dynamic obstacle** (`failure_type` 3) | obstacle monitor | perceived obstacle box (+1.5 cm route clearance) intersects the remaining route | CRITICAL if within 6 cm of the TCP |
| Safety net (`EXECUTION_ANOMALY`, 6) | deviation monitor / supervisor / perception | trajectory not finished after 1.5·T + 4 s, no joint_states for 1 s, a re-planned motion rejected by `/check_trajectory_safety`, no route/IK/plan, controller error, no camera detections for 3 s | — |

The tracker distinguishes an **occluded** object (something in front of it: its pose is kept) from one that is
gone (the camera sees the surface behind it), so a pillar that is briefly hidden by the arm stays on the map.

## 12. Recovery state machine

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> PERCEIVING: task
  PERCEIVING --> PLANNING
  PLANNING --> EXECUTING
  EXECUTING --> EXECUTING: next phase
  EXECUTING --> COMPLETED: placed + home
  PERCEIVING --> FAILURE_DETECTED
  PLANNING --> FAILURE_DETECTED
  EXECUTING --> FAILURE_DETECTED: directive / phase failure
  FAILURE_DETECTED --> RECOVERING
  RECOVERING --> REPLANNING: REPLAN_FROM_CURRENT / WAIT_AND_RETRY
  REPLANNING --> PLANNING
  RECOVERING --> SAFE_STOP: SAFE_ABORT
  SAFE_STOP --> ABORTED
  COMPLETED --> IDLE
  ABORTED --> IDLE
```

| Failure | Directive | What the supervisor does |
|---|---|---|
| TRAJECTORY_DEVIATION | REPLAN_FROM_CURRENT (≤3) | cancel the controller goal, settle 1 s, re-plan the interrupted phase from the measured state (half speed from the 2nd try) |
| DYNAMIC_OBSTACLE | REPLAN_FROM_CURRENT, from the 3rd try WAIT_AND_RETRY (wait 3 s) (≤4) | stop before the hazard, obstacle map updated by perception, **incremental LPA\*** repair, `/check_trajectory_safety`, execute |
| EXECUTION_ANOMALY (safety net) | WAIT / REPLAN / SAFE_ABORT | no feedback or controller failure → safe abort; planning failure → wait and retry; unsafe motion → re-plan |

Guards: events are ignored outside an active task; duplicates (same type and entity, within 2 s or while being
handled) are ignored; per-type attempt limits plus a per-task budget of 8 lead to SAFE_ABORT; only the supervisor
commands the arm; a second task goal is rejected; when several directives are pending, the strongest one wins;
before every descent a stale-target guard re-checks the live perception.

Recovery parameters (`recovery_manager_node`): `max_attempts_deviation` = 3, `max_attempts_obstacle` = 4,
`max_total_recoveries` = 8, `dedup_window_s` = 2.0.

## 13. Gazebo setup

The world is generated from `scene.yaml` at launch: floor, walls, a workbench with a mat and legs, safety
markings, the tray, five coloured objects (masses, inertias, friction), the orange pillar (dynamic obstacle),
cabinet, monitor, whiteboard, e-stop box and lights. The GUI layout includes the robot camera image panel.
`render.shadows` is off by default: there is no GPU, and shadows roughly double the camera render cost.
Inside the system, ground truth is only used by sim-side nodes (suction emulation, scenario grading).

## 14. Installation

```bash
sudo apt install ros-humble-desktop ros-humble-moveit ros-humble-ros-gz ros-humble-gz-ros2-control \
     ros-humble-ros2-controllers ros-humble-cv-bridge python3-opencv python3-scipy python3-matplotlib
sudo apt install --only-upgrade 'ros-humble-moveit*'      # all MoveIt packages must have the same version
pip3 install pymycobot                                    # hardware only
```

## 15. Build

```bash
cd ~/failure_aware_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to failure_aware_bringup
source install/setup.bash
```
`src/failure_aware_*` are symlinks to `~/ros_endsem_project/src/` (the source of truth).

## 16. Launching the simulation

```bash
./run_demo.sh --scenario trajectory_deviation   # GUI + RViz, push on the arm -> re-plan; keeps running
./run_demo.sh --scenario dynamic_obstacle       # GUI + RViz, pillar on the route -> LPA* repair
./run_demo.sh --scenario all --repeat 2 --headless --no-rviz --exit
./stop_demo.sh                                  # clean shutdown
```
`run_demo.sh` sources ROS, checks dependencies (including the MoveIt version consistency), builds if needed,
validates the URDF (`check_urdf`), stops stale instances and then starts the whole stack:
Gazebo → spawn → controllers → MoveIt → perception → planner → monitors → recovery → supervisor → RViz.
It waits until every object is tracked, runs the scenario and writes logs to `~/.ros/failure_aware_logs/<time>/`.

Manual: `ros2 launch failure_aware_bringup simulation.launch.py [headless:=true] [rviz:=true]`, then
`ros2 run failure_aware_core run_task --target red_cube`.

Watch the failure handling live: `ros2 topic echo /failure_event`, `ros2 topic echo /monitors/tracking_error`,
`ros2 param get /deviation_monitor_node tcp_error_threshold`.

## 17. Scenarios

`ros2 run failure_aware_sim_scenarios scenario_runner --scenario <name> [--repeat N]`. Each run resets the
world, sends one real task and injects its failure at a defined point of the **observed** execution. Grading
uses simulator ground truth: the object must physically rest in the tray, the failure must be detected and the
expected recovery must be issued.

| # | name | initial scene | trigger | expected event | expected recovery |
|---|---|---|---|---|---|
| 1 | normal | 5 objects, pillar parked | — | none | — |
| 2 | trajectory_deviation | same | wrench on the forearm during transport | TRAJECTORY_DEVIATION | REPLAN_FROM_CURRENT |
| 3 | dynamic_obstacle | same | pillar placed 9 cm ahead on the **active** route during transport | DYNAMIC_OBSTACLE | stop + LPA* replan |

Scenario numbers 2 and 3 match `FailureEvent.failure_type`. The observed results, execution and recovery times
are in [Test results](#test-results) and `results/scenarios_recovery/`. Each run's JSON contains every failure
event, directive, report and the full supervisor event log.

## 18. Benchmarks

```bash
ros2 run failure_aware_benchmarks benchmark_runner --seeds 30 --events 12     # A* vs LPA*, offline
scripts/run_benchmarks.sh 2 30 1      # REPEATS SEEDS REPEATS_WITHOUT_RECOVERY: planning + scenarios with/without recovery + plots
ros2 run failure_aware_benchmarks plot_benchmarks                             # figures + results/benchmark_summary.md
```
Fairness: identical lattices and event sequences; both edge caches are cleared before every timed plan; every LPA*
cost is asserted equal to fresh A*; GC is disabled while timing; the sim is stopped during the offline benchmark.
"Without recovery" is the identical system with the recovery manager disabled (detection still runs; a failure
leads to the supervisor's fail-stop).

## 19. Hardware integration

```bash
ros2 launch failure_aware_bringup hardware.launch.py backend:=serial port:=/dev/ttyAMA0 baud:=1000000
ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"      # explicit arming
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: true}"      # e-stop (latched)
```
**Hardware launch options** (`hardware.launch.py`): `speed_percent` (default 30), `pump_mode:=atom|gpio`
(ATOM pins 5/2 as in the vendor ROS 2 driver, or Pi BCM GPIO 20/21 as in Elephant's 280 Pi suction docs; gpio
requires the adapter to run on the Pi), `stream_rate_hz`/`feedback_rate_hz` (default 10 Hz each; the serial/socket
link is shared), and `rgb_topic`/`depth_topic`/`info_topic` to remap the camera stream. The adapter also
enforces the datasheet joint ranges (J1 ±168°, J2 ±135°, J3 ±150°, J4 ±145°, J5 ±165°, J6 ±180°, minus 2° margin)
on top of the URDF limits, and supports `joint_signs`/`joint_offsets` parameters if commissioning shows a sign or
zero mismatch. The camera images must be in frame `camera_color_optical_frame`: that frame already comes from the
URDF, at the pose in `scene.yaml camera`.

**What must be edited in `scene.yaml` for the real lab:** `camera` (measured pose relative to the robot base),
`place_tray`, `objects` (real colours and sizes: the detector classifies by size), `colors` (HSV under the lab
lighting) and an orange obstacle (`dynamic_obstacle`). `scenario_runner` and the failure injector are
simulation-only; on hardware use `run_task --target <id>`, push the arm by hand or place the obstacle by hand.

**Commissioning procedure** (do it in this order and stop at the first failure):
1. Mechanical: free workspace, the robot bolted to the mount, suction cup fitted, e-stop reachable.
2. `backend:=mock`: the whole stack starts, `run_task` plans and "executes" against the mock. No hardware is touched.
3. Connect (`backend:=serial` on the Pi, or `socket` from a PC). **Do not enable.** Check that `/joint_states`
   follows the arm when it is moved by hand (servos released), and check the joint signs against RViz.
4. `/hardware/enable true`; send a small single-joint trajectory at `speed_percent:=20`; test the e-stop
   during motion.
5. Pump: `/gripper/suction true/false` with no object. If the pump does not react with the default
   `pump_mode:=atom` (pins 5/2), relaunch with `pump_mode:=gpio` (Pi BCM 20/21).
6. Camera: fix the camera stand, calibrate the camera and enter its pose in `scene.yaml camera`. Verify that the
   detected object positions match a ruler (< 1 cm). Re-calibrate whenever the stand moves.
7. Re-measure the HSV ranges under the lab lighting (`colors` in `scene.yaml`).
8. Re-calibrate the deviation thresholds from nominal tracking (`/monitors/tracking_error`).
9. Only then run `run_task` at reduced speed, with one hand on the e-stop.

## 20. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| IK always fails, `libmoveit_robot_state.so.2.5.9: cannot open` | mixed MoveIt versions → `sudo apt install --only-upgrade 'ros-humble-moveit*'` |
| Gazebo aborts with `Ogre::UnimplementedException` (WSL) | GPU driver lacks a texture operation → `export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` before `run_demo.sh` |
| Controller rejects goals "time between points … not strictly increasing" | OMPL request adapters not loaded: they must be under the `ompl.` namespace (fixed in `launch_common.py`) |
| Real-time factor collapses (< 0.1) | stale processes (`./stop_demo.sh`), or `/clock` not throttled; check `top` |
| Detections arrive at < 1 Hz | image subscriptions must be RELIABLE (large frames are dropped over best-effort) |
| Object seen as `unknown_*` | colour range overlap: re-measure the hue (`tools/capture_frame.py`), see `scene.yaml colors` |
| Place descent stops part-way | self-collision near the base: keep the tray at x ≥ 0.08 m |
| `pkill -f <pattern>` kills your own shell | use bracket patterns (`[i]gn gazebo`) or `./stop_demo.sh` |

---

## Key engineering decisions
* **One source of truth** (`scene.yaml`) for the world, URDF camera, perception colour/size library, planning
  scene and scenarios.
* **Goal-rooted LPA\***, so that the common replanning case (the robot stopped somewhere else) costs a re-key
  instead of a new search.
* **Planned-vs-measured deviation**, independent of the controller, so it works identically on the hardware
  adapter. The 20 mm / 0.1 s alarm sits well above the measured normal tracking error (max 5.7 mm).
* **Topic-only failure flow**, a single motion owner and bounded recovery, so conflicting commands and recovery
  loops are structurally impossible.
* **SAM 2.1 not used:** there is no GPU, no torch and no weights on the VM, and its CPU latency would exceed the
  camera period. The detector's backend parameter keeps a learned mask generator pluggable.
* **C++ only where it pays:** the bounded-rate clock relay. The 500 Hz `/clock` alone consumed most of the CPU.

## Test results

Generated evidence: [ACCEPTANCE_REPORT.md](ACCEPTANCE_REPORT.md), `results/benchmark_summary.md`,
`results/figures/`. All numbers below come from the **Gazebo simulation**.

**Scenarios** (Gazebo, graded with ground truth; with recovery ×2, without recovery ×1):

| # | scenario | with recovery: pass | mean exec s | mean detect s | mean recovery s | without recovery: pass (task success) |
|---:|---|---|---:|---:|---:|---|
| 1 | normal | 2/2 | 22.55 | – | – | 1/1 (1/1) |
| 2 | trajectory_deviation | 2/2 | 23.58 | 0.18 | 4.25 | 0/1 (1/1) |
| 3 | dynamic_obstacle | 1/2 | 33.54 | 0.31 | 9.84 | 0/1 (0/1) |

dynamic_obstacle was repeated 5 more times (`results/dynamic_obstacle_extra_runs/`): 4/5 PASS, so **5/7 overall**.
The two non-passing runs were both caused by the test harness placing the pillar relative to the graph route while the
arm was following an OMPL fallback motion: once the forearm (joint 4) clipped the pillar during the re-planned motion,
after which every new plan started in contact and the system made a **controlled safe stop** (no unsafe motion); once
the fallback motion bypassed the pillar entirely, so the task succeeded but there was nothing to detect.

**Perception** (live Gazebo, 40 frames): detection 100 % of 5 objects, 0 false positives, 3-D error mean 2.7 mm / max 3.4 mm, latency 0.125 s (p95 0.154 s), 4.0 Hz; tracker checks (occlusion, movement, new obstacle) 10/10.

**Planning** (30 seeds, 588 plans): every LPA* repair equals fresh A* (asserted). LPA* expands ~0 vertices for off-route,
removal and start-change events (A* median 18–79) but, in Python on this 3402-vertex lattice, is faster in wall time only for
start changes (1.8 vs 2.2 ms median); for an obstacle on the current route it is ~3x slower (82 vs 25 ms). See the figure below.

![planning](results/figures/planning_time_expansions.png)

**Unit tests:** 67 passed (`scripts/run_tests.sh`). **Hardware (mock backend):** 12/12. **One-command demo:** PASS, exit 0.

**Bugs found by testing and fixed:** OMPL adapters in the wrong parameter namespace (untimed trajectories),
suction-sim subscription race, best-effort image QoS dropping frames, 500 Hz /clock CPU starvation (C++ throttle),
held object mis-detected as an obstacle, tray self-collision, supervisor executor shutdown on a callback exception,
stale interrupt / directive races, recovery deduplication deadlock, phantom MoveIt attachment after aborts,
planning-scene sync vs attach race, IK-branch selection for descents, and an LPA* floating-point near-tie
termination bug.
