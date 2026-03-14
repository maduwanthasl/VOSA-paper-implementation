# VOSA Integration Plan — Kinova Mico + rp_pro

> **Date**: 2026-03-07  
> **Paper**: "Toward Zero-Shot User Intent Recognition in Shared Autonomy" (HRI 2025)  
> **Official Repo**: https://github.com/aria-lab-code/VOSA  
> **Target Robot**: Kinova Mico m1n6s200 (6-DOF, 2-finger gripper)  
> **Existing Workspace**: `rp_pro` (ROS 2 Jazzy, Mico bridge, perception, shared autonomy)

---

## 1. Integration Strategy

### How the Official VOSA Repo Is Used

The official VOSA repository (`aria-lab-code/VOSA`) is a **ROS 1 (Noetic) catkin package** built for a **Kinova Gen3 7-DOF arm** using `kortex_driver`. It is a **monolithic research codebase** — a single package (`hri-kinova-research`) containing all Python scripts in `src/shared_control/real/`.

**Key architectural differences from our system:**

| Aspect | Official VOSA | Our System |
|--------|--------------|------------|
| ROS version | ROS 1 Noetic | ROS 2 Jazzy |
| Robot | Kinova Gen3 (7-DOF) | Kinova Mico m1n6s200 (6-DOF) |
| Robot driver | `kortex_driver` (ROS 1) | `kinova_bringup` (Noetic) + Foxy bridge + Jazzy gateway |
| Camera | RealSense (wrist) | RealSense D435 (wrist) |
| Object detection | YOLOv5 | YOLO11 (Ultralytics) |
| Perception | Point cloud → background filter → box filter → KMeans clustering | YOLO → depth → 3D deprojection + TF2 |
| FK computation | Custom `ForwardKinematics.py` | TF2 via URDF + `robot_state_publisher` |
| Joystick | Xbox controller via `custom_joy_node.py` | RadioMaster Pocket via `joy_to_motion` |
| Build system | catkin | colcon (ament_python / ament_cmake) |

**Strategy**: We use the official VOSA repo as a **conceptual and algorithmic reference**, not as direct code to run. The repo is cloned into `vosa_ws/src/vosa_reference/` for reference. Our ROS 2 implementation re-implements the VOSA algorithms in a modular, package-per-concern architecture.

### What Stays Unchanged (Reference Only)

From the official VOSA repo, the following **algorithms** are kept faithful to the paper:

- **Confidence computation**: `w1 * dot(u_h, u_r) + w2 * exp(-dist)` — directional agreement + distance proximity
- **Alpha mapping**: Linear / sigmoid / piecewise methods for computing autonomy level from confidence
- **Blended control**: `α * u_r + (1 - α) * u_h` — weighted blend of robot and human commands
- **Goal inference**: Softmax over per-goal raw confidences → argmax for predicted intent
- **State machine logic**: Sensing → grasp → place cycle from `pick_and_place_vision.py`
- **User study experiment logging structure** from `user_study.py`

### What Must Be Adapted

- **Robot command interface**: Gen3 `kortex_driver` services → Mico twist bridge
- **Forward kinematics**: Custom FK class → TF2 lookups via `robot_state_publisher`
- **Point cloud filtering**: Custom background/box filters → rp_pro's existing depth-to-3D pipeline
- **Object detection**: YOLOv5 → YOLO11 (already running in rp_pro)
- **Joystick mapping**: Xbox axes mapping → RadioMaster/Xbox configurable mapping
- **Coordinate frames**: Gen3 `base_link` → Mico `root` frame

### How `rp_pro` Fits

`rp_pro` remains the **robot infrastructure workspace**. It provides:

- Mico bridge (Docker containers + Jazzy gateway)
- RealSense camera launch
- Robot TF tree (`robot_state_publisher` with URDF)
- Joystick node

`vosa_ws` **subscribes to topics** provided by `rp_pro`. Both workspaces are sourced simultaneously:

```bash
source ~/rp_pro/install/setup.bash
source ~/vosa_ws/install/setup.bash
```

### What Stays Outside `vosa_ws`
- `noetic_kinova` Docker container (robot driver)
- `foxy_bridge` Docker container (ROS 1 ↔ ROS 2 bridge)
- `jazzy_gateway_node.py` (WebSocket bridge)
- `robot_state_publisher` + URDF
- RealSense camera driver
- `joy_node` (raw joystick)
- `kinova_description` meshes (for visualization)

### Minimal Migration Principle

From `rp_pro`, we copy **zero packages wholesale**. Instead:

- **Topic interfaces** are used directly (subscribe to `/object_centroids`, `/joy`, `/joint_states`, etc.)
- **Configuration patterns** (frame names, axis mappings) are extracted into YAML configs
- **Perception pipeline** from rp_pro runs as-is; VOSA nodes consume its outputs
- **Robot adapter** wraps the command interface without duplicating bridge logic

---

## 2. Target Workspace Architecture

```
vosa_ws/
├── src/
│   ├── vosa_reference/          # Official VOSA repo (reference only, not built)
│   │   └── hri-kinova-research/
│   │       ├── src/shared_control/real/
│   │       ├── launch/
│   │       └── config/
│   │
│   ├── vosa_interfaces/         # Custom ROS 2 message/service definitions
│   │   ├── msg/
│   │   │   ├── ObjectCandidate.msg
│   │   │   ├── ObjectCandidateArray.msg
│   │   │   ├── IntentScore.msg
│   │   │   ├── IntentScoreArray.msg
│   │   │   ├── ArbitrationState.msg
│   │   │   └── ExperimentEvent.msg
│   │   ├── srv/
│   │   │   └── ResetExperiment.srv
│   │   ├── action/
│   │   │   └── GraspObject.action
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   ├── vosa_perception/         # Object candidate discovery from sensor data
│   │   ├── vosa_perception/
│   │   │   ├── __init__.py
│   │   │   ├── candidate_extractor_node.py
│   │   │   └── clustering_utils.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── vosa_intent/             # Intent hypothesis generation & confidence scoring
│   │   ├── vosa_intent/
│   │   │   ├── __init__.py
│   │   │   ├── intent_estimator_node.py
│   │   │   └── scoring.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── vosa_arbitration/        # Shared autonomy blending & state machine
│   │   ├── vosa_arbitration/
│   │   │   ├── __init__.py
│   │   │   ├── arbitration_node.py
│   │   │   ├── blending.py
│   │   │   └── task_state_machine.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── robot_adapter_mico/      # Mico-specific command translation layer
│   │   ├── robot_adapter_mico/
│   │   │   ├── __init__.py
│   │   │   ├── mico_command_node.py
│   │   │   └── gripper_controller.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── vosa_experiment/         # Experiment logging & user study infrastructure
│   │   ├── vosa_experiment/
│   │   │   ├── __init__.py
│   │   │   ├── experiment_logger_node.py
│   │   │   └── trial_manager.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   └── vosa_launch/             # System launch files & configuration
│       ├── launch/
│       │   ├── vosa_full.launch.py
│       │   ├── vosa_perception.launch.py
│       │   ├── vosa_autonomy.launch.py
│       │   └── vosa_experiment.launch.py
│       ├── config/
│       │   ├── vosa_params.yaml
│       │   ├── mico_adapter.yaml
│       │   └── joystick_xbox.yaml
│       ├── rviz/
│       │   └── vosa.rviz
│       ├── CMakeLists.txt
│       └── package.xml
│
├── VOSA_INTEGRATION_PLAN.md
└── README.md
```

### Package Descriptions

| Package | Purpose | Source | Adaptation Level | Dependencies |
|---------|---------|-------|-----------------|--------------|
| **vosa_reference** | Read-only clone of official VOSA repo for algorithmic reference | Official repo | None (not built) | None |
| **vosa_interfaces** | Custom message/service/action definitions for VOSA pipeline | New | New | rosidl_default_generators, geometry_msgs, std_msgs |
| **vosa_perception** | Converts rp_pro perception outputs (centroids, object lists) into VOSA `ObjectCandidateArray` | New, inspired by VOSA `clustering.py` + `BoxedFilter.py` | Adapted — uses rp_pro topic outputs instead of raw point cloud clustering | vosa_interfaces, geometry_msgs, diagnostic_msgs |
| **vosa_intent** | Per-object intent scoring using joystick agreement + distance (faithful to VOSA paper) | New, algorithm from VOSA `pick_and_place_vision.py` `compute_confidence()` + `infer_goal()` | Adapted — uses TF2 instead of custom FK, ROS 2 API | vosa_interfaces, geometry_msgs, sensor_msgs, tf2_ros |
| **vosa_arbitration** | Blended control computation + task state machine (sense/grasp/place) | New, algorithm from VOSA `blend_inputs()` + `compute_alpha()` | Adapted — ROS 2, configurable parameters, safety limits | vosa_interfaces, geometry_msgs |
| **robot_adapter_mico** | Translates VOSA velocity commands → Mico twist commands via bridge topics | New | New — wraps rp_pro bridge interface | geometry_msgs, std_msgs |
| **vosa_experiment** | User study logging, trial management, data recording | New, structure from VOSA `user_study.py` | Adapted — ROS 2, CSV/JSON logging, service-based control | vosa_interfaces, std_msgs |
| **vosa_launch** | Launch files, YAML configs, RViz configs for the full VOSA system | New | New | All VOSA packages |

---

## 3. Analysis of the Official VOSA Repository

### Repository Structure

```
VOSA/
├── .idea/                          # IDE config
├── hri-kinova-research/           # Main ROS 1 catkin package
│   ├── CMakeLists.txt             # Catkin build — depends on kortex_driver, geometry_msgs, roscpp, rospy, std_msgs
│   ├── README.md
│   ├── config/
│   │   └── xbox.config.yaml       # Xbox controller axis/button mapping
│   ├── launch/
│   │   ├── shared_control_central.launch        # Main launch: kortex_driver + joy + camera + filters + YOLO + clustering
│   │   ├── shared_control_pick_n_place.launch   # Pick & place experiment
│   │   ├── shared_control_deceptive_grasping.launch
│   │   └── shared_control_shelving.launch
│   └── src/
│       ├── __init__.py
│       └── shared_control/
│           └── real/
│               ├── ActuatorModel.py        # Data class for 7-DOF joint positions + tool pose
│               ├── BackgroundFilter.py     # RGB threshold + distance filter on point cloud
│               ├── BoxedFilter.py          # Workspace bounds filter + FK camera→world transform
│               ├── ForwardKinematics.py    # Custom DH-parameter FK for Gen3
│               ├── KinovaRobot.py          # Gen3 robot interface (services, feedback, gripper, motion)
│               ├── clustering.py           # KMeans clustering on filtered point cloud → centroids
│               ├── custom_joy_node.py      # Xbox joystick remapper (XY/Z mode toggle)
│               ├── getWorldCoordinates.py  # Camera→world coordinate transform via FK
│               ├── new_pick_task.py         # (Variant pick task)
│               ├── pick_and_place_vision.py # **CORE**: VOSA shared autonomy main loop
│               ├── pick_familiarity.py      # Familiarity/training task
│               ├── place_shelving_vision.py # Shelving experiment variant
│               ├── user_study.py           # Experiment logging infrastructure
│               ├── videocaptureasync.py     # Async camera capture utility
│               └── yolo.py                 # YOLOv5 object detection node
├── .gitignore
├── CMakeLists.txt                 # Symlink to hri-kinova-research/CMakeLists.txt
├── LICENSE                        # MIT
└── README.md
```

### Major Modules

#### 1. Perception Pipeline

**Flow**: RealSense → BackgroundFilter → BoxedFilter → clustering → centroids

- `BackgroundFilter.py`: Subscribes `/camera/depth/color/points` (PointCloud2), filters by RGB threshold (>180) and distance from origin (>0.1m). Publishes `/filtered_points`.
- `BoxedFilter.py`: Takes filtered point cloud, transforms from camera frame to world using custom FK (`ForwardKinematicsKinova.camera_xyz_to_world()`), applies workspace bounds (`X: [0, 1.17], Y: [0.20, 0.70], Z: [-0.005, 10.0]`). Publishes `/filtered_boxed_point_cloud`.
- `clustering.py`: Subscribes to `/filtered_boxed_point_cloud` + `/num_objects` (from YOLO). Voxel downsamples (0.05m), runs KMeans with k = num_objects. Publishes `/clusters` as `PointCloud`.
- `yolo.py`: YOLOv5s on `/camera/color/image_raw`. Publishes `/num_objects` (count of detected objects). Used to set KMeans k value.

#### 2. Intent Scoring (from `pick_and_place_vision.py`)

```python
# Confidence = w1 * dot(human_input, robot_direction) + w2 * exp(-distance)
w1 = 0.3  # directional agreement weight
w2 = 0.7  # distance proximity weight
term1 = w1 * np.dot(human_inp, ur[0:3])
term2 = w2 * math.exp(-dist_to_goal)
confidence = max(min(term1 + term2, 1.0), 0.0)
```

Goal inference uses softmax over all per-goal confidences.

#### 3. Alpha Mapping (from `pick_and_place_vision.py`)

Three methods: `linear`, `sigmoid`, `piecewise` (default used: piecewise)

```python
# Piecewise: alpha_min=0.0, alpha_max=0.8
if confidence < 0.4: alpha = 0.0
elif 0.4 <= confidence < 0.7: alpha = linear interpolation
else: alpha = 0.8
```

#### 4. Blended Control

```python
blended = alpha * ur + (1 - alpha) * displacement_h
```

Where:
- `ur` = unit vector from EE to inferred goal (robot's desired direction)
- `displacement_h` = normalized human joystick input
- When no human input and high confidence: `alpha = 1.0`
- Safety: blended command magnitude clamped to 1.0, then scaled by 0.5

#### 5. Task State Machine (implicit in main loop)

- **Gripper open** → `current_goal = obj_pos` (approach objects)
- **Gripper closed** → `current_goal = goal_pos` (approach place locations)
- Reset: Y button → home position
- Gripper triggers open/close, pop goals on successful placement

#### 6. Experiment Logging (`user_study.py`)

- 3 tasks × 3 treatments (Teleop, SAG, VOSA)
- Randomized treatment order per user
- Records: task_duration, cumulative_input
- File structure: `ROOT_FOLDER/user_id/task/treatment/timestamp/results.csv`

### Adaptation Map

| VOSA Component | Action | Reason |
|---------------|--------|--------|
| `pick_and_place_vision.py` — `compute_confidence()` | **Reuse algorithm** | Core VOSA scoring formula |
| `pick_and_place_vision.py` — `compute_alpha()` | **Reuse algorithm** | Alpha mapping methods |
| `pick_and_place_vision.py` — `blend_inputs()` | **Reuse algorithm** | Core blending formula |
| `pick_and_place_vision.py` — `infer_goal()` | **Reuse algorithm** | Softmax goal inference |
| `clustering.py` — KMeans pipeline | **Replace** | rp_pro already has YOLO → depth → 3D centroids |
| `BackgroundFilter.py`, `BoxedFilter.py` | **Replace** | rp_pro handles this via `bbox_depth_to_3d` |
| `yolo.py` | **Replace** | rp_pro has `yolo11_ros2` (better model) |
| `KinovaRobot.py` | **Replace** | Different robot (Mico vs Gen3) |
| `ForwardKinematics.py` | **Replace** | TF2 via URDF handles this |
| `custom_joy_node.py` | **Replace** | rp_pro has `joy_to_motion` |
| `ActuatorModel.py` | **Replace** | Not needed — ROS 2 JointState |
| `user_study.py` | **Adapt** | Keep structure, port to ROS 2 service pattern |
| `shared_control_central.launch` | **Replace** | New ROS 2 launch files |
| `xbox.config.yaml` | **Adapt** | Create equivalent YAML for our joystick |

---

## 4. Migration Checklist from `rp_pro`

### Components Assessment

| Component | Location in rp_pro | Action | Reason |
|-----------|-------------------|--------|--------|
| **Mico bridge** (Docker + gateway) | `mico_bridge/` | **DO NOT COPY** | Stays in rp_pro, VOSA subscribes to its topics |
| **robot_state_publisher + URDF** | `mico_bridge/m1n6s200.urdf`, `launch_robot_tf.sh` | **DO NOT COPY** | Launched from rp_pro, provides TF tree |
| **RealSense launch** | `launch_realsense_clean.sh` | **DO NOT COPY** | Launched from rp_pro, provides camera topics |
| **YOLO11 detector** | `src/yolo11_ros2/` | **DO NOT COPY** | Runs from rp_pro, publishes `/detections_2d` |
| **bbox_depth_to_3d** | `src/bbox_depth_to_3d/` | **DO NOT COPY** | Runs from rp_pro, publishes `/object_centroids` |
| **scene_graph_builder** | `src/scene_graph_builder/` | **DO NOT COPY** | Runs from rp_pro (optional for VOSA) |
| **moveit_scene_updater** | `src/moveit_scene_updater/` | **DO NOT COPY** | Runs from rp_pro (optional for VOSA) |
| **perception_launch** | `src/perception_launch/` | **DO NOT COPY** | Runs from rp_pro |
| **joy_to_motion** | `src/joy_to_motion/` | **DO NOT COPY** | Runs from rp_pro, but VOSA reads `/joy` directly |
| **shared_autonomy_alignment** | `src/shared_autonomy_alignment/` | **DO NOT COPY** | Superseded by VOSA packages (but keep for A/B comparison) |
| **kinova_description** | `mico_bridge/kinova_description/` | **DO NOT COPY** | Already installed via rp_pro |
| **fastrtps_no_shm.xml** | `rp_pro/fastrtps_no_shm.xml` | **COPY** config reference | DDS config needed by all nodes |
| **RViz config patterns** | `rp_pro/realsense_config.rviz` | **Reference** | Create new VOSA RViz config inspired by this |
| **Frame names** (`root`, `m1n6s200_end_effector`, `camera_color_optical_frame`) | Various files | **Extract to YAML** | Robot-specific config |
| **Joystick axis mapping** | `src/joy_to_motion/` | **Extract to YAML** | Controller-specific config |
| **pointcloud_generator.py** | `rp_pro/pointcloud_generator.py` | **DO NOT COPY** | Runs from rp_pro if needed |

### What Must NOT Be Copied

1. ❌ Entire `mico_bridge/` directory — this is infrastructure, not VOSA logic
2. ❌ Docker configs (`docker-compose.yml`, container scripts)
3. ❌ `noetic_kinova/` — ROS 1 driver internals
4. ❌ `foxy_bridge/` — bridge configuration
5. ❌ `jazzy_gateway_node.py` — WebSocket bridge node
6. ❌ YOLO model weights (`yolo11n.pt`) — too large, already in rp_pro
7. ❌ Build artifacts (`build/`, `install/`, `log/`)
8. ❌ `shared_autonomy_alignment/` — keep in rp_pro as baseline comparison

---

## 5. Robot Adapter Layer

### Package: `robot_adapter_mico`

This package **isolates all Mico-specific logic** so that the VOSA core packages remain robot-agnostic.

### Architecture

```
vosa_arbitration          robot_adapter_mico           rp_pro (bridge)
───────────────          ──────────────────          ─────────────────
                         ┌──────────────────┐
/vosa/cmd_vel ──────────►│ mico_command_node │──────► /mico/cmd_twist ──► Gateway ──► MICO
 (Twist)                 │                  │         (Twist)
                         │  • clamp speeds  │
                         │  • safety limits │
/vosa/gripper_cmd ──────►│  • frame adapt   │──────► /mico/gripper_cmd
 (Float64)               │                  │         (Float64)
                         │                  │
                         │  gripper_controller│
                         └──────────────────┘
```

### Inputs (from VOSA arbitration)

| Topic | Type | Description |
|-------|------|-------------|
| `/vosa/cmd_vel` | `geometry_msgs/Twist` | Blended velocity command from arbitration |
| `/vosa/gripper_cmd` | `std_msgs/Float64` | Gripper position command (0.0=open, 1.0=closed) |
| `/vosa/target_pose` | `geometry_msgs/PoseStamped` | Optional: target pose for waypoint motion |

### Outputs (to rp_pro bridge)

| Topic | Type | Description |
|-------|------|-------------|
| `/mico/cmd_twist` | `geometry_msgs/Twist` | Velocity command for Mico (via Jazzy gateway) |
| `/mico/gripper_cmd` | `std_msgs/Float64` | Gripper command (eventually to Noetic driver) |

### Safety Features

- **Velocity clamping**: Linear ≤ 0.30 m/s, Angular ≤ 1.0 rad/s (matching rp_pro limits)
- **Deadman switch**: Requires active joystick input or explicit enable signal
- **Emergency stop**: Publishes zero twist on any error condition
- **Watchdog**: If no command received for 200ms, sends zero twist
- **Workspace limits**: Optional position bounds check via TF2

---

## 6. Workspace Creation Plan

### Step-by-Step Commands

```bash
# 1. Create workspace
mkdir -p ~/vosa_ws/src
cd ~/vosa_ws

# 2. Clone official VOSA repo as reference (already done)
cd src
git clone https://github.com/aria-lab-code/VOSA.git vosa_reference

# 3. Mark reference as non-buildable
touch vosa_reference/COLCON_IGNORE

# 4. Create all packages (done by this plan)
# Packages created: vosa_interfaces, vosa_perception, vosa_intent,
#                   vosa_arbitration, robot_adapter_mico, vosa_experiment, vosa_launch

# 5. Build incrementally — interfaces first
cd ~/vosa_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vosa_interfaces
source install/setup.bash

# 6. Build perception + intent
colcon build --packages-select vosa_perception vosa_intent
source install/setup.bash

# 7. Build arbitration + adapter
colcon build --packages-select vosa_arbitration robot_adapter_mico
source install/setup.bash

# 8. Build experiment + launch
colcon build --packages-select vosa_experiment vosa_launch
source install/setup.bash

# 9. Full build verification
colcon build
```

---

## 7. Implementation Stages

### Stage 1 — Workspace Setup ✅

**Objective**: Create `vosa_ws`, clone VOSA reference, create package skeletons.  
**Expected outputs**: Workspace builds with empty packages.  
**Test**: `colcon build` succeeds with 0 errors.

### Stage 2 — Robot Adapter Validation

**Objective**: Implement `robot_adapter_mico` and verify it can relay twist commands to the Mico.  
**Expected outputs**: Publishing to `/vosa/cmd_vel` moves the robot arm.  
**Test**: `ros2 topic pub /vosa/cmd_vel geometry_msgs/Twist` → robot moves, verify via `/joint_states`.

### Stage 3 — Camera Integration

**Objective**: Verify RealSense topics are accessible from `vosa_ws` nodes.  
**Expected outputs**: VOSA nodes can subscribe to `/camera/camera/color/image_raw`, `/object_centroids`.  
**Test**: Run a simple subscriber node from `vosa_ws`, verify data arrives.

### Stage 4 — Perception Pipeline (Candidate Extraction)

**Objective**: Implement `vosa_perception/candidate_extractor_node.py` — convert rp_pro centroids to `ObjectCandidateArray`.  
**Expected outputs**: `/vosa/object_candidates` topic with proper `ObjectCandidate` messages.  
**Test**: Place objects in view, verify candidates appear with correct positions and labels.

### Stage 5 — Candidate Object Visualization

**Objective**: Add RViz markers for VOSA candidates, verify correct TF frame placement.  
**Expected outputs**: Color-coded markers in RViz showing candidate objects.  
**Test**: Visual comparison with rp_pro's existing object markers.

### Stage 6 — Intent Scoring

**Objective**: Implement `vosa_intent/intent_estimator_node.py` — per-object confidence scoring using VOSA formula.  
**Expected outputs**: `/vosa/intent_scores` topic with per-object confidence values.  
**Test**: Move joystick toward an object → that object's confidence increases. Verify with `ros2 topic echo`.

### Stage 7 — Arbitration Blending

**Objective**: Implement `vosa_arbitration/arbitration_node.py` — alpha computation + blended velocity output.  
**Expected outputs**: `/vosa/cmd_vel` topic with blended commands; `/vosa/alpha` showing control authority.  
**Test**: Joystick toward object → alpha increases → blended velocity steers more toward object.

### Stage 8 — Task State Machine

**Objective**: Implement sense → grasp → place state machine in `task_state_machine.py`.  
**Expected outputs**: Automatic state transitions: approach object → close gripper → approach place → open gripper.  
**Test**: Complete a full pick-and-place cycle with state transitions logged.

### Stage 9 — Grasp Integration

**Objective**: Connect gripper commands to Mico via `robot_adapter_mico`.  
**Expected outputs**: Gripper opens/closes in response to VOSA state machine commands.  
**Test**: Full pick-and-place with real objects.

### Stage 10 — Experiment Logging

**Objective**: Implement `vosa_experiment/experiment_logger_node.py` — record task duration, input magnitude, alpha history.  
**Expected outputs**: CSV files + JSON metadata per trial per user.  
**Test**: Complete a trial → verify log files contain correct metric data.

---

## 8. Safe Migration Strategy from `rp_pro`

### Inspection Steps

```bash
# 1. List all rp_pro source packages
ls ~/rp_pro/src/

# 2. Check what topics they publish
cd ~/rp_pro
source install/setup.bash
ros2 topic list

# 3. Verify frame names
ros2 run tf2_tools view_frames

# 4. Check message types
ros2 topic info /object_centroids --verbose
ros2 topic info /joy --verbose
```

### Migration Rules

1. **Never copy source packages** — only reference their published topics
2. **Extract magic numbers to YAML** — frame names, axis indices, speed limits
3. **Remove hard-coded paths** — use `ament_index` and `package://` URIs
4. **Document every topic dependency** — in package README and launch files
5. **Test each workspace independently** — rp_pro should still build and run without vosa_ws

### Safe Sourcing Order

```bash
# Always source in this order:
source /opt/ros/jazzy/setup.bash
source ~/rp_pro/install/setup.bash      # Infrastructure
source ~/vosa_ws/install/setup.bash     # VOSA (extends, never shadows)
```

### Verify No Conflicts

```bash
# Check no package name collisions
colcon list --base-paths ~/rp_pro/src ~/vosa_ws/src | sort | uniq -d
# Should output nothing
```

---

## 9. System Validation Checklist

| # | Check | Command | Expected Result |
|---|-------|---------|----------------|
| 1 | Workspace builds | `cd ~/vosa_ws && colcon build` | 0 errors |
| 2 | Robot connection | `ros2 topic echo /joint_states --once` | Joint positions appear |
| 3 | RealSense topics | `ros2 topic hz /camera/camera/color/image_raw` | ~15 Hz |
| 4 | TF tree valid | `ros2 run tf2_tools view_frames` | Chain: world → root → ... → camera_color_optical_frame |
| 5 | Joystick data | `ros2 topic echo /joy --once` | Axes array with values |
| 6 | Perception pipeline | `ros2 topic echo /object_centroids --once` | PoseArray with poses |
| 7 | VOSA candidates | `ros2 topic echo /vosa/object_candidates --once` | ObjectCandidateArray |
| 8 | Intent scoring | `ros2 topic echo /vosa/intent_scores --once` | IntentScoreArray with scores |
| 9 | Arbitration output | `ros2 topic echo /vosa/alpha --once` | Float32 value 0.0–0.8 |
| 10 | Blended commands | `ros2 topic echo /vosa/cmd_vel --once` | Twist with blended values |
| 11 | Robot moves safely | Move joystick → arm responds | Smooth motion, no jerks |
| 12 | Gripper works | Trigger gripper → fingers move | Open/close correctly |
| 13 | State machine | Full pick-and-place cycle | All states transition correctly |
| 14 | Experiment log | Check `~/vosa_experiments/` | CSV + JSON files present |

---

## 10. Final Directory Tree

```
vosa_ws/
├── VOSA_INTEGRATION_PLAN.md
├── README.md
├── src/
│   ├── vosa_reference/                          # [COLCON_IGNORE] Official repo
│   │   ├── COLCON_IGNORE
│   │   ├── hri-kinova-research/
│   │   │   ├── src/shared_control/real/
│   │   │   │   ├── pick_and_place_vision.py     # ★ Key reference for algorithms
│   │   │   │   ├── clustering.py
│   │   │   │   ├── BackgroundFilter.py
│   │   │   │   ├── BoxedFilter.py
│   │   │   │   ├── KinovaRobot.py
│   │   │   │   ├── user_study.py
│   │   │   │   └── ...
│   │   │   ├── launch/
│   │   │   └── config/
│   │   └── README.md
│   │
│   ├── vosa_interfaces/
│   │   ├── msg/
│   │   │   ├── ObjectCandidate.msg
│   │   │   ├── ObjectCandidateArray.msg
│   │   │   ├── IntentScore.msg
│   │   │   ├── IntentScoreArray.msg
│   │   │   ├── ArbitrationState.msg
│   │   │   └── ExperimentEvent.msg
│   │   ├── srv/
│   │   │   └── ResetExperiment.srv
│   │   ├── action/
│   │   │   └── GraspObject.action
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   ├── vosa_perception/
│   │   ├── vosa_perception/
│   │   │   ├── __init__.py
│   │   │   ├── candidate_extractor_node.py
│   │   │   └── clustering_utils.py
│   │   ├── test/
│   │   │   └── test_candidate_extractor.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── vosa_intent/
│   │   ├── vosa_intent/
│   │   │   ├── __init__.py
│   │   │   ├── intent_estimator_node.py
│   │   │   └── scoring.py
│   │   ├── test/
│   │   │   └── test_scoring.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── vosa_arbitration/
│   │   ├── vosa_arbitration/
│   │   │   ├── __init__.py
│   │   │   ├── arbitration_node.py
│   │   │   ├── blending.py
│   │   │   └── task_state_machine.py
│   │   ├── test/
│   │   │   └── test_blending.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── robot_adapter_mico/
│   │   ├── robot_adapter_mico/
│   │   │   ├── __init__.py
│   │   │   ├── mico_command_node.py
│   │   │   └── gripper_controller.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── vosa_experiment/
│   │   ├── vosa_experiment/
│   │   │   ├── __init__.py
│   │   │   ├── experiment_logger_node.py
│   │   │   └── trial_manager.py
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   └── vosa_launch/
│       ├── launch/
│       │   ├── vosa_full.launch.py
│       │   ├── vosa_perception.launch.py
│       │   ├── vosa_autonomy.launch.py
│       │   └── vosa_experiment.launch.py
│       ├── config/
│       │   ├── vosa_params.yaml
│       │   ├── mico_adapter.yaml
│       │   └── joystick_xbox.yaml
│       ├── rviz/
│       │   └── vosa.rviz
│       ├── CMakeLists.txt
│       └── package.xml
└── (build/ install/ log/ created by colcon)
```

---

## 11. Engineering Warnings

### Critical Mistakes to Avoid

1. **❌ Copying the entire `rp_pro` workspace** — Leads to stale duplicates, broken paths, double builds. VOSA should only subscribe to rp_pro's topics.

2. **❌ Mixing bridge logic with VOSA logic** — The Jazzy→Foxy→Noetic bridge is infrastructure. VOSA nodes must never directly reference Docker containers, WebSocket ports, or bridge scripts.

3. **❌ Frame mismatch between camera and robot** — VOSA reference uses `base_link`, your Mico uses `root`. All TF lookups must use the configurable `base_frame` parameter. Hardcoding `base_link` anywhere will silently produce wrong 3D positions.

4. **❌ Wrong joystick axis mapping** — VOSA reference uses Xbox axes `[1, 0, 4]` for `[X, Y, Z]`. Your RadioMaster uses axes `[0, 1, 2]` for `[Vx, Vy, Z_setpoint]`. The VOSA intent scoring requires the **raw joystick direction**, not the scaled velocity — subscribe to `/joy` directly, not `/cmd_vel`.

5. **❌ Incorrect RealSense frame transforms** — The camera optical frame (`camera_color_optical_frame`) has Z-forward, X-right, Y-down. The robot base frame (`root`) has X-forward, Y-left, Z-up. Always use TF2 for transforms — never manually rotate.

6. **❌ Hidden dependency on rp_pro launch files** — VOSA launch files must document that rp_pro infrastructure must be running. Add startup checks that verify required topics exist before proceeding.

7. **❌ Broken topic remapping** — When using both rp_pro's `servo_gain_adapter` and VOSA's arbitration simultaneously, topic collisions on `/cmd_vel` will occur. Use namespaced topics (`/vosa/cmd_vel`) to avoid conflicts.

8. **❌ Unstable arbitration parameters** — The VOSA paper uses `w1=0.3, w2=0.7`, but these were tuned for Gen3 kinematics and workspace. The Mico has different reach, speed, and workspace bounds. Start with low alpha_max (0.4) and increase gradually during testing.

9. **❌ Not using EMA smoothing** — Raw confidence values oscillate rapidly. Always apply exponential moving average (τ ≈ 0.3) to alpha before sending to the robot.

10. **❌ Forgetting the DDS shared memory fix** — All nodes must use `FASTRTPS_DEFAULT_PROFILES_FILE` pointing to `fastrtps_no_shm.xml` or they won't communicate with rp_pro nodes.

---

## 12. Final Deliverables

### Minimal Package List for `vosa_ws`

1. `vosa_interfaces` — Custom message types
2. `vosa_perception` — Object candidate extraction
3. `vosa_intent` — Intent scoring
4. `vosa_arbitration` — Blending + state machine
5. `robot_adapter_mico` — Robot command translation
6. `vosa_experiment` — Logging
7. `vosa_launch` — Launch files + configs

### Migration Checklist from `rp_pro`

- [x] Copy `fastrtps_no_shm.xml` to vosa_launch config
- [x] Extract frame names → `vosa_params.yaml`
- [x] Extract joystick mapping → `joystick_xbox.yaml`
- [x] Extract speed limits → `mico_adapter.yaml`
- [ ] Document topic dependencies in each package README
- [ ] Create unified sourcing script

### First 10 Commands to Run

```bash
# 1. Build the workspace
cd ~/vosa_ws && colcon build

# 2. Source both workspaces
source /opt/ros/jazzy/setup.bash
source ~/rp_pro/install/setup.bash
source ~/vosa_ws/install/setup.bash

# 3. Verify no package conflicts
ros2 pkg list | grep vosa

# 4. Start rp_pro infrastructure (in separate terminals)
# Terminal 1: docker-compose -f ~/rp_pro/mico_bridge/docker-compose.yml up -d
# Terminal 2: ~/rp_pro/mico_bridge/start_gateway.sh
# Terminal 3: ~/rp_pro/launch_robot_tf.sh
# Terminal 4: ~/rp_pro/launch_realsense_clean.sh

# 5. Start perception pipeline
ros2 launch perception_launch full_pipeline.launch.py

# 6. Start joystick
ros2 run joy joy_node

# 7. Verify topics are available
ros2 topic list | grep -E "object_centroids|joy|joint_states"

# 8. Launch VOSA perception
ros2 launch vosa_launch vosa_perception.launch.py

# 9. Verify VOSA candidates
ros2 topic echo /vosa/object_candidates

# 10. Launch full VOSA autonomy
ros2 launch vosa_launch vosa_full.launch.py
```

### First Tests to Perform

1. **Topic connectivity**: Verify VOSA nodes receive data from rp_pro topics
2. **TF tree**: Verify EE position is correct in `root` frame
3. **Candidate extraction**: Place objects, verify they appear as candidates
4. **Intent direction**: Move joystick, verify cosine similarity changes
5. **Safety**: Verify zero twist when no joystick input

### Recommended Next Module to Implement

**Start with `robot_adapter_mico`** — it's the lowest-risk, highest-value module. Once you can safely send velocity commands from VOSA to the Mico, all other modules can be tested end-to-end.
