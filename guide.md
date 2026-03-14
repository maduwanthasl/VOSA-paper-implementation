# VOSA Operations Guide

> Complete step-by-step guide for running the VOSA shared autonomy system with the Kinova Mico m1n6s200.

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Prerequisites](#2-prerequisites)
3. [First-Time Setup](#3-first-time-setup)
4. [Daily Startup Procedure](#4-daily-startup-procedure)
5. [Testing Step by Step](#5-testing-step-by-step)
6. [Launch File Reference](#6-launch-file-reference)
7. [Topic Reference](#7-topic-reference)
8. [Configuration Tuning](#8-configuration-tuning)
9. [Running User Study Experiments](#9-running-user-study-experiments)
10. [Troubleshooting](#10-troubleshooting)
11. [Shutdown Procedure](#11-shutdown-procedure)

---

## 1. System Overview

The system uses **two workspaces** that run together:

| Workspace | Role | What it does |
|-----------|------|-------------|
| `~/rp_pro` | Robot infrastructure | Mico driver (Docker), camera, joystick, perception (YOLO + 3D), TF tree |
| `~/vosa_ws` | Shared autonomy | Intent scoring, blended control, state machine, experiment logging |

**Data flow:**

```
Joystick → /joy
RealSense → YOLO → bbox_depth_to_3d → /object_centroids
                                                ↓
                        vosa_candidate_extractor → /vosa/object_candidates
                                                ↓
       /joy → vosa_intent_estimator → /vosa/intent_scores
                                                ↓
              vosa_arbitration → /vosa/cmd_vel (blended command)
                                                ↓
              mico_command_node → /mico/cmd_twist
                                                ↓
              jazzy_gateway → foxy_bridge → noetic_kinova → MICO ARM
```

**You need 7 terminals total** for a full run (or use tmux/screen).

---

## 2. Prerequisites

### Hardware
- Kinova Mico m1n6s200 connected via **USB** (not Ethernet)
- Intel RealSense D435 mounted on end-effector
- Xbox controller (or RadioMaster Pocket) connected via USB

### Software
- Ubuntu 24.04 with ROS 2 Jazzy
- Docker + Docker Compose
- Both workspaces built (`rp_pro` and `vosa_ws`)

### Verify software is ready

```bash
# Check ROS 2
ros2 --version

# Check Docker
docker --version
docker-compose --version

# Check both workspaces are built
ls ~/rp_pro/install/setup.bash
ls ~/vosa_ws/install/setup.bash

# Check Mico USB connection
lsusb | grep Kinova
# Should show: Bus XXX Device XXX: ID 22cd:0000 Kinova
```

---

## 3. First-Time Setup

### 3.1 Build rp_pro (if not already built)

```bash
cd ~/rp_pro
source /opt/ros/jazzy/setup.bash
colcon build
```

### 3.2 Build Docker containers (one-time)

```bash
cd ~/rp_pro/mico_bridge
docker-compose build
```

This builds two containers:
- `noetic_kinova` — ROS Noetic + Kinova driver + twist adapter
- `foxy_bridge` — ROS Foxy + ros1_bridge + rosbridge_websocket

### 3.3 Build vosa_ws

Build in order—interfaces first, then the rest:

```bash
cd ~/vosa_ws
source /opt/ros/jazzy/setup.bash

# Step 1: Build interfaces (generates message types)
colcon build --packages-select vosa_interfaces
source install/setup.bash

# Step 2: Build everything else
colcon build
source install/setup.bash
```

### 3.4 Verify build

```bash
# Should list all 7 VOSA packages
ros2 pkg list | grep -E "vosa_|robot_adapter"
```

Expected output:
```
robot_adapter_mico
vosa_arbitration
vosa_experiment
vosa_intent
vosa_interfaces
vosa_launch
vosa_perception
```

---

## 4. Daily Startup Procedure

**Open 7 terminals.** In every terminal, run the environment setup first:

### Environment setup (run in EVERY terminal)

```bash
source /opt/ros/jazzy/setup.bash
source ~/rp_pro/install/setup.bash
source ~/vosa_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/shevi/rp_pro/fastrtps_no_shm.xml
```

> **Tip:** Add this to a script to save time:
> ```bash
> # Save as ~/source_vosa.sh
> source /opt/ros/jazzy/setup.bash
> source ~/rp_pro/install/setup.bash
> source ~/vosa_ws/install/setup.bash
> export FASTRTPS_DEFAULT_PROFILES_FILE=/home/shevi/rp_pro/fastrtps_no_shm.xml
> echo "VOSA environment ready"
> ```
> Then use: `source ~/source_vosa.sh`

---

### Terminal 1 — Start Docker containers (Mico driver + bridge)

```bash
cd ~/rp_pro/mico_bridge
docker-compose up -d
```

Wait ~10 seconds for containers to stabilize, then verify:

```bash
docker ps
```

Expected output (both containers running):
```
CONTAINER ID   IMAGE              STATUS         NAMES
xxxxxxxxxxxx   ..._foxy_bridge    Up X seconds   foxy_bridge
xxxxxxxxxxxx   ..._noetic_kinova  Up X seconds   noetic_kinova
```

Check the Kinova driver connected:

```bash
docker logs noetic_kinova 2>&1 | tail -5
```

You should see something about the driver starting successfully.

---

### Terminal 2 — Start Jazzy Gateway (WebSocket bridge)

```bash
cd ~/rp_pro/mico_bridge
bash start_gateway.sh
```

This script:
1. Checks Docker containers are running (starts them if not)
2. Verifies ROS 1 relay for `/joint_states`
3. Starts `jazzy_gateway_node.py` which bridges:
   - **Jazzy → Foxy:** `/mico/cmd_twist` (sends velocity commands to robot)
   - **Foxy → Jazzy:** `/joint_states` (receives joint positions from robot)

**Keep this terminal open** — the gateway must stay running.

Verify it works (in another terminal):

```bash
ros2 topic echo /joint_states --once
```

You should see joint names like `m1n6s200_joint_1`, `m1n6s200_joint_2`, etc.

---

### Terminal 3 — Start Robot TF tree

```bash
cd ~/rp_pro
bash launch_robot_tf.sh
```

This starts `robot_state_publisher` with the Mico URDF. It publishes the TF tree:
```
world → root → m1n6s200_link_1 → ... → m1n6s200_end_effector → camera_link → camera_color_optical_frame
```

Verify TF is working (in another terminal):

```bash
# Check end-effector position
ros2 run tf2_ros tf2_echo root m1n6s200_end_effector
```

You should see translation and rotation values updating.

---

### Terminal 4 — Start RealSense camera

```bash
cd ~/rp_pro
bash launch_realsense_clean.sh
```

This launches:
- RealSense D435 at 640x480 depth (30fps) + color (15fps)
- PointCloud generator (subsampled, published at ~5Hz)

Verify camera is running:

```bash
# Check image topic
ros2 topic hz /camera/camera/color/image_raw
# Should show ~15 Hz

# Check depth topic
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
# Should show ~30 Hz
```

---

### Terminal 5 — Start Perception Pipeline (YOLO + 3D)

```bash
ros2 launch perception_launch full_pipeline.launch.py
```

This launches 4 nodes:
| Node | What it does |
|------|-------------|
| `yolo11_detector` | Runs YOLO11 on camera images → `/detections_2d` |
| `bbox_depth_to_3d` | Converts 2D bboxes + depth → 3D centroids → `/object_centroids` |
| `moveit_scene_updater` | Updates MoveIt collision scene |
| `scene_graph_builder` | Builds spatial relationship graph |

Verify objects are detected (place objects in camera view):

```bash
# Check detected objects
ros2 topic echo /object_centroids --once

# Check object labels
ros2 topic echo /object_list --once
```

---

### Terminal 6 — Start Joystick

```bash
ros2 run joy joy_node
```

Verify joystick is sending data:

```bash
ros2 topic echo /joy --once
```

Move sticks — you should see axis values change.

---

### Terminal 7 — Start VOSA (the shared autonomy system)

```bash
ros2 launch vosa_launch vosa_full.launch.py
```

This launches all VOSA nodes:
| Node | What it does |
|------|-------------|
| `candidate_extractor` | Converts `/object_centroids` → `/vosa/object_candidates` |
| `intent_estimator` | Scores each object based on joystick direction + distance |
| `arbitration` | Blends human input with robot's autonomous direction |
| `task_state_machine` | Manages pick-and-place state transitions |
| `mico_command` | Safety-clamps velocity and sends to bridge |
| `gripper_controller` | Passes gripper commands to bridge |

---

### Quick verification after full startup

Run these checks to make sure everything is connected:

```bash
# 1. Check all VOSA topics are active
ros2 topic list | grep vosa

# Expected:
# /vosa/object_candidates
# /vosa/intent_scores
# /vosa/alpha
# /vosa/cmd_vel
# /vosa/gripper_cmd
# /vosa/arbitration_state

# 2. Check candidates are being published
ros2 topic hz /vosa/object_candidates

# 3. Check intent scores
ros2 topic echo /vosa/intent_scores --once

# 4. Move joystick and check alpha changes
ros2 topic echo /vosa/alpha
```

---

## 5. Testing Step by Step

### Test 1 — Robot connection (no VOSA)

Start only Terminals 1-3 (Docker + Gateway + TF). Then:

```bash
# Send a small twist to move the robot
ros2 topic pub /mico/cmd_twist geometry_msgs/msg/Twist \
  "{linear: {x: 0.02, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
  --rate 10 --times 20
```

The robot should move slightly in X. Press Ctrl+C to stop.

**SAFETY:** Start with very small values (0.02 m/s). The robot moves in the `root` frame.

### Test 2 — Camera + perception

Start Terminals 1-5. Then:

```bash
# Place objects (cups, bottles, etc.) in front of the camera
ros2 topic echo /object_centroids
```

You should see PoseArray with 3D positions of detected objects.

### Test 3 — VOSA perception only

```bash
ros2 launch vosa_launch vosa_perception.launch.py
```

Check candidates:
```bash
ros2 topic echo /vosa/object_candidates
```

Each candidate should have `object_id`, `class_name`, `position`.

### Test 4 — Intent scoring

Start the full VOSA system. Then:

```bash
# Watch intent scores
ros2 topic echo /vosa/intent_scores
```

Move the joystick **toward** an object — that object's `smoothed_confidence` should increase.

### Test 5 — Blended control

```bash
# Watch the alpha value
ros2 topic echo /vosa/alpha

# Watch the blended velocity command
ros2 topic echo /vosa/cmd_vel
```

When you push the joystick toward an object:
- `alpha` increases (robot takes more control)
- `/vosa/cmd_vel` steers more toward the object

### Test 6 — Full pick and place

1. Place 2-3 objects on the table
2. Push joystick toward one object
3. Watch intent score increase for that object
4. Robot should assist by steering toward it
5. When close enough, trigger gripper close (A button on Xbox)
6. Pick up object, move to place location
7. Release gripper

---

## 6. Launch File Reference

| Launch File | What it starts | When to use |
|-------------|---------------|-------------|
| `vosa_perception.launch.py` | Candidate extractor only | Testing perception in isolation |
| `vosa_autonomy.launch.py` | Perception + Intent + Arbitration (no robot adapter) | Testing algorithms without moving the robot |
| `vosa_full.launch.py` | Everything (perception + intent + arbitration + robot adapter) | Normal operation |
| `vosa_experiment.launch.py` | Everything + experiment logger + trial manager | User studies |

### Launch with experiment logging

```bash
ros2 launch vosa_launch vosa_experiment.launch.py \
  participant:=P01 \
  condition:=vosa
```

Conditions: `no_sa` (teleoperation only), `sa` (standard shared autonomy), `vosa` (full VOSA)

---

## 7. Topic Reference

### Topics from rp_pro (inputs to VOSA)

| Topic | Type | Source | Rate |
|-------|------|--------|------|
| `/joy` | `sensor_msgs/Joy` | `joy_node` | ~100 Hz |
| `/joint_states` | `sensor_msgs/JointState` | Gateway (from Noetic) | ~100 Hz |
| `/object_centroids` | `geometry_msgs/PoseArray` | `bbox_depth_to_3d` | ~10 Hz |
| `/object_list` | `std_msgs/String` | `bbox_depth_to_3d` | ~10 Hz |
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` | RealSense | ~15 Hz |
| `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | RealSense | ~30 Hz |

### Topics from VOSA (internal + outputs)

| Topic | Type | Source | Description |
|-------|------|--------|-------------|
| `/vosa/object_candidates` | `ObjectCandidateArray` | `candidate_extractor` | Detected objects with 3D positions |
| `/vosa/intent_scores` | `IntentScoreArray` | `intent_estimator` | Per-object confidence scores |
| `/vosa/alpha` | `std_msgs/Float32` | `arbitration` | Current autonomy blend level (0.0–0.8) |
| `/vosa/cmd_vel` | `geometry_msgs/Twist` | `arbitration` | Blended velocity command |
| `/vosa/arbitration_state` | `ArbitrationState` | `arbitration` | Full arbitration state |
| `/vosa/gripper_cmd` | `std_msgs/Float64` | `task_state_machine` | Gripper open/close |
| `/mico/cmd_twist` | `geometry_msgs/Twist` | `mico_command` | Final command to robot |
| `/mico/gripper_cmd` | `std_msgs/Float64` | `gripper_controller` | Final gripper command |

---

## 8. Configuration Tuning

### Key parameters (in `vosa_params.yaml`)

| Parameter | Default | What it controls |
|-----------|---------|-----------------|
| `w1` | 0.3 | Weight for directional agreement (joystick vs. robot direction) |
| `w2` | 0.7 | Weight for distance proximity (closer objects score higher) |
| `alpha_min` | 0.0 | Minimum autonomy (robot does nothing) |
| `alpha_max` | 0.8 | Maximum autonomy (robot contributes 80%) |
| `confidence_low` | 0.4 | Below this → alpha = 0 (no assistance) |
| `confidence_high` | 0.7 | Above this → alpha = alpha_max |
| `ema_alpha` | 0.3 | Smoothing factor (lower = smoother, slower response) |
| `linear_scale` | 0.10 | m/s per unit joystick input |
| `max_linear_vel` | 0.30 | Safety: max velocity in m/s |
| `approach_speed` | 0.08 | m/s toward inferred goal |
| `deadzone` | 0.08 | Joystick deadzone threshold |

### How to tune for first time

1. **Start conservative:** Set `alpha_max: 0.4` (robot only contributes 40%)
2. **Test with objects:** Place 2-3 objects, push joystick toward one
3. **Watch alpha:** `ros2 topic echo /vosa/alpha` — it should rise when pointing at an object
4. **Gradually increase** `alpha_max` to 0.6, then 0.8 if it feels safe
5. **Adjust weights:** If distance matters more than direction, increase `w2`

### Editing parameters

```bash
# Edit the config file
nano ~/vosa_ws/src/vosa_launch/config/vosa_params.yaml

# Rebuild to install updated config
cd ~/vosa_ws && colcon build --packages-select vosa_launch
source install/setup.bash

# Relaunch
ros2 launch vosa_launch vosa_full.launch.py
```

### Xbox controller button mapping

| Button | Action |
|--------|--------|
| Left stick | XY motion (horizontal plane) |
| Right stick X (axis 3) | Z motion (up/down) |
| Right stick Y (axis 4) | Rotation |
| RB (button 5) | Deadman switch (hold to enable motion) |
| A (button 0) | Toggle gripper open/close |
| Start (button 7) | Reset experiment trial |
| Back (button 6) | Cycle condition (no_sa → sa → vosa) |

---

## 9. Running User Study Experiments

### Setup

```bash
# Create experiment data directory
mkdir -p ~/vosa_experiment_data
```

### Start experiment session

```bash
# Terminal 1-6: Start all infrastructure (Docker, Gateway, TF, Camera, Perception, Joystick)
# (Follow steps in Section 4)

# Terminal 7: Launch with experiment logging
ros2 launch vosa_launch vosa_experiment.launch.py \
  participant:=P01 \
  condition:=vosa
```

### Reset a trial

```bash
# Via service call
ros2 service call /reset_experiment vosa_interfaces/srv/ResetExperiment \
  "{task_name: 'pick_and_place', treatment: 'vosa', participant_id: 'P01', user_id: 'P01'}"
```

Or press **Start button** on the Xbox controller.

### Experiment conditions

| Condition | Description | Alpha behavior |
|-----------|-------------|----------------|
| `no_sa` | Pure teleoperation | alpha = 0 always (no robot assistance) |
| `sa` | Standard shared autonomy (no intent) | Fixed alpha |
| `vosa` | Full VOSA (intent-based) | Alpha varies based on inferred intent |

### Recorded data

Data is saved to `~/vosa_experiment_data/<participant_id>/`:
- `results.csv` — Per-timestep: time, joint positions, alpha, intent scores, input magnitude
- `metadata.json` — Trial info: condition, task, start/end time, total duration

---

## 10. Troubleshooting

### Problem: Docker containers won't start

```bash
# Check Docker status
sudo systemctl status docker

# Check USB for Kinova
lsusb | grep Kinova

# If USB not detected, unplug and replug the Kinova USB cable
# Then restart containers:
cd ~/rp_pro/mico_bridge
docker-compose down
docker-compose up -d
```

### Problem: No `/joint_states` topic

```bash
# Check if gateway is running
ros2 topic list | grep joint_states

# Restart gateway
cd ~/rp_pro/mico_bridge
bash start_gateway.sh

# Check if ROS1 relay is running inside noetic container
docker exec noetic_kinova bash -c "source /opt/ros/noetic/setup.bash && rostopic list | grep joint"
```

### Problem: Camera image not arriving

```bash
# Check camera topics
ros2 topic list | grep camera

# If no topics, restart camera
# First kill old process
pkill -f rs_launch.py
pkill -f pointcloud_generator

# Relaunch
cd ~/rp_pro
bash launch_realsense_clean.sh

# Check log for errors
tail -20 /tmp/realsense_camera.log
```

### Problem: `/object_centroids` is empty

```bash
# Check YOLO detections
ros2 topic echo /detections_2d --once

# If no detections: objects may not be in view, or lighting is poor
# Check camera image in RViz:
rviz2
# Add Image display → topic: /camera/camera/color/image_raw

# Check if TF tree is complete (needed for 3D projection)
ros2 run tf2_ros tf2_echo root camera_color_optical_frame
```

### Problem: VOSA topics exist but no data

```bash
# Check DDS configuration — all terminals MUST have:
echo $FASTRTPS_DEFAULT_PROFILES_FILE
# Should print: /home/shevi/rp_pro/fastrtps_no_shm.xml

# If not set:
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/shevi/rp_pro/fastrtps_no_shm.xml

# Clean stale DDS shared memory
rm -f /dev/shm/fastrtps_*
```

### Problem: Robot doesn't move

```bash
# Check if mico_command is receiving data
ros2 topic hz /vosa/cmd_vel

# Check if output is being sent
ros2 topic hz /mico/cmd_twist

# Try direct test bypass (no VOSA):
ros2 topic pub /mico/cmd_twist geometry_msgs/msg/Twist \
  "{linear: {x: 0.02, y: 0.0, z: 0.0}}" --rate 10 --times 10

# Check watchdog: if no command for 200ms, mico_command sends zero twist
# Check require_enable param — if true, you must hold RB button
```

### Problem: Build errors after editing

```bash
# Clean build for a specific package
cd ~/vosa_ws
colcon build --packages-select <package_name> --cmake-clean-first

# Full clean rebuild (nuclear option)
cd ~/vosa_ws
rm -rf build/ install/ log/
colcon build
source install/setup.bash
```

### Problem: QoS mismatch warnings

The camera publishes with `SENSOR_DATA` QoS (BEST_EFFORT reliability). If VOSA nodes try to subscribe with `RELIABLE` QoS, they won't receive data. Check node code uses compatible QoS profiles.

---

## 11. Shutdown Procedure

Shut down in **reverse order**:

```bash
# 1. Stop VOSA (Ctrl+C in Terminal 7)

# 2. Stop joystick (Ctrl+C in Terminal 6)

# 3. Stop perception pipeline (Ctrl+C in Terminal 5)

# 4. Stop camera
pkill -f rs_launch.py
pkill -f pointcloud_generator.py

# 5. Stop TF (Ctrl+C in Terminal 3)

# 6. Stop gateway (Ctrl+C in Terminal 2)

# 7. Stop Docker containers
cd ~/rp_pro/mico_bridge
docker-compose down
```

### Quick shutdown (emergency)

```bash
# Stop all ROS 2 nodes
pkill -f ros2
pkill -f python3

# Stop Docker
cd ~/rp_pro/mico_bridge && docker-compose down
```

---

## Quick Reference Card

```
┌─────────────────────────────────────────────────────────────┐
│                    VOSA QUICK START                          │
├─────────────────────────────────────────────────────────────┤
│                                                             │
│  EVERY TERMINAL:                                            │
│    source /opt/ros/jazzy/setup.bash                         │
│    source ~/rp_pro/install/setup.bash                       │
│    source ~/vosa_ws/install/setup.bash                      │
│    export FASTRTPS_DEFAULT_PROFILES_FILE=\                  │
│      /home/shevi/rp_pro/fastrtps_no_shm.xml                │
│                                                             │
│  T1: cd ~/rp_pro/mico_bridge && docker-compose up -d       │
│  T2: cd ~/rp_pro/mico_bridge && bash start_gateway.sh      │
│  T3: cd ~/rp_pro && bash launch_robot_tf.sh                │
│  T4: cd ~/rp_pro && bash launch_realsense_clean.sh         │
│  T5: ros2 launch perception_launch full_pipeline.launch.py  │
│  T6: ros2 run joy joy_node                                  │
│  T7: ros2 launch vosa_launch vosa_full.launch.py            │
│                                                             │
│  VERIFY:                                                    │
│    ros2 topic echo /joint_states --once                     │
│    ros2 topic echo /vosa/intent_scores --once               │
│    ros2 topic echo /vosa/alpha                              │
│                                                             │
│  EXPERIMENT:                                                │
│    ros2 launch vosa_launch vosa_experiment.launch.py \      │
│      participant:=P01 condition:=vosa                       │
│                                                             │
│  EMERGENCY STOP:                                            │
│    Release joystick (watchdog sends zero twist in 200ms)    │
│    Or: Ctrl+C in Terminal 7                                 │
│                                                             │
└─────────────────────────────────────────────────────────────┘
```
