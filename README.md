# Robotics Lab 2026 — Classwork 2

## Armando: ArUco Markers and KDL Inverse Kinematics

This project integrates simulated visual perception with inverse kinematics in ROS 2. A camera in Gazebo detects an ArUco marker; an adapter converts the detection into a target pose; and the provided KDL IK solver commands Armando towards a reachable target.

**Environment:** ROS 2 Humble · Gazebo Harmonic · Docker · C++ · `aruco_ros`

## 1. Pipeline

```text
Gazebo camera
  ├── /camera/image_raw
  └── /camera/camera_info
          │
          ▼
aruco_ros / marker_publisher
  /aruco_marker_publisher/markers  (aruco_msgs/msg/MarkerArray)
          │
          ▼
aruco_adapter_node  [target_id, marker_offset]
  /target_pose                    (geometry_msgs/msg/PoseStamped)
          │
          ▼
armando_ik_kdl_node
  KDL IK → joint_trajectory_controller → Armando
```

The simulator is started **separately** from the perception–IK pipeline, as specified in the assignment.

## 2. ArUco marker configuration

| Setting | Value |
| --- | --- |
| Dictionary | `DICT_ARUCO_ORIGINAL` (Original ArUco) |
| Marker ID | `28` |
| Black marker side | `100 mm` (`0.10 m`) |
| Detector `marker_size` | `0.10` m |
| Pose reference frame | `base_link` |
| Camera optical frame | `camera_optical_frame` |

The marker is packaged as a Gazebo model (`armando_description/models/aruco_marker_28/`) with an SDF plane and PNG texture, and included in `armando_workbench.sdf`. Its pose was chosen so it is visible to Armando's camera and not hidden beneath the robot.


## 3. Docker and environment changes

The Docker setup was adapted for this classwork:

- **`Dockerfile`:** the `ROS_DOMAIN_ID` setting was changed for the project environment.
- **`Dockerfile`:** `ros-humble-aruco-ros` was added to the ROS package installation list (together with its dependencies), so a new container has the marker detector available without manual installation:   ```ros-humble-aruco-ros \ ```
- **`docker_run_container.sh` (customized run script):** graphics-device permissions for `/dev/dri/*` are handled dynamically using `chmod`, video-group access is configured, and the script checks `DISPLAY` and enables X11 access through `xhost`. These changes allow the Gazebo GUI to access the display/GPU in the local Docker setup. Restrict graphics-device and X-server permissions to the minimum necessary for your environment.

The original run/connect workflow uses the scripts under `docker_scripts/`. If your checkout uses `docker_run_container.sh` instead of `a_docker_run_container.sh`, use the actual run script containing the graphics changes. **Commit that modified script**, not just this README.

## 4. Getting started from a clean machine

### Prerequisites

- Linux host with Docker Engine and Git.
- Working graphical session (X11/XWayland as configured by the Docker run script).
- Access to the Gazebo graphics devices where applicable.

### Clone and build

**On the host:**

```bash
git clone https://github.com/settembre-rl26/settembre_rl26_cw2.git
cd settembre_rl26_cw2/docker_scripts
./docker_build_image.sh
./docker_run_container.sh
```
The container run process also do ```colcon build```, so it is sufficient to just run ```source install/setup.bash```.
For additional host terminals, run `./docker_connect.sh` in `docker_scripts/`, then source `source install/setup.bash` in each attached shell.


Check the ArUco executable:
```bash
ros2 pkg executables aruco_ros
# Expect: aruco_ros marker_publisher
```


## 5. Task 1 — Verify the provided KDL IK solver

**Terminal 1 (container):**

```bash
ros2 launch armando_description armando_gazebo.launch.py
```

**Terminal 2 (same container):**

```bash
ros2 launch armando_controller armando_ik_kdl.launch.py
```

**Terminal 3 (same container):**

```bash
ros2 topic pub --once /target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_link}, \
    pose: {position: {x: 0.2, y: 0.0, z: 0.3}, orientation: {w: 1.0}}}"
```

The solver obtains `robot_description` from the Xacro model, constructs its KDL chain and uses TF to express incoming targets in `base_link`. Its reported chain is **`base_link` → `crawer_base`**. The solver constrains **position only**, not the target orientation. Test both reachable and unreachable targets and inspect the solver logs.

Stop the standalone solver before starting the integrated pipeline, so it is not launched twice.

## 6. Task 2 — Detect the marker

The marker texture is included as a model in the Gazebo world. After starting the simulation, inspect the camera stream:

```bash
ros2 run rqt_image_view rqt_image_view
# Select /camera/image_raw
```

The integrated pipeline below starts `aruco_ros` with:

- input remappings `/image` → `/camera/image_raw` and `/camera_info` → `/camera/camera_info`;
- `marker_size = 0.10`, `reference_frame = base_link`, `camera_frame = camera_optical_frame`;
- `image_is_rectified = true`, `use_sim_time = true`.

To inspect detections after starting the pipeline:

```bash
ros2 topic echo /aruco_marker_publisher/markers --once
ros2 run rqt_image_view rqt_image_view
# Select /aruco_marker_publisher/result
```

Confirm that a detected marker has **`id: 28`** and a valid pose. The detector's `MarkerArray` output is the adapter input.

## 7. Task 3 — Adapter and integrated launch

The `aruco_adapter_node` in `armando_controller`:

1. Subscribes to `/aruco_marker_publisher/markers`.
2. Selects the marker using the ROS parameter `target_id` (not a hard-coded filter).
3. Computes a target at a configurable distance `d = marker_offset` along the marker's outward local Z-axis.
4. Sets the target Z-axis to face the marker (a 180° local X rotation).
5. Publishes `geometry_msgs/msg/PoseStamped` on `/target_pose`, retaining a frame TF can transform to `base_link`.

The target translation is computed as:

\[
{}^{B}\mathbf{p}_{T} = {}^{B}\mathbf{p}_{M} + {}^{B}R_{M}\begin{bmatrix}0\\0\\d\end{bmatrix}.
\]

For orientation, \({}^{B}R_T = {}^{B}R_M R_x(\pi)\). The provided KDL solver uses only the position, but the target orientation is populated as required by the assignment.

**Terminal 1:** keep Gazebo running.

**Terminal 2:** launch perception, adapter and IK together:

```bash
ros2 launch armando_controller armando_aruco_pipeline.launch.py \
  target_id:=28 marker_offset:=0.10
```

Do **not** additionally start a standalone detector, adapter, or KDL solver when running the integrated pipeline.

### Validation commands

```bash
ros2 node list
ros2 topic echo /aruco_marker_publisher/markers --once
ros2 topic echo /target_pose --once
ros2 topic info /target_pose -v
```

Expected pipeline nodes: `/aruco_marker_publisher`, `/aruco_adapter_node`, and `/armando_ik_kdl_node`. `/target_pose` must have the adapter as publisher and KDL as subscriber.

## 8. Observed result

In the completed simulation, marker **28** was detected and the adapter published a target in `base_link` close to:

```yaml
position:
  x: 0.20093
  y: 0.15028
  z: 0.06102
```

The KDL node reported:

```text
KDL IK ready (target topic: /target_pose, base: base_link, end effector: crawer_base).
KDL solution at (0.201, 0.150, 0.061); sending trajectory.
```

Gazebo visually showed Armando moving towards the marker area. This verifies detection, target publication, IK solution, and trajectory submission; a quantitative end-effector tracking error was **not** measured.

## 9. Key project files

```text
src/
├── armando_description/
│   ├── models/aruco_marker_28/
│   │   ├── model.config
│   │   ├── model.sdf
│   │   └── materials/textures/aruco_28.png
│   └── worlds/armando_workbench.sdf
└── armando_controller/
    ├── src/aruco_adapter_node.cpp
    ├── launch/armando_aruco_pipeline.launch.py
    ├── launch/armando_ik_kdl.launch.py
    ├── CMakeLists.txt
    └── package.xml

docker_scripts/
├── docker_build_image.sh
├── docker_run_container.sh     # or customized a_docker_run_container.sh
└── docker_connect.sh
Dockerfile                       # use the path present in the repository
```

The tree highlights classwork-related files; the full Armando framework includes additional source files. Ensure that the committed repository contains the marker PNG, Gazebo model, updated Dockerfile and customized run script.


## Assignment

Robotics Lab 2026 — **Classwork 2: Armando: ArUco Markers and KDL IK** (Prof. Mario Selvaggio).
