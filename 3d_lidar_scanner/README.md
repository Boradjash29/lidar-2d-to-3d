# 3D LiDAR Scanner — ROS 2 Package

A ROS 2 package that transforms a standard **2D LiDAR** into a **full 3D point cloud scanner** by mounting the sensor on a servo-driven revolute joint and sweeping it through space. As the servo rotates, each incoming 2D scan slice is rotated in 3D and accumulated into a live `PointCloud2` message visualised in RViz2.

---

## Table of Contents

- [How It Works](#how-it-works)
- [System Architecture](#system-architecture)
- [Hardware Setup](#hardware-setup)
- [Package Structure](#package-structure)
- [File Reference](#file-reference)
- [Dependencies](#dependencies)
- [Building](#building)
- [Running](#running)
- [Topics](#topics)
- [Configuration & Tuning](#configuration--tuning)
- [URDF Model](#urdf-model)
- [Algorithm Details](#algorithm-details)
- [Troubleshooting](#troubleshooting)

---

## How It Works

A typical 2D LiDAR (e.g. RPLiDAR, SICK, Hokuyo) produces a flat fan of range measurements in a single plane. To build a 3D map, this package:

1. **Mounts** the 2D LiDAR at the top of a vertical rod connected to a servo motor.
2. **Sweeps** the servo through ±90° (−π/2 to +π/2 radians), tilting the laser fan up and down.
3. **Reads** the current servo angle from `/joint_states` on every laser scan.
4. **Rotates** each 2D scan slice in 3D using the servo angle as the rotation parameter (X-axis rotation).
5. **Accumulates** all rotated slices into a single growing `PointCloud2` (up to 100 000 points).
6. **Publishes** the assembled cloud in real time to `/assembled_cloud` for display in RViz2.

```
                     [2D LiDAR]
                          |
                    (tilt servo)
                          |
              ____________|____________
             |                         |
         left_pillar             right_pillar
             |_________________________|
                    laser_base_link
                          |
                      base_link
```

---

## System Architecture

```
┌──────────────────────────────────────────────────────────┐
│                     ROS 2 Node Graph                     │
│                                                          │
│  /scan ──────────────────────────────────┐               │
│  (sensor_msgs/LaserScan)                 │               │
│                                          ▼               │
│  /joint_states ──────────────► assemble_3d_cloud ──────► /assembled_cloud
│  (sensor_msgs/JointState)                                (sensor_msgs/PointCloud2)
│       ▲                                                          │
│       │                                                          ▼
│  joint_state_publisher_gui                                    rviz2
│  (moves the servo slider)                          (visualises robot + cloud)
│       │
│  robot_state_publisher
│  (publishes TF from URDF)
└──────────────────────────────────────────────────────────┘
```

### Nodes started by `display.launch.py`

| Node | Package | Purpose |
|------|---------|---------|
| `robot_state_publisher` | `robot_state_publisher` | Parses the URDF and broadcasts TF frames |
| `joint_state_publisher_gui` | `joint_state_publisher_gui` | Provides a GUI slider to manually control the servo angle |
| `assemble_3d_cloud` | `3d_lidar_scanner` | Core node — converts 2D scans → 3D cloud |
| `rviz2` | `rviz2` | Visualises the robot model and assembled point cloud |

> **Note:** Your 2D LiDAR driver node must be started **separately** before or after this launch file. It must publish on `/scan`.

---

## Hardware Setup

### Minimum Required Hardware

| Component | Notes |
|-----------|-------|
| 2D LiDAR (any model) | Must publish `sensor_msgs/LaserScan` on `/scan` |
| Servo motor | Must publish joint angle to `/joint_states` as `rod_joint` |
| Servo controller / MCU | e.g. Arduino, ESP32 with micro-ROS, or a ROS 2 servo driver |
| Mounting frame | Matches the URDF geometry (see [URDF Model](#urdf-model)) |

### Physical Dimensions (from URDF)

| Part | Dimensions |
|------|------------|
| Base platform | 1.0 m × 0.5 m × 0.2 m |
| Left/right pillars | 0.1 m × 0.5 m × 0.6 m |
| Vertical rod | Length 0.9 m, radius 0.02 m |
| LiDAR disc | Length 0.09 m, radius 0.08 m |

> Scale these down in the URDF if your physical scanner is smaller (e.g. divide all values by 10 for a benchtop model).

### Sensor Offset Calibration

Open `scripts/scan_to_cloud.py` and set `translation_offset` to the real-world XYZ position of the servo pivot relative to your robot's `base_link` origin:

```python
self.translation_offset = np.array([
    0.0,   # X – forward/backward (m)
    0.0,   # Y – left/right (m)
    0.0,   # Z – up/down (m)
])
```

Leave as `[0, 0, 0]` if the scanner assembly sits at the origin.

---

## Package Structure

```
3d_lidar_scanner/
├── CMakeLists.txt               # Build & install rules
├── package.xml                  # Package metadata & dependencies
├── config.rviz                  # RViz2 display configuration
├── description/
│   └── laser_scanner.urdf.xacro # Robot URDF model (xacro format)
├── launch/
│   └── display.launch.py        # Main launch file (all nodes)
└── scripts/
    └── scan_to_cloud.py         # Core ROS 2 node
```

---

## File Reference

### `scripts/scan_to_cloud.py`

The core ROS 2 node. Key responsibilities:

- **`Assemble3DCloud` class** — subscribes to `/scan` and `/joint_states`, transforms and accumulates points, publishes to `/assembled_cloud`.
- **`joint_cb`** — extracts the `rod_joint` angle by name from `JointState` (safe against multi-joint messages).
- **`scan_cb`** — on every scan:
  1. Projects 2D scan to a flat XYZ cloud using `LaserProjection`.
  2. Applies an X-axis rotation matrix using the current servo angle (negated to match URDF axis convention).
  3. Adds the fixed vertical offset from servo pivot to laser plane.
  4. Adds the configurable `translation_offset` (sensor mounting position).
  5. Appends points to a `deque(maxlen=100000)` for O(1) bounded accumulation.
  6. Serialises the cloud using NumPy `tobytes()` for high-throughput publishing.
- **`create_cloud`** — builds a `PointCloud2` message from an `(N, 3)` float32 NumPy array.

### `description/laser_scanner.urdf.xacro`

Defines the physical robot model with the following link/joint tree:

```
base_link (virtual root)
└── laser_base_link [fixed +0.1m Z] — grey platform box
    ├── left_pillar  [fixed +0.45m X, +0.38m Z] — black pillar
    ├── right_pillar [fixed −0.45m X, +0.38m Z] — black pillar
    └── rod_link [revolute, rod_joint, ±π/2 limits] — blue cylinder
        └── laser_link [fixed +0.45m Z] — red LiDAR disc
```

The `rod_joint` revolute axis is `Z` in the joint frame, which — after the joint's `rpy="π/2 0 −π/2"` transform — becomes an effective **X-axis rotation** in the parent frame. This is why the Python node uses `R_x`.

### `launch/display.launch.py`

Starts the full visualisation stack:
1. Processes `laser_scanner.urdf.xacro` → robot description parameter.
2. Launches `robot_state_publisher` with the robot description.
3. Launches `joint_state_publisher_gui` — provides an interactive slider for the `rod_joint`.
4. Launches `assemble_3d_cloud` (`scan_to_cloud.py`).
5. Launches `rviz2` with the package's `config.rviz` configuration.

### `CMakeLists.txt`

Installs:
- `launch/` and `description/` directories → `share/3d_lidar_scanner/`
- `config.rviz` file → `share/3d_lidar_scanner/`
- `scripts/scan_to_cloud.py` → `lib/3d_lidar_scanner/` (as an executable)

### `config.rviz`

Pre-configured RViz2 layout showing:
- Robot model (TF + URDF visual)
- Assembled PointCloud2 display on `/assembled_cloud`

---

## Dependencies

### ROS 2 Packages

| Package | Role |
|---------|------|
| `rclpy` | Python ROS 2 client library |
| `sensor_msgs` | `LaserScan`, `PointCloud2`, `JointState` message types |
| `laser_geometry` | Projects `LaserScan` → flat `PointCloud2` |
| `sensor_msgs_py` | Python helper to read `PointCloud2` fields |
| `robot_state_publisher` | Publishes TF from URDF |
| `joint_state_publisher_gui` | GUI slider for joint states |
| `rviz2` | 3D visualisation |
| `xacro` | Processes `.urdf.xacro` files |

### Python Packages

| Package | Role |
|---------|------|
| `numpy` | Fast matrix math for 3D rotation and point serialisation |
| `collections` | `deque` for O(1) bounded point accumulation |

---

## Building

```bash
# Navigate to your workspace root
cd ~/2dlidar_to_3dlidar

# Source ROS 2
source /opt/ros/humble/setup.bash

# Build only this package
colcon build --packages-select 3d_lidar_scanner

# Source the install space
source install/setup.bash
```

---

## Running

### Step 1 — Start your LiDAR driver (in a separate terminal)

```bash
# Example for RPLiDAR A1/A2/A3:
source /opt/ros/humble/setup.bash
ros2 launch rplidar_ros rplidar_a1_launch.py

# Example for SICK TiM:
ros2 launch sick_scan sick_tim_5xx.launch.py

# Verify data is arriving:
ros2 topic hz /scan
```

### Step 2 — Launch the scanner stack

```bash
source ~/2dlidar_to_3dlidar/install/setup.bash
ros2 launch 3d_lidar_scanner display.launch.py
```

This opens:
- An **RViz2** window showing the robot model and live point cloud.
- A **joint GUI slider** to manually sweep the servo.

### Step 3 — Control the servo

- **Manual testing:** Use the `joint_state_publisher_gui` slider to sweep `rod_joint` and watch the 3D cloud build up in RViz2.
- **Real servo:** Replace `joint_state_publisher_gui` with your servo driver node that publishes to `/joint_states` with joint name `rod_joint`.

### Step 4 — Verify the point cloud

```bash
# Check the cloud is being published
ros2 topic hz /assembled_cloud

# Inspect the message
ros2 topic echo /assembled_cloud --no-arr
```

---

## Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/scan` | `sensor_msgs/LaserScan` | **Input** | 2D LiDAR scan data |
| `/joint_states` | `sensor_msgs/JointState` | **Input** | Servo angle for `rod_joint` |
| `/assembled_cloud` | `sensor_msgs/PointCloud2` | **Output** | Accumulated 3D point cloud |
| `/robot_description` | `std_msgs/String` | Internal | URDF string from `robot_state_publisher` |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Internal | TF tree from `robot_state_publisher` |

---

## Configuration & Tuning

### Maximum point accumulation

In `scripts/scan_to_cloud.py`, line 11:

```python
MAX_POINTS = 100000   # Increase for denser clouds, decrease for better performance
```

### Servo joint name

If your servo driver publishes under a different joint name, update:

```python
TILT_JOINT_NAME = 'rod_joint'   # Must match the URDF joint name exactly
```

### Servo offset above pivot

The fixed vertical distance from the `rod_joint` pivot to the laser plane (read from the URDF):

```python
self.servo_to_laser_offset = np.array([0.0, 0.0, 0.15])   # metres
```

### Sensor mounting translation

Position of the servo assembly relative to `base_link`:

```python
self.translation_offset = np.array([
    0.0,   # X (m)
    0.0,   # Y (m)
    0.0,   # Z (m)
])
```

### Rotation direction

If the 3D cloud appears mirrored or inverted, flip the sign of the angle in `scan_cb`:

```python
# Current: negate angle to match URDF axis convention
angle = -self.current_angle

# Try this if cloud is inverted:
angle = self.current_angle
```

---

## URDF Model

The scanner assembly is defined in `description/laser_scanner.urdf.xacro`.

### Key joint — `rod_joint`

```xml
<joint name="rod_joint" type="revolute">
  <parent link="laser_base_link"/>
  <child link="rod_link"/>
  <origin xyz="0.45 0 0.55" rpy="1.571 0 -1.571"/>
  <axis xyz="0 0 1"/>
  <limit lower="-1.5708" upper="1.5708" effort="1.0" velocity="1.0"/>
</joint>
```

**Effective rotation axis explained:**
The joint frame is rotated by `rpy=(π/2, 0, −π/2)` relative to the parent. When the joint's local Z-axis `(0,0,1)` is transformed by this rotation into the parent frame, it maps to `(−1, 0, 0)` — i.e. the **−X axis** of `laser_base_link`. This is why the Python node uses an X-axis rotation matrix `R_x` with a negated angle.

### Customising the URDF

Edit the properties at the top of `laser_scanner.urdf.xacro` to match your physical hardware:

```xml
<xacro:property name="base_size"   value="1 0.5 0.2"/>   <!-- platform W×D×H -->
<xacro:property name="pillar_size" value="0.1 0.5 0.6"/>  <!-- pillar box -->
<xacro:property name="rod_length"  value="0.9"/>           <!-- rod height -->
<xacro:property name="rod_radius"  value="0.02"/>          <!-- rod radius -->
<xacro:property name="laser_length" value="0.09"/>         <!-- lidar height -->
<xacro:property name="laser_radius" value="0.08"/>         <!-- lidar radius -->
```

---

## Troubleshooting

### No point cloud appears in RViz2

- Verify `/scan` is publishing: `ros2 topic hz /scan`
- Verify the joint is publishing: `ros2 topic echo /joint_states`
- Check the `Fixed Frame` in RViz2 is set to `base_link`
- Make sure the PointCloud2 display topic is set to `/assembled_cloud`

### Point cloud is in the wrong position / badly shaped

- Check `translation_offset` in `scan_to_cloud.py` — it should reflect your real sensor mount.
- Check `servo_to_laser_offset` matches the physical Z distance from servo pivot to laser plane.
- Verify your servo driver uses joint name `rod_joint` exactly.
- Try flipping the sign of `angle` in `scan_cb` (see [Rotation Direction](#rotation-direction)).

### RViz2 opens without the config layout

- Ensure the package was rebuilt after the `CMakeLists.txt` fix: `colcon build --packages-select 3d_lidar_scanner`
- Source the workspace: `source install/setup.bash`

### `joint_state_publisher_gui` slider is missing `rod_joint`

- Confirm `robot_state_publisher` started successfully (it must load the URDF first).
- Run `ros2 param get /robot_state_publisher robot_description` to verify the URDF is loaded.

### Build warning: package name convention

```
WARNING: Package name "3d_lidar_scanner" does not follow the naming conventions.
```

This warning is harmless — ROS 2 prefers names not starting with a digit. The package works correctly despite the warning.

---

## License

Apache-2.0
