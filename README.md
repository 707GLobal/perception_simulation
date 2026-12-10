# track_loader

## ROS2 LiDAR simulator

This repository now contains a Python ROS2 package named `lidar_sim`.
Design notes are collected in `docs/`.

### Ubuntu / ROS2 build

Use this repository as a ROS2 workspace root, then run:

```bash
cd ~/track_loader
rosdep install --from-paths . --ignore-src -r -y
colcon build --packages-select lidar_sim
source install/setup.bash
```

Quick core check without ROS:

```bash
python3 -m pytest tests/test_lidar_core.py
```

### Run

```bash
ros2 launch lidar_sim lidar_simulator.launch.py
```

Default behavior:

- subscribes: `/sim/ground_truth` (`nav_msgs/msg/Odometry`)
- publishes: `/hesai/pandar` (`sensor_msgs/msg/PointCloud2`)
- publishes debug markers: `/sim/lidar/visible_cones` (`visualization_msgs/msg/MarkerArray`);
  these sensor-frame markers use stamp zero so RViz resolves the latest TF, while
  `/hesai/pandar` keeps the ground-truth acquisition timestamp for perception.
- publishes the complete ground-truth map loaded directly from YAML: `/sim/lidar/track_cones`
  (`visualization_msgs/msg/MarkerArray`, `map` frame).  It is transient-local,
  so RViz can display it even when opened after the simulator.  Each cone uses
  its YAML color and physical size.  Per-cone ID/type labels are disabled by
  default to keep RViz responsive on small VMs; set `show_track_labels:=true`
  when static track annotation is needed.  This topic is independent of
  `/mapping/cone_map_viz`.
  It is published once at node startup and remains available independently of
  LiDAR scans, odometry, or vehicle motion.
- loads track YAML directly from: `share/lidar_sim/tracks/trackdrive.yaml`

Static cone transforms and line-of-sight AABB checks are batched with NumPy.
This preserves the original FOV, range and occlusion decisions while keeping
large Trackdrive maps within the 10 Hz scan budget.

Override the track file:

```bash
ros2 launch lidar_sim lidar_simulator.launch.py track_file:=skidpad
ros2 launch lidar_sim lidar_simulator.launch.py track_file:=acceleration
ros2 launch lidar_sim lidar_simulator.launch.py track_file:=/absolute/path/to/custom_track.yaml
```

Track YAML files live in `tracks/`; there is no separate `track_loader` layer.

### Cone color IDs

Color metadata matches FSD: red=0, yellow=1, blue=2, orange=3, unknown=4.
FSAC 2027 roles are blue=left boundary, yellow=right boundary, red=start/finish
area and orange=start/finish line. Track YAMLs are authored in this convention;
`start_simulator.sh` copies the selected track unchanged (no color rewrite).
A cone dictionary with only `color` selects the corresponding type and
dimensions; `unknown_cones` retains unknown=4. Conflicting `color`/`type` or an
explicit legacy `color_id` raises an error. Legacy `yellow_low_cones` /
`yellow_high_cones` keys are still accepted for old files but are deprecated.

The default FSD-facing simulation mode is truth injection
(`use_track_truth_map:=true`): `track_truth_map_publisher` publishes the YAML
coordinates and colors directly as `/mapping/cone_map` and writes
`quality_ok=true` once mapping laps complete. `lidar_detection` and
`cone_map_builder` are not started in that mode. The simulator still publishes
geometry and ground-truth markers for RViz.
See `docs/development.md` for the metadata and scan regression checks.

### Skidpad track

`track_file:=skidpad` loads the FSAC figure-eight map from `tracks/skidpad.yaml`.
Its map frame uses `+X` from the entrance to the exit: the vehicle starts at
`(-15, 0, yaw=0)`, drives two clockwise laps around the lower/right circle,
two counter-clockwise laps around the upper/left circle, then exits in `+X`.

The YAML intentionally has four cone groups. Their color, type and physical
size are carried into the simulated cloud and the static ground-truth marker
map (`/sim/lidar/track_cones`):

| YAML group | Visual color / type | Size (W × D × H, m) |
| --- | --- | --- |
| `blue_cones` | blue / `small_blue` | 0.20 × 0.20 × 0.30 |
| `yellow_cones` | yellow / `small_yellow` | 0.20 × 0.20 × 0.30 |
| `red_cones` | red / `small_red` | 0.20 × 0.20 × 0.30 |
| `orange_cones` | orange / `large_orange` | 0.35 × 0.35 × 0.70 |

The orange cones mark the figure-eight changeover/start-finish line. The static
map labels show each cone's ID, type and dimensions; this is simulator ground
truth and is separate from the FSD estimate on `/mapping/cone_map_viz`.

Core-only demo:

```bash
ros2 run lidar_sim lidar_simulator_demo
```

### Acceleration track

`track_file:=acceleration` 加载 `tracks/acceleration.yaml`。该 YAML 与根目录
`docs/accelerationrules.txt` 一致：车辆参考点从 `x=-0.30 m` 静止起步，计时区为
`x=0..75 m`，赛道宽度按锥桶内缘为 3 m，终点线后保留到 `x=175 m` 的 100 m 标记停止区。
LiDAR 仿真只读取并可视化该赛道；固定的 75 m 计时路径和停止区制动逻辑由
`WUTA-FSD` 的 `path_generator` 实现。
