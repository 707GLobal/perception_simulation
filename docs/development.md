# LiDAR Simulator 开发记录

## 颜色编号与输入校验（2026-10-02）

模拟器元数据与 FSD/模型一致：红 0、黄 1、蓝 2、橙 3、未知 4。
只提供 `color` 的字典会选择对应锥型、尺寸和编号，不再套用默认蓝锥；
`unknown_cones` 使用未知锥型及 UNKNOWN=4。高/低黄锥共享编号 1，但尺寸独立。
若同时提供颜色与锥型，两者必须描述同一种物理颜色；显式 `color_id` 也必须与当前枚举一致，
旧编号或冲突输入会报错。未提供颜色/锥型时仍使用调用者的 `default_type`。

回归覆盖仅颜色输入、冲突数据拒绝和 YAML 加载到实际扫描后的五类编号。
运行下文核心测试即可复测。点云仍是几何输入，颜色只保留在模拟器内部元数据及真值 marker；
FSD 的颜色来源为相机融合或明确启用的仿真颜色节点。

## 全局锥筒真值地图

`lidar_simulator` 直接读取 `track_file` 指向的赛道 YAML；这是一份仿真真值，
不依赖 KISS-ICP、`cone_map_builder` 或其他 FSD 建图节点。

| 话题 | 消息类型 | 坐标系 | 用途 |
| --- | --- | --- | --- |
| `/sim/lidar/track_cones` | `visualization_msgs/msg/MarkerArray` | `map` | YAML 全量锥筒真值地图 |
| `/sim/lidar/visible_cones` | `visualization_msgs/msg/MarkerArray` | `lidar` | 当前扫描中可见的锥筒 |
| `/hesai/pandar` | `sensor_msgs/msg/PointCloud2` | `lidar` | 模拟 LiDAR 点云 |

不要把 `/sim/lidar/track_cones` 与 `/mapping/cone_map_viz` 混用：后者是
`cone_map_builder` 根据检测结果累积得到的 FSD 地图。

## 真值地图可视化实现

全局真值地图在节点初始化时发布一次。发布者使用 `Reliable + Transient Local`
QoS，因此 RViz 在节点启动之后打开也能取得最后一份地图；地图不依赖里程计、
LiDAR 扫描或车辆运动而持续可见。

每个 YAML 锥筒生成圆柱 marker，可选生成文本 marker（`show_track_labels` 默认 false）：

- `track_cones`：圆柱体，使用 YAML 的颜色和三维尺寸；YAML 位置表示锥筒底面中心，
  marker 位置会加上半个高度，确保圆柱体落在地面上。
- `track_cone_info`：面向相机的文本，显示编号、颜色/类型和长宽高（米）。

RViz 可在 `MarkerArray` 的命名空间中分别控制这两类 marker。

## TF 与时间戳

`/sim/lidar/visible_cones` 和 `/hesai/pandar` 位于 `lidar` 坐标系，RViz 的
Fixed Frame 通常设为 `map`，因此需要完整 TF 链：

```text
map --(静态，WUTA bringup)--> odom
odom --(动态，ekf_node)----> base_link
base_link --(静态)--------> lidar
```

上述为 WUTA 默认 INS/EKF 模式。只有显式启用真值定位时才由 simulation_bridge
根据 `/sim/ground_truth` 提供 `map -> base_link`；两种定位 TF 来源不能重复发布。

曾出现 `No transform to fixed frame` 的间歇错误：扫描定时器使用当前时间，
而 `map -> base_link` 使用里程计时间，导致 RViz 偶尔请求未来的 TF。现在节点会
缓存 `/sim/ground_truth` 的时间戳并保留为点云采样时间；仅用于显示的可见锥筒 marker
采用零时间戳，让 RViz 使用最新 TF。这与真值采样时间和 FSD 检测时间戳的要求不同。

排查此错误时，确认当前定位源与静态 `base_link -> lidar` 已启动且没有重复 TF；
再检查 `/sim/ground_truth` 是否持续发布，以及定位 TF 是否覆盖点云采样时间。

## 验证

在 `WUTA-SIM/perception_simulation` 下运行：

```bash
python3 -m pytest tests/test_lidar_core.py -q
```

构建安装版本：

```bash
cd /home/starry1n/WUTA/WUTA-SIM
colcon build --packages-select lidar_sim --symlink-install
```

运行时可检查真值地图内容：

```bash
ros2 topic echo --once /sim/lidar/track_cones
```
