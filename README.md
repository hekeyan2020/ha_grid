# HA-Grid: Shared Occupancy Grid for Multi-Vehicle Navigation

ROS 1 implementation of **HA-Grid**, the ground segmentation and occupancy-grid maintenance
module of the paper

> K. He, H. Hong, N. Wang, G. Jiang, and Z. Fan, "HA-Grid: Height-Accumulated Occupancy
> Mapping for Cooperative LiDAR Ground Vehicles in Intelligent Transportation Systems,"
> IEEE Transactions on Intelligent Transportation Systems, under review
> (manuscript T-ITS-26-08-4504).

Contact: Keyan He (hekeyan@zju.edu.cn).

HA-Grid turns the registered map stream of a cooperative SLAM (C-SLAM) system into one 2D
occupancy grid that all vehicles of a fleet use for planning. It consists of two streams
acting on one shared grid:

| Stream | Input | Operation |
|---|---|---|
| Marking | registered map clouds | height classification $g(\cdot)$, then hysteresis update: obstacle cells are set to 100; ground fills only unknown cells |
| Clearing | each vehicle's current scan and pose | every $T_u$, cells within $R_u$ of any vehicle that are occupied but contain no obstacle point in any current scan are set free; cells within $r_{\mathrm{clr}}$ of each vehicle are always cleared |

A timer publishes the grid at a fixed rate $f_{\mathrm{pub}}$, independent of the input rates.

This repository contains the HA-Grid node and, in `eval/`, the scripts used for the replay
evaluation of the paper (see `eval/README.md`). The C-SLAM front-end, map merging,
indoor/outdoor alignment, inter-vehicle communication and the navigation stack used in the
paper are not part of this release. HA-Grid only needs the standard ROS messages and TF
listed below, so it can be attached to any SLAM or C-SLAM system that provides them.

## Requirements

- ROS 1 Noetic (tested on Ubuntu 20.04; also builds against Noetic on Ubuntu 22.04).
- PCL >= 1.7, `pcl_ros`, `tf2_geometry_msgs`, Eigen3.

## Build

The repository root is the ROS package. Clone it into a catkin workspace, or unzip `ha_grid_github.zip` so that `package.xml` is at `~/ha_ws/src/ha_grid/package.xml`.

```bash
mkdir -p ~/ha_ws/src
git clone https://github.com/hekeyan2020/ha_grid.git ~/ha_ws/src/ha_grid
# or: unzip ha_grid_github.zip into ~/ha_ws/src so that the package directory is ~/ha_ws/src/ha_grid
cd ~/ha_ws
rosdep install --from-paths src --ignore-src -y
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

## Interfaces

**Subscribed**

| Topic (parameter) | Type | Requirement |
|---|---|---|
| `map_pointcloud_topic` | `sensor_msgs/PointCloud2` | Registered map-stream clouds. If `frame_id` differs from `global_frame`, the cloud is transformed with TF. |
| `pose_topic(s)` | `nav_msgs/Odometry` | Pose of each vehicle; transformed into `global_frame` with TF. |
| `realtime_pointcloud_topic(s)` | `sensor_msgs/PointCloud2` | Current scan of each vehicle **in its body (sensor) frame**. |

**Published**

| Topic | Type | Content |
|---|---|---|
| `grid_topic` (default `/projected_map`) | `nav_msgs/OccupancyGrid` | Shared grid, values -1 (unknown), 0 (free), 100 (occupied) |

**Frames and heights.** All z values are sensor-centered. The default height above ground of a
point is $z + h_s$ (`sensor_height`). Registered map clouds are often expressed in a start
frame, so after the vehicles leave the origin the ground is no longer at $-h_s$. The height
classifier therefore fits the dominant low plane of the current cloud. If the plane height at
the cloud median disagrees with $-h_s$ by more than $0.15$ m, height is measured above that
plane; otherwise the $z + h_s$ band is kept. The grid is `map_width` x `map_height` meters,
centered on the origin of `global_frame`.

**Multiple vehicles.** Set `robot_count` (1 to 6) and give the per-vehicle topics either as
comma-separated lists (`pose_topics`, `realtime_pointcloud_topics`) or as templates in
which `{i}` is replaced by 1, 2, ... (e.g. `/robot{i}/odom`). With `robot_count: 1` the
topics are used literally.

## Parameters

Values below are those used in the paper (Table I). Ready-to-use files are in `config/`.

| Parameter | Symbol | CARLA | Field | Meaning |
|---|---|---|---|---|
| `map_resolution` | $r$ | 0.1 m | 0.1 m | cell size |
| `map_width`, `map_height` | $W, H$ | 100 m | 100 m | grid extent; CARLA navigation and pedestrian trials used 120 m |
| `min_z`, `max_z` | $z_{\min}, z_{\max}$ | -1.5 / 2.0 m | -1.5 / 2.0 m | height gate (sensor frame) |
| `sensor_height` | $h_s$ | 0.80 m | 0.47 m | LiDAR mounting height |
| `ground_seg_method` | $g(\cdot)$ | `height` | `height` | point classifier |
| `voxel_leaf_size` | $\ell$ | 0.05 m | 0.05 m | voxel thinning |
| `obstacle_threshold` | $\tau_o$ | 0.25 m | 0.25 m | minimum obstacle height |
| `max_obstacle_height` | $\tau_{\max}$ | 1.5 m | 1.5 m | points above are ignored |
| `dynamic_update_radius` | $R_u$ | 3.0 m | 3.0 m | clearing radius |
| `dynamic_update_period` | $T_u$ | 0.2 s | 0.2 s | clearing period |
| `robot_clear_radius` | $r_{\mathrm{clr}}$ | 0.6 m | 0.6 m | footprint clearing |
| `publish_rate` | $f_{\mathrm{pub}}$ | 1.0 Hz | 1.0 Hz | publication rate |
| `scan_admission_period` | $T_a$ | 0.2 s | 0.2 s | minimum interval between two stored scans of one vehicle (default $T_u$; $\le 0$: $1/f_{\mathrm{pub}}$, legacy) |
| `scan_gate_mode` | – | `per_robot` | `per_robot` | scan admission: one gate per vehicle (`per_robot`) or one gate for the fleet (`shared`, legacy) |
| `scan_pose_sync` | – | `true` | `true` | project each stored scan with the pose at admission (`true`) or with the latest pose (`false`, legacy) |
| `publish_strict` | – | `false` | `false` | `true` (legacy): also skip a timer tick if less than $1/f_{\mathrm{pub}}$ has passed since the last publication |

Each vehicle stores at most one scan per $T_a$ seconds, together with its pose at that time.
The legacy settings (`scan_admission_period: 0`, `shared`, `false`) reproduce the ablation
"shared gate / latest pose" of the paper.

Options used only for the comparisons of the paper (defaults give HA-Grid):

| Parameter | Default | Meaning |
|---|---|---|
| `maintenance_mode` | `scan_gated` | `scan_gated` (HA-Grid), `none` (no clearing), `decay` (occupied cells return to unknown after `t_decay` s without new obstacle evidence), `expiry` (occupied cells become free after `t_expiry` s without new obstacle evidence) |
| `t_decay`, `t_expiry` | 5.0 s | lifetimes of the `decay` and `expiry` policies |
| `veto_dilation_cells` | 0 | dilate the fleet obstacle veto by this many cells (registration-noise study) |
| `profile_csv` | empty | if set, write per-callback wall times of the map and clearing handlers and the scan admissions to this CSV |

Alternative classifiers for the matched front-end experiment: `ransac`, `pmf`,
`local_plane`, `csf`. Their parameters (`ransac_*`, `pmf_*`, `local_*`, `csf_*`) use the
defaults in `include/ground_segmentation.hpp` unless set.

## Usage

CARLA Town10HD, six vehicles:

```bash
roslaunch pointcloud_to_2d_grid ha_grid.launch \
  config:=$(rospack find pointcloud_to_2d_grid)/config/carla_town10hd.yaml \
  robot_count:=6 global_frame:=map \
  map_pointcloud_topic:=/cloud_registered \
  pose_topic:=/robot{i}/odom realtime_pointcloud_topic:=/robot{i}/points
```

Field, three vehicles:

```bash
roslaunch pointcloud_to_2d_grid ha_grid.launch \
  config:=$(rospack find pointcloud_to_2d_grid)/config/field_ugv.yaml \
  robot_count:=3 global_frame:=map \
  map_pointcloud_topic:=/cloud_registered \
  pose_topic:=/robot{i}/odom realtime_pointcloud_topic:=/robot{i}/points
```

Replace the topic names with those of your SLAM system.

### Planner configuration used in the paper

Each vehicle's `move_base` uses HA-Grid as its only obstacle source (no raw-LiDAR obstacle
layer). The CARLA closed-loop planner configuration is in `scenarios/carla_move_base.yaml`.

```yaml
global_costmap:   # likewise for local_costmap
  plugins:
    - {name: static_layer,    type: "costmap_2d::StaticLayer"}
    - {name: inflation_layer, type: "costmap_2d::InflationLayer"}
  static_layer:
    map_topic: /projected_map
  inflation_layer:
    inflation_radius: 0.85   # CARLA; outdoor UGV: 0.35
```

Robot radius was 0.5 m (Scout Mini) and 1.5 m (tracked UGV).

## Scenario data

`scenarios/` contains the selected CARLA tasks and pedestrian schedules used in the paper.
These are data files; the C-SLAM and vehicle-control software used to run the closed-loop
experiments are not included.

## Known limitations

- Clearing needs no positive free-space evidence: an occupied cell inside $R_u$ is cleared
  when no current scan contains an obstacle point in it. A static obstacle that is occluded
  from all vehicles, or too small to be hit, can therefore be cleared until the map stream
  re-asserts it (see Sec. III of the paper).
- The clearing region of a vehicle is centered at its pose when the stored scan was admitted,
  so it trails a moving vehicle by up to $v\,T_a$ plus the LiDAR period. With the legacy
  `scan_gate_mode: shared`, the fleet shares one gate, so a vehicle whose scans arrive just
  after another vehicle's can go without an update for many seconds; with the legacy
  `scan_pose_sync: false`, the veto of a moving vehicle is displaced by the distance travelled
  since admission. Both erode static obstacles near the vehicles and are off by default.
- Each map-stream message allocates and scans a flag array of the full grid size, so the
  map handler cost grows with $W \times H$; keep the grid extent as small as the workspace
  allows.
- One `sensor_height` is shared by the fleet, so all vehicles should have the same
  LiDAR mounting height.
- The quality of the grid is bounded by the C-SLAM registration and pose accuracy.

## Citation

```bibtex
@article{HAGRID,
  title   = {{HA-Grid}: Height-Accumulated Occupancy Mapping for Cooperative {LiDAR}
             Ground Vehicles in Intelligent Transportation Systems},
  author  = {He, Keyan and Hong, Huajie and Wang, Nan and Jiang, Guilin and Fan, Zhuoxuan},
  journal = {IEEE Transactions on Intelligent Transportation Systems},
  year    = {2026},
  note    = {under review}
}
```

## License

BSD 3-Clause, see `LICENSE`.
