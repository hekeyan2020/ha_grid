# Replay evaluation

Scripts used for the offline (rosbag replay) results of the paper: map quality, ghost removal,
staleness bound, maintenance-policy comparisons, ablations, sensitivity,
registration noise, team size and computational cost. Navigation and field results come from
closed-loop runs and are not reproduced by these scripts.

## Requirements

- ROS 1 Noetic, Python 3 with `numpy`, `scipy`, `rosbag`, `rospy`.
- This package built in a catkin workspace (`HAGRID_WS`).
- For the real-world sequences, an intermediate bag produced by LDG-CSLAM, which is not part
  of this release. It contains the raw scans `/velodyne_points{i}`, the registered scans
  `/cloud_registered{i}`, the global poses `/cslam/robotOdometry{i}` and the
  frame alignments `/cslam/frame_align{i}`. Poses are `nav_msgs/Odometry`; alignments are `geometry_msgs/TransformStamped`
  published after alignment has converged.

## Environment

```bash
export HAGRID_EVAL_ROOT=~/hagrid_eval   # results/, data/, logs/ are created here
export HAGRID_BAGS=~/rosbag_data        # raw bags
export HAGRID_WS=~/catkin_ws            # workspace containing this package
```

Datasets (`common.py`, `run_*.sh`): `carla_team`, `carla_auto` (CARLA, 6 vehicles, raw bags),
`indoor1`, `indoor2` (3 UGVs), `s3e_lab2`, `s3e_play2` (S3E Laboratory_2 / Playground_2).
For the real-world sequences the C-SLAM bag is expected at
`$HAGRID_EVAL_ROOT/data/cslam_<dataset>/cslam.bag`.

## Pipeline

```bash
cd eval
python3 build_ref.py indoor1                      # offline reference (static obstacles, free space)
python3 batch.py jobs/hagrid_runs.txt 4           # HA-Grid and maintenance-policy runs
bash reanalyze.sh indoor1                         # analyze.py on every run of the dataset
bash summary.sh                                   # -> results/summary.csv
python3 bound_check.py 1.5 ha_h4                  # staleness bound (Eq. 15) on departure episodes
python3 ds_stats.py indoor1 indoor2               # dataset statistics (Sec. IV-A)
```

Each run is replayed at real time with `rosbag play --clock`; `run_hagrid.sh` starts the node
through `hagrid_exp.launch`, relays the C-SLAM map stream and poses (`map_relay.py`, optional
pose noise via `SXY`, `SYAW`, `SEED`), and logs every published grid (`grid_logger.py`) and the
handler timings (`profile_csv`). One line of a job list is
`<dataset> <run> [ENV=value ...] [launch_arg:=value ...]`.

`hagrid_exp.launch` keeps the original node defaults (shared admission gate, latest pose,
admission period 1/f_pub, strict publication); the job lists set the final configuration
explicitly (`scan_gate_mode:=per_robot scan_pose_sync:=true scan_admission_period:=0.2
publish_strict:=false`), so the runs are reproduced exactly with the released node.

Run names: `ha_h4` HA-Grid with the start-frame plane fallback; `none_h4`, `decayX_h4`, `expiryX_h4` other maintenance policies;
`abl_*` scan admission ablation; `fe_*`, `csf_*` matched front-ends; `ru*`, `tu*`, `ta*`,
`fpub*`, `tauo*`, `taumax*` sensitivity; `noise*_dil*` registration noise and veto dilation;
`nr*` team size.

Replays run in real time, so results vary slightly between machines and repetitions.
The per-run logs of the paper (configuration, analysis output, profiling) are provided as
supplementary material with the paper.

The original intermediate C-SLAM bags used custom alignment messages. To replay those recordings,
convert the alignment messages to the standard topics and message type described above.
