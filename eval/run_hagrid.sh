#!/bin/bash
# usage: run_hagrid.sh <dataset> <tag> <port> [launch_arg:=value ...]
# env: NR (robots used, default all), SXY, SYAW (registration noise on veto pose), SEED
DS=$1; TAG=$2; PORT=$3; shift 3
W=${HAGRID_EVAL_ROOT:-$HOME/hagrid_eval}; E=$(cd "$(dirname "$0")" && pwd)
source $E/env.sh
export ROS_MASTER_URI=http://localhost:$PORT
case $DS in
  carla_auto) BAG=${HAGRID_BAGS:-$HOME/rosbag_data}/carla_6_auto.bag; N=6; SCAN='/carla/car%d/lidar'; HS=0.80; MW=430 ;;
  carla_team) BAG=${HAGRID_BAGS:-$HOME/rosbag_data}/carla_6teamshape_varifing.bag; N=6; SCAN='/carla/car%d/lidar'; HS=0.80; MW=100 ;;
  indoor1|indoor2) BAG=$W/data/cslam_$DS/cslam.bag; N=3; SCAN='/velodyne_points%d'; HS=0.47; MW=100 ;;
  s3e_lab2) BAG=$W/data/cslam_$DS/cslam.bag; N=3; SCAN='/velodyne_points%d'; HS=0.80; MW=100 ;;
  s3e_play2) BAG=$W/data/cslam_$DS/cslam.bag; N=3; SCAN='/velodyne_points%d'; HS=0.83; MW=180 ;;
esac
NR=${NR:-$N}
RESTAMP=""
case $DS in indoor*) RESTAMP=$SCAN ;; esac
OUT=$W/results/$DS/$TAG; rm -rf $OUT; mkdir -p $OUT
POSES=""; SCANS=""; TOPICS=""
for i in $(seq 1 $NR); do
  POSES="$POSES,/hagrid/pose$i"; S=$(printf $SCAN $i)
  if [ -n "$RESTAMP" ]; then SCANS="$SCANS,/hagrid/scan$i"; else SCANS="$SCANS,$S"; fi
  TOPICS="$TOPICS /cloud_registered$i /cslam/robotOdometry$i $S"
  [ $i -gt 1 ] && TOPICS="$TOPICS /cslam/frame_align$i"
done
POSES=${POSES#,}; SCANS=${SCANS#,}
echo "ds=$DS tag=$TAG nr=$NR hs=$HS mw=$MW sxy=${SXY:-0} syaw=${SYAW:-0} seed=${SEED:-0} args=$*" > $OUT/config.txt
roscore -p $PORT >$OUT/roscore.log 2>&1 & CORE=$!
sleep 4
rosparam set use_sim_time true
roslaunch $E/hagrid_exp.launch robot_count:=$NR pose_topics:=$POSES scan_topics:=$SCANS \
  sensor_height:=$HS map_width:=$MW profile_csv:=$OUT/profile.csv "$@" >$OUT/launch.log 2>&1 & LAUNCH=$!
python3 $E/map_relay.py _n:=$NR _sigma_xy:=${SXY:-0} _sigma_yaw:=${SYAW:-0} _seed:=${SEED:-0} _restamp_scans:=${RESTAMP:-none} >$OUT/relay.log 2>&1 & RELAY=$!
python3 $E/grid_logger.py _out:=$OUT/grids.pkl >$OUT/logger.log 2>&1 & LOGGER=$!
sleep 5
( while true; do
    P=$(pgrep -P $LAUNCH -f pointcloud_to_2d_grid | head -1)
    [ -n "$P" ] && echo "$(date +%s) $(ps -o rss=,pcpu= -p $P)" >> $OUT/rss.txt
    sleep 2
  done ) & SAMP=$!
rosbag play --clock -q $BAG --topics $TOPICS >$OUT/play.log 2>&1
sleep 3
kill $SAMP
kill -INT $LOGGER $RELAY; sleep 3
kill -INT $LAUNCH; sleep 3
kill $CORE; wait $LOGGER 2>/dev/null
ls -la $OUT | grep -E 'grids|profile'
echo "$DS/$TAG done"
