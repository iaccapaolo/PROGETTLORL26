#!/bin/bash
# Grafo reale dei nodi del progetto con ros2_graph (pip install --user ros2-graph), da lanciare nel container
# mentre la missione gira, per esempio:
#   ros2 launch husky_ur_navigation mission.launch.py   (default: SLAM e profondità)
# Scrive grafo.md (uscita di ros2_graph); pulisci_grafo.py ne ricava ../6_grafo_ros.mmd.
set -e
dir=$(cd "$(dirname "$0")" && pwd)
ros2 daemon stop >/dev/null 2>&1 || true
ros2 daemon start >/dev/null
sleep 3
# aruco_single gira solo con wall_detection:=aruco
nodes="/mission_coordinator /wall_grasp_node /arm_control_node /laser_align_node /wall_detector_node"
ros2 node list | grep -qx /aruco_single && nodes="$nodes /aruco_single"
~/.local/bin/ros2_graph $nodes /magnet_gripper /twist_mux /ekf_node \
  --hideServices --styleConfig "$dir/stile.yaml" -o "${1:-grafo.md}"
