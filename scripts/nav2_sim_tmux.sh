#!/usr/bin/env bash
# Simulation navigation launcher (tmux version of nav2_sim.sh)
#
# Session layout:
#   window "teleop_lio" : gui_teleop | fast_lio | lio_interface
#   window "gazebo"     : gazebo | sensor_scan_generation | pointcloud_to_laserscan
#   window "nav2"       : relocalization (KISS + GICP) | nav2
#
# Attach:  tmux attach -t nav2_sim
# Kill:    tmux kill-session -t nav2_sim

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
cd "$WORKSPACE_ROOT" || exit 1

SESSION="nav2_sim"
SETUP="source /opt/ros/humble/setup.bash && source $WORKSPACE_ROOT/install/setup.bash"

if ! command -v tmux >/dev/null 2>&1; then
    echo "tmux is not installed (sudo apt install tmux)" >&2
    exit 1
fi

# Replace any existing session with the same name
tmux kill-session -t "$SESSION" 2>/dev/null

# Run a command in a pane; the pane keeps its shell afterwards so output stays visible
run() {
    tmux send-keys -t "$1" "$SETUP && $2" C-m
}

# -----------------------------------------------------------------------------------
# Window 1: teleoperation + FAST-LIO odometry + lio_interface
T0=$(tmux new-session -d -s "$SESSION" -n teleop_lio -c "$WORKSPACE_ROOT" -P -F '#{pane_id}' bash)
T1=$(tmux split-window -h -t "$T0" -c "$WORKSPACE_ROOT" -P -F '#{pane_id}' bash)
T2=$(tmux split-window -v -t "$T1" -c "$WORKSPACE_ROOT" -P -F '#{pane_id}' bash)

run "$T0" "ros2 run gui_teleop gui_teleop_node"
# Keyboard alternative:
# run "$T0" "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
run "$T1" "ros2 launch fast_lio mapping.launch.py"
run "$T2" "ros2 launch lio_interface lio_interface_launch.py"

# Point-LIO alternative (replace panes 1 and 2 above):
# run "$T1" "ros2 run ign_sim_pointcloud_tool ign_sim_pointcloud_tool_node --ros-args -p pcd_topic:=/livox/lidar -p n_scan:=50 -p horizon_scan:=360 -p ang_bottom:=7.22 -p ang_res_y:=1.248"
# run "$T2" "ros2 launch point_lio point_lio.launch.py use_sim_time:=True point_lio_cfg_dir:=$WORKSPACE_ROOT/src/localization/point_lio/config/mid360_sim.yaml"
# (and use: ros2 launch lio_interface pointlio_lio_interface_launch.py)

# -----------------------------------------------------------------------------------
# Window 2: Gazebo simulation + scan generation + 3D->2D conversion
G0=$(tmux new-window -t "$SESSION" -n gazebo -c "$WORKSPACE_ROOT" -P -F '#{pane_id}' bash)
G1=$(tmux split-window -h -t "$G0" -c "$WORKSPACE_ROOT" -P -F '#{pane_id}' bash)
G2=$(tmux split-window -v -t "$G1" -c "$WORKSPACE_ROOT" -P -F '#{pane_id}' bash)

run "$G0" "(killall -9 gzserver gzclient 2>/dev/null; true) && ros2 launch get_urdf get_urdf_launch.py"
run "$G1" "ros2 launch sensor_scan_generation sensor_scan_generation_launch.py"
run "$G2" "ros2 launch me_nav2_bringup pointcloud_to_laserscan_launch.py"

# -----------------------------------------------------------------------------------
# Window 3: relocalization + Nav2
N0=$(tmux new-window -t "$SESSION" -n nav2 -c "$WORKSPACE_ROOT" -P -F '#{pane_id}' bash)
N1=$(tmux split-window -h -t "$N0" -c "$WORKSPACE_ROOT" -P -F '#{pane_id}' bash)

run "$N0" "ros2 launch global_relocalization_kiss_matcher global_kiss_matcher_relocalization_launch.py"
# small_gicp alternative:
# run "$N0" "ros2 launch small_gicp_relocalization small_gicp_relocalization_launch.py"
run "$N1" "ros2 launch me_nav2_bringup my_nav2_launch.py"

# -----------------------------------------------------------------------------------
tmux select-window -t "$SESSION:teleop_lio"
tmux select-pane -t "$T0"

if [ -n "$TMUX" ]; then
    tmux switch-client -t "$SESSION"
else
    tmux attach -t "$SESSION"
fi
