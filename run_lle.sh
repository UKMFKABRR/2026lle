#!/usr/bin/env bash
# Open the LLE simulation in separate terminals.
#
# Usage:
#   ./run_lle.sh                 # patient simulation (lle_patient), 4 terminals
#   ./run_lle.sh lle             # exoskeleton only (lle), 3 terminals
#   ./run_lle.sh rehab           # patient in the rehab-centre world with actors, 4 terminals
#   ./run_lle.sh patient headless:=true auto_start:=true   # extra launch args go to Terminal 1
#
# Pick the terminal program with TERM_APP=gnome-terminal | xterm | terminator | tmux
# (by default the first one found is used, in that order).

set -u

# Find the colcon workspace: LLE_WS if set, otherwise the nearest folder at or above this
# script that holds install/setup.bash (works from the workspace root or from src/2026lle).
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${LLE_WS:-}"
if [[ -z "$WS" ]]; then
  d="$SCRIPT_DIR"
  while [[ "$d" != "/" ]]; do
    if [[ -f "$d/install/setup.bash" ]]; then WS="$d"; break; fi
    d="$(dirname "$d")"
  done
  # Not built yet: assume the usual layout <ws>/src/2026lle
  [[ -z "$WS" ]] && WS="$(cd "$SCRIPT_DIR/../.." && pwd)"
fi
ROS_SETUP=/opt/ros/humble/setup.bash
MODE="${1:-patient}"
[[ $# -gt 0 ]] && shift
EXTRA_ARGS="$*"

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS 2 Humble not found at $ROS_SETUP" >&2; exit 1
fi
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "Workspace not built. Run: cd $WS && colcon build --symlink-install" >&2; exit 1
fi

SOURCE_CMD="source $ROS_SETUP && source $WS/install/setup.bash"

case "$MODE" in
  patient)
    LAUNCH_CMD="ros2 launch lle_patient patient_sim.launch.py lle_gui:=false plotter:=false $EXTRA_ARGS"
    ;;
  rehab)
    LAUNCH_CMD="ros2 launch lle_patient rehab_center.launch.py lle_gui:=false plotter:=false $EXTRA_ARGS"
    ;;
  lle)
    LAUNCH_CMD="ros2 launch lle sim.launch.py lle_gui:=false $EXTRA_ARGS"
    ;;
  *)
    echo "Unknown mode '$MODE'. Use 'patient', 'rehab' or 'lle'." >&2; exit 1
    ;;
esac

GUI_CMD="ros2 run lle lle_gui --out-dir ~/lle_data --ros-args -p use_sim_time:=true"
PLOT_CMD="ros2 run lle_patient trajectory_plotter --ros-args -p use_sim_time:=true"
HELP_TEXT='echo "Commands:"
echo "  ros2 service call /gait_generator/start std_srvs/srv/Trigger"
echo "  ros2 service call /gait_generator/stop  std_srvs/srv/Trigger"
echo "  ros2 service call /gait_generator/halt  std_srvs/srv/Trigger"
echo "  ros2 param set /gait_generator cycle_period 1.5"
echo "  ros2 param set /gait_generator step_length 0.3"
echo "  ros2 topic echo /joint_states"
echo "  ros2 control list_controllers"'

# Choose a terminal program
if [[ -z "${TERM_APP:-}" ]]; then
  for t in gnome-terminal xterm terminator tmux; do
    if command -v "$t" >/dev/null; then TERM_APP=$t; break; fi
  done
fi
[[ -z "${TERM_APP:-}" ]] && { echo "No terminal program found." >&2; exit 1; }

TMUX_SESSION=lle

# open_term TITLE COMMAND : runs COMMAND in a new terminal that stays open afterwards
open_term() {
  local title="$1" cmd="$2"
  local full="$SOURCE_CMD && echo '=== $title ===' && $cmd; exec bash"
  case "$TERM_APP" in
    gnome-terminal) gnome-terminal --title="$title" -- bash -c "$full" ;;
    xterm)          xterm -T "$title" -geometry 110x30 -e bash -c "$full" & ;;
    terminator)     terminator -T "$title" -x bash -c "$full" & ;;
    tmux)
      if ! tmux has-session -t "$TMUX_SESSION" 2>/dev/null; then
        tmux new-session -d -s "$TMUX_SESSION" -n "$title" bash -c "$full"
      else
        tmux new-window -t "$TMUX_SESSION" -n "$title" bash -c "$full"
      fi ;;
    *) echo "Unsupported TERM_APP '$TERM_APP'" >&2; exit 1 ;;
  esac
}

echo "Using $TERM_APP, mode: $MODE"

# Terminal 1: Gazebo, robot, controllers, gait generator
open_term "1 Simulation" "$LAUNCH_CMD"

# Wait until the gait generator node is up before opening the GUI and plotter
echo -n "Waiting for /gait_generator (up to 120 s)"
(
  source "$ROS_SETUP" && source "$WS/install/setup.bash"
  for _ in $(seq 1 60); do
    if ros2 node list 2>/dev/null | grep -q '/gait_generator'; then exit 0; fi
    echo -n "."; sleep 2
  done
  exit 1
)
if [[ $? -eq 0 ]]; then echo " ready."; else echo " timed out; opening the other terminals anyway."; fi

# Terminal 2: gait control GUI
open_term "2 Gait GUI" "$GUI_CMD"

# Terminal 3: desired vs actual plot (patient mode only)
if [[ "$MODE" == "patient" || "$MODE" == "rehab" ]]; then
  open_term "3 Trajectory plot" "$PLOT_CMD"
fi

# Last terminal: a sourced shell for commands
open_term "Commands" "$HELP_TEXT"

if [[ "$TERM_APP" == "tmux" ]]; then
  echo "Attaching to tmux session '$TMUX_SESSION' (Ctrl+b n = next window, Ctrl+b d = detach)."
  tmux attach -t "$TMUX_SESSION"
fi

echo "Done. Press Ctrl+C in the '1 Simulation' terminal to stop."
