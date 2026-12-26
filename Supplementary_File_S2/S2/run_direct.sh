#!/usr/bin/env bash
# New direct-control entry point. The older run.sh runs the independent paper model or PID replay.
set -eo pipefail
root="$(cd -- "$(dirname -- "$0")" && pwd -P)"
cd "$root"
action=${1:-rig}
mode=${2:-dual}
lag=${3:-25}
case "$action" in rig|mannequin|rig-headless|mannequin-headless|study|study-no-camera|build|check) ;; *) echo "Read DIRECT_DFSM.md for the available commands." >&2; exit 2;; esac
case "$mode" in fixed|dual) ;; *) echo 'Controller must be dual or fixed' >&2; exit 2;; esac
case "$lag" in 15|25) ;; *) echo 'Choose a drive time constant of 15 or 25 ms' >&2; exit 2;; esac
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${LLE_DOMAIN_ID:-89}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_LOG_DIR="$root/.runtime/roslog" MPLCONFIGDIR="$root/.runtime/mpl"
mkdir -p "$ROS_LOG_DIR" "$MPLCONFIGDIR"
if [[ -d "$root/.runtime/python" ]]; then
    export PYTHONPATH="$root/.runtime/python:$PYTHONPATH"
fi
if [[ "$action" == build || ! -f ros2_ws/install/lle2026_dfsm/lib/libdirect_dfsm.so ]]; then
    (cd ros2_ws && colcon build --packages-up-to lle2026_dfsm --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release)
fi
source ros2_ws/install/local_setup.bash
source scripts/direct_trials.sh
if [[ "$action" == build ]]; then ros2 pkg prefix lle2026_dfsm; exit 0; fi
if [[ "$action" == check ]]; then
    python3 -B scripts/direct_report.py "$root/direct/results" --check-only
    exit 0
fi
ranges="$root/results/ranges_verified.json"
if [[ ! -e "$ranges" ]]; then
    ranges="$root/ros2_ws/src/lle2026_bayesian/config/ranges.json"
fi
dir="$root/direct/runs/$(date +%Y%m%d_%H%M%S)_${action}_$$"
mkdir -p "$dir"
if [[ "$action" == study* ]]; then
    ranges="$dir/ranges_verified.json"
    ros2 run lle2026_bayesian bayesian_tune --verify --output "$ranges"
    camera=true
    if [[ "$action" == study-no-camera || -z "$DISPLAY$WAYLAND_DISPLAY" ]]; then camera=false; fi
    block "$dir" rig false "$camera"
    block "$dir" mannequin true "$camera"
    python3 -B scripts/direct_report.py "$dir"
    echo "Study completed. See $dir/metrics.csv"
else
    patient=false; profile=rig; headless=false
    if [[ "$action" == mannequin* ]]; then patient=true; profile=mannequin; fi
    if [[ "$action" == *-headless || -z "$DISPLAY$WAYLAND_DISPLAY" ]]; then headless=true; fi
    dest="$dir/${profile}_${mode}_${lag}"
    trial "$dest" "$patient" "$mode" "$lag" false "$headless"
    python3 -B scripts/direct_report.py "$dest"
    echo "Results saved under $dest"
fi
