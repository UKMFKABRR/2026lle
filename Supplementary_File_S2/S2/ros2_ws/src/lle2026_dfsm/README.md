# Direct DFSM for Gazebo Fortress

This companion to `lle2026_bayesian` is an ament_cmake plugin for the ROS 2 Humble controller manager. It runs inside the Gazebo process and commands both hips and both knees. The ankles are fixed at zero in the generated model. The original two robot packages and the earlier PID replay remain untouched.

From the project directory run `bash run_direct.sh build`, then `bash run_direct.sh mannequin-headless dual 25`. The full workflow, actuator assumptions and results are in `DIRECT_DFSM.md`. For direct launch, source Humble and the workspace, then use a fresh output directory.

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89
out="$(mktemp -d "$PWD/direct_trial_XXXXXXXX")"
ros2 launch lle2026_dfsm direct.launch.py patient:=true headless:=true camera:=false \
    lag_ms:=25 mode:=dual out_dir:="$out" ranges:="$PWD/results/ranges_verified.json"
python3 -B scripts/direct_report.py "$out"
```

Use `patient:=false` for the unloaded rig and `mode:=fixed` for the 8 V, 200 deg/s² sliding-mode comparator. Use `headless:=false` for a separate viewer or `camera:=true` to save a sensor frame. A render-capable session is required for image capture. The two study time constants are 15 and 25 ms. The configuration file defaults to 25 ms.

The effort interfaces are read and written synchronously every 1 ms. The plugin verifies the simulation clock and exact controller interface order. The launcher checks the GazeboSimSystem description and passes a per-run environment value only to the simulation process. A separate ROS node records the active controllers and their interface claims. A timer saves the completed measurement buffer. No hardware deployment, motor calibration or safety claim is supported.
