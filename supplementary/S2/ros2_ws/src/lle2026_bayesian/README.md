# lle2026_bayesian

ROS 2 Humble / Ubuntu 22.04 • simulations only

This package implements the offline range search and the two fuzzy schedulers from *Bayesian Range Selection for Dual Fuzzy Sliding-Mode Control of Rehabilitation Lower-Limb Exoskeleton*. It uses the 2026lle Gazebo model as a second test of how closely the simulated rig can follow the resulting motion. Install alongside both `lle` and `lle_patient` from [UKMFKABRR/2026lle](https://github.com/UKMFKABRR/2026lle/tree/5c06bcadbe0b953e49e5a38ac0891307d6c12eb0). The project root has a Windows launcher and a Bash runner.

## Experiment design

1. **Offline range selection** — `tuning.py` tests fixed switching gains and layer widths separately for the right hip and knee. The WBDS01 training trajectory uses seed 1. Each candidate runs for 20 s at 1 ms steps. The 19 × 29 grid covers 1.25–8 V in steps of 0.375 V and 200–900 °/s² in steps of 25 °/s². The score divides angle RMSE by 0.0467794° at the hip or 0.0724734° at the knee.
2. **Search and confirmation** — After the four corners and centre, a Gaussian process on unit-scaled grid axes uses a Matérn kernel with ν = 2.5 and length scale 0.25. It prioritizes uncertainty near score 1 and then confirms the candidate rectangle from the centre outwards. The search budget is 200 evaluations per joint. Only tested passing grid nodes enter the final positive-area rectangle. The optional exhaustive check is separate from that budget. The rectangle describes tested grid points. It gives no continuous-domain stability guarantee.
3. **Closed-loop numerical simulation** — `model.py` integrates each third-order transfer function by a zero-order-hold transition in degrees. The measured tracking error is reference minus noisy state. The surface is S = e″ + 50e′ + 625e. Separate Mamdani systems schedule the input-side switching gain k and width φ. Each has five input labels per axis, a 5 × 5 rule table, min/max inference and centroid integration over 101 points. The actuator command is clip(H/β + k sat(S/φ), −12, 12) V. The measured states close the loop every millisecond. The external load enters after clipping. For the four comparison modes, each unscheduled parameter stays at k = 8 V or φ = 200 °/s². The benchmark uses seed 7 and a different disturbance schedule from training.
4. **Gazebo playback** — `trajectory.py` converts the computed angles to radians and builds 10 ms position/velocity knots with 1 s ramps. The last endpoint extrapolates one millisecond. ROS 2 uses [cubic spline interpolation](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html). `gait.py` sends the 2,003 points in a single future-stamped trajectory after confirming a simulated robot, fresh joint states and a listening controller. The UKM effort PID closes the position loop in Gazebo at 500 Hz. The Gazebo model has no calibrated mapping from the paper’s voltage to joint torque. The voltage trace remains a diagnostic. Gazebo measurements do not enter the paper simulator.

## Run with ROS 2 tools

From the project root, after installing the system dependencies in the main README, run the following in one Bash session. The local Python folder is optional on a fresh Ubuntu installation.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [ -d "$PWD/.runtime/python" ]; then export PYTHONPATH="$PWD/.runtime/python:$PYTHONPATH"; fi
cd ros2_ws
colcon build --packages-up-to lle2026_bayesian --parallel-workers 2
source install/local_setup.bash
out="$(mktemp -d "$PWD/../trial_XXXXXXXX")"
ros2 run lle2026_bayesian bayesian_tune --verify --output "$out/ranges.json"
ros2 run lle2026_bayesian bayesian_evaluate --ranges "$out/ranges.json" --mode dual --seed 7
ros2 run lle2026_bayesian bayesian_compare --ranges "$out/ranges.json" --out "$out/model"
ros2 launch lle2026_bayesian gazebo.launch.py headless:=true ranges:="$out/ranges.json" out_dir:="$out/rig"
ros2 run lle2026_bayesian gazebo_report --dir "$out/rig"
```

For a visible 70 kg mannequin, set `headless:=false patient:=true`. Launch accepts `mode:=dual|fixed|gain|layer`, `seed:=7`, `autostart:=true`, `repeat:=false` and `exit_on_finish:=true`. Use one value for each. Seed 0 switches off measurement noise. When `ranges` is omitted, the launch reads the included verified endpoints from `config/ranges.json`. Each range lists the lower and upper gain followed by the lower and upper layer width. Use `--full-grid` instead of `--verify` for a separate complete grid log.

### Controls and topics

Use `autostart:=false exit_on_finish:=false` for manual trials. In a second Humble terminal set the same domain and localhost variables, then invoke `ros2 service call /bayesian_gait/start std_srvs/srv/Trigger '{}'`. The corresponding `stop` command requests a return to zero and `halt` holds the simulated pose. Interrupted trials are discarded. Repeated trials create numbered subfolders. Stop the launch with Ctrl+C.

| Topic | Interpretation |
|---|---|
| `/gait_controller/joint_trajectory` | Single six-joint motion command, radians and radians/s |
| `/joint_states` | Gazebo angles, velocities and reported efforts, ordered by message names |
| `/lle/gait/reference` | Six interpolated target positions and velocities at 100 Hz simulation time |
| `/lle/bayesian/voltage_v`, `/lle/bayesian/gain_v`, `/lle/bayesian/layer_deg_s2` | Model diagnostics at approximately 100 Hz, ordered right hip, right knee, left hip, left knee |
| `/clock` | Fortress simulation clock |

The four model channels comprise the two right-side benchmark trajectories and illustrative left references shifted half a cycle. Both ankle targets are zero. Knee flexion is negative. Joint names in each command are `j_hip_r, j_knee_r, j_foot_r, j_hip_l, j_knee_l, j_foot_l`. Never run a second gait generator on the same domain or connect this simulation to hardware.

### Interpreting output

The model CSVs score prescribed gait minus true simulated angle, before each state update. Voltage variation is the sum of absolute changes in clipped voltage divided by duration. The Gazebo CSV scores angular spline minus simulated joint position at the received state timestamps. The 20 s scoring window excludes both ramps. Inspect `summary.json` for time coverage, maximum gap and motion spans. The completeness check flags short or motionless runs. It makes no judgement about device safety or clinical benefit.

### Attribution

The dynamics, controllers, trials and reference checks derive from the accompanying manuscript and Supplementary File S1. The reference is a four-harmonic fit to right hip and knee motion, with knee sign reversed, from Fukuchi, Fukuchi and Duarte’s [WBDS version 6](https://doi.org/10.6084/m9.figshare.5722711.v6), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Credit for the ROS model remains with UKMFKABRR and the upstream contributors, including Mohammed Soleimani Amiri as credited in the original README. This local package grants no additional rights to the upstream code, data or manuscript.
