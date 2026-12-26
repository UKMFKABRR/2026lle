# Direct Bayesian DFSM in Gazebo Fortress

**Open Run_Direct_DFSM.cmd on Windows.** Choose 1 to view the unloaded rig or 2 for the 70 kg mannequin. Option 3 runs without a window. Each run has 2.5 s of entry motion, 20 s of scoring, then a 2.5 s return. Keep the terminal open through verification. New runs go in `direct/runs`. In each trial folder open `tracking.png`, `metrics.csv` and `controller_audit.json`.

**Choose 4 to reproduce the paper's full study**, including a new Bayesian search, eight Gazebo trials, two camera frames, the manuscript figure, measurements and checks. This takes several minutes. Option 6 skips camera capture for machines without graphics. Option 5 runs the mannequin at the original 15 ms drive assumption. The earlier Run_Simulation.cmd still starts the previous replay workflow. Direct control uses Run_Direct_DFSM.cmd only.

## What drives each joint

The Bayesian search is offline. It selects the limits of two Mamdani systems. The C++ controller reads the actual simulated angles and velocities, estimates acceleration with a backward velocity difference and evaluates the sliding-mode voltage law at each 1 ms physics update. Current and torque are computed before the next physics step. Both legs have independent controller states. No angle trajectory, precomputed plant output or PID controller drives this experiment.

The direct controller claims `j_hip_r/effort`, `j_knee_r/effort`, `j_hip_l/effort` and `j_knee_l/effort`. Its only companion controller is the joint state broadcaster. Neutral ankle joints are fixed in the expanded model for this simulation. The original repository files are unchanged.

The right side follows the WBDS01 gait fit with period 2.5 s. Left references are shifted by half a cycle. A seventh-degree smooth step multiplies the reference on each ramp. Analytic time derivatives of the product supply the controller reference derivatives. The input has no injected measurement noise or additional voltage disturbance. The measured right angle is compared with its prescribed reference. The original independent plant and the old PID replay answer different questions.

## Proposed drive parameters

These are **simulation assumptions** for a current-regulated drive. A voltage denotes an input command to the drive. Use of a current command follows the principle in [ADVANCED Motion Controls, section 2.6.1](https://www.a-m-c.com/wp-content/uploads/support/reserved/AMC_HWManual_Analog_Panel.pdf#page=21). The numerical values below are proposed here and do not come from that manual.

| Quantity | Assumption |
|---|---|
| Motor torque constant | 0.080 N·m/A |
| Speed reduction | 60 to 1 |
| Effective torque factor | 0.85 |
| Command and current limits | ±12 V and ±12 A |
| Drive time constant | 25 ms for new single runs. The study evaluates 15 and 25 ms |
| Discrete update interval | 1 ms, matched to Gazebo physics |

| Configuration | Hip scale (A/V) | Knee scale (A/V) | Hip / knee steady gain (N·m/V) | Hip / knee full scale (N·m) | Joint effort cap (N·m) |
|---|---:|---:|---:|---:|---:|
| Unloaded rig | 0.050 | 0.0125 | 0.204 / 0.051 | 2.448 / 0.612 | 30 |
| 70 kg mannequin | 1.00 | 0.25 | 4.08 / 1.02 | 48.96 / 12.24 | 150 |

The earlier angle replay provided an order-of-magnitude sizing check. Right hip and knee net effort peaks were approximately 0.93 and 0.22 N·m without the mannequin, and 21.71 and 4.90 N·m with it. The chosen command scales allow about twice these peaks. They change with load, so comparisons between rigs combine a mechanical and a drive change. Within each load condition both controllers use the same scale and limits.

At step n compute the command clipped to ±12 V. Multiply it by the command scale and clip the target current to ±12 A. With γ = exp(−0.001 / Tₐ) and Tₐ in seconds, update the current as γ times the previous current plus (1 − γ) times the target. Command 0.85 × 60 × 0.080 × current N·m with the joint effort cap. Current starts at zero. Winding voltage, back EMF, battery losses, temperature and compliance are outside this model. These assumptions provide no hardware calibration or wearer safety assessment.

## Saved results

The manuscript uses the first controlled set of eight complete trials in `direct/results`. All started from new simulations. Right-side values are in Table 14, with both legs in `metrics.csv`. Figure 12 combines two native RGB sensor frames with the first cycle of the measured right knee error. Frame times depend on sensor scheduling. The corresponding raw frames, simulation timestamps and sensor name are saved by the watcher.

| Load | Drive | DFSM RMSE, hip / knee (deg) | Fixed RMSE, hip / knee (deg) |
|---|---:|---:|---:|
| Rig | 15 ms | 0.14142 / 0.08020 | 0.11477 / 0.06972 |
| Mannequin | 15 ms | 0.13851 / 0.12710 | 0.11245 / 0.14489 |
| Rig | 25 ms | 0.14012 / 0.08106 | 0.11371 / 0.07035 |
| Mannequin | 25 ms | 0.13686 / 0.12688 | 0.11111 / 0.11103 |

The fixed comparator uses sliding-mode control at 8 V and 200 deg/s². At 15 ms it showed rapid switching on the mannequin. Changing the drive to 25 ms in a follow-up check greatly reduced this effect and reversed the right knee RMSE ordering. This motivated the 25 ms default for further simulation. The study does not establish an optimal actuator or consistent DFSM superiority.

Each full log in the working folder and the portable project has 25,000 frames and four joint rows per frame. The scored interval is 0 ≤ tick < 20,000. Negative ticks and ticks from 20,000 onwards are ramps. Commands and joint feedback have different timestamps in the discrete loop. The observed effort at the next step agrees with the preceding torque command less viscous damping, 0.05 N·m·s/rad times the current joint velocity in rad/s. The verifier also checks timestamps, interface ownership, reference derivatives, gain and layer against the Python implementation, clipped voltage, lagged current and torque. It reports the maximum absolute differences in each trial's `verification.json`. The compact paper supplement supplies source code, check records, images and tables. Use the full project or a fresh study run for sample-level reanalysis.

## Run from Ubuntu or WSL

Start with ROS 2 Humble Desktop, Ubuntu 22.04 and Gazebo Fortress. The Z: installation already has these dependencies. For a separate installation, extract the full project in a path without spaces. The compact S2 archive requires the two robot packages from the exact upstream revision identified on the author title page under `ros2_ws/src/2026lle`.

```bash
sudo apt update
sudo apt install build-essential python3-colcon-common-extensions python3-pip \
  ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-xacro ros-humble-joint-state-publisher-gui \
  python3-numpy python3-scipy python3-matplotlib python3-pil python3-yaml python3-tk
python3 -m pip install --target .runtime/python --no-deps \
  scikit-learn==1.3.2 joblib==1.3.2 threadpoolctl==3.5.0
bash run_direct.sh build
bash run_direct.sh mannequin-headless dual 25
```

| Bash command | Purpose |
|---|---|
| `bash run_direct.sh rig` | View the rig with DFSM |
| `bash run_direct.sh mannequin` | View the mannequin with DFSM |
| `bash run_direct.sh rig-headless fixed 15` | Run the fixed sliding-mode comparator |
| `bash run_direct.sh study` | Repeat the Bayesian search and all eight trials |
| `bash run_direct.sh study-no-camera` | Same numerical protocol without camera frames |
| `bash run_direct.sh check` | Verify saved raw logs and metrics in the full project |
| `python3 -B scripts/direct_report.py /path/to/trial --check-only` | Verify one completed trial |

The runner uses local ROS traffic on domain 89. Set LLE_DOMAIN_ID to a free domain if required. Run one experiment per domain. Each Gazebo server uses a distinct transport partition. Keep this simulation isolated from physical robots. A visible viewer uses WSLg or a Linux graphics session. If rendering fails, use option 6. A stopped or incomplete trial is excluded by the recording and verification checks. Earlier calibration trials and interrupted GUI tests are outside `direct/results`.

See [the ROS package](ros2_ws/src/lle2026_dfsm/README.md) for direct launch arguments. Reference data are derived from Fukuchi, Fukuchi and Duarte, [WBDS version 6](https://doi.org/10.6084/m9.figshare.5722711.v6), CC BY 4.0. The four-harmonic fit uses the right side and reverses the knee sign. The UKM exoskeleton model snapshot has commit 5c06bcadbe0b953e49e5a38ac0891307d6c12eb0. All manuscript experiments are simulations.
