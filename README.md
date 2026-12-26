# 2026lle: Lower Limb Exoskeleton (LLE) for ROS 2

This repository holds a ROS 2 port of the UKM lower limb exoskeleton simulation. It merges the three
ROS 1 packages into one ROS 2 package, `lle`, and adds a Tkinter GUI for gait control, data
logging and publication-quality figures.

#Credit to my former student Mohammed Soleimani Amiri for the ROS1 and ROS2 repo.

| ROS 1 package (Gazebo Classic) | What it held | Where it lives now |
|---|---|---|
| [`lle_description`](https://github.com/UKMFKABRR/lle_description) | URDF/xacro, STL meshes | `lle/urdf`, `lle/meshes` |
| [`lle_control`](https://github.com/UKMFKABRR/lle_control) | `ros_control` effort PID controllers | `lle/config/controllers.yaml` (`ros2_control`) |
| [`lle_gazebo`](https://github.com/UKMFKABRR/lle_gazebo) | launch file, `walker.py` CPG gait, `lle.py` client | `lle/launch`, `lle/lle/gait_generator.py`, `lle/lle/gait_patterns.py` |

**Target platform:** ROS 2 **Humble Hawksbill** (LTS, Ubuntu 22.04), **Gazebo Fortress** (the Gazebo version paired with Humble) and `gz_ros2_control`.

![GUI](docs/images/gui.png)

## Patient wearing the exoskeleton (`lle_patient`)

The companion package [`lle_patient`](lle_patient/README.md) puts a 70 kg patient model into the
exoskeleton, with segment parameters from Winter's anthropometric tables. It also opens a separate
window that plots **desired vs actual** joint trajectories during the Gazebo simulation. It reuses
`lle` unchanged:

```bash
ros2 launch lle_patient patient_sim.launch.py
```

## Gait-training rehabilitation centre with actors

`rehab_center.launch.py` runs the same patient simulation in a rehabilitation-gym world
(`lle_patient/worlds/rehab_center.sdf`). The patient in the LLE walks on a treadmill under a
body-weight-support gantry, next to a feedback monitor and a therapist console. Gazebo `<actor>`s
fill the room: a therapist talking at the console, a patient walking slowly through the parallel
bars with a therapist guarding them, a therapist at the plinth, a patient waiting on a bench and a
visitor walking between the door and the waiting area. `patient_sim.launch.py` and `lle_rig.sdf`
are unchanged.

```bash
ros2 launch lle_patient rehab_center.launch.py
ros2 launch lle_patient rehab_center.launch.py auto_start:=true plotter:=false
./run_lle.sh rehab
```

![Rehab centre](docs/images/rehab_center_gazebo.png)

It takes the same arguments as `patient_sim.launch.py`, plus `actor_media`. `spawn_z` defaults to
0.25 m so the feet clear the treadmill belt. The actor animations (`walk.dae`, `stand.dae`,
`talk_b.dae`, `sitting.dae`) are read from `actor_media`, which defaults to the Gazebo Classic media
folder `/usr/share/gazebo-11/media/models` (package `gazebo-common`). If that folder is
missing, every actor uses the Fuel walking actor (this needs internet on the first run).
The props are visual only, so they never touch the exoskeleton, which is fixed to the world.

## Contents

```
lle/
├── urdf/lle.urdf.xacro          robot model (geometry and inertias unchanged from ROS 1)
├── urdf/lle.ros2_control.xacro  effort-controlled joints + gz_ros2_control plugin
├── meshes/                      STL meshes (unchanged)
├── config/controllers.yaml      joint_state_broadcaster + joint_trajectory_controller (effort PID)
├── config/gait_params.yaml      default gait parameters
├── launch/sim.launch.py         Gazebo + controllers + gait generator + GUI
├── launch/display.launch.py     RViz model viewer with joint sliders
├── worlds/lle_rig.sdf           1 kHz physics world (Fortress)
├── gait_data/                   example reference-gait CSV (format for your own data)
├── lle/gait_patterns.py         gait trajectories (pure NumPy/SciPy)
├── lle/gait_generator.py        ROS 2 node: gait phase, start/stop ramps, trajectory streaming
├── lle/analysis.py              cycle segmentation, time normalisation, metrics
├── lle/plotting.py              journal-style figures + `plot_gait` CLI
├── lle/gui/                     Tkinter GUI (app.py) and its ROS 2 bridge
└── test/test_gait.py            unit tests
run_lle.sh                       opens the simulation, GUI, plotter and a command shell in separate terminals
```

## Install and build

```bash
# ROS 2 Humble desktop on Ubuntu 22.04 is assumed (https://docs.ros.org/en/humble/Installation.html)
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-xacro ros-humble-joint-state-publisher-gui \
  python3-numpy python3-scipy python3-matplotlib python3-tk
# ros-humble-ros-gz installs Gazebo Fortress (`ign gazebo`). Do not set GZ_VERSION to another release.

mkdir -p ~/lle_ws/src && cd ~/lle_ws/src
git clone https://github.com/UKMFKABRR/2026lle.git
cd ~/lle_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch lle sim.launch.py                    # Gazebo window + LLE GUI
ros2 launch lle sim.launch.py headless:=true     # no Gazebo window (faster), GUI only
ros2 launch lle sim.launch.py rviz:=true         # also RViz
ros2 launch lle sim.launch.py lle_gui:=false auto_start:=true   # walk without the GUI
ros2 launch lle display.launch.py                # just inspect the model in RViz
```

Launch arguments are `headless`, `lle_gui`, `rviz`, `world`, `spawn_z`, `gait_params`, `controllers`,
`auto_start` and `out_dir` (the folder where the GUI records, `~/lle_data` by default).

The startup sequence is: Gazebo starts, the model spawns, then `joint_state_broadcaster` loads,
then `gait_controller`, then the gait generator and the GUI. As in ROS 1, the exoskeleton frame is
fixed to the world, like a suspended test rig.

### In separate terminals

`run_lle.sh` opens each part of the system in its own terminal. Terminal 1 runs Gazebo, the
controllers and the gait generator. After `/gait_generator` comes up, the script opens the GUI, the
desired vs actual plotter (patient mode only) and a shell with ROS already set up for service calls.

```bash
cd ~/lle_ws/src/2026lle
./run_lle.sh                                  # patient simulation (lle_patient), 4 terminals
./run_lle.sh lle                              # exoskeleton only (lle), 3 terminals
./run_lle.sh patient auto_start:=true         # extra arguments are passed to the launch file
TERM_APP=xterm ./run_lle.sh                   # gnome-terminal | xterm | terminator | tmux
```

The script finds the workspace from where it sits (set `LLE_WS` to override). It uses the first
terminal program it finds unless `TERM_APP` is set. Under WSL2, `xterm` or `tmux` is the most reliable.
Press Ctrl+C in the "1 Simulation" terminal to stop.

### Without the GUI

```bash
ros2 service call /gait_generator/start std_srvs/srv/Trigger   # fade in and walk
ros2 param set /gait_generator cycle_period 1.5                # change on the fly (no phase jump)
ros2 param set /gait_generator step_length 0.3
ros2 service call /gait_generator/stop std_srvs/srv/Trigger    # fade out, then stand
ros2 service call /gait_generator/halt std_srvs/srv/Trigger    # immediate hold
```

## The GUI

* **Gait command:** Start (fade in over `ramp_cycles`), Stop (fade out to standing) and Halt
  (immediate hold). The status line shows the walking state, cycle count, right-leg gait phase and
  the ramp envelope.
* **Gait parameters:** pattern (`normative`, `sine` or `csv`), cycle period, step length, per-joint gain
  and offset, and ramp length. Each slider is applied when you release it, and the change takes
  effect without a phase jump. The derived stride length, cadence and equivalent walking speed are
  shown below the sliders.
* **Joint table:** measured angle, reference, error, velocity and torque for all six joints, in the
  anatomical convention.
* **Plots:** live time series (angle, velocity, torque or power, measured solid and reference dashed),
  mean ± SD vs % gait cycle, the hip–knee cyclogram, and a metrics table.
* **Recording & figures:** records every `/joint_states` sample (about 500 Hz) to CSV with a JSON
  sidecar holding the gait parameters, subject/trial/notes, software version and units. **Export
  figures** writes every figure plus `gait_metrics.csv` for the last recording, or for any CSV
  opened with **Open CSV…**.

You can analyse recordings without ROS: `ros2 run lle lle_gui --offline --open trial.csv`, or from the
command line:

```bash
ros2 run lle plot_gait ~/lle_data/sim_trial_20261205_101500.csv --formats pdf,png,tiff --dpi 600 --width single
```

## Data and figures for publication

**Conventions.** Gait phase 0 % is the commanded right initial contact, and the left leg runs half a
cycle later. Angles are anatomical: hip flexion, knee flexion and ankle dorsiflexion are positive.
The URDF joints all rotate about +x with +y forward, so `joint_sign` = hip +1, knee −1, ankle +1.

**CSV columns.** `time_s, phase_r, phase_l, cycle, envelope, walking`, then for each
`{hip,knee,ankle}_{r,l}`: `angle_deg, ref_angle_deg, vel_dps, ref_vel_dps, torque_Nm`. Each measured
sample is paired with the reference and phase **interpolated at the same simulation time stamp**,
so message latency does not inflate the reported tracking error. Torque is the joint effort state
reported by `gz_ros2_control` for the effort-driven joint.

**Cycle normalisation.** Only complete cycles in steady state count: cycles inside the start/stop
ramps are excluded. Each cycle is resampled to 101 points (0–100 %) on the commanded gait phase.

**Metrics** (`gait_metrics.csv`, mean and SD across cycles, per joint): number of cycles, stride time,
range of motion, peak positive and negative angle, RMSE, RMSE normalised to the reference ROM, maximum
absolute error, Pearson r, peak velocity, peak and RMS torque, peak power, and positive, negative and
net mechanical work per cycle.

**Figure style.** Sizes match journal columns (single 3.5 in, 1.5-column 5.5 in, double 7.16 in).
Text is 8 pt sans-serif with panel letters. PDF/EPS embed TrueType (Type 42) fonts as IEEE and
Elsevier require, and SVG/PDF/EPS output is vector. PNG and TIFF are written at the chosen DPI
(600 by default; TIFF is LZW-compressed). Right and left legs use the colour-blind-safe Okabe–Ito
blue and vermillion, and references are always dashed, so no series is told apart by colour alone.

Example from an 8-cycle simulated trial (normative pattern, T = 2.0 s, step length 0.40 m):

<p float="left">
  <img src="docs/images/angle_vs_gait_cycle.png" width="45%"/>
  <img src="docs/images/torque_vs_gait_cycle.png" width="45%"/>
</p>

Tracking RMSE in that trial (ROS 2 Humble + Gazebo Fortress) was 0.10–0.17° for every joint (see `docs/example_gait_metrics.csv`).

### Gait patterns: read this before citing

* **`normative`**: a smooth periodic spline through characteristic events of healthy adult sagittal
  kinematics, such as hip −10° to +32°, knee loading-response flexion of about 18° and swing peak of
  about 62°, and ankle push-off of about −18°, after Winter (2009) and Perry & Burnfield (2010). It
  approximates the **shape** of normative curves. It is **not** a digitised data set. For a paper, load
  your own reference data with the `csv` pattern and cite that source.
* **`sine`**: the ROS 1 `walker.py` CPG (hip = A sin, knee = 2A sin, ankle = −A sin during each leg's
  half cycle, A = 0.5 rad), kept so results can be compared with the earlier work.
* **`csv`**: your own data. The header is `gait_cycle_pct,hip_deg,knee_deg,ankle_deg`, values are
  anatomical and run from 0 to 100 %. See `lle/gait_data/normative_example.csv`.

`step_length` scales the hip excursion by asin(L / 2l) / asin(L_ref / 2l), where l = 0.813 m is the
model leg length. The knee and ankle have their own gains.

## Changes from the ROS 1 model

| Item | ROS 1 | ROS 2 | Why |
|---|---|---|---|
| Mesh paths | `package://lle_description/...` | `file://$(find lle)/...` | resolves in both Gazebo Fortress and RViz 2 |
| Control plugin | `gazebo_ros_control` + `<transmission>` | `gz_ros2_control` + `<ros2_control>` | ROS 2 API |
| Controllers | six `effort_controllers/JointPositionController` | one `joint_trajectory_controller` with effort command and per-joint PID | smooth interpolation and one synchronised command for all joints |
| PID gains | asymmetric between legs, negative D on right knee | symmetric, re-tuned (old values kept as comments) | stable tracking in Gazebo |
| Joint velocity limit | 0.5 rad/s | 8 rad/s (xacro arg `joint_velocity`) | 0.5 rad/s cannot reach a physiological gait: the normative knee pattern peaks at about 4.4 rad/s at T = 1.5 s |
| Hip/knee effort limit | 10 N·m (left knee 30) | 30 N·m (xacro arg `hip_knee_effort`); ankle 10 N·m | same for both legs |
| Joint damping | none | 0.05 N·m·s/rad (xacro arg `joint_damping`) | numerical stability |
| Gazebo materials | `Gazebo/Red`, ... | URDF colours | Gazebo Classic material scripts do not exist in Fortress |

Link geometry, joint origins, axes, masses and inertias are unchanged.

## Tests

```bash
cd ~/lle_ws && colcon test --packages-select lle && colcon test-result --verbose
# or, without ROS:
cd src/2026lle/lle && python3 -m pytest -q test
```

The unit tests check the gait patterns: normative key points, ROS 1 CPG equivalence, left/right
phase shift, analytic velocities, step-length scaling, smooth start/stop and period changes, and
CSV loading. They also cover cycle segmentation, metrics on synthetic data, CSV round trips and
figure export. GitHub Actions runs them on every push.

## Troubleshooting

* **Controllers fail to load / `filelock` missing:** run `sudo apt install python3-filelock`, which the
  `controller_manager` spawner needs.
* **The model is invisible in Gazebo:** check that `source install/setup.bash` was run, because the
  meshes are found through the package share directory.
* **A joint moves the wrong way for your hardware:** change `joint_sign.*` in `config/gait_params.yaml`.
  Only the anatomical-to-joint mapping changes, and logged data stays anatomical.
* **Tracking is poor at short cycle periods:** tune `gains` in `config/controllers.yaml`, or raise
  the effort/velocity limits through the xacro args.
