# lle_dfsm: Bayesian range selection and dual fuzzy sliding-mode control in Gazebo

This package runs the controller of *Bayesian range selection for dual fuzzy sliding-mode control
of a lower-limb rehabilitation exoskeleton* (the JDR paper) on the LLE hip and knee joints in
Gazebo Fortress. It includes the paper's offline Bayesian search (Algorithm 1), which you can run
against the paper's identified joint models or against Gazebo trials.

The `lle` package is used unchanged. Its URDF, meshes and rig world are loaded with a different
controller file.

| Part | File |
|---|---|
| 1 kHz ros2_control controller `lle_dfsm/DfsmController` | `src/dfsm_controller.cpp`, `include/lle_dfsm/dfsm_core.hpp` |
| Bayesian search (Algorithm 1), GP, largest verified rectangle | `lle_dfsm/bayes_range.py` |
| Mamdani systems (Tables 3 and 4), scheduler (Eqs. 8 to 11) | `lle_dfsm/fuzzy.py`, `dfsm_core.hpp` |
| Paper's offline joint simulation (Algorithm 2, Table 2 models, loads, noise) | `lle_dfsm/simulation.py` |
| Gazebo trial runner | `lle_dfsm/gazebo_trials.py`, `scripts/dfsm_trials` |
| Search CLI | `lle_dfsm/cli.py`, `scripts/bo_range_search` |
| Drive and URDF joint models for the control law | `lle_dfsm/urdf_model.py` |
| Launch, controller configuration, unthrottled world | `launch/dfsm_sim.launch.py`, `config/dfsm_controllers.yaml`, `worlds/lle_dfsm_rig.sdf` |

## Build

Same workspace as `lle` (ROS 2 Humble, Gazebo Fortress, `gz_ros2_control`):

```bash
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-gz-ros2-control \
  ros-humble-ros-gz ros-humble-realtime-tools python3-yaml
cd ~/lle_ws && colcon build --symlink-install && source install/setup.bash
```

## 1. Reproduce the paper's search (no ROS or Gazebo needed)

```bash
ros2 run lle_dfsm bo_range_search --backend model --exhaustive
# or without ROS:  cd lle_dfsm && python3 -m lle_dfsm.cli --backend model
```

This simulates the identified models of Table 2 on WBDS01 with the training loads and noise
seed 1. It returns the intervals of Table 5 after 160 hip and 126 knee trials:
hip 4.625 to 8 V and 200 to 425 deg/s², knee 5.75 to 8 V and 200 to 350 deg/s². `test/test_paper.py`
checks that every evaluated pair and its score match the original log
(`smc_bo_refined_200.json` of Supplementary File S1).

## 2. Gazebo simulation under DFSM control

```bash
ros2 launch lle_dfsm dfsm_sim.launch.py                        # Gazebo window, real time
ros2 launch lle_dfsm dfsm_sim.launch.py headless:=true fast:=true   # unthrottled, for searches
ros2 launch lle_dfsm dfsm_sim.launch.py ranges:=dfsm_ranges_gazebo.yaml mode:=dual
```

The rig is suspended as in `lle`. After a 3 s quintic blend from the initial pose, both legs follow
the WBDS01 gait fit (Eq. 16) at 2.5 s per cycle, with the left leg half a cycle behind. The ankles
are held at 0 by a PD law. `~/state` publishes time, trial time, then for each joint the
reference, angle, applied voltage, gain and thickness.

### How the paper's controller maps onto Gazebo

* **Control law:** the same law as the paper. It uses S = ë + 50ė + 625e, the model-based term H of
  Eq. 4, u = H/β + k_u sat(S/φ), the two Mamdani systems with 50 rad/s derivative filters, and
  a 12 V limit, all at 1 ms.
* **Actuator:** Gazebo applies joint torque, and the paper's command is a voltage. The controller
  therefore models a current-mode drive: torque = k_τ u through a first-order lag
  (`drive_bandwidth` 100 rad/s), with k_τ = 0.5 N m/V at the hip and 0.25 N m/V at the knee, so
  12 V gives 6 and 3 N m. With the rigid joint J q̈ + B q̇ + K q = τ, the drive gives the paper's
  third-order form b / (a3 s³ + a2 s² + a1 s + a0) with
  b = k_τ·180/π, a3 = J/ω_c, a2 = J + B/ω_c, a1 = B + K/ω_c, a0 = K.
* **Model used in H:** J, B and K come from the URDF: the joint-axis inertia of the subtree with
  the leg straight, the URDF damping and the gravity stiffness about the hanging pose.
  `ros2 run lle_dfsm bo_range_search --print-model` recomputes them, for example after you change
  the URDF or the drive. The multibody coupling, the configuration-dependent inertia and the
  gravity nonlinearity are what Gazebo adds beyond this linear model.
* **Measurements:** Gazebo has no acceleration sensor, so q̈ is the 300 rad/s low-passed difference
  of the joint velocity. During a trial with seed > 0, Gaussian noise of 0.02°, 0.5 deg/s and
  10 deg/s² is added to the controller's inputs, as in the paper. It uses the C++ generator, so the
  samples differ from NumPy's. Tracking error is scored on the noise-free Gazebo angle.
* **Loads:** the training and evaluation schedules of Eq. 17 are added in volts after the
  limit. Seed 1 with training loads selects the ranges, and seed 7 with evaluation loads evaluates them.

### Trials

The controller tracks the gait continuously. A request on `~/trial_request`
(`std_msgs/Float64MultiArray`):

```
[id, seed, load (0 none, 1 training, 2 evaluation), k_hip, phi_hip, k_knee, phi_knee]
  + optional [k_min, k_max, phi_min, phi_max] for the hip, then the knee
```

starts at the next cycle boundary and lasts 20 s. NaN schedules a parameter within the ranges.
At the end, `~/trial_result` publishes the id, then for each joint the RMSE (deg), voltage
variation (V/s), peak error (deg), clipped samples (%) and samples outside the layer (%).

```bash
ros2 run lle_dfsm dfsm_trials                               # DFSM, evaluation loads, seed 7
ros2 run lle_dfsm dfsm_trials --hip 8 200 --knee 8 200 --load training --seed 1
```

## 3. Bayesian search on Gazebo trials

```bash
ros2 launch lle_dfsm dfsm_sim.launch.py headless:=true fast:=true      # terminal 1
ros2 run lle_dfsm bo_range_search --backend gazebo --evaluate         # terminal 2
ros2 launch lle_dfsm dfsm_sim.launch.py ranges:=dfsm_ranges_gazebo.yaml  # use the result
```

* **Grid and search:** the same grid (19 gains from 1.25 to 8 V, 29 thicknesses from 200 to
  900 deg/s²) and the same search: Matérn 5/2 GP, fixed length scale 0.25, L/U = μ ∓ 2σ, ambiguity
  sampling and then confirmation from the rectangle centre, budget 200 per joint.
* **One joint at a time:** the hip is searched first, then the knee. The joint not being
  searched holds 8 V and 200 deg/s², and both legs use the same settings. The right joints are
  scored. `--schedule lockstep` evaluates the next hip pair and the next knee pair in the same
  trial, which halves the time. The hip and knee are coupled in Gazebo, though, so a joint's
  score then depends on the other joint's pair as well.
* **Score cap:** low gains cannot hold the leg against gravity and give scores of 100 or more.
  These few trials would inflate the GP's standardized scale, so no untested node would ever look
  safe. The Gazebo backend therefore fits scores above 3 as 3 (`--score-cap`). Pass and fail
  still use the measured score. On the identified models the capped search returns the same
  Table 5 intervals with 142 and 84 trials. The model backend uses no cap by default, so it
  reproduces the original evaluation order exactly.
* **Error limits:** set E0 with `--e0-hip` and `--e0-knee` (deg). Without them, one calibration
  trial at 8 V and 200 deg/s² sets E0 to the paper's ratio between E0 and the RMSE at that pair:
  3.53× at the hip and 2.46× at the knee. The tolerance is therefore the same relative to the
  best fixed pair as in the paper.
* **`--evaluate`:** after the search, runs the evaluation trials (seed 7, evaluation loads) for
  the least-error fixed pair, gain scheduling alone, thickness scheduling alone and DFSM, all
  with the selected ranges. `--evaluate-ranges FILE.yaml` runs only these trials, for saved
  ranges.
* **Output:** `dfsm_ranges_gazebo.yaml` (controller parameters `ranges_hip` and `ranges_knee`) and
  `dfsm_ranges_gazebo.json` (E0, evaluation order and scores, evaluation metrics).

On a 4-core cloud VM, an unthrottled headless run took about 4 s of wall time per 22 s trial.
The two searches (280 trials) took about 25 minutes.

### Example result

[`docs/dfsm_gazebo_example.md`](../docs/dfsm_gazebo_example.md) has the result of one Gazebo
search, which is also the default in `config/dfsm_controllers.yaml`:

* **Selected ranges:** hip 5.375–8 V and 200–525 deg/s² (162 trials), knee 4.625–7.25 V and
  200–375 deg/s² (117 trials).
* **Evaluation (seed 7):** compared with the least-error fixed pair, DFSM reduced voltage
  variation by 39 % at the hip and 38 % at the knee, with RMSE 22 % and 11 % higher. This is the
  same trade-off the paper reports.

## Limitations

These are the same as in the paper's simulations. They are a controller design study, not
evidence of wearer comfort, safety or clinical benefit. The Gazebo plant adds rigid-body
coupling and gravity to the paper's linear models. It does not model cuff compliance, the
harmonic drive, a wearer (see `lle_patient`) or real sensor delays. The drive constants k_τ and
ω_c were chosen, not identified. Change them in `config/dfsm_controllers.yaml` together with
`model_hip` and `model_knee` (`--print-model`), and repeat the search.

## Tests

```bash
colcon test --packages-select lle_dfsm && colcon test-result --verbose
cd lle_dfsm && python3 -m pytest -q test       # Python only, no ROS (about 30 s)
```
