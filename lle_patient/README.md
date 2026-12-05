# lle_patient: the LLE worn by a patient

This package puts a patient into the LLE simulation and adds a separate window that plots the
**desired vs actual** joint trajectories while Gazebo runs. It uses the `lle` package without
changing it: the exoskeleton URDF, gait generator, controllers and GUI all come from `lle`.

![Patient in Gazebo](../docs/images/patient_gazebo.png)

## Run

```bash
cd ~/lle_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch lle_patient patient_sim.launch.py
```

Three windows open:

1. **Gazebo:** the patient walking in the exoskeleton. The rig is suspended so the feet clear the floor.
2. **LLE gait control:** the GUI from the `lle` package. Use it to press Start, change the gait,
   record and export figures.
3. **LLE joint trajectories, desired vs actual:** hip, knee and ankle for the right and left legs.
   The desired trajectory is dashed black and the actual trajectory measured in Gazebo is solid.
   Each panel title shows the RMSE over the visible window. You can switch between angle and
   velocity, set the time window, pause, and save the panels as a journal-style figure (PDF, SVG,
   EPS, or 600 dpi PNG/TIFF).

![Desired vs actual window](../docs/images/patient_trajectory_window.png)

Useful launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `patient_mass` | 70.0 | body mass (kg) |
| `patient_height` | 1.67 | stature (m), sets trunk, head, arm and foot size |
| `hip_knee_effort` / `ankle_effort` | 150 / 60 | actuator torque limits (N·m) |
| `controllers` | `config/controllers_patient.yaml` | PID gains for the loaded joints |
| `spawn_z` | 0.15 | rig height (m) |
| `headless` | false | run Gazebo without its window |
| `lle_gui` / `plotter` / `rviz` | true / true / false | which windows to open |
| `auto_start` | false | start walking immediately |

To open only the trajectory window against a simulation that is already running:
`ros2 run lle_patient trajectory_plotter --ros-args -p use_sim_time:=true`.

## Patient model

* **Segments:** each segment is a simple primitive rigidly attached to its exoskeleton segment.
  The thigh goes to the femur cuff, the shank to the leg cuff, the foot to the foot plate, and the
  pelvis, trunk, head and arms to the frame. The patient's hip centres sit at ±0.10 m, inside the
  exoskeleton's lateral bars.
* **Inertial parameters:** these follow Winter (2009, Table 4.1). Mass fractions are thigh 0.100,
  shank 0.0465, foot 0.0145 and head-arms-trunk 0.678. The CoM sits at 0.433 of segment length from
  the proximal joint, and the radius of gyration about the CoM is 0.323 L for the thigh and
  0.302 L for the shank.
* **Segment lengths:** thigh and shank lengths come from the exoskeleton (0.41 m and 0.403 m),
  because the patient is fitted to the device. This gives a default stature of 1.67 m.
* **Upper body:** the frame is fixed to the world, as in the `lle` rig, so the upper body adds no
  load to the joints. The leg segments do: for a 70 kg patient each leg adds about 11 kg.
* **Rigid attachment:** cuff and soft-tissue compliance are not modelled. State this as a
  limitation if you report interaction torques.

## Simulation results (ROS 2 Humble + Gazebo Fortress)

These come from a normative gait with a 70 kg patient, T = 2.0 s, step length 0.40 m, over
8–9 steady cycles.

| Joint | Peak torque, LLE alone | Peak torque, with patient | Tracking RMSE, with patient |
|---|---|---|---|
| Hip | 1.2 N·m | 28.9 N·m | 0.29° |
| Knee | 0.6 N·m | 8.0 N·m | 0.20° |
| Ankle | 0.01 N·m | 1.3 N·m | 0.09–0.14° |

The joint torques rise by more than an order of magnitude, which is why this package has its own
PID gains and torque limits (`config/controllers_patient.yaml`). The gains in `lle` are unchanged.
