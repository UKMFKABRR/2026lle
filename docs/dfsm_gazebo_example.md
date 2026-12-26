# Example: Bayesian range selection and DFSM in Gazebo

One run of `lle_dfsm` with its defaults: Gazebo Fortress, the unthrottled rig world and
`config/dfsm_controllers.yaml`. The command was
`ros2 run lle_dfsm bo_range_search --backend gazebo --evaluate`. The search log and evaluation
metrics are in [`dfsm_gazebo_example.json`](dfsm_gazebo_example.json).

## Range selection (training loads, noise seed 1)

The search ran one joint at a time, with the other joint at 8 V and 200 deg/s². The error limits
come from the paper's ratio to the training RMSE at 8 V and 200 deg/s².

| Joint | E0 (deg) | k_u (V) | φ (deg/s²) | Bayesian trials | Paper, identified model |
|---|---|---|---|---|---|
| Hip | 0.11153 | 5.375–8 | 200–525 | 162 | 4.625–8 V, 200–425 (160 trials) |
| Knee | 0.14480 | 4.625–7.25 | 200–375 | 117 | 5.75–8 V, 200–350 (126 trials) |

Each search stopped after confirming its rectangle. Every enclosed grid node passed in a Gazebo
trial. As in the paper, a lower gain needs a thinner boundary layer to pass.

## Evaluation (evaluation loads, noise seed 7, one 20 s trial, right leg)

| Controller | Hip RMSE (deg) | Hip TV (V/s) | Knee RMSE (deg) | Knee TV (V/s) |
|---|---|---|---|---|
| Fixed, least error (hip 8 V / 200, knee 7.25 V / 200) | 0.0351 | 2572.5 | 0.0779 | 4506.4 |
| Gain scheduling only | 0.0378 | 2157.1 | 0.0829 | 3646.5 |
| Thickness scheduling only | 0.0399 | 1808.9 | 0.0808 | 3393.5 |
| DFSM (both) | 0.0430 | 1567.7 | 0.0868 | 2798.5 |

Compared with the least-error fixed pair, DFSM reduced voltage variation by 39.1 % at the hip and
37.9 % at the knee. Its RMSE was 22.5 % higher at the hip and 11.4 % higher at the knee. No
command reached the 12 V limit. The paper reports the same trade-off on the identified models over
41 profiles: −31.17 % and −20.35 % in variation, and +24.06 % and +15.77 % in RMSE.

## Simulation figure

![DFSM simulation in Gazebo](images/dfsm_gazebo_simulation.png)

Right leg over two gait cycles of the evaluation trial (noise seed 7, evaluation loads). The camera
frames come from a separate DFSM run with the same settings. Error is prescribed minus measured
angle. The fixed controller holds 8 V at the hip, 7.25 V at the knee and 200 deg/s² at both.
This figure comes from a later real-time run with the saved ranges. No new search was run. Its
20 s metrics, computed by the controller at 1 kHz, agree with the table above:

| Controller | Hip RMSE (deg) | Hip TV (V/s) | Knee RMSE (deg) | Knee TV (V/s) |
|---|---|---|---|---|
| Fixed, least error | 0.0351 | 2572.6 | 0.0779 | 4506.4 |
| DFSM (both) | 0.0431 | 1567.8 | 0.0868 | 2798.5 |

About 1 % of the 1 kHz samples were not received by the recorder, so the plotted lines join
across gaps of up to 8 ms. The metrics are unaffected.

This is one waveform (WBDS01), one noise seed and one drive parameterization. It shows that
the pipeline works and the trade-off appears. It is not a statistical result.
