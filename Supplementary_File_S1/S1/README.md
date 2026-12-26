# Supplementary File S1

## Bayesian range selection for dual fuzzy sliding-mode control of a lower-limb rehabilitation exoskeleton

This package contains the numerical replication, additional sensitivity studies, source data for the figures and scripts for regenerating them. The two independent joint models use a degree-based angular convention. The scripts simulate a model and must not be used to control an exoskeleton.

### Reproduce the analysis

Extract the archive into a writable folder. Run the commands below from that folder in a separate Python environment. The verified run used 64-bit Python 3.13.3 on Windows. Package versions are in `requirements.txt`. The included outputs can be read without installing anything. Running the scripts replaces those outputs in the extracted folder.

```sh
python -m pip install -r requirements.txt
python replicate.py
python angle_scale.py
python reference_test.py
python statistics_tables.py
python figures.py
python extra_figures.py
python fuzzy_diagrams.py
python verify_results.py
```

The first script simulates both full grids, exposes only the selected scores to a replay of the Bayesian search, and checks that the replay recovers the full-grid rectangles. The original sequential search was run separately for verification. The angular scale check repeats the two training grids under a second gain assumption. The script reference_test.py uses the supplied Fourier coefficients to evaluate all replay conditions. The script statistics_tables.py computes the paired estimates, confidence intervals, corrected tests and descriptive results. The three plotting scripts regenerate all eleven figures. The last plotting script also reconstructs the worked example at 10.25 s and checks both joint outputs against the saved traces. The final verification checks numerical outcomes and the structure of the results. Computation time depends on the installation. The reported trial savings refer to adaptive selection, excluding the separate exhaustive runs, test scenarios and sensitivity analyses.

The two JSON logs preserve results from running the original implementation separately. The verification script compares each pair and each tracking error in those logs with the independent calculations, including the adaptive evaluation order. The following commands reproduce the logs from the original repository revision listed on the author page. The logs are included here so that this comparison can also be made offline without that repository.

    python tune_hip_knee_smc.py --method bo --grid refined --budget 200 --output smc_bo_refined_200.json
    python tune_hip_knee_smc.py --method full-grid --grid refined --output smc_full-grid_refined.json

### Gait data and attribution

Fukuchi C, Fukuchi R, Duarte M. *A public data set of overground and treadmill walking kinematics and kinetics of healthy individuals.* Figshare, version 6, [data and metadata](https://doi.org/10.6084/m9.figshare.5722711.v6). The original data are available under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). See also [the original article](https://doi.org/10.7717/peerj.4640). No endorsement by the data providers is implied. Derived data include fitted coefficients and the two recorded grouping fields.

To check the fit from the source, obtain WBDSascii.zip and WBDSinfo.csv from the versioned data record. Supply the ZIP or the extracted `51subjs` directory along with the metadata file to the second command. The optional verify_gait_fit.py check needs only the WBDS01 comfortable-speed file or the archive.

```sh
python verify_gait_fit.py WBDSascii.zip
python reference_test.py WBDSascii.zip WBDSinfo.csv
python statistics_tables.py
python figures.py
python extra_figures.py
python fuzzy_diagrams.py
python verify_results.py
```

The analysis uses processed right sagittal hip and sign-reversed right sagittal knee curves from WBDS01–42. It fits a constant and four cosine/sine pairs at 0–99% phase. WBDS01 uses the three-decimal development coefficients. Other profiles use full precision. Slow, comfortable and fast are the source conditions. Imposed periods of 2, 2.5 and 3 seconds do not estimate individual stride duration.

### Data dictionary

| File | Contents |
| --- | --- |
| source_manifest.csv | Original filenames, SHA-256 checksums and use or reason for exclusion. Metadata and original angle files remain available from the data provider. |
| groups.csv, demographics.csv | Recorded age group and gender categories for the 41 evaluation identifiers and summary characteristics derived from WBDSinfo.csv. |
| fourier.csv | One row per joint and eligible waveform plus the development profile. Columns c0 through c8 give the constant and cosine/sine coefficients in ascending harmonic order. The fit RMSE compares the curve with 100 source angles. |
| smc_bo_refined_200.json, smc_full-grid_refined.json | Output from the original implementation. The K field in each trial corresponds to the input gain k_u in volts. |
| training_grid.csv | All 1,102 fixed training evaluations. The score is RMSE divided by the joint limit. A blank bo_order indicates that the sequential search did not evaluate this node. selected equals 1 inside the confirmed rectangle. |
| angle_scale_grid.csv, angle_scale_summary.csv | The original and alternative gain assumptions, including pass counts and minimal RMSE for 551 fixed pairs per joint. |
| angle_scale_reference.csv | Independent check of the alternative assumption with the original reference implementation. |
| selection.csv | Exhaustive counts and rectangles for three limits. Columns starting with nominal_ give the continuous match at the original limit, repeated for context. |
| evaluation.csv | WBDS01 and synthetic results at seed 7, original noise seeds 100–119 on WBDS01, and an added noise-free check (code 0). The alternative settings are reported for seed 7 only. |
| stress.csv | 360 trials crossing two joints, four controllers, three plant multipliers, three resistance levels and five noise seeds. The nominal central condition repeats 40 rows of evaluation.csv. |
| reference_test.csv | 2,910 simulations at seed 7. The 120 eligible profiles and two additional replay periods for the 41 comfortable profiles give 202 waveform–period combinations. Seven distinct controllers run at both joints for each combination. The continuously matched pair adds 82 runs. |
| condition_summary.csv | Mean, sample SD and median by condition, plus percentage change in group means. The complete cases are the same 38 individuals at all three recorded speeds. |
| paired_effects.csv | Mean paired differences, pointwise t intervals, ratios of means with 20,000 paired bootstrap draws (seed 2026), signs and exact two-sided probabilities adjusted by Holm across 12 tests. |
| group_effects.csv | Welch tests of changes from the continuous match. RMSE in millidegrees. Correction across eight comparisons. |
| power.csv | Paired t design sensitivity for 41 pairs, separate from the sign and Welch tests. |
| Four NPZ files | WBDS01 and synthetic traces at seed 7 for each joint. Load with numpy.load(filename, allow_pickle=False)["trace"]. |
| architecture.pdf, memberships.pdf, centroids.pdf | Figures 1–3. Control structure, input membership grades and output aggregation. |
| worked_sample.csv | Normalized inputs and outputs, input-side gain and thickness in Figures 2 and 3 at 10.25 s. Values were reconstructed by propagating the recorded voltage and disturbance through the nominal dynamics with the original measurement noise at seed 7. |
| search.pdf, tradeoff.pdf, profiles.pdf, timing.pdf | Figures 4–7. Grids, controller comparisons, profile changes and replay periods. |
| tracking.pdf, synthetic.pdf, voltage.pdf, parameters.pdf | Figures 8–11. Measured-gait and synthetic references, applied voltages and online settings. All figure descriptions appear in Figure_alt_text.txt. |

Trace columns, in order, are time, reference angle, minimum-error fixed angle, dual angle, dual input gain, dual layer thickness, applied fixed voltage, applied dual voltage and the signed load in the dual run. Each trace has 20,000 rows. Times use seconds, angles use degrees, voltage uses V and thickness uses degrees per second squared.

For each trial, rmse_deg scores the true angle against the prescribed reference. tv_V_s is the sum of absolute differences of successive clipped commands divided by 20 seconds. clip_samples counts commands at or beyond the voltage limit. outer_samples counts samples at or outside the robust layer. max_ratio is the maximum absolute sliding variable divided by layer thickness. peak_load_V is the maximum absolute load. peak_command_V is the maximum absolute command before clipping. peak_error_deg is the maximum absolute noise-free angle error. sat_pct gives the percentage of applied commands at either voltage limit. Gain and thickness columns give the observed extrema.

| Controller code | Parameter choice |
| --- | --- |
| fixed | 8 V and 200 deg/s², minimizing training error on each grid |
| gain | Fuzzy gain and 200 deg/s² |
| layer | 8 V and fuzzy layer thickness |
| dual | Fuzzy gain and fuzzy thickness |
| matched | Brent root at 8 V for equality of training variation. Hip 274.074 and knee 242.915 deg/s², with unrounded values used in simulation. |
| alt_fixed, alt_gain, alt_layer | Post hoc comparison. Any parameter held fixed uses 4.65 V or 425 deg/s². The alternative dual controller is identical to dual. |

The supporting implementations and sensitivity analyses were prepared with AI assistance as disclosed in the manuscript. The original study code and exact revision are identified on the separate title page for double-blind review.

### Algorithm correspondence

Algorithm 1 uses the sequential search. The original runs are retained in the two JSON logs. The function replay in replicate.py reveals one score at a time from an independently computed grid. It uses only observations available at the corresponding search step. The test script checks the two complete sequences of evaluated points.

Algorithm 2 describes one feedback simulation. The function simulate runs multiple instances in parallel. Each derivative estimate uses the old filter state. The next state may be stored immediately after computing that estimate since all other calculations at the current sample use only the saved derivative. The input multiplier in the stress analysis scales the entire held input. Only the controller sees the noisy measurements.


### Post hoc check of angular scale

The primary benchmark uses degrees, with static gains of 5.677 and 14.998 degrees per volt. The source coefficient table omits the gain units. The sensitivity analysis tests an alternative physical gain, by assuming that the same published numbers originally yielded radians. To retain degrees throughout the study, the script multiplies only the numerator coefficient in both the simulated plant and the nominal compensator by 180/π. Reference, grid, 1 ms period, noise, load and error limits remain fixed. Changing the coefficient also changes the effective feedback gain for a fixed voltage.

To reproduce the optional second implementation, run `python angle_scale_reference.py PATH_TO_ORIGINAL_CODE` with the trusted source revision on the title page. The supplied CSV allows offline verification without that dependency. Each implementation found zero passes in both grids under this alternative assumption. The two minimum hip errors were approximately 0.186 degrees. The knee minima were about 0.421 and 0.419 degrees. Individual errors differed between implementations in this high-gain case. Conclusions for that case concern pass counts and approximate minima only. There was no verified output range to take forward to online scheduling. These simulations do not measure the calibration of a physical device.
