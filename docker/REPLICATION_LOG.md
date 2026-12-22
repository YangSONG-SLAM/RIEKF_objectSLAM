---
venue: RAL
year: 2022
repo: YangSONG-SLAM__RIEKF_objectSLAM
url: https://github.com/YangSONG-SLAM/RIEKF_objectSLAM
commit: 4b77921
paper: A Right Invariant Extended Kalman Filter for Object Based SLAM
languages: MATLAB
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_trials.m, docker/merge_trials.m, docker/octave_stubs/mvnrnd.m, docker/cached/stattest.m
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: bundled (Simulation/data.mat, 0.9 MB, the paper's simulation)
demo: 50 Monte-Carlo trials of RI-EKF, Std-EKF and Ideal-EKF under GNU Octave, compared with the 30 values of Table I; then the figures of the authors' main.m
run_command: docker build -t riekf:demo . && docker run --rm riekf:demo
result: partial
result_detail: "Table I repeated in 3 batches of 50 trials: RMSE within 13.1 % and filter order as in the paper in all batches; RI-EKF NEES 0.87-1.18 (paper 1.00-1.15); default batch FAIL because 1 of 30 values (Std-EKF feature rotation NEES 4.53 vs 3.60) is 25.8 % off (limit 25 %), the other two batches PASS; YCB-Video results (Table II) not tested, code not released"
fixes: mvnrnd (Statistics Toolbox) replaced by a 2-line function; trials split over 3 processes with one seed per trial, authors' functions unchanged; main.m gets the averages from a cached stattest so that it only draws the figures
image_size: 4.29 GB
build_minutes: 1
work_minutes: 50
date: "2026-12-22"
---

## Summary

The repository has the MATLAB simulation of the paper: a right invariant EKF (RI-EKF) for SLAM with object poses, compared with a standard EKF (Std-EKF) and an Ideal-EKF that uses the ground truth in its Jacobians. The authors' filters, noise functions and metrics run unchanged in GNU Octave on the bundled data.

Three batches of 50 trials were run and compared with Table I. The paper's conclusions hold in all three: RI-EKF is more accurate than Std-EKF, and its NEES stays near 1 while the NEES of Std-EKF grows with time. All RMSE values are within 13.1 % of the paper.

The default batch prints FAIL. One of its 30 values, the feature rotation NEES of the Std-EKF baseline, is 25.8 % above the paper, and the limit written before the runs was 25 %. The other two batches print PASS.

The result is partial for two reasons: the default batch misses the criterion, and the YCB-Video experiments (Table II) cannot be repeated because their code is not released.

## Repository

- `Simulation/main.m`: entry point, 50 trials, noise of 0.1 rad and 0.1 m, figures.
- `Simulation/stattest.m`: Monte-Carlo loop with the three filters `posefeature_RIEKF.m`, `posefeature_StdEKF.m` and `posefeature_idealEKF.m`.
- `Simulation/data.mat`: ground truth, noise-free odometry and observations; 2000 steps, 6 objects, path of 200 m, as in the paper.
- `Math/`: SO(3) and SE(3) functions.
- The README says that only the simulation code is open source. The only issue (#1, open) asks how the data were made and has no answer. No licence file.

## Steps

### Pass criterion (written 2026-12-22, before the first run of the filters)

Target: Table I of the paper (simulation, 50 Monte-Carlo trials, bundled `Simulation/data.mat`), all 30 values.
Before running, the vector curves of Fig. 2 were digitised. Their time averages match Table I (feature RMSE after division by the 6 features), their last points do not. So Table I is compared with the average over the 2000 steps, although the paper's text says "in the last time step".

PASS for one batch of 50 trials needs all of:
1. the 12 RMSE values within 20 % of Table I (feature rows: code output divided by 6);
2. the 18 NEES values within 25 % of Table I;
3. RMSE order Std-EKF > RI-EKF > Ideal-EKF in the 4 RMSE rows;
4. NEES of Std-EKF larger than NEES of RI-EKF in the 6 NEES rows.

The default demo is batch 1 (seeds 1-50). Batches 2 and 3 (seeds 51-150) are repeats, judged by the same rule and all reported.

### Work done

1. The paper (arXiv 2109.05297v1) was read, and Table I was checked on the page image. The published RA-L version was not compared with the arXiv version.
2. The curves of Fig. 2 are vector graphics, so their values were read from the PDF (40 points per curve; the end of the Ideal-EKF robot rotation curve is cut by the axis). This showed how Table I is computed; see "How Table I is computed" below.
3. The criterion above was written.
4. Base Octave has no `mvnrnd`. `docker/octave_stubs/mvnrnd.m` replaces it with `randn` and `chol`. No other change was needed for the filters.
5. One trial takes about 30 s (indicative: the computer was shared with other jobs). `docker/run_trials.m` therefore calls the authors' `stattest.m` once per trial, in 3 processes, and `docker/merge_trials.m` averages the trials. Check: one call with 2 trials and two calls with 1 trial gave identical results (difference 0 in all metrics, first 200 steps).
6. A short run with 3 trials (seeds 901-903) tested the script. It printed FAIL, as expected with so few trials. The criterion was not changed.
7. Three batches of 50 trials were run: FAIL, PASS, PASS. The criterion and the default batch were kept.
8. After the runs, the 150 trials were resampled to measure the random spread (see Result).
9. Extra check, made after the batches while this pull request was prepared: the authors' `main.m` was run directly with their own `stattest.m` (50 trials in one process, `randn` state 1001, only `mvnrnd` replaced, `Simulation` on the path). It finished in about 27 minutes and saved its 11 figures. By the same rule it gives PASS (largest difference: RMSE 13.7 %, NEES 22.6 %). It is not counted as a batch, and it is not in the resampling.

Settings: 3 processes with one thread each, no GPU. The image compiles nothing.

## Result

Default demo (trials 1-50). Each cell is: ours (paper) [ours at the last step].

```
[demo] trials 1-50, 3 processes, results in /out
Trials 1-50 (m = 50), 2000 time steps

RMSE (rad, m): average over all time steps (paper Table I) [ours at the last step]
                 Std-EKF                      RI-EKF                       Ideal-EKF
RobotRotation    0.0986 (0.0919) [0.0885]     0.0865 (0.0851) [0.0740]     0.0723 (0.0719) [0.0512]
RobotPosition    0.1435 (0.1363) [0.1195]     0.1310 (0.1306) [0.1068]     0.1203 (0.1215) [0.1041]
FeatureRotation  0.0305 (0.0271) [0.0318]     0.0236 (0.0231) [0.0230]     0.0133 (0.0134) [0.0085]
FeaturePosition  0.0360 (0.0365) [0.0364]     0.0330 (0.0343) [0.0325]     0.0289 (0.0307) [0.0271]

NEES: average over all time steps (paper Table I) [ours at the last step]
                 Std-EKF                      RI-EKF                       Ideal-EKF
RobotRotation    1.7903 (1.5623) [2.2757]     1.0941 (1.0622) [1.0684]     0.9928 (0.9852) [0.8458]
RobotPosition    1.3800 (1.2711) [1.3434]     1.0054 (1.0304) [0.9990]     1.0223 (1.0560) [1.0624]
RobotPose        1.4553 (1.3435) [1.6767]     1.0565 (1.0592) [1.0256]     1.0076 (1.0279) [0.9488]
FeatureRotation  4.5286 (3.5999) [7.7278]     1.1842 (1.1539) [1.1973]     0.8880 (0.9091) [0.7753]
FeaturePosition  1.3445 (1.3457) [1.5026]     0.9671 (0.9990) [0.8760]     0.9352 (1.0378) [0.9163]
FeaturePose      2.7340 (2.3425) [4.3291]     1.0820 (1.0849) [1.0628]     0.9124 (0.9981) [0.8538]

[check 1] RMSE within 20 % of Table I: largest difference 12.4 %, 12 of 12 within: PASS
[check 2] NEES within 25 % of Table I: largest difference 25.8 %, 17 of 18 within: FAIL
[check 3] RMSE Std > RI > Ideal in all 4 rows: PASS
[check 4] NEES Std > RI in all 6 rows: PASS
[demo] RESULT: FAIL
[demo] main.m finished, figures: 11 PNG files
```

All batches, average over the 2000 steps, feature RMSE divided by 6, against Table I:

| Metric | Filter | Paper | Trials 1-50 | Trials 51-100 | Trials 101-150 |
| --- | --- | --- | --- | --- | --- |
| RMSE Robot rotation (rad) | Std-EKF | 0.0919 | 0.0986 | 0.0907 | 0.0900 |
| RMSE Robot rotation (rad) | RI-EKF | 0.0851 | 0.0865 | 0.0823 | 0.0816 |
| RMSE Robot rotation (rad) | Ideal-EKF | 0.0719 | 0.0723 | 0.0715 | 0.0710 |
| RMSE Robot position (m) | Std-EKF | 0.1363 | 0.1435 | 0.1375 | 0.1327 |
| RMSE Robot position (m) | RI-EKF | 0.1306 | 0.1310 | 0.1294 | 0.1229 |
| RMSE Robot position (m) | Ideal-EKF | 0.1215 | 0.1203 | 0.1214 | 0.1158 |
| RMSE Feature rotation (rad) | Std-EKF | 0.0271 | 0.0305 | 0.0263 | 0.0260 |
| RMSE Feature rotation (rad) | RI-EKF | 0.0231 | 0.0236 | 0.0212 | 0.0209 |
| RMSE Feature rotation (rad) | Ideal-EKF | 0.0134 | 0.0133 | 0.0131 | 0.0126 |
| RMSE Feature position (m) | Std-EKF | 0.0365 | 0.0360 | 0.0359 | 0.0325 |
| RMSE Feature position (m) | RI-EKF | 0.0343 | 0.0330 | 0.0336 | 0.0302 |
| RMSE Feature position (m) | Ideal-EKF | 0.0307 | 0.0289 | 0.0303 | 0.0267 |
| NEES Robot rotation | Std-EKF | 1.5623 | 1.7903 | 1.5206 | 1.4940 |
| NEES Robot rotation | RI-EKF | 1.0622 | 1.0941 | 0.9987 | 0.9839 |
| NEES Robot rotation | Ideal-EKF | 0.9852 | 0.9928 | 0.9755 | 0.9610 |
| NEES Robot position | Std-EKF | 1.2711 | 1.3800 | 1.2865 | 1.1926 |
| NEES Robot position | RI-EKF | 1.0304 | 1.0054 | 1.0250 | 0.9347 |
| NEES Robot position | Ideal-EKF | 1.0560 | 1.0223 | 1.0481 | 0.9510 |
| NEES Robot pose | Std-EKF | 1.3435 | 1.4553 | 1.3359 | 1.2570 |
| NEES Robot pose | RI-EKF | 1.0592 | 1.0565 | 1.0320 | 0.9587 |
| NEES Robot pose | Ideal-EKF | 1.0279 | 1.0076 | 1.0228 | 0.9527 |
| NEES Feature rotation | Std-EKF | 3.5999 | 4.5286 | 3.4074 | 3.2979 |
| NEES Feature rotation | RI-EKF | 1.1539 | 1.1842 | 0.9928 | 0.9737 |
| NEES Feature rotation | Ideal-EKF | 0.9091 | 0.8880 | 0.8782 | 0.8058 |
| NEES Feature position | Std-EKF | 1.3457 | 1.3445 | 1.3477 | 1.0791 |
| NEES Feature position | RI-EKF | 0.9990 | 0.9671 | 1.0143 | 0.8686 |
| NEES Feature position | Ideal-EKF | 1.0378 | 0.9352 | 1.0327 | 0.7835 |
| NEES Feature pose | Std-EKF | 2.3425 | 2.7340 | 2.2256 | 2.0520 |
| NEES Feature pose | RI-EKF | 1.0849 | 1.0820 | 1.0256 | 0.9267 |
| NEES Feature pose | Ideal-EKF | 0.9981 | 0.9124 | 0.9534 | 0.7963 |

| Batch | Largest RMSE difference | Largest NEES difference | Result |
| --- | --- | --- | --- |
| Trials 1-50 (default) | 12.4 % | 25.8 % | FAIL (17 of 18 NEES values within 25 %) |
| Trials 51-100 | 8.1 % | 14.0 % | PASS |
| Trials 101-150 | 13.1 % | 24.5 % | PASS |

### Random spread (analysis added after the runs, not part of the criterion)

Averages of 50 trials were drawn 2000 times from the 150 trials. All 30 values of Table I are inside the 95 % interval of these averages. For the value that failed, the interval is 2.96 to 4.74 (paper 3.60, average of our 150 trials 3.74). So the difference in the default batch is within the variation expected between batches of 50 trials.

### How Table I is computed

The paper says that Table I gives the average RMSE and NEES "in the last time step". The data do not agree with this:

| Value | Table I | Fig. 2, last point | Fig. 2, time average | Our 150 trials, last step | Our 150 trials, time average |
| --- | --- | --- | --- | --- | --- |
| NEES feature pose, Std-EKF | 2.3425 | 3.430 | 2.223 | 3.680 | 2.337 |
| RMSE feature rotation / 6, Ideal-EKF (rad) | 0.0134 | 0.0087 | 0.0137 | 0.0086 | 0.0130 |
| RMSE feature rotation / 6, RI-EKF (rad) | 0.0231 | 0.0230 | 0.0243 | 0.0213 | 0.0220 |

With our trials, 30 of the 30 values of Table I are inside the 95 % interval for the time average, and 20 of 30 for the last step. Table I therefore appears to be the average over all time steps.

The feature RMSE in the code is the square root of a sum over the 6 objects (`posefeature_MSEstd_add.m`). Fig. 2 shows this value; Table I matches it after division by 6. Both points are inferred from the numbers; the authors have not confirmed them.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/YangSONG-SLAM__RIEKF_objectSLAM.git
cd YangSONG-SLAM__RIEKF_objectSLAM
docker build -t riekf:demo .
docker run --rm riekf:demo                               # trials 1-50, about 11 minutes, prints FAIL
docker run --rm -e FIRST=51 -e LAST=100 riekf:demo       # prints PASS
docker run --rm -e FIRST=101 -e LAST=150 riekf:demo      # prints PASS
```

To keep the figures and the per-trial curves: `mkdir out && chmod a+w out`, then add `-v "$PWD/out:/out" -e OUT_DIR=/out`. The seeds are fixed, so the numbers should repeat. The exit code is 1 when the result is FAIL.

## Limitations / notes

- Table II (YCB-Video) was not tested. The code of that experiment, including the outlier removal of the "Robust" filters, is not in the repository.
- GNU Octave was used, not MATLAB. The authors give no seed, so an exact match with Table I is not possible.
- `main.m` uses `addpath('./Math/')`. The demo runs it from the output folder, so Octave prints a warning; the path is already set by the script.
- `main.m` writes "m50" in the figure names whatever number of trials is chosen with `FIRST` and `LAST`.
- `data.mat` contains other noise matrices and an identity `P0`; `main.m` overwrites them with the paper's values. Anyone who uses the data without `main.m` must do the same.
- Times are only indicative, because the computer was shared with other jobs.

## Reviewer note (2026-12-22)

- Checked against the raw logs of the three batches, of the resampling and of the split-trial check, and against Table I of the paper: all values, checks and verdicts agree (FAIL, PASS, PASS; the miss is 25.8 % against a limit of 25 %).
- The result stays `partial`: the default batch was chosen before the runs and misses the criterion, and the YCB-Video experiment is not released. The resampling analysis was made after the runs; it suggests that the miss is random spread, but it does not change the verdict.
- For the simulation, this is a close reproduction: over the 150 trials, all 30 averages are within 12 % of Table I.
