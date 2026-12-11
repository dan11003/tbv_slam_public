---
venue: RAL
year: 2023
repo: dan11003__tbv_slam_public
url: https://github.com/dan11003/tbv_slam_public
commit: 90f17c5
paper: TBV Radar SLAM – Trust but Verify Loop Candidates
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: Dockerfile broken (Ceres tarball URL ceres-solver.org/ceres-solver-2.1.0.tar.gz returns 404; workspace built at run time, interactive/rviz)
replication_files: docker/Dockerfile.demo, docker/Dockerfile.demo.dockerignore, docker/run_demo.sh
base_image: ros:noetic-perception
gpu_required: "no"
data: downloaded authors' processed Oxford Radar RobotCar bag 2019-01-10-12-32-52 (13 GB, public Google Drive via gdown, no login)
demo: CFEAR-3 radar odometry over the full Oxford 10-12-32 bag, then TBV SLAM-8 loop verification + pose-graph optimisation, KITTI/ATE evaluation vs paper table
run_command: docker build --progress=plain -f docker/Dockerfile.demo -t osrr/dan11003__tbv_slam_public:demo . && docker run --rm --name osrr_tbv -e ROS_DOMAIN_ID=237 -e ROS_MASTER_URI=http://localhost:11537 -v $BAG_LOCATION:/BAG_LOCATION osrr/dan11003__tbv_slam_public:demo
result: success
result_detail: "Oxford 10-12-32: TBV SLAM-8 ATE 4.08 m, drift 1.17%/0.35 deg/100m (paper 4.07 m, 1.17/0.35); CFEAR-3 ATE 7.29 m, 1.20/0.36 (paper identical); 833 loops, 91.8% correct (identical to authors' run)"
fixes: Ceres 2.1.0 from GitHub tag tarball (ceres-solver.org 404); pinned py3.8 pip versions; matplotlib 3.5.3 (vis_loops.py uses fig.gca(projection='3d'), removed in 3.6); workspace built in image with catkin -j3; roslaunch shim to skip rviz (headless); roscore on port 11537
image_size: 4.8 GB
build_minutes: 10
work_minutes: 65
date: "2026-12-06"
---

## Summary

TBV Radar SLAM builds and runs headless, CPU-only, in a ROS Noetic Docker image. It ran on the authors' processed
Oxford Radar RobotCar bag `2019-01-10-12-32-52-radar-oxford-10k.bag`. Gdown downloaded the 13 GB bag from the public Google
Drive folder without a login. The demo runs the upstream scripts unmodified: CFEAR-3 odometry
(`precompute_odometry_oxford`), then TBV SLAM-8 (`run_eval_oxford_tbv8.sh` -> `tbv_slam_offline` with the shipped
`tbv_model_8.txt` classifier), then the upstream evaluation (`eval_odom.py`, `LoopClosureEval.py`, `evaluation/1_baseline.py`,
`2_plot_trajectory.py`). The results reproduce the paper's column for this sequence to within 0.01 m:
TBV SLAM-8 ATE 4.08 m (paper 4.07 m) against CFEAR-3 odometry alone at 7.29 m (paper 7.29 m). Drift is identical. The loop-closure statistics
match the authors' bundled run exactly.

## Repository

- Catkin workspace with 5 packages: `cfear_radarodometry` (CFEAR odometry), `coral_alignment_quality` (CorAl
  introspection, embeds Python/sklearn through pybind11), `place_recognition_radar` (Scan Context, loop evaluation),
  `radar_kitti_benchmark` (package `kitti-odom-eval`), `tbv_slam` (SLAM nodes, scripts, parameter CSVs, trained
  logistic-regression coefficients in `model_parameters/`).
- `evaluation/` holds table/figure scripts and the authors' results for the 8 Oxford sequences
  (`evaluation/data/oxford_all_tbv_model_8`).
- Upstream Docker: `tbv_slam/docker/Dockerfile` + `run_docker.sh` (interactive, X11, workspace bind-mounted and built
  by hand inside the container).
- No neural networks. The verification classifier is a 3-feature logistic regression with shipped coefficients, and the demo loads it without training.

## Steps

1. Read the README. The paper-faithful path is "advanced usage": precompute odometry into a constraint graph, then run
   `tbv_slam_offline` through `run_eval.sh` with `par_oxford_tbv_8.csv`. The "quick demo" `tbv_slam_online` is documented
   as less accurate, so I did not use it.
2. Listed the Drive folder with `gdown --json --no-cookies` and found the bag id `11Tvjbl9edo9dlJFm_PWezegivrx9xodd`. Downloaded it
   (13.0 GB, ~30 min, no login) into `$BAG_LOCATION/oxford-eval-sequences/<SEQ>/radar/`.
3. Upstream Dockerfile: its `wget ceres-solver.org/ceres-solver-2.1.0.tar.gz` now fails (`HTTP/1.1 404 Not Found`, wget
   exit 8 in my first build attempt). It also uses `make -j8`. I did not change it and wrote `docker/Dockerfile.demo` with the same
   stack: ros:noetic-perception, the same apt packages, Ceres 2.1.0 from the GitHub tag tarball (`-j3`), and pinned pip packages
   (numpy 1.24.4, scikit-learn 1.3.2, seaborn 0.12.2, pandas 2.0.3, scipy 1.10.1). The workspace builds in the image
   with `catkin build -j3` (Release). The full build took ~8 min: Ceres 3.2 min, catkin 3.7 min. All 6 packages finished, with only CMake warnings.
4. Wrote `docker/run_demo.sh`. It starts roscore on 11537 and puts a `roslaunch` no-op shim on PATH, because the upstream scripts start
   rviz with `roslaunch ... vis.launch &`. It then runs the upstream scripts and compares with the paper.
5. First run: odometry finished (8617 frames, ~49 Hz). But I had assumed `precompute_odometry_oxford` also launches
   TBV, and it does not, so there was no SLAM output (`[demo] RESULT: FAIL`). I fixed the demo to call
   `tbv_eval/run_eval_oxford_tbv8.sh` next and added `REUSE_ODOM=1`.
6. Second run (reusing the odometry): SLAM and ATE were fine, but `LoopClosureEval.py` crashed:
   `TypeError: gca() got an unexpected keyword argument 'projection'` (vis_loops.py:55, matplotlib 3.7). I pinned
   matplotlib 3.5.3 and rebuilt.
7. Final clean end-to-end run (outputs deleted first) with the rebuilt image: PASS, with loop result.txt produced.

## Result

Final run (host load average 12.5 at start, 11.0 at end; other replications were running in parallel):

```
[demo] step 1: CFEAR-3 odometry over the bag (upstream training/precompute_odometry_oxford)
[demo] skipping roslaunch cfear_radarodometry vis.launch (headless)
[demo] step 1 wall time: 241 s
[demo] step 2: TBV SLAM-8 loop closure + pose graph (upstream tbv_eval/run_eval_oxford_tbv8.sh)
Actual Loops 833
 nr loops, 833
 correct_loop_ratio [%], 91.837
[demo] step 2 wall time: 157 s
│ method     │ 10-12-32   │          (Odometry error transl[%]/rot[deg/100m])
│ TBV SLAM-6 │ 1.17/0.35  │
│ cfear-3    │ 1.20/0.36  │
│ method     │   10-12-32 │          (ATE-RMSE [m])
│ TBV SLAM-6 │       4.08 │
│ cfear-3    │       7.29 │
│ method     │   10-12-32 │          (RPE-RMSE [cm])
│ TBV SLAM-6 │       9    │
│ cfear-3    │       6.72 │
[demo] Oxford 10-12-32        drift[%]  rot[deg/100m]  ATE[m]   (paper drift/rot/ATE)
[demo] TBV SLAM-8                 1.17           0.35    4.08   (1.17 / 0.35 / 4.07)
[demo] CFEAR-3                    1.20           0.36    7.29   (1.20 / 0.36 / 7.29)
[demo] criterion: TBV ATE < CFEAR ATE and TBV ATE < 1.5 x paper (6.11 m)
[demo] RESULT: PASS
```

The reference values come from the authors' `evaluation/data/oxford_all_tbv_model_8/output/baseline/table.txt`:
TBV SLAM-8 1.17/0.35, ATE 4.07, RPE 9.00 cm; cfear-3 1.20/0.36, ATE 7.29, RPE 6.72 cm. The loop-closure `result.txt`
matches the authors' job_0 exactly: 833 loops, 765 correct, 91.837%, test precision 98.571%, test recall 83.636%, and
logistic coefficients equal to 6 decimals.
Timing: CFEAR-3 odometry ran at ~45-49 Hz (17.7 ms mean registration). Loop verification took 7.8 ms/candidate (2266 candidates), and
pose-graph optimisation took 0.57 s.
Outputs (PR/ROC curves, trajectory PDFs, loops_2d/3d PDFs) are written to
`$BAG_LOCATION/TBV_Eval/oxford_tbv_model_8_<date>/`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/dan11003__tbv_slam_public.git
cd dan11003__tbv_slam_public
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/dan11003__tbv_slam_public:demo .
export BAG_LOCATION=/path/to/data
# bag (13 GB, no login):
gdown 11Tvjbl9edo9dlJFm_PWezegivrx9xodd -O $BAG_LOCATION/oxford-eval-sequences/2019-01-10-12-32-52-radar-oxford-10k/radar/2019-01-10-12-32-52-radar-oxford-10k.bag
docker run --rm --name osrr_tbv -e ROS_DOMAIN_ID=237 -e ROS_MASTER_URI=http://localhost:11537 \
  -v $BAG_LOCATION:/BAG_LOCATION osrr/dan11003__tbv_slam_public:demo
# add -e REUSE_ODOM=1 to skip the 4-min odometry step on re-runs
```

## Limitations / notes

- Only 1 of the paper's 8 Oxford sequences was run, the one the README names. The other bags are in the same Drive
  folder and are also ~13 GB each. The image size is above the brief's < 2 GB sample guideline, as requested for this task.
- The CPU-only path is the native path: the repo has no GPU code. The GPU was down on the host anyway.
- `par_oxford_tbv_8.csv` labels the method "TBV SLAM-6" in the CSV/table, but it loads `tbv_model_8.txt` (TBV SLAM-8). This is cosmetic.
- The upstream `tbv_slam/docker/Dockerfile` was not built as-is: it fails at the dead Ceres URL. It is left untouched.
- The online "quick demo" (`run_tbv_simple.sh`, `tbv_slam_online`) was not exercised, because it needs rviz and the README says
  it deviates from the published numbers.
- The container writes results as root. The demo chowns `$BAG_LOCATION/TBV_Eval` to the owner of the bind-mount directory at the end.
