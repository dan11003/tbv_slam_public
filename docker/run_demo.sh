#!/bin/bash
# Headless TBV Radar SLAM demo on Oxford Radar RobotCar 2019-01-10-12-32-52 (paper Tab. I/II, first column).
#  1. CFEAR-3 radar odometry over the whole bag -> constraint graph (upstream script
#     tbv_slam/script/oxford/training/precompute_odometry_oxford, which then calls run_eval.sh
#     with par_oxford_tbv_8.csv = TBV SLAM-8 loop closure + pose-graph optimisation, tbv_slam_offline)
#  2. KITTI-style evaluation (eval_odom.py, called by the upstream scripts) + evaluation/1_baseline.py table
#  3. Compare ATE / drift with the paper's published numbers (evaluation/data/oxford_all_tbv_model_8)
# Env: REUSE_ODOM=1 skips step 1 if a constraint graph already exists in $BAG_LOCATION/TBV_Eval.
set -u
SEQ=2019-01-10-12-32-52-radar-oxford-10k
BAG=${BAG_LOCATION}/oxford-eval-sequences/${SEQ}/radar/${SEQ}.bag
source /root/tbv_ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11537}
PORT=${ROS_MASTER_URI##*:}
if [ ! -f "$BAG" ]; then echo "[demo] missing bag $BAG"; echo "[demo] RESULT: FAIL"; exit 1; fi
echo "[demo] bag: $(ls -la $BAG)"

roscore -p "$PORT" > /tmp/roscore.log 2>&1 &
for i in $(seq 30); do rosparam list >/dev/null 2>&1 && break; sleep 1; done
echo "[demo] roscore up on $ROS_MASTER_URI"

# headless: the upstream scripts start rviz via 'roslaunch ... vis.launch &'; replace roslaunch by a no-op
mkdir -p /tmp/shim && printf '#!/bin/sh\necho "[demo] skipping roslaunch $* (headless)"\n' > /tmp/shim/roslaunch && chmod +x /tmp/shim/roslaunch
export PATH=/tmp/shim:$PATH

TBV_DIR=$(rospack find tbv_slam)
GRAPH=${BAG_LOCATION}/TBV_Eval/oxford/${SEQ}/est/simple_graph.sgh
T0=$(date +%s)
if [ "${REUSE_ODOM:-0}" = "1" ] && [ -f "$GRAPH" ]; then
  echo "[demo] step 1: reusing precomputed CFEAR-3 odometry graph $GRAPH"
else
  echo "[demo] step 1: CFEAR-3 odometry over the bag (upstream training/precompute_odometry_oxford)"
  cd $TBV_DIR/script/oxford/training && ./precompute_odometry_oxford
fi
T1=$(date +%s)
echo "[demo] step 1 wall time: $((T1-T0)) s"
echo "[demo] step 2: TBV SLAM-8 loop closure + pose graph (upstream tbv_eval/run_eval_oxford_tbv8.sh)"
cd $TBV_DIR/script/oxford/tbv_eval && ./run_eval_oxford_tbv8.sh
T2=$(date +%s)
echo "[demo] step 2 wall time: $((T2-T1)) s"

OUT=$(ls -d ${BAG_LOCATION}/TBV_Eval/oxford_tbv_model_8_* 2>/dev/null | sort | tail -1)
echo "[demo] experiment dir: $OUT"
if [ -z "$OUT" ] || ! ls $OUT/*slam_eval.csv >/dev/null 2>&1; then
  echo "[demo] no slam_eval.csv produced"; chown -R --reference=${BAG_LOCATION} ${BAG_LOCATION}/TBV_Eval; kill %1; echo "[demo] RESULT: FAIL"; exit 1; fi
cd /root/tbv_ws/src/tbv_slam_public/evaluation/1_baseline && python3 1_baseline.py --full_path True --dir $OUT 2>&1 | grep -v Warning
cat $OUT/output/baseline/table.txt | sed -n '1,/LATEX/p'
cd /root/tbv_ws/src/tbv_slam_public/evaluation/2_plot_trajectory && python3 2_plot_trajectory.py --full_path True --dir $OUT >/dev/null 2>&1 && echo "[demo] trajectory plots in $OUT/output/plot_trajectory"
grep -iE "loop|true|false|positive" $OUT/job_0/loop/result.txt 2>/dev/null | head -20

python3 - "$OUT" <<'PY'
import sys, glob, pandas as pd
out = sys.argv[1]
s = pd.read_csv(glob.glob(out+"/*slam_eval.csv")[0], skipinitialspace=True).iloc[0]
o = pd.read_csv(glob.glob(out+"/*odometry_eval.csv")[0], skipinitialspace=True).iloc[0]
ref = {"TBV SLAM-8": (1.17, 0.35, 4.07), "CFEAR-3": (1.20, 0.36, 7.29)}
print("[demo] Oxford 10-12-32        drift[%]  rot[deg/100m]  ATE[m]   (paper drift/rot/ATE)")
for name, r in (("TBV SLAM-8", s), ("CFEAR-3", o)):
    p = ref[name]
    print("[demo] %-22s %8.2f  %13.2f  %6.2f   (%.2f / %.2f / %.2f)" % (name, r["Trans.err.(%)"], r["Rot.err.(deg/100m)"], r["ATE(m)"], *p))
ok = s["ATE(m)"] < o["ATE(m)"] and s["ATE(m)"] < 1.5 * ref["TBV SLAM-8"][2]
print("[demo] criterion: TBV ATE < CFEAR ATE and TBV ATE < 1.5 x paper (%.2f m)" % (1.5*ref["TBV SLAM-8"][2]))
print("[demo] RESULT: " + ("PASS" if ok else "FAIL"))
PY
chown -R --reference=${BAG_LOCATION} ${BAG_LOCATION}/TBV_Eval 2>/dev/null  # results owned by the host user
kill %1 2>/dev/null; wait 2>/dev/null
