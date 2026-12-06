#!/bin/bash
# Headless next-best-view demo: one full reconstruction run per information-gain formulation.
# env: IGS (space-separated IG names), MAX_CALLS (views per run), RUN_TIMEOUT (s per run),
#      VIEWSPACE (dome_48_views.txt), RESULTS (/results)
set -u
source /ws/devel/setup.bash
D=/ws/src/rpg_ig_active_reconstruction/docker
DOM=${ROS_DOMAIN_ID:-0}
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT:-$((11300+DOM))}
export GAZEBO_MASTER_URI=http://localhost:${GAZEBO_PORT:-$((11345+DOM))}
export ROS_HOSTNAME=localhost
# "Combined" = paper's Combined VI: AverageEntropyIg (Kriegel) weight 30 + RearSideEntropyIg weight 1
IGS=${IGS:-"OcclusionAwareIg UnobservedVoxelIg RearSideVoxelIg RearSideEntropyIg ProximityCountIg VasquezGomezAreaFactorIg AverageEntropyIg Combined"}
ALL_IGS=(OcclusionAwareIg UnobservedVoxelIg RearSideVoxelIg RearSideEntropyIg ProximityCountIg VasquezGomezAreaFactorIg AverageEntropyIg)
MAX_CALLS=${MAX_CALLS:-20}   # paper: 20 iterations per trial
RUN_TIMEOUT=${RUN_TIMEOUT:-1500}
VIEWSPACE=${VIEWSPACE:-dome_48_views.txt}
RESULTS=${RESULTS:-/results}
MESH=/ws/src/rpg_ig_active_reconstruction/example/flying_gazebo_stereo_cam/model/bunny/meshes/textured_bunny_ml.dae
mkdir -p $RESULTS/logs
echo "[demo] ROS_MASTER_URI=$ROS_MASTER_URI GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI IGS=$IGS MAX_CALLS=$MAX_CALLS"
echo "[demo] host load: $(cat /proc/loadavg)"

# virtual display for gzserver's camera rendering (software GL)
Xvfb :99 -screen 0 1280x1024x24 > $RESULTS/logs/xvfb.log 2>&1 &
export DISPLAY=:99
roscore -p ${ROS_MASTER_URI##*:} > $RESULTS/logs/roscore.log 2>&1 &
ROSCORE=$!
for i in $(seq 60); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

cleanup_run() {
  [ -n "${PLAN:-}" ] && kill $PLAN 2>/dev/null
  pkill -f basic_view_planner 2>/dev/null
  [ -n "${EVAL:-}" ] && kill $EVAL 2>/dev/null
  [ -n "${LAUNCH:-}" ] && kill -INT $LAUNCH 2>/dev/null
  for i in $(seq 30); do kill -0 $LAUNCH 2>/dev/null || break; sleep 1; done
  killall -9 gzserver roslaunch 2>/dev/null
  rosnode cleanup <<< y >/dev/null 2>&1
  sleep 2
}
trap 'cleanup_run; kill $ROSCORE; exit 1' INT TERM

STATUS=PASS
for IG in $IGS; do
  echo; echo "[demo] ===== $IG ====="
  T0=$(date +%s)
  L=$RESULTS/logs/$IG
  roslaunch $D/demo.launch viewspace:=$VIEWSPACE > $L.launch.log 2>&1 &
  LAUNCH=$!
  python3 $D/eval_completeness.py --mesh $MESH --out $RESULTS/$IG.csv --label $IG > $L.eval.log 2>&1 &
  EVAL=$!
  # wait for all modules: world representation, robot interface (+gazebo), viewspace, a point cloud
  ok=0
  for i in $(seq 180); do
    if rosservice list 2>/dev/null | grep -q /world/information_gain && \
       rosservice list 2>/dev/null | grep -q /robot/retrieve_data && \
       rosservice list 2>/dev/null | grep -q /views/space; then ok=1; break; fi
    sleep 2
  done
  [ $ok = 1 ] && timeout 120 rostopic echo -n 1 /camera/points2/header > /dev/null 2>&1 || ok=0
  if [ $ok = 0 ]; then echo "[demo] $IG: modules did not come up"; tail -20 $L.launch.log; STATUS=FAIL; cleanup_run; continue; fi
  echo "[demo] modules up after $(( $(date +%s)-T0 )) s (point cloud received)"
  W=""
  for n in "${ALL_IGS[@]}"; do
    w=0.0; [ "$n" = "$IG" ] && w=1.0
    if [ "$IG" = Combined ]; then [ $n = AverageEntropyIg ] && w=30.0; [ $n = RearSideEntropyIg ] && w=1.0; fi
    W="$W,$w"
  done
  rosparam set /basic_view_planner/ig_names "[$(IFS=,; echo "${ALL_IGS[*]}")]"
  rosparam set /basic_view_planner/ig_weights "[${W#,}]"
  rosparam set /basic_view_planner/discard_visited true
  rosparam set /basic_view_planner/max_visits -1
  rosparam set /basic_view_planner/cost_weight 0.0
  rosparam set /basic_view_planner/max_calls $MAX_CALLS
  # the planner has a stdin UI: 'g' starts the procedure
  ( sleep 3; echo g; sleep 5; while pgrep -f basic_view_planner >/dev/null; do sleep 2; done ) | rosrun ig_active_reconstruction_ros basic_view_planner __name:=basic_view_planner > $L.planner.log 2>&1 &
  PLAN=$!
  done_=0
  while [ $(( $(date +%s)-T0 )) -lt $RUN_TIMEOUT ]; do
    if grep -q "Termination criteria was fulfilled" $L.planner.log; then done_=1; break; fi
    sleep 5
  done
  sleep 5
  [ $done_ = 1 ] || { echo "[demo] $IG: timeout after $RUN_TIMEOUT s"; STATUS=FAIL; }
  grep "\[eval\]" $L.eval.log
  echo "[demo] $IG: $(grep -c 'Data reception nr' $L.planner.log) data receptions, $(( $(date +%s)-T0 )) s wall, load $(cut -d' ' -f1-3 /proc/loadavg)"
  cleanup_run
done
kill $ROSCORE 2>/dev/null; pkill Xvfb

echo; echo "[demo] ===== summary: surface coverage [%] of the bunny vs. number of views (registration distance 8 mm, as in the paper) ====="
python3 - "$RESULTS" $IGS <<'PY'
import sys, csv, os
res = sys.argv[1]; igs = sys.argv[2:]; ok = True
rows = {}
for ig in igs:
    p = os.path.join(res, ig + '.csv')
    rows[ig] = list(csv.DictReader(open(p))) if os.path.exists(p) else []
n = max([len(r) for r in rows.values()] + [0])
print('%-26s' % 'views:' + ''.join('%6d' % (i + 1) for i in range(n)))
for ig in igs:
    r = rows[ig]
    print('%-26s' % ig + ''.join('%6.1f' % (100 * float(x['coverage_8mm'])) for x in r))
    if len(r) < 3 or float(r[-1]['coverage_8mm']) <= float(r[0]['coverage_8mm']):
        ok = False
print('[demo] final coverage: ' + ', '.join('%s=%.1f%%(%d views)' % (ig, 100 * float(rows[ig][-1]['coverage_8mm']), len(rows[ig])) for ig in igs if rows[ig]))
sys.exit(0 if ok else 1)
PY
[ $? = 0 ] || STATUS=FAIL
echo "[demo] RESULT: $STATUS"
