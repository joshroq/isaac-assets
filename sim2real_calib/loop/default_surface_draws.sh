#!/usr/bin/env bash
# Default-parameter Isaac draws on EVERY surface, scored against all the real data each
# surface has (improvement plan A1 + A3; sim side of the v2 split, no rover).
#
# Default parameters differ between surfaces only in the floor-friction band midpoint
# (calib_params.surface_start), and light_carpet is an alias of carpet, so there are three
# distinct sim sets: concrete, carpet, padded (foam). light_carpet re-scores the carpet
# draws against its own real trials (sim_noise.py --sim-from, no Isaac).
#
#   bash loop/default_surface_draws.sh                       # ~3 h: run it detached:
#   setsid nohup bash loop/default_surface_draws.sh > /tmp/default_draws.log 2>&1 &
#   OUT=sim_runs/defaults_<stamp> bash loop/default_surface_draws.sh   # resume
#
# Every sim_noise.py call resumes: launches already on disk are skipped.
set -uo pipefail
cd "$(dirname "$0")/.."                                    # sim2real_calib/
set +u; source ../ros2env.sh; set -u                     # ROS setup reads unset vars
# own ROS domain: the sim's /cmd_vel and odometry stay away from anything else on the LAN
export ROS_DOMAIN_ID="${SIM_ROS_DOMAIN_ID:-47}"
LAUNCHES="${LAUNCHES:-10}"
IN_LAUNCH="${IN_LAUNCH:-10}"                               # concrete only (in-launch vs separate)
OUT="${OUT:-sim_runs/defaults_$(date +%Y%m%d_%H%M%S)}"
# one frozen scoring config for every surface (all sessions used the same scoring)
CONFIG=real_runs/concrete_20261111_140923_from_v1/rig/loop_config.yaml
CONCRETE=real_runs/concrete_20261111_140923_from_v1
mkdir -p "$OUT"
echo "[defaults] output $OUT  launches $LAUNCHES  ROS_DOMAIN_ID $ROS_DOMAIN_ID"

draws() {   # surface out in_launch real_dirs...
  local surface=$1 out=$2 in_launch=$3; shift 3
  echo "=== $surface: $LAUNCHES launches, $in_launch in-launch repeats -> $out"
  python3 -u loop/sim_noise.py --surface "$surface" --sets baseline --launches "$LAUNCHES" \
      --in-launch "$in_launch" --config "$CONFIG" --out "$out" --real-from "$@" \
      || echo "!!! $surface: sim_noise exited with $? (continuing)"
}

draws concrete "$OUT/concrete" "$IN_LAUNCH" "$CONCRETE/fit" "$CONCRETE/holdout"
draws carpet "$OUT/carpet" 0 \
    loop/runs/carpet_20261104_221410/iter_01/real loop/runs/carpet_20261104_221410/iter_02/real \
    loop/runs/carpet_20261103_220043/iter_01/real
draws padded "$OUT/padded" 0 loop/runs/padded_20261118_124645/iter_01/real
echo "=== light_carpet: carpet default draws vs light_carpet real trials"
python3 -u loop/sim_noise.py --surface light_carpet --sets baseline --config "$CONFIG" \
    --sim-from "$OUT/carpet" --out "$OUT/light_carpet" \
    --real-from loop/runs/light_carpet_20261119_113852/iter_01/real \
    || echo "!!! light_carpet: analysis exited with $?"
echo "[defaults] done: $OUT/<surface>/report.md"
