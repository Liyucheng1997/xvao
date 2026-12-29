#!/usr/bin/env bash
# Dense runs of the 2-D reference (same world model, policies, traffic and seeds as CARLA-Air).
set -e
cd "$(dirname "$0")/../.."
PY=${PYTHON:-python}
R=experiments/r1_final/results
W=${WORKERS:-16}
$PY -m xv.eval2d --variants V1,V2,V3 --routes left --seeds 0-149 --methods MAIN --workers $W --out $R/main_2d.csv
$PY -m xv.eval2d --variants V1 --routes left,straight --seeds 0-149 --methods INTENT --workers $W --out $R/intent_2d.csv
$PY -m xv.eval2d --variants V3 --routes left --seeds 0-149 --methods "Ego-only,X-VAO,Full-info,ABL" --workers $W --out $R/abl_2d.csv
rm -f $R/shift_2d.csv $R/sweep_2d.csv
$PY -m xv.eval2d --variants V1 --seeds 0-149 --methods SHIFT --set r_uav=14 --tag r14 --workers $W --out $R/shift_2d.csv --append
$PY -m xv.eval2d --variants V1 --seeds 0-149 --methods SHIFT --set v_uav=10 --tag v10 --workers $W --out $R/shift_2d.csv --append
$PY -m xv.eval2d --variants V1 --seeds 0-149 --methods SHIFT --ep uav_start=60:100 --tag far --workers $W --out $R/shift_2d.csv --append
# regime sweeps (no tuned baseline): UAV footprint, UAV speed, traffic density, UAV start distance
S="Ego-only,CZ-next,Scene-IG,Lane-IG,X-VAO,Full-info"
$PY -m xv.eval2d --variants V1 --seeds 0-59 --methods "$S" --tag nom --workers $W --out $R/sweep_2d.csv --append
for r in 10 14 18 26 30 38; do
  $PY -m xv.eval2d --variants V1 --seeds 0-59 --methods "$S" --set r_uav=$r --tag r$r --workers $W --out $R/sweep_2d.csv --append
done
for v in 6 10 20; do
  $PY -m xv.eval2d --variants V1 --seeds 0-59 --methods "$S" --set v_uav=$v --tag v$v --workers $W --out $R/sweep_2d.csv --append
done
for p in 0 0.25 0.75 1; do
  $PY -m xv.eval2d --variants V1 --seeds 0-59 --methods "$S" --ep p_traffic=$p --tag p$p --workers $W --out $R/sweep_2d.csv --append
done
for d in 30:50 60:100 100:140; do
  $PY -m xv.eval2d --variants V1 --seeds 0-59 --methods "$S" --ep uav_start=$d --tag d${d%%:*} --workers $W --out $R/sweep_2d.csv --append
done
# upper end of the footprint (R1 follow-up): does hovering over the junction centre suffice with a wide camera?
# r = 42 m is an 80 deg camera at 50 m. Summary: data/analysis/footprint_2d.csv
rm -f $R/footprint_2d.csv
for r in 22 30 38 42 50; do
  $PY -m xv.eval2d --variants V1,V2,V3 --routes left --seeds 0-59 --methods "Ego-only,Hover-center,CZ-next,Lane-IG,X-VAO,Full-info" --set r_uav=$r --tag r$r --workers $W --out $R/footprint_2d.csv --append
done
echo ALL-2D-DONE
