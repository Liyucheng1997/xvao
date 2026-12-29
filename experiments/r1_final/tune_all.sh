#!/usr/bin/env bash
# Static*: hindsight-optimal fixed vantage points (2-D reference, tuning seeds 1000-1047)
set -e
cd "$(dirname "$0")/../.."
PY=${PYTHON:-python}
$PY -m xv.tune_static --variants V1,V2,V3 --routes left --cond nom --workers 18
$PY -m xv.tune_static --variants V1 --routes straight --cond nom --workers 18
$PY -m xv.tune_static --variants V1 --routes left --cond r14 --set r_uav=14 --workers 18
$PY -m xv.tune_static --variants V1 --routes left --cond v10 --set v_uav=10 --workers 18
$PY -m xv.tune_static --variants V1 --routes left --cond far --ep uav_start=60:100 --workers 18
