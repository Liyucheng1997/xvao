#!/usr/bin/env bash
# Recompute tables and figures from whatever results exist.
set -e
cd "$(dirname "$0")/../.."
PY=${PYTHON:-python}
$PY -m xv.analyze > /dev/null
$PY -m xv.motion > /dev/null
$PY -m xv.report
$PY -m xv.figures | tail -1
$PY -m xv.scenefig | tail -1
