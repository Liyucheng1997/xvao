#!/usr/bin/env bash
# Copy the data snapshot to the working folders the code reads and writes (results/ and analysis/, not tracked by git).
# Existing files are overwritten, so this also undoes local changes to the tables.
set -e
cd "$(dirname "$0")"
mkdir -p results/runs/main analysis
cp data/carla/*.csv data/sim2d/*.csv results/
cp data/analysis/* analysis/
cp data/traces/*.npz results/runs/main/
echo "restored: $(ls results/*.csv | wc -l) result tables, $(ls analysis | wc -l) analysis files, $(ls results/runs/main | wc -l) traces"
