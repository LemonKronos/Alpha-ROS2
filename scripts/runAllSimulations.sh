#!/bin/bash
# Usage: runAllSimulations.sh [instance_count]
# Starts instances 1..N (startAllSimulations.sh), then the pipeline and trainer launches in each.
# The launches run one instance at a time, so the pipelines do not all boot at once.

SCRIPT_FOLDER="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
INSTANCE_COUNT="${1:-4}"

bash "$SCRIPT_FOLDER/startAllSimulations.sh" "$INSTANCE_COUNT"

for ((instance_id = 1; instance_id <= INSTANCE_COUNT; instance_id++)); do
  bash "$SCRIPT_FOLDER/startLaunches.sh" "$instance_id"
done
echo "[RUN ALL] Done"