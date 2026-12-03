#!/bin/bash
# Usage: stopAllSimulations.sh [instance_count]

SCRIPT_FOLDER="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
INSTANCE_COUNT="${1:-4}"

for ((instance_id = 1; instance_id <= INSTANCE_COUNT; instance_id++)); do
  SIM_INSTANCE_ID="$instance_id" bash "$SCRIPT_FOLDER/stopSimulation.sh"
done