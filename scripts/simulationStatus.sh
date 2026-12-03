#!/bin/bash
# Usage: simulationStatus.sh [--quiet]
# Exit code 0 when at least one instance started by the scripts is running, 1 otherwise.

SCRIPT_FOLDER="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
source "$SCRIPT_FOLDER/global.sh" || exit 1

mapfile -t running_ids < <(running_instance_ids)

if [[ ${#running_ids[@]} -eq 0 ]]; then
  [[ "${1:-}" == "--quiet" ]] || echo "[SIM STATUS] No simulation instance started by the scripts is running."
  exit 1
fi

[[ "${1:-}" == "--quiet" ]] || echo "[SIM STATUS] Running instances: ${running_ids[*]}"
exit 0