#!/usr/bin/env bash
# После серии: перезапуск ORB-SLAM3 на первых полётах (их результаты были испорчены
# ошибкой в run_repeated.sh), итоговая оценка и перенос data/sim на флешку.
# Использование: scripts/finish_sim_series.sh PID_СЕРИИ
set -uo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"; cd "$HERE"
log() { echo "[$(date '+%d.%m %H:%M:%S')] $*"; }
log "жду завершения серии ($1)"
tail --pid="$1" -f /dev/null
for f in mixed_a40_v5 forest_a40_v5 field_a40_v5; do
    rm -f results/$f/runs/orbslam3_* results/$f/orbslam3_*
done
log "повторный проход серии (перезапуск ORB-SLAM3 на первых трёх полётах)"
scripts/run_sim_series.sh 3 >> logs/sim_series.log 2>&1
log "перенос data/sim на флешку"
scripts/move_to_usb.sh data/sim >> logs/move_sim.log 2>&1
log "готово"
