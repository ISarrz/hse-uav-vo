#!/usr/bin/env bash
# Перезапуск OpenVINS на всех полётах серии после изменения порога дальности
# точек (fi_max_dist) и повторная оценка серии.
# Использование: scripts/rerun_openvins_sim.sh [RUNS] [ПОЛЁТЫ...]   (лог: logs/rerun_openvins_sim.log)
# Если полёты не указаны, перезапускаются все; оценка всегда по всем.
set -uo pipefail
RUNS="${1:-3}"
shift || true
HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE"
export DATASET=sim CONFIG=sim
NAMES="mixed_a40_v5 forest_a40_v5 field_a40_v5 mixed_a20_v5 mixed_a80_v5 mixed_a120_v5 mixed_a40_v3 mixed_a40_v10"
TODO="${*:-$NAMES}"
log() { echo "[$(date '+%d.%m %H:%M:%S')] $*"; }

for n in $TODO; do
    log "$n: OpenVINS, $RUNS запуска"
    rm -f results/$n/runs/openvins_mono_run*
    scripts/run_repeated.sh openvins "$n" mono "$RUNS" >> "logs/sim_$n.log" 2>&1 || log "  ошибка, см. logs/sim_$n.log"
done
log "оценка"
.venv/bin/python -I scripts/evaluate.py $NAMES --dataset sim --max-speed 15 --runs --gnss-loss \
    2>&1 | grep -v -i warn > logs/sim_series_eval.txt
log "готово, сводка: logs/sim_series_eval.txt"
