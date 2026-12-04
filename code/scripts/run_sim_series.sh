#!/usr/bin/env bash
# Серия полётов в симуляции: от базового случая (поля и деревья, 40 м, 5 м/с)
# меняется по одному фактору. На каждом полёте -- три системы по RUNS запусков,
# затем оценка с метрикой потери GNSS.
# Использование: scripts/run_sim_series.sh [RUNS]   (лог: logs/sim_series.log)
# Уже выполненные полёты и запуски пропускаются, поэтому скрипт можно перезапускать.
set -uo pipefail
RUNS="${1:-3}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE"
export DATASET=sim CONFIG=sim

# имя поверхность высота_м скорость_мс
FLIGHTS=(
    "mixed_a40_v5   mixed  40 5"
    "forest_a40_v5  forest 40 5"
    "field_a40_v5   field  40 5"
    "mixed_a20_v5   mixed  20 5"
    "mixed_a80_v5   mixed  80 5"
    "mixed_a120_v5  mixed 120 5"
    "mixed_a40_v3   mixed  40 3"
    "mixed_a40_v10  mixed  40 10"
)
# змейка 200 x 200 м, 5 проходов через 50 м: около 1,2 км пути
ROUTE=(--width 200 --length 200 --spacing 50)

log() { echo "[$(date '+%d.%m %H:%M:%S')] $*"; }

for f in "${FLIGHTS[@]}"; do
    read -r NAME SURF ALT SPEED <<< "$f"
    if [ ! -f "data/sim/$NAME/mav0/cam0/data.csv" ]; then
        log "полёт $NAME: $SURF, $ALT м, $SPEED м/с"
        rm -rf "data/sim/$NAME"
        if ! scripts/run_sim.sh "$NAME" "$SURF" "$ALT" "$SPEED" "${ROUTE[@]}" > "logs/sim_$NAME.log" 2>&1; then
            log "полёт $NAME не удался, см. logs/sim_$NAME.log и data/sim/$NAME/mission.log"
            continue
        fi
    fi
    .venv/bin/python -I scripts/euroc_to_bag.py "data/sim/$NAME" --ros1 --ros2 > /dev/null
    for sys in orbslam3:mono_inertial vins:mono_imu openvins:mono; do
        S=${sys%%:*}; MODE=${sys##*:}
        done_runs=$(ls "results/$NAME/runs/" 2>/dev/null | grep -c "^${S}_${MODE}.*_run[0-9]*\.tum$" || true)
        [ "$done_runs" -gt 0 ] && { log "  $S: уже есть запуски, пропуск"; continue; }
        log "  $S: $RUNS запуска"
        scripts/run_repeated.sh "$S" "$NAME" "$MODE" "$RUNS" >> "logs/sim_$NAME.log" 2>&1
    done
done

log "оценка"
NAMES=$(for f in "${FLIGHTS[@]}"; do read -r n _ <<< "$f"; [ -d "results/$n/runs" ] && echo "$n"; done)
.venv/bin/python -I scripts/evaluate.py $NAMES --dataset sim --max-speed 15 --runs --gnss-loss \
    2>&1 | grep -v -i warn > logs/sim_series_eval.txt
log "готово, сводка: logs/sim_series_eval.txt"
