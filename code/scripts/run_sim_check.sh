#!/usr/bin/env bash
# Проверочные полёты: условия и маршруты, которых не было в основной серии и на
# которых конфигурации систем не подбирались. Все системы запускаются с теми же
# конфигурациями, что и в серии (configs/sim), без изменений.
# Использование: scripts/run_sim_check.sh [RUNS]   (лог: logs/sim_check.log)
set -uo pipefail
RUNS="${1:-3}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE"
export DATASET=sim CONFIG=sim

# имя поверхность высота_м скорость_мс ширина длина шаг
FLIGHTS=(
    "check_mixed_a60_v7   mixed  60 7 300 150 75"
    "check_forest_a30_v8  forest 30 8 150 300 50"
)
log() { echo "[$(date '+%d.%m %H:%M:%S')] $*"; }

NAMES=""
for f in "${FLIGHTS[@]}"; do
    read -r NAME SURF ALT SPEED W L S <<< "$f"
    NAMES="$NAMES $NAME"
    if [ ! -f "data/sim/$NAME/mav0/cam0/data.csv" ]; then
        log "полёт $NAME: $SURF, $ALT м, $SPEED м/с, маршрут $W x $L м через $S м"
        rm -rf "data/sim/$NAME"
        if ! scripts/run_sim.sh "$NAME" "$SURF" "$ALT" "$SPEED" --width "$W" --length "$L" --spacing "$S" > "logs/sim_$NAME.log" 2>&1; then
            log "полёт $NAME не удался, см. logs/sim_$NAME.log"
            continue
        fi
    fi
    .venv/bin/python -I scripts/euroc_to_bag.py "data/sim/$NAME" --ros1 --ros2 > /dev/null
    for sys in orbslam3:mono_inertial vins:mono_imu openvins:mono; do
        S_=${sys%%:*}; MODE=${sys##*:}
        done_runs=$(ls "results/$NAME/runs/" 2>/dev/null | grep -c "^${S_}_${MODE}.*_run[0-9]*\.tum$" || true)
        [ "$done_runs" -gt 0 ] && { log "  $S_: уже есть запуски, пропуск"; continue; }
        log "  $S_: $RUNS запуска"
        scripts/run_repeated.sh "$S_" "$NAME" "$MODE" "$RUNS" >> "logs/sim_$NAME.log" 2>&1
    done
    [ -f "results/$NAME/runs/openvins_nocalib_run1.tum" ] || scripts/run_openvins_nocalib.sh 1 "$NAME"
done

log "оценка"
.venv/bin/python -I scripts/evaluate.py $NAMES --dataset sim --max-speed 15 --runs --gnss-loss --horizontal --tag check_xy \
    2>&1 | grep -v -i warn > logs/sim_check_eval.txt
.venv/bin/python -I scripts/imu_only.py $NAMES --dataset sim --horizontal > logs/sim_check_imu_only.txt 2>&1
log "готово, сводка: logs/sim_check_eval.txt"
