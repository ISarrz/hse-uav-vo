#!/usr/bin/env bash
# Вариант OpenVINS без онлайн-калибровки камеры (внутренние и внешние параметры,
# сдвиг времени зафиксированы на значениях из конфигурации) на полётах серии.
# Результат: results/<полёт>/runs/openvins_nocalib_run<k>.tum -- evaluate.py --runs
# учитывает его как отдельный метод openvins_nocalib.
# Использование: scripts/run_openvins_nocalib.sh [RUNS] [ПОЛЁТЫ...]   (лог: logs/openvins_nocalib.log)
set -uo pipefail
RUNS="${1:-1}"
shift || true
HERE="$(cd "$(dirname "$0")/.." && pwd)"
cd "$HERE"
NAMES="mixed_a40_v5 forest_a40_v5 field_a40_v5 mixed_a20_v5 mixed_a80_v5 mixed_a120_v5 mixed_a40_v3 mixed_a40_v10"
TODO="${*:-$NAMES}"
log() { echo "[$(date '+%d.%m %H:%M:%S')] $*"; }

rm -rf configs/sim_nocalib && mkdir -p configs/sim_nocalib && cp -r configs/sim/openvins configs/sim_nocalib/
sed -i -e 's/^calib_cam_extrinsics:.*/calib_cam_extrinsics: false/' \
       -e 's/^calib_cam_intrinsics:.*/calib_cam_intrinsics: false/' \
       -e 's/^calib_cam_timeoffset:.*/calib_cam_timeoffset: false/' configs/sim_nocalib/openvins/estimator_config.yaml

for n in $TODO; do
    for k in $(seq 1 "$RUNS"); do
        log "$n: OpenVINS без онлайн-калибровки, запуск $k"
        out="results/$n/nocalib"
        mkdir -p "$out" "results/$n/runs"
        DATASET=sim CONFIG=sim_nocalib OUT="$HERE/$out" scripts/run_openvins.sh "$n" mono >> logs/openvins_nocalib.log 2>&1 \
            || log "  ошибка, см. logs/openvins_nocalib.log"
        cp "$out/openvins_mono.tum" "results/$n/runs/openvins_nocalib_run$k.tum"
        cp "$out/openvins_mono_state.txt" "results/$n/runs/openvins_nocalib_run$k.state.txt"
    done
done
log "готово"
