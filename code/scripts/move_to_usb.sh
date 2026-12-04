#!/usr/bin/env bash
# Перенос папки данных на флешку: копирование, сверка по контрольным суммам,
# удаление локальной копии и симлинк на её месте.
# Использование: scripts/move_to_usb.sh data/sim [PID]  -- с PID ждёт завершения процесса
# (например, серии полётов), заранее копируя то, что уже есть.
set -euo pipefail
SRC="${1%/}"; WAIT_PID="${2:-}"
USB=/run/media/ino/b532fc2d-0fd3-4d4a-a56a-a646e1ccd766/home/zero/kurs-data
HERE="$(cd "$(dirname "$0")/.." && pwd)"; cd "$HERE"
log() { echo "[$(date '+%d.%m %H:%M:%S')] $*"; }

[ -L "$SRC" ] && { log "$SRC уже ссылка"; exit 0; }
mountpoint -q "${USB%/home/zero/kurs-data}" || udisksctl mount -b /dev/sda2
mkdir -p "$USB"

log "предварительное копирование $SRC"
rsync -a "$SRC" "$USB/"
if [ -n "$WAIT_PID" ]; then
    log "жду завершения процесса $WAIT_PID"
    tail --pid="$WAIT_PID" -f /dev/null
fi
log "докопирование"
rsync -a --delete "$SRC" "$USB/"
sync
log "сверка"
N=$(rsync -a --checksum --dry-run --itemize-changes --delete "$SRC" "$USB/" | wc -l)
if [ "$N" -ne 0 ]; then
    log "различий: $N -- локальная копия НЕ удалена"; exit 1
fi
rm -rf "$SRC"
ln -s "$USB/$(basename "$SRC")" "$SRC"
log "готово: $SRC -> $USB/$(basename "$SRC")"
