#!/usr/bin/env bash
# 自動清理 logs/：每次 precland 服務啟動前執行（每次上電一次）
# 1) 刪除超過 KEEP_DAYS 天的紀錄  2) 仍超過 MAX_MB 時，從最舊的開始刪到低於上限
# 只刪 logs/ 內的一般檔案（plnd_*.csv / .xlsx / .json 等），不碰子資料夾內的校正資料
set -u
DIR="$(cd "$(dirname "$0")/.." && pwd)/logs"
KEEP_DAYS="${KEEP_DAYS:-7}"
MAX_MB="${MAX_MB:-2048}"
[ -d "$DIR" ] || exit 0
n_old=$(find "$DIR" -maxdepth 1 -type f -mtime +"$KEEP_DAYS" -print -delete | wc -l)
n_big=0
while [ "$(du -sm "$DIR" | cut -f1)" -gt "$MAX_MB" ]; do
    f=$(find "$DIR" -maxdepth 1 -type f -printf '%T@ %p\n' | sort -n | head -1 | cut -d' ' -f2-)
    [ -n "$f" ] || break
    rm -f -- "$f"; n_big=$((n_big + 1))
done
echo "logs 清理：超過 ${KEEP_DAYS} 天 ${n_old} 個、超過 ${MAX_MB} MB 再刪 ${n_big} 個，目前 $(du -sh "$DIR" | cut -f1)"
