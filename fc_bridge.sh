#!/usr/bin/env bash
# 飛控 MAVLink 網路數傳：Pi 把飛控 USB 第二個序列埠（if02）轉到網路，地面站從另一台電腦連線。
# ap_precland 用第一個序列埠（if00），兩者互不干擾、不增加降落延遲。
#
# 用法：  ./fc_bridge.sh                    # 地面站用 TCP 連 <Pi IP>:5760
#         ./fc_bridge.sh 192.168.0.202      # 另外主動送 UDP 到該電腦 :14550（Mission Planner / QGC 自動連上）
# 環境變數：BRIDGE_PORT=if02|if00   TCP_PORT=5760   UDP_PORT=14550   BAUD=115200
#         BRIDGE_DEV=/dev/ttyAMA2 BAUD=921600：不用 USB，改走 Pi 另一組 UART 接飛控 TELEM1/2（README 5.3）
set -u
IFACE="${BRIDGE_PORT:-if02}"
TCP_PORT="${TCP_PORT:-5760}"
UDP_PORT="${UDP_PORT:-14550}"
BAUD="${BAUD:-115200}"
GCS_IP="${1:-}"
MAVPROXY="$(command -v mavproxy.py || echo "$HOME/.local/bin/mavproxy.py")"
STATE="$HOME/.fc_bridge"
mkdir -p "$STATE"

# 飛控重開時會先以 bootloader（*-BL_*）出現幾秒：不要開它，寫入資料可能讓飛控停在 bootloader
find_dev() {
    if [ -n "${BRIDGE_DEV:-}" ]; then [ -e "$BRIDGE_DEV" ] && echo "$BRIDGE_DEV"; return; fi
    ls /dev/serial/by-id/usb-ArduPilot_*-"$IFACE" 2>/dev/null | grep -v -- '-BL_' | head -1
}

trap 'echo "結束"; kill 0; exit 0' INT TERM
while true; do
    DEV="$(find_dev)"
    if [ -z "$DEV" ]; then
        echo "$(date +%T) 等待飛控 ${BRIDGE_DEV:-USB（$IFACE）}…"
        sleep 2
        continue
    fi
    OUTS=(--out "tcpin:0.0.0.0:$TCP_PORT")
    [ -n "$GCS_IP" ] && OUTS+=(--out "udp:$GCS_IP:$UDP_PORT")
    echo "$(date +%T) 飛控 $DEV → TCP :$TCP_PORT${GCS_IP:+，UDP $GCS_IP:$UDP_PORT}"
    # --streamrate -1：不改飛控串流頻率（由地面站自己要求）；--source-system 不設，以免和地面站衝突
    "$MAVPROXY" --master "$DEV" --baud "$BAUD" "${OUTS[@]}" --streamrate -1 \
        --daemon --non-interactive --state-basedir "$STATE" --logfile "$STATE/bridge.tlog" &
    PID=$!
    # 飛控 USB 消失（斷電 / 重開）時 MAVProxy 不會自己結束，只會一直印 no link：由這裡偵測並重啟
    while kill -0 "$PID" 2>/dev/null; do
        if [ ! -e "$DEV" ]; then
            echo "$(date +%T) 飛控 USB 消失（斷電 / 重開？），重啟 MAVProxy"
            pkill -P "$PID"; kill "$PID" 2>/dev/null
            break
        fi
        sleep 1
    done
    wait "$PID" 2>/dev/null
    echo "$(date +%T) MAVProxy 結束，2 s 後重試"
    sleep 2
done
