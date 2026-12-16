#!/usr/bin/env bash
# =============================================================================
# pc_admin.sh — 在這台 PC 上開車輛後台（魚眼、深度、雷達、俯視圖、狀態、遙控）。
#
#   bash pc_admin.sh               車上缺什麼就補（感測器 + 後台），開 tunnel、開瀏覽器
#   bash pc_admin.sh --no-sensors  只開後台，不碰感測器
#   bash pc_admin.sh --stop        停掉車上的後台（感測器保留）
#
# 後台跑在車上、只綁 127.0.0.1，這裡用 ssh tunnel 接過來（只有對外連線，WSL NAT
# 下也能用），所以車的 IP 換了也沒關係 —— `ssh car` 會自己找車。
# 瀏覽器開 http://localhost:8780/ 。Ctrl-C 關掉 tunnel（車上的後台不會停）。
#
# Env: ROBOT（預設 car）、ADMIN_PORT（預設 8780）
# =============================================================================
set -u
ROBOT=${ROBOT:-car}
PORT=${ADMIN_PORT:-8780}
REMOTE=Go_by_my_self/Detect/new_detect/admin/admin_up.sh

case "${1:-}" in
--stop) exec ssh "$ROBOT" "bash ~/$REMOTE stop" ;;
--no-sensors) START_ARGS="start --no-sensors" ;;
"") START_ARGS="start" ;;
*) sed -n 4,8p "$0"; exit 1 ;;
esac

echo "== 車上"
ssh "$ROBOT" "ADMIN_PORT=$PORT bash ~/$REMOTE $START_ARGS" || { echo "車上的後台沒起來，tunnel 不開"; exit 1; }

if ss -ltn 2>/dev/null | grep -q "127.0.0.1:$PORT "; then
    echo "本機 $PORT 已經被佔用（大概是之前開的 tunnel 還在）—— 直接用它"
else
    echo "== tunnel  localhost:$PORT → 車上 127.0.0.1:$PORT（斷線會自動重連）"
    (
        while true; do
            ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 \
                -o ServerAliveCountMax=2 -o ConnectTimeout=5 \
                -L "127.0.0.1:$PORT:127.0.0.1:$PORT" "$ROBOT" 2>/dev/null
            sleep 2
        done
    ) &
    TUN=$!
    trap 'pkill -P $TUN 2>/dev/null; kill $TUN 2>/dev/null' EXIT INT TERM
    sleep 2
fi

URL="http://localhost:$PORT/"
echo "後台：$URL"
if command -v wslview >/dev/null; then wslview "$URL" >/dev/null 2>&1
elif command -v explorer.exe >/dev/null; then explorer.exe "$URL" >/dev/null 2>&1
elif command -v xdg-open >/dev/null; then xdg-open "$URL" >/dev/null 2>&1
fi
[ -n "${TUN:-}" ] && { echo "Ctrl-C 關閉 tunnel"; wait "$TUN"; }
