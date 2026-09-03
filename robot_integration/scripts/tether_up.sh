#!/usr/bin/env bash
# 在**開發機**上執行（不是車上）：開啟給車用的外網繫留。
#
# ★ 這件事無法搬到車上自動化，原因是方向：
#     - WSL 在 NAT 後面，車主動連進來一定失敗（見 CLAUDE.md 的 ROS_IP 說明）
#     - 車上完全沒有外網，也就無從自己撥出去
#   所以必須由開發機**主動連出去**，再把 port 反向轉回車上。
#   Jetson 開機自動化做不到這一段，這不是懶得做。
#
# 冪等：兩邊都已經在跑就什麼都不做。
set -eo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
LOG_DIR="${GBM_TETHER_LOG_DIR:-/tmp/gbm-tether}"
VEHICLE=wheeltec@10.0.11.2
mkdir -p "$LOG_DIR"

proxy_listening() {
  (ss -ltn 2>/dev/null || netstat -ltn 2>/dev/null) | grep -q '127.0.0.1:8888'
}

if proxy_listening; then
  echo "proxy 已在 127.0.0.1:8888"
else
  nohup python3 "$REPO/tools/dev_tether_proxy.py" >> "$LOG_DIR/proxy.log" 2>&1 &
  disown 2>/dev/null || true
  for _ in $(seq 1 20); do
    proxy_listening && break
    sleep 0.5
  done
  proxy_listening || { echo "proxy 起不來，看 $LOG_DIR/proxy.log" >&2; exit 1; }
  echo "proxy 已啟動"
fi

if pgrep -f "ssh -N .*8888:127.0.0.1:8888 $VEHICLE" > /dev/null; then
  echo "隧道已存在"
else
  # ServerAlive*：連線悄悄死掉時要能自己收掉，不要留一條看起來還在的殭屍隧道。
  # 不要在前面加 timeout —— 那會在固定秒數後把好好的隧道砍掉。
  nohup ssh -N \
    -o ExitOnForwardFailure=yes \
    -o ServerAliveInterval=20 \
    -o ServerAliveCountMax=3 \
    -o ConnectTimeout=8 \
    -R 8888:127.0.0.1:8888 "$VEHICLE" >> "$LOG_DIR/ssh.log" 2>&1 &
  disown 2>/dev/null || true
  sleep 3
  pgrep -f "ssh -N .*8888:127.0.0.1:8888 $VEHICLE" > /dev/null \
    || { echo "隧道起不來，看 $LOG_DIR/ssh.log" >&2; exit 1; }
  echo "隧道已開"
fi

# 驗的是「車真的連得出去」，不是「程序還在」。401 代表請求已抵達 Supabase
# （只是沒帶 token），那就是通了。
code=$(ssh -o ConnectTimeout=8 "$VEHICLE" \
  'https_proxy=http://127.0.0.1:8888 curl -s -o /dev/null -w "%{http_code}" --max-time 15 \
   https://aiuajbflpwdzkaeeocab.supabase.co/functions/v1/robot-api' 2>/dev/null || echo 000)
case "$code" in
  000) echo "車連不出去（curl 失敗）。隧道在，但路不通。" >&2; exit 1 ;;
  *)   echo "車 → Supabase HTTP $code（非 000 即代表通了）" ;;
esac
