#!/usr/bin/env bash
# 在車上執行：sudo bash install.sh
#
# 安裝五個 systemd 單元，讓 Jetson 開機後自動把車帶到「網站看得到、但車動不了」
# 的狀態。動得了不是開機該自動成立的事 —— 見 README.md 的表格。
set -eo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "要用 sudo 跑：sudo bash $0" >&2
  exit 1
fi

HERE="$(cd "$(dirname "$0")" && pwd)"
CONFIG_DIR=/home/wheeltec/.config/gbm
BOOT_ENV="$CONFIG_DIR/boot.env"

for required in "$CONFIG_DIR/vehicle.env" "$CONFIG_DIR/token.env"; do
  if [ ! -f "$required" ]; then
    echo "缺少 $required —— 沒有身分就不要裝成開機服務。" >&2
    exit 1
  fi
done

# boot.env 說「車停在哪一段的起點」。這是實體事實，程式猜不出來，但**猜錯會被
# 抓到**：bootstrap_pose 載完圖會驗證位姿真的落在那一段起點附近，對不上就拒絕
# 啟動。所以預設值是安全的起手式，不是隱藏的假設。
if [ ! -f "$BOOT_ENV" ]; then
  cat > "$BOOT_ENV" <<'EOT'
# 車現在停在哪一段的起點。把車移到別站之後要改這裡。
#   圖資中心 → A_D（或 A_B）
#   人社二館 → B_C（或 B_A）
#   人社一館 → C_D（或 C_B）
#   行政大樓 → D_A（或 D_C）
# 猜錯不會安靜地跑下去：bridge 會載那張圖、重定位，然後驗證位姿是否真的在
# 起點附近，對不上就拒絕啟動並在 log 說出實際落在第幾公尺。
GBM_BOOT_LEG=A_D
EOT
  chown wheeltec:wheeltec "$BOOT_ENV"
  echo "已建立 $BOOT_ENV（預設 A_D＝圖資中心）"
fi

install -m 644 "$HERE"/gbm-*.service /etc/systemd/system/
systemctl daemon-reload
systemctl enable gbm-roscore gbm-base gbm-aurora gbm-bridge gbm-agent

echo
echo "已安裝並設為開機啟動。現在就啟動："
echo "  sudo systemctl start gbm-agent      # 相依的四個會被一起帶起來"
echo
echo "看狀態： systemctl status 'gbm-*' --no-pager"
echo "看 log： tail -f ~/gbm-bridge.log ~/gbm-agent.log"
echo "         journalctl -u gbm-aurora -f"
echo
echo "★ 開機後車是「看得到、動不了」的：cmd_vel 指向沒人訂閱的 topic，"
echo "  而且 manifest / legs.json 的簽核閘門維持關閉。要讓車能動請用"
echo "  scripts/start_supervised_drive.sh，那需要有人在車旁邊。"
