# Jetson 開機自動啟動

五個 systemd 單元，依相依順序把車帶到「看得到、但動不了」的狀態：

```
gbm-roscore      roscore
  └─ gbm-base    turn_on_wheeltec_robot.launch  → /odom, /PowerVoltage
  └─ gbm-aurora  aurora_slam.launch             → robot_pose（要先載圖才會發）
       └─ gbm-bridge   ros_bridge/bridge.py     → Unix socket
            └─ gbm-agent  agent/agent.py        → 遙測上傳、指令輪詢
```

安裝：`sudo bash install.sh`（在車上執行）

## 開機後**不會**自動成立的事

這些是刻意的，不是遺漏 —— 詳見各單元檔的註解。

| 事情 | 為什麼不自動 |
|---|---|
| 反向網路隧道 | 方向錯了。WSL 在 NAT 後面，車連不進去，只能由開發機主動連出來。車上也沒有外網可以自己撥出去。 |
| `capabilityEnabled` / `mappingStatus` | 這兩道是「這條路已經驗過了」的簽核。開機自動打開的閘門不是閘門。 |
| `CMD_VEL_TOPIC=/cmd_vel` | 開機一律遙測模式，底盤收不到速度指令。要讓車能動必須有人明確決定。 |
| 伺服器的 `operational_status=available` | 「現在有沒有人在旁邊」是人才知道的事。 |
| 重定位成功 | 可以自動重試，不能自動成功。圖資中心實測三次失敗一次。 |
| 車停在哪一段的起點 | 見 boot.env。可以預設、必須驗證 —— bootstrap_pose 會拒絕接受一個對不上的猜測。 |
