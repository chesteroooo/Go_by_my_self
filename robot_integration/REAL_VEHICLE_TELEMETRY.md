# 真車遙測（不驅動底盤）

網站上的車輛位置改由 **Aurora 的真實位姿**提供，而底盤**物理上不會動**。
這份是給「人在車旁邊」時照著跑的。

/ 這一份只涵蓋「看得到車在哪」。真正讓車走 A→B 是另一件事，需要
`mappingStatus` 簽核，不在這裡。/

---

## 為什麼不會動：兩道獨立的保險

| 保險 | 在哪一層 | 保證什麼 |
|---|---|---|
| `CMD_VEL_TOPIC` 指向沒人訂閱的 topic | 車端 | 速度指令**發得出去但沒有人收**，底盤收不到任何東西 |
| 車輛 `operational_status = 'maintenance'` | 伺服器 | 派車查詢要求 `available`，所以**連 DISPATCH 指令都不會產生** |

第二道不是多餘的。`bridge.py` 的 `_may_start()` 在 `can_drive_real_vehicle`
為 false 時**回傳 True** —— 也就是改 cmd_vel 只保證「動不了」，不保證
「不嘗試」：真車仍會去換圖、重定位。車旁沒有人時，那不該自己發生。

---

## 開始之前要成立的四件事

前兩件需要有人在車旁邊，`bridge.py` 缺任何一件都會**拒絕啟動**
（`wait_for_topics()` 的設計：topic 名字錯要吵鬧地失敗，而不是安靜地
跑一個永遠收不到位姿的迴圈）。

1. **Aurora 供電且乙太網路接上** —— `eth0` 必須 UP，`ping 192.168.11.1` 要通
2. **底盤節點在跑** —— 提供 `/odom` 與 `/PowerVoltage`
3. Aurora SLAM 節點在跑 —— 提供 `robot_pose`
4. 地圖已載入並完成重定位 —— 否則位姿不在 A–D 的座標系裡

```bash
# 1+2 檢查
ip -br addr | grep eth0            # 要看到 UP
ping -c2 192.168.11.1              # 要通
roslaunch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch   # 底盤

# 3 Aurora SLAM（若還沒跑）
source ~/aurora_ros/devel/setup.bash
roslaunch ~/Go_by_my_self/Detect/new_detect/aurora/aurora_slam.launch

# 4 載入地圖 + 重定位
~/Go_by_my_self/Detect/new_detect/aurora/aurora_map.sh load ~/maps/<地圖>.stcm
~/Go_by_my_self/Detect/new_detect/aurora/aurora_map.sh reloc
~/Go_by_my_self/Detect/new_detect/aurora/aurora_status.py   # 看 tracking 狀態

# 驗證位姿真的在動（沒有這個就不要往下走）
rostopic hz /slamware_ros_sdk_server_node/robot_pose
```

---

## 啟動（遙測，不驅動）

```bash
cd ~/Go_by_my_self/robot_integration
set -a; . ~/.config/gbm/vehicle.env; . ~/.config/gbm/token.env; set +a
export GBM_BRIDGE_SOCKET=/tmp/gbm-ros-bridge.sock
export PYTHON_AGENT_ADAPTER=real-bridge

# ★ 這一行就是「不會動」的那道保險：底盤訂閱的是 /cmd_vel，
#   指到別的地方之後，這個 bridge 送出的速度指令沒有任何人收。
export CMD_VEL_TOPIC=/gbm_telemetry_only_cmd_vel

PY=/home/wheeltec/.local/py312/bin/python3
nohup python3 ros_bridge/bridge.py >> ~/gbm-bridge.log 2>&1 &   # 系統 python：rospy 在那裡
sleep 5
nohup $PY -u agent/agent.py       >> ~/gbm-agent.log  2>&1 &
```

啟動後 log 裡**必須**看到這一行，看不到就代表保險沒生效，立刻停掉：

```
[bridge] cmd_vel is '/gbm_telemetry_only_cmd_vel', not '/cmd_vel' — this bridge CANNOT drive the base.
```

---

## 讓網站顯示真實位置

車輛還在 `maintenance` 時遙測就會上傳，網站也看得到位置；改回
`available` 只是為了讓它能接派車。**確認位置正確之前不要改回去。**

```sql
-- 確認真實遙測進來了（age 應該是個位數秒）
select round(extract(epoch from (now()-observed_at))::numeric,1) as age_s,
       connectivity, vehicle_state
from public.vehicle_state_current;

-- 位置有沒有被投影到某一段路上
select segment_id, progress, position_quality
from public.delivery_progress_current;
```

要恢復派車能力（**只有在你人在車旁、而且真的要讓它走的時候**）：

```sql
update public.vehicles set operational_status = 'available', updated_at = now()
where code = 'GBM-01';
```

---

## 回到模擬

```bash
pkill -f ros_bridge/bridge.py
MOCK_LEG_DURATION_S=10 nohup $PY -u ros_bridge/mock_bridge.py >> ~/gbm-bridge.log 2>&1 &
```

模擬 bridge 的位置是**編出來的**。網站上看到的車在動、真車停著 —— 兩者
不要混在同一次測試裡。
