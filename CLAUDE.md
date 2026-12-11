# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Goal — Visual-SLAM Autonomous Driving

The end goal is **autonomous driving of the car**, using the **SLAMTEC Aurora S** visual SLAM as
the **primary localization for almost the entire route**. How to run it lives in
`Detect/new_detect/aurora/aurora_slam.launch` (see "Aurora S Visual SLAM" under Running the System).

**Aurora hardware:** connects to the PC over **Ethernet at `192.168.11.1`** (data); USB-C is
**power-only** (USB PD). Mounted at the **front of the car, laterally centred,
0.15 m forward of `base_link`**.

**Aurora mount & depth FOV — measured 2026-11-27** by RANSAC-fitting the ground plane from
`/aurora/rect/points` (3 consecutive frames, agreeing to ±0.01 m / ±0.4°). These supersede the
earlier unverified "~0.45 m high" figure:

| | Measured |
|---|---|
| Height above ground | **0.73 m** (0.727–0.737) |
| Pitch | **+2.7° down** — effectively level |
| Roll | **−2.0°** (consistent across frames, not noise) |
| Depth FOV | **133.2° H × 100.5° V** (−44.2° up … +56.3° down) |
| Ground first visible at | **0.44 m** ahead; lower 46% of the frame is floor, plane-fit inliers ~51% |

**Leave the Aurora level — do not tilt it down.** The down-tilt argument applies to the D435i
(58° vertical FOV: level ⇒ ground only from 1.02 m, at a grazing incidence). With 100.5° vertical
the Aurora already sees ground from 0.44 m with a well-conditioned plane fit, and at 1.5 m ahead
it covers ground-to-2.19 m (a whole person fits). Tilting down would also rob visual SLAM of the
distant features it needs, which live in the upper frame.

🔴 **The depth is a wide-angle projection, not a pinhole.** Never reproject it yourself — use
`DEPTHCAM_FRAME_TYPE_POINT3D` (metric XYZ per pixel). Edge pixels are geometrically unreliable:
the centre row's azimuth runs `-45 -62 -52 -35 -7 +25 +46 +58 +66` left→right — **non-monotonic at
the left edge**. Crop obstacle reasoning to roughly the central ±30°.

**Deployment environment & the localization challenge:** the route includes one stretch that is
**open and straight** — paved with **red + grey brick**, flanked by **grass on both sides**, with
**trees on the left** and **buildings on the right**. This open, self-similar corridor is expected
to be **hard for pure visual SLAM to localize** in (few close, stable features).

**Plan — segmentation-assisted localization:** use **segmentation** (red/grey-brick road vs
grass/trees/buildings) to compensate where visual SLAM degrades on that open straight path — keep
the car centred on the segmented road and constrain heading so lateral/heading drift is corrected
even when the SLAM pose is weak. This builds on the existing floor-segmentation work
(`ros_detect_dual.py`, `collect_floor_dataset.py`).

## Current Focus — Delivery Site + Map Automation (as of 2026-08-26)

**The TANET paper is finished.** Current work is:

1. A **pickup / delivery website**
2. **Automating the map** the robot drives

**Everything runs on the Jetson** — `wheeltec@10.0.11.2`, ARM64 `5.10.216-tegra`, ROS Noetic at
`/opt/ros/noetic`. The PC runs nothing; it is used **only for remote development over SSH**. This
supersedes the off-board split described under Architecture below, where the PC ran the perception
nodes and published `/cmd_vel` back to the robot.

**Networking consequence:** every connection the PC makes is now outbound (ssh, git, web), so WSL
stays in **NAT mode** — see the `ROS_IP` note under Environment Setup. Mirrored networking is only
needed when the robot must connect back *into* WSL, which this architecture never does.

## Completed — TANET 2026 Paper (deadline was 2026-08-15)

Kept for context; the code and datasets it describes are still in the repo.

**Read `paper/PLAN.md` before working on anything paper-related — it is the single source of
truth for the plan, schedule, and experiment design.** Summary (main line revised 2026-07-29):
geometric sensors (depth, lidar, the closed-set `best.pt` segmenter) **fail silently** on
object classes they were never trained on — a cardboard box gets confidently labelled `road`.
An **event-triggered VLM** acts as a semantic supervision layer that answers what the obstacle
is, whether the vehicle can pass, and whether it must alert an operator, emitting a
human-readable text rationale (explainable-AI angle). Output is a **three-level action
decision**: L0 pass / L1 self-bypass / L2 stop and report. (The L1 executor
`ros_test_bypass.py` was removed from the repo in commit `385f3a2`; recover it with
`git show 385f3a2^:Detect/new_detect/ros_test_bypass.py` if the closed-loop demo needs it.) Cheap signals
(segmentation coverage, depth) run continuously and only *trigger* the VLM — the trigger
argument is **cost, not accuracy**: VLM inference takes hundreds of ms to seconds, the camera
runs at 30 fps. The VLM executes off-vehicle via a **public-cloud API** — the only offload tier actually
implemented and measured. The 5G-private-network relay and on-vehicle local inference are
**design and future work only** and must never be written up as completed experiments.

Main result = a five-rung baseline ladder on **seen vs unseen** obstacle classes: C1 segmentation
→ C2 depth → C3 depth+height rule → **C4 COCO detector + class→level lookup** → C5 VLM.
The thesis lives at the **decision layer, not the detection layer** — "only a VLM can see unseen
objects" is false (open-vocabulary detectors can) and must not be claimed. What no other method
does is emit a handling level plus an auditable rationale without pre-enumerating the classes,
and judge object *state* (dry vs wet cement, shallow vs deep water) rather than class. Submitted under **TANET Topic 1 (AI)**, not Topic 3 (networking) — the
networking side is only latency measurement and would read as thin there. TANET is chosen over
TAAI because its notification (by 2026-09-15) lands before a 2026-10-14 graduate-application
deadline.

**Superseded:** the earlier QCS6490 / SLAM-degradation-detection line is dropped — the QCS6490
is unavailable, and ORB-feature thresholds and map geofencing are cheap baselines that make
"VLM detects SLAM degradation" hard to defend. Aurora S is **functional** (merely powered off);
it is not required for the main experiments but is useful for demo-video recording.

## Environment Setup

ROS Noetic must be sourced before running any ROS nodes:
```bash
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://10.0.11.2:11311
export ROS_IP=$(ip route get 10.0.11.2 | grep -oP 'src \K\S+')   # derive it; never hardcode
```

**Do not hardcode `ROS_IP`.** It must be an address *this* machine actually owns and that the robot
can reach back on. The old `10.0.11.3` was one DHCP lease of the PC's USB NIC; the card in use as of
2026-08-26 gets `10.0.11.7`, and DHCP can move it again — so the literal value is wrong more often
than it is right.

Also note that under **WSL NAT** the WSL guest owns *neither* address (it owns `172.27.x.x`;
`10.0.11.x` belongs to Windows). Robot-initiated connections therefore cannot reach nodes running
inside WSL, which breaks PC-published topics such as `/cmd_vel`. This only matters if you go back to
running ROS nodes on the PC — the current architecture runs them on the Jetson, where it is a
non-issue. Mirrored networking does not fix it over the USB RNDIS dongle either (the interface gets
the address and route but ARP never resolves); use a normal Wi-Fi/Ethernet adapter for the robot LAN
if that path is ever needed.

Install Python dependencies:
```bash
pip3 install pupil-apriltags opencv-python PyYAML numpy
sudo apt install ros-noetic-cv-bridge ros-noetic-vision-opencv -y
```

## Repository Structure

```
Go_by_my_self/
├── calibration/                        # 攝影機校正工具 (僅 old_detect 需要)
│   ├── capture_chessboard_images.py    # 拍攝棋盤格校正影像
│   └── calibrate_from_images.py        # 計算內參，輸出 Detect/old_detect/calib_result.yaml
├── Detect/
│   ├── apriltag_setting/               # AprilTag pair 核心演算法 (共用模組)
│   │   ├── pair_detector_setting.py    # PairDetector：偵測 tag pair、方向、穩定度
│   │   └── pair_detector_balance.py    # 延伸：帶 depth_diff 的 BalancePairDetector
│   ├── old_detect/                     # 攝影機在車上 (ROS topic 傳影像)
│   │   ├── calib_result.yaml           # 攝影機內參 (old_detect 專用)
│   │   ├── ros_detect.py               # 接收 /usb_cam/image_raw，發布 /target_info
│   │   └── ros_move_follow_tag.py      # 依 /target_info 跟隨 tag (PID)
│   └── new_detect/                     # RealSense D435i 直接連電腦
│       ├── ros_detect_apriltag.py      # IR 串流 AprilTag 偵測，發布 /target_info
│       ├── ros_detect_dual.py          # IR(AprilTag)+Color(best.pt 路面分割) 雙串流＋車道置中
│       ├── ros_move_pair_task.py       # 去程+回程任務控制器 (鍵盤 e-stop，內含 RouteMap)
│       ├── ros_move_turn_right.py      # 右轉任務：0_2 正上方停車→右轉90°→停在 0_4 前
│       ├── ros_teleop_panel.py         # 遙控面板 → /cmd_vel (預設彈出視窗；--web 瀏覽器 :8765)
│       ├── route_map.yaml              # 路線地圖設定
│       ├── aurora/                     # Aurora S 視覺 SLAM 工具（皆獨立、無相依）
│       │   ├── aurora_slam.launch      # SLAM 包裝 launch (frames 改名 aurora_*，不與 wheeltec TF 衝突)
│       │   ├── aurora_status.py        # 無 App 的即時狀態列 (init/tracking/reloc/pose)
│       │   ├── aurora_map.sh           # 無 App 的地圖 save/load/reloc/reset (ROS services)
│       │   ├── record_aurora.sh        # rosbag 錄製 (light/full profile)
│       │   ├── analyze_aurora_bag.py   # 離線 SLAM 品質分析 (漂移/跳點/狀態/TF)
│       │   ├── aurora_sensor_bridge.py # Remote SDK → ROS：彩色影像+深度+公制XYZ+語意 (繞過會 segv 的 wrapper)
│       │   ├── aurora_viewer.py        # 瀏覽器即時檢視 RGB/深度/分割 + Tier-1 判斷 (:8766)
│       │   └── inspect_semantic_seg.py # 測試 Aurora 內建語意分割 (coco80 / cityscapes)
│       ├── avoid/                      # 避障（Tier 1 幾何 / Tier 2 語意）
│       │   └── tier1_geometry.py       # 每幀擬合地面 → 走廊內障礙物高度/距離 → /obstacle_info
│       ├── route/                      # A/B/C/D 分段路線（見 route/README.md）
│       │   ├── build_routes.py         # 從 .stcm keyframe 批次抽路線 + 品質驗證
│       │   ├── extract_oneway.py       # 單段抽取 / --report 診斷 / --dump-kf
│       │   ├── extract_route.py        # 整張圖切成多條 pass（舊多-session 圖用）
│       │   ├── route_graph.py          # 多 pass 圖搜尋接成 plan（分段圖用不到）
│       │   ├── merge_site_map.py       # 八段配準到同一座標系 → routes_site/
│       │   ├── ros_move_follow_route.py# 依 plan_X_Y.csv 循跡行駛
│       │   ├── route_monitor.py        # 行駛監看（網頁介面）
│       │   ├── preflight.py            # 出發前檢查
│       │   └── routes_A_B/ … routes_site/  # 八段路線 + 整合地圖
│       ├── segmentation/               # 地板分割 / 資料集工具（皆獨立）
│       │   ├── collect_floor_dataset.py# YOLO 地板訓練資料收集 (Color 串流) → ../train_data/
│       │   ├── capture_paper_dataset.py# TANET 論文資料集拍攝 → ../../../paper/paper_data/
│       │   ├── segformer_road.py       # 預訓練 SegFormer 路面分割測試
│       │   ├── autolabel_segformer.py  # SegFormer 自動標註 → YOLOv8-seg 資料集 (跨平台)
│       │   └── gemini_filter.py        # Gemini API 影像品質過濾 (clear/minor/bad)
│       ├── models/                     # best_paper.pt / best_field_jetson.pt / yolov8n.pt
│       ├── train_data/                 # 訓練影像 (session_* 資料夾) —— 唯一的影像來源
│       └── dataset_notes/              # 已封存資料夾的分類/批次名單 (CSV，見其 README)
├── paper/                              # TANET 2026 論文
│   ├── PLAN.md                         # ★ 計畫與實驗設計的唯一真實來源
│   ├── HANDOFF.md                      # 換機/接手須知
│   ├── b1_geometry.py                  # B1 深度+幾何規則基線
│   ├── make_label_sheets.py            # 匿名標註表單產生器
│   └── paper_data/                     # 論文資料集 247 張 (color/depth/depth_vis/seg_vis)
├── robot_menu.sh                       # 現場操作選單
├── autopilot_test.sh                   # 自駕測試腳本
├── requirements.txt
└── README.md
```

## Camera Calibration (one-time, old_detect only)

RealSense (new_detect) uses the camera's built-in factory intrinsics, so calibration is **only** needed for the old USB-cam pipeline.

```bash
python3 calibration/capture_chessboard_images.py   # 按 s 儲存影像，q 離開
python3 calibration/calibrate_from_images.py        # 輸出 Detect/old_detect/calib_result.yaml
```

## Running the System

### On the Robot (SSH to wheeltec@10.0.11.2)
```bash
roslaunch turn_on_wheeltec_robot mapping.launch
roslaunch usb_cam usb_cam-test.launch
```

### Old Detect — Camera on Robot
```bash
python3 Detect/old_detect/ros_detect.py          # 感知節點，發布 /target_info
python3 Detect/old_detect/ros_move_follow_tag.py # 控制節點，訂閱 /target_info
```

### New Detect — RealSense D435i on PC

**IMPORTANT: the D435i can only be opened by ONE program at a time.**
Detect nodes (`ros_detect_*.py`), `collect_floor_dataset.py`, `capture_paper_dataset.py`,
and `realsense-viewer` all open the camera — never run two of them together.
The `ros_move_*.py` controllers do NOT open the camera (they only subscribe to
`/target_info`) and pair with a detect node.

```bash
python3 Detect/new_detect/ros_detect_apriltag.py # IR AprilTag 感知節點，發布 /target_info
python3 Detect/new_detect/ros_move_pair_task.py  # 去程+回程任務控制節點

# 或：同時跑 AprilTag(IR) + best.pt 路面分割(Color) + 車道置中
# 模型放 Detect/new_detect/best.pt（自動尋找，_model:= 可覆寫）。drive 模式預設開啟但啟動為
# PAUSE，OpenCV 視窗按 SPACE 開始/暫停置中行駛（此時發 /cmd_vel，勿同時跑 ros_move_*）
python3 Detect/new_detect/ros_detect_dual.py                 # /target_info /floor_detected /floor_info /cmd_vel
python3 Detect/new_detect/ros_detect_dual.py _drive:=false   # 純感知，搭配 ros_move_* 控制器
python3 Detect/new_detect/ros_detect_dual.py _tags:=false    # 關 AprilTag/IR，CPU 全給分割（車道跟隨測試）
```

### Aurora S Visual SLAM (Ethernet — independent of the D435i)

The Aurora S connects over Ethernet at `192.168.11.1` (power via USB-C PD or DC 9–24V). Build the
vendor SDK once (`git clone https://github.com/Slamtec/aurora_ros ~/aurora_ros`, then `catkin_make`),
then launch the project wrapper:
```bash
source ~/aurora_ros/devel/setup.bash
roslaunch ~/Go_by_my_self/Detect/new_detect/aurora/aurora_slam.launch   # 視覺 SLAM，frames = aurora_*
```
Camera + depth + metric 3D as ROS topics (leave the launch's `no_preview_image=true` alone —
this opens its own Remote SDK session alongside it, which is safe; see Corrections below):
```bash
python3 Detect/new_detect/aurora/aurora_sensor_bridge.py            # rect image + depth + points
python3 Detect/new_detect/aurora/aurora_sensor_bridge.py --preview  # also the 640×480 wide view
# /aurora/rect/image_raw (bgr8 416×224) /aurora/rect/depth (32FC1) /aurora/rect/points (XYZ)
# all on one pixel grid with identical stamps. Measured 13.8 fps, 161 MB RSS, 0 dropped.
# Also /aurora/semantic/label_map (mono8 RAW class ids, 6.9 Hz) + /aurora/semantic/labels
# (latched id→name table). --no-semantic drops it; --alt-model switches the label set.
```
Live browser view of colour + depth + segmentation + the Tier-1 verdict (no X needed —
development is over SSH and the Jetson has no usable display):
```bash
python3 Detect/new_detect/aurora/aurora_viewer.py     # http://10.0.11.2:8766/
```
Companion tools in `Detect/new_detect/aurora/`: `aurora_status.py` (live status, no app),
`aurora_map.sh save|load|reloc|reset` (headless map control), `record_aurora.sh` +
`analyze_aurora_bag.py` (record & analyze SLAM quality), `aurora_sensor_bridge.py` (camera +
depth + metric XYZ as ROS topics, via the Remote SDK — see below).
**`no_preview_image` must stay `true` in the launch** — with the compressed preview stream on
(the SDK default) the node SIGSEGVs ~1 s after "whole explore map synchronized" on the Jetson
(SDK 2.1.1-rtm / L4T R35.6.0, reproduced 3/3 on 2026-08-05). With it `true`,
`left_image_raw` / `right_image_raw` stop publishing (so `record_aurora.sh full` won't work).
Publishes 6DOF pose `/slamware_ros_sdk_server_node/robot_pose` plus depth/stereo/IMU.

**Corrections to the above, all measured on the Jetson 2026-11-27** — the vendor ROS node
(`slamware_ros_sdk`) does **not** use the Aurora Remote SDK at all (grep it for
`slamtec_aurora_sdk_dataprovider_` → nothing); it goes through the older Slamware interface, and
**that** is where the preview-image SIGSEGV lives. Consequences:
- **`semantic_segmentation` does NOT stop publishing** with `no_preview_image=true` — measured
  7.8 Hz, 640×480 `bgr8`. `inspect_semantic_seg.py` works. The label set is **`coco80`** (81
  classes incl. person/bicycle/car/dog) — good for "is there a person in the way", useless for
  drivable surface (no road/grass/kerb/pole class).
- **Aurora is NOT single-client.** A second Remote SDK session over TCP 7447 coexists with the
  running ROS node without disturbing it (`/robot_pose` held 14.4 → 15.5 Hz across repeated
  connects). The one-client rule applies to the Aurora Remote *app*, not to this path.
- **Images ARE obtainable** without touching `no_preview_image`, by calling the Remote SDK
  directly — that is what `aurora_sensor_bridge.py` does. Measured: `peek_camera_preview_image`
  → 640×480 **real colour** (not mono — `get_camera_calibration` reports `color_mode=MONO`, which
  describes the tracking pipeline, not this stream) at 15.2 fps;
  `depthcam_peek_related_rectified_image` → 416×224 colour with the **fisheye already undistorted**
  and frame-exact against the depth map.
- **`point_cloud` is NOT a dense depth cloud** (the comment in `aurora_slam.launch` saying so is
  wrong): it is 468 points in the `aurora_map` frame — SLAM landmarks. For obstacles use
  `DEPTHCAM_FRAME_TYPE_POINT3D` via the bridge, which returns **metric XYZ per pixel** (416×224,
  ~95% valid) and therefore needs no intrinsics — which matters, because the 416×224 rectified
  image is not a proportional scale of the 640×480 calibration, so its intrinsics are *not*
  derivable from `get_camera_calibration`.
- 🟢 **The on-device segmenter has a SECOND label set: `cityscapes`.** Default is `coco80`
  (81 classes, id 0 named `(null)`); `require_semantic_segmentation_alternative_model` switches
  it to **19 Cityscapes classes: road, sidewalk, building, wall, fence, pole, traffic light,
  traffic sign, vegetation, terrain, sky, person, rider, car, truck, bus, train, motorcycle,
  bicycle**. That maps almost one-to-one onto the deployment route described above (brick road,
  grass either side, trees left, buildings right) and runs **on the Aurora, costing the Jetson
  nothing** — against 42.7 ms of Jetson GPU plus ~1.5–2 GB of PyTorch for `best_field_jetson.pt`.
  **Untested on the actual route**: Cityscapes is trained on car-perspective German streets, so
  whether it calls a campus brick footpath seen from 0.73 m `road` has to be measured before any
  of this is relied on. It is still a closed set — a cardboard box is unlabelled in both sets,
  so it does not replace the geometric layer. Switching is DEVICE-WIDE state that persists after
  the process exits (`--alt-model coco80` puts it back).
- The mask from the SDK is the **raw label map** (640×480, 1 byte = class id), not the colourised
  picture the vendor node publishes. Test `mask == 11` directly.
- **2D lidar: the device claims it but no data comes out.** `get_last_device_basic_info` reports
  `hwfeature` bit 0 = `HW_FEATURE_BIT_2D_LIDAR` (also bit 4 IMU, bit 17 CAMERA_COLOR_MODE — which
  settles the `color_mode=MONO` confusion: the camera IS colour). But
  `peek_recent_lidar_scan_singlelayer` returns NOT_READY on every attempt, including with
  `set_raw_data_subscription` on and confirmed subscribed, and the vendor node's `scan` topic is
  silent too. Either it is disabled in device config or the bit describes the model line. Moot in
  practice — the robot's own LSLIDAR M10P already gives 360° at 12 Hz.
- Device identity, for the record: `device_name` **Aurora S**, model 2.2.0, firmware 2.1.0-rtm
  (2025-10-16). The bridge survived an Aurora power-cycle and 4 days of uptime; the vendor ROS
  node did not recover from the same event (`robot_pose` went silent while `odom`/`map` kept
  publishing), so restarting it is the fix when the pose stops.
- The depth topic is stamped `camera_depth_optical_frame`, and **nothing publishes a transform
  for that frame** — `tf_echo` reports it does not exist. Anything doing TF-based height
  reasoning on Aurora depth fails silently until a static edge is added.
Runs as an **independent TF tree** (`aurora_map → aurora_odom → aurora_base_link`), so it does not
collide with the robot's `map → odom → base_link`. For a standalone test without the robot, first
`export ROS_MASTER_URI=http://localhost:11311` (roslaunch then starts its own roscore).

### Inspect Topics
```bash
rostopic echo /target_info
rostopic echo /cmd_vel
rostopic hz /slamware_ros_sdk_server_node/robot_pose   # Aurora visual-SLAM pose (~15 Hz)
```

## Architecture

> **Historical.** This describes the off-board split the `Detect/` nodes were written for. As of
> 2026-08-26 everything runs on the Jetson and the PC only does remote development — see Current
> Focus above. The topic flows below still describe how the nodes talk to each other.

Off-board processing: the robot streams camera images over a 5GHz USB network card to an Ubuntu PC, which handles all computation and sends velocity commands back.

### ROS Topic Flow (old_detect)
```
Robot Camera → /usb_cam/image_raw → ros_detect.py → /target_info → ros_move_follow_tag.py → /cmd_vel → Robot Motors
```

### ROS Topic Flow (new_detect)
```
D435i IR → ros_detect_apriltag.py → /target_info → ros_move_pair_task.py → /cmd_vel → Robot Motors
                                     /floor_detected ↑ (ros_detect_dual.py only)

ros_detect_dual.py (drive mode):
D435i IR    → AprilTag         → /target_info
D435i Color → best.pt road seg → /floor_detected + /floor_info → lane-centering P-control → /cmd_vel
```

### /floor_info Message Format (geometry_msgs/Pose — repurposed, ros_detect_dual.py)
| Field | Meaning |
|---|---|
| `orientation.w` | 1.0 = road detected, 0.0 = not |
| `position.x` | err_norm: road center vs image center, left=−, right=+, in [-1, 1] |
| `position.y` | heading_norm: far-band vs near-band road centroid (road direction) |
| `position.z` | Near-band road coverage ratio 0–1 |

### /target_info Message Format (geometry_msgs/Pose — repurposed fields)
| Field | Meaning |
|---|---|
| `orientation.x` | Left tag ID |
| `orientation.y` | Right tag ID |
| `orientation.w` | 1.0 = detected, 0.0 = not found |
| `position.x` | Horizontal pixel error (left=negative, right=positive) |
| `position.y` | depth_diff = t_right.z − t_left.z (metres) |
| `position.z` | 3D Euclidean distance to tag pair (metres) |

### Key Modules

- **apriltag_setting/pair_detector_setting.py** — `PairDetector`: detects AprilTag pairs, computes 3D pose via SVD-averaged rotation, tracks stability via history deque. Detect nodes add this folder to `sys.path` (`../apriltag_setting`) before importing.
- **apriltag_setting/pair_detector_balance.py** — Extends `PairDetector` with per-tag translation vectors and depth_diff.
- **old_detect/ros_detect.py** — Loads `calib_result.yaml`, undistorts images from `/usb_cam/image_raw`, publishes to `/target_info`.
- **old_detect/ros_move_follow_tag.py** — PID follower, maintains target distance (0.5 m).
- **new_detect/ros_detect_apriltag.py** — Reads from RealSense D435i IR stream (global shutter, no jello), publishes to `/target_info`.
- **new_detect/ros_detect_dual.py** — Dual stream: IR→AprilTag (`/target_info`) + Color→YOLOv8-seg `best.pt` road segmentation. Publishes `/floor_detected` (Bool) and `/floor_info` (Pose repurposed: `orientation.w`=detected, `position.x`=lane-center offset err_norm, `position.y`=heading_norm, `position.z`=road coverage). YOLO runs in a worker thread (CPU ~120-190 ms @ imgsz 320) so the 30 fps AprilTag loop never blocks; the road class id is auto-resolved from `model.names` (dataset classes: 0=grass, 1=road, 2=sidewalk). Drive mode (default on, `_drive:=false` to disable) does lane-centering P-control on `/cmd_vel`: starts PAUSED, SPACE toggles run/pause, auto-stops when road coverage < `MIN_ROAD_COVER` or the seg result is stale.
- **new_detect/ros_move_pair_task.py** — Outbound+return task controller (state machine, keyboard e-stop). Defines `RouteMap` (reads `route_map.yaml`, pair→location lookup + BFS), reused by `ros_move_turn_right.py`.
- **new_detect/aurora/aurora_slam.launch** — Wrapper for the SLAMTEC Aurora S ROS SDK (`slamware_ros_sdk`, built in `~/aurora_ros`). Runs the vendor node with all frames renamed `aurora_*` so its SLAM TF tree stays independent of the wheeltec tree. Primary localization for the autonomous-driving goal; fusion of its point cloud into `base_link` (mount offset 0.15 m fwd / 0 / 0.45 m up) is a later step (see the commented block at the bottom of the launch).
- **new_detect/segmentation/** — Standalone dataset/segmentation tools: `collect_floor_dataset.py` (RealSense capture → `../train_data/`), `segformer_road.py` (pretrained SegFormer test), `autolabel_segformer.py` (SegFormer → YOLOv8-seg auto-labels, cross-platform, `--data` required), `gemini_filter.py` (Gemini API image-quality sorter; needs `GEMINI_API_KEY`). Saved SLAM maps (`.stcm`) live in `~/maps/` — they are gitignored (too big for GitHub).

## Key Tuning Parameters

| File | Parameter | Default | Effect |
|---|---|---|---|
| old_detect/ros_move_follow_tag.py | `TARGET_DIST` | 0.5 m | Desired tag-to-robot distance |
| new_detect/ros_move_pair_task.py | `MAX_SPEED_V` | 0.2 | Cruise forward speed |
| new_detect/ros_move_pair_task.py | `TAG_LOST_TIMEOUT` | 10.0 s | Seconds with no tag before stopping |
| new_detect/measure_cam.py | camera down-tilt / height | 13.0° / 0.565 m | Measured 2026-08-04; the value any ground-plane code must use. Re-measure after any re-mount |
| new_detect/ros_detect_apriltag.py | `TAG_SIZE_M` | 0.11 m | Printed tag side length (must match reality) |
| new_detect/ros_detect_apriltag.py | `W` / `H` / `FPS` | 1280/720/30 | IR stream resolution & frame rate |
| new_detect/ros_detect_dual.py | `LANE_SPEED_V` | 0.15 | Lane-centering cruise speed |
| new_detect/ros_detect_dual.py | `KP_CENTER` / `KP_HEADING` | 0.35 / 0.20 | err_norm / heading_norm → angular.z gains |
| new_detect/ros_detect_dual.py | `MIN_ROAD_COVER` | 0.10 | Near-band road coverage below this = road lost → stop |
| new_detect/ros_detect_dual.py | `YOLO_IMGSZ` | 320 | Seg inference size; larger = slower on CPU |
