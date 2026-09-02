#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
supervised_manifest.py — 為「有人監督的短距離測試」暫時打開 manifest 閘門。

agent 的 contract 層要求三件事同時成立才放行實體 leg 的 DISPATCH：
capabilityEnabled、mappingStatus=approved、以及該 leg 的 allowedSegmentIds
非空。這三件事合起來的意思是「這條路已經驗過了」。

**那句話現在還不是真的**，所以 repo 裡的 manifest 永遠保持 fail-closed，
這支腳本只改**車上那一份**，而且留一份 .orig 讓它可以還原。真正的安全邊界
不在這裡，而是 bridge 的 GBM_SUPERVISED_TEST_M 距離上限。

allowedSegmentIds 不是編出來的：它從 calibration.json 取，那一份的 status
是 approved，本來就是同一組「哪一段路對應示意圖哪條邊」的資料。

    supervised_manifest.py enable    # 測試前
    supervised_manifest.py revert    # 測試後，務必執行
    supervised_manifest.py status
"""

import json
import os
import shutil
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MANIFEST = os.path.join(HERE, "vendor", "contracts", "physical-route-manifest.v1.json")
BACKUP = MANIFEST + ".orig"
CALIBRATION = os.path.join(HERE, "calibration.json")

# bridge 自己那一道閘門讀的是 legs.json 的 mappingStatus。跑**整段**時距離上限
# 不適用，所以這一道也要開 —— 同一個決定、同樣只改車上、同樣可還原。
# 只跑短距離測試時不必碰它（GBM_SUPERVISED_TEST_M 就夠了），所以另外一個旗標。
LEGS = os.path.join(HERE, "legs.json")
LEGS_BACKUP = LEGS + ".orig"


def read(path):
    with open(path, encoding="utf-8") as handle:
        return json.load(handle)


def segments_for(calibration, leg_id):
    """該 leg 走過的示意邊，依序、去重。"""
    spans = calibration.get("legs", {}).get(leg_id, {}).get("segments", [])
    seen = []
    for span in spans:
        segment_id = span.get("segmentId")
        if segment_id and segment_id not in seen:
            seen.append(segment_id)
    return seen


def enable():
    if os.path.exists(BACKUP):
        print("已經是 enable 狀態（%s 存在）。要重來請先 revert。" % os.path.basename(BACKUP))
        return 1
    calibration = read(CALIBRATION)
    if calibration.get("status") != "approved":
        print("calibration.json 的 status 是 %r，不是 approved —— 不編造路段對應。"
              % calibration.get("status"))
        return 1

    manifest = read(MANIFEST)
    shutil.copy2(MANIFEST, BACKUP)

    missing = []
    for leg in manifest["legs"]:
        segments = segments_for(calibration, leg["legId"])
        if not segments:
            missing.append(leg["legId"])
        leg["allowedSegmentIds"] = segments
    if missing:
        shutil.move(BACKUP, MANIFEST)
        print("這些 leg 在 calibration.json 裡沒有路段對應，不放行：%s" % ", ".join(missing))
        return 1

    manifest["capabilityEnabled"] = True
    manifest["mappingStatus"] = "approved"
    with open(MANIFEST, "w", encoding="utf-8") as handle:
        json.dump(manifest, handle, ensure_ascii=False, indent=2)
        handle.write("\n")

    print("manifest 閘門已為監督測試打開（車上這一份）。")
    print("★ 測試結束後務必執行：supervised_manifest.py revert")
    return 0


def enable_full_leg():
    """連 bridge 那一道也開 —— 跑整段時距離上限不適用。"""
    code = enable() if not os.path.exists(BACKUP) else 0
    if code:
        return code
    if os.path.exists(LEGS_BACKUP):
        print("legs.json 已經是打開狀態。")
        return 0
    legs = read(LEGS)
    shutil.copy2(LEGS, LEGS_BACKUP)
    legs["mappingStatus"] = "approved"
    with open(LEGS, "w", encoding="utf-8") as handle:
        json.dump(legs, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    print("legs.json 的 mappingStatus 也已打開 —— bridge 現在會放行整段路，")
    print("★ 沒有距離上限。務必有人在車旁邊，結束後執行 revert。")
    return 0


def revert():
    restored = []
    if os.path.exists(BACKUP):
        shutil.move(BACKUP, MANIFEST)
        restored.append("manifest")
    if os.path.exists(LEGS_BACKUP):
        shutil.move(LEGS_BACKUP, LEGS)
        restored.append("legs.json")
    if not restored:
        print("沒有備份 —— 兩份都已經是原本的樣子。")
        return 0
    print("已還原為 fail-closed：%s" % "、".join(restored))
    return 0


def status():
    manifest = read(MANIFEST)
    print("manifest.capabilityEnabled : %s" % manifest.get("capabilityEnabled"))
    print("manifest.mappingStatus     : %s" % manifest.get("mappingStatus"))
    non_empty = sum(1 for leg in manifest["legs"] if leg.get("allowedSegmentIds"))
    print("有路段對應的 leg           : %d / %d" % (non_empty, len(manifest["legs"])))
    print("legs.json.mappingStatus    : %s" % read(LEGS).get("mappingStatus"))
    print("備份存在（=已打開）        : manifest=%s legs=%s"
          % (os.path.exists(BACKUP), os.path.exists(LEGS_BACKUP)))
    return 0


ACTIONS = {"enable": enable, "enable-full-leg": enable_full_leg,
           "revert": revert, "status": status}

if __name__ == "__main__":
    action = sys.argv[1] if len(sys.argv) > 1 else "status"
    if action not in ACTIONS:
        print(__doc__)
        sys.exit(2)
    sys.exit(ACTIONS[action]())
