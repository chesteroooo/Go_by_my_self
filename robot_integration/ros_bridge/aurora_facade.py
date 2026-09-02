#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
aurora_facade.py — Aurora S 換圖與重定位（Phase 2）

★ 重定位狀態是 edge-triggered。
  這是這一塊最容易做錯的地方，`Detect/new_detect/aurora/reloc_wait.py` 的
  註解已經記載過：裝置持續回報 SUCCEED 時，topic 上發的是
  `RelocalizationNone` —— server 拿 lastRelocalizationStatus_ 比對，一樣就改發
  None。所以 `RelocalizationSucceed` **每次重定位只出現一則**，訂閱建立得比
  它晚就永遠等不到。

  因此順序必須是：先訂閱 → 確認訂閱真的接上發佈者 → 才送出請求。
  絕不能用 `rostopic echo | grep` 那種先送再等的做法。

★ 殘留請求會讓重試變成空操作。
  前一次還沒結束時，relocalization service 直接回 success=false
  （"Relocalization already in progress"），再按幾次都沒用。
  所以預設先送 relocalization/cancel 清掉殘留狀態。

★ 位姿跳變是獨立佐證。
  車靜止時，位姿只有在重定位把它拉進地圖座標系的那一刻會跳。
  跳超過 POSE_JUMP_M 就認定成功 —— 這條在 topic 那則訊息真的被漏掉時仍然有效。

★ 逾時就是失敗，不得假設成功。

ROS 互動全部經注入的 `ros` 物件，所以這些邏輯可以在沒有 rospy、沒有車的
環境下測試。
"""

from __future__ import annotations

import hashlib
import json
import os
import threading
from pathlib import Path

# 與 reloc_wait.py 一致的參數
POSE_JUMP_M = 1.0
SUB_WAIT_S = 10.0
POSE_WAIT_S = 5.0
CANCEL_SETTLE_S = 0.5
RELOC_TIMEOUT_S = 180.0
POLL_S = 0.2

# 換圖：一張 .stcm 60–265 MB，載入約 60–80 秒，期間位姿暫停是正常的
MAP_LOAD_TIMEOUT_S = 240.0

FAILURE_KEYWORDS = ("Fail", "Cancel", "Abort")


class RelocalizationLatch:
    """
    ★ 這段邏輯本來寫在 rospy callback 裡，而那一層單元測試碰不到 ——
      結果就在車上的整合測試踩到了：`RelocalizationSucceed` 只出現一則，
      數十毫秒後被 `RelocalizationNone` 蓋掉，而輪詢間隔是 200 ms，
      於是那唯一一則被錯過，重定位永遠卡在 localizing。

    所以終局狀態必須 latch 住，直到下一次重定位開始前才清除。
    抽出來成為獨立類別，就是為了讓它能被測。
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._latest = ""
        self._terminal = ""

    def observe(self, status: object) -> None:
        status = "" if status is None else str(status)
        with self._lock:
            self._latest = status
            if is_terminal_status(status):
                self._terminal = status

    def read(self) -> str:
        with self._lock:
            return self._terminal or self._latest

    def reset(self) -> None:
        with self._lock:
            self._terminal = ""


def is_terminal_status(status: object) -> bool:
    status = "" if status is None else str(status)
    return "Succeed" in status or any(k in status for k in FAILURE_KEYWORDS)


class AuroraError(Exception):
    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code


class LegRegistry:
    """
    legId → .stcm / plan 路徑，並驗證 checksum。

    ★ 縱深防禦：路徑只從這裡來。agent 送來的任何字串都不參與解析。
    """

    def __init__(self, path) -> None:
        # str 與 Path 都接受 —— bridge.py 用 os.path.join 組路徑
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        self.mapping_status = data.get("mappingStatus", "unapproved")
        self.map_directory = Path(os.path.expanduser(data["mapDirectory"]))
        self.plan_directory = Path(os.path.expanduser(data["planDirectory"]))
        self.legs = data["legs"]

    def known(self, leg_id: str) -> bool:
        return leg_id in self.legs

    def map_path(self, leg_id: str) -> Path:
        if leg_id not in self.legs:
            raise AuroraError("LEG_ID_NOT_ALLOWED", "leg %r is not in the registry" % leg_id)
        return self.map_directory / self.legs[leg_id]["map"]

    def plan_path(self, leg_id: str) -> Path:
        if leg_id not in self.legs:
            raise AuroraError("LEG_ID_NOT_ALLOWED", "leg %r is not in the registry" % leg_id)
        return self.plan_directory / self.legs[leg_id]["plan"]

    def verify_map(self, leg_id: str, hasher=None) -> None:
        """載入前比對 SHA-256。不符即拒絕 —— 地圖換掉了就不是簽核過的那條路線。"""
        path = self.map_path(leg_id)
        expected = self.legs[leg_id]["sha256"]
        if not path.exists():
            raise AuroraError("MAP_FILE_MISSING", "%s does not exist" % path.name)
        actual = (hasher or _sha256_file)(path)
        if actual != expected:
            raise AuroraError("MAP_CHECKSUM_MISMATCH",
                              "%s does not match the signed checksum" % path.name)


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


class AuroraFacade:
    def __init__(self, ros, registry: LegRegistry, log=print, plan_loader=None) -> None:
        # 有 plan 才判斷得出「位姿在不在這條路上」。沒有就退回原本的證據。
        self.plan_loader = plan_loader
        self.ros = ros
        self.registry = registry
        self.log = log
        self._lock = threading.Lock()
        self._loaded_leg = None
        self._localized = False

    # ------------------------------------------------------------ 狀態
    def status(self) -> dict:
        with self._lock:
            return {
                "loadedLeg": self._loaded_leg,
                "localized": self._localized,
                "systemStatus": self.ros.get_system_status(),
                "connection": self.ros.get_connection_state(),
            }

    def health(self) -> dict:
        connection = self.ros.get_connection_state()
        with self._lock:
            return {
                "connected": bool(connection) and connection != "disconnected",
                "adapter": "aurora-s",
                "loadedLeg": self._loaded_leg,
                "localized": self._localized,
            }

    # ------------------------------------------------------------ 換圖
    def load_map(self, leg_id: str) -> dict:
        """
        載入該段的 .stcm。載入期間位姿會暫停，這是正常的（60–80 秒）。

        載入後 `_localized` 一律歸 False —— 新圖的座標系和舊圖無關，
        沒有重新定位就不能宣稱知道自己在哪。
        """
        self.registry.verify_map(leg_id)
        path = self.registry.map_path(leg_id)

        with self._lock:
            self._localized = False
            self._loaded_leg = None

        # 上傳前先停建圖：裝置一邊建圖一邊接收存好的地圖，實測會失敗。
        setter = getattr(self.ros, "set_map_mode", None)
        if setter is not None:
            setter(updating=False, localizing=False)

        self.log("[aurora] loading %s (60-80s; pose pauses during load)" % path.name)
        deadline = self.ros.now() + MAP_LOAD_TIMEOUT_S
        if not self.ros.load_map(str(path)):
            raise AuroraError("MAP_LOAD_FAILED", "sync_set_stcm rejected %s" % path.name)

        # 載完切到定位模式。少了這一步，relocalization 服務會回 success 但狀態
        # 永遠停在 RelocalizationNone —— 2026-09-02 在圖資中心實測到的。
        if setter is not None:
            setter(updating=False, localizing=True)

        # 等位姿恢復發佈，作為載入完成的訊號
        while self.ros.now() < deadline:
            if self.ros.is_shutdown():
                raise AuroraError("ROS_SHUTDOWN", "shutdown during map load")
            pose, age = self.ros.get_pose()
            if pose is not None and age < 2.0:
                with self._lock:
                    self._loaded_leg = leg_id
                self.log("[aurora] map %s loaded" % path.name)
                return {"loaded": True, "legId": leg_id}
            self.ros.sleep(POLL_S)
        raise AuroraError("MAP_LOAD_TIMEOUT", "pose did not resume after loading %s" % path.name)

    # ------------------------------------------------------------ 重定位
    def relocalize(self, timeout_s: float = RELOC_TIMEOUT_S, use_pose_jump: bool = True,
                   settled=None) -> dict:
        """
        依 reloc_wait.py 的順序：先訂閱 → 確認接上 → 清殘留 → 送請求 → 等結果。

        車必須靜止，否則位姿跳變這條佐證會失效。
        """
        # 1) 確認訂閱真的接上發佈者，否則那唯一一則 Succeed 會在空窗被漏掉
        deadline = self.ros.now() + SUB_WAIT_S
        while not self.ros.relocalization_subscriber_connected():
            if self.ros.now() > deadline:
                raise AuroraError("AURORA_NODE_ABSENT",
                                  "no publisher on relocalization_status within %.0fs" % SUB_WAIT_S)
            self.ros.sleep(POLL_S)

        # 2) 取得起始位姿（位姿跳變佐證的基準）
        deadline = self.ros.now() + POSE_WAIT_S
        start_pose = None
        while self.ros.now() < deadline:
            pose, _age = self.ros.get_pose()
            if pose is not None:
                start_pose = pose
                break
            self.ros.sleep(POLL_S)
        if start_pose is None:
            raise AuroraError("POSE_UNAVAILABLE", "no pose published; is the Aurora node up?")

        # 3) 清掉殘留請求與上一次的結果 latch，否則新請求會被回絕、
        #    或讀到上一輪的 Succeed
        reset = getattr(self.ros, "reset_relocalization_latch", None)
        if reset is not None:
            reset()
        self.ros.cancel_relocalization()
        self.ros.sleep(CANCEL_SETTLE_S)

        # 4) 送出請求。service 回 false 只表示「已有一次在進行中」，仍要繼續等結果
        accepted = self.ros.request_relocalization()
        if not accepted:
            self.log("[aurora] relocalization service returned false; waiting for the result anyway")

        # 5) 等結果
        deadline = self.ros.now() + timeout_s
        last_status = ""
        while self.ros.now() < deadline:
            if self.ros.is_shutdown():
                raise AuroraError("ROS_SHUTDOWN", "shutdown during relocalization")

            status = self.ros.get_relocalization_status() or ""
            if status != last_status and status:
                self.log("[aurora] relocalization status %s" % status)
                last_status = status
            if "Succeed" in status:
                return self._localized_result("topic", last_status)
            if any(keyword in status for keyword in FAILURE_KEYWORDS):
                raise AuroraError("RELOCALIZATION_FAILED", "relocalization reported %s" % status)

            pose, _age = self.ros.get_pose()
            if pose is not None and settled is not None and settled(pose):
                # 位姿落在這張圖的示教路徑上 —— 那是「定位在對的地圖裡」最直接的
                # 證據，比位姿跳變強：車本來就停在路徑起點時跳變只有幾十公分
                # （實測 0.33 m，門檻是 1.0 m），光靠跳變會一路等到逾時。
                return self._localized_result("on_plan", last_status)
            if use_pose_jump and pose is not None:
                jump = ((pose[0] - start_pose[0]) ** 2 + (pose[1] - start_pose[1]) ** 2) ** 0.5
                if jump > POSE_JUMP_M:
                    return self._localized_result("pose_jump", last_status, jump=jump)

            self.ros.sleep(POLL_S)

        raise AuroraError("RELOCALIZATION_TIMEOUT",
                          "no result within %.0fs (last status %r)" % (timeout_s, last_status or "none"))

    def _localized_result(self, evidence: str, last_status: str, jump: float = None) -> dict:
        with self._lock:
            self._localized = True
        result = {"localized": True, "evidence": evidence}
        if jump is not None:
            result["poseJumpM"] = round(jump, 2)
        self.log("[aurora] relocalized (evidence=%s)" % evidence)
        return result

    # ------------------------------------------------------------ 組合
    def prepare_leg(self, leg_id: str) -> dict:
        """
        換圖 + 重定位。**只有兩步都成功才算就緒。**

        重定位失敗絕不能繼續開 —— 位姿還在舊圖的座標系，
        循跡會沿著一條錯誤的路線行駛。
        """
        with self._lock:
            already = self._loaded_leg == leg_id and self._localized
        if already:
            return {"ready": True, "legId": leg_id, "skipped": "already_localized"}

        loaded = self.load_map(leg_id)
        relocalized = self.relocalize(settled=self._on_plan_checker(leg_id))
        return {"ready": True, "legId": leg_id,
                "mapLoaded": loaded["loaded"], "evidence": relocalized["evidence"]}

    def _on_plan_checker(self, leg_id: str):
        """
        回傳一個「這個位姿在不在這段的示教路徑上」的判斷。讀不到 plan 就回
        None —— 那時只能靠原本的 topic 與跳變證據，不要假裝多知道一件事。
        """
        loader = getattr(self, "plan_loader", None)
        if loader is None:
            return None
        try:
            waypoints, cumulative = loader(leg_id)
        except Exception as error:
            self.log("[aurora] no plan for %s, falling back to jump evidence: %r" % (leg_id, error))
            return None
        from pose_on_plan import project_pose_onto_plan

        def settled(pose):
            return project_pose_onto_plan(waypoints, cumulative, pose[0], pose[1]) is not None

        return settled

    def invalidate(self) -> None:
        """位姿不可信時呼叫（例如橫向持續超限）。下一次 prepare_leg 會重做重定位。"""
        with self._lock:
            self._localized = False
