#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
bridge_smoke.py — 對**執行中的 bridge** 跑一輪情境測試

用途：驗證 `RosContext` 那一層真的 rospy 黏合碼。單元測試全部用注入的
假物件，那一層從來沒有被執行過。

搭配 `fake_aurora_node.py` 使用時完全不會讓車移動（bridge 的 cmd_vel
被導到模擬 topic，底盤驅動收不到）。

用法：
    python3 tools/bridge_smoke.py --socket /tmp/gbm-bridge.sock
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "agent"))
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))

from bridge_client import BridgeClient  # noqa: E402

PASS, FAIL = "PASS", "FAIL"
results = []


def check(name, condition, detail=""):
    results.append((PASS if condition else FAIL, name, detail))
    print("  [%s] %s%s" % (PASS if condition else FAIL, name,
                           ("  — " + detail) if detail else ""))
    return condition


def connect(socket_path, keepalive=True, clear_latch=True, attempts=4):
    """
    每個情境都用新連線。上一個情境斷線時 deadman 會 latch（並執行一次
    safe-stop，那要花幾秒），所以除非正在測 deadman 本身，否則先送 cancel
    確認、解除 latch，並等 bridge 真的閒下來。

    重試是因為前一個情境的 safe-stop 可能還在收尾 —— 那是正確行為，
    測試腳本要配合它，不是反過來改產品。
    """
    last = None
    for _ in range(attempts):
        client = BridgeClient(socket_path, log=lambda *a: None)
        try:
            client.connect()
            if keepalive:
                client.start_keepalive()
            if clear_latch:
                client.request("cancel")
                wait_idle(client)
            return client
        except Exception as error:
            last = error
            try:
                client.close()
            except Exception:
                pass
            time.sleep(2.0)
    raise last


class Session:
    """
    會自動重連的 client 包裝。

    BridgeClient 一遇到錯誤就丟棄連線且不重連 —— 對 agent 是 fail-closed
    （安全），但測試腳本要能跨越那種短暫抖動繼續觀察，否則看不到後面的行為。
    """

    def __init__(self, socket_path, keepalive=True, clear_latch=True):
        self.socket_path = socket_path
        self.keepalive = keepalive
        self.clear_latch = clear_latch
        self.reconnects = 0
        self.client = connect(socket_path, keepalive, clear_latch)

    def request(self, op, **args):
        try:
            return self.client.request(op, **args)
        except Exception:
            self.reconnects += 1
            try:
                self.client.close()
            except Exception:
                pass
            time.sleep(1.0)
            self.client = connect(self.socket_path, self.keepalive, clear_latch=False)
            return self.client.request(op, **args)

    def close(self):
        self.client.close()


def wait_idle(client, timeout_s=120.0):
    """
    等到 bridge 真的閒下來。

    cancel() 有意立即返回（車停了就是安全的），但背景的 prepare thread
    可能還在收尾換圖 —— 真機那是 60–80 秒。期間拒絕新的 leg 是正確行為，
    所以測試之間要等它結束，不是去改產品。
    """
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        status = client.request("status").get("result", {})
        if not status.get("running"):
            return True
        time.sleep(0.2)
    return False


def scenario_health(socket_path):
    print("\n1. health / status")
    client = connect(socket_path)
    try:
        health = client.request("health")
        check("health 回應 ok", health.get("ok"), str(health.get("errorCode", "")))
        result = health.get("result", {})
        check("回報 mappingStatus", "mappingStatus" in result,
              str(result.get("mappingStatus")))
        check("回報 wheelsOffAcknowledged", "wheelsOffAcknowledged" in result,
              str(result.get("wheelsOffAcknowledged")))
        check("回報 canDriveRealVehicle", "canDriveRealVehicle" in result,
              str(result.get("canDriveRealVehicle")))
        check("有速度回授", result.get("speedFeedback") is True,
              "speedFeedback=%s" % result.get("speedFeedback"))
        status = client.request("status")
        check("status 回應 ok", status.get("ok"))
        return result
    finally:
        client.close()


def scenario_leg_whitelist(socket_path):
    print("\n2. legId 白名單")
    client = connect(socket_path)
    try:
        for bad in ("/home/wheeltec/maps/A_B.stcm", "../../etc/passwd", "Z_Q",
                    "SIM_LIBRARY_HSS2"):
            response = client.request("start_leg", legId=bad)
            check("拒絕 %r" % bad,
                  not response.get("ok") and response.get("errorCode") == "LEG_ID_NOT_ALLOWED",
                  str(response.get("errorCode")))
    finally:
        client.close()


def may_start(health):
    """
    三種情況允許 start_leg：mapping 已簽核、有人確認 wheels-off、
    或這個 bridge 物理上就開不動車（cmd_vel 沒指向底盤）。
    """
    return (health.get("mappingStatus") == "approved"
            or bool(health.get("wheelsOffAcknowledged"))
            or health.get("canDriveRealVehicle") is False)


def scenario_gate(socket_path, health):
    print("\n3. start_leg 閘門")
    permitted = may_start(health)
    print("     mappingStatus=%s wheelsOff=%s canDriveRealVehicle=%s → 預期%s"
          % (health.get("mappingStatus"), health.get("wheelsOffAcknowledged"),
             health.get("canDriveRealVehicle"), "允許" if permitted else "拒絕"))
    client = connect(socket_path)
    try:
        response = client.request("start_leg", legId="A_B")
        result = response.get("result", {})
        if permitted:
            check("閘門允許 → start_leg 被接受",
                  response.get("ok") and result.get("accepted") is True,
                  str(result.get("errorCode", "accepted")))
            client.request("cancel")
            check("cancel 後 bridge 回到閒置", wait_idle(client))
        else:
            check("閘門拒絕 → PHYSICAL_MAPPING_UNAPPROVED",
                  result.get("accepted") is False
                  and result.get("errorCode") == "PHYSICAL_MAPPING_UNAPPROVED",
                  str(result.get("errorCode")))
    finally:
        client.close()


def scenario_full_leg(socket_path, timeout_s=180.0):
    print("\n4. 完整 leg（換圖 → 重定位 → 循跡 → completed）")
    client = connect(socket_path)
    try:
        started = client.request("start_leg", legId="A_B")
        result = started.get("result", {})
        if not check("start_leg 被接受", result.get("accepted") is True,
                     str(result.get("errorCode", ""))):
            return
        deadline = time.time() + timeout_s
        seen_states = set()
        last_progress = -1.0
        while time.time() < deadline:
            status = client.request("status").get("result", {})
            seen_states.add(status.get("state"))
            progress = status.get("progress", 0.0)
            if progress > last_progress + 0.09:
                last_progress = progress
                print("     progress %.2f  state=%-12s lateral=%.2f m"
                      % (progress, status.get("state"), status.get("lateralM", 0.0)))
            if status.get("done"):
                check("leg 完成且 outcome=completed",
                      status.get("outcome") == "completed",
                      "outcome=%s errorCode=%s" % (status.get("outcome"),
                                                   status.get("errorCode")))
                check("結束狀態為 at_stop", status.get("state") == "at_stop",
                      str(status.get("state")))
                check("經過 moving 階段", "moving" in seen_states,
                      str(sorted(s for s in seen_states if s)))
                check("經過 prepare 階段（換圖＋重定位）",
                      "preparing" in seen_states or "localizing" in seen_states,
                      str(sorted(s for s in seen_states if s)))
                return
            time.sleep(0.3)
        check("leg 在期限內完成", False, "逾時 %.0fs" % timeout_s)
    finally:
        client.close()


def scenario_cancel_midleg(socket_path):
    print("\n5. 長 leg 執行中送 CANCEL")
    client = Session(socket_path)
    try:
        started = client.request("start_leg", legId="A_D")   # 432 m，最長的一段
        if not check("長 leg 啟動", started.get("result", {}).get("accepted") is True,
                     str(started.get("result", {}).get("errorCode", ""))):
            return
        deadline = time.time() + 120.0
        while time.time() < deadline:
            status = client.request("status").get("result", {})
            if status.get("state") == "moving":
                break
            time.sleep(0.2)
        check("已進入 moving", status.get("state") == "moving", str(status.get("state")))

        began = time.time()
        cancel = client.request("cancel").get("result", {})
        elapsed = time.time() - began
        check("CANCEL 回報 safeStop", cancel.get("safeStop") is True,
              "state=%s errorCode=%s" % (cancel.get("state"), cancel.get("errorCode")))
        check("CANCEL 在 10 秒內完成", elapsed < 10.0, "%.2f s" % elapsed)

        status = client.request("status").get("result", {})
        check("leg 以 COMMAND_CANCELLED_SAFE 結束",
              status.get("errorCode") == "COMMAND_CANCELLED_SAFE",
              str(status.get("errorCode")))
        if client.reconnects:
            print("     (期間重連 %d 次)" % client.reconnects)
        wait_idle(client)
    finally:
        client.close()


def scenario_deadman(socket_path):
    print("\n6. deadman：agent 消失")
    client = connect(socket_path, keepalive=False)   # clear_latch 讓起點乾淨
    started = client.request("start_leg", legId="A_D")
    if not check("leg 啟動", started.get("result", {}).get("accepted") is True):
        client.close()
        return
    deadline = time.time() + 90.0
    while time.time() < deadline:
        if client.request("status").get("result", {}).get("state") == "moving":
            break
        time.sleep(0.2)
    check("deadman 情境已進入 moving",
          client.request("status").get("result", {}).get("state") == "moving")

    client.close()                      # ★ agent 消失（socket EOF）
    time.sleep(5.0)

    probe = connect(socket_path, keepalive=False, clear_latch=False)
    try:
        status = probe.request("status").get("result", {})
        check("車已停止（deadman 觸發 safe-stop）",
              not status.get("running") and status.get("state") in ("safe_stopped", "fault"),
              "state=%s running=%s" % (status.get("state"), status.get("running")))
        refused = probe.request("start_leg", legId="A_B")
        check("deadman latch 生效，start_leg 被拒",
              refused.get("errorCode") == "BRIDGE_DEADMAN_TRIPPED",
              str(refused.get("errorCode")))
        acknowledged = probe.request("cancel")
        check("cancel 可解除 latch", acknowledged.get("ok"))
    finally:
        probe.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument("--socket", required=True)
    parser.add_argument("--skip-motion", action="store_true",
                        help="只跑不需要啟動 leg 的情境")
    arguments = parser.parse_args()

    print("=" * 66)
    print("bridge smoke test — 需搭配 fake_aurora_node.py，車不會移動")
    print("=" * 66)

    health = scenario_health(arguments.socket)
    scenario_leg_whitelist(arguments.socket)
    scenario_gate(arguments.socket, health)

    if may_start(health) and not arguments.skip_motion:
        scenario_full_leg(arguments.socket)
        scenario_cancel_midleg(arguments.socket)
        scenario_deadman(arguments.socket)
    else:
        print("\n(閘門未開放或指定 --skip-motion，略過 leg 相關情境)")

    print("\n" + "=" * 66)
    failed = [r for r in results if r[0] == FAIL]
    print("%d 項通過, %d 項失敗" % (len(results) - len(failed), len(failed)))
    for _, name, detail in failed:
        print("  FAIL %s %s" % (name, detail))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
