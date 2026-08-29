#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
fake_control_plane.py — 假的 robot-api，用來在**沒有 Supabase staging** 時
測試 agent 的完整外送鏈。

它實作 contract v2 的五個 endpoint 的最小子集，並**照著真的 server 語意**
檢查收到的東西：

  - 驗 `x-robot-client-id` 與 Bearer token，錯的回 401 ROBOT_IDENTITY_INVALID
  - vehicleId 不符回 403 ROBOT_SCOPE_DENIED
  - telemetry 帶 `receivedAt` 回 422（那必須由 server 產生）
  - 同一 boot 內 sequence 沒有前進 → 409 TELEMETRY_OUT_OF_ORDER
  - 退休 boot 的延遲封包 → 同樣 409
  - `receivedAt` 由**這裡**產生，不是車端

★ 這不是 staging，只是一個對照組。它的通過**不能**當成 hosted 環境的證據。

用法：
    python3 tools/fake_control_plane.py --port 8799 --vehicle <uuid> --token <token>
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, HTTPServer

STATE = {
    "vehicle": "", "client": "", "token": "",
    "commands": [], "events": [], "telemetry": [], "faults": [],
    "current": None,          # {bootId, sequence}
    "retired_boots": set(),
    "rejections": [],
}
LOCK = threading.Lock()


def now_iso():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass                                   # 安靜；狀態改用 /debug/summary 查

    # ------------------------------------------------------------ helpers
    def _send(self, status, payload):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("content-type", "application/json; charset=utf-8")
        self.send_header("content-length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _authorised(self):
        client = self.headers.get("x-robot-client-id", "")
        authorization = self.headers.get("authorization", "")
        if client != STATE["client"] or authorization != "Bearer " + STATE["token"]:
            self._send(401, {"error": {"code": "ROBOT_IDENTITY_INVALID",
                                       "message": "Robot identity rejected."}})
            return False
        return True

    def _body(self):
        length = int(self.headers.get("content-length", "0"))
        return json.loads(self.rfile.read(length).decode("utf-8")) if length else {}

    # ------------------------------------------------------------ GET
    def do_GET(self):
        if self.path.startswith("/debug/summary"):
            with LOCK:
                return self._send(200, {
                    "telemetry": len(STATE["telemetry"]),
                    "events": [(e["event"], e.get("errorCode")) for e in STATE["events"]],
                    "rejections": STATE["rejections"],
                    "last": STATE["telemetry"][-1] if STATE["telemetry"] else None,
                    "current": STATE["current"],
                })
        if not self._authorised():
            return
        if self.path.startswith("/api/v1/robot/commands"):
            with LOCK:
                pending = list(STATE["commands"])
                STATE["commands"] = []
            return self._send(200, {"requestId": "fake", "cursor": "", "data": pending})
        self._send(404, {"error": {"code": "NOT_FOUND", "message": "no"}})

    # ------------------------------------------------------------ POST
    def do_POST(self):
        if self.path.startswith("/debug/enqueue"):
            with LOCK:
                STATE["commands"].append(self._body())
            return self._send(200, {"ok": True})
        if not self._authorised():
            return
        body = self._body()

        if self.path == "/api/v1/robot/telemetry":
            return self._telemetry(body)
        if self.path.endswith("/events"):
            with LOCK:
                STATE["events"].append(body)
            return self._send(200, {"requestId": "fake", "data": {"ok": True}})
        if self.path == "/api/v1/robot/faults":
            with LOCK:
                STATE["faults"].append(body)
            return self._send(202, {"requestId": "fake"})
        self._send(404, {"error": {"code": "NOT_FOUND", "message": "no"}})

    def _telemetry(self, body):
        if body.get("vehicleId") != STATE["vehicle"]:
            return self._send(403, {"error": {"code": "ROBOT_SCOPE_DENIED",
                                              "message": "Telemetry scope denied."}})
        # ★ receivedAt 必須由 server 產生；車端送來就是 contract 違規
        if "receivedAt" in body:
            with LOCK:
                STATE["rejections"].append("CLIENT_SUPPLIED_RECEIVED_AT")
            return self._send(422, {"error": {"code": "CONTRACT_SCHEMA_INVALID",
                                              "message": "receivedAt is server-generated."}})

        boot = body.get("bootId")
        sequence = int(body.get("sequence", -1))
        with LOCK:
            current = STATE["current"]
            if boot in STATE["retired_boots"]:
                STATE["rejections"].append("RETIRED_BOOT_REPLAY")
                return self._send(409, {"error": {"code": "TELEMETRY_OUT_OF_ORDER",
                                                  "message": "TELEMETRY_OUT_OF_ORDER"}})
            if current and current["bootId"] == boot and sequence <= current["sequence"]:
                STATE["rejections"].append("SEQUENCE_NOT_ADVANCING")
                return self._send(409, {"error": {"code": "TELEMETRY_OUT_OF_ORDER",
                                                  "message": "TELEMETRY_OUT_OF_ORDER"}})
            if current and current["bootId"] != boot:
                STATE["retired_boots"].add(current["bootId"])
            STATE["current"] = {"bootId": boot, "sequence": sequence}
            record = dict(body)
            record["receivedAt"] = now_iso()          # ← server 產生
            STATE["telemetry"].append(record)
        self._send(202, {"requestId": "fake", "data": {"accepted": True}})


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument("--port", type=int, default=8799)
    parser.add_argument("--vehicle", required=True)
    parser.add_argument("--client", default="gbm-01")
    parser.add_argument("--token", required=True)
    arguments = parser.parse_args()

    STATE["vehicle"] = arguments.vehicle
    STATE["client"] = arguments.client
    STATE["token"] = arguments.token

    server = HTTPServer(("127.0.0.1", arguments.port), Handler)
    sys.stdout.write("[fake-control-plane] SIMULATION ONLY on 127.0.0.1:%d — "
                     "passing here is not evidence about hosted staging\n" % arguments.port)
    sys.stdout.flush()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
