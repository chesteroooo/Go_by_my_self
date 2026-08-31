#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
dev_tether_proxy.py — 開發用外網繫留（HTTP CONNECT proxy）

★ 這不是車輛的網路。SSH 一斷就沒了，route validation 絕不可依賴它。

車上沒有外網（usb0 的 default route 指向不存在的閘道，wlan0 關聯不到 AP）。
開發時要讓車端 agent 連得到 Supabase，方向必須是**開發機主動連出去**：
WSL 在 NAT 後面，車子主動連進 WSL 一定失敗（見 CLAUDE.md 的 ROS_IP 說明）。

  開發機                                        Jetson
  ------                                        ------
  dev_tether_proxy.py  ←─ ssh -R ─→  127.0.0.1:8888
        │                                  ↑
        ↓                            agent 的 https_proxy
     網際網路

用法（兩個終端，或都放背景）：

    # 開發機
    python3 robot_integration/tools/dev_tether_proxy.py --port 8888

    # 開發機（自動重連；這條鏈路會抖，單次 ssh 撐不久）
    while true; do
      ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 \\
          -o ServerAliveCountMax=4 -R 8888:127.0.0.1:8888 wheeltec@10.0.11.2
      sleep 5
    done

車上的 ~/.config/gbm/vehicle.env 已設好 https_proxy=http://127.0.0.1:8888；
Python 的 urllib 會自動採用該環境變數，不需要改任何程式。

只綁 127.0.0.1，隧道遠端也只綁車上的 127.0.0.1，兩端都不對外監聽。
每條連線都寫一行日誌，方便稽核繫留期間車子連了哪些主機。
"""

import argparse
import select
import socket
import sys
import threading
import time

BUFSIZE = 65536
IDLE_TIMEOUT = 300


def log(message):
    sys.stdout.write("%s %s\n" % (time.strftime("%H:%M:%S"), message))
    sys.stdout.flush()


def relay(client, upstream):
    sockets = [client, upstream]
    try:
        while True:
            readable, _, errored = select.select(sockets, [], sockets, IDLE_TIMEOUT)
            if errored or not readable:
                return
            for source in readable:
                data = source.recv(BUFSIZE)
                if not data:
                    return
                (upstream if source is client else client).sendall(data)
    except OSError:
        return


def handle(client, address):
    client.settimeout(30)
    try:
        request = b""
        while b"\r\n\r\n" not in request:
            chunk = client.recv(BUFSIZE)
            if not chunk:
                return
            request += chunk
            if len(request) > 65536:
                return

        line = request.split(b"\r\n", 1)[0].decode("latin-1")
        parts = line.split()
        if len(parts) < 2 or parts[0].upper() != "CONNECT":
            client.sendall(b"HTTP/1.1 405 Method Not Allowed\r\n\r\n")
            log("reject  %s" % line[:80])
            return

        host, _, port = parts[1].partition(":")
        port = int(port or 443)

        try:
            upstream = socket.create_connection((host, port), timeout=15)
        except OSError as error:
            client.sendall(b"HTTP/1.1 502 Bad Gateway\r\n\r\n")
            log("fail    %s:%d  %s" % (host, port, error))
            return

        client.sendall(b"HTTP/1.1 200 Connection Established\r\n\r\n")
        log("open    %s:%d" % (host, port))
        client.settimeout(None)
        upstream.settimeout(None)
        try:
            relay(client, upstream)
        finally:
            upstream.close()
            log("close   %s:%d" % (host, port))
    except (OSError, ValueError):
        return
    finally:
        client.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    parser.add_argument("--host", default="127.0.0.1",
                        help="只綁 loopback；不要改成 0.0.0.0")
    parser.add_argument("--port", type=int, default=8888)
    args = parser.parse_args()

    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.host, args.port))
    server.listen(64)
    log("listening on %s:%d — development tether, not vehicle connectivity"
        % (args.host, args.port))

    while True:
        client, address = server.accept()
        threading.Thread(target=handle, args=(client, address), daemon=True).start()


if __name__ == "__main__":
    main()
