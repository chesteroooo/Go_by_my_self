#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
等 bridge 的 Unix socket 開始服務。給 systemd 的 ExecStartPre 用。

為什麼是一支檔案而不是 python3 -c：那段程式要經過 systemd 的引號解析再經過
bash 的，中間的雙引號會被吃掉，結果是一個語法錯誤的 python —— 而它每次都
「失敗」，agent 於是永遠等不到 socket。錯得很安靜，只有翻 log 才看得到。

測「連得上」而不是「檔案在」：bridge 被 kill 之後 socket 檔案會留下來，
只看檔案存在會直接放行，agent 隨即 Connection refused 然後整支退出。

    wait_for_bridge_socket.py <socket 路徑> [逾時秒數]
"""

import socket
import sys
import time


def live(path):
    connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    connection.settimeout(2.0)
    try:
        connection.connect(path)
        return True
    except OSError:
        return False
    finally:
        connection.close()


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/gbm-ros-bridge.sock"
    timeout = float(sys.argv[2]) if len(sys.argv) > 2 else 450.0

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if live(path):
            return 0
        time.sleep(5.0)
    sys.stderr.write("bridge socket %s never became live within %.0fs\n" % (path, timeout))
    return 1


if __name__ == "__main__":
    sys.exit(main())
