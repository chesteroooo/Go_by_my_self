#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
rotate_to_heading.py — 原地轉到指定航向，用 Aurora 位姿做閉迴路。

為什麼不沿用 ros_move_turn_right.py 的做法：那支是**開迴路計時**旋轉
（`TURN_TIME = (π/2)/TURN_W * TURN_TIME_SCALE`），註解自己就寫「實轉不足 90° 把
TURN_TIME_SCALE 調大」—— 轉多少取決於電池電量、地面摩擦、負載，每次都要重調。
現在 robot_pose 有 ~15 Hz，直接閉迴路就不需要那個係數。

**目標航向預設從「下一條路線」算，而不是「轉 180°」。** 去程結束時車頭不會剛好是
路線的航向（pure pursuit 收尾會有殘差），轉 180° 等於把那個殘差原封不動帶進回程。
對準回程第一段的實際航向，才是 preflight 等一下要檢查的東西。

用法：
  # ★來回測試用：轉到回程路線的起始航向
  python3 rotate_to_heading.py --plan routes_AD_straight1/plan_E1_S1.csv

  python3 rotate_to_heading.py --target-deg 112.4     # 直接指定絕對航向
  python3 rotate_to_heading.py --by-deg 180           # 相對現在轉 180°
  python3 rotate_to_heading.py --plan ... /cmd_vel:=/cmd_vel_raw   # 走 safety_gate

鍵盤：空白鍵=急停/解除，q=放棄（會停車）。
退出碼：0 = 轉到位，1 = 逾時／位姿逾時／使用者放棄。
"""
import argparse
import math
import select
import sys
import termios
import time
import tty

import numpy as np

try:
    import rospy
    from geometry_msgs.msg import PoseStamped, Twist
except ModuleNotFoundError:
    sys.exit("rospy not found — 先 source ROS：\n  source /opt/ros/noetic/setup.bash")

POSE_TOPIC = "/slamware_ros_sdk_server_node/robot_pose"
RATE_HZ = 20.0
KP = 1.2                 # 航向誤差(rad) → 角速度
MAX_W = 0.5              # rad/s 上限
# 差速底盤有靜摩擦：角速度太小輪子根本不轉，而「有送指令但車不動」跟當機
# 從外面看一模一樣（線速度那邊踩過同一個坑，見 avoid/safety_gate.py 的 --min-move）。
MIN_W = 0.18
TOL_DEG = 4.0            # 到位容差
SETTLE_N = 6             # 連續這麼多次都在容差內才算到位（~0.3 s）
POSE_TIMEOUT = 1.5
DEFAULT_TIMEOUT = 60.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angdiff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def plan_start_heading(path, n=4):
    """回程路線最前面幾個 waypoint 的平均航向。

    只看 wp[0]→wp[1] 會被單點雜訊帶歪；取前幾段的向量和比較穩，這也是
    preflight.py 判斷「車頭朝向對不對」時用的同一種量。
    """
    wp = np.loadtxt(path, delimiter=",", comments="#", encoding="utf-8")[:, :2]
    if len(wp) < 2:
        raise SystemExit("路線點數不足：%s" % path)
    d = wp[min(n, len(wp) - 1)] - wp[0]
    return math.atan2(d[1], d[0])


class Keyboard:
    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def read(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None

    def __exit__(self, *a):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--plan", help="轉到這條路線的起始航向（來回測試用這個）")
    g.add_argument("--target-deg", type=float, help="絕對航向，度")
    g.add_argument("--by-deg", type=float, help="相對現在轉多少度")
    ap.add_argument("--tol-deg", type=float, default=TOL_DEG)
    ap.add_argument("--max-w", type=float, default=MAX_W)
    ap.add_argument("--min-w", type=float, default=MIN_W,
                    help="克服靜摩擦的最小角速度（預設 %(default)s）")
    ap.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    # parse_known_args：ROS 的 remap 參數（/cmd_vel:=/cmd_vel_raw）會出現在 argv，
    # 嚴格剖析會直接拒絕啟動。
    args, _ = ap.parse_known_args()

    rospy.init_node("rotate_to_heading")
    state = {"yaw": None, "t": 0.0}

    def cb(msg):
        state["yaw"] = yaw_of(msg.pose.orientation)
        state["t"] = time.time()

    rospy.Subscriber(POSE_TOPIC, PoseStamped, cb, queue_size=1)
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

    rospy.loginfo("等待 %s …", POSE_TOPIC)
    t0 = time.time()
    while state["yaw"] is None and not rospy.is_shutdown():
        if time.time() - t0 > 10.0:
            sys.exit("收不到位姿 —— Aurora 有在跑嗎？")
        time.sleep(0.1)

    if args.plan is not None:
        target = plan_start_heading(args.plan)
        rospy.loginfo("目標 = %s 的起始航向 %.1f°", args.plan, math.degrees(target))
    elif args.target_deg is not None:
        target = math.radians(args.target_deg)
    else:
        target = state["yaw"] + math.radians(args.by_deg)
    target = (target + math.pi) % (2 * math.pi) - math.pi

    err0 = angdiff(target, state["yaw"])
    rospy.loginfo("現在 %.1f° → 目標 %.1f°（要轉 %+.1f°，%s）",
                  math.degrees(state["yaw"]), math.degrees(target),
                  math.degrees(err0), "左" if err0 > 0 else "右")

    rate = rospy.Rate(RATE_HZ)
    tol = math.radians(args.tol_deg)
    settle = 0
    estop = False
    t_start = time.time()
    rc = 1
    print("（空白鍵=急停/解除，q=放棄）")
    with Keyboard() as kb:
        while not rospy.is_shutdown():
            k = kb.read()
            if k == " ":
                estop = not estop
                print("\n[E-STOP]" if estop else "\n[解除]")
            elif k == "q":
                rospy.logwarn("使用者放棄")
                break

            tw = Twist()
            fresh = time.time() - state["t"] < POSE_TIMEOUT
            if estop or not fresh:
                pub.publish(tw)
                if not fresh:
                    rospy.logwarn_throttle(1.0, "位姿逾時 —— 停車")
                rate.sleep()
                continue

            err = angdiff(target, state["yaw"])
            if abs(err) <= tol:
                settle += 1
                pub.publish(tw)                      # 到位就先停，別在容差內抖
                if settle >= SETTLE_N:
                    rospy.loginfo("✓ 到位：航向 %.1f°，誤差 %+.1f°",
                                  math.degrees(state["yaw"]), math.degrees(err))
                    rc = 0
                    break
                rate.sleep()
                continue
            settle = 0

            if time.time() - t_start > args.timeout:
                rospy.logerr("逾時 %.0f s 還沒轉到（剩 %+.1f°）—— 停車。"
                             "輪子打滑或 --min-w 太小？", args.timeout,
                             math.degrees(err))
                break

            w = KP * err
            w = math.copysign(min(abs(w), args.max_w), w)
            if abs(w) < args.min_w:
                w = math.copysign(args.min_w, w)
            tw.angular.z = w
            pub.publish(tw)
            rospy.loginfo_throttle(0.5, "航向 %+.1f°  誤差 %+.1f°  w=%+.2f",
                                   math.degrees(state["yaw"]),
                                   math.degrees(err), w)
            rate.sleep()

    for _ in range(5):                               # 明確停車，不靠底盤逾時
        pub.publish(Twist())
        time.sleep(0.02)
    sys.exit(rc)


if __name__ == "__main__":
    main()
