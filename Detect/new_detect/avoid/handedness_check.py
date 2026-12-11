#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# =============================================================================
# handedness_check.py — 實體確認左右：在車子「左前方」約 1 m 放一個高於 40 cm 的
# 東西（或人站著），看各感測器說它在哪一邊。
#
#   RAW  : Aurora 點雲原始 X（光學座標慣例 X = 右）
#   TIER1: /obstacle_extent 的 lat（文件寫 右 = +）
#   LIDAR: /lidar_points（base_footprint，y = 左 +）
#
# 正確的話，物體在車子左邊時三個都要顯示 LEFT。
# =============================================================================
import time

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32MultiArray

st = {}


def main():
    rospy.init_node("handedness_check", anonymous=True)
    rospy.Subscriber("/aurora/rect/points", PointCloud2, lambda m: st.__setitem__("c", m),
                     queue_size=1, buff_size=2 ** 24)
    rospy.Subscriber("/obstacle_extent", Float32MultiArray,
                     lambda m: st.__setitem__("e", list(m.data)), queue_size=1)
    rospy.Subscriber("/lidar_points", Float32MultiArray,
                     lambda m: st.__setitem__("p", np.asarray(m.data).reshape(-1, 2)),
                     queue_size=1)
    print("把東西放在車子『左前方』約 1 m、偏左 0.4 m 左右，看三行是否都說 LEFT。Ctrl-C 結束")
    time.sleep(2)
    while not rospy.is_shutdown():
        out = []
        m = st.get("c")
        if m is not None:
            a = np.frombuffer(m.data, np.float32).reshape(-1, 3)
            a = a[np.isfinite(a).all(1)]
            # above the ground (camera 0.73 m up, Y down): Y < 0.73 - 0.15
            k = (a[:, 2] > 0.4) & (a[:, 2] < 1.8) & (a[:, 1] < 0.58) & (a[:, 1] > -0.3) \
                & (np.abs(a[:, 0]) < 0.9)
            if k.sum() > 20:
                near = a[k][np.argsort(a[k][:, 2])[:30]]
                x = float(np.median(near[:, 0]))
                out.append("RAW X  %+.2f -> %s" % (x, "RIGHT" if x > 0 else "LEFT"))
            else:
                out.append("RAW    nothing within 1.8 m")
        e = st.get("e")
        if e and e[6] > 0.5 and e[4] > 0.06 and e[0] < 2.0:
            out.append("TIER1 lat %+.2f -> %s" % (e[1], "RIGHT" if e[1] > 0 else "LEFT"))
        else:
            out.append("TIER1  nothing within 2 m")
        p = st.get("p")
        if p is not None:
            k = (p[:, 0] > 0.3) & (p[:, 0] < 2.0) & (np.abs(p[:, 1]) < 0.9)
            if k.sum() >= 3:
                q = p[k][np.argsort(p[k][:, 0])[:10]]
                y = float(np.median(q[:, 1]))
                out.append("LIDAR y %+.2f -> %s" % (y, "LEFT" if y > 0 else "RIGHT"))
            else:
                out.append("LIDAR  nothing within 2 m")
        print("   |   ".join(out))
        time.sleep(0.7)


if __name__ == "__main__":
    main()
