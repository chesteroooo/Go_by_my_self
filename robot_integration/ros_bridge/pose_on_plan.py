"""
把一個位姿投影到示教路徑上：走到第幾公尺、離路徑多遠。

車子沒有在跑 leg 的時候，follower 沒有進度可以回報 —— 但車仍然停在某個地方。
這裡用「目前載入的那張圖對應的 plan」把位姿換算成里程，讓停著的車在地圖上
也有位置。

投影到**線段**上而不是只取最近的航點：A_B 的 281 個點分布在 164.7 m，點距約
0.6 m，只取最近點會有到 0.3 m 的誤差，而 lateralM 是用來判斷「這個位置可不可
信」的，不能先天帶著那種誤差。
"""

import numpy as np

# 離路徑超過這個距離就不回報位置。車子可能被搬走、可能重定位到別條路上 ——
# 那時候「不知道」比「猜一個」誠實，contract 的 route 本來就允許是 null。
MAX_LATERAL_M = 5.0

# 位姿超過這個秒數就不拿來報位置。get_pose() 會一直記著最後一筆、永遠不過期
# （對比 get_speed()：回授超過 2 秒就回 None），而換圖期間位姿本來就會停 60–80
# 秒。少了這道門檻，一筆十分鐘前的位姿照樣會投影出很小的 lateralM，網站就自信
# 地把車畫在它早就離開的地方。
MAX_POSE_AGE_S = 5.0


def project_pose_onto_plan(wp, cum, x, y, max_lateral_m=MAX_LATERAL_M):
    """
    回傳 {"progress", "lateralM", "arcM"}；投影不可信時回 None。

    wp  : (N,2) 航點
    cum : (N,) 每個航點的累積里程，load_plan 已經算好
    """
    if wp is None or len(wp) < 2:
        return None
    total = float(cum[-1])
    if total <= 0.0:
        return None

    here = np.asarray([float(x), float(y)])
    a = np.asarray(wp[:-1], dtype=float)
    b = np.asarray(wp[1:], dtype=float)
    ab = b - a
    length_sq = (ab * ab).sum(axis=1)
    # 重複的航點會讓分母是 0；那一段長度為零，投影參數取 0 即可。
    safe = np.where(length_sq > 0.0, length_sq, 1.0)
    t = (((here - a) * ab).sum(axis=1)) / safe
    t = np.clip(np.where(length_sq > 0.0, t, 0.0), 0.0, 1.0)

    foot = a + t[:, None] * ab
    away = np.linalg.norm(foot - here, axis=1)
    i = int(np.argmin(away))
    lateral = float(away[i])
    if lateral > max_lateral_m:
        return None

    arc = float(cum[i]) + float(t[i]) * float(np.sqrt(length_sq[i]))
    arc = min(max(arc, 0.0), total)
    return {"progress": arc / total, "lateralM": lateral, "arcM": arc}
