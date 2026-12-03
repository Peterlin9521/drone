#!/usr/bin/env python3
"""G0:不用 ROS、不用飛控,量 MPC 跟隨控制核心(Follower + FollowMPC)在這台機器上每步要多久。

模擬情境:人以 1.3 m/s 走長方形,飛機是「速度命令 -> 一階延遲」的簡化模型,
相機量測 15 Hz、雜訊 0.3 m、偶爾丟幀。控制迴圈跟 mpc_follow2.py 一樣 20 Hz,
但這裡不等真實時間,跑完就印出每步耗時的分佈,另外印距離統計當作合理性檢查。

用法(PC 和 Pi 各跑一次比較):
  python3 bench_mpc.py                 # 預設 60 秒情境
  python3 bench_mpc.py --secs 120
  taskset -c 7 python3 bench_mpc.py    # 綁在指定核心(先看哪幾顆是 A76)
過關門檻(2026-12-02 修訂):p99 < 15 ms 且最慢 < 25 ms(控制週期 50 ms,最慢不能超過半個週期)
"""
import argparse, math, os, platform, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mpc_core import FollowMPC
from mpc_follow2 import Follower


def walker(t, v=1.3, L=12.0, W=8.0):
    """長方形路徑上的位置與速度"""
    per = 2 * (L + W); s = (v * t) % per
    for (x0, y0, dx, dy, n) in [(0, 0, 1, 0, L), (L, 0, 0, 1, W), (L, W, -1, 0, L), (0, W, 0, -1, W)]:
        if s <= n: return np.array([x0 + dx * s, y0 + dy * s]), np.array([dx * v, dy * v])
        s -= n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=60.0)
    ap.add_argument('--tau', type=float, default=0.35, help='飛機速度響應時間常數 (s)')
    ap.add_argument('--noise', type=float, default=0.3, help='目標量測雜訊 (m)')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)

    vmax, d, dmin = 2.0, 4.0, 2.5                      # 跟 mpc_follow2.py 的預設參數一致
    mpc = FollowMPC(vmax=vmax, r_du=6.0)
    f = Follower(mpc, d, dmin, 90.0, 1.5, 0.55, 2.5, 15.0, 0.7, 0.5, 1.5, 1.0, 0.8, 1.5, vmax)

    dt, cam_dt = 0.05, 1 / 15
    p = np.array([0.0, -d]); v = np.zeros(2); yaw = math.pi / 2
    t, t_cam = 0.0, 0.0
    ms, dist, status = [], [], []
    wall0 = time.perf_counter()
    while t < a.secs:
        w, _ = walker(t)
        if t >= t_cam:                                  # 相機量測(5% 丟幀)
            t_cam += cam_dt
            if rng.random() > 0.05:
                f.measure(w + rng.normal(0, a.noise, 2), t, 0.0, float(np.linalg.norm(w - p)))
        t0 = time.perf_counter()
        u, yr = f.step(p, v, yaw, t, dt)
        ms.append((time.perf_counter() - t0) * 1000)
        v = v + dt / a.tau * (u - v); p = p + v * dt; yaw += yr * dt    # 簡化的飛機模型
        dist.append(float(np.linalg.norm(w - p))); status.append(f.status)
        t += dt
    wall = time.perf_counter() - wall0

    ms = np.array(ms[20:]); dist = np.array(dist[int(len(dist) * 0.1):])
    try: aff = sorted(os.sched_getaffinity(0))
    except AttributeError: aff = '?'
    print('機器 %s  Python %s  可用核心 %s' % (platform.machine(), platform.python_version(), aff))
    print('MPC 每步耗時 (ms)  n=%d  平均 %.1f  中位 %.1f  p90 %.1f  p99 %.1f  最慢 %.1f' % (
        len(ms), ms.mean(), np.median(ms), np.percentile(ms, 90), np.percentile(ms, 99), ms.max()))
    print('超過 10 ms 的步數 %.1f%%   超過 50 ms(整個控制週期)%.1f%%' % (100 * np.mean(ms > 10), 100 * np.mean(ms > 50)))
    print('合理性檢查:距離 平均 %.2f  最近 %.2f m(目標 %.1f,下限 %.1f)  追蹤中 %.0f%%  安全層介入 %d 步' % (
        dist.mean(), dist.min(), d, dmin, 100 * np.mean(np.array(status) == 'track'), f.n_safe))
    ok = np.percentile(ms, 99) < 15 and ms.max() < 25
    print('G0 門檻 p99 < 15 ms 且最慢 < 25 ms:%s   (%.0f 秒情境用了 %.1f 秒)' % ('通過' if ok else '未通過', a.secs, wall))


if __name__ == '__main__':
    main()
