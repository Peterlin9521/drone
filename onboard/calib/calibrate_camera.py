#!/usr/bin/env python3
"""相機標定第 2 步:用 calib_imgs/ 裡的棋盤格照片算內參。

輸出 u20cam_640x480.json(fx, fy, cx, cy, 畸變係數, 重投影誤差),
格式跟 ROS 的 CameraInfo 對得起來(K、D)。

用法:
  python3 calibrate_camera.py                       # 讀 ./calib_imgs/*.png
  python3 calibrate_camera.py --imgs calib_imgs --out u20cam_640x480.json
判斷:RMS 重投影誤差 < 0.5 px 很好,< 1.0 px 可用,更大就重拍。
棋盤格每格的實際大小不影響內參(只影響外參的尺度),所以螢幕上的格子不用量。
"""
import argparse, glob, json, os
import cv2
import numpy as np

PATTERN = (9, 6)
ap = argparse.ArgumentParser()
ap.add_argument('--imgs', default='calib_imgs')
ap.add_argument('--out', default='u20cam_640x480.json')
a = ap.parse_args()

files = sorted(glob.glob(os.path.join(a.imgs, '*.png')))
objp = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2)        # 單位 = 1 格
obj, img, used, size = [], [], [], None
crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)
for f in files:
    g = cv2.imread(f, cv2.IMREAD_GRAYSCALE); size = g.shape[::-1]
    ok, c = cv2.findChessboardCorners(g, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        print('  略過 %s(找不到棋盤格)' % f); continue
    c = cv2.cornerSubPix(g, c, (5, 5), (-1, -1), crit)
    obj.append(objp); img.append(c); used.append(f)
if len(used) < 8:
    raise SystemExit('只有 %d 張可用,至少要 8 張(建議 15–20 張)' % len(used))

rms, K, D, rv, tv = cv2.calibrateCamera(obj, img, size, None, None)
per = []
for o, i, r, t in zip(obj, img, rv, tv):
    p, _ = cv2.projectPoints(o, r, t, K, D)
    per.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, axis=1)))))
per = np.array(per)

# 覆蓋率:所有角點在畫面上分布到多大範圍
allp = np.concatenate(img).reshape(-1, 2)
cov_x = (allp[:, 0].max() - allp[:, 0].min()) / size[0]
cov_y = (allp[:, 1].max() - allp[:, 1].min()) / size[1]
hfov = 2 * np.degrees(np.arctan(size[0] / (2 * K[0, 0])))
vfov = 2 * np.degrees(np.arctan(size[1] / (2 * K[1, 1])))

print('用了 %d / %d 張,影像 %dx%d' % (len(used), len(files), size[0], size[1]))
print('RMS 重投影誤差 %.3f px(每張:中位 %.3f,最差 %.3f = %s)' % (rms, np.median(per), per.max(), os.path.basename(used[int(per.argmax())])))
print('fx %.1f  fy %.1f  cx %.1f  cy %.1f   (水平 FOV %.1f°,垂直 %.1f°)' % (K[0, 0], K[1, 1], K[0, 2], K[1, 2], hfov, vfov))
print('畸變 k1 %.4f  k2 %.4f  p1 %.4f  p2 %.4f  k3 %.4f' % tuple(D.ravel()[:5]))
print('角點覆蓋畫面:寬 %.0f%%  高 %.0f%%(兩個都 > 80%% 比較可靠,邊角的畸變才估得準)' % (100 * cov_x, 100 * cov_y))
verdict = '很好' if rms < 0.5 else ('可用' if rms < 1.0 else '偏大,建議重拍(拿穩、多拍邊角和傾斜角度)')
print('判斷:%s' % verdict)

json.dump({'width': size[0], 'height': size[1], 'K': K.tolist(), 'D': D.ravel().tolist(),
           'fx': K[0, 0], 'fy': K[1, 1], 'cx': K[0, 2], 'cy': K[1, 2],
           'rms_px': rms, 'n_images': len(used), 'hfov_deg': hfov, 'vfov_deg': vfov,
           'pattern_inner_corners': list(PATTERN), 'camera': 'Innomaker U20CAM, MJPG 640x480'},
          open(a.out, 'w'), indent=2)
print('存到 %s' % a.out)
