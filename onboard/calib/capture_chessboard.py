#!/usr/bin/env python3
"""相機標定第 1 步:拍棋盤格照片(Pi 上跑,不需要螢幕)。

用跟 npu_stream.py 一樣的設定開相機(/dev/video0, MJPG 640x480),
每 0.2 秒找一次棋盤格(9 x 6 內角點)。找到、而且跟已存的照片「夠不一樣」
(位置、大小或角度有變)、畫面又夠穩(沒有晃動模糊)時,自動存一張。

預覽:手機或電腦瀏覽器開 http://<Pi 的 IP>:8080
  綠色角點 = 找到棋盤格;左上角顯示已存張數和提示

用法:
  python3 capture_chessboard.py            # 存到 ./calib_imgs/,目標 20 張
  python3 capture_chessboard.py --n 25 --dev 0
存滿會自動結束,也可以隨時 Ctrl-C。之後跑 calibrate_camera.py。
"""
import argparse, os, threading, time
import cv2
import numpy as np
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PATTERN = (9, 6)

ap = argparse.ArgumentParser()
ap.add_argument('--n', type=int, default=20, help='要存幾張')
ap.add_argument('--dev', type=int, default=0)
ap.add_argument('--out', default='calib_imgs')
ap.add_argument('--port', type=int, default=8080)
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)

cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
cap.set(cv2.CAP_PROP_FPS, 30)
ok, f = cap.read()
if not ok:
    raise SystemExit('打不開相機 /dev/video%d(是不是 npu_stream.py 還開著?)' % a.dev)
print('相機 %dx%d' % (f.shape[1], f.shape[0]))

latest, lock, done = None, threading.Lock(), threading.Event()
saved = []          # 每張已存照片的特徵:(中心x, 中心y, 大小, 角度)


def feature(c):
    p = c.reshape(-1, 2)
    cx, cy = p.mean(0)
    size = np.sqrt(cv2.contourArea(cv2.convexHull(p.astype(np.float32))))
    v = p[PATTERN[0] - 1] - p[0]                    # 第一排角點的方向
    return np.array([cx, cy, size, np.degrees(np.arctan2(v[1], v[0]))])


def different(ft):
    for s in saved:
        d = np.abs(ft - s)
        if d[0] < 60 and d[1] < 45 and d[2] < 30 and d[3] < 8:
            return False
    return True


def worker():
    global latest
    last_try, prev_c = 0.0, None
    while not done.is_set():
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05); continue
        show = frame.copy()
        msg = '%d / %d' % (len(saved), a.n)
        if time.time() - last_try > 0.2:
            last_try = time.time()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, c = cv2.findChessboardCorners(gray, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
            if found:
                cv2.drawChessboardCorners(show, PATTERN, c, found)
                ft = feature(c)
                still = prev_c is not None and np.abs(c - prev_c).max() < 1.5   # 跟上一次幾乎沒動 = 不模糊
                prev_c = c
                sharp = cv2.Laplacian(gray, cv2.CV_64F).var()
                if not still:
                    msg += '  hold still'
                elif not different(ft):
                    msg += '  move / tilt to a new pose'
                else:
                    name = os.path.join(a.out, 'img_%02d.png' % len(saved))
                    cv2.imwrite(name, frame)
                    saved.append(ft)
                    print('存了 %s  (中心 %.0f,%.0f  大小 %.0f px  角度 %.0f°  清晰度 %.0f)' % ((name,) + tuple(ft) + (sharp,)))
                    msg = '%d / %d  SAVED' % (len(saved), a.n)
                    if len(saved) >= a.n:
                        done.set()
            else:
                prev_c = None
                msg += '  no board'
        cv2.putText(show, msg, (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        ok, buf = cv2.imencode('.jpg', show, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with lock: latest = buf.tobytes()


class H(BaseHTTPRequestHandler):
    def log_message(self, *x): pass
    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame'); self.end_headers()
        try:
            while not done.is_set():
                with lock: j = latest
                if j:
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(j)).encode() + b'\r\n\r\n' + j + b'\r\n')
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError):
            pass


threading.Thread(target=worker, daemon=True).start()
srv = ThreadingHTTPServer(('0.0.0.0', a.port), H)
threading.Thread(target=srv.serve_forever, daemon=True).start()
print('預覽:瀏覽器開 http://<Pi 的 IP>:%d   目標 %d 張,Ctrl-C 可提早結束' % (a.port, a.n))
try:
    while not done.is_set(): time.sleep(0.2)
    print('存滿 %d 張,完成。下一步:python3 calibrate_camera.py' % a.n)
except KeyboardInterrupt:
    print('\n已存 %d 張' % len(saved))
done.set(); cap.release()
