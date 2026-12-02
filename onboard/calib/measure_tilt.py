#!/usr/bin/env python3
"""量 USB 相機在機身上的俯角(往下看幾度)。

做法:飛機放平,前方牆上(或地上)貼一個十字標記,量好
  --dist  鏡頭到標記的「水平」距離 (m)
  --drop  標記比鏡頭「低」多少 (m);標記在地上時就是鏡頭離地高度
然後用手機/電腦瀏覽器開 http://<Pi 的 IP>:8080 ,在畫面上點十字中心,
頁面會顯示俯角。點幾次取平均比較準(可以多點幾次,下面會累計)。

原理:標記方向在水平面下 atan(drop/dist);相機光軸再往上看 atan(y),
y 是十字中心「去畸變」後的正規化座標 → 俯角 = atan(drop/dist) - atan(y)。
(標記左右偏一點沒關係,公式跟左右位置無關;但要假設飛機沒有側傾)

用法:
  python3 measure_tilt.py --dist 2.00 --drop 0.50
  python3 measure_tilt.py --dist 2.00 --drop 0.50 --calib ../config/u20cam_640x480.json
"""
import argparse, json, math, threading, time, urllib.parse
import cv2
import numpy as np
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ap = argparse.ArgumentParser()
ap.add_argument('--dist', type=float, required=True, help='鏡頭到標記的水平距離 (m)')
ap.add_argument('--drop', type=float, required=True, help='標記比鏡頭低多少 (m)')
ap.add_argument('--calib', default='../config/u20cam_640x480.json')
ap.add_argument('--dev', type=int, default=0)
ap.add_argument('--port', type=int, default=8080)
a = ap.parse_args()

C = json.load(open(a.calib))
K, D = np.array(C['K']), np.array(C['D'])
base = math.degrees(math.atan2(a.drop, a.dist))

cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
if not cap.read()[0]:
    raise SystemExit('打不開相機(npu_stream.py 或其他程式是不是還開著?)')

latest, lock, clicks = None, threading.Lock(), []


def tilt_at(u, v):
    p = cv2.undistortPoints(np.array([[[u, v]]], float), K, D).ravel()     # 正規化 (x, y)
    return base - math.degrees(math.atan(p[1])), p


def grab():
    global latest
    while True:
        ok, f = cap.read()
        if not ok:
            time.sleep(0.05); continue
        for x in range(0, 640, 40): cv2.line(f, (x, 0), (x, 479), (80, 80, 80), 1)
        for y in range(0, 480, 40): cv2.line(f, (0, y), (639, y), (80, 80, 80), 1)
        for (u, v, _) in clicks[-10:]: cv2.drawMarker(f, (int(u), int(v)), (0, 0, 255), cv2.MARKER_CROSS, 14, 1)
        ok, b = cv2.imencode('.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            with lock: latest = b.tobytes()


PAGE = """<!doctype html><meta name=viewport content="width=device-width,initial-scale=1">
<body style="font-family:sans-serif;margin:8px">
<div>點十字標記的中心(可以先用兩指放大再點)</div>
<img id=im src="/frame.jpg" style="width:100%%;max-width:960px;touch-action:pinch-zoom;border:1px solid #888">
<pre id=out style="font-size:15px">水平距離 %.3f m,低 %.3f m → 標記在水平面下 %.2f°</pre>
<button onclick="fetch('/reset').then(r=>r.text()).then(t=>out.textContent=t)">清除</button>
<script>
setInterval(()=>{im.src='/frame.jpg?'+Date.now()},300);
im.onclick=e=>{const r=im.getBoundingClientRect();
 const u=(e.clientX-r.left)*640/r.width, v=(e.clientY-r.top)*480/r.height;
 fetch('/click?u='+u.toFixed(1)+'&v='+v.toFixed(1)).then(r=>r.text()).then(t=>out.textContent=t)};
</script>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *x): pass
    def _send(self, body, ctype='text/plain; charset=utf-8'):
        b = body if isinstance(body, bytes) else body.encode()
        self.send_response(200); self.send_header('Content-Type', ctype)
        self.send_header('Cache-Control', 'no-store'); self.end_headers(); self.wfile.write(b)
    def do_GET(self):
        u = urllib.parse.urlparse(self.path); q = urllib.parse.parse_qs(u.query)
        if u.path == '/':
            self._send(PAGE % (a.dist, a.drop, base), 'text/html; charset=utf-8')
        elif u.path == '/frame.jpg':
            with lock: j = latest
            self._send(j or b'', 'image/jpeg')
        elif u.path == '/click':
            uu, vv = float(q['u'][0]), float(q['v'][0])
            t, p = tilt_at(uu, vv); clicks.append((uu, vv, t))
            ts = np.array([c[2] for c in clicks])
            msg = ('這次:像素 (%.0f, %.0f) → 去畸變 y = %.4f → 俯角 %.2f°\n'
                   '累計 %d 次:平均 %.2f°,標準差 %.2f°' % (uu, vv, p[1], t, len(ts), ts.mean(), ts.std()))
            print(msg.replace('\n', '   ')); self._send(msg)
        elif u.path == '/reset':
            clicks.clear(); self._send('已清除')
        else:
            self.send_error(404)


threading.Thread(target=grab, daemon=True).start()
print('標記在水平面下 %.2f°。瀏覽器開 http://<Pi 的 IP>:%d ,點十字中心。Ctrl-C 結束' % (base, a.port))
try:
    ThreadingHTTPServer(('0.0.0.0', a.port), H).serve_forever()
except KeyboardInterrupt:
    if clicks:
        ts = np.array([c[2] for c in clicks])
        print('\n結果:俯角 %.2f° ± %.2f°(%d 次)' % (ts.mean(), ts.std(), len(ts)))
