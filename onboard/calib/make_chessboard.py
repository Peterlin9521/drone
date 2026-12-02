#!/usr/bin/env python3
"""產生螢幕用的棋盤格圖:10 x 7 格 => 9 x 6 個內角點,四周留白。
用法: python3 make_chessboard.py [寬 高]   (預設 1920 1080,改成你螢幕的解析度)"""
import sys
import numpy as np
from PIL import Image
W, H = (int(sys.argv[1]), int(sys.argv[2])) if len(sys.argv) == 3 else (1920, 1080)
COLS, ROWS = 10, 7
sq = min(W // (COLS + 2), H // (ROWS + 2))            # 每邊留一格白邊
img = np.full((H, W), 255, np.uint8)
x0, y0 = (W - COLS * sq) // 2, (H - ROWS * sq) // 2
for r in range(ROWS):
    for c in range(COLS):
        if (r + c) % 2 == 0:
            img[y0 + r * sq:y0 + (r + 1) * sq, x0 + c * sq:x0 + (c + 1) * sq] = 0
Image.fromarray(img).save('chessboard_%dx%d.png' % (W, H))
print('chessboard_%dx%d.png  每格 %d px,內角點 9 x 6' % (W, H, sq))
