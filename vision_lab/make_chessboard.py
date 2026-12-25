#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成标定用棋盘格：9x6 内角点（10x7 方格），方格 25 mm，按 100% 打印即为实际尺寸。"""
import os
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "assets", "chessboard_9x6_25mm.png")

COLS, ROWS = 10, 7          # 方格数（内角点为 9x6）
SQUARE_MM = 25
DPI = 300
MARGIN_MM = 15
SQUARE_PX = int(round(SQUARE_MM / 25.4 * DPI))
MARGIN_PX = int(round(MARGIN_MM / 25.4 * DPI))


def main():
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    w = COLS * SQUARE_PX + 2 * MARGIN_PX
    h = ROWS * SQUARE_PX + 2 * MARGIN_PX
    img = Image.new("RGB", (w, h), "white")
    draw = ImageDraw.Draw(img)
    for r in range(ROWS):
        for c in range(COLS):
            if (r + c) % 2 == 0:
                x0 = MARGIN_PX + c * SQUARE_PX
                y0 = MARGIN_PX + r * SQUARE_PX
                draw.rectangle([x0, y0, x0 + SQUARE_PX - 1, y0 + SQUARE_PX - 1], fill="black")
    img.save(OUT, dpi=(DPI, DPI))
    print("saved:", OUT)
    print("size: %dx%d px, %d DPI, squares %dx%d, %.0f mm/square, board %.0fx%.0f mm"
          % (w, h, DPI, COLS, ROWS, SQUARE_MM, COLS * SQUARE_MM, ROWS * SQUARE_MM))


if __name__ == "__main__":
    main()
