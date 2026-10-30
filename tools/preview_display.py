"""Render a 240x240 mock-up of the final status screen (layout reference)."""
import os
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "tools", "display_preview.png")

ASCII_FONT = r"C:\Windows\Fonts\consola.ttf"
CJK_FONT = r"C:\Windows\Fonts\simsun.ttc"

W, H = 240, 240
BG = (0, 0, 0)
TITLE_BG = (0x03, 0x39, 0x66)
WHITE = (255, 255, 255)
GRAY = (150, 150, 150)
RED = (255, 60, 60)
GREEN = (60, 220, 60)

ascii_font = ImageFont.truetype(ASCII_FONT, 14)
cjk_font = ImageFont.truetype(CJK_FONT, 16, index=0)

img = Image.new("RGB", (W, H), BG)
d = ImageDraw.Draw(img)


def line(x, y, parts):
    for s, color in parts:
        for ch in s:
            if ord(ch) < 0x80:
                d.text((x, y + 14), ch, font=ascii_font, fill=color, anchor="ls")
                x += 8
            else:
                d.text((x, y + 14), ch, font=cjk_font, fill=color, anchor="ls")
                x += 16


def width_of(parts):
    return sum(8 if ord(ch) < 0x80 else 16 for s, _ in parts for ch in s)


d.rectangle([0, 0, W - 1, 15], fill=TITLE_BG)
title = [("RRC-M4 履带车", WHITE)]
line((W - width_of(title)) // 2, 0, title)

rows = [
    [("电机左 目标 ", GRAY), ("+1.23", WHITE), (" rps", GRAY)],
    [("电机左 实际 ", GRAY), ("+1.20", WHITE), (" rps", GRAY)],
    [("电机左 脉宽 ", GRAY), ("+0456", WHITE)],
    [("电机左 编码 ", GRAY), ("+000123456", WHITE)],
    [("电机右 目标 ", GRAY), ("+1.23", WHITE), (" rps", GRAY)],
    [("电机右 实际 ", GRAY), ("NaN", RED), (" rps", GRAY)],
    [("电机右 脉宽 ", GRAY), ("NaN", RED)],
    [("电机右 编码 ", GRAY), ("+000123456", WHITE)],
    [("加速度 ", GRAY), ("+0.12", WHITE), (" ", GRAY), ("+0.05", WHITE), (" ", GRAY), ("+9.81", WHITE)],
    [("陀螺仪 ", GRAY), ("+0.012", WHITE), (" ", GRAY), ("+0.023", WHITE), (" ", GRAY), ("-0.034", WHITE)],
    [("电池 ", GRAY), ("12.34", WHITE), (" V", GRAY)],
    [("使能 ", GRAY), ("0", WHITE), (" 键1 ", GRAY), ("0", WHITE), (" 键2 ", GRAY), ("0", WHITE)],
    [("状态 ", GRAY), ("异常(2)", RED)],
    [("运行 ", GRAY), ("00:12:34", WHITE)],
]
for i, parts in enumerate(rows):
    line(4, 16 + i * 16, parts)

os.makedirs(os.path.dirname(OUT), exist_ok=True)
img.resize((W * 3, H * 3), Image.NEAREST).save(OUT)
print("saved", OUT)
