#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Test pattern generator for VR HMD test rig ("shalash").
Generates stereoscopic calibration images (default: pattern_59.png, pattern_61.png, pattern_63.png).

Usage:
    python pattern.py --ipd 61
    python pattern.py --batch 59 61 63
"""

import argparse
import os
from PIL import Image, ImageDraw, ImageFont

# ==============================================================================
# CONSTANTS
# ==============================================================================
SCREEN_W_PX = 2400
SCREEN_H_PX = 1080
ACTIVE_W_MM = 154.0

PX_PER_MM = SCREEN_W_PX / ACTIVE_W_MM  # 15.5844 px/mm (also matches 1080 / 69.3 = 15.5844)
GRID_STEP_MM = 5.0
CIRCLE_RADII_MM = [10.0, 20.0, 30.0]

FONT_CANDIDATES = [
    r"C:\Windows\Fonts\consola.ttf",
    r"C:\Windows\Fonts\arial.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
]


def load_font(size_px):
    for p in FONT_CANDIDATES:
        if os.path.isfile(p):
            try:
                return ImageFont.truetype(p, size_px)
            except Exception:
                pass
    return ImageFont.load_default()


def draw_eye_pattern(half_w, height, cx_local, cy, ipd, side="L"):
    """Draw one eye's calibration pattern on a black half-canvas (clipped to half_w x height)."""
    img = Image.new("RGB", (half_w, height), (0, 0, 0))
    draw = ImageDraw.Draw(img)

    step_px = GRID_STEP_MM * PX_PER_MM

    # 1. 5 mm Grid centered at (cx_local, cy)
    grid_color = (45, 70, 90)
    k = 0
    while True:
        dx = k * step_px
        if cx_local + dx > half_w and cx_local - dx < 0:
            break
        if k > 0:
            for x in [cx_local - dx, cx_local + dx]:
                if 0 <= x < half_w:
                    xi = round(x)
                    draw.line([(xi, 0), (xi, height - 1)], fill=grid_color, width=1)
        k += 1

    k = 0
    while True:
        dy = k * step_px
        if cy + dy > height and cy - dy < 0:
            break
        if k > 0:
            for y in [cy - dy, cy + dy]:
                if 0 <= y < height:
                    yi = round(y)
                    draw.line([(0, yi), (half_w - 1, yi)], fill=grid_color, width=1)
        k += 1

    # 2. Concentric circles: 10, 20, 30 mm radii
    circle_colors = {
        10.0: (0, 200, 120),
        20.0: (0, 170, 255),
        30.0: (255, 160, 0),
    }
    for r_mm in CIRCLE_RADII_MM:
        r_px = r_mm * PX_PER_MM
        bbox = [cx_local - r_px, cy - r_px, cx_local + r_px, cy + r_px]
        draw.ellipse(bbox, outline=circle_colors[r_mm], width=2)

    # 3. Full crosshairs through optical center
    cross_color = (255, 60, 60)
    draw.line([(round(cx_local), 0), (round(cx_local), height - 1)], fill=cross_color, width=2)
    draw.line([(0, round(cy)), (half_w - 1, round(cy))], fill=cross_color, width=2)
    # Bright center target dot + inner ring
    draw.ellipse([cx_local - 6, cy - 6, cx_local + 6, cy + 6], outline=(255, 255, 255), width=2)

    # 4. Various text sizes (for focus sharpness check & edge blur comparison)
    text_specs = [
        # (offset_mm_x, offset_mm_y, font_px, text, color)
        (0.0, -4.5, 28, f"IPD {ipd:g}mm ({side})", (255, 255, 255)),
        (0.0, 4.5, 22, "FOCUS TEST 12345", (220, 255, 220)),
        (0.0, 8.0, 15, "Sharpness: ABCDE abcde 0123456789", (200, 220, 255)),
        (0.0, 11.2, 11, "Fine text: The quick brown fox 6/6", (180, 255, 255)),
        (0.0, -14.0, 18, "EDGE CHECK TOP (-14mm)", (255, 210, 120)),
        (0.0, 16.0, 18, "EDGE CHECK BOT (+16mm)", (255, 210, 120)),
        (-18.0, -7.0, 14, "L-EDGE", (255, 180, 180)),
        (18.0, -7.0, 14, "R-EDGE", (255, 180, 180)),
    ]
    for ox_mm, oy_mm, fsz, txt, col in text_specs:
        fnt = load_font(fsz)
        tx = cx_local + ox_mm * PX_PER_MM
        ty = cy + oy_mm * PX_PER_MM
        draw.text((tx, ty), txt, fill=col, font=fnt, anchor="mm")

    # 5. Eye marker: L at top of left pattern, R at bottom of right pattern
    fnt_lbl = load_font(44)
    if side == "L":
        draw.text((cx_local, 36), "L", fill=(255, 255, 0), font=fnt_lbl, anchor="mm")
    else:
        draw.text((cx_local, height - 36), "R", fill=(0, 255, 255), font=fnt_lbl, anchor="mm")

    # Subtle 1px divider border on inner edge
    if side == "L":
        draw.line([(half_w - 1, 0), (half_w - 1, height - 1)], fill=(90, 90, 90), width=1)
    else:
        draw.line([(0, 0), (0, height - 1)], fill=(90, 90, 90), width=1)

    return img


def generate_pattern(ipd, out_path):
    half_w = SCREEN_W_PX // 2
    cy = SCREEN_H_PX / 2.0
    offset_px = (ipd / 2.0) * PX_PER_MM

    # Left half: X_global = half_w - offset_px -> same in local [0..half_w]
    cx_l = half_w - offset_px
    # Right half: X_global = half_w + offset_px -> in local [0..half_w], cx_r = offset_px
    cx_r = offset_px

    left_img = draw_eye_pattern(half_w, SCREEN_H_PX, cx_l, cy, ipd, side="L")
    right_img = draw_eye_pattern(half_w, SCREEN_H_PX, cx_r, cy, ipd, side="R")

    full = Image.new("RGB", (SCREEN_W_PX, SCREEN_H_PX), (0, 0, 0))
    full.paste(left_img, (0, 0))
    full.paste(right_img, (half_w, 0))
    full.save(out_path)
    print(f"Saved {out_path} (IPD={ipd} mm, centers X_L={half_w - offset_px:.1f}, X_R={half_w + offset_px:.1f})")


def main():
    parser = argparse.ArgumentParser(description="Generate VR calibration test pattern")
    parser.add_argument("--ipd", type=float, default=61.0, help="IPD in mm (default: 61)")
    parser.add_argument("--out", type=str, default=None, help="Output PNG path")
    parser.add_argument("--batch", type=float, nargs="+", default=None,
                        help="Generate multiple IPDs (e.g. --batch 59 61 63)")
    args = parser.parse_args()

    out_dir = os.path.dirname(os.path.abspath(__file__))
    if args.batch:
        for ipd in args.batch:
            tag = int(ipd) if float(ipd).is_integer() else ipd
            generate_pattern(ipd, os.path.join(out_dir, f"pattern_{tag}.png"))
    else:
        tag = int(args.ipd) if float(args.ipd).is_integer() else args.ipd
        out_path = args.out or os.path.join(out_dir, f"pattern_{tag}.png")
        generate_pattern(args.ipd, out_path)


if __name__ == "__main__":
    main()
