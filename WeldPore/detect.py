"""Inspect a weld region for approximately circular pore candidates."""
import argparse
import csv
import math
from pathlib import Path

import cv2 as cv
import numpy as np


def detect(gray, low=5, high=50, contrast=18, mode="dark", roi=None):
    x, y, w, h = roi or (0, 0, *gray.shape[::-1])
    if min(x, y) < 0 or min(w, h) <= 0 or x+w > gray.shape[1] or y+h > gray.shape[0]:
        raise ValueError("检测区域超出图像范围")
    patch = cv.GaussianBlur(gray[y:y+h, x:x+w], (5, 5), 1)
    # Estimate the local background at a scale larger than typical pores.
    background = cv.GaussianBlur(patch, (0, 0), high / 3)
    diff = cv.subtract(background, patch) if mode == "dark" else cv.subtract(patch, background)
    mask = cv.threshold(diff, contrast, 255, cv.THRESH_BINARY)[1]
    mask = cv.morphologyEx(mask, cv.MORPH_OPEN, cv.getStructuringElement(cv.MORPH_ELLIPSE, (3, 3)))
    hits = []
    for contour in cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)[0]:
        area = cv.contourArea(contour)
        diameter = 2 * math.sqrt(area / math.pi)
        if not low <= diameter <= high or area == 0:
            continue
        circularity = 4 * math.pi * area / cv.arcLength(contour, True)**2
        a, b = cv.minAreaRect(contour)[1]
        if circularity < .62 or min(a, b) < .55 * max(a, b):
            continue
        (u, v), radius = cv.minEnclosingCircle(contour)
        hits.append((round(x+u, 1), round(y+v, 1), round(diameter, 2),
                     area, round(circularity, 3), math.ceil(radius)))
    return sorted(hits)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("-o", type=Path, default=Path("results"))
    p.add_argument("--roi", nargs=4, type=int, metavar=("X", "Y", "W", "H"))
    p.add_argument("--mode", choices=["dark", "bright"], default="dark")
    p.add_argument("--contrast", type=int, default=18)
    p.add_argument("--low", type=int, default=5)
    p.add_argument("--high", type=int, default=50)
    args = p.parse_args()
    if not (0 < args.low <= args.high and 0 <= args.contrast < 255):
        p.error("请检查直径和对比度范围")
    src = args.source
    files = sorted(f for f in src.iterdir() if f.suffix.lower() in
                   {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}) if src.is_dir() else [src]
    if not files or not src.exists() or src.resolve() == args.o.resolve():
        p.error("请提供有效图片或图片目录，并使用独立输出目录")
    args.o.mkdir(parents=True, exist_ok=True)
    failed = False
    for file in files:
        try:
            image = cv.imdecode(np.fromfile(file, np.uint8), cv.IMREAD_COLOR)
            if image is None:
                raise ValueError("无法解码")
            hits = detect(cv.cvtColor(image, cv.COLOR_BGR2GRAY), args.low,
                          args.high, args.contrast, args.mode, args.roi)
            if args.roi:
                cv.rectangle(image, tuple(args.roi), (255, 190, 0), 1)
            with (args.o / (file.name + ".csv")).open("w", newline="", encoding="utf-8-sig") as out:
                writer = csv.writer(out)
                writer.writerow(["id", "x_px", "y_px", "diameter_px", "area_px2", "circularity"])
                for i, hit in enumerate(hits, 1):
                    writer.writerow([i, *hit[:-1]])
                    x, y, r = round(hit[0]), round(hit[1]), hit[-1]
                    cv.circle(image, (x, y), r+2, (0, 0, 255), 2)
                    cv.putText(image, str(i), (x+r, max(14, y-r)), 0, .5, (0, 255, 255), 1, cv.LINE_AA)
            cv.imencode(".png", image)[1].tofile(args.o / (file.name + ".marked.png"))
            print(file.name, "疑似气孔数量", len(hits))
        except (ValueError, OSError, cv.error) as exc:
            print(file, exc)
            failed = True
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
