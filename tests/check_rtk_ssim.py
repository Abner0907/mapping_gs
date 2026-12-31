#!/usr/bin/env python3
"""Check alignment and compute luminance SSIM for two 51-view RTK exports."""
import argparse
import csv
from pathlib import Path

import cv2 as cv
import numpy as np


def read(file):
    gray = cv.imread(str(file), cv.IMREAD_GRAYSCALE)
    if gray is None:
        raise ValueError(f"Cannot read {file}")
    return gray.astype(np.float32)


def ssim(x, y):
    # 11 x 11 Gaussian SSIM, valid windows only. L = 255.
    def mean(a):
        return cv.GaussianBlur(a, (11, 11), 1.5)[5:-5, 5:-5]

    u, v = mean(x), mean(y)
    luma = (2 * u * v + 2.55**2) / (u * u + v * v + 2.55**2)
    structure = (2 * (mean(x * y) - u * v) + 7.65**2) / (
        mean(x * x) - u * u + mean(y * y) - v * v + 7.65**2
    )
    result = luma * structure
    h, w = x.shape
    r, c = np.ogrid[5:h - 5, 5:w - 5]
    rim = (r < h // 8) | (r >= h - h // 8) | (c < w // 8) | (c >= w - w // 8)
    return float(result.mean(dtype=np.float64)), float(result[rim].mean(dtype=np.float64))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("previous", type=Path)
    p.add_argument("current", type=Path)
    p.add_argument("csv", type=Path)
    args = p.parse_args()
    cv.setNumThreads(1)
    rows = []
    for i in range(1, 52):
        name = f"source-{i}.png"
        ref = read(args.previous / name)
        if not np.array_equal(read(args.current / name), ref):
            raise ValueError(f"Different reference for camera {i}")
        file = f"render-{i}.png"
        rows.append([i, *ssim(ref, read(args.previous / file)), *ssim(ref, read(args.current / file))])
    with args.csv.open("x", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["camera", "old_ssim", "old_rim_ssim", "new_ssim", "new_rim_ssim"])
        w.writerows(rows)
    v = np.array(rows)[:, 1:]
    print("Mean SSIM (previous, current), full image and rim", v.mean(axis=0).reshape(2, 2))
    print("Improved", (v[:, 2:] > v[:, :2]).sum(axis=0))


if __name__ == "__main__":
    main()
