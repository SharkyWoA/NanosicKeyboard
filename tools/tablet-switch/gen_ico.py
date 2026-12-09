#!/usr/bin/env python3
"""Generate deterministic multi-size 32-bit RGBA app.ico for ShengTabletSwitch."""
import math
import struct
import sys
from pathlib import Path


def render_icon_rgba(size: int) -> bytes:
    buf = bytearray(size * size * 4)
    cr = size * 0.20

    def set_px(x: int, y: int, red: int, grn: int, blu: int, a: int) -> None:
        if 0 <= x < size and 0 <= y < size and a > 0:
            idx = ((size - 1 - y) * size + x) * 4  # bottom-up BGRA for ICO DIB
            oa = buf[idx + 3] / 255.0
            na = a / 255.0
            out_a = na + oa * (1.0 - na)
            if out_a > 0.0:
                buf[idx + 0] = int((blu * na + buf[idx + 0] * oa * (1.0 - na)) / out_a)
                buf[idx + 1] = int((grn * na + buf[idx + 1] * oa * (1.0 - na)) / out_a)
                buf[idx + 2] = int((red * na + buf[idx + 2] * oa * (1.0 - na)) / out_a)
                buf[idx + 3] = int(out_a * 255.0)

    def sd_rrect(px: float, py: float, x0: float, y0: float, x1: float, y1: float, rad: float) -> float:
        mx = (x0 + x1) * 0.5
        my = (y0 + y1) * 0.5
        hx = (x1 - x0) * 0.5 - rad
        hy = (y1 - y0) * 0.5 - rad
        dx = abs(px - mx) - hx
        dy = abs(py - my) - hy
        return math.hypot(max(dx, 0.0), max(dy, 0.0)) + min(max(dx, dy), 0.0) - rad

    pad = size * 0.06
    for y in range(size):
        for x in range(size):
            d = sd_rrect(x, y, pad, pad, size - 1 - pad, size - 1 - pad, cr)
            if d < 1.0:
                cov = max(0.0, min(1.0, 0.5 - d))
                t = (x + y) / (2.0 * size)
                set_px(x, y, int(18 * t), int(120 + 48 * t), int(212 + 30 * t), int(cov * 255))

            d_outer = sd_rrect(x, y, size * 0.20, size * 0.24, size * 0.80, size * 0.66, size * 0.06)
            d_inner = sd_rrect(x, y, size * 0.27, size * 0.31, size * 0.73, size * 0.59, size * 0.03)
            if d_outer < 1.0 and d_inner > -1.0:
                cov = max(0.0, min(1.0, 0.5 - d_outer)) * max(0.0, min(1.0, 0.5 + d_inner))
                set_px(x, y, 255, 255, 255, int(cov * 245))

            d_base = sd_rrect(x, y, size * 0.14, size * 0.72, size * 0.86, size * 0.80, size * 0.035)
            if d_base < 1.0:
                cov = max(0.0, min(1.0, 0.5 - d_base))
                set_px(x, y, 255, 255, 255, int(cov * 235))

    return bytes(buf)


def main() -> int:
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / "build" / "app.ico"
    out.parent.mkdir(parents=True, exist_ok=True)
    sizes = [16, 24, 32, 48, 64]
    images = []
    for s in sizes:
        rgba = render_icon_rgba(s)
        hdr = struct.pack("<IIIHHIIIIII", 40, s, s * 2, 1, 32, 0, len(rgba), 0, 0, 0, 0)
        and_row = ((s + 31) // 32) * 4
        images.append((s, hdr + rgba + b"\x00" * (and_row * s)))

    icondir = struct.pack("<HHH", 0, 1, len(images))
    offset = 6 + 16 * len(images)
    entries = b""
    blobs = b""
    for s, blob in images:
        w = s if s < 256 else 0
        entries += struct.pack("<BBBBHHII", w, w, 0, 0, 1, 32, len(blob), offset)
        offset += len(blob)
        blobs += blob
    out.write_bytes(icondir + entries + blobs)
    print(f"[OK] Generated {out} ({len(icondir + entries + blobs)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
