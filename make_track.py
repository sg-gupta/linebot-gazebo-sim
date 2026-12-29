#!/usr/bin/env python3
import math
import os
import sys
 
import numpy as np
from PIL import Image
 
# ---- knobs ---------------------------------------------------------------
SCALE = 2.0       # 1.0 = the real half-size track (747 x 460 mm, 10 mm line);
                  # 2.0 suits this bot (the 75 mm arcs are too tight at 1.0)
FADE_MM = 20.0    # width of the dark->white gradient across each edge.
                  # bigger = more gradual (try 10 .. 24). The line edge (50 %
                  # grey) stays where the real edge is, so the threshold still fits.
FLIP_Y = False    # True if the track looks upside down in Gazebo
FLIP_X = False    # True if it looks mirrored left-right
FLOOR_MM = 2000   # must match the plane size in track.sdf (2 m)
PX_PER_MM = 2     # texture resolution: 4000 x 4000 for the 2 m floor
# --------------------------------------------------------------------------
 
LINE_MM = 10.0 * SCALE      # line width (50 % point of the gradient)
R = 75.0                    # arc radius of the original drawing, mm
 
# Centreline of the original drawing, in mm, y up, one closed loop.
# ("L", x0, y0, x1, y1)           straight line
# ("A", cx, cy, a_start, a_end)   arc of radius R, angles in degrees
#                                 (end < start means clockwise)
LOOP = [
    ("L", 126.5, 72, 501.5, 72),          # bottom straight
    ("A", 501.5, 147, -90, -45),          # up into the crossing
    ("L", 554.5, 94, 660.5, 200),         # diagonal 1
    ("A", 713.5, 147, 135, -135),         # right-hand loop (270 deg, clockwise)
    ("L", 660.5, 94, 554.5, 200),         # diagonal 2 (crosses diagonal 1)
    ("A", 501.5, 147, 45, 90),
    ("L", 501.5, 222, 336.5, 222),        # second straight
    ("A", 336.5, 297, -90, -270),         # left-bulging half circle
    ("L", 336.5, 372, 713.5, 372),        # third straight
    ("A", 713.5, 447, -90, 90),           # right U-turn
    ("L", 713.5, 522, 126.5, 522),        # top straight
    ("A", 126.5, 447, 90, 270),           # left U-turn
    ("A", 126.5, 297, 90, -90),           # right-bulging half circle
    ("A", 126.5, 147, 90, 270),           # bottom-left U-turn, back to the start
]
CX, CY = 420.0, 297.0       # centre of the drawing (bounding box), mm
 
 
def to_world(x, y):
    """drawing mm (y up, drawing centre at CX,CY) -> floor mm, scaled"""
    return (x - CX) * SCALE, (y - CY) * SCALE
 
 
def primitives():
    """The loop as distance-field primitives in floor mm."""
    prims = []
    for seg in LOOP:
        if seg[0] == "L":
            _, x0, y0, x1, y1 = seg
            prims.append(("L", *to_world(x0, y0), *to_world(x1, y1)))
        else:
            _, cx, cy, a0, a1 = seg
            wx, wy = to_world(cx, cy)
            lo, hi = sorted((math.radians(a0), math.radians(a1)))
            prims.append(("A", wx, wy, R * SCALE, lo, hi))
    return prims
 
 
def dist_to_primitive(p, X, Y):
    """Distance (mm) from every pixel position (X, Y) to one line or arc."""
    if p[0] == "L":
        _, x0, y0, x1, y1 = p
        dx, dy = x1 - x0, y1 - y0
        t = np.clip(((X - x0) * dx + (Y - y0) * dy) / (dx * dx + dy * dy), 0.0, 1.0)
        return np.hypot(X - (x0 + t * dx), Y - (y0 + t * dy))
    _, cx, cy, r, lo, hi = p
    vx, vy = X - cx, Y - cy
    ang = np.arctan2(vy, vx)
    inside = np.mod(ang - lo, 2 * math.pi) <= (hi - lo)
    d_arc = np.abs(np.hypot(vx, vy) - r)
    d_end = np.minimum(
        np.hypot(X - (cx + r * math.cos(lo)), Y - (cy + r * math.sin(lo))),
        np.hypot(X - (cx + r * math.cos(hi)), Y - (cy + r * math.sin(hi))))
    return np.where(inside, d_arc, d_end)
 
 
def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, "worlds", "track.png")
    side = FLOOR_MM * PX_PER_MM
 
    prims = primitives()
    # bounding box of the track in floor mm (arcs approximated by their circles)
    xs, ys = [], []
    for p in prims:
        if p[0] == "L":
            xs += [p[1], p[3]]; ys += [p[2], p[4]]
        else:
            xs += [p[1] - p[3], p[1] + p[3]]; ys += [p[2] - p[3], p[2] + p[3]]
    reach = LINE_MM / 2 + FADE_MM / 2         # beyond this it is plain white
    if max(map(abs, xs + ys)) + reach > FLOOR_MM / 2:
        sys.exit("track does not fit on the floor: lower SCALE")
 
    px0 = int((min(xs) - reach) * PX_PER_MM + side / 2) - 2
    px1 = int((max(xs) + reach) * PX_PER_MM + side / 2) + 2
    py0 = int(side / 2 - (max(ys) + reach) * PX_PER_MM) - 2
    py1 = int(side / 2 - (min(ys) - reach) * PX_PER_MM) + 2
 
    h, F = LINE_MM / 2, FADE_MM
    img = np.full((side, side), 255, dtype=np.uint8)
    cols = (np.arange(px0, px1) + 0.5 - side / 2) / PX_PER_MM
    for r0 in range(py0, py1, 256):                       # chunks keep memory small
        r1 = min(r0 + 256, py1)
        rows = (side / 2 - (np.arange(r0, r1) + 0.5)) / PX_PER_MM
        X, Y = np.meshgrid(cols, rows)
        d = np.full(X.shape, 1e9)
        for p in prims:
            d = np.minimum(d, dist_to_primitive(p, X, Y))
        # grey 0 at the line core, 255 outside, 50 % exactly at distance h
        t = np.clip((d - (h - F / 2)) / F, 0.0, 1.0)
        img[r0:r1, px0:px1] = np.round(255 * t * t * (3 - 2 * t)).astype(np.uint8)
 
    pic = Image.fromarray(img, "L")
    if FLIP_Y:
        pic = pic.transpose(Image.FLIP_TOP_BOTTOM)
    if FLIP_X:
        pic = pic.transpose(Image.FLIP_LEFT_RIGHT)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    pic.convert("RGB").save(out)
 
    print(f"track {max(xs)-min(xs)+LINE_MM:.0f} x {max(ys)-min(ys)+LINE_MM:.0f} mm, "
          f"line {LINE_MM:.0f} mm, gradient {FADE_MM:.0f} mm, saved {out}")
    print(f"spawn on the bottom straight:  spawn_x:=-0.05  spawn_y:={min(ys)/1000:.3f}")
 
 
main()
 