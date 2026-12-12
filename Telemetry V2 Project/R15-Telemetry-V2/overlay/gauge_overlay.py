#!/usr/bin/env python3
"""
Telemetry V2 - dash overlay
===========================
Give it your DJI clip and the ride log; it writes the clip with the dash
burned in. The camera starts the log, and the log's "cam" column marks
exactly when the camera was recording, so no manual sync.

The tach design (default) has a g-g circle on the right: lateral g
(left/right) against longitudinal g (accel up, braking down), rings at
0.5 g and 1.0 g, with a 1.5 s fading trail.

    python gauge_overlay.py DJI_20261124_0001_D.MP4 ride_012.csv
      -> DJI_20261124_0001_D_dash.mp4

If one log holds several recordings (camera started/stopped more than once
while the log ran), the script picks the recording whose length matches
the clip. Force one with --clip 2.

One-time lag check (optional): blip the throttle hard while stopped, right
after you start recording. Then
    python gauge_overlay.py DJI_xxx.MP4 ride_012.csv --blips
prints the blip time as the DATA sees it (seconds from video start). Find
the blip in the video (it is loud), and if they differ, save the difference:
    python gauge_overlay.py --save-lag 0.4      (video blip - data blip)
Every later render uses it automatically (stored in dash_lag.txt next to
this script). Re-check only if the dash looks early/late.

Other options
    --alpha          transparent ProRes 4444 .mov of the dash only (for an editor)
    --preview 30     one PNG of the dash at 30 s into the video, then exit
    --start 600      clip starts 600 s into the recording (camera split a long
                     recording into several files: give the earlier files' total)
    --x / --y        dash position in pixels (default: bottom-left, 120 px margin)
    --style bar      dash design: tach (default, round rev counter + g-g circle), bar, strip
    --no-gg          tach without the g-g circle (narrow panel)
    --scale 0.8      shrink (or grow) the whole dash

Reads both log kinds:
  * ride_NNN.csv from OS v2.1/2.2 (rpm, speed, gear, coolant, lean, g, cam)
  * can_NNN.csv from the CAN test sketch (no lean/g/cam: use --sync/--video-sync)

Needs: Python 3.9+, pip install pandas numpy pillow, and ffmpeg + ffprobe on PATH.
"""
import argparse
import json
import math
import os
import subprocess
import sys

import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

LAG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dash_lag.txt")

# ------------------------------------------------------------ R15 constants
RPM_DIV = 2.56
SPEED_DIV = 8.0
GEAR_K = [222.0, 143.0, 103.0, 85.0, 70.0, 62.5]  # rpm per km/h, gears 1..6
GEAR_TOL = 0.07
RPM_MAX = 11000
RPM_AMBER = 7000
RPM_RED = 9000
THR_FULL = 100.0      # raw 0x23E byte 3 value drawn as a full throttle bar

PANEL_W, PANEL_H = 1600, 520
FULL_W, FULL_H = 3840, 2160

# ------------------------------------------------------------ colours (RGBA)
BG = (12, 14, 18, 165)
FG = (240, 244, 248, 255)
DIM = (150, 158, 168, 255)
TRACK = (60, 66, 74, 220)
GREEN = (63, 205, 90, 255)
AMBER = (240, 175, 40, 255)
RED = (248, 72, 62, 255)
BLUE = (88, 166, 255, 255)

# ------------------------------------------------------------ g-g circle
GG_ON = True           # --no-gg turns it off
GG_MAX = 1.3           # g at the edge of the g-g circle
GG_TRAIL_S = 1.5       # seconds of trail


# ================================================================ loading
def load_ride(df):
    t = (df["t_ms"] - df["t_ms"].iloc[0]) / 1000.0
    out = pd.DataFrame({"t": t})
    out["rpm"] = df.get("rpm", 0)
    out["kmh"] = df.get("speed_kmh", 0)
    out["gear"] = 0                      # recalculated below with the latest gear rules
    out["cool"] = df.get("coolant_C", np.nan)
    out["lean"] = df.get("lean_deg", np.nan)
    out["lat"] = df.get("a_lat_g", np.nan)
    out["lon"] = df.get("a_lon_g", np.nan)
    out["cam"] = df.get("cam", 0)
    out["thr"] = smooth_throttle(out["t"].values, df.get("load_raw", pd.Series(np.nan, index=df.index)).values)
    out = out.fillna({"rpm": 0, "kmh": 0, "cam": 0})
    out["gear"] = calc_gear(out["t"].values, out["rpm"].values.astype(float), out["kmh"].values.astype(float))
    return out


def load_can(df):
    df = df.copy()
    df["id"] = df["id"].astype(str).str.upper().str.lstrip("0X")
    df["t"] = (df["t_ms"] - df["t_ms"].iloc[0]) / 1000.0

    def field(cid, fn):
        d = df[df["id"] == cid]
        if d.empty:
            return pd.Series(dtype=float)
        vals = d["data"].astype(str).apply(lambda h: fn(bytes.fromhex(h)))
        return pd.Series(vals.values, index=d["t"].values)

    rpm = field("209", lambda b: ((b[0] << 8) | b[1]) / RPM_DIV)
    spd = field("758", lambda b: (b[0] | (b[1] << 8)) / SPEED_DIV)
    cool = field("23E", lambda b: b[0] - 100)
    thr = field("23E", lambda b: b[3])

    grid = np.arange(0, df["t"].max(), 0.05)
    out = pd.DataFrame({"t": grid})
    for name, s in (("rpm", rpm), ("kmh", spd), ("cool", cool)):
        out[name] = np.interp(grid, s.index, s.values) if len(s) else np.nan
    out["gear"] = calc_gear(out["t"].values, out["rpm"].values, out["kmh"].values)
    out["lean"] = np.nan
    out["lat"] = np.nan
    out["lon"] = np.nan
    out["cam"] = 0
    out["thr"] = smooth_throttle(grid, np.interp(grid, thr.index, thr.values) if len(thr) else np.full(len(grid), np.nan))
    return out.fillna({"rpm": 0, "kmh": 0})


def smooth_throttle(t, raw):
    """The bike sends its throttle/load value only once a second (0x23E byte 3).
    Draw a straight line between those updates so the bar glides instead of jumping.
    Returns 0..1 (raw 0..THR_FULL), NaN where there is no data."""
    raw = np.asarray(raw, dtype=float)
    ok = ~np.isnan(raw)
    if ok.sum() < 2:
        return np.full(len(t), np.nan)
    tt, rr = np.asarray(t)[ok], raw[ok]
    chg = np.flatnonzero(np.diff(rr) != 0) + 1                 # moments a new value arrived
    kt = np.concatenate(([tt[0]], tt[chg], [tt[-1]]))
    kv = np.concatenate(([rr[0]], rr[chg], [rr[-1]]))
    return np.clip(np.interp(t, kt, kv) / THR_FULL, 0, 1)


def calc_gear(t, rpm, kmh):
    """Same rules as the firmware (OS v2.2):
    - a gear must be seen for 250 ms before it is shown
    - no upshift while decelerating (clutch-in downshifts briefly look like a higher gear)
    - near-idle rpm while rolling = clutch in: hold the last gear
    - no match while rolling: hold the last gear for 1.5 s, then '-'
    - stopped for 1 s: '-'"""
    gear = np.zeros(len(t), dtype=int)
    cur, cand, cand_since, slow_since, miss_since = 0, 0, 0.0, None, None
    k = np.array(GEAR_K)
    for i in range(len(t)):
        j = np.searchsorted(t, t[i] - 1.0)
        slope = (kmh[i] - kmh[j]) / max(t[i] - t[j], 1e-3)          # km/h per s
        if kmh[i] < 3:
            slow_since = t[i] if slow_since is None else slow_since
            if t[i] - slow_since > 1.0:
                cur = 0
            cand, cand_since, miss_since = 0, t[i], None
        else:
            slow_since = None
            c = 0
            if rpm[i] >= 1500:
                d = np.abs(np.log(rpm[i] / kmh[i] / k))
                jj = int(np.argmin(d))
                c = jj + 1 if d[jj] < GEAR_TOL else 0
            if c and cur and c > cur and slope < -3:
                c = 0                                                # upshift while slowing = clutch slip
            if c != cand:
                cand, cand_since = c, t[i]
            if cand:
                miss_since = None
                if cand != cur and t[i] - cand_since >= 0.25:
                    cur = cand
            else:
                miss_since = t[i] if miss_since is None else miss_since
                if t[i] - miss_since >= 1.5:
                    cur = 0
        gear[i] = cur
    return gear


def load(path):
    df = pd.read_csv(path, dtype={"id": str, "data": str})
    if "id" in df.columns and "data" in df.columns:
        print("Detected raw CAN log (no lean / g in this file).")
        d = load_can(df)
    else:
        print("Detected ride log.")
        d = load_ride(df)
    d = d.sort_values("t").reset_index(drop=True)
    # trip distance from speed
    dt = np.diff(d["t"].values, prepend=d["t"].values[0])
    d["trip"] = np.cumsum(d["kmh"].values / 3.6 * dt)
    return d


# ================================================================ sampling
class Sampler:
    def __init__(self, d):
        self.t = d["t"].values
        self.d = d
        self.cols = {c: d[c].values.astype(float) for c in d.columns if c != "t"}

    def at(self, ts):
        out = {}
        i = int(np.clip(np.searchsorted(self.t, ts), 0, len(self.t) - 1))
        for c, v in self.cols.items():
            if c == "gear":
                out[c] = int(v[max(0, i - 1)]) if ts >= self.t[0] else 0
            elif np.all(np.isnan(v)):
                out[c] = None
            else:
                out[c] = float(np.interp(ts, self.t, v))
        return out

    def trail(self, ts, span, n=24):
        """(lat, lon) over the last `span` seconds, oldest first, for the g-g trail."""
        if "lat" not in self.cols or np.all(np.isnan(self.cols["lat"])):
            return []
        tt = np.linspace(ts - span, ts, n)
        tt = tt[(tt >= self.t[0]) & (tt <= self.t[-1])]
        return list(zip(np.interp(tt, self.t, self.cols["lat"]), np.interp(tt, self.t, self.cols["lon"])))


# ================================================================ drawing
def find_font(bold=True):
    names = (["DejaVuSans-Bold.ttf", "arialbd.ttf", "seguisb.ttf", "Arial Bold.ttf",
              "Helvetica-Bold.ttf"] if bold else
             ["DejaVuSans.ttf", "arial.ttf", "segoeui.ttf", "Arial.ttf", "Helvetica.ttf"])
    dirs = ["", "C:/Windows/Fonts/", "/usr/share/fonts/truetype/dejavu/",
            "/Library/Fonts/", "/System/Library/Fonts/Supplemental/"]
    for n in names:
        for d in dirs:
            try:
                ImageFont.truetype(d + n, 20)
                return d + n
            except OSError:
                continue
    return None


FONT_B = find_font(True)
FONT_R = find_font(False)
_cache = {}


def font(size, bold=True):
    key = (size, bold)
    if key not in _cache:
        path = FONT_B if bold else FONT_R
        _cache[key] = ImageFont.truetype(path, size) if path else ImageFont.load_default(size)
    return _cache[key]


def text(dr, xy, s, size, fill=FG, anchor="la", bold=True):
    dr.text(xy, s, font=font(size, bold), fill=fill, anchor=anchor)


def rpm_colour(r):
    return RED if r >= RPM_RED else AMBER if r >= RPM_AMBER else GREEN


def zone_dim(r):
    """Unlit colour of the rev band at rpm r: dim green / yellow / red, so the zones always show."""
    return (110, 30, 28, 230) if r >= RPM_RED else (95, 72, 22, 230) if r >= RPM_AMBER else (28, 74, 40, 230)


def gear_box(dr, box, g, size):
    x0, y0, x1, y1 = box
    dr.rounded_rectangle(box, radius=int((x1 - x0) * 0.12), outline=FG, width=6)
    text(dr, ((x0 + x1) / 2, (y0 + y1) / 2 + size * 0.03), str(g) if g > 0 else "–", size, FG, "mm")


def lean_arc(dr, cx, cy, r, lean, width=26, big=96, small=30):
    lean = max(-65.0, min(65.0, lean))
    bb = (cx - r, cy - r, cx + r, cy + r)
    dr.arc(bb, 210, 330, fill=TRACK, width=width)                      # -60..+60 deg
    if abs(lean) > 0.5:
        a0, a1 = sorted((270, 270 + lean))
        dr.arc(bb, a0, a1, fill=RED if abs(lean) > 45 else GREEN, width=width)
    for d in range(-60, 61, 15):
        a = math.radians(270 + d)
        dr.line((cx + (r - width - 14) * math.cos(a), cy + (r - width - 14) * math.sin(a),
                 cx + (r - width + 4) * math.cos(a), cy + (r - width + 4) * math.sin(a)), fill=DIM, width=4)
    a = math.radians(270 + lean)
    dr.line((cx + (r - 3 * width) * math.cos(a), cy + (r - 3 * width) * math.sin(a),
             cx + (r + width * 0.6) * math.cos(a), cy + (r + width * 0.6) * math.sin(a)), fill=FG, width=12)
    side = "R" if lean >= 0 else "L"
    text(dr, (cx, cy - r * 0.40), f"{side} {abs(lean):.0f}°", big, FG, "mm")
    text(dr, (cx, cy - r * 0.40 + big * 0.72), "LEAN", small, DIM, "mm", bold=False)


def info_text(v):
    info = []
    if v.get("cool") is not None:
        info.append(f"{v['cool']:.0f}°C")
    info.append(f"{v['trip'] / 1000:.1f} km")
    return "   ".join(info)


# ---------------------------------------------------------------- style: bar
def draw_bar(v):
    W, H = 1600, 520
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    dr = ImageDraw.Draw(img)
    rpm, kmh = v["rpm"], v["kmh"]
    shift = rpm >= RPM_RED
    dr.rounded_rectangle((0, 0, W - 1, H - 1), radius=36, fill=BG,
                         outline=RED if shift else None, width=8 if shift else 0)   # shift light
    x0, x1, y0, y1 = 40, W - 40, 36, 92
    segs = 44
    sw = (x1 - x0) / segs
    lit = rpm / RPM_MAX * segs
    for sgi in range(segs):
        sr = (sgi + 0.5) / segs * RPM_MAX
        col = rpm_colour(sr) if sgi < lit else zone_dim(sr)
        dr.rounded_rectangle((x0 + sgi * sw + 3, y0, x0 + (sgi + 1) * sw - 3, y1), radius=5, fill=col)
    for k in range(0, RPM_MAX // 1000 + 1):
        x = x0 + k * 1000 / RPM_MAX * (x1 - x0)
        text(dr, (x, y1 + 8), str(k), 26, DIM, "ma", bold=False)
    text(dr, (420, 150), f"{kmh:.0f}", 230, FG, "ra")
    text(dr, (430, 330), "km/h", 44, DIM, "la", bold=False)
    has_lean = v.get("lean") is not None
    if has_lean:
        text(dr, (40, 490), f"{rpm:,.0f} rpm", 52, rpm_colour(rpm), "ls")
    gear_box(dr, (560, 150, 760, 400), v["gear"], 200)
    text(dr, (660, 420), "GEAR", 30, DIM, "ma", bold=False)
    text(dr, (W - 40, 495), info_text(v), 40, DIM, "rs", bold=False)
    if has_lean:
        lean_arc(dr, 1210, 470, 300, v["lean"])
    else:
        text(dr, (1210, 300), f"{rpm:,.0f}", 150, rpm_colour(rpm), "mm")
        text(dr, (1210, 400), "RPM", 34, DIM, "mm", bold=False)
    return img


# ---------------------------------------------------------------- style: tach
def gg_module(dr, v, x0, H):
    """g-g circle in the strip from x0 to x0 + 600."""
    dr.line((x0, 40, x0, H - 40), fill=TRACK, width=3)                 # divider
    cx, cy, R = x0 + 300, H // 2 + 20, 250
    k = R / GG_MAX
    for g, w in ((1.0, 4), (0.5, 2)):
        dr.ellipse((cx - g * k, cy - g * k, cx + g * k, cy + g * k), outline=TRACK, width=w)
    dr.ellipse((cx - R, cy - R, cx + R, cy + R), outline=DIM, width=3)
    dr.line((cx - R, cy, cx + R, cy), fill=TRACK, width=2)
    dr.line((cx, cy - R, cx, cy + R), fill=TRACK, width=2)
    text(dr, (cx + 1.0 * k + 6, cy - 6), "1g", 24, DIM, "ls", bold=False)
    text(dr, (cx, cy - R - 10), "ACCEL", 24, DIM, "ms", bold=False)
    text(dr, (cx, cy + R + 8), "BRAKE", 24, DIM, "ma", bold=False)
    tr = v.get("gg") or []
    for i, (la, lo) in enumerate(tr):                                  # fading trail
        f = (i + 1) / len(tr)
        rr = 3 + 7 * f
        px, py = cx + max(-GG_MAX, min(GG_MAX, la)) * k, cy - max(-GG_MAX, min(GG_MAX, lo)) * k
        dr.ellipse((px - rr, py - rr, px + rr, py + rr), fill=(88, 166, 255, int(40 + 150 * f)))
    if v.get("lat") is not None and v.get("lon") is not None:
        la, lo = v["lat"], v["lon"]
        gt = math.hypot(la, lo)
        px, py = cx + max(-GG_MAX, min(GG_MAX, la)) * k, cy - max(-GG_MAX, min(GG_MAX, lo)) * k
        col = RED if gt >= 1.0 else AMBER if gt >= 0.7 else FG
        dr.ellipse((px - 18, py - 18, px + 18, py + 18), fill=col, outline=(0, 0, 0, 200), width=3)
        text(dr, (x0 + 30, 70), f"{gt:.2f} g", 44, col, "ls")
        text(dr, (x0 + 30, 100), "G-G", 24, DIM, "ls", bold=False)


def draw_tach(v):
    side = GG_ON and v.get("lat") is not None
    W, H = (1950 if side else 1350), 720
    W0 = 1350
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    dr = ImageDraw.Draw(img)
    rpm, kmh = v["rpm"], v["kmh"]
    shift = rpm >= RPM_RED
    dr.rounded_rectangle((0, 0, W - 1, H - 1), radius=40, fill=BG,
                         outline=RED if shift else None, width=8 if shift else 0)
    cx, cy, R = 370, 360, 300
    A0, SWEEP = 135, 270                                   # 0 rpm bottom-left, clockwise over the top
    ang = lambda r_: A0 + SWEEP * max(0.0, min(1.0, r_ / RPM_MAX))
    # zone band (always visible) on the outside
    for lo, hi in ((0, RPM_AMBER), (RPM_AMBER, RPM_RED), (RPM_RED, RPM_MAX)):
        dr.arc((cx - R, cy - R, cx + R, cy + R), ang(lo), ang(hi), fill=zone_dim(lo + 1), width=16)
        dr.arc((cx - R, cy - R, cx + R, cy + R), ang(lo), ang(hi), fill=rpm_colour(lo + 1)[:3] + (120,), width=4)
    # live sweep
    Ri = R - 26
    dr.arc((cx - Ri, cy - Ri, cx + Ri, cy + Ri), ang(0), ang(RPM_MAX), fill=TRACK, width=40)
    if rpm > 50:                                           # lit sweep keeps each zone's colour
        for lo, hi in ((0, RPM_AMBER), (RPM_AMBER, RPM_RED), (RPM_RED, RPM_MAX)):
            if rpm > lo:
                dr.arc((cx - Ri, cy - Ri, cx + Ri, cy + Ri), ang(lo), ang(min(rpm, hi)),
                       fill=rpm_colour(lo + 1), width=40)
    # ticks + numbers
    for k in range(0, RPM_MAX // 1000 + 1):
        a = math.radians(ang(k * 1000))
        r1, r2 = Ri - 48, Ri - 26
        dr.line((cx + r1 * math.cos(a), cy + r1 * math.sin(a), cx + r2 * math.cos(a), cy + r2 * math.sin(a)),
                fill=FG, width=5)
        rn = Ri - 80
        text(dr, (cx + rn * math.cos(a), cy + rn * math.sin(a)), str(k), 32, DIM, "mm", bold=False)
    # needle tip marker
    a = math.radians(ang(rpm))
    dr.line((cx + (Ri - 30) * math.cos(a), cy + (Ri - 30) * math.sin(a),
             cx + (R + 6) * math.cos(a), cy + (R + 6) * math.sin(a)), fill=FG, width=8)
    # centre: speed, rpm
    text(dr, (cx, cy - 15), f"{kmh:.0f}", 170, FG, "mm")
    text(dr, (cx, cy + 80), "km/h", 36, DIM, "mm", bold=False)
    # gear in the open bottom of the dial
    gear_box(dr, (cx - 70, cy + 200, cx + 70, cy + 345), v["gear"], 120)
    # right side
    text(dr, (W0 - 50, 60), f"{rpm:,.0f} rpm", 72, rpm_colour(rpm), "ra")
    text(dr, (W0 - 50, 150), info_text(v), 40, DIM, "ra", bold=False)
    if v.get("thr") is not None:                           # throttle bar
        bx0, bx1, by0, by1 = 760, W0 - 50, 222, 256
        text(dr, (bx0, by0 - 8), "THROTTLE", 26, DIM, "ls", bold=False)
        dr.rounded_rectangle((bx0, by0, bx1, by1), radius=12, fill=TRACK)
        f = max(0.0, min(1.0, v["thr"]))
        if f > 0.01:
            dr.rounded_rectangle((bx0, by0, bx0 + (bx1 - bx0) * f, by1), radius=12, fill=BLUE)
    if v.get("lean") is not None:
        lean_arc(dr, 1000, 660, 300, v["lean"], width=30, big=100, small=30)
    if side:
        gg_module(dr, v, W0, H)
    return img


# ---------------------------------------------------------------- style: strip
def draw_strip(v):
    W, H = 2600, 300
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    dr = ImageDraw.Draw(img)
    rpm, kmh = v["rpm"], v["kmh"]
    shift = rpm >= RPM_RED
    dr.rounded_rectangle((0, 0, W - 1, H - 1), radius=30, fill=BG,
                         outline=RED if shift else None, width=8 if shift else 0)
    # thin full-width rev bar
    x0, x1, y0, y1 = 30, W - 30, 22, 52
    segs = 70
    sw = (x1 - x0) / segs
    lit = rpm / RPM_MAX * segs
    for sgi in range(segs):
        sr = (sgi + 0.5) / segs * RPM_MAX
        dr.rectangle((x0 + sgi * sw + 2, y0, x0 + (sgi + 1) * sw - 2, y1),
                     fill=rpm_colour(sr) if sgi < lit else zone_dim(sr))
    for k in range(0, RPM_MAX // 1000 + 1, 2):
        text(dr, (x0 + k * 1000 / RPM_MAX * (x1 - x0), y1 + 6), str(k), 22, DIM, "ma", bold=False)
    yb = 270                                               # text baseline row
    text(dr, (330, yb), f"{kmh:.0f}", 190, FG, "rs")
    text(dr, (345, yb - 10), "km/h", 40, DIM, "ls", bold=False)
    gear_box(dr, (520, 95, 660, 280), v["gear"], 140)
    text(dr, (720, yb - 10), f"{rpm:,.0f}", 110, rpm_colour(rpm), "ls")
    text(dr, (720, 120), "RPM", 30, DIM, "la", bold=False)
    if v.get("lean") is not None:
        lean = max(-65.0, min(65.0, v["lean"]))
        cx, cy, L = 1430, 175, 95                          # horizon line: tilts like the bike
        a = math.radians(lean)
        dr.ellipse((cx - L - 10, cy - L - 10, cx + L + 10, cy + L + 10), outline=TRACK, width=4)
        dr.line((cx - L * math.cos(a), cy - L * math.sin(a), cx + L * math.cos(a), cy + L * math.sin(a)),
                fill=FG, width=10)
        side = "R" if lean >= 0 else "L"
        text(dr, (1620, yb - 10), f"{side} {abs(lean):.0f}°", 110,
             RED if abs(lean) > 45 else FG, "ls")
        text(dr, (1620, 120), "LEAN", 30, DIM, "la", bold=False)
    text(dr, (W - 40, yb - 10), info_text(v), 48, DIM, "rs", bold=False)
    return img


STYLES = {"bar": draw_bar, "tach": draw_tach, "strip": draw_strip}
STYLE = "tach"


def draw_panel(v):
    return STYLES[STYLE](v)


# ================================================================ video helpers
def probe(video):
    try:
        out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0",
                              "-show_entries", "stream=width,height,r_frame_rate:format=duration",
                              "-of", "json", video], capture_output=True, text=True, check=True).stdout
    except FileNotFoundError:
        sys.exit("ffprobe not found. Install ffmpeg (it includes ffprobe) and make sure it is on PATH.")
    except subprocess.CalledProcessError as e:
        sys.exit("ffprobe could not read the video:\n" + e.stderr)
    j = json.loads(out)
    s = j["streams"][0]
    num, den = s["r_frame_rate"].split("/")
    return int(s["width"]), int(s["height"]), float(num) / float(den), float(j["format"]["duration"])


def cam_segments(d):
    """(start, end) data times of each camera recording in the log."""
    cam = d["cam"].values > 0.5
    t = d["t"].values
    segs, i = [], 0
    while i < len(cam):
        if cam[i]:
            j = i
            while j + 1 < len(cam) and cam[j + 1]:
                j += 1
            segs.append((t[i], t[j]))
            i = j + 1
        else:
            i += 1
    return segs


def read_lag():
    try:
        with open(LAG_FILE) as f:
            return float(f.read().strip())
    except (OSError, ValueError):
        return 0.0


def find_blips(d, t0):
    r, t, k = d["rpm"].values, d["t"].values, d["kmh"].values
    found, last = [], -10
    for i in range(1, len(t)):
        j = np.searchsorted(t, t[i] - 0.5)
        if r[i] - r[j] > 1500 and k[i] < 3 and t[i] - last > 2:
            found.append(t[i])
            last = t[i]
    if not found:
        print("No blip found (needs a sharp rise of 1500+ rpm within 0.5 s while stopped).")
    for b in found:
        print(f"blip at {b - t0:7.2f} s into the video (data)")


# ================================================================ main
def main():
    ap = argparse.ArgumentParser(description="Burn the telemetry dash into a DJI clip.")
    ap.add_argument("video", nargs="?")
    ap.add_argument("csv", nargs="?")
    ap.add_argument("--clip", type=int, default=0, help="which recording in the log (1, 2, ...); default: match by length")
    ap.add_argument("--start", type=float, default=0.0, help="seconds into the recording where this file begins")
    ap.add_argument("--lag", type=float, default=None, help="override the saved lag (s)")
    ap.add_argument("--save-lag", type=float, default=None, help="store a lag (s) for all future renders, then exit")
    ap.add_argument("--sync", type=float, default=None, help="logs without a cam column: data time of the blip")
    ap.add_argument("--video-sync", type=float, default=0.0, help="logs without a cam column: video time of the blip")
    ap.add_argument("--alpha", action="store_true", help="write a transparent dash-only .mov instead")
    ap.add_argument("--preview", type=float, default=None, help="save one PNG at this video time (s), then exit")
    ap.add_argument("--blips", action="store_true", help="list rpm blips in video time, then exit")
    ap.add_argument("--x", type=int, default=None)
    ap.add_argument("--y", type=int, default=None)
    ap.add_argument("--style", choices=sorted(STYLES), default="tach",
                    help="dash design: tach (default, round rev counter), bar, strip (wide, thin)")
    ap.add_argument("--no-gg", action="store_true", help="tach without the g-g circle")
    ap.add_argument("--scale", type=float, default=1.0, help="dash size factor (default 1.0)")
    ap.add_argument("--crf", type=int, default=18, help="output quality, lower = better/bigger (default 18)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()

    if a.save_lag is not None:
        with open(LAG_FILE, "w") as f:
            f.write(str(a.save_lag))
        print(f"saved lag {a.save_lag:+.2f} s to {LAG_FILE}")
        return
    if not a.video or not a.csv:
        ap.error("give the video and the csv")

    global STYLE, GG_ON
    STYLE = a.style
    GG_ON = not a.no_gg
    W, H, fps, vdur = probe(a.video)
    d = load(a.csv)
    smp = Sampler(d)

    # ---- where in the data does this video start?
    lag = a.lag if a.lag is not None else read_lag()
    if a.sync is not None:
        t0 = a.sync - a.video_sync
        print(f"Manual sync: video 0:00 = data {t0:.2f} s")
    else:
        segs = cam_segments(d)
        if not segs:
            sys.exit("This log has no camera recording marks (cam column).\n"
                     "Use --sync <data blip time> --video-sync <video blip time>, see --blips.")
        if a.clip:
            if a.clip > len(segs):
                sys.exit(f"--clip {a.clip}: the log only has {len(segs)} recording(s).")
            seg = segs[a.clip - 1]
        else:
            seg = min(segs, key=lambda s: abs((s[1] - s[0]) - (vdur + a.start)))
        for i, s in enumerate(segs, 1):
            mark = "  <- using" if s == seg else ""
            print(f"recording {i}: data {s[0]:7.1f} s - {s[1]:7.1f} s ({s[1] - s[0]:5.1f} s){mark}")
        print(f"video length {vdur:.1f} s, lag {lag:+.2f} s")
        t0 = seg[0] + a.start - lag

    trip0 = smp.at(max(t0, 0.0))["trip"]

    def values(vt):
        v = smp.at(vt + t0)
        v["trip"] = max(0.0, v["trip"] - trip0)
        if STYLE == "tach" and GG_ON:
            v["gg"] = smp.trail(vt + t0, GG_TRAIL_S)
        return v

    base = os.path.splitext(a.video)[0]
    if a.blips:
        find_blips(d, t0)
        return
    if a.preview is not None:
        p = f"{base}_dash_{a.style}_{a.preview:.0f}s.png"
        draw_panel(values(a.preview)).save(p)
        print("saved", p)
        return

    # ---- dash size and position follow the video size (designed for 3840 wide)
    k = W / 3840.0 * a.scale
    PW, PH = draw_panel(values(0.0)).size                  # this style's panel size
    pw, ph = int(PW * k) // 2 * 2, int(PH * k) // 2 * 2
    m = int(120 * W / 3840.0)
    x = a.x if a.x is not None else m
    y = a.y if a.y is not None else H - ph - m
    n = int(math.ceil(vdur * fps))
    t_end = d["t"].iloc[-1]

    if a.alpha:
        out = a.out or f"{base}_dash.mov"
        cmd = ["ffmpeg", "-y", "-loglevel", "error",
               "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{PW}x{PH}", "-r", f"{fps}", "-i", "-",
               "-vf", f"scale={pw}:{ph}", "-c:v", "prores_ks", "-profile:v", "4444",
               "-pix_fmt", "yuva444p10le", "-vendor", "apl0", out]
    else:
        out = a.out or f"{base}_dash.mp4"
        cmd = ["ffmpeg", "-y", "-loglevel", "error",
               "-i", a.video,
               "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{PW}x{PH}", "-r", f"{fps}", "-i", "-",
               "-filter_complex", f"[1:v]scale={pw}:{ph}[d];[0:v][d]overlay={x}:{y}:eof_action=pass[v]",
               "-map", "[v]", "-map", "0:a?", "-c:v", "libx264", "-preset", "veryfast",
               "-crf", str(a.crf), "-pix_fmt", "yuv420p", "-c:a", "copy", "-movflags", "+faststart", out]
    try:
        ff = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    except FileNotFoundError:
        sys.exit("ffmpeg not found. Install it and make sure 'ffmpeg -version' works in a terminal.")

    blank = Image.new("RGBA", (PW, PH), (0, 0, 0, 0)).tobytes()
    print(f"Rendering {n} frames ({vdur:.0f} s at {fps:.2f} fps) -> {out}")
    try:
        for i in range(n):
            vt = i / fps
            if vt + t0 < 0 or vt + t0 > t_end:
                ff.stdin.write(blank)                    # no data for this moment
            else:
                ff.stdin.write(draw_panel(values(vt)).tobytes())
            if i % int(fps * 10) == 0:
                print(f"  {vt:6.0f} s / {vdur:.0f} s")
    except BrokenPipeError:
        pass
    ff.stdin.close()
    ff.wait()
    print("done:", out)


if __name__ == "__main__":
    main()
