#!/usr/bin/env python3
# Usage: python3 draw.py file.ngc [--rotate 90] [--dry]
# Fits the drawing inside your measured safe area (X +/-27 mm, Y +/-38 mm
# around the pen start spot), shrinking it if needed.
#   --rotate 90 / -90 : turn the drawing a quarter turn first
#   --dry             : only show the size and extents, do not connect
import argparse, math, re, sys, time

ap = argparse.ArgumentParser()
ap.add_argument("file")
ap.add_argument("--port", default="/dev/ttyUSB0")
ap.add_argument("--rotate", type=float, default=0.0, help="turn the drawing by this many degrees (counter-clockwise)")
ap.add_argument("--xmax", type=float, default=27.0)   # safe mm each side in X
ap.add_argument("--ymax", type=float, default=38.0)   # safe mm each side in Y
ap.add_argument("--dx", type=float, default=0.0)
ap.add_argument("--dy", type=float, default=0.0)
ap.add_argument("--dry", action="store_true")
ap.add_argument("--raw", action="store_true", help="use the file coordinates as they are (no centering or scaling)")
a = ap.parse_args()

BAUD = 115200
OK_TIMEOUT = 300
num = r"(-?\d+\.?\d*)"


def clean(line):
    line = re.sub(r"\(.*?\)", "", line)
    return line.split(";")[0].strip().upper()


raw = [c for c in (clean(l) for l in open(a.file)) if c and c != "%"]
if any(l.startswith(("G2 ", "G3 ", "G02", "G03")) for l in raw):
    sys.exit("File has arcs (G2/G3). Export straight lines only.")
if any(l.startswith("G20") for l in raw):
    sys.exit("File is in inches (G20). Export in millimetres.")

# Pass 1: make every G0/G1 line explicit (X and Y both present), then rotate.
cur = [0.0, 0.0]
items = []                      # ("move", g, x, y, z, f) or ("raw", text)
for l in raw:
    if l.startswith(("G0", "G1")) and not l.startswith(("G01x",)):
        g = "G0" if l.startswith("G0") and not l.startswith("G01") else "G1"
        mx = re.search("X" + num, l); my = re.search("Y" + num, l)
        mz = re.search("Z" + num, l); mf = re.search("F" + num, l)
        if mx: cur[0] = float(mx.group(1))
        if my: cur[1] = float(my.group(1))
        x, y = cur
        if a.rotate:
            t = math.radians(a.rotate)
            x, y = x * math.cos(t) - y * math.sin(t), x * math.sin(t) + y * math.cos(t)
        items.append(("move", g, x, y, float(mz.group(1)) if mz else None,
                      float(mf.group(1)) if mf else None, bool(mx or my)))
    else:
        items.append(("raw", l))

pts = [(i[2], i[3]) for i in items if i[0] == "move" and i[6]]
if not pts:
    sys.exit("No X/Y moves found.")
xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
w, h = max(xs) - min(xs), max(ys) - min(ys)
cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
scale = min(1.0, 2 * a.xmax / max(w, 0.001), 2 * a.ymax / max(h, 0.001))
if a.raw:
    cx = cy = 0.0
    scale = 1.0
    x_lo, x_hi, y_lo, y_hi = min(xs), max(xs), min(ys), max(ys)
print(f"Drawing {w*scale:.0f} x {h*scale:.0f} mm (scale {scale:.2f}, rotate {a.rotate:g} deg)")
if a.raw:
    print(f"From pen start:  LEFT {-x_lo:.1f}  RIGHT {x_hi:.1f}  DOWN {-y_lo:.1f}  UP {y_hi:.1f}  mm (raw)")
else:
    print(f"From pen start:  LEFT {w*scale/2 - a.dx:.0f}  RIGHT {w*scale/2 + a.dx:.0f}  "
          f"DOWN {h*scale/2 - a.dy:.0f}  UP {h*scale/2 + a.dy:.0f}  mm")
print(f"Safe limits:     LEFT {a.xmax:.0f}  RIGHT {a.xmax:.0f}  DOWN {a.ymax:.0f}  UP {a.ymax:.0f}  mm")
if a.raw:
    bad = max(-x_lo, x_hi) > a.xmax + 0.01 or max(-y_lo, y_hi) > a.ymax + 0.01
else:
    bad = (w*scale/2 + abs(a.dx) > a.xmax + 0.01) or (h*scale/2 + abs(a.dy) > a.ymax + 0.01)
if bad:
    sys.exit("Drawing would go outside the safe area with this shift. Reduce --dx/--dy.")

cmds = ["H", "M5"]
for it in items:
    if it[0] == "raw":
        cmds.append(it[1]); continue
    _, g, x, y, z, f, has_xy = it
    parts = [g]
    if z is not None: parts.append("Z%.2f" % z)
    if has_xy:
        parts.append("X%.3f" % ((x - cx) * scale + a.dx))
        parts.append("Y%.3f" % ((y - cy) * scale + a.dy))
    if f is not None: parts.append("F%.0f" % f)
    cmds.append(" ".join(parts))
cmds += ["M5", "G0 X0 Y0"]

if a.dry:
    print(f"(dry run) {len(cmds)} commands, nothing sent.")
    sys.exit(0)

import serial
ser = serial.Serial(a.port, BAUD, timeout=1)
time.sleep(2.5)
ser.reset_input_buffer()
try:
    for i, l in enumerate(cmds, 1):
        ser.write((l + "\n").encode())
        t = time.time()
        while True:
            r = ser.readline().decode(errors="ignore").strip()
            if r == "ok":
                break
            if r:
                print("  <", r)
            if time.time() - t > OK_TIMEOUT:
                sys.exit(f"Timeout on line {i}: {l}")
        print(f"[{i}/{len(cmds)}] {l}")
except KeyboardInterrupt:
    print("\nStopped. Unplug USB if the machine keeps moving.")
print("Done.")
ser.close()
