"""Draws docs/esp32-pinout.svg for the version in VERSION (or the version given).
Usage: python3 tools/gen_pinout.py [version] [output]
Every picture carries its version: CI checks that docs/*.svg show the version in VERSION."""
import sys, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VER = sys.argv[1] if len(sys.argv) > 1 else open(os.path.join(ROOT, "VERSION")).read().strip()
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "docs", "esp32-pinout.svg")
left = [("EN","Reset button","sys"),("GPIO36 (VP)","IN3 - input","in"),("GPIO39 (VN)","IN4 - input","in"),
        ("GPIO34","IN1 - input","in"),("GPIO35","IN2 - input","in"),("GPIO32","OUT4 - output","out"),
        ("GPIO33","Spindle / laser PWM","sp"),("GPIO25","X STEP","mo"),("GPIO26","X DIR","mo"),
        ("GPIO27","Z STEP","mo"),("GPIO14","Z DIR","mo"),("GPIO12","free (low at boot!)","free"),
        ("GPIO13","OUT1 - output","out"),("GND","Ground","sys"),("VIN","5 V in","sys")]
right = [("GPIO23","ENABLE (all drivers)","mo"),("GPIO22","OUT3 - output","out"),("TX0 (1)","USB serial to PC","sys"),
         ("RX0 (3)","USB serial to PC","sys"),("GPIO21","OUT2 - output","out"),("GPIO19","Y DIR","mo"),
         ("GPIO18","Y STEP","mo"),("GPIO5","MPG B (pull-up)","mpg"),("GPIO17","A DIR","mo"),
         ("GPIO16","A STEP","mo"),("GPIO4","MPG A (pull-up)","mpg"),("GPIO2","Status LED","sys"),
         ("GPIO15","free","free"),("GND","Ground","sys"),("3V3","3.3 V out","sys")]
# Up to v0.5.x there were no inputs/outputs: 6 motor slots (STEP, DIR) only.
def vtuple(v): return tuple(int(x) for x in v.split("."))
if vtuple(VER) < (0, 6, 0):
    M6 = {"GPIO25": "M1 (X) STEP", "GPIO26": "M1 (X) DIR", "GPIO18": "M2 (Y) STEP", "GPIO19": "M2 (Y) DIR",
          "GPIO27": "M3 (Z) STEP", "GPIO14": "M3 (Z) DIR", "GPIO16": "M4 (A) STEP", "GPIO17": "M4 (A) DIR",
          "GPIO32": "M5 (B) STEP", "GPIO33": "M5 (B) DIR", "GPIO21": "M6 (C) STEP", "GPIO22": "M6 (C) DIR"}
    def remap(lst):
        out = []
        for n, f, g in lst:
            if n in M6: out.append((n, M6[n], "mo"))
            elif g in ("in", "out", "sp", "mpg"): out.append((n, "free", "free"))
            else: out.append((n, f, g))
        return out
    left, right = remap(left), remap(right)
LEGACY = vtuple(VER) < (0, 6, 0)
# laser mode jumper on GPIO15 (0.7.5+ in the 0.7 line, 0.8.2+, 0.9.2+)
_v = vtuple(VER)
LASER_JUMPER = ((0, 7, 5) <= _v < (0, 8, 0)) or ((0, 8, 2) <= _v < (0, 9, 0)) or _v >= (0, 9, 2)
if LASER_JUMPER:
    left = [(n, "Laser mode jumper (to 3V3)", "sp") if n == "GPIO15" else (n, f, g) for n, f, g in left]
    right = [(n, "Laser mode jumper (to 3V3)", "sp") if n == "GPIO15" else (n, f, g) for n, f, g in right]
col = {"mo":"#2e9e4f","in":"#e07b00","out":"#2f6fd6","sp":"#8a3fd1","mpg":"#0f9aa0","sys":"#6b7280","free":"#9ca3af"}
W,H = 980, 820
bx, bw, top, step = 370, 240, 110, 36
by = top - 40; bh = step*15 + 120
o=[]
o.append(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Helvetica, Arial, sans-serif">')
o.append(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
o.append(f'<text x="{W/2}" y="34" text-anchor="middle" font-size="24" font-weight="700" fill="#111827">ESP32 Motion v{VER} - pin map (ESP32 DevKit, 30 pins)</text>')
o.append(f'<text x="{W/2}" y="58" text-anchor="middle" font-size="14" fill="#4b5563">Top view, USB at the bottom. Other boards: use the GPIO numbers printed on the board. Interface circuits: docs/hardware.md.</text>')
# the BOOT button (GPIO0, on the board, not on a header pin) is used by some versions
v = vtuple(VER)
if (0, 7, 0) <= v < (0, 8, 0):
    BOOT = "BOOT button (GPIO0): hold 3 s while powering on = forget the Wi-Fi network."
elif v >= (0, 9, 0):
    BOOT = "BOOT button (GPIO0): confirms pairing; hold 3 s while powering on = forget Wi-Fi, pairing and name."
else:
    BOOT = ""
if BOOT:
    o.append(f'<text x="{W/2}" y="{H-14}" text-anchor="middle" font-size="13" font-weight="bold" fill="#8a3fd1">{BOOT}</text>')
# board
o.append(f'<rect x="{bx}" y="{by}" width="{bw}" height="{bh}" rx="14" fill="#1f2937"/>')
o.append(f'<rect x="{bx+50}" y="{by+12}" width="{bw-100}" height="70" rx="6" fill="#9ca3af"/>')
o.append(f'<text x="{bx+bw/2}" y="{by+52}" text-anchor="middle" font-size="14" fill="#111827" font-weight="700">ESP32-WROOM-32</text>')
o.append(f'<rect x="{bx+bw/2-34}" y="{by+bh-28}" width="68" height="40" rx="4" fill="#d1d5db"/>')
o.append(f'<text x="{bx+bw/2}" y="{by+bh-4}" text-anchor="middle" font-size="12" fill="#111827">USB</text>')
def pin(i, side, name, fn, g):
    y = top + 60 + i*step
    c = col[g]
    if side=="L":
        px = bx+8
        o.append(f'<circle cx="{px+8}" cy="{y}" r="7" fill="#fbbf24" stroke="#111827"/>')
        o.append(f'<text x="{px+22}" y="{y+5}" font-size="13" fill="#f9fafb">{name}</text>')
        o.append(f'<line x1="{bx}" y1="{y}" x2="{bx-30}" y2="{y}" stroke="{c}" stroke-width="3"/>')
        dash = ' stroke-dasharray="5 4"' if g=="free" else ''
        o.append(f'<rect x="{bx-250}" y="{y-14}" width="220" height="28" rx="6" fill="{c if g!="free" else "#ffffff"}" stroke="{c}"{dash}/>')
        o.append(f'<text x="{bx-140}" y="{y+5}" text-anchor="middle" font-size="14" font-weight="600" fill="{"#ffffff" if g!="free" else "#4b5563"}">{fn}</text>')
    else:
        px = bx+bw-8
        o.append(f'<circle cx="{px-8}" cy="{y}" r="7" fill="#fbbf24" stroke="#111827"/>')
        o.append(f'<text x="{px-22}" y="{y+5}" text-anchor="end" font-size="13" fill="#f9fafb">{name}</text>')
        o.append(f'<line x1="{bx+bw}" y1="{y}" x2="{bx+bw+30}" y2="{y}" stroke="{c}" stroke-width="3"/>')
        dash = ' stroke-dasharray="5 4"' if g=="free" else ''
        o.append(f'<rect x="{bx+bw+30}" y="{y-14}" width="220" height="28" rx="6" fill="{c if g!="free" else "#ffffff"}" stroke="{c}"{dash}/>')
        o.append(f'<text x="{bx+bw+140}" y="{y+5}" text-anchor="middle" font-size="14" font-weight="600" fill="{"#ffffff" if g!="free" else "#4b5563"}">{fn}</text>')
for i,(n,f,g) in enumerate(left): pin(i,"L",n,f,g)
for i,(n,f,g) in enumerate(right): pin(i,"R",n,f,g)
# legend
leg=[("mo","Motion: STEP / DIR / ENABLE"),("in","Inputs IN1-IN4 (via optocoupler)"),("out","Outputs OUT1-OUT4"),("sp","Spindle (0-10 V converter) / laser PWM"),("mpg","MPG handwheel"),("sys","Power / system"),("free","Free (boot strapping pin)")]
if LEGACY: leg=[("mo","Motion: STEP / DIR / ENABLE"),("sys","Power / system"),("free","Free")]
for k,(g,t) in enumerate(leg):
    x = 60 + (k % 4) * 225
    ly = H - 64 + (k // 4) * 28
    o.append(f'<rect x="{x}" y="{ly-11}" width="16" height="16" rx="3" fill="{col[g] if g!="free" else "#ffffff"}" stroke="{col[g]}"/>')
    o.append(f'<text x="{x+22}" y="{ly+2}" font-size="12" fill="#374151">{t}</text>')
o.append('</svg>')
svg = "\n".join(o)
open(OUT, 'w').write(svg)
if len(sys.argv) <= 2:   # default run: also keep the copy of this version in docs/pinout/
    os.makedirs(os.path.join(ROOT, "docs", "pinout"), exist_ok=True)
    open(os.path.join(ROOT, "docs", "pinout", "esp32-pinout-v%s.svg" % VER), 'w').write(svg)
