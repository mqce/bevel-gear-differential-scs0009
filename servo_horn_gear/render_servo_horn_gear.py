#!/usr/bin/env python3
"""Renders for the SCS0009 + disc horn + gear assembly."""
import sys
from pathlib import Path
import cadquery as cq
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import servo_horn_gear as m
import render_rev6 as rr

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
_orig = rr.ImageFont.truetype
def _jp(path, size):
    try:
        return _orig(FONT, size)
    except Exception:
        return _orig(path, size)
rr.ImageFont.truetype = _jp

C_SERVO = (0.22, 0.22, 0.25)
C_HORN = (0.93, 0.93, 0.90)
C_GEAR = (0.93, 0.78, 0.28)
C_SCREW = (0.62, 0.64, 0.68)

sv, hn, gr = m.servo(), m.horn(), m.gear()
sc = m.screws()
cs = m.center_screw()
T = lambda s, d: s.translate(cq.Vector(*d))

out = HERE / "renders"
out.mkdir(exist_ok=True)
iso = (1.0, -1.1, 0.75)

items = [(sv, C_SERVO), (hn, C_HORN), (gr, C_GEAR), (cs, C_SCREW)] + [(s, C_SCREW) for s in sc]
rr.render(items, iso, out / "01_assembled_iso.png",
          "SCS0009 + 丸型ホーン + 20T m0.8 ギア（組立）")

# exploded along axis
ex = [(sv, C_SERVO),
      (T(hn, (0, 0, 9)), C_HORN),
      (T(cs, (0, 0, 17)), C_SCREW),
      (T(gr, (0, 0, 24)), C_GEAR)] + [(T(s, (0, 0, 36)), C_SCREW) for s in sc]
rr.render(ex, (1.0, -1.1, 0.45), out / "02_exploded.png",
          "分解図：サーボ → ホーン（M2x4で固定） → ギア → タッピンねじ4本（ギア外側から）")

# gear underside
rr.render([(gr, C_GEAR)], (0.9, -1.0, -0.8), out / "03_gear_underside.png",
          "ギア裏面：ホーン外周のスカート、外周穴に入る回り止めピン6本、ねじ通し穴4本、中央の逃げ穴")

# section through axis, keep y <= 0 half
half = cq.Solid.makeBox(80, 40, 80, cq.Vector(-40, -40, -50))
sec = []
for s, c in items:
    cc = s.intersect(half)
    if cc.Volume() > 1e-6:
        sec.append((cc, c))
rr.render(sec, (0.10, 1.0, 0.10), out / "04_section_axis.png",
          "軸を通る断面：ホーンはボス面に座り、ギアはホーン外面に載る。ギア外面はスプライン先端より1.4 mm外")
print("done")
