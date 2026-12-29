#!/usr/bin/env python3
"""Renders and cut-line figure for the single-arm horn version."""
import sys, math
from pathlib import Path
import cadquery as cq
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import servo_horn_gear as m
import render_core_24T as rr
m.configure_teeth(24)

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
_orig = rr.ImageFont.truetype
rr.ImageFont.truetype = lambda path, size: _orig(FONT, size)

SERVO = (.22, .22, .25)
HORN = (.93, .93, .90)
GEAR = (.93, .78, .28)
SCREW = (.58, .61, .66)
out = HERE / "renders_single_arm_24T"
out.mkdir(exist_ok=True)

sv = cq.importers.importStep(str(HERE / m.sa_name("servo_SCS0009_single_arm.step"))).val()
hn = cq.importers.importStep(str(HERE / m.sa_name("horn_single_arm.step"))).val()
gr = cq.importers.importStep(str(HERE / m.sa_name("gear_20T_horn_mount_single_arm.step"))).val()
full = cq.importers.importStep(str(HERE / m.sa_name("horn_single_arm_uncut.step"))).val()
sc = m.single_screw()
T = lambda s, d: s.translate(cq.Vector(*d))
items = [(sv, SERVO), (hn, HORN), (gr, GEAR), (sc, SCREW)]

rr.render(items, (1.0, -1.2, .85), out / "01_assembled_iso.png",
          "SCS0009 + 片腕ホーン（カット後）+ 24Tギア：中央ねじ M2×6 1本")
ex = [(sv, SERVO), (T(hn, (0, 0, 8)), HORN), (T(gr, (0, 0, 18)), GEAR), (T(sc, (0, 0, 29)), SCREW)]
rr.render(ex, (1.0, -1.2, .55), out / "02_exploded.png",
          "分解図：サーボ → カットした片腕ホーン → ギア → 中央ねじ M2×6")
rr.render([(gr.rotate((0, 0, 0), (1, 0, 0), 180), GEAR)], (.45, -.65, 1.5), out / "03_gear_underside.png",
          f"ギア裏面：ホーン形状のポケット（片側すき間 {m.SA_CLR:g} mm、深さ {m.ARM_T:g} mm）")

# Keep y >= 0, view from -Y. Arm is along +X.
half = cq.Solid.makeBox(80, 40, 80, cq.Vector(-40, 0, -50))
window = cq.Solid.makeBox(28, 14, 16, cq.Vector(-14, 0, -10))
sec = []
for s, c in items:
    cc = s.intersect(half).intersect(window)
    if cc.Volume() > 1e-6:
        sec.append((cc, c))
rr.render(sec, (.10, -1.0, .12), out / "04_section_axis.png",
          "軸を通る断面（拡大）：長い側 2.0 mm がサーボ側、0.4 mm がギア側")

# Full section, same plane, showing the whole servo
secfull = []
for s, c in items:
    cc = s.intersect(half)
    if cc.Volume() > 1e-6:
        secfull.append((cc, c))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
font_manager.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
plt.rcParams["font.family"] = font_manager.FontProperties(
    fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc").get_name()
from matplotlib.patches import Circle, Polygon, Rectangle

def horn_outline():
    xs = [0, m.SA_ARM_END_C]
    # polygon approximation matching the CAD profile
    pts = [(0, -m.sa_width(0)/2), (m.SA_ARM_END_C, -m.SA_ARM_W1/2)]
    for a in np.linspace(-90, 90, 60):
        t = math.radians(a)
        pts.append((m.SA_ARM_END_C + m.SA_ARM_W1/2*math.cos(t), m.SA_ARM_W1/2*math.sin(t)))
    pts += [(m.SA_ARM_END_C, m.SA_ARM_W1/2), (0, m.sa_width(0)/2)]
    return pts

def draw_horn(ax):
    edge = "#555555"
    ax.add_patch(Polygon(horn_outline(), closed=True, fc="#deded8", ec=edge, lw=1.3, zorder=2))
    ax.add_patch(Circle((0, 0), m.SA_HUB_D/2, fc="#deded8", ec=edge, lw=1.3, zorder=2))
    # cover seam inside union
    ax.add_patch(Polygon([( -0.1, -m.sa_width(0)/2+.06), (3.2, -m.sa_width(3.2)/2+.06),
                          (3.2, m.sa_width(3.2)/2-.06), (-.1, m.sa_width(0)/2-.06)],
                         closed=True, fc="#deded8", ec="none", zorder=3))
    # retained portion
    c = m.ARM_CUT_R
    ax.add_patch(Polygon([(0, -m.sa_width(0)/2), (c, -m.sa_width(c)/2),
                          (c, m.sa_width(c)/2), (0, m.sa_width(0)/2)],
                         closed=True, fc="#e8c65c", ec="none", zorder=3.5))
    ax.add_patch(Circle((0, 0), m.SA_HUB_D/2, fc="#e8c65c", ec=edge, lw=1.2, zorder=4))
    # redraw retained arm outer edges
    ax.plot([0, c], [-m.sa_width(0)/2, -m.sa_width(c)/2], color=edge, lw=1.2, zorder=4.5)
    ax.plot([0, c], [m.sa_width(0)/2, m.sa_width(c)/2], color=edge, lw=1.2, zorder=4.5)
    ax.add_patch(Circle((0, 0), m.SA_HUB_D/2, fc="#e8c65c", ec="#777777", lw=1, zorder=5))
    ax.add_patch(Circle((0, 0), m.SA_CENTER_D/2, fc="white", ec=edge, lw=1, zorder=6))
    for x in m.SA_HOLES:
        ax.add_patch(Circle((x, 0), m.SA_HOLE_D/2, fc="white", ec=edge, lw=1, zorder=6))
    ax.plot([c, c], [-4.0, 4.0], color="#d62728", lw=2, ls="--", zorder=8)
    ax.plot([-4, 4], [0, 0], color="#666", lw=.6, zorder=7)
    ax.plot([0, 0], [-1.5, 1.5], color="#666", lw=.6, zorder=7)

def hdim(ax, x0, x1, y, text, yref=0):
    ax.annotate("", xy=(x0, y), xytext=(x1, y),
                arrowprops=dict(arrowstyle="<->", color="#222", lw=1.1, shrinkA=0, shrinkB=0))
    ax.plot([x0, x0], [yref, y], color="#777", lw=.7, zorder=1)
    ax.plot([x1, x1], [yref, y], color="#777", lw=.7, zorder=1)
    ax.text((x0+x1)/2, y + (.35 if y > 0 else -.35), text, ha="center",
            va="bottom" if y > 0 else "top", fontsize=13)

fig, axes = plt.subplots(2, 1, figsize=(12, 10.5), gridspec_kw={"height_ratios": [1, 1.25]})
ax = axes[0]
draw_horn(ax)
hdim(ax, 0, m.ARM_CUT_R, 5.0, f"ハブ中心から {m.ARM_CUT_R:.1f} mm")
hdim(ax, 0, m.SA_ARM_TIP, -5.0, f"元の長さ：中心から先端 {m.SA_ARM_TIP:.1f} mm（写真からの推定）")
ax.annotate("ここで直角にカット", xy=(m.ARM_CUT_R, 3.7), xytext=(8.4, 5.0),
            color="#d62728", fontsize=13, arrowprops=dict(arrowstyle="->", color="#d62728"))
ax.text(11.5, 3.2, "切り取る部分", ha="center", fontsize=12, color="#444")
ax.set_title("片腕ホーンのカット位置（赤い破線）", fontsize=16, loc="left")
ax.set_xlim(-4.5, 18.5); ax.set_ylim(-7.2, 7.2); ax.set_aspect("equal"); ax.axis("off")

ax = axes[1]
ax.add_patch(Circle((0, 0), m.SA_ROOT_R, fc="#f3e7bd", ec="#8a6d16", lw=1.5))
# gear teeth hint
for i in range(m.GEAR_TEETH):
    a = 2*math.pi*i/m.GEAR_TEETH
    ang = np.array([a-.07, a+.07, a+.10, a-.10])
    rad = np.array([8.8, 8.8, 6.9, 6.9])
    ax.add_patch(Polygon(np.c_[rad*np.cos(ang), rad*np.sin(ang)], closed=True,
                         fc="#f3e7bd", ec="none"))
ax.add_patch(Circle((0, 0), m.SA_ROOT_R, fill=False, ec="#8a6d16", lw=1.5, zorder=6))

# pocket and horn actual CAD cross-sections are represented analytically
def outline_from_shape(shape, z):
    sec = shape.intersect(cq.Solid.makeBox(60, 60, .01, cq.Vector(-30, -30, z)))
    faces = [f for f in sec.Faces() if f.geomType() == "PLANE" and abs(f.normalAt().z) > .99]
    if not faces:
        return []
    f = max(faces, key=lambda q: q.Area())
    wires = [f.outerWire()] + list(f.innerWires())
    result = []
    for w in wires:
        for e in w.Edges():
            pts = [e.positionAt(t) for t in np.linspace(0, 1, 30)]
            result.append(([p.x for p in pts], [p.y for p in pts]))
    return result

# Clear simplified teeth: draw actual gear section instead
ax.clear()
zmid = (m.SA_ARM0 + m.SA_ARM1)/2
ax.add_patch(Circle((0, 0), m.SA_ROOT_R, fill=False, ec="#8a6d16", lw=1.2, ls=":", zorder=6))
for x, y in outline_from_shape(gr, zmid):
    ax.plot(x, y, color="#9b7b18", lw=1.3, zorder=2)
for x, y in outline_from_shape(hn, zmid):
    ax.plot(x, y, color="#333333", lw=1.8, zorder=4)
ax.plot([m.ARM_CUT_R]*2, [-3.6, 3.6], color="#d62728", lw=1.6, ls="--", zorder=7)

hw = m.sa_width(m.ARM_CUT_R)/2
rc = math.hypot(m.ARM_CUT_R, hw)
ux, uy = m.ARM_CUT_R/rc, hw/rc
ax.annotate("", xy=(m.SA_ROOT_R*ux, m.SA_ROOT_R*uy), xytext=(hw*0+(rc+m.SA_CLR)*ux, (rc+m.SA_CLR)*uy),
            arrowprops=dict(arrowstyle="<->", color="#c0392b", lw=1.2))
wall = m.SA_ROOT_R-rc-m.SA_CLR
ax.annotate(f"歯底までの最小肉厚 {wall:.2f} mm",
            xy=((m.SA_ROOT_R+rc+m.SA_CLR)/2*ux, (m.SA_ROOT_R+rc+m.SA_CLR)/2*uy),
            xytext=(11.0, 6.0), fontsize=12,
            arrowprops=dict(arrowstyle="->", color="#444"))
ax.annotate(f"歯底円 Ø{2*m.SA_ROOT_R:.1f}", xy=(-m.SA_ROOT_R*.707, m.SA_ROOT_R*.707),
            xytext=(-15, 7.0), fontsize=12, arrowprops=dict(arrowstyle="->", color="#444"))
ax.text(11.0, -1.0,
        f"ポケットすき間：片側 {m.SA_CLR:g} mm\n"
        f"カット幅：{2*hw:.1f} mm\n"
        f"ハブ外周から残る腕：\n{m.ARM_CUT_R-m.SA_HUB_D/2:.1f} mm\n\n"
        "黒：カット後のホーン\n茶：ギアとポケット",
        fontsize=12, va="center")
ax.set_title("ギア裏面ポケット内に収めた状態", fontsize=16, loc="left")
ax.set_xlim(-17, 19); ax.set_ylim(-11, 11); ax.set_aspect("equal"); ax.axis("off")
fig.tight_layout()
fig.savefig(out / "05_horn_cut_line.png", dpi=140, facecolor="white")
print("done")
