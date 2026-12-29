#!/usr/bin/env python3
"""
2-DOF differential bevel-gear neck for a ~10 cm hobby robot.
CadQuery 2.8 + cq_gears (spherical-involute BevelGear).  Units: mm.

Coordinate frame (assembly):
  X = input axle (left/right), Y = forward, Z = up.  The three bevel cones share
  their apex at the origin.  Input gears R (+X) and L (-X) face each other and both
  mesh with the output gear (+Z), which rides on the yoke/carrier.
  Same-direction inputs -> carrier pitches about X (nod).
  Opposite inputs      -> output gear spins about Z (pan / yaw).

Run:  python neck_diff.py            -> writes STEP, STL, check report into ./model/
"""
from __future__ import annotations
import json, math, sys
from pathlib import Path
import cadquery as cq
from cq_gears import BevelGear, SpurGear

# ------------------------------------------------------------------ parameters
MODULE        = 1.0     # bevel module [mm]
TEETH         = 16      # teeth on all three bevels (1:1, 90 deg shaft angle)
FACE_W        = 3.5     # bevel face width (<= 1/3 cone distance)
PRESSURE_ANG  = 20.0
BACKLASH      = 0.10    # tooth thinning for FDM/resin play [mm]

SPUR_MODULE   = 0.8     # motor -> input reduction stage
SPUR_TEETH_IN = 36      # spur integrated on each input bevel
SPUR_TEETH_PN = 12      # pinion on motor shaft  (3:1 reduction)
SPUR_W        = 3.0

AXLE_D        = 3.0     # steel pin, cross axle (fixed in frame)
OUT_SHAFT_D   = 3.0     # steel pin, output (yaw) shaft
BORE_CLR      = 0.2     # diametral clearance for running fits
HUB_D         = 6.0     # input hub OD = carrier pivot journal
ARM_T         = 2.5     # carrier arm thickness (X)
ARM_W         = 9.0     # carrier arm width (Y)
BRIDGE_T      = 3.0
WALL_CLR      = 0.5     # axial running gaps between neighbouring parts
TOWER_T       = 3.0
BASE_T        = 2.5
HEAD_PLATE    = (26.0, 26.0, 2.0)
HEAD_HOLE_PITCH = 20.0  # 4x M2 on 20 mm square
MOTOR         = dict(w=12.0, h=10.0, gearbox_l=9.0, motor_l=15.0, shaft_d=3.0, shaft_flat=2.5)
MOTOR_Y_GAP   = 1.0     # gap between the two motor bodies (they lie side by side)

OUT = Path(__file__).resolve().parent / "model"

# ------------------------------------------------------------------ derived
def bevel(phase_deg=0.0):
    g = BevelGear(MODULE, TEETH, 45.0, FACE_W, pressure_angle=PRESSURE_ANG, backlash=BACKLASH)
    s = g.build()
    return g, s.rotate((0, 0, 0), (0, 0, 1), phase_deg)

G0 = BevelGear(MODULE, TEETH, 45.0, FACE_W, pressure_angle=PRESSURE_ANG, backlash=BACKLASH)
CONE_H = G0.cone_h                       # apex -> back face distance (8.83 for m1 z16)
BEVEL_H = 3.81                           # measured axial height of the toothed ring
X_ARM0 = CONE_H + 1.2                    # carrier arm inner face
X_ARM1 = X_ARM0 + ARM_T
X_SPUR0 = X_ARM1 + WALL_CLR + 0.2        # spur on input gear
X_SPUR1 = X_SPUR0 + SPUR_W
X_TOWER0 = X_SPUR1 + 0.8
X_TOWER1 = X_TOWER0 + TOWER_T
SPUR_CD = SPUR_MODULE * (SPUR_TEETH_IN + SPUR_TEETH_PN) / 2.0
MOTOR_Y = MOTOR["w"] / 2 + MOTOR_Y_GAP / 2               # motor axis |y|
MOTOR_Z = -math.sqrt(SPUR_CD**2 - MOTOR_Y**2)            # motor axis z (below axle)
MOTOR_FACE_X = X_SPUR0 - 1.0                              # gearbox output face
MOTOR_L = MOTOR["gearbox_l"] + MOTOR["motor_l"]
Z_OUT_HUB_TOP = CONE_H + 2.7
Z_BRIDGE0 = Z_OUT_HUB_TOP + WALL_CLR
Z_BRIDGE1 = Z_BRIDGE0 + BRIDGE_T
Z_BOSS1 = Z_BRIDGE1 + 1.0
Z_HEAD0 = Z_BOSS1 + WALL_CLR
Z_HEAD1 = Z_HEAD0 + HEAD_PLATE[2]
Z_BASE_TOP = MOTOR_Z - MOTOR["h"] / 2 - 1.4
Z_BASE_BOT = Z_BASE_TOP - BASE_T


def cyl(d, z0, z1, axis="Z", center=(0, 0, 0)):
    s = cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(0, 0, z0))
    if axis == "X":
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)       # +Z -> +X
    elif axis == "Y":
        s = s.rotate((0, 0, 0), (1, 0, 0), -90)      # +Z -> +Y
    return s.translate(cq.Vector(*center))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def dbore(d, flat, z0, z1):
    """D-shaped hole along Z (flat on +Y side)."""
    c = cyl(d, z0, z1)
    return c.intersect(box(-d, d, -d, flat - d / 2, z0, z1))


def U(*shapes):
    r = shapes[0]
    for s in shapes[1:]:
        r = r.fuse(s)
    return r.clean()


# ------------------------------------------------------------------ parts (local frames = print orientation)
def input_gear_local(phase=0.0):
    """Bevel (teeth up, back at z=0) + journal hub + 36T spur, all one printed part."""
    _, b = bevel(phase)
    hub_len = X_SPUR0 - CONE_H
    hub = cyl(HUB_D, -hub_len, 0.3)
    spur = SpurGear(SPUR_MODULE, SPUR_TEETH_IN, SPUR_W, backlash=0.05).build().translate(cq.Vector(0, 0, -hub_len - SPUR_W))
    p = U(b, hub, spur)
    return p.cut(cyl(AXLE_D + BORE_CLR, -50, 50))


def output_gear_local(phase=0.0):
    _, b = bevel(phase)
    hub = cyl(HUB_D + 1.0, -(Z_OUT_HUB_TOP - CONE_H), 0.3)
    p = U(b, hub)
    return p.cut(dbore(OUT_SHAFT_D + 0.1, 2.5 + 0.05, -50, 50))


def motor_pinion_local(phase=0.0):
    sp = SpurGear(SPUR_MODULE, SPUR_TEETH_PN, SPUR_W, backlash=0.05).build().rotate((0, 0, 0), (0, 0, 1), phase)
    return sp.cut(dbore(MOTOR["shaft_d"] + 0.1, MOTOR["shaft_flat"] + 0.05, -50, 50))


def carrier():
    """Inverted-U yoke: two arms journalled on the input-gear hubs + top bridge
    carrying the output shaft bushing.  Built in assembly frame (print bridge-down)."""
    parts = []
    for sgn in (1, -1):
        x0, x1 = sorted((sgn * X_ARM0, sgn * X_ARM1))
        ring = cyl(ARM_W, 0, x1 - x0, axis="X").translate(cq.Vector(x0, 0, 0))
        plate = box(x0, x1, -ARM_W / 2, ARM_W / 2, 0, Z_BRIDGE1)
        parts += [ring, plate]
    bridge = box(-X_ARM1, X_ARM1, -ARM_W / 2, ARM_W / 2, Z_BRIDGE0, Z_BRIDGE1)
    boss = cyl(7.0, Z_BRIDGE0 - 0.0, Z_BOSS1)
    c = U(*parts, bridge, boss)
    c = c.cut(cyl(HUB_D + BORE_CLR + 0.1, -X_ARM1 - 1, X_ARM1 + 1, axis="X"))
    c = c.cut(cyl(OUT_SHAFT_D + BORE_CLR, Z_BRIDGE0 - 1, Z_BOSS1 + 1))
    return c


def head_plate():
    w, d, t = HEAD_PLATE
    p = box(-w / 2, w / 2, -d / 2, d / 2, Z_HEAD0, Z_HEAD1)
    p = p.cut(dbore(OUT_SHAFT_D, 2.5, Z_HEAD0 - 1, Z_HEAD1 + 1))   # press fit on D-flat pin
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(cyl(2.2, Z_HEAD0 - 1, Z_HEAD1 + 1, center=(sx * HEAD_HOLE_PITCH / 2, sy * HEAD_HOLE_PITCH / 2, 0)))
    return p


def motor_body(side):
    """N20 gearmotor placeholder (not printed). side=+1 drives the +X input."""
    w, h = MOTOR["w"], MOTOR["h"]
    x1 = MOTOR_FACE_X
    x0 = x1 - MOTOR_L
    body = box(x0, x1, -w / 2, w / 2, -h / 2, h / 2)
    body = cq.Workplane().add(body).edges("|X").fillet(1.5).val()
    shaft = cyl(MOTOR["shaft_d"], x1, X_SPUR1 + 0.3, axis="X")
    m = U(body, shaft).translate(cq.Vector(0, MOTOR_Y, MOTOR_Z))
    if side < 0:
        m = m.rotate((0, 0, 0), (0, 0, 1), 180)
    return m


def base():
    """Frame: plate + two axle towers + cradle for both N20 motors."""
    w_y = 32.0
    plate = box(-X_TOWER1, X_TOWER1, -w_y / 2, w_y / 2, Z_BASE_BOT, Z_BASE_TOP)
    towers = []
    for sgn in (1, -1):
        x0, x1 = sorted((sgn * X_TOWER0, sgn * X_TOWER1))
        towers.append(box(x0, x1, -6, 6, Z_BASE_TOP - 0.1, 0))
        towers.append(cyl(12, 0, x1 - x0, axis="X").translate(cq.Vector(x0, 0, 0)))
    cr_top = MOTOR_Z + 2.0
    cradle = box(-MOTOR_FACE_X + 2, MOTOR_FACE_X - 2, -(MOTOR_Y + 7.5), MOTOR_Y + 7.5, Z_BASE_TOP - 0.1, cr_top)
    b = U(plate, *towers, cradle)
    # motor pockets (+0.2 clearance), full length
    w, h = MOTOR["w"] + 0.3, MOTOR["h"] + 0.3
    for sgn in (1, -1):
        pk = box(-30, 30, -w / 2, w / 2, -h / 2, h / 2).translate(cq.Vector(0, sgn * MOTOR_Y, MOTOR_Z))
        b = b.cut(pk)
    # axle holes (press fit), mount holes
    b = b.cut(cyl(AXLE_D - 0.05, -40, 40, axis="X"))
    for sx in (-1, 1):
        for sy in (-1, 1):
            b = b.cut(cyl(2.2, Z_BASE_BOT - 1, Z_BASE_TOP + 1, center=(sx * (X_TOWER1 - 4), sy * (w_y / 2 - 3.5), 0)))
    return b


# ------------------------------------------------------------------ placement
def place_input(local, side):
    s = local.translate(cq.Vector(0, 0, -CONE_H))
    s = s.rotate((0, 0, 0), (0, 1, 0), -90)                    # back -> +X
    if side < 0:
        s = s.rotate((0, 0, 0), (0, 0, 1), 180)
    return s


def place_output(local):
    s = local.translate(cq.Vector(0, 0, -CONE_H))
    return s.rotate((0, 0, 0), (0, 1, 0), 180)                 # back -> +Z


def place_pinion(local, side):
    s = local.rotate((0, 0, 0), (0, 1, 0), 90)                 # axis -> +X
    s = s.translate(cq.Vector(X_SPUR0, MOTOR_Y, MOTOR_Z))
    if side < 0:
        s = s.rotate((0, 0, 0), (0, 0, 1), 180)
    return s


def inter_vol(a, b):
    try:
        v = a.intersect(b).Volume()
        return abs(v)
    except Exception:
        return float("nan")


def best_phase(fixed, make, pitch_deg, n=8):
    best = None
    for i in range(n):
        ph = pitch_deg * i / n
        s = make(ph)
        v = inter_vol(fixed, s)
        if best is None or v < best[1]:
            best = (ph, v, s)
    return best


def build(check=True):
    OUT.mkdir(exist_ok=True)
    report = {}
    out_l = output_gear_local(0.0)
    out_g = place_output(out_l)
    tau = 360.0 / TEETH
    # mesh phasing of the inputs against the output gear (bevel teeth only)
    out_teeth = place_output(bevel(0.0)[1])
    ph_r, v_r, _ = best_phase(out_teeth, lambda p: place_input(bevel(p)[1], +1), tau)
    ph_l, v_l, _ = best_phase(out_teeth, lambda p: place_input(bevel(p)[1], -1), tau)
    in_r_l = input_gear_local(ph_r)
    in_r = place_input(in_r_l, +1)
    in_l = place_input(input_gear_local(ph_l), -1)
    # pinion phasing against the input spurs
    tau_p = 360.0 / SPUR_TEETH_PN
    ph_pr, v_pr, pin_r = best_phase(in_r, lambda p: place_pinion(motor_pinion_local(p), +1), tau_p)
    ph_pl, v_pl, pin_l = best_phase(in_l, lambda p: place_pinion(motor_pinion_local(p), -1), tau_p)
    report["phase_deg"] = dict(input_R=ph_r, input_L=ph_l, pinion_R=ph_pr, pinion_L=ph_pl)
    report["mesh_overlap_mm3"] = dict(out_vs_inR=v_r, out_vs_inL=v_l, inR_vs_pinR=v_pr, inL_vs_pinL=v_pl)

    parts = {
        "base":          (base(), (0.55, 0.58, 0.62)),
        "axle_3mm":      (cyl(AXLE_D, -X_TOWER1, X_TOWER1, axis="X"), (0.80, 0.80, 0.82)),
        "input_gear_R":  (in_r, (0.93, 0.62, 0.15)),
        "input_gear_L":  (in_l, (0.20, 0.55, 0.90)),
        "output_gear":   (out_g, (0.30, 0.75, 0.35)),
        "carrier":       (carrier(), (0.85, 0.85, 0.80)),
        "output_shaft_3mm": (cyl(OUT_SHAFT_D, CONE_H - 3.0, Z_HEAD1), (0.80, 0.80, 0.82)),
        "head_plate":    (head_plate(), (0.85, 0.30, 0.30)),
        "motor_N20_R":   (motor_body(+1), (0.25, 0.25, 0.28)),
        "motor_N20_L":   (motor_body(-1), (0.25, 0.25, 0.28)),
        "pinion_R":      (pin_r, (0.93, 0.80, 0.30)),
        "pinion_L":      (pin_l, (0.40, 0.75, 0.95)),
    }
    report["valid"] = {k: bool(v[0].isValid()) for k, v in parts.items()}
    report["volume_mm3"] = {k: round(v[0].Volume(), 1) for k, v in parts.items()}
    bb = cq.Compound.makeCompound([v[0] for v in parts.values()]).BoundingBox()
    report["assembly_bbox_mm"] = [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)]

    if check:
        # all non-meshing pairs should have ~0 overlap (journal/press fits excluded)
        expected = {("input_gear_R", "output_gear"), ("input_gear_L", "output_gear"),
                    ("input_gear_R", "pinion_R"), ("input_gear_L", "pinion_L"),
                    ("axle_3mm", "base"), ("output_shaft_3mm", "output_gear"),
                    ("output_shaft_3mm", "head_plate"), ("motor_N20_R", "pinion_R"),
                    ("motor_N20_L", "pinion_L")}
        names = list(parts)
        clashes = {}
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                if (a, b) in expected or (b, a) in expected:
                    continue
                v = inter_vol(parts[a][0], parts[b][0])
                if v > 1e-3:
                    clashes[f"{a}|{b}"] = round(v, 3)
        report["unexpected_overlaps_mm3"] = clashes
        # sweep: pitch the carrier group +-45 deg and look for collisions with the frame
        sweep = {}
        moving = ["carrier", "output_gear", "output_shaft_3mm", "head_plate"]
        static = ["base", "motor_N20_R", "motor_N20_L", "pinion_R", "pinion_L", "input_gear_R", "input_gear_L"]
        for ang in (-60, -45, 45, 60):
            hits = {}
            for m in moving:
                sm = parts[m][0].rotate((0, 0, 0), (1, 0, 0), ang)
                for s in static:
                    if m == "output_gear" and s.startswith("input_gear"):
                        continue
                    v = inter_vol(sm, parts[s][0])
                    if v > 1e-3:
                        hits[f"{m}|{s}"] = round(v, 3)
            sweep[str(ang)] = hits
        report["pitch_sweep_overlaps_mm3"] = sweep

    # ---------- export
    asm = cq.Assembly(name="neck_differential")
    for k, (s, col) in parts.items():
        asm.add(s, name=k, color=cq.Color(*col))
    asm.save(str(OUT / "neck_diff_assembly.step"))
    stl = OUT / "stl"
    stl.mkdir(exist_ok=True)
    printable = {
        "input_gear_x2": input_gear_local(0.0),
        "output_gear": out_l.rotate((0, 0, 0), (1, 0, 0), 180),   # hub down, teeth up
        "carrier": parts["carrier"][0].rotate((0, 0, 0), (1, 0, 0), 180),  # bridge on the bed
        "head_plate": parts["head_plate"][0],
        "base": parts["base"][0],
        "motor_pinion_x2": motor_pinion_local(0.0),
    }
    for k, s in printable.items():
        cq.exporters.export(cq.Workplane().add(s), str(stl / f"{k}.stl"), tolerance=0.02, angularTolerance=0.1)
    report["dims"] = dict(CONE_H=round(CONE_H, 3), bevel_OD=round(MODULE * TEETH + 2 * MODULE * math.cos(math.radians(45)), 2),
                          spur_center_distance=SPUR_CD, motor_axis=(round(MOTOR_Y, 2), round(MOTOR_Z, 2)),
                          X_arm=(round(X_ARM0, 2), round(X_ARM1, 2)), X_spur=(round(X_SPUR0, 2), round(X_SPUR1, 2)),
                          X_tower=(round(X_TOWER0, 2), round(X_TOWER1, 2)), Z_bridge=(round(Z_BRIDGE0, 2), round(Z_BRIDGE1, 2)),
                          Z_head=(round(Z_HEAD0, 2), round(Z_HEAD1, 2)), Z_base=(round(Z_BASE_BOT, 2), round(Z_BASE_TOP, 2)))
    (OUT / "check_report.json").write_text(json.dumps(report, indent=2))
    return parts, report


if __name__ == "__main__":
    _, rep = build(check="--nocheck" not in sys.argv)
    print(json.dumps(rep, indent=2))
