#!/usr/bin/env python3
"""SCS0009 + included horn + 20T m0.8 gear (horn-mounted).  Units: mm.

HORN_TYPE = "single_arm": trimmed single-arm horn sits in the gear pocket; one
center screw clamps gear and horn to the servo (default).
HORN_TYPE = "disc": previous round-disc version, described below.

Frame: servo spline axis = +Z, spline tip at z = 0, +Z points out of the servo.
Servo body length runs along Y (case extends to -Y from the spline axis).

The gear cannot be pressed onto the spline, so the included round horn goes on the
spline (held by the M2x4 horn screw) and the printed gear is screwed to the horn.
The disc horn is about dia 17.6, the same as the 20T tip diameter, and larger than
the root diameter 13.8, so the horn cannot sit inside a pocket in the gear.
Instead the gear sits on the outer face of the disc, is located by a skirt around
the disc rim and by pegs that enter the outer horn holes (torque through shape),
and is clamped by self-tapping screws through the inner horn holes.
"""
import json, math
from pathlib import Path
import cadquery as cq
from cq_gears import SpurGear

HERE = Path(__file__).resolve().parent

# "single_arm" (new) or "disc" (previous version). CLI: --horn single_arm|disc
import os
HORN_TYPE = os.environ.get("HORN_TYPE", "single_arm")
SERVO_STEP = HERE.parent / "ref" / "SCS0009.stp"

# ---------------------------------------------------------------- servo (SCS0009)
# Datasheet A/0 2020-11-23 p.6 drawing + vendor STEP SCS009-20230110-S.stp (same as rev7)
SERVO_TIP_Y_IN_STEP = 27.0     # STEP y of spline tip
SERVO_AXIS_Z_IN_STEP = -5.7   # STEP z of spline axis
CASE_TOP_Z = -2.9             # boss / case top face, below spline tip (STEP)
CASE_SHOULDER_Z = -5.9        # top case face around the boss (STEP)
SPLINE_TEETH = 20
SPLINE_OD = 3.95
SPLINE_ROOT_R = 1.84      # female valley radius; male spline root ~1.77 (STEP)
SOCKET_PHASE = 9.0        # star valley aligned with male tooth (STEP phase)

# ---------------------------------------------------------------- horn (round disc)
# Measured from the kit photo (user attachment), scaled by the spline OD 3.95 mm
# (~13.6 px/mm).  Photo scale is good to roughly +-3 %.  No official horn drawing found.
HORN_DISC_D = 17.6        # photo: 239 px -> 17.6
HORN_DISC_T = 1.6         # ESTIMATE (not visible in photo)
HORN_HUB_OD = 5.8         # photo: ~5.8
HORN_HUB_H = 1.5          # ESTIMATE: hub protruding on the outer face (covers spline tip)
HORN_HUB_BELOW = 0.0      # disc underside assumed seated on the boss face
DISC_SEAT_GAP = 0.0       # gap between boss face and disc underside
HORN_CENTER_HOLE_D = 2.2  # M2 clearance (photo ~1.9-2.1)
HORN_HEAD_CB_D = 4.0      # ESTIMATE: counterbore for M2 head
HORN_HEAD_CB_DEPTH = 1.4  # ESTIMATE (>= M2 head 1.3)
HORN_HOLE_D = 1.2         # photo 0.7-1.1 (blurred); AmazingHand drills these 1.5 for M2 tap
HORN_OUTER_R = 7.38       # photo
HORN_OUTER_ANG = (16.1, 36.0, 55.8, 196.0, 216.1, 236.0)
HORN_INNER_R = 5.88       # photo
HORN_INNER_ANG = (105.6, 125.6, 285.9, 306.0)

# ---------------------------------------------------------------- gear (rev7 servo gear)
GEAR_MODULE = 0.8
# 20 (original) or 24. CLI: --teeth 20|24. 24T is available for the single-arm horn.
GEAR_TEETH = int(os.environ.get("GEAR_TEETH", "20"))
GEAR_PRESSURE_ANGLE = 20.0
GEAR_W = 2.7              # tooth face width, same as rev7 SPUR_W
GEAR_BACKLASH = 0.10
GEAR_PHASE = 0.0

CLR = 0.15                # radial clearance horn -> gear pocket/skirt
SKIRT_WALL = 1.0
FLANGE_INNER_D = 12.6     # flange reaches inside the root dia 13.8, closing the gaps between teeth
SKIRT_AXIAL_CLR = 0.2     # skirt stops this far above the disc bottom
PEG_CLR = 0.10            # radial clearance peg -> horn hole
PEG_LEN = 1.2             # peg insertion into the disc (<= DISC_T - 0.3)
PEG_HOLES = HORN_OUTER_ANG          # pegs in the 6 outer holes
SCREW_HOLES = HORN_INNER_ANG        # screws through the 4 inner holes
SCREW_D = 2.0             # included "2x7" self-tapping screws (AmazingHand BOM)
SCREW_PILOT_D = 1.6       # pilot in printed gear
SCREW_PILOT_DEPTH = 2.3   # blind, leaves 0.4 mm to the outer face
SCREW_CLEAR_D = 2.2       # horn holes are opened to this so the screw passes the horn
SCREW_HEAD_D = 3.6        # ESTIMATE pan head
SCREW_HEAD_H = 1.2        # ESTIMATE
SCREW_LEN = 4.0           # under-head length used in the model (included 2x7 is too long)
CENTER_ACCESS_D = 4.6     # gear centre hole: M2 head + PH0 screwdriver


def cyl(d, z0, z1, x=0.0, y=0.0):
    return cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(x, y, z0))


def spline_socket(z0, z1):
    """20T female serration, star polygon like rev7 spline_hole (press fit)."""
    pts = []
    for i in range(SPLINE_TEETH * 2):
        r = SPLINE_OD / 2 + 0.05 if i % 2 == 0 else SPLINE_ROOT_R
        a = math.pi * i / SPLINE_TEETH
        pts.append((r * math.cos(a), r * math.sin(a)))
    s = cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()
    return s.rotate((0, 0, 0), (0, 0, 1), SOCKET_PHASE)


def polar(r, ang):
    a = math.radians(ang)
    return r * math.cos(a), r * math.sin(a)


# heights
DISC_BOT = CASE_TOP_Z + DISC_SEAT_GAP
DISC_TOP = DISC_BOT + HORN_DISC_T
HUB_TOP = DISC_TOP + HORN_HUB_H
HUB_BOT = DISC_BOT - HORN_HUB_BELOW
GEAR_Z0 = DISC_TOP                      # gear underside on disc outer face
GEAR_Z1 = GEAR_Z0 + GEAR_W


def servo():
    s = cq.importers.importStep(str(SERVO_STEP))
    s = s.rotate((0, 0, 0), (1, 0, 0), 90).translate((0, SERVO_AXIS_Z_IN_STEP, -SERVO_TIP_Y_IN_STEP))
    return s.val()


def horn(drill_screw_holes=True):
    h = cyl(HORN_DISC_D, DISC_BOT, DISC_TOP)
    h = h.fuse(cyl(HORN_HUB_OD, HUB_BOT, HUB_TOP)).clean()
    h = h.cut(spline_socket(HUB_BOT - 1, 0.05))   # socket reaches past the spline tip
    h = h.cut(cyl(HORN_CENTER_HOLE_D, HUB_BOT - 1, HUB_TOP + 1))
    h = h.cut(cyl(HORN_HEAD_CB_D, HUB_TOP - HORN_HEAD_CB_DEPTH, HUB_TOP + 1))
    for a in HORN_OUTER_ANG + HORN_INNER_ANG:
        x, y = polar(HORN_OUTER_R if a in HORN_OUTER_ANG else HORN_INNER_R, a)
        d = HORN_HOLE_D   # screws come from the gear side and tap into the horn holes
        h = h.cut(cyl(d, DISC_BOT - 1, DISC_TOP + 1, x, y))
    return h.clean()


def gear():
    g = SpurGear(GEAR_MODULE, GEAR_TEETH, GEAR_W, backlash=GEAR_BACKLASH, clearance=0.1).build()
    g = g.translate(cq.Vector(0, 0, GEAR_Z0))
    if GEAR_PHASE:
        g = g.rotate((0, 0, 0), (0, 0, 1), GEAR_PHASE)
    skirt_in = HORN_DISC_D + 2 * CLR
    skirt_bot = DISC_BOT + SKIRT_AXIAL_CLR
    skirt = cyl(skirt_in + 2 * SKIRT_WALL, skirt_bot, GEAR_Z0 + 0.3).cut(
        cyl(skirt_in, skirt_bot - 1, GEAR_Z0 + 0.4))
    # flange on the gear underside tying the skirt to the tooth tips
    flange = cyl(skirt_in + 2 * SKIRT_WALL, GEAR_Z0, GEAR_Z0 + 0.5).cut(
        cyl(FLANGE_INNER_D, GEAR_Z0 - 0.1, GEAR_Z0 + 0.6))
    g = g.fuse(skirt).fuse(flange).clean()
    peg_d = HORN_HOLE_D - 2 * PEG_CLR
    for a in PEG_HOLES:
        x, y = polar(HORN_OUTER_R, a)
        g = g.fuse(cyl(peg_d, DISC_TOP - PEG_LEN, GEAR_Z0 + 0.01, x, y))
    g = g.clean()
    # recess for the horn hub that protrudes on the disc outer face
    g = g.cut(cyl(HORN_HUB_OD + 2 * CLR, GEAR_Z0 - 0.5, HUB_TOP + 0.15))
    g = g.cut(cyl(CENTER_ACCESS_D, GEAR_Z0 - 1, GEAR_Z1 + 1))
    for a in SCREW_HOLES:
        x, y = polar(HORN_INNER_R, a)
        g = g.cut(cyl(SCREW_CLEAR_D, GEAR_Z0 - 1, GEAR_Z1 + 1, x, y))
    return g.clean()


def screws():
    """Self-tapping screws from the gear outer face, through the gear, tapping the horn holes.
    Modelled length SCREW_LEN under the head; the tip stops inside the disc."""
    out = []
    for a in SCREW_HOLES:
        x, y = polar(HORN_INNER_R, a)
        head = cyl(SCREW_HEAD_D, GEAR_Z1, GEAR_Z1 + SCREW_HEAD_H, x, y)
        shank = cyl(SCREW_D, GEAR_Z1 - SCREW_LEN, GEAR_Z1, x, y)
        out.append(head.fuse(shank).clean())
    return out


def center_screw():
    """M2x4 horn screw, simplified: head in the horn counterbore, shank down into the spline."""
    head_top = HUB_TOP
    head = cyl(3.8, head_top - 1.3, head_top)
    shank = cyl(2.0, head_top - 1.3 - 4.0, head_top - 1.3)
    return head.fuse(shank).clean()


def vol(a, b):
    try:
        return abs(a.intersect(b).Volume())
    except Exception:
        return float("nan")



# ======================================================================
# SINGLE-ARM horn (top-left horn in kit photo).  All values in mm.
# Plan dimensions of the arm: estimated from the kit photo (~13.62 px/mm).
# Hub and arm thickness: user caliper measurements.
# ======================================================================
SA_HUB_D        = 6.0       # MEASURED by user
HUB_H           = 4.0       # MEASURED by user: total hub height
ARM_T           = 1.6       # MEASURED by user: arm plate thickness
HUB_LONG        = 2.0       # MEASURED by user: long protrusion beyond arm
HUB_SHORT       = 0.4       # MEASURED by user: short protrusion beyond arm
HUB_LONG_SIDE   = "servo"   # flip: "servo" (long side toward servo) or "gear"
if HUB_LONG_SIDE not in ("servo", "gear"):
    raise ValueError("HUB_LONG_SIDE must be 'servo' or 'gear'")
ARM_Z0          = HUB_LONG if HUB_LONG_SIDE == "servo" else HUB_SHORT
                            # servo-side hub face -> servo-side arm face
SA_SERVO_GAP    = 0.0       # hub bottom above the servo boss (z=-2.9)
SA_ARM_TIP      = 16.8      # hub centre -> original arm tip
SA_ARM_W0       = 5.6       # arm width extrapolated to hub centre
SA_ARM_W1       = 4.5       # arm width at the end rounding
SA_ARM_END_C    = 14.55     # centre of the rounded original end
SA_HOLES        = (6.8, 9.7, 12.2, 14.6)   # photo, distance from hub centre
SA_HOLE_D       = 0.9       # ESTIMATE from photo (~0.85, blurred)
SA_CENTER_D     = 2.2

SA_CLR          = 0.15      # clearance between horn and gear pocket (per side)
SA_ROOT_R       = 6.90      # actual root radius of the cq_gears 20T m0.8 gear
SA_MIN_WALL     = 1.20
ARM_CUT_R       = 4.8       # hub centre -> straight cut line, measured along the arm

SA_VARIANTS = {
    # teeth: minimum pocket-to-root wall, straight cut distance from hub centre
    20: dict(min_wall=1.20, cut=4.8),
    24: dict(min_wall=1.50, cut=6.3),
}

def configure_teeth(teeth):
    global GEAR_TEETH, SA_ROOT_R, SA_MIN_WALL, ARM_CUT_R, SA_SUFFIX
    if teeth not in SA_VARIANTS:
        raise ValueError(f"GEAR_TEETH must be one of {sorted(SA_VARIANTS)}")
    GEAR_TEETH = teeth
    SA_ROOT_R = round(float(SpurGear(GEAR_MODULE, teeth, 1.0, pressure_angle=GEAR_PRESSURE_ANGLE,
                                     backlash=GEAR_BACKLASH, clearance=0.1).rd), 6)
    SA_MIN_WALL = SA_VARIANTS[teeth]["min_wall"]
    ARM_CUT_R = SA_VARIANTS[teeth]["cut"]
    SA_SUFFIX = "_single_arm" if teeth == 20 else f"_single_arm_{teeth}T"

def sa_name(name):
    """Map original single-arm names to the selected gear variant."""
    if GEAR_TEETH == 20 or "single_arm" not in name:
        return name
    stem, dot, ext = name.rpartition(".")
    if not dot:
        stem, ext = name, ""
    stem = stem.replace("gear_20T_horn_mount_", f"gear_{GEAR_TEETH}T_horn_mount_")
    if stem.startswith("renders_single_arm"):
        stem = stem.replace("renders_single_arm", "renders"+SA_SUFFIX, 1)
    else:
        stem = stem.replace("_single_arm", "", 1) + SA_SUFFIX
    return stem + dot + ext

configure_teeth(GEAR_TEETH)
SA_POCKET_DEPTH_CLR = 0.0   # 0: gear rests on the arm outer face
SA_HUB_DEPTH_CLR    = 0.10  # hub top clearance: clamping goes through the arm

SA_SCREW_LEN    = 6.0       # M2x6 pan-head machine screw
SA_SCREW_D      = 2.0
SA_SCREW_CLEAR  = 2.3
SA_HEAD_D       = 3.8
SA_HEAD_H       = 1.4
SA_CB_D         = 4.4
SA_CB_EXTRA     = 0.10      # head sits this far below the outer face
SA_WEB          = 0.80      # gear material between hub top and screw seat
SA_THREAD_DEPTH = 5.00      # ESTIMATE: vendor STEP hole ends 5.0 below spline tip
SA_MIN_BOTTOM   = 0.30

SA_BOT   = CASE_TOP_Z + SA_SERVO_GAP
SA_TOP   = SA_BOT + HUB_H
SA_ARM0  = SA_BOT + ARM_Z0
SA_ARM1  = SA_ARM0 + ARM_T
SA_GZ0   = SA_ARM0
SA_SEAT  = SA_TOP + SA_HUB_DEPTH_CLR + SA_WEB
SA_GZ1   = SA_SEAT + SA_HEAD_H + SA_CB_EXTRA


def sa_width(x):
    return SA_ARM_W0 + (SA_ARM_W1 - SA_ARM_W0) * x / SA_ARM_END_C


def _sa_profile(z0, z1, trimmed=True, off=0.0):
    """Single-arm outline, arm along +X.  off > 0 expands it for the pocket."""
    if not (0 <= ARM_Z0 and ARM_Z0 + ARM_T <= HUB_H + 1e-9):
        raise ValueError("ARM_Z0 and ARM_T must keep the arm within HUB_H")
    shape = cyl(SA_HUB_D + 2 * off, z0, z1)
    k = (SA_ARM_W1 - SA_ARM_W0) / (2 * SA_ARM_END_C)
    side = off * math.sqrt(1 + k * k)
    if trimmed:
        end = ARM_CUT_R
        hw = sa_width(end) / 2
        # extend the cut face by off; round the pocket corners with circles
        pts = [(0, -(sa_width(0) / 2 + side)),
               (end, -(hw + side)),
               (end, +(hw + side)),
               (0, +(sa_width(0) / 2 + side))]
        arm = cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()
        shape = shape.fuse(arm)
        if off > 0:
            rect = cq.Solid.makeBox(off, 2 * hw, z1 - z0, cq.Vector(end, -hw, z0))
            shape = shape.fuse(rect)
            for sy in (-1, 1):
                shape = shape.fuse(cyl(2 * off, z0, z1, end, sy * hw))
    else:
        r = SA_ARM_W1 / 2
        ex = SA_ARM_END_C
        pts = [(0, -sa_width(0) / 2), (ex, -r), (ex, r), (0, sa_width(0) / 2)]
        arm = cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()
        # rounded tip: compress circle to reach SA_ARM_TIP if needed
        tip = cyl(2 * r, z0, z1, ex, 0)
        shape = shape.fuse(arm).fuse(tip)
    return shape.clean()


def single_horn(trimmed=True):
    hub = cyl(SA_HUB_D, SA_BOT, SA_TOP)
    arm = _sa_profile(SA_ARM0, SA_ARM1, trimmed=trimmed)
    h = hub.fuse(arm).clean()
    # Spline enters from the servo side; the outer lip retains the horn.
    h = h.cut(spline_socket(SA_BOT - 1, min(0.0, SA_TOP - 0.4)))
    h = h.cut(cyl(SA_CENTER_D, SA_BOT - 1, SA_TOP + 1))
    for x in SA_HOLES:
        if (not trimmed) or x - SA_HOLE_D / 2 < ARM_CUT_R:
            h = h.cut(cyl(SA_HOLE_D, SA_ARM0 - 1, SA_ARM1 + 1, x, 0))
    return h.clean()


def single_gear():
    g = SpurGear(GEAR_MODULE, GEAR_TEETH, SA_GZ1 - SA_GZ0, pressure_angle=GEAR_PRESSURE_ANGLE,
                 backlash=GEAR_BACKLASH, clearance=0.1).build()
    g = g.translate(cq.Vector(0, 0, SA_GZ0))
    if GEAR_PHASE:
        g = g.rotate((0, 0, 0), (0, 0, 1), GEAR_PHASE)
    pocket = _sa_profile(SA_GZ0 - 1, SA_ARM1 + SA_POCKET_DEPTH_CLR, trimmed=True, off=SA_CLR)
    g = g.cut(pocket)
    g = g.cut(cyl(SA_HUB_D + 2 * SA_CLR, SA_GZ0 - 1, SA_TOP + SA_HUB_DEPTH_CLR))
    g = g.cut(cyl(SA_SCREW_CLEAR, SA_GZ0 - 1, SA_GZ1 + 1))
    g = g.cut(cyl(SA_CB_D, SA_SEAT, SA_GZ1 + 1))
    return g.clean()


def single_screw(length=None):
    length = SA_SCREW_LEN if length is None else length
    head = cyl(SA_HEAD_D, SA_SEAT, SA_SEAT + SA_HEAD_H)
    shank = cyl(SA_SCREW_D, SA_SEAT - length, SA_SEAT)
    return head.fuse(shank).clean()


def build_single():
    return servo(), single_horn(True), single_gear(), single_screw(), single_horn(False)


def main_single():
    import trimesh
    out = HERE
    sv, hn, gr, sc, full = build_single()
    parts = {
        sa_name("servo_SCS0009_single_arm"): sv,
        sa_name("horn_single_arm"): hn,
        sa_name("gear_20T_horn_mount_single_arm"): gr,
    }
    for n, p in parts.items():
        cq.exporters.export(cq.Workplane().add(p), str(out / f"{n}.step"))
    cq.exporters.export(cq.Workplane().add(full), str(out / sa_name("horn_single_arm_uncut.step")))
    stls = {
        sa_name("gear_20T_horn_mount_single_arm.stl"): gr,
        sa_name("horn_single_arm.stl"): hn,
        sa_name("horn_single_arm_uncut.stl"): full,
    }
    # printable gear STL: outer face on the bed
    printable = gr.rotate((0, 0, 0), (1, 0, 0), 180)
    printable = printable.translate(cq.Vector(0, 0, -printable.BoundingBox().zmin))
    stls[sa_name("gear_20T_horn_mount_single_arm_print.stl")] = printable
    for n, p in stls.items():
        cq.exporters.export(cq.Workplane().add(p), str(out / n), tolerance=0.01, angularTolerance=0.1)

    asm = cq.Assembly(name="SCS0009"+SA_SUFFIX+"_horn_gear")
    asm.add(sv, name="servo_SCS0009", color=cq.Color(.15, .15, .17))
    asm.add(hn, name=sa_name("horn_single_arm"), color=cq.Color(.92, .92, .90))
    asm.add(gr, name=sa_name("gear_20T_horn_mount_single_arm"), color=cq.Color(.93, .80, .30))
    asm.add(sc, name=f"screw_M2x{SA_SCREW_LEN:g}", color=cq.Color(.6, .6, .65))
    asm.export(str(out / sa_name("servo_horn_gear_assembly_single_arm.step")))

    # Screw shank outside the spline: check collision above z=0 and the head.
    upper = cq.Solid.makeBox(40, 40, 40, cq.Vector(-20, -20, 0))
    sc_upper = sc.intersect(upper)
    shaft_part = sc.intersect(cq.Solid.makeBox(40, 40, 40, cq.Vector(-20, -20, -40)))
    screw_below_bore = sc.intersect(
        cq.Solid.makeBox(40, 40, 40, cq.Vector(-20, -20, -40 - SA_THREAD_DEPTH)))

    rep = {"HORN_TYPE": "single_arm"}
    rep["interference_mm3"] = {
        "servo_vs_horn": vol(sv, hn),
        "horn_vs_gear": vol(hn, gr),
        "servo_vs_gear": vol(sv, gr),
        "screw_vs_horn": vol(sc, hn),
        "screw_vs_gear": vol(sc, gr),
        "screw_vs_servo_above_spline_tip": vol(sc_upper, sv),
    }
    # Thread overlap: remove the screw material inside the bore envelope and
    # compare using a cylinder equal to the modelled minor diameter.
    core = cyl(1.5, SA_SEAT - SA_SCREW_LEN, 0)
    rep["screw_core_vs_servo_mm3"] = vol(core, sv)
    rep["screw_thread_overlap_with_simplified_servo_mm3"] = vol(shaft_part, sv)

    hw = sa_width(ARM_CUT_R) / 2
    horn_corner = math.hypot(ARM_CUT_R, hw)
    pocket_corner = horn_corner + SA_CLR
    rep["cut"] = dict(
        ARM_CUT_R=ARM_CUT_R,
        cut_width=2 * hw,
        remaining_arm_beyond_hub=ARM_CUT_R - SA_HUB_D / 2,
        original_center_to_tip=SA_ARM_TIP,
        removed_length=SA_ARM_TIP - ARM_CUT_R,
        horn_corner_radius=horn_corner,
        pocket_max_radius=pocket_corner,
        gear_root_radius=SA_ROOT_R,
        min_wall_to_root=SA_ROOT_R - pocket_corner,
        required_wall=SA_MIN_WALL,
    )
    rep["pocket"] = dict(radial_clearance=SA_CLR, arm_pocket_depth=SA_ARM1 + SA_POCKET_DEPTH_CLR - SA_GZ0,
                         hub_pocket_depth=SA_TOP + SA_HUB_DEPTH_CLR - SA_GZ0)

    rotation = {}
    for a in (2, 5, -5, 10):
        rotation[str(a)] = round(vol(hn, gr.rotate((0, 0, 0), (0, 0, 1), a)), 4)
    rep["rotation_overlap_mm3"] = rotation

    # Ray check of pocket clearances: sample points just outside the horn outline.
    probes = {}
    zmid = (SA_ARM0 + SA_ARM1) / 2
    for name, (x, y, dx, dy) in {
        "arm_end": (ARM_CUT_R, 0, 1, 0),
        "hub_back": (-SA_HUB_D / 2, 0, -1, 0),
        "hub_side": (0, SA_HUB_D / 2, 0, 1),
    }.items():
        found = None
        for i in range(1, 201):
            d = i * .005
            if gr.isInside(cq.Vector(x + dx * d, y + dy * d, zmid)):
                found = round(d, 3)
                break
        probes[name] = found
    rep["measured_pocket_clearance_mm"] = probes

    tip = SA_SEAT - SA_SCREW_LEN
    options = {}
    for L in (4, 5, 6, 7, 8, 10):
        t = SA_SEAT - L
        options[f"M2x{L}"] = dict(
            tip_z=round(t, 3),
            engagement_mm=round(max(0, min(SA_THREAD_DEPTH, -t)), 3),
            bottom_clearance_mm=round(t + SA_THREAD_DEPTH, 3),
            ok=bool(t <= -2.0 and t + SA_THREAD_DEPTH >= SA_MIN_BOTTOM),
        )
    rep["screw"] = dict(selected=f"M2x{SA_SCREW_LEN:g}", seat_z=SA_SEAT, tip_z=tip,
                        engagement_mm=-tip, assumed_thread_depth_mm=SA_THREAD_DEPTH,
                        bottom_clearance_mm=tip + SA_THREAD_DEPTH,
                        driver_access_d=SA_CB_D, options=options)
    access = cyl(SA_HEAD_D, SA_GZ1 + .001, SA_GZ1 + 20)
    rep["driver_path_overlap_mm3"] = sum(vol(access, p) for p in (sv, hn, gr))

    rep["z_levels"] = dict(servo_boss=CASE_TOP_Z, spline_tip=0, horn_bottom=SA_BOT,
                           arm_bottom=SA_ARM0, arm_top=SA_ARM1, horn_top=SA_TOP,
                           gear_bottom=SA_GZ0, screw_seat=SA_SEAT,
                           screw_head_top=SA_SEAT + SA_HEAD_H, gear_top=SA_GZ1)
    rep["stack"] = dict(
        gear_thickness=SA_GZ1 - SA_GZ0,
        added_vs_rev7_gear=SA_GZ1,
        added_vs_disc_gear=SA_GZ1 - 1.4,
        added_vs_rev7_including_heads=max(SA_GZ1, SA_SEAT + SA_HEAD_H),
        added_vs_disc_including_heads=max(SA_GZ1, SA_SEAT + SA_HEAD_H) - 2.6,
    )
    rep["servo_to_gear_distance_mm"] = sv.distance(gr) if hasattr(sv, "distance") else None
    rep["hub"] = dict(HUB_LONG_SIDE=HUB_LONG_SIDE, HUB_H=HUB_H, ARM_T=ARM_T, ARM_Z0=ARM_Z0)
    import_checks = {}
    for n, p in {**parts, sa_name("horn_single_arm_uncut"): full}.items():
        s = cq.importers.importStep(str(out / f"{n}.step"))
        import_checks[n + ".step"] = dict(valid=bool(s.val().isValid()), solids=s.solids().size())
    s = cq.importers.importStep(str(out / sa_name("servo_horn_gear_assembly_single_arm.step")))
    import_checks[sa_name("servo_horn_gear_assembly_single_arm.step")] = dict(valid=bool(s.val().isValid()), solids=s.solids().size())
    rep["step_reimport"] = import_checks
    rep["stl"] = {}
    for n in stls:
        mesh = trimesh.load(str(out / n))
        rep["stl"][n] = dict(watertight=bool(mesh.is_watertight), bodies=int(mesh.body_count),
                             volume=round(float(mesh.volume), 2))
    rep["gear_solids"] = len(gr.Solids())
    _blank = SpurGear(GEAR_MODULE, GEAR_TEETH, SA_GZ1-SA_GZ0, pressure_angle=GEAR_PRESSURE_ANGLE,
                      backlash=GEAR_BACKLASH, clearance=0.1)
    import numpy as np
    _mesh = trimesh.load(str(out / sa_name("gear_20T_horn_mount_single_arm.stl")))
    _v = np.asarray(_mesh.vertices)
    _rad = np.hypot(_v[:, 0], _v[:, 1])
    _outer = _rad > SA_ROOT_R - 0.05
    _pocket = (_v[:, 2] >= SA_GZ0-1e-4) & (_v[:, 2] <= SA_ARM1+1e-4) & (_rad < SA_ROOT_R-0.05)
    rep["gear"] = dict(teeth=GEAR_TEETH, module=GEAR_MODULE, pressure_angle=GEAR_PRESSURE_ANGLE,
                       pitch_d=2*float(_blank.r0), tip_d=2*float(_blank.ra), root_d=2*float(_blank.rd),
                       mesh_tip_d=2*float(_rad.max()), mesh_root_d=2*float(_rad[_outer].min()),
                       mesh_pocket_max_r=float(_rad[_pocket].max()),
                       mesh_min_wall_to_root=float(_rad[_outer].min()-_rad[_pocket].max()),
                       centre_distance_to_24T=GEAR_MODULE*(GEAR_TEETH+24)/2)
    if rep["gear"]["mesh_min_wall_to_root"] < SA_MIN_WALL - 1e-3:
        raise RuntimeError("Pocket-to-root wall is below the required minimum")
    (out / sa_name("check_report_single_arm.json")).write_text(json.dumps(rep, indent=2, default=float))
    print(json.dumps(rep, indent=2, default=float))

def main():
    global HORN_TYPE
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--horn", choices=["single_arm", "disc"], default=HORN_TYPE)
    ap.add_argument("--teeth", type=int, choices=sorted(SA_VARIANTS), default=GEAR_TEETH)
    args = ap.parse_args()
    HORN_TYPE = args.horn
    configure_teeth(args.teeth)
    if HORN_TYPE == "disc" and GEAR_TEETH != 20:
        ap.error("24T is available only with --horn single_arm; the disc version remains 20T")
    if HORN_TYPE == "single_arm":
        main_single()
    elif HORN_TYPE == "disc":
        main_disc()
    else:
        raise ValueError(HORN_TYPE)


def main_disc():
    out = HERE
    sv, hn, gr = servo(), horn(), gear()
    sc = screws()
    cs = center_screw()
    parts = {"servo_SCS0009": sv, "horn_disc": hn, "gear_20T_horn_mount": gr}
    for n, p in parts.items():
        cq.exporters.export(cq.Workplane().add(p), str(out / f"{n}.step"))
    cq.exporters.export(cq.Workplane().add(gr), str(out / "gear_20T_horn_mount.stl"), tolerance=0.01, angularTolerance=0.1)
    cq.exporters.export(cq.Workplane().add(hn), str(out / "horn_disc.stl"), tolerance=0.01, angularTolerance=0.1)
    asm = cq.Assembly(name="SCS0009_horn_gear")
    asm.add(sv, name="servo_SCS0009", color=cq.Color(0.15, 0.15, 0.17))
    asm.add(hn, name="horn_disc", color=cq.Color(0.92, 0.92, 0.90))
    asm.add(gr, name="gear_20T_horn_mount", color=cq.Color(0.93, 0.80, 0.30))
    for i, s in enumerate(sc):
        asm.add(s, name=f"screw_horn_to_gear_{i+1}", color=cq.Color(0.6, 0.6, 0.65))
    asm.add(cs, name="screw_M2x4_horn", color=cq.Color(0.6, 0.6, 0.65))
    asm.save(str(out / "servo_horn_gear_assembly.step"))

    rep = {}
    rep["interference_mm3"] = {
        "servo_vs_horn": vol(sv, hn),
        "horn_vs_gear": vol(hn, gr),
        "servo_vs_gear": vol(sv, gr),
        "screws_vs_servo": sum(vol(s, sv) for s in sc),
        "screws_vs_horn": sum(vol(s, hn) for s in sc),
        "center_screw_vs_gear": vol(cs, gr),
        "center_screw_vs_horn": vol(cs, hn),
    }
    # screw tip vs gear: modelled screw overlaps the pilot (thread engagement) -> report separately
    rep["screw_vs_gear_mm3 (clearance fit, expect 0)"] = sum(vol(s, gr) for s in sc)
    rep["screw_vs_horn_mm3 (thread engagement, expected > 0)"] = sum(vol(s, hn) for s in sc)
    # peg fit: pegs must be inside horn holes -> intersection 0 and clearance
    rep["gear_solids"] = len(gr.Solids())
    # radial clearance: horn disc vs skirt
    rep["skirt_inner_d"] = HORN_DISC_D + 2 * CLR
    rep["peg_d"] = HORN_HOLE_D - 2 * PEG_CLR
    bb = lambda p: p.BoundingBox()
    rep["z_levels"] = dict(case_top=CASE_TOP_Z, spline_tip=0.0, hub_bottom=HUB_BOT, disc_bottom=DISC_BOT,
                           disc_top=DISC_TOP, hub_top=HUB_TOP, gear_outer_face=GEAR_Z1,
                           skirt_bottom=DISC_BOT + SKIRT_AXIAL_CLR,
                           screw_head_top=GEAR_Z1 + SCREW_HEAD_H)
    rep["added_axial_vs_rev7_mm"] = GEAR_Z1 - 0.0   # rev7 gear outer face flush with spline tip
    rep["added_axial_incl_screw_heads_mm"] = GEAR_Z1 + SCREW_HEAD_H
    rep["hub_bottom_to_case_top_gap_mm"] = HUB_BOT - CASE_TOP_Z
    rep["screw_tip_z"] = GEAR_Z1 - SCREW_LEN
    rep["screw_tip_above_disc_bottom_mm"] = (GEAR_Z1 - SCREW_LEN) - DISC_BOT
    rep["screw_engagement_in_horn_mm"] = DISC_TOP - (GEAR_Z1 - SCREW_LEN)
    for n, p in parts.items():
        b = bb(p)
        rep.setdefault("bbox", {})[n] = [round(v, 3) for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)]
        rep.setdefault("valid", {})[n] = p.isValid()
    # STEP reimport validity
    for f in ["servo_SCS0009.step", "horn_disc.step", "gear_20T_horn_mount.step", "servo_horn_gear_assembly.step"]:
        s = cq.importers.importStep(str(out / f))
        rep.setdefault("step_reimport", {})[f] = dict(solids=s.solids().size(), valid=s.val().isValid())
    import trimesh
    for f in ["gear_20T_horn_mount.stl", "horn_disc.stl"]:
        m = trimesh.load(str(out / f))
        rep.setdefault("stl", {})[f] = dict(watertight=bool(m.is_watertight), bodies=int(m.body_count), volume=round(float(m.volume), 2))
    (out / "check_report.json").write_text(json.dumps(rep, indent=2, default=float))
    print(json.dumps(rep, indent=2, default=float))


if __name__ == "__main__":
    main()
