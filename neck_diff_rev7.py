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

rev7 (default if clean): input spur 24T (integral with the bevel) / servo gear 20T,
m0.8, no profile shift, centre distance 17.6 mm (same as rev6), ratio 24/20 = 1.2.
Starts from the rev6 layout (3 mm arms, POM bushings, outboard carrier, SCS0009).
Required motion is pitch ±30° and yaw ±45° (input ±75°, servo ±90°, inside the
±150° range, 60° servo margin).
rev6 is kept in neck_diff_rev6.py (NECK_DRIVE=rev6).

rev5: 2:1 reduction, input spur 36T / servo gear 18T, m0.8, no profile
shift, centre distance 21.6 mm.  Required motion is pitch ±30° and yaw ±45°
(input ±75°, servo ±150°).  Everything else is inherited from rev4 (3 mm arms,
POM flange bushings, outboard carrier, SCS0009).

rev4: arm thickness 3.0 mm; purchased POM flange bushings (ID3/OD4/L4,
flange Ø6×1) in the input gears (from each end), carrier arms, and the output
bridge-cap.  Arm bushing flanges sit between the spur and the arm as thrust
washers.  Input-gear flanges are flush in Ø6.2×1 counterbores.  Output shaft is
fixed to the output gear and runs in the cap bushing.

rev3: carrier arms moved OUTBOARD of the integral bevel+spur input gears
(order from centre along X: bevel -> hub -> spur -> carrier arm -> axle tower), so
nothing is sandwiched between bevel and spur.  Carrier pivots directly on the fixed
3 mm axle.  Bridge has an 18 mm window so the output gear drops in along its own axis;
a screwed bridge cap carries the output-shaft bushing.  Axle towers are split
(pillow-block caps) so the pre-assembled neck module drops in from above, and each
tower foot is offset in Y so the servos can slide in along X past it.

rev2: two Feetech SCS0009 serial-bus servos, each driving one input
bevel through a 1:1 spur pair (26T/26T, m0.8).  Servos hang vertically under the
axle, side by side, held by their mounting ears (M2 self-tapping) on a printed frame.
rev1 (N20 gearmotors, 3:1 spur) is kept in neck_diff_rev1_n20.py; run with
DRIVE=n20 (env NECK_DRIVE=n20) to rebuild it.

Run:  python neck_diff.py            -> writes STEP, STL, check report into ./model_rev7/
"""
from __future__ import annotations
import json, math, os, runpy, sys, urllib.request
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
SPUR_TEETH_IN = 24      # spur integrated on each input bevel (24:20 = 1.2 with the 20T)
SPUR_TEETH_PN = 20      # gear on servo spline (input θ = −ψ·20/24, direction reverses)
SPUR_W        = 2.7     # = exposed spline length of SCS0009 (2.8) - 0.1
SPUR_BACKLASH = 0.10    # spur tooth thinning [mm]

AXLE_D        = 3.0     # steel pin, cross axle (fixed in frame)
OUT_SHAFT_D   = 3.0     # steel pin, output (yaw) shaft
BORE_CLR      = 0.2     # diametral clearance for running fits
HUB_D         = 8.0     # solid hub joining bevel and spur (one printed part)
ARM_T         = 3.0     # carrier arm thickness (X); matches POM bushing body length
ARM_W         = 9.0     # carrier arm width (Y)
BRIDGE_T      = 3.0
WALL_CLR      = 0.5     # axial running gaps between neighbouring parts
TOWER_T       = 3.0
BASE_T        = 2.5
HEAD_PLATE    = (26.0, 26.0, 2.0)
HEAD_HOLE_PITCH = 20.0  # 4x M2 on 20 mm square
DRIVE         = os.environ.get("NECK_DRIVE", "rev7")      # "rev7" | "rev6" | "rev5" | "rev4" | "rev3" | "rev2" | "n20"
BRIDGE_HW     = 10.5    # bridge half-width (Y); wide enough for the output-gear window
CAP_T         = 2.0     # bridge cap plate thickness
CAP_SCREW_X   = 13.5    # 2x M2 cap screws at x=+-13.5
TOWER_Z0      = -8.0    # bottom of the axle-tower block (top half = removable cap)
TOWER_LEG_Y   = (-15.0, -5.3)   # +X tower foot (mirrored for -X); keeps servo slide path free

# Feetech SCS0009 (datasheet A/0 2020-11-23 + vendor STEP SCS009-20230110-S.stp)
# local STEP frame: spline axis +Y, x = 12.1 width, z = 23.3 length (ears +-16.25)
SCS = dict(
    width=12.1, body_len=23.3, ear_len=32.5, ear_w=11.0, ear_t=1.6,
    ear_y0=15.35,            # ear underside, local Y (16.8 mm above case bottom per drawing)
    hole_pitch=28.5, hole_d=2.0,          # 2-phi2 ear holes, 14.25 from centre line
    spline_off=5.7,          # spline axis offset from body centre (along length)
    case_top_y=24.2, spline_tip_y=27.0, bottom_y=-1.51,
    spline_teeth=20, spline_od=3.95, horn_screw="M2",
    step_url="https://cdn.shopify.com/s/files/1/0673/6848/5000/files/SCS009-20230110-S.stp?v=1761661153",
)
SCS_STEP = Path(__file__).resolve().parent / "ref" / "SCS0009.stp"
SERVO_Y_GAP   = 1.0     # gap between the two servo bodies (side by side in Y)
PILOT_D       = 1.6     # M2 self-tapping pilot hole in printed frame
FRAME_T       = 2.5     # ear pad thickness (X)

# On-hand POM flange bushing (ID 3 / OD 4 / L 4 incl. flange Ø6 × 1)
# STEP: bushing/pom_flange_bushing_3x4x4_F6x1.step  (flange at z=0..1, body z=1..4, axis +Z)
BUSH_STEP     = Path(__file__).resolve().parent / "bushing" / "pom_flange_bushing_3x4x4_F6x1.step"
BUSH          = dict(id=3.0, od=4.0, length=4.0, flange_d=6.0, flange_t=1.0)
BUSH_BORE     = 4.05    # printed hole for the OD (slip / light press on FDM or resin)
BUSH_CB_D     = 6.2     # printed flange counterbore
BUSH_CB_H     = 1.0
BUSH_FACE_CLR = 0.15    # running gap next to a flange thrust face
BUSH_COL      = (0.95, 0.88, 0.52)

# measured small-end root/web face of the m1.0 z16 bevel (planar disk inside the teeth)
WEB_Z         = 2.731688901721664   # local z of the web (back face is z=0, tooth tips ~3.813)
WEB_D         = 9.769910652862109   # diameter of that face = small-end root diameter

OUT = Path(os.environ["NECK_OUT"]).expanduser().resolve() if os.environ.get("NECK_OUT") else Path(__file__).resolve().parent / "model_rev7"

# ------------------------------------------------------------------ derived
def bevel(phase_deg=0.0):
    g = BevelGear(MODULE, TEETH, 45.0, FACE_W, pressure_angle=PRESSURE_ANG, backlash=BACKLASH)
    s = g.build()
    return g, s.rotate((0, 0, 0), (0, 0, 1), phase_deg)

G0 = BevelGear(MODULE, TEETH, 45.0, FACE_W, pressure_angle=PRESSURE_ANG, backlash=BACKLASH)
CONE_H = G0.cone_h                       # apex -> back face distance (8.83 for m1 z16)
BEVEL_H = 3.81                           # measured axial height of the toothed ring
BEVEL_OD = MODULE * TEETH + 2 * MODULE * math.cos(math.radians(45))
# spur must sit beyond the opposite servo's bottom end: 2*X_SPUR0 + SPUR_W > servo length 28.51
X_SPUR0 = max(CONE_H + 1.0, (28.51 - SPUR_W) / 2 + 0.35)
X_ARM0 = None  # set below (outboard of spur)
X_SPUR1 = X_SPUR0 + SPUR_W
X_ARM0 = X_SPUR1 + BUSH["flange_t"] + BUSH_FACE_CLR  # room for arm-bushing flange as thrust washer
X_ARM1 = X_ARM0 + ARM_T
X_TOWER0 = X_ARM1 + 0.5
X_TOWER1 = X_TOWER0 + TOWER_T
SPUR_CD = SPUR_MODULE * (SPUR_TEETH_IN + SPUR_TEETH_PN) / 2.0
# Same CD circle as rev6 (17.6 mm).  The 24T tip (r=10.4) is smaller than the
# 26T, but the binding clash is still the upper ear vs the *bevel* small-end
# (identical m1 z16 cone), so the ear-clear hang is unchanged: MOTOR_Y=12.0
# (~43° from vertical, 0.35 mm ear gap).  A more vertical hang (smaller MY)
# is taller than rev6 and still clips the bevel below MY≈11.5.  A flatter
# hang (larger MY) would be shorter but wider; height is already ≤ rev6, so
# depth wins and we keep MY=12.0.  The larger 20T (tip r=8.8) introduced no
# new static clashes at this pose.
MOTOR_Y = 12.0                                           # servo spline axis |y|
MOTOR_Z = -math.sqrt(SPUR_CD**2 - MOTOR_Y**2)            # servo spline axis z (below axle)
SPLINE_TIP_X = X_SPUR1                                    # spline end flush with gear face
SERVO_TX = SPLINE_TIP_X - SCS["spline_tip_y"]             # local Y -> asm X offset
EAR_X0 = SERVO_TX + SCS["ear_y0"]                          # ear underside (asm X)
BODY_Z0 = MOTOR_Z - SCS["spline_off"] - SCS["body_len"] / 2   # servo body bottom end
BODY_Z1 = MOTOR_Z - SCS["spline_off"] + SCS["body_len"] / 2   # servo body top end (near axle)
EAR_Z0 = MOTOR_Z - SCS["spline_off"] - SCS["ear_len"] / 2
EAR_Z1 = MOTOR_Z - SCS["spline_off"] + SCS["ear_len"] / 2
HOLE_Z = (MOTOR_Z - SCS["spline_off"] - SCS["hole_pitch"] / 2, MOTOR_Z - SCS["spline_off"] + SCS["hole_pitch"] / 2)
Z_OUT_HUB_TOP = CONE_H + 2.7
SPUR_TIP_R    = SPUR_MODULE * SPUR_TEETH_IN / 2 + SPUR_MODULE  # ka = 1
# 24T tip r=10.4 sits well under the rev4/rev6 bridge (z=12.03, limited by output hub); keep that height
Z_BRIDGE0 = max(Z_OUT_HUB_TOP + WALL_CLR, SPUR_TIP_R + 0.8)
Z_BRIDGE1 = Z_BRIDGE0 + BRIDGE_T
Z_CAP1 = Z_BRIDGE1 + CAP_T
Z_BOSS1 = Z_CAP1 + 1.0
Z_HEAD0 = Z_BOSS1 + WALL_CLR
Z_HEAD1 = Z_HEAD0 + HEAD_PLATE[2]
Z_BASE_TOP = EAR_Z0 - 0.5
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


_bush_cache = None

def bushing_raw():
    """Purchased POM flange bushing (flange at local z=0..1, body at z=1..4, axis +Z)."""
    global _bush_cache
    if _bush_cache is None:
        _bush_cache = cq.importers.importStep(str(BUSH_STEP)).solids().val()
    return _bush_cache


def place_bushing(flange_xyz, body_axis):
    """Put the exposed flange face at flange_xyz; the 3 mm body extends along body_axis."""
    ax = cq.Vector(*body_axis)
    ax = ax / ax.Length
    s = bushing_raw()
    z = cq.Vector(0, 0, 1)
    cr = z.cross(ax)
    if cr.Length < 1e-9:
        if ax.z < 0:
            s = s.rotate((0, 0, 0), (1, 0, 0), 180)
    else:
        ang = math.degrees(math.acos(max(-1.0, min(1.0, z.dot(ax)))))
        s = s.rotate((0, 0, 0), cr, ang)
    return s.translate(cq.Vector(*flange_xyz))


def input_bushings(side):
    """Two bushings in one input gear: small-end (bevel web) + spur-end, flanges flush."""
    web_x = side * (CONE_H - WEB_Z)
    spur_x = side * X_SPUR1
    # body goes into the gear (toward the hub)
    b_web = place_bushing((web_x, 0, 0), (side, 0, 0))
    b_spur = place_bushing((spur_x, 0, 0), (-side, 0, 0))
    return b_web, b_spur


def arm_bushing(side):
    """Flange inboard of the arm (between spur and arm, as a thrust washer);
    the 3 mm body fills the arm and is flush with the outer face."""
    face = side * (X_ARM0 - BUSH["flange_t"])
    return place_bushing((face, 0, 0), (side, 0, 0))


def output_bushing():
    """Flange flush with the cap-boss underside (thrust face vs output-gear hub)."""
    z0 = Z_OUT_HUB_TOP + BUSH_FACE_CLR
    return place_bushing((0, 0, z0), (0, 0, 1))


# ------------------------------------------------------------------ parts (local frames = print orientation)
def input_gear_local(phase=0.0):
    """Bevel (teeth up, back at z=0) + hub + 26T spur, one printed part.
    Ø4.05 through-bore; Ø6.2×1 counterbores at the bevel web and the spur face
    so both bushing flanges sit flush."""
    _, b = bevel(phase)
    hub_len = X_SPUR0 - CONE_H
    hub = cyl(HUB_D, -hub_len, 0.3)
    spur = SpurGear(SPUR_MODULE, SPUR_TEETH_IN, SPUR_W, backlash=SPUR_BACKLASH, clearance=0.1).build().translate(cq.Vector(0, 0, -hub_len - SPUR_W))
    p = U(b, hub, spur)
    p = p.cut(cyl(BUSH_BORE, -50, 50))
    z_spur = -hub_len - SPUR_W
    p = p.cut(cyl(BUSH_CB_D, z_spur - 0.05, z_spur + BUSH_CB_H))   # spur-end flange, flush
    p = p.cut(cyl(BUSH_CB_D, WEB_Z - BUSH_CB_H, WEB_Z + 0.05))     # small-end flange, flush with web
    return p


def output_gear_local(phase=0.0):
    """Output bevel; D-profile press-fit so the Ø3 shaft is fixed to the gear."""
    _, b = bevel(phase)
    hub = cyl(HUB_D + 1.0, -(Z_OUT_HUB_TOP - CONE_H), 0.3)
    p = U(b, hub)
    return p.cut(dbore(OUT_SHAFT_D, 2.5, -50, 50))


def spline_hole(z0, z1, teeth=20, od=3.95, depth=0.25):
    """20T female serration approximated as a star polygon (press fit; tune by test print)."""
    pts = []
    for i in range(teeth * 2):
        r = od / 2 + 0.05 if i % 2 == 0 else od / 2 - depth
        a = math.pi * i / teeth
        pts.append((r * math.cos(a), r * math.sin(a)))
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()


def motor_pinion_local(phase=0.0):
    """26T spur that pushes onto the SCS0009 20T spline, retained by the M2 horn screw."""
    sp = SpurGear(SPUR_MODULE, SPUR_TEETH_PN, SPUR_W, backlash=SPUR_BACKLASH, clearance=0.1).build().rotate((0, 0, 0), (0, 0, 1), phase)
    sp = sp.cut(spline_hole(-1, SPUR_W - 0.6, SCS["spline_teeth"], SCS["spline_od"]))
    sp = sp.cut(cyl(2.3, -1, SPUR_W + 1))                       # M2 screw clearance
    return sp


def carrier():
    """Inverted-U yoke pivoting on the fixed axle OUTBOARD of both input gears.
    Bridge has a window so the output gear can be dropped in along its axis."""
    parts = []
    for sgn in (1, -1):
        x0, x1 = sorted((sgn * X_ARM0, sgn * X_ARM1))
        ring = cyl(ARM_W, 0, x1 - x0, axis="X").translate(cq.Vector(x0, 0, 0))
        plate = box(x0, x1, -ARM_W / 2, ARM_W / 2, 0, Z_BRIDGE0 + 0.1)
        parts += [ring, plate, box(x0, x1, -BRIDGE_HW, BRIDGE_HW, Z_BRIDGE0, Z_BRIDGE1)]
    bridge = box(-X_ARM1, X_ARM1, -BRIDGE_HW, BRIDGE_HW, Z_BRIDGE0, Z_BRIDGE1)
    c = U(*parts, bridge)
    c = c.cut(cyl(BUSH_BORE, -X_ARM1 - 1, X_ARM1 + 1, axis="X"))              # Ø4.05 for arm bushings
    c = c.cut(cyl(BEVEL_OD + 0.8, Z_BRIDGE0 - 1, Z_BRIDGE1 + 1))               # output-gear window
    for sx in (-1, 1):
        c = c.cut(cyl(PILOT_D, Z_BRIDGE0 - 1, Z_BRIDGE1 + 1, center=(sx * CAP_SCREW_X, 0, 0)))
    return c


def bridge_cap():
    """Screwed cap over the bridge window: Ø4.05 seat + Ø6.2×1 counterbore on the
    gear side so the bushing flange is flush and acts as the output thrust face."""
    boss_z0 = Z_OUT_HUB_TOP + BUSH_FACE_CLR
    p = box(-CAP_SCREW_X - 3, CAP_SCREW_X + 3, -BRIDGE_HW, BRIDGE_HW, Z_BRIDGE1, Z_CAP1)
    p = U(p, cyl(7.0, boss_z0, Z_BOSS1))
    p = p.cut(cyl(BUSH_BORE, boss_z0 - 1, Z_BOSS1 + 1))
    p = p.cut(cyl(BUSH_CB_D, boss_z0 - 0.05, boss_z0 + BUSH_CB_H))
    for sx in (-1, 1):
        p = p.cut(cyl(2.2, Z_BRIDGE1 - 1, Z_CAP1 + 1, center=(sx * CAP_SCREW_X, 0, 0)))
    return p


def tower_block(sgn):
    """Axle tower block for side sgn, split at z=0 into (lower, cap)."""
    x0, x1 = sorted((sgn * X_TOWER0, sgn * X_TOWER1))
    full = U(box(x0, x1, -6, 6, TOWER_Z0, 0), cyl(12, 0, x1 - x0, axis="X").translate(cq.Vector(x0, 0, 0)))
    full = full.cut(cyl(AXLE_D, -40, 40, axis="X"))     # line-to-line seat, clamped by the cap
    lower = full.intersect(box(-40, 40, -40, 40, -40, 0))
    cap = full.intersect(box(-40, 40, -40, 40, 0, 40))
    for yy in (-4.2, 4.2):
        cap = cap.cut(cyl(2.2, -1, 10, center=(0, yy, 0)).translate(cq.Vector((x0 + x1) / 2, 0, 0)))
        lower = lower.cut(cyl(PILOT_D, -6, 1, center=((x0 + x1) / 2, yy, 0)))
    return lower, cap


def head_plate():
    w, d, t = HEAD_PLATE
    p = box(-w / 2, w / 2, -d / 2, d / 2, Z_HEAD0, Z_HEAD1)
    p = p.cut(dbore(OUT_SHAFT_D, 2.5, Z_HEAD0 - 1, Z_HEAD1 + 1))   # press fit on D-flat pin
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(cyl(2.2, Z_HEAD0 - 1, Z_HEAD1 + 1, center=(sx * HEAD_HOLE_PITCH / 2, sy * HEAD_HOLE_PITCH / 2, 0)))
    return p


def _servo_local():
    if not SCS_STEP.exists():
        try:
            SCS_STEP.parent.mkdir(exist_ok=True)
            urllib.request.urlretrieve(SCS["step_url"], SCS_STEP)
        except Exception:
            pass
    if SCS_STEP.exists():
        sol = cq.importers.importStep(str(SCS_STEP)).solids().vals()
        return cq.Compound.makeCompound(sol)
    # fallback: simple envelope from the datasheet drawing
    w, L = SCS["width"], SCS["body_len"]
    body = box(-w / 2, w / 2, SCS["bottom_y"], SCS["case_top_y"], -L / 2, L / 2)
    ears = box(-SCS["ear_w"] / 2, SCS["ear_w"] / 2, SCS["ear_y0"], SCS["ear_y0"] + SCS["ear_t"], -SCS["ear_len"] / 2, SCS["ear_len"] / 2)
    spl = cyl(SCS["spline_od"], SCS["case_top_y"], SCS["spline_tip_y"]).rotate((0, 0, 0), (1, 0, 0), -90)
    return U(body, ears, spl.translate(cq.Vector(0, 0, -SCS["spline_off"])))


def motor_body(side):
    """SCS0009 servo (vendor STEP).  local: x=width, y=spline axis, z=length.
    asm mapping: local x -> +Y, local y -> +X, local z -> -Z (body hangs below its spline)."""
    from OCP.gp import gp_Trsf
    t = gp_Trsf()
    t.SetValues(0, 1, 0, SERVO_TX,
                1, 0, 0, MOTOR_Y,
                0, 0, -1, MOTOR_Z - SCS["spline_off"])
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    s = cq.Shape.cast(BRepBuilderAPI_Transform(_servo_local().wrapped, t, True).Shape())
    if side < 0:
        s = s.rotate((0, 0, 0), (0, 0, 1), 180)
    return s


def base():
    """Frame: plate + two axle towers + ear-mount frames for both SCS0009 servos."""
    w_y = max(2 * (MOTOR_Y + SCS["width"] / 2 + 0.3 + 2.0) + 0.2,
              2 * (SPUR_TIP_R + 1.5))
    plate = box(-X_TOWER1, X_TOWER1, -w_y / 2, w_y / 2, Z_BASE_BOT, Z_BASE_TOP)
    parts = [plate]
    for sgn in (1, -1):
        x0, x1 = sorted((sgn * X_TOWER0, sgn * X_TOWER1))
        ly0, ly1 = sorted((sgn * TOWER_LEG_Y[0], sgn * TOWER_LEG_Y[1]))
        parts.append(box(x0, x1, ly0, ly1, Z_BASE_TOP - 0.1, TOWER_Z0 + 3.0))   # offset foot
        parts.append(tower_block(sgn)[0])
    y_in = MOTOR_Y - SCS["width"] / 2 + 0.2                 # inner edge (0.7)
    y_out = MOTOR_Y + SCS["width"] / 2 + 0.3                # outer wall inner face
    px1 = EAR_X0 - 0.1                                      # pad face under the ears
    px0 = px1 - FRAME_T
    for_one = [
        # upper ear pad trimmed to the ear outline (keeps the carrier bridge free up to ~+-85 deg pitch)
        box(px0, px1, y_in, MOTOR_Y + SCS["ear_w"] / 2, BODY_Z1 + 0.3, EAR_Z1),
        box(px0, px1, MOTOR_Y + SCS["ear_w"] / 2 - 0.6, y_out + 2.0, BODY_Z1 + 0.3, BODY_Z1 + 1.8),  # web to wall
        box(px0, px1, y_in, y_out + 2.0, Z_BASE_TOP - 0.1, BODY_Z0 - 0.3), # lower ear pad
        box(px0, px1, y_out, y_out + 2.0, Z_BASE_TOP - 0.1, BODY_Z1 + 1.8), # outer wall
        box(-X_SPUR0 + 1.5, px0 + 0.1, y_in, y_out + 2.0, Z_BASE_TOP - 0.1, BODY_Z0 - 0.3),  # floor rib under body
        box(-X_SPUR0 + 1.5, px0 + 0.1, y_out, y_out + 2.0, Z_BASE_TOP - 0.1, BODY_Z0 + 8.0),  # side rail
    ]
    one = U(*for_one)
    for zc in HOLE_Z:                                        # M2 pilot holes through the pads
        one = one.cut(cyl(PILOT_D, px0 - 1, px1 + 1, axis="X").translate(cq.Vector(0, MOTOR_Y, zc)))
    parts += [one, one.rotate((0, 0, 0), (0, 0, 1), 180)]
    b = U(*parts)
    # cable slot under each servo body end (cable exit assumed at the case bottom/side)
    for sgn in (1, -1):
        b = b.cut(box(-8, 0, -3, 3, Z_BASE_BOT - 1, Z_BASE_TOP + 0.5).translate(cq.Vector(sgn * -4, sgn * MOTOR_Y, 0)))
    for sx in (-1, 1):
        for sy in (-1, 1):
            b = b.cut(cyl(2.2, Z_BASE_BOT - 1, Z_BASE_TOP + 1, center=(sx * (X_TOWER1 - 3.5), sy * (w_y / 2 - 3.0), 0)))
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


def _path_hits(moving, static, vec, steps):
    """Translate `moving` shapes from offset vec*1 to vec*0 and return max overlap per pair."""
    worst = {}
    for i in range(steps, -1, -1):
        f = i / steps
        d = cq.Vector(vec[0] * f, vec[1] * f, vec[2] * f)
        for mk, ms in moving.items():
            mm = ms.translate(d)
            for sk, ss in static.items():
                v = inter_vol(mm, ss)
                if v > 1e-3:
                    worst[f"{mk}|{sk}"] = max(worst.get(f"{mk}|{sk}", 0), round(v, 3))
    return worst


def assembly_paths(P):
    """Check the documented assembly order step by step (straight-line insertions)."""
    g = lambda *k: {n: P[n][0] for n in k}
    res = {}
    # A0: bushings pushed into their printed seats along each insertion axis
    res["A0_bush_inR_bevel"] = _path_hits(g("bush_inR_bevel"), g("input_gear_R"), (-8, 0, 0), 8)
    res["A0_bush_inR_spur"]  = _path_hits(g("bush_inR_spur"),  g("input_gear_R"), (8, 0, 0), 8)
    res["A0_bush_arm_R"]     = _path_hits(g("bush_arm_R"),     g("carrier"), (-8, 0, 0), 8)
    res["A0_bush_out"]       = _path_hits(g("bush_out"),       g("bridge_cap"), (0, 0, -8), 8)
    # A1: input gears (with their bushings already in) enter the carrier from below
    res["A1_inputs_into_carrier_from_below"] = _path_hits(
        g("input_gear_R", "input_gear_L", "bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel", "bush_inL_spur"),
        g("carrier", "bush_arm_R", "bush_arm_L"), (0, 0, -30), 15)
    # A2: axle slides in along X through arm bushings and gear bushings (line-to-line ID; checked vs printed parts)
    res["A2_axle_through_printed_parts"] = _path_hits(g("axle_3mm"), g("carrier", "input_gear_R", "input_gear_L"), (45, 0, 0), 15)
    # A3: output gear drops through the bridge window along -Z into mesh
    res["A3_output_gear_down_through_window"] = _path_hits(g("output_gear"), g("carrier", "input_gear_R", "input_gear_L", "axle_3mm", "bush_arm_R", "bush_arm_L"), (0, 0, 20), 20)
    # A4: bridge cap (bushing already in) down onto the bridge
    res["A4_bridge_cap_down"] = _path_hits(g("bridge_cap", "bush_out"), g("carrier", "output_gear", "input_gear_R", "input_gear_L", "bush_arm_R", "bush_arm_L"), (0, 0, 15), 10)
    # A5: output shaft down through the cap bushing into the gear (printed parts only; shaft/bushing is line-to-line)
    res["A5_output_shaft_down"] = _path_hits(g("output_shaft_3mm"), g("carrier", "bridge_cap", "input_gear_R", "input_gear_L", "axle_3mm"), (0, 0, 25), 10)
    # B1: servos (bare) slide in along X past the offset tower feet into their ear frames
    res["B1_servo_R_slide_in_-X"] = _path_hits(g("servo_SCS0009_R"), g("base", "servo_SCS0009_L"), (40, 0, 0), 20)
    res["B1_servo_L_slide_in_+X"] = _path_hits(g("servo_SCS0009_L"), g("base", "servo_SCS0009_R"), (-40, 0, 0), 20)
    # B2: servo gears pushed axially onto the splines from outside
    res["B2_servo_gear_R_onto_spline"] = _path_hits(g("servo_gear_R"), g("base", "servo_SCS0009_L"), (25, 0, 0), 12)
    res["B2_servo_gear_L_onto_spline"] = _path_hits(g("servo_gear_L"), g("base", "servo_SCS0009_R"), (-25, 0, 0), 12)
    # C1: whole neck module lowered into the open tower seats (spur<->servo-gear mesh excluded, reported apart)
    module = g("carrier", "bridge_cap", "input_gear_R", "input_gear_L", "axle_3mm", "output_gear",
               "output_shaft_3mm", "head_plate", "bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel",
               "bush_inL_spur", "bush_arm_R", "bush_arm_L", "bush_out")
    stat = g("base", "servo_SCS0009_R", "servo_SCS0009_L")
    res["C1_module_drop_in"] = _path_hits(module, stat, (0, 0, 40), 20)
    res["C1_module_drop_in_vs_servo_gears(mesh engage)"] = _path_hits(
        {k: module[k] for k in ("carrier", "bridge_cap", "axle_3mm", "output_gear", "head_plate", "bush_out", "bush_arm_R", "bush_arm_L")},
        g("servo_gear_R", "servo_gear_L"), (0, 0, 40), 20)
    res["C2_axle_caps_down"] = _path_hits(g("axle_cap_R", "axle_cap_L"), g("base", "carrier", "input_gear_R", "input_gear_L", "bush_arm_R", "bush_arm_L"), (0, 0, 15), 8)
    return res


def build(check=True, export=True):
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
    ph_pr, v_pr, pin_r = best_phase(in_r, lambda p: place_pinion(motor_pinion_local(p), +1), tau_p, n=32)
    ph_pl, v_pl, pin_l = best_phase(in_l, lambda p: place_pinion(motor_pinion_local(p), -1), tau_p, n=32)
    report["phase_deg"] = dict(input_R=ph_r, input_L=ph_l, pinion_R=ph_pr, pinion_L=ph_pl)
    report["mesh_overlap_mm3"] = dict(out_vs_inR=v_r, out_vs_inL=v_l, inR_vs_pinR=v_pr, inL_vs_pinL=v_pl)

    parts = {
        "base":          (base(), (0.55, 0.58, 0.62)),
        "axle_3mm":      (cyl(AXLE_D, -X_TOWER1, X_TOWER1, axis="X"), (0.80, 0.80, 0.82)),
        "input_gear_R":  (in_r, (0.93, 0.62, 0.15)),
        "input_gear_L":  (in_l, (0.20, 0.55, 0.90)),
        "output_gear":   (out_g, (0.30, 0.75, 0.35)),
        "carrier":       (carrier(), (0.85, 0.85, 0.80)),
        "bridge_cap":    (bridge_cap(), (0.70, 0.70, 0.62)),
        "axle_cap_R":    (tower_block(+1)[1], (0.50, 0.53, 0.58)),
        "axle_cap_L":    (tower_block(-1)[1], (0.50, 0.53, 0.58)),
        "output_shaft_3mm": (cyl(OUT_SHAFT_D, CONE_H - 3.0, Z_HEAD1), (0.80, 0.80, 0.82)),
        "head_plate":    (head_plate(), (0.85, 0.30, 0.30)),
        "servo_SCS0009_R":   (motor_body(+1), (0.25, 0.25, 0.28)),
        "servo_SCS0009_L":   (motor_body(-1), (0.25, 0.25, 0.28)),
        "servo_gear_R":      (pin_r, (0.93, 0.80, 0.30)),
        "servo_gear_L":      (pin_l, (0.40, 0.75, 0.95)),
        "bush_inR_bevel":    (input_bushings(+1)[0], BUSH_COL),
        "bush_inR_spur":     (input_bushings(+1)[1], BUSH_COL),
        "bush_inL_bevel":    (input_bushings(-1)[0], BUSH_COL),
        "bush_inL_spur":     (input_bushings(-1)[1], BUSH_COL),
        "bush_arm_R":        (arm_bushing(+1), BUSH_COL),
        "bush_arm_L":        (arm_bushing(-1), BUSH_COL),
        "bush_out":          (output_bushing(), BUSH_COL),
    }
    report["valid"] = {k: bool(v[0].isValid()) for k, v in parts.items()}
    report["volume_mm3"] = {k: round(v[0].Volume(), 1) for k, v in parts.items()}
    bb = cq.Compound.makeCompound([v[0] for v in parts.values()]).BoundingBox()
    report["assembly_bbox_mm"] = [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)]

    if check:
        # all non-meshing pairs should have ~0 overlap (journal/press fits excluded)
        bush_axle = {("axle_3mm", k) for k in
                     ("bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel", "bush_inL_spur", "bush_arm_R", "bush_arm_L")}
        bush_host = {("input_gear_R", "bush_inR_bevel"), ("input_gear_R", "bush_inR_spur"),
                     ("input_gear_L", "bush_inL_bevel"), ("input_gear_L", "bush_inL_spur"),
                     ("carrier", "bush_arm_R"), ("carrier", "bush_arm_L"),
                     ("bridge_cap", "bush_out"), ("output_shaft_3mm", "bush_out")}
        expected = {("input_gear_R", "output_gear"), ("input_gear_L", "output_gear"),
                    ("input_gear_R", "servo_gear_R"), ("input_gear_L", "servo_gear_L"),
                    ("axle_3mm", "base"), ("axle_3mm", "axle_cap_R"), ("axle_3mm", "axle_cap_L"),
                    ("output_shaft_3mm", "output_gear"),
                    ("output_shaft_3mm", "head_plate"), ("servo_SCS0009_R", "servo_gear_R"),
                    ("servo_SCS0009_L", "servo_gear_L")} | bush_axle | bush_host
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
        # sweep: pitch the carrier group (+ yaw of the output group) and look for collisions
        sweep = {}
        moving = ["carrier", "bridge_cap", "output_gear", "output_shaft_3mm", "head_plate",
                  "bush_arm_R", "bush_arm_L", "bush_out"]
        yaw_grp = {"output_gear", "output_shaft_3mm", "head_plate"}
        static = ["base", "axle_cap_R", "axle_cap_L", "servo_SCS0009_R", "servo_SCS0009_L",
                  "servo_gear_R", "servo_gear_L", "input_gear_R", "input_gear_L",
                  "bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel", "bush_inL_spur"]
        for ang in (-90, -85, -60, -55, -50, -45, -35, -30, 30, 35, 45, 50, 55, 60, 85, 90):
            for yaw in (0, 45, 90):
                hits = {}
                for m in moving:
                    sm = parts[m][0]
                    if m in yaw_grp:
                        sm = sm.rotate((0, 0, 0), (0, 0, 1), yaw)
                    sm = sm.rotate((0, 0, 0), (1, 0, 0), ang)
                    for st in static:
                        if m == "output_gear" and st.startswith("input_gear"):
                            continue
                        if m == "output_shaft_3mm" and st.startswith("bush_"):
                            continue
                        if m.startswith("bush_arm") and st.startswith("bush_in"):
                            continue
                        v = inter_vol(sm, parts[st][0])
                        if v > 1e-3:
                            hits[f"{m}|{st}"] = round(v, 3)
                sweep[f"pitch{ang}_yaw{yaw}"] = hits
        report["assembly_path_overlaps_mm3"] = assembly_paths(parts)
        report["pitch_sweep_overlaps_mm3"] = sweep

    # ---------- export
    asm = cq.Assembly(name="neck_differential")
    for k, (s, col) in parts.items():
        asm.add(s, name=k, color=cq.Color(*col))
    if export:
        asm.save(str(OUT / "neck_diff_assembly.step"))
        stl = OUT / "stl"
        stl.mkdir(exist_ok=True)
        printable = {
            "input_gear_x2": input_gear_local(0.0),
            "output_gear": out_l.rotate((0, 0, 0), (1, 0, 0), 180),   # hub down, teeth up
            "carrier": parts["carrier"][0].rotate((0, 0, 0), (1, 0, 0), 180),  # bridge on the bed
            "bridge_cap": parts["bridge_cap"][0].rotate((0, 0, 0), (1, 0, 0), 180),
            "axle_cap_x2": parts["axle_cap_R"][0],
            "head_plate": parts["head_plate"][0],
            "base": parts["base"][0],
            "servo_gear_x2": motor_pinion_local(0.0),
        }
        for k, s in printable.items():
            cq.exporters.export(cq.Workplane().add(s), str(stl / f"{k}.stl"), tolerance=0.02, angularTolerance=0.1)
    report["bevel_small_end_flange"] = dict(
        web_z_mm=round(WEB_Z, 3),
        small_end_root_d_mm=round(WEB_D, 2),
        counterbore_d_mm=BUSH_CB_D,
        radial_clearance_mm=round((WEB_D - BUSH_CB_D) / 2, 3),
        fits_flush=bool(WEB_D > BUSH_CB_D + 0.4),
        note="Ø6.2×1 counterbore sits in the small-end root/web face (d=9.77); "
             "teeth continue 1.08 mm past the web toward the apex, so the flange is recessed and clear of the mesh.",
    )
    ratio = SPUR_TEETH_IN / SPUR_TEETH_PN
    report["kinematics"] = dict(
        reduction=f"{SPUR_TEETH_IN}:{SPUR_TEETH_PN} = {ratio:.4f}",
        teeth=(SPUR_TEETH_IN, SPUR_TEETH_PN),
        module=SPUR_MODULE,
        profile_shift=0,
        centre_distance_mm=SPUR_CD,
        input_pitch_d_mm=SPUR_MODULE * SPUR_TEETH_IN,
        input_tip_d_mm=SPUR_MODULE * SPUR_TEETH_IN + 2 * SPUR_MODULE,
        servo_pitch_d_mm=SPUR_MODULE * SPUR_TEETH_PN,
        servo_tip_d_mm=SPUR_MODULE * SPUR_TEETH_PN + 2 * SPUR_MODULE,
        mesh="external, direction reverses",
        input_from_servo="theta = -psi * 20/24  (psi, theta both about assembly +X on that side)",
        servo_L_mount="rotated 180 deg about Z; native servo-CCW is opposite to +X",
        pitch="(theta_R + theta_L)/2",
        yaw="(theta_R - theta_L)/2",
        required_pitch_yaw_deg=(30, 45),
        input_required_deg=75,
        servo_required_deg=round(75 * ratio, 2),
        servo_margin_deg=round(150 - 75 * ratio, 1),
        input_margin_deg=round((150 * SPUR_TEETH_PN / SPUR_TEETH_IN) - 75, 1),
        envelope="|pitch| + |yaw| <= 75 deg at the input (servo uses ±90 of ±150)",
        stall_torque_input_kgfcm=round(2.3 * ratio, 2),
        speed_input_s_per_60deg=round(0.1 * ratio, 3),
        head_resolution_deg=round(0.293 * SPUR_TEETH_PN / SPUR_TEETH_IN, 3),
    )
    report["dims"] = dict(CONE_H=round(CONE_H, 3), bevel_OD=round(MODULE * TEETH + 2 * MODULE * math.cos(math.radians(45)), 2),
                          spur_center_distance=SPUR_CD, servo_spline_axis_yz=(round(MOTOR_Y, 2), round(MOTOR_Z, 2)), servo_ear_x=round(EAR_X0, 2), servo_body_z=(round(BODY_Z0, 2), round(BODY_Z1, 2)), ear_z=(round(EAR_Z0, 2), round(EAR_Z1, 2)),
                          X_arm=(round(X_ARM0, 2), round(X_ARM1, 2)), X_spur=(round(X_SPUR0, 2), round(X_SPUR1, 2)),
                          X_tower=(round(X_TOWER0, 2), round(X_TOWER1, 2)), Z_bridge=(round(Z_BRIDGE0, 2), round(Z_BRIDGE1, 2)),
                          Z_head=(round(Z_HEAD0, 2), round(Z_HEAD1, 2)), Z_base=(round(Z_BASE_BOT, 2), round(Z_BASE_TOP, 2)),
                          arm_t=ARM_T, bush_bore=BUSH_BORE, bush_face_clr=BUSH_FACE_CLR)
    report_path = OUT / "check_report.json"
    if export:
        if check or not report_path.exists():
            report_path.write_text(json.dumps(report, indent=2))
    elif check:
        report_path.write_text(json.dumps(report, indent=2))
    return parts, report


if __name__ == "__main__" and DRIVE == "rev6":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev6.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev5":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev5.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev4":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev4.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev3":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev3.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE in ("rev2", "scs0009"):
    os.environ["NECK_DRIVE"] = "scs0009"
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev2_scs0009.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "n20":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev1_n20.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__":
    _, rep = build(check="--nocheck" not in sys.argv)
    print(json.dumps(rep, indent=2))
