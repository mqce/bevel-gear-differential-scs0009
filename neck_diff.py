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

rev15 (default): rev14 print-gear changes, plus an integral Ø14 output shaft.
The output bevel and shaft are one printed part. The journal runs in the bridge cap
without a bushing, a 0.5 mm thrust washer sits under the cap, and the shaft tip is a
square inscribed in the Ø14 cylinder, keyed into a 4 mm head plate.
rev14 is kept in neck_diff_rev14.py (NECK_DRIVE=rev14).
rev13 is kept in neck_diff_rev13.py (NECK_DRIVE=rev13); rev12 in neck_diff_rev12.py.

rev8: 1:1 spur stage — input spur 24T (integral with the bevel) / servo
gear 24T, m0.8, no profile shift, centre distance 19.2 mm.  The 24T servo gear
(4.4 mm thick) mounts onto the trimmed single-arm SCS0009 horn (measured hub Ø6 H4,
arm t=1.6, hub protrusion 2.0 servo side / 0.4 gear side; arm cut at 6.3 mm) and is
clamped with a single M2×6 pan-head center screw.  Servos move 3.5 mm axially inward
so the 24T servo gear outer face stays flush with X_SPUR1, and swing radially to
MOTOR_Y=14.3 mm (48.1° from vertical) so total height (58.3 mm) stays <= rev7 (58.4 mm).
Required motion is pitch ±30° and yaw ±45° (input ±75°, servo ±75°, 75° servo margin).
rev7 is kept in neck_diff_rev7.py (NECK_DRIVE=rev7).

rev7: input spur 24T / servo gear 20T direct on spline, m0.8, CD 17.6 mm, ratio 1.2.
rev6..rev1 are kept in neck_diff_rev*.py (NECK_DRIVE=rev6|rev5|rev4|rev3|rev2|n20).

Run:  python neck_diff.py            -> writes STEP, STL, check report into ./model_rev15/
"""
from __future__ import annotations
import json, math, os, runpy, sys, urllib.request
from pathlib import Path
import cadquery as cq
from cq_gears import BevelGear, SpurGear

# ------------------------------------------------------------------ parameters
MODULE        = 1.0     # bevel module [mm]
TEETH         = 20      # rev12: enlarged from 16T to 20T on all three bevels (1:1, 90 deg shaft angle)
FACE_W        = 4.0     # rev12: bevel face width (<= 1/3 cone distance = 4.71 mm for 20T m1)
PRESSURE_ANG  = 20.0
BACKLASH      = 0.10    # tooth thinning for FDM/resin play [mm]

SPUR_MODULE   = 0.8     # motor -> input stage
SPUR_TEETH_IN = 24      # spur integrated on each input bevel (24:24 = 1:1)
SPUR_TEETH_PN = 24      # 24T horn-mounted servo gear (input θ = -ψ, direction reverses)
SPUR_W        = 2.7     # input spur face width [mm]
SPUR_BACKLASH = 0.10    # spur tooth thinning [mm]

AXLE_D        = 3.0     # steel pin, cross axle (fixed in frame)
OUT_SHAFT_D   = 14.0    # printed output shaft, integral with the output bevel
OUT_SHAFT_CLR = 0.30    # diametral running clearance in the printed cap journal
OUT_HUB_D     = 17.0    # thrust land under the washer; inside the ~Ø18 gear back
WASHER_T      = 0.5
WASHER_ID     = 14.4
WASHER_OD     = 17.0
WASHER_CLR    = 0.10    # axial play so the washer is not crushed
SQUARE_CLR    = 0.20    # added to the square-hole side
CAP_BOSS_D    = 18.0
BORE_CLR      = 0.2     # diametral clearance for running fits
HUB_D         = 8.0     # solid hub joining bevel and spur (one printed part)
ARM_T         = 3.0     # carrier arm thickness (X); matches POM bushing body length
ARM_W         = 9.0     # carrier arm width (Y)
BRIDGE_T      = 3.0
WALL_CLR      = 0.5     # axial running gaps between neighbouring parts
TOWER_T       = 3.0
BASE_T        = 3.0     # rev9: allows flush M2 pan-head counterbore (Ø4.2×1.5) under bottom plate
HEAD_PLATE    = (26.0, 26.0, 4.0)   # rev15: thicker square socket for the output shaft
HEAD_HOLE_PITCH = 20.0  # 4x M2 on 20 mm square
DRIVE         = os.environ.get("NECK_DRIVE", "rev15")     # "rev15" | "rev14" | "rev13" | "rev12" | "rev11" | "rev10" | "rev9" | "rev8" | "rev7" | "rev6" | "rev5" | "rev4" | "rev3" | "rev2" | "n20"
BRIDGE_HW     = 12.6    # rev12: bridge half-width (Y) for 20T output-gear window (Ø22.21)
CAP_T         = 2.0     # bridge cap plate thickness
CAP_SCREW_X   = 14.5    # rev12: 2x M2 cap screws at x=+-14.5 (clear of Ø22.21 window)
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

# Single-arm horn + 24T horn-mounted servo gear (from servo_horn_gear.py --horn single_arm --teeth 24)
# Local frame: spline axis = +Z, spline tip at z = 0, +Z points outward from servo.
SA_CASE_TOP_Z       = -2.9   # boss face below spline tip (vendor STEP)
SA_SPLINE_ROOT_R    = 1.84
SA_SOCKET_PHASE     = 9.0
SA_HUB_D            = 6.0    # user caliper measurement
SA_HUB_H            = 4.0    # user caliper measurement
SA_ARM_T            = 1.6    # user caliper measurement
SA_HUB_LONG         = 2.0    # servo-side protrusion
SA_HUB_SHORT        = 0.4    # gear-side protrusion
SA_ARM_Z0           = SA_HUB_LONG
SA_ARM_W0           = 5.6
SA_ARM_W1           = 4.5
SA_ARM_END_C        = 14.55
SA_ARM_CUT_R        = 6.3    # straight cut line from hub centre (24T)
SA_HOLES            = (6.8, 9.7, 12.2, 14.6)
SA_HOLE_D           = 0.9
SA_CENTER_D         = 2.2
SA_CLR              = 0.15   # horn-to-pocket clearance per side
SA_POCKET_DEPTH_CLR = 0.0
SA_HUB_DEPTH_CLR    = 0.10
SA_SCREW_LEN        = 6.0    # M2x6 pan-head machine screw
SA_SCREW_D          = 2.0
SA_SCREW_CLEAR      = 2.3
SA_HEAD_D           = 3.8
SA_HEAD_H           = 1.4
SA_CB_D             = 4.4
SA_CB_EXTRA         = 0.10
SA_WEB              = 0.80

SA_BOT   = SA_CASE_TOP_Z
SA_TOP   = SA_BOT + SA_HUB_H                 # +1.1
SA_ARM0  = SA_BOT + SA_ARM_Z0                # -0.9
SA_ARM1  = SA_ARM0 + SA_ARM_T                # +0.7
SA_GZ0   = SA_ARM0                           # -0.9 (gear inner face)
SA_SEAT  = SA_TOP + SA_HUB_DEPTH_CLR + SA_WEB  # +2.0
SA_GZ1   = SA_SEAT + SA_HEAD_H + SA_CB_EXTRA   # +3.5 (gear outer face; thickness 4.4 mm)
SA_SEAT  = SA_GZ1   # rev14: no screw-head counterbore; M2x6 pan head sits on the outer face (protrudes 1.4 mm)
SA_HUB_DEPTH_CLR = 0.60   # rev14: set after SA_GZ1 so the outer face stays at 3.5; hub pocket cylinder above the arm slot doubled (0.5 -> 1.0 mm), pocket top z=1.7

# On-hand POM flange bushing (ID 3 / OD 4 / L 4 incl. flange Ø6 × 1)
# STEP: bushing/pom_flange_bushing_3x4x4_F6x1.step  (flange at z=0..1, body z=1..4, axis +Z)
BUSH_STEP     = Path(__file__).resolve().parent / "bushing" / "pom_flange_bushing_3x4x4_F6x1.step"
BUSH          = dict(id=3.0, od=4.0, length=4.0, flange_d=6.0, flange_t=1.0)
BUSH_BORE     = 4.05    # printed hole for the OD (slip / light press on FDM or resin)
BUSH_CB_D     = 6.2     # printed flange counterbore
BUSH_CB_H     = 1.0
# rev14: input gear (printed v3) — bore and both flange counterbores enlarged; other bushing seats unchanged
IN_BUSH_BORE  = 4.20
IN_BUSH_CB_D  = 6.45
IN_BUSH_CB_H  = 1.05
IN_FILL_BACK_R = 9.080713995509052   # bevel back-face outer radius (measured)
BUSH_FACE_CLR = 0.15    # running gap next to a flange thrust face
BUSH_COL      = (0.95, 0.88, 0.52)

# measured small-end root/web face of the m1.0 z16 bevel (planar disk inside the teeth)
WEB_Z         = 2.731688901721664   # local z of the web (back face is z=0, tooth tips ~3.813)
WEB_D         = 9.769910652862109   # diameter of that face = small-end root diameter

OUT = Path(os.environ["NECK_OUT"]).expanduser().resolve() if os.environ.get("NECK_OUT") else Path(__file__).resolve().parent / "model_rev15"

# ------------------------------------------------------------------ derived
def bevel(phase_deg=0.0):
    g = BevelGear(MODULE, TEETH, 45.0, FACE_W, pressure_angle=PRESSURE_ANG, backlash=BACKLASH)
    s = g.build()
    return g, s.rotate((0, 0, 0), (0, 0, 1), phase_deg)

G0 = BevelGear(MODULE, TEETH, 45.0, FACE_W, pressure_angle=PRESSURE_ANG, backlash=BACKLASH)
CONE_H = G0.cone_h                       # apex -> back face distance (10.842 for m1 z20)
_g0_s = G0.build()
BEVEL_H = _g0_s.BoundingBox().zmax       # measured axial height of the toothed ring (4.194 for 20T FW4.0)
for _f in _g0_s.Faces():
    if _f.geomType() == "PLANE" and _f.normalAt().z > 0.999 and _f.Center().z > 1.0 and _f.Area() > 10:
        WEB_Z = _f.Center().z
        _fb = _f.BoundingBox()
        WEB_D = max(_fb.xlen, _fb.ylen)
BEVEL_OD = MODULE * TEETH + 2 * MODULE * math.cos(math.radians(45))
X_SPUR1 = (28.51 - SPUR_W) / 2 + 0.35 + SPUR_W           # outer spur face unchanged from rev9-11: 15.955
# rev12: thin input spur to 4.6 mm (0.2 mm margin over 4.4 mm servo gear), outer face flush at X_SPUR1
SPUR_FACE = 4.6                                          # rev12 input spur face width (rev10-11: 7.13, rev9: 2.7)
X_SPUR0 = X_SPUR1 - SPUR_FACE                            # 11.355 (leaves 0.513 mm hub to bevel back 10.842)
X_ARM0 = X_SPUR1 + BUSH["flange_t"] + BUSH_FACE_CLR  # room for arm-bushing flange as thrust washer
X_ARM1 = X_ARM0 + ARM_T
X_TOWER0 = X_ARM1 + 0.5
X_TOWER1 = X_TOWER0 + TOWER_T
SPUR_CD = SPUR_MODULE * (SPUR_TEETH_IN + SPUR_TEETH_PN) / 2.0   # 19.2 mm (24T:24T m0.8)
# Swing servo radially to MOTOR_Y=14.3 mm (48.1° from vertical) on the CD=19.2 circle:
# keeps MOTOR_Z=-12.81 mm so total height (58.3 mm) stays <= rev7 (58.4 mm) and clears
# input gears, bevels, opposite servo, and carrier up to ±50° pitch.
MOTOR_Y = 8.5                                            # rev10: servo spline axis |y| (rev9: 7.5, rev8: 14.3)
MOTOR_Z = -math.sqrt(SPUR_CD**2 - MOTOR_Y**2)            # servo spline axis z (below axle)
# 24T horn-mounted gear outer face (z=+3.5 from spline tip) sits flush with X_SPUR1
SPLINE_TIP_X = X_SPUR1 - SA_GZ1                          # moved 3.5 mm inward vs rev7
# rev9: both servos moved axially OUTWARD so each 24T servo gear clears the opposite
# servo's rear case when the servos are brought in against the central rib.
SERVO_AXIAL_OUT = 2.5
SPLINE_TIP_X += SERVO_AXIAL_OUT
# rev10: each servo moved 2.0 mm axially INWARD (toward X=0) so its 24T gear overlaps the widened spur
SERVO_AXIAL_IN_REV10 = 2.0
SPLINE_TIP_X -= SERVO_AXIAL_IN_REV10
# rev11: both servos 0.5 mm further inward so each 24T servo gear outer face is flush with X_SPUR1
SERVO_AXIAL_IN_REV11 = 0.5
SPLINE_TIP_X -= SERVO_AXIAL_IN_REV11
RIB_GAP       = 0.2     # servo side face -> rib face clearance
RIB_T         = 2 * ((MOTOR_Y - SCS["width"] / 2) - RIB_GAP)   # rev10: rib fills servo gap minus RIB_GAP/side (4.5; rev9: 2.5)
RIB_X         = 11.0    # rev11 (rev10: 11.4): rib half-length (X) (rev9: 13.2); ends stay clear of the opposite servo gear (>=0.5)
RIB_TOP_CLR   = 0.5     # rib top below the servo body top end
SERVO_TX = SPLINE_TIP_X - SCS["spline_tip_y"]            # local Y -> asm X offset
EAR_X0 = SERVO_TX + SCS["ear_y0"]                        # ear underside (asm X)
BODY_Z0 = MOTOR_Z - SCS["spline_off"] - SCS["body_len"] / 2   # servo body bottom end
BODY_Z1 = MOTOR_Z - SCS["spline_off"] + SCS["body_len"] / 2   # servo body top end (near axle)
EAR_Z0 = MOTOR_Z - SCS["spline_off"] - SCS["ear_len"] / 2
EAR_Z1 = MOTOR_Z - SCS["spline_off"] + SCS["ear_len"] / 2
HOLE_Z = (MOTOR_Z - SCS["spline_off"] - SCS["hole_pitch"] / 2, MOTOR_Z - SCS["spline_off"] + SCS["hole_pitch"] / 2)
Z_OUT_HUB_TOP = CONE_H + 2.7
Z_WASHER0 = Z_OUT_HUB_TOP
Z_WASHER1 = Z_WASHER0 + WASHER_T
Z_CAP_THRUST = Z_WASHER1 + WASHER_CLR
SQUARE_SIDE = OUT_SHAFT_D / math.sqrt(2.0)
SPUR_TIP_R    = SPUR_MODULE * SPUR_TEETH_IN / 2 + SPUR_MODULE  # ka = 1 (10.4 mm)
Z_BRIDGE0 = max(Z_OUT_HUB_TOP + WALL_CLR, SPUR_TIP_R + 0.8)
Z_BRIDGE1 = Z_BRIDGE0 + BRIDGE_T
Z_CAP1 = Z_BRIDGE1 + CAP_T
Z_BOSS1 = Z_CAP1 + 1.0
Z_HEAD0 = Z_BOSS1 + WALL_CLR
Z_HEAD1 = Z_HEAD0 + HEAD_PLATE[2]
Z_SQUARE0 = Z_BOSS1 + 0.15   # square starts above the journal, below the plate
Z_BASE_TOP = EAR_Z0 - 0.5
Z_BASE_BOT = Z_BASE_TOP - BASE_T

# rev9 split-base parameters (4 parts: bottom_plate, servo_bracket, tower_R, tower_L + 2x locating pins)
BASE_W_Y       = max(2 * (MOTOR_Y + SCS["width"] / 2 + 0.3 + 2.0) + 0.2, 2 * (SPUR_TIP_R + 1.5))
TOWER_FOOT_X0  = X_TOWER0 - 3.0                          # 6.0 mm thick foot in X (inboard of X_TOWER0)
TOWER_FOOT_Y   = 8.5                                     # foot Y half-width [-8.5, +8.5]
TOWER_FOOT_H   = 6.0                                     # foot height above bottom_plate
TOWER_GUSSET_H = 3.0                                     # 45-deg gusset above foot
TOWER_SCREW_X  = (TOWER_FOOT_X0 + X_TOWER1) / 2.0        # M2 screw X centre in foot
TOWER_SCREW_Y  = 5.5                                     # 2x M2 screws per tower at y=±5.5
TOWER_TAB_W    = 5.0                                     # locating tab Y width
TOWER_TAB_D    = 2.0                                     # locating tab depth into bottom_plate slot
TAB_CLR        = 0.15                                    # locating slot clearance per side
BRACKET_SCREWS = ((-5.0, 13.0), (-10.0, 13.0), (5.0, -13.0), (10.0, -13.0))  # rev11: (+y) screw moved from x=1.0 (broke out of bracket end face since rev10)   # 4x M2 from underside
PIN_POS        = ((-2.0, 5.0), (2.0, -5.0))              # 2x Ø3×6 locating pins (bracket <-> plate)
PIN_D          = 3.0
PIN_HOLE_D     = 3.1
PIN_H          = 6.0
BASE_CB_D      = 4.2                                     # M2 pan-head counterbore diameter
BASE_CB_H      = 1.5                                     # M2 pan-head counterbore depth (flush)


def cyl(d, z0, z1, axis="Z", center=(0, 0, 0)):
    s = cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(0, 0, z0))
    if axis == "X":
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)       # +Z -> +X
    elif axis == "Y":
        s = s.rotate((0, 0, 0), (1, 0, 0), -90)      # +Z -> +Y
    return s.translate(cq.Vector(*center))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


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
    """Two bushings in one input gear: small-end (bevel web) + spur-end.
    rev14: flanges seat at the bottom of the 1.05 mm counterbores (recessed 0.05 mm)."""
    recess = IN_BUSH_CB_H - BUSH["flange_t"]
    web_x = side * (CONE_H - WEB_Z + recess)
    spur_x = side * (X_SPUR1 - recess)
    b_web = place_bushing((web_x, 0, 0), (side, 0, 0))
    b_spur = place_bushing((spur_x, 0, 0), (-side, 0, 0))
    return b_web, b_spur


def arm_bushing(side):
    """Flange inboard of the arm (between spur and arm, as a thrust washer);
    the 3 mm body fills the arm and is flush with the outer face."""
    face = side * (X_ARM0 - BUSH["flange_t"])
    return place_bushing((face, 0, 0), (side, 0, 0))


def thrust_washer():
    """0.5 mm thrust washer between the output-gear hub and the cap journal face."""
    w = cyl(WASHER_OD, Z_WASHER0, Z_WASHER1)
    return w.cut(cyl(WASHER_ID, Z_WASHER0 - 0.1, Z_WASHER1 + 0.1))


# ------------------------------------------------------------------ single-arm horn & 24T servo gear
def _sa_width(x):
    return SA_ARM_W0 + (SA_ARM_W1 - SA_ARM_W0) * x / SA_ARM_END_C


def _sa_spline_socket(z0, z1):
    pts = []
    for i in range(SCS["spline_teeth"] * 2):
        r = SCS["spline_od"] / 2 + 0.05 if i % 2 == 0 else SA_SPLINE_ROOT_R
        a = math.pi * i / SCS["spline_teeth"]
        pts.append((r * math.cos(a), r * math.sin(a)))
    s = cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()
    return s.rotate((0, 0, 0), (0, 0, 1), SA_SOCKET_PHASE)


def _sa_profile(z0, z1, off=0.0):
    shape = cyl(SA_HUB_D + 2 * off, z0, z1)
    k = (SA_ARM_W1 - SA_ARM_W0) / (2 * SA_ARM_END_C)
    side = off * math.sqrt(1 + k * k)
    end = SA_ARM_CUT_R
    hw = _sa_width(end) / 2
    pts = [(0, -(_sa_width(0) / 2 + side)),
           (end, -(hw + side)),
           (end, +(hw + side)),
           (0, +(_sa_width(0) / 2 + side))]
    arm = cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()
    shape = shape.fuse(arm)
    if off > 0:
        rect = cq.Solid.makeBox(off, 2 * hw, z1 - z0, cq.Vector(end, -hw, z0))
        shape = shape.fuse(rect)
        for sy in (-1, 1):
            shape = shape.fuse(cyl(2 * off, z0, z1, center=(end, sy * hw, 0)))
    return shape.clean()


def servo_horn_local():
    """Trimmed single-arm SCS0009 horn (cut at 6.3 mm from hub centre)."""
    hub = cyl(SA_HUB_D, SA_BOT, SA_TOP)
    arm = _sa_profile(SA_ARM0, SA_ARM1)
    h = hub.fuse(arm).clean()
    h = h.cut(_sa_spline_socket(SA_BOT - 1, min(0.0, SA_TOP - 0.4)))
    h = h.cut(cyl(SA_CENTER_D, SA_BOT - 1, SA_TOP + 1))
    for x in SA_HOLES:
        if x - SA_HOLE_D / 2 < SA_ARM_CUT_R:
            h = h.cut(cyl(SA_HOLE_D, SA_ARM0 - 1, SA_ARM1 + 1, center=(x, 0, 0)))
    return h.clean()


def servo_gear_local(phase=0.0):
    """24T m0.8 horn-mounted servo gear (4.4 mm thick, pocket for trimmed single-arm horn)."""
    g = SpurGear(SPUR_MODULE, SPUR_TEETH_PN, SA_GZ1 - SA_GZ0,
                 pressure_angle=PRESSURE_ANG, backlash=SPUR_BACKLASH, clearance=0.1).build()
    g = g.translate(cq.Vector(0, 0, SA_GZ0))
    if phase:
        g = g.rotate((0, 0, 0), (0, 0, 1), phase)
    pocket = _sa_profile(SA_GZ0 - 1, SA_ARM1 + SA_POCKET_DEPTH_CLR, off=SA_CLR)
    g = g.cut(pocket)
    g = g.cut(cyl(SA_HUB_D + 2 * SA_CLR, SA_GZ0 - 1, SA_TOP + SA_HUB_DEPTH_CLR))
    g = g.cut(cyl(SA_SCREW_CLEAR, SA_GZ0 - 1, SA_GZ1 + 1))
    g = g.cut(cyl(SA_CB_D, SA_SEAT, SA_GZ1 + 1))
    return g.clean()


def servo_screw_local():
    """M2×6 pan-head machine screw clamping gear + horn to servo spline."""
    head = cyl(SA_HEAD_D, SA_SEAT, SA_SEAT + SA_HEAD_H)
    shank = cyl(SA_SCREW_D, SA_SEAT - SA_SCREW_LEN, SA_SEAT)
    return head.fuse(shank).clean()


# ------------------------------------------------------------------ parts (local frames = print orientation)
def input_fill_solid():
    """rev14 (print v1..v3): extrude the bevel back-face circle straight down to the spur
    top face with a 45-degree chamfer, filling the gap between bevel and spur for
    bevel-side-up printing."""
    hub_len = X_SPUR0 - CONE_H
    z0, z1 = -hub_len, 0.0
    prof = [(0, z0), (IN_FILL_BACK_R - hub_len, z0), (IN_FILL_BACK_R, z1), (0, z1)]
    return cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0), (0, 1)).val()


def input_gear_local(phase=0.0):
    """Bevel (teeth up, back at z=0) + filled gap + 24T spur, one printed part (rev14 = print v3).
    Ø4.20 through-bore; Ø6.45×1.05 counterbores at the bevel web and the spur face."""
    _, b = bevel(phase)
    hub_len = X_SPUR0 - CONE_H
    hub = cyl(HUB_D, -hub_len, 0.3) if hub_len > 1e-6 else None
    spur = SpurGear(SPUR_MODULE, SPUR_TEETH_IN, SPUR_FACE, backlash=SPUR_BACKLASH, clearance=0.1).build().translate(cq.Vector(0, 0, -hub_len - SPUR_FACE))
    p = U(b, spur) if hub is None else U(b, hub, spur)
    p = U(p, input_fill_solid())
    p = p.cut(cyl(IN_BUSH_BORE, -50, 50))
    z_spur = -hub_len - SPUR_FACE
    p = p.cut(cyl(IN_BUSH_CB_D, z_spur - 0.05, z_spur + IN_BUSH_CB_H))   # spur-end flange seat
    p = p.cut(cyl(IN_BUSH_CB_D, WEB_Z - IN_BUSH_CB_H, WEB_Z + 0.05))     # small-end flange seat
    return p.clean()


def output_gear_local(phase=0.0):
    """Output bevel integral with the Ø14 shaft. Local -Z becomes assembly +Z.
    The tip is a square inscribed in the Ø14 cylinder."""
    _, b = bevel(phase)
    hub = cyl(OUT_HUB_D, -(Z_OUT_HUB_TOP - CONE_H), 0.3)
    z_square = CONE_H - Z_SQUARE0
    z_tip = CONE_H - Z_HEAD1
    journal = cyl(OUT_SHAFT_D, z_square, 0.2)
    square = box(-SQUARE_SIDE / 2, SQUARE_SIDE / 2, -SQUARE_SIDE / 2, SQUARE_SIDE / 2, z_tip, z_square + 0.2)
    return U(b, hub, journal, square)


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
    """Screwed cap over the bridge window. Plain journal for the Ø14 output shaft;
    the underside of the boss is the thrust face above the 0.5 mm washer."""
    p = box(-CAP_SCREW_X - 3, CAP_SCREW_X + 3, -BRIDGE_HW, BRIDGE_HW, Z_BRIDGE1, Z_CAP1)
    p = U(p, cyl(CAP_BOSS_D, Z_CAP_THRUST, Z_BOSS1))
    p = p.cut(cyl(OUT_SHAFT_D + OUT_SHAFT_CLR, Z_CAP_THRUST - 1, Z_BOSS1 + 1))
    for sx in (-1, 1):
        p = p.cut(cyl(2.2, Z_BRIDGE1 - 1, Z_CAP1 + 1, center=(sx * CAP_SCREW_X, 0, 0)))
    return p


def tower_head():
    """One-piece axle head for the +X tower with a closed Ø3 through bore."""
    x0, x1 = X_TOWER0, X_TOWER1
    full = U(box(x0, x1, -6, 6, TOWER_Z0, 0), cyl(12, 0, x1 - x0, axis="X").translate(cq.Vector(x0, 0, 0)))
    return full.cut(cyl(AXLE_D, -40, 40, axis="X"))


def head_plate():
    w, d, t = HEAD_PLATE
    p = box(-w / 2, w / 2, -d / 2, d / 2, Z_HEAD0, Z_HEAD1)
    side = SQUARE_SIDE + SQUARE_CLR
    p = p.cut(box(-side / 2, side / 2, -side / 2, side / 2, Z_HEAD0 - 1, Z_HEAD1 + 1))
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


def bottom_plate():
    """Simple flat bottom plate: only assembly holes, counterbores, locating slots, and cable slots."""
    p = box(-X_TOWER1, X_TOWER1, -BASE_W_Y / 2, BASE_W_Y / 2, Z_BASE_BOT, Z_BASE_TOP)
    slot_x = SERVO_TX + 2.0
    # 1) Cable slots under each servo
    for sgn in (1, -1):
        p = p.cut(box(-4, 4, -3, 3, Z_BASE_BOT - 1, Z_BASE_TOP + 1).translate(cq.Vector(sgn * slot_x, sgn * MOTOR_Y, 0)))
    # 2) 4x corner M2 mounting holes (to robot chassis)
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(cyl(2.2, Z_BASE_BOT - 1, Z_BASE_TOP + 1,
                          center=(sx * (X_TOWER1 - 3.5), sy * (BASE_W_Y / 2 - 3.0), 0)))
    # 3) Tower locating notches (through-slots) + 4x M2 screw holes with flush underside counterbore
    for sgn in (1, -1):
        tx0, tx1 = sorted((sgn * (X_TOWER0 - TAB_CLR), sgn * (X_TOWER1 + TAB_CLR)))
        p = p.cut(box(tx0, tx1, -(TOWER_TAB_W / 2 + TAB_CLR), (TOWER_TAB_W / 2 + TAB_CLR),
                      Z_BASE_BOT - 1, Z_BASE_TOP + 1))
        for sy in (-1, 1):
            cx, cy = sgn * TOWER_SCREW_X, sy * TOWER_SCREW_Y
            p = p.cut(cyl(2.2, Z_BASE_BOT - 1, Z_BASE_TOP + 1, center=(cx, cy, 0)))
            p = p.cut(cyl(BASE_CB_D, Z_BASE_BOT - 0.1, Z_BASE_BOT + BASE_CB_H, center=(cx, cy, 0)))
    # 4) Servo bracket 4x M2 screw holes (flush counterbore) + 2x Ø3.1 locating pin holes
    for cx, cy in BRACKET_SCREWS:
        p = p.cut(cyl(2.2, Z_BASE_BOT - 1, Z_BASE_TOP + 1, center=(cx, cy, 0)))
        p = p.cut(cyl(BASE_CB_D, Z_BASE_BOT - 0.1, Z_BASE_BOT + BASE_CB_H, center=(cx, cy, 0)))
    for cx, cy in PIN_POS:
        p = p.cut(cyl(PIN_HOLE_D, Z_BASE_BOT - 1, Z_BASE_TOP + 1, center=(cx, cy, 0)))
    return p.clean()


def tower(sgn):
    """Vertical axle post for side sgn (+1 or -1); left and right are 100% identical (180 deg Z)."""
    x0, x1 = X_TOWER0, X_TOWER1
    post = box(x0, x1, -6.0, 6.0, Z_BASE_TOP, TOWER_Z0 + 0.5)
    foot = box(TOWER_FOOT_X0, x1, -TOWER_FOOT_Y, TOWER_FOOT_Y, Z_BASE_TOP, Z_BASE_TOP + TOWER_FOOT_H)
    gus_pts = [
        (TOWER_FOOT_X0, Z_BASE_TOP + TOWER_FOOT_H),
        (x0 + 0.1, Z_BASE_TOP + TOWER_FOOT_H),
        (x0 + 0.1, Z_BASE_TOP + TOWER_FOOT_H + TOWER_GUSSET_H),
    ]
    gus = cq.Workplane("XZ").polyline(gus_pts).close().extrude(12.0).translate(cq.Vector(0, 6.0, 0)).val()
    tab = box(x0, x1, -TOWER_TAB_W / 2, TOWER_TAB_W / 2, Z_BASE_TOP - TOWER_TAB_D, Z_BASE_TOP + 0.2)
    t = U(post, foot, gus, tab, tower_head())
    for sy in (-1, 1):
        t = t.cut(cyl(PILOT_D, Z_BASE_TOP - 0.5, Z_BASE_TOP + 6.5, center=(TOWER_SCREW_X, sy * TOWER_SCREW_Y, 0)))
    if sgn < 0:
        t = t.rotate((0, 0, 0), (0, 0, 1), 180)
    return t.clean()


def servo_bracket():
    """One-piece dual-servo bracket with integrated central structural rib (flat bottom, support-free)."""
    y_out = MOTOR_Y + SCS["width"] / 2 + 0.3
    y_wall = y_out + 2.0
    px1 = EAR_X0 - 0.1
    px0 = px1 - FRAME_T
    rail_x0 = max(-X_TOWER0 + 1.5, SERVO_TX + SCS["bottom_y"])
    slot_x = SERVO_TX + 2.0
    for_one = [
        # upper ear pad tied into central rib (y=0..ear_w/2)
        box(px0, px1, 0.0, MOTOR_Y + SCS["ear_w"] / 2, BODY_Z1 + 0.3, EAR_Z1),
        box(px0, px1, MOTOR_Y + SCS["ear_w"] / 2 - 0.6, y_wall, BODY_Z1 + 0.3, BODY_Z1 + 1.8),
        # lower ear pad tied into central rib
        box(px0, px1, 0.0, y_wall, Z_BASE_TOP, BODY_Z0 - 0.3),
        # outer wall
        box(px0, px1, y_out, y_wall, Z_BASE_TOP, BODY_Z1 + 1.8),
        # floor rib under body tied into central rib
        box(rail_x0, px0 + 0.1, 0.0, y_wall, Z_BASE_TOP, BODY_Z0 - 0.3),
        # side rail
        box(rail_x0, px0 + 0.1, y_out, y_wall, Z_BASE_TOP, BODY_Z0 + 8.0),
    ]
    one = U(*for_one)
    for zc in HOLE_Z:
        one = one.cut(cyl(PILOT_D, px0 - 1, px1 + 1, axis="X").translate(cq.Vector(0, MOTOR_Y, zc)))
    rib = box(-RIB_X, RIB_X, -RIB_T / 2, RIB_T / 2, Z_BASE_TOP, BODY_Z1 - RIB_TOP_CLR)
    rib_top = box(-px1, px1, -RIB_T / 2, RIB_T / 2, BODY_Z1 - RIB_TOP_CLR - 0.5, EAR_Z1)
    b = U(one, one.rotate((0, 0, 0), (0, 0, 1), 180), rib, rib_top)
    for sgn in (1, -1):
        b = b.cut(box(-4, 4, -3, 3, Z_BASE_BOT - 1, BODY_Z0 + 0.5).translate(cq.Vector(sgn * slot_x, sgn * MOTOR_Y, 0)))
    for cx, cy in BRACKET_SCREWS:
        b = b.cut(cyl(PILOT_D, Z_BASE_TOP - 0.5, Z_BASE_TOP + 4.4, center=(cx, cy, 0)))
    for cx, cy in PIN_POS:
        b = b.cut(cyl(PIN_HOLE_D, Z_BASE_TOP - 0.5, Z_BASE_TOP + 3.5, center=(cx, cy, 0)))
    return b.clean()


def locating_pin(idx):
    """Ø3×6 mm locating pin registering servo_bracket to bottom_plate (printable or Ø3 rod offcut)."""
    cx, cy = PIN_POS[idx]
    return cyl(PIN_D, Z_BASE_BOT + 0.2, Z_BASE_BOT + 0.2 + PIN_H, center=(cx, cy, 0))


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


def place_on_spline(local, side):
    """Place a part defined in spline-tip frame (+Z outward, z=0 at spline tip)."""
    s = local.rotate((0, 0, 0), (0, 1, 0), 90)                 # +Z -> +X
    s = s.translate(cq.Vector(SPLINE_TIP_X, MOTOR_Y, MOTOR_Z))
    if side < 0:
        s = s.rotate((0, 0, 0), (0, 0, 1), 180)
    return s


def _bbox_disjoint(a, b, tol=1e-4):
    ba, bb = a.BoundingBox(), b.BoundingBox()
    return (ba.xmax + tol < bb.xmin or bb.xmax + tol < ba.xmin or
            ba.ymax + tol < bb.ymin or bb.ymax + tol < ba.ymin or
            ba.zmax + tol < bb.zmin or bb.zmax + tol < ba.zmin)


def inter_vol(a, b):
    try:
        if _bbox_disjoint(a, b):
            return 0.0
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
    """Translate moving shapes from offset vec*1 to vec*0 and return max overlap per pair."""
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
    res["A0_washer_onto_hub"] = _path_hits(g("thrust_washer"), g("output_gear"), (0, 0, 8), 8)
    # A1: input gears (with their bushings already in) enter the carrier from below
    res["A1_inputs_into_carrier_from_below"] = _path_hits(
        g("input_gear_R", "input_gear_L", "bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel", "bush_inL_spur"),
        g("carrier", "bush_arm_R", "bush_arm_L"), (0, 0, -30), 15)
    # A3: output gear drops through the bridge window along -Z into mesh
    res["A3_output_gear_down_through_window"] = _path_hits(g("output_gear"), g("carrier", "input_gear_R", "input_gear_L", "bush_arm_R", "bush_arm_L"), (0, 0, 20), 20)
    # A4: bridge cap (bushing already in) down onto the bridge
    res["A4_bridge_cap_down"] = _path_hits(g("bridge_cap"), g("carrier", "output_gear", "thrust_washer", "input_gear_R", "input_gear_L", "bush_arm_R", "bush_arm_L"), (0, 0, 15), 10)
    # A5: head plate down onto the square shaft tip
    res["A5_head_plate_down"] = _path_hits(g("head_plate"), g("carrier", "bridge_cap", "output_gear", "thrust_washer"), (0, 0, 20), 10)
    # B1: bare servos slide into standalone servo_bracket along X (before mounting to bottom plate)
    res["B1_servo_R_into_bracket"] = _path_hits(g("servo_SCS0009_R"), g("servo_bracket", "servo_SCS0009_L"), (40, 0, 0), 20)
    res["B1_servo_L_into_bracket"] = _path_hits(g("servo_SCS0009_L"), g("servo_bracket", "servo_SCS0009_R"), (-40, 0, 0), 20)
    # B2: horn + 24T servo gear + M2x6 center screw pushed axially onto splines
    res["B2_horn_gear_R_onto_spline"] = _path_hits(g("servo_horn_R", "servo_gear_R", "servo_screw_R"), g("servo_bracket", "servo_SCS0009_L"), (25, 0, 0), 12)
    res["B2_horn_gear_L_onto_spline"] = _path_hits(g("servo_horn_L", "servo_gear_L", "servo_screw_L"), g("servo_bracket", "servo_SCS0009_R"), (-25, 0, 0), 12)
    # B3: left & right vertical towers drop straight down into bottom_plate locating slots (and bolted from underneath)
    res["B3_towers_down_onto_plate"] = _path_hits(g("tower_R", "tower_L"), g("bottom_plate"), (0, 0, 30), 15)
    # B4: servo_bracket subassembly (with servos & 24T gears) drops straight down onto bottom_plate between the towers
    res["B4_bracket_subasm_down_onto_plate"] = _path_hits(
        g("servo_bracket", "servo_SCS0009_R", "servo_SCS0009_L", "servo_horn_R", "servo_horn_L",
          "servo_gear_R", "servo_gear_L", "servo_screw_R", "servo_screw_L"),
        g("bottom_plate", "tower_R", "tower_L"), (0, 0, 40), 20)
    # C1: neck module (without axle) lowered between the towers
    module = g("carrier", "bridge_cap", "input_gear_R", "input_gear_L", "output_gear",
               "thrust_washer", "head_plate", "bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel",
               "bush_inL_spur", "bush_arm_R", "bush_arm_L")
    stat = g("bottom_plate", "servo_bracket", "tower_R", "tower_L", "locating_pin_R", "locating_pin_L",
             "servo_SCS0009_R", "servo_SCS0009_L", "servo_horn_R", "servo_horn_L", "servo_screw_R", "servo_screw_L")
    res["C1_module_drop_in"] = _path_hits(module, stat, (0, 0, 40), 20)
    res["C1_module_drop_in_vs_servo_gears(mesh engage)"] = _path_hits(
        {k: module[k] for k in ("carrier", "bridge_cap", "output_gear", "head_plate", "thrust_washer", "bush_arm_R", "bush_arm_L")},
        g("servo_gear_R", "servo_gear_L"), (0, 0, 40), 20)
    # C2: axle slides in along X from outside through both towers and the module
    res["C2_axle_through_towers_and_module"] = _path_hits(
        g("axle_3mm"), {**stat, **module, **g("servo_gear_R", "servo_gear_L")}, (2 * X_TOWER1 + 3, 0, 0), 20)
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
    # 24T horn-mounted servo gear phasing against the input spurs (rotate cached tooth solid)
    tau_p = 360.0 / SPUR_TEETH_PN
    sp_base = SpurGear(SPUR_MODULE, SPUR_TEETH_PN, SA_GZ1 - SA_GZ0,
                       pressure_angle=PRESSURE_ANG, backlash=SPUR_BACKLASH, clearance=0.1).build().translate(cq.Vector(0, 0, SA_GZ0))
    ph_pr, _, _ = best_phase(in_r, lambda p: place_on_spline(sp_base.rotate((0, 0, 0), (0, 0, 1), p), +1), tau_p, n=32)
    ph_pl, _, _ = best_phase(in_l, lambda p: place_on_spline(sp_base.rotate((0, 0, 0), (0, 0, 1), p), -1), tau_p, n=32)
    pin_r = place_on_spline(servo_gear_local(ph_pr), +1)
    pin_l = place_on_spline(servo_gear_local(ph_pl), -1)
    v_pr = inter_vol(in_r, pin_r)
    v_pl = inter_vol(in_l, pin_l)
    horn_l = servo_horn_local()
    screw_l = servo_screw_local()
    horn_r = place_on_spline(horn_l, +1)
    horn_ll = place_on_spline(horn_l, -1)
    screw_r = place_on_spline(screw_l, +1)
    screw_ll = place_on_spline(screw_l, -1)

    report["phase_deg"] = dict(input_R=ph_r, input_L=ph_l, pinion_R=ph_pr, pinion_L=ph_pl)
    report["mesh_overlap_mm3"] = dict(out_vs_inR=v_r, out_vs_inL=v_l, inR_vs_pinR=v_pr, inL_vs_pinL=v_pl)

    parts = {
        "bottom_plate":     (bottom_plate(), (0.45, 0.48, 0.54)),
        "servo_bracket":    (servo_bracket(), (0.58, 0.62, 0.66)),
        "tower_R":          (tower(+1), (0.50, 0.56, 0.64)),
        "tower_L":          (tower(-1), (0.50, 0.56, 0.64)),
        "locating_pin_R":   (locating_pin(0), (0.82, 0.82, 0.85)),
        "locating_pin_L":   (locating_pin(1), (0.82, 0.82, 0.85)),
        "axle_3mm":         (cyl(AXLE_D, -X_TOWER1, X_TOWER1, axis="X"), (0.80, 0.80, 0.82)),
        "input_gear_R":     (in_r, (0.93, 0.62, 0.15)),
        "input_gear_L":     (in_l, (0.20, 0.55, 0.90)),
        "output_gear":      (out_g, (0.30, 0.75, 0.35)),
        "carrier":          (carrier(), (0.85, 0.85, 0.80)),
        "bridge_cap":       (bridge_cap(), (0.70, 0.70, 0.62)),
        "thrust_washer":    (thrust_washer(), (0.72, 0.58, 0.32)),
        "head_plate":       (head_plate(), (0.85, 0.30, 0.30)),
        "servo_SCS0009_R":  (motor_body(+1), (0.25, 0.25, 0.28)),
        "servo_SCS0009_L":  (motor_body(-1), (0.25, 0.25, 0.28)),
        "servo_horn_R":     (horn_r, (0.94, 0.94, 0.90)),
        "servo_horn_L":     (horn_ll, (0.94, 0.94, 0.90)),
        "servo_gear_R":     (pin_r, (0.93, 0.80, 0.30)),
        "servo_gear_L":     (pin_l, (0.40, 0.75, 0.95)),
        "servo_screw_R":    (screw_r, (0.65, 0.67, 0.70)),
        "servo_screw_L":    (screw_ll, (0.65, 0.67, 0.70)),
        "bush_inR_bevel":   (input_bushings(+1)[0], BUSH_COL),
        "bush_inR_spur":    (input_bushings(+1)[1], BUSH_COL),
        "bush_inL_bevel":   (input_bushings(-1)[0], BUSH_COL),
        "bush_inL_spur":    (input_bushings(-1)[1], BUSH_COL),
        "bush_arm_R":       (arm_bushing(+1), BUSH_COL),
        "bush_arm_L":       (arm_bushing(-1), BUSH_COL),
    }
    report["valid"] = {k: bool(v[0].isValid()) for k, v in parts.items()}
    report["volume_mm3"] = {k: round(v[0].Volume(), 1) for k, v in parts.items()}
    bb = cq.Compound.makeCompound([v[0] for v in parts.values()]).BoundingBox()
    report["assembly_bbox_mm"] = [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)]

    if check:
        # all non-meshing pairs should have ~0 overlap (journal/press/thread fits excluded)
        bush_axle = {("axle_3mm", k) for k in
                     ("bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel", "bush_inL_spur", "bush_arm_R", "bush_arm_L")}
        bush_host = {("input_gear_R", "bush_inR_bevel"), ("input_gear_R", "bush_inR_spur"),
                     ("input_gear_L", "bush_inL_bevel"), ("input_gear_L", "bush_inL_spur"),
                     ("carrier", "bush_arm_R"), ("carrier", "bush_arm_L")}
        expected = {("input_gear_R", "output_gear"), ("input_gear_L", "output_gear"),
                    ("input_gear_R", "servo_gear_R"), ("input_gear_L", "servo_gear_L"),
                    ("axle_3mm", "tower_R"), ("axle_3mm", "tower_L"),
                    ("locating_pin_R", "bottom_plate"), ("locating_pin_R", "servo_bracket"),
                    ("locating_pin_L", "bottom_plate"), ("locating_pin_L", "servo_bracket"),
                    ("servo_SCS0009_R", "servo_horn_R"), ("servo_SCS0009_R", "servo_screw_R"),
                    ("servo_SCS0009_L", "servo_horn_L"), ("servo_SCS0009_L", "servo_screw_L")} | bush_axle | bush_host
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

        # 4 corner poses (pitch ±30° × yaw ±45°) with full kinematic rotation including horns & servo gears (1:1)
        moving = ["carrier", "bridge_cap", "output_gear", "thrust_washer", "head_plate",
                  "bush_arm_R", "bush_arm_L"]
        yaw_grp = {"output_gear", "thrust_washer", "head_plate"}
        static = ["bottom_plate", "servo_bracket", "tower_R", "tower_L", "locating_pin_R", "locating_pin_L", "servo_SCS0009_R", "servo_SCS0009_L",
                  "servo_horn_R", "servo_horn_L", "servo_gear_R", "servo_gear_L",
                  "servo_screw_R", "servo_screw_L",
                  "input_gear_R", "input_gear_L",
                  "bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel", "bush_inL_spur"]
        corners = {}
        for p_ang in (-30, 30):
            for y_ang in (-45, 45):
                # 1:1 kinematics: theta_R = pitch + yaw, theta_L = pitch - yaw; servo psi = -theta
                psi_R = -(p_ang + y_ang)
                psi_L = -(p_ang - y_ang)
                posed_static = {}
                for st in static:
                    s = parts[st][0]
                    if st in ("servo_gear_R", "servo_horn_R", "servo_screw_R"):
                        s = s.rotate((0, MOTOR_Y, MOTOR_Z), (1, MOTOR_Y, MOTOR_Z), psi_R)
                    elif st in ("servo_gear_L", "servo_horn_L", "servo_screw_L"):
                        s = s.rotate((0, -MOTOR_Y, MOTOR_Z), (1, -MOTOR_Y, MOTOR_Z), psi_L)
                    posed_static[st] = s
                hits = {}
                for m in moving:
                    sm = parts[m][0]
                    if m in yaw_grp:
                        sm = sm.rotate((0, 0, 0), (0, 0, 1), y_ang)
                    sm = sm.rotate((0, 0, 0), (1, 0, 0), p_ang)
                    for st, ss in posed_static.items():
                        if m == "output_gear" and st.startswith("input_gear"):
                            continue
                        if m.startswith("bush_arm") and st.startswith("bush_in"):
                            continue
                        v = inter_vol(sm, ss)
                        if v > 1e-3:
                            hits[f"{m}|{st}"] = round(v, 3)
                # also check rotated horn/gear vs base & servos
                for side_tag, grp in (("R", ("servo_horn_R", "servo_gear_R")), ("L", ("servo_horn_L", "servo_gear_L"))):
                    for gk in grp:
                        for sk in ("bottom_plate", "servo_bracket", "tower_R", "tower_L", "servo_SCS0009_R", "servo_SCS0009_L"):
                            if gk.endswith("_horn_" + side_tag) and sk.endswith("_" + side_tag):
                                continue
                            v = inter_vol(posed_static[gk], posed_static[sk])
                            if v > 1e-3:
                                hits[f"{gk}|{sk}"] = round(v, 3)
                corners[f"pitch{p_ang:+d}_yaw{y_ang:+d}_servoR{psi_R:+d}_servoL{psi_L:+d}"] = hits
        report["corner_poses_overlaps_mm3"] = corners

        # pitch sweep (same grid as rev7)
        sweep = {}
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
        step_path = OUT / "neck_diff_assembly.step"
        asm.save(str(step_path))
        stl = OUT / "stl"
        stl.mkdir(exist_ok=True)
        printable = {
            "input_gear_x2": input_gear_local(0.0),
            "output_gear": out_l.rotate((0, 0, 0), (1, 0, 0), 180),   # shaft up, teeth down
            "thrust_washer": thrust_washer().translate(cq.Vector(0, 0, -Z_WASHER0)),
            "carrier": parts["carrier"][0].rotate((0, 0, 0), (1, 0, 0), 180),  # bridge on the bed
            "bridge_cap": parts["bridge_cap"][0].rotate((0, 0, 0), (1, 0, 0), 180),
            "head_plate": parts["head_plate"][0],
            "bottom_plate": parts["bottom_plate"][0],
            "servo_bracket": parts["servo_bracket"][0],
            "tower_x2": parts["tower_R"][0].rotate((0, 0, 0), (0, 1, 0), 90),  # outer flat face on bed (support-free)
            "locating_pin_x2": cyl(PIN_D, 0, PIN_H),
            "servo_gear_x2": servo_gear_local(0.0).rotate((0, 0, 0), (1, 0, 0), 180),  # outer face on bed, pocket up
        }
        stl_check = {}
        try:
            import trimesh
        except ImportError:
            trimesh = None
        for k, s in printable.items():
            p_stl = stl / f"{k}.stl"
            cq.exporters.export(cq.Workplane().add(s), str(p_stl), tolerance=0.02, angularTolerance=0.1)
            if trimesh is not None:
                m = trimesh.load(str(p_stl))
                stl_check[f"{k}.stl"] = dict(watertight=bool(m.is_watertight), bodies=int(m.body_count), volume=round(float(m.volume), 1))
        if stl_check:
            report["stl_check"] = stl_check
        if check:
            reimp = cq.importers.importStep(str(step_path))
            report["step_reimport"] = dict(valid=bool(reimp.val().isValid()), solids=int(reimp.solids().size()))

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
        input_from_servo="theta = -psi  (1:1; psi, theta both about assembly +X on that side)",
        servo_L_mount="rotated 180 deg about Z; native servo-CCW is opposite to +X",
        pitch="(theta_R + theta_L)/2",
        yaw="(theta_R - theta_L)/2",
        required_pitch_yaw_deg=(30, 45),
        input_required_deg=75,
        servo_required_deg=round(75 * ratio, 2),
        servo_margin_deg=round(150 - 75 * ratio, 1),
        input_margin_deg=round((150 * SPUR_TEETH_PN / SPUR_TEETH_IN) - 75, 1),
        envelope="|pitch| + |yaw| <= 75 deg at the input (servo uses ±75 of ±150)",
        stall_torque_input_kgfcm=round(2.3 * ratio, 2),
        speed_input_s_per_60deg=round(0.1 * ratio, 3),
        head_resolution_deg=round(0.293 * SPUR_TEETH_PN / SPUR_TEETH_IN, 3),
    )
    report["servo_horn_mount"] = dict(
        horn_type="single_arm (trimmed)",
        horn_hub_d_mm=SA_HUB_D,
        horn_hub_h_mm=SA_HUB_H,
        horn_arm_t_mm=SA_ARM_T,
        horn_hub_protrusion_mm=dict(servo_side=SA_HUB_LONG, gear_side=SA_HUB_SHORT),
        horn_arm_cut_r_mm=SA_ARM_CUT_R,
        servo_gear_thickness_mm=round(SA_GZ1 - SA_GZ0, 2),
        center_screw="M2x6 pan-head",
        axial_shift_vs_rev7_mm=round(-SA_GZ1, 2),
    )
    report["split_base"] = dict(
        parts=["bottom_plate", "servo_bracket", "tower_x2 (L/R identical)", "locating_pin_x2"],
        bottom_plate_mm=[round(2 * X_TOWER1, 2), round(BASE_W_Y, 2), BASE_T],
        rib_t_mm=RIB_T,
        rib_gap_per_side_mm=round((MOTOR_Y - SCS["width"] / 2) - RIB_T / 2, 3),
        rib_half_len_x_mm=RIB_X,
        spur_axial_overlap_mm=round(X_SPUR1 - (SPLINE_TIP_X + SA_GZ0), 2),
        fasteners=dict(
            servo_bracket_to_plate="4x M2x6 pan-head (from underside, flush counterbore, self-tapping Ø1.6 pilot)",
            towers_to_plate="4x M2x8 pan-head (2 per tower from underside, flush counterbore, self-tapping Ø1.6 pilot)",
            servo_ears_to_bracket="4x M2x6 pan-head (2 per servo, self-tapping Ø1.6 pilot)",
            bridge_cap="2x M2x6 pan-head (self-tapping Ø1.6 pilot)",
            servo_horn_center="2x M2x6 pan-head (into SCS0009 spline)",
            locating_pins="2x Ø3x6 mm (printed locating_pin_x2 or Ø3 mm shaft offcut)",
        ),
    )
    report["dims"] = dict(CONE_H=round(CONE_H, 3), bevel_OD=round(MODULE * TEETH + 2 * MODULE * math.cos(math.radians(45)), 2),
                          spur_center_distance=SPUR_CD,
                          servo_spline_axis_yz=(round(MOTOR_Y, 2), round(MOTOR_Z, 2)),
                          servo_swing_deg=round(math.degrees(math.atan2(MOTOR_Y, -MOTOR_Z)), 1),
                          servo_spline_tip_x=round(SPLINE_TIP_X, 2),
                          servo_ear_x=round(EAR_X0, 2),
                          servo_body_z=(round(BODY_Z0, 2), round(BODY_Z1, 2)),
                          ear_z=(round(EAR_Z0, 2), round(EAR_Z1, 2)),
                          X_arm=(round(X_ARM0, 2), round(X_ARM1, 2)),
                          X_spur=(round(X_SPUR0, 2), round(X_SPUR1, 2)),
                          X_servo_gear=(round(SPLINE_TIP_X + SA_GZ0, 2), round(SPLINE_TIP_X + SA_GZ1, 2)),
                          X_tower=(round(X_TOWER0, 2), round(X_TOWER1, 2)),
                          Z_bridge=(round(Z_BRIDGE0, 2), round(Z_BRIDGE1, 2)),
                          Z_head=(round(Z_HEAD0, 2), round(Z_HEAD1, 2)),
                          Z_base=(round(Z_BASE_BOT, 2), round(Z_BASE_TOP, 2)),
                          arm_t=ARM_T, bush_bore=BUSH_BORE, bush_face_clr=BUSH_FACE_CLR)
    report_path = OUT / "check_report.json"
    if export:
        if check or not report_path.exists():
            report_path.write_text(json.dumps(report, indent=2))
    elif check:
        report_path.write_text(json.dumps(report, indent=2))
    return parts, report


if __name__ == "__main__" and DRIVE == "rev14":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev14.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev13":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev13.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev12":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev12.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev11":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev11.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev10":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev10.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev9":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev9.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev8":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev8.py"), run_name="__main__")
    sys.exit(0)

if __name__ == "__main__" and DRIVE == "rev7":
    runpy.run_path(str(Path(__file__).resolve().parent / "neck_diff_rev7.py"), run_name="__main__")
    sys.exit(0)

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
