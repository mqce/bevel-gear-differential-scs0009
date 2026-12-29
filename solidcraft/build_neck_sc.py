"""Build the rev7 differential neck as a SolidCraft assembly with joints (SolidCraft 0.49.1).
Writes neck_rev7_build.json (command script) – run with solidcraft-cli run ... --save neck_diff_rev7.sc
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
P = "parts_rev7/"  # run SolidCraft with --script-relative
X0, MY, MZ = 13.255, 12.0, -12.875          # servo spline / servo-gear axis (rev7 dims)
GROUPS = ["frame", "servo_R", "servo_L", "input_R", "input_L", "carrier", "head",
          "servo_gear_R", "servo_gear_L"]

cmds = []
add = lambda c, p: cmds.append({"command": c, "params": p})
for g in GROUPS:
    add("file.insert_step", {"path": P + g + ".step"})

def par(name, expr, unit, comment):
    add("parameters.add", {"name": name, "expression": expr, "unit": unit, "comment": comment, "favorite": name in ("servo_R", "servo_L")})

# ---- user inputs (the two servos) and the kinematics as expressions
par("servo_R", "0 deg", "deg", "INPUT: right SCS0009 angle from centre (pos 511). + = right-hand about its spline axis (+X). Range ±150, needed ±90")
par("servo_L", "0 deg", "deg", "INPUT: left SCS0009 angle from centre. + = right-hand about its spline axis (-X, servo turned 180° about Z)")
par("ratio_in", "20/24", "", "servo gear 20T / input spur 24T (m0.8, CD 17.6)")
par("thetaR", "-servo_R*ratio_in", "deg", "input bevel R about +X (external mesh reverses)")
par("thetaL", "servo_L*ratio_in", "deg", "input bevel L about +X (= -(-servo_L)*20/24: left servo axis is -X)")
par("pitch", "(thetaR+thetaL)/2", "deg", "carrier pitch about +X (+ = head tips toward -Y/back). Mechanical limit ≈ ±50")
par("yaw", "(thetaL-thetaR)/2", "deg", "head yaw about carrier +Z (+ = CCW seen from above)")

def org(occ, pt, z, x):
    return {"occurrence": occ, "point": pt, "z": z, "x": x}

def joint(name, typ, a, b, vals=None, limits=None):
    p = dict(name=name, type=typ, a=a, b=b, flip=True)
    if vals: p["values"] = vals
    if limits: p["limits"] = limits
    add("joint.create", p)

O, XP, XM, YP, YM, ZP = [0, 0, 0], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1]
SR, SL = [X0, MY, MZ], [-X0, -MY, MZ]
# servos rigid to the frame (bushings are rigid inside their parents' imported rigid groups)
joint("servo_R_fix", "rigid", org("frame:1", SR, XP, YP), org("servo_R:1", SR, XP, YP))
joint("servo_L_fix", "rigid", org("frame:1", SL, XM, YM), org("servo_L:1", SL, XM, YM))
# servo gears on the servo splines, driven by the servo parameters
joint("servo_gear_R", "revolute", org("servo_R:1", SR, XP, YP), org("servo_gear_R:1", SR, XP, YP), ["servo_R"], [[-150, 150]])
joint("servo_gear_L", "revolute", org("servo_L:1", SL, XM, YM), org("servo_gear_L:1", SL, XM, YM), ["servo_L"], [[-150, 150]])
# integral bevel+spur input gears on the fixed axle (no expression: driven by the gear links below)
joint("input_R", "revolute", org("frame:1", O, XP, YP), org("input_R:1", O, XP, YP))
joint("input_L", "revolute", org("frame:1", O, XP, YP), org("input_L:1", O, XP, YP))
# carrier pitch on the same axle, head (output bevel + shaft + plate) yaw in the carrier
joint("pitch", "revolute", org("frame:1", O, XP, YP), org("carrier:1", O, XP, YP), ["pitch"], [[-50, 50]])  # rev7 mechanical limit ≈ ±50
joint("yaw", "revolute", org("carrier:1", O, ZP, XP), org("head:1", O, ZP, XP), ["yaw"])
# spur stages as SolidCraft gear motion links (20T drives 24T, external)
add("joint.gear", {"a": "servo_gear_R", "b": "input_R", "ra": 20, "rb": 24})
add("joint.gear", {"a": "servo_gear_L", "b": "input_L", "ra": 20, "rb": 24, "reverse": True})
# SCS0009: stall 2.3 kgf·cm = 0.226 N·m, 0.1 s/60° = 10.5 rad/s (written to URDF)
for j in ("servo_gear_R", "servo_gear_L"):
    add("joint.dynamics", {"joint": j, "effort": 0.226, "velocity": 10.47})
# a saved view used for the renders
add("view.save", {"name": "neck_iso", "camera": {"target": [0, 0, -9], "yaw": -0.87, "pitch": 0.42, "distance": 170, "fov": 0.5}})
add("joint.list", {"moving_only": True, "exclude_rigid_groups": True})
(HERE / "neck_rev7_build.json").write_text(json.dumps({"commands": cmds}, indent=1))
print("wrote", HERE / "neck_rev7_build.json", len(cmds), "commands")
