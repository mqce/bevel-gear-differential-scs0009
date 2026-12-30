"""Export rev7 as per-group STEP files for SolidCraft (one file = one component)."""
import json, os, sys
from pathlib import Path
os.environ["NECK_DRIVE"] = "rev7"
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import cadquery as cq
import neck_diff_rev7 as nd

OUT = Path(__file__).resolve().parent / "parts_rev7"
OUT.mkdir(exist_ok=True)
parts, rep = nd.build(check=False, export=False)

GROUPS = {
    "frame":        ["base", "axle_3mm", "axle_cap_R", "axle_cap_L"],
    "servo_R":      ["servo_SCS0009_R"],
    "servo_L":      ["servo_SCS0009_L"],
    "input_R":      ["input_gear_R", "bush_inR_bevel", "bush_inR_spur"],
    "input_L":      ["input_gear_L", "bush_inL_bevel", "bush_inL_spur"],
    "carrier":      ["carrier", "bridge_cap", "bush_arm_R", "bush_arm_L", "bush_out"],
    "head":         ["output_gear", "output_shaft_3mm", "head_plate"],
    "servo_gear_R": ["servo_gear_R"],
    "servo_gear_L": ["servo_gear_L"],
}
meta = {}
for g, keys in GROUPS.items():
    asm = cq.Assembly(name=f"grp_{g}")
    for k in keys:
        s, col = parts[k]
        asm.add(s, name=k, color=cq.Color(*col))
    p = OUT / f"{g}.step"
    asm.save(str(p))
    meta[g] = dict(parts=keys, bytes=p.stat().st_size,
                   colors={k: parts[k][1] for k in keys})
    print(g, p.stat().st_size, flush=True)
meta["dims"] = rep.get("dims")
meta["phase_deg"] = rep.get("phase_deg")
(OUT / "groups.json").write_text(json.dumps(meta, indent=2))
print("done")
