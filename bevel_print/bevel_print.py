#!/usr/bin/env python3
"""
Print-oriented redesign of the rev7 LEFT/RIGHT input gears (bevel + 24T spur, one part in rev7).

Split into two printed parts per side:
  * bevel part : rev7 bevel (unchanged teeth), printed BACK (large end) DOWN, teeth up.
                 Small-end POM-bushing counterbore opens upward.
  * spur part  : 24T m0.8 spur + hub + flange disk that seats on the bevel back,
                 printed SPUR OUTER FACE DOWN (bushing counterbore opens upward, keys point up).
Joint: the axle + POM bushings centre both parts (each part keeps its own bushing);
  2 rectangular keys (180 deg apart, under tooth centres) carry the torque and clock the
  parts; 2x M2 flat-head self-tapping screws (180 deg apart, under tooth centres) clamp
  them axially.  Left and right use the same two parts (rev7 L/R are identical).

Local frame = rev7 input_gear_local: bevel back at z=0, teeth toward +z, spur toward -z.
Run:  ../venv_cq/bin/python bevel_print.py
"""
from __future__ import annotations
import json, math, sys
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import neck_diff_rev7 as nd   # rev7 parameters and geometry (default DRIVE=rev7)

# ------------------------------------------------------------------ parameters
PHASE_DEG      = 11.25   # rev7 input bevel phase (both sides); tooth centre at 0 deg for this phase
FIT_CLR        = 0.15    # clearance on keys / flange rim (FDM)
KEY_N          = 2
KEY_ANGLES     = (90.0, 270.0)   # under tooth centres (tooth pitch 22.5 deg)
KEY_R0, KEY_R1 = 3.6, 5.4        # key radial extent
KEY_W          = 2.2             # key tangential width
KEY_H          = 0.6             # key height / pocket depth (leaves 1.13 mm to the bushing cb floor)
KEY_CHAMFER    = 0.2             # lead-in chamfer on key top edges
FLG_D          = 12.8            # flange disk on the spur part, seats on the bevel back (back rim r~7.07)
FLG_T          = 1.6             # flange thickness (>= 1.2)
SCREW_N        = 2
SCREW_ANGLES   = (0.0, 180.0)    # under tooth centres
SCREW_R        = 5.1             # screw circle radius (countersink clears the bushing counterbore)
PILOT_D        = 1.6             # M2 self-tapping pilot in the bevel part
PILOT_DEPTH    = 1.5
CLEAR_D        = 2.3             # screw clearance in the spur part
CSK_D          = 3.6             # flat-head M2 head diameter ~3.8; shallow 0.8 recess + 0.2 proud is acceptable
CSK_DEPTH      = 0.8
BED_CHAMFER    = 0.3             # elephant-foot chamfer on bed-side edges
HUB_ROOT_FILLET = 0.4            # hub -> flange root fillet (spun profile, clear of the bevel rim)

BUSH_BORE, BUSH_CB_D, BUSH_CB_H = nd.BUSH_BORE, nd.BUSH_CB_D, nd.BUSH_CB_H
CONE_H   = nd.CONE_H
HUB_LEN  = nd.X_SPUR0 - CONE_H          # back face -> spur inner face
Z_SPUR_IN = -HUB_LEN
Z_SPUR_OUT = -HUB_LEN - nd.SPUR_W
OUT = HERE

# ------------------------------------------------------------------ helpers
cyl, box, U = nd.cyl, nd.box, nd.U

def cone(r0, r1, z0, z1):
    return cq.Solid.makeCone(r0, r1, z1 - z0, cq.Vector(0, 0, z0))

def key_prism(clr, z0, z1, chamfer_top=0.0):
    """Rectangular key (or pocket) centred on +X, radial KEY_R0..KEY_R1."""
    r0, r1, w = KEY_R0 - clr, KEY_R1 + clr, KEY_W + 2 * clr
    k = box(r0, r1, -w / 2, w / 2, z0, z1)
    if chamfer_top > 0:
        try:
            top_edges = [e for e in k.Edges() if abs(e.Center().z - z1) < 1e-6]
            k = k.chamfer(chamfer_top, None, top_edges)
        except Exception as ex:
            print("key chamfer failed", ex)
    return k

def polar(shape, angles):
    return [shape.rotate((0, 0, 0), (0, 0, 1), a) for a in angles]

def chamfer_bed_circles(part, z_bed, radii, c=BED_CHAMFER):
    """45 deg chamfer on circular edges lying on the bed plane at given radii."""
    eds = []
    for e in part.Edges():
        if e.geomType() != "CIRCLE":
            continue
        bb = e.BoundingBox()
        if abs(bb.zmin - z_bed) < 1e-4 and abs(bb.zmax - z_bed) < 1e-4:
            r = e.radius()
            if any(abs(r - rr) < 0.05 for rr in radii):
                eds.append(e)
    if eds:
        part = part.chamfer(c, None, eds)
    return part, len(eds)

# ------------------------------------------------------------------ parts
def rev7_local(phase=PHASE_DEG):
    return nd.input_gear_local(phase)

def bevel_part(phase=PHASE_DEG):
    _, b = nd.bevel(phase)
    p = b.cut(cyl(BUSH_BORE, -1, 50))
    p = p.cut(cyl(BUSH_CB_D, nd.WEB_Z - BUSH_CB_H, nd.WEB_Z + 0.05))      # small-end bushing flange seat
    for k in polar(key_prism(FIT_CLR, -0.01, KEY_H), KEY_ANGLES):
        p = p.cut(k)
    for h in polar(cyl(PILOT_D, -0.01, PILOT_DEPTH).translate(cq.Vector(SCREW_R, 0, 0)), SCREW_ANGLES):
        p = p.cut(h)
    p, n1 = chamfer_bed_circles(p, 0.0, [BUSH_BORE / 2])
    # bore-mouth chamfer at the pocket bottoms is not needed; bed = back face
    return p.clean(), dict(bed_chamfer_edges=n1)

def spur_part(phase=PHASE_DEG):
    hub = cyl(nd.HUB_D, Z_SPUR_IN - 0.01, 0.0)
    spur = nd.SpurGear(nd.SPUR_MODULE, nd.SPUR_TEETH_IN, nd.SPUR_W, backlash=nd.SPUR_BACKLASH,
                       clearance=0.1).build().translate(cq.Vector(0, 0, Z_SPUR_OUT))
    # flange disk under the bevel back, with a conical root from the hub (45 deg)
    flg = cyl(FLG_D, -FLG_T, 0.0)
    # 45 deg conical gusset: flange rim underside -> hub (support-free when printed outer-face down)
    g_top_r = FLG_D / 2 - 0.1
    g_h = g_top_r - nd.HUB_D / 2
    root = cone(nd.HUB_D / 2, g_top_r, -FLG_T - g_h, -FLG_T)
    p = U(hub, spur, flg, root)
    p = p.cut(cyl(BUSH_BORE, -50, 1))
    p = p.cut(cyl(BUSH_CB_D, Z_SPUR_OUT - 0.05, Z_SPUR_OUT + BUSH_CB_H))   # spur-end bushing flange seat
    p, n1 = chamfer_bed_circles(p, Z_SPUR_OUT, [BUSH_CB_D / 2])   # elephant-foot chamfer before screw holes
    keys = polar(key_prism(0.0, -0.01, KEY_H - 0.05, chamfer_top=KEY_CHAMFER), KEY_ANGLES)
    p = U(p, *keys)
    for a in SCREW_ANGLES:
        p = p.cut(polar(cyl(CLEAR_D, Z_SPUR_OUT - 1, 1).translate(cq.Vector(SCREW_R, 0, 0)), [a])[0])
        p = p.cut(polar(cone(CSK_D / 2 + 0.05, CLEAR_D / 2, Z_SPUR_OUT - 0.05, Z_SPUR_OUT + CSK_DEPTH).translate(cq.Vector(SCREW_R, 0, 0)), [a])[0])
    return p.clean(), dict(bed_chamfer_edges=n1)

def screw_solids():
    """Simplified M2 flat-head screws for renders/checks (head flush with spur outer face)."""
    out = []
    for a in SCREW_ANGLES:
        s = cyl(1.9, Z_SPUR_OUT + CSK_DEPTH - 0.0, PILOT_DEPTH - 0.1)
        head = cone(3.8 / 2, CLEAR_D / 2, Z_SPUR_OUT + 0.05, Z_SPUR_OUT + CSK_DEPTH)
        out.append(polar(s.fuse(head).translate(cq.Vector(SCREW_R, 0, 0)), [a])[0])
    return out

# ------------------------------------------------------------------ checks
def overhang(mesh, thr=45.0):
    n = mesh.face_normals; a = mesh.area_faces; z = mesh.triangles[:, :, 2]
    zmin = mesh.bounds[0][2]
    bed = (z.max(axis=1) < zmin + 0.02) & (n[:, 2] < -0.999)
    ang = np.degrees(np.arcsin(np.clip(-n[:, 2], 0, 1)))
    down = n[:, 2] < -1e-6
    steep = down & (ang > thr + 0.5) & ~bed          # >45.5 deg from vertical
    near = down & (ang > thr - 0.5) & (ang <= thr + 0.5) & ~bed
    horiz = steep & (ang > 89.0)
    return dict(area_mm2=round(float(a.sum()), 1), bed_area_mm2=round(float(a[bed].sum()), 1),
                steep_area_mm2=round(float(a[steep].sum()), 2),
                steep_fraction_pct=round(float(100 * a[steep].sum() / a.sum()), 3),
                horizontal_down_area_mm2=round(float(a[horiz].sum()), 2),
                near45_area_mm2=round(float(a[near].sum()), 2)), steep

def export_stl(shape, path):
    cq.exporters.export(cq.Workplane().add(shape), str(path), tolerance=0.01, angularTolerance=0.1)
    return trimesh.load(str(path))

def step_ok(path):
    s = cq.importers.importStep(str(path))
    sols = s.solids().vals()
    return bool(sols) and all(x.isValid() for x in sols), len(sols)

def main():
    rep = {"params": dict(PHASE_DEG=PHASE_DEG, FIT_CLR=FIT_CLR, KEY_H=KEY_H, FLG_D=FLG_D, FLG_T=FLG_T,
                          SCREW_R=SCREW_R, PILOT_D=PILOT_D, PILOT_DEPTH=PILOT_DEPTH, HUB_LEN=round(HUB_LEN, 3),
                          CONE_H=round(CONE_H, 3), Z_SPUR=(round(Z_SPUR_IN, 3), round(Z_SPUR_OUT, 3)))}
    ref = rev7_local()
    bev, ib = bevel_part()
    spr, isp = spur_part()
    rep["info"] = dict(bevel=ib, spur=isp)
    rep["valid"] = dict(bevel=bev.isValid(), spur=spr.isValid(), bevel_solids=len(bev.Solids()), spur_solids=len(spr.Solids()))
    rep["volume_mm3"] = dict(rev7_input_gear=round(ref.Volume(), 2), bevel_part=round(bev.Volume(), 2), spur_part=round(spr.Volume(), 2))

    # assembled in local frame
    joint_overlap = nd.inter_vol(bev, spr)
    asm_local = bev.fuse(spr).clean()
    rep["joint_overlap_mm3"] = round(joint_overlap, 4)

    # tooth match: compare within the bevel envelope (z >= 0) against rev7
    env = box(-20, 20, -20, 20, 0.0, 10)
    new_teeth = asm_local.intersect(env)
    ref_teeth = ref.intersect(env)
    rep["tooth_match"] = dict(
        new_minus_rev7_mm3=round(new_teeth.cut(ref_teeth).Volume(), 5),
        rev7_minus_new_mm3=round(ref_teeth.cut(new_teeth).Volume(), 5),
        note="region z>=0 (bevel side of the back face), local frame, same phase")
    # whole part: what was removed / added vs rev7
    rep["vs_rev7_whole"] = dict(removed_mm3=round(ref.cut(asm_local).Volume(), 3),
                               added_mm3=round(asm_local.cut(ref).Volume(), 3))

    # ---- exports, print orientation (bed at z=0)
    bev_print = bev
    spr_print = spr.translate(cq.Vector(0, 0, -Z_SPUR_OUT))   # outer face down on the bed, keys up
    files = {}
    for name, s in (("bevel_part_print", bev_print), ("spur_part_print", spr_print)):
        cq.exporters.export(cq.Workplane().add(s), str(OUT / f"{name}.step"))
        m = export_stl(s, OUT / f"{name}.stl")
        ov, _ = overhang(m)
        files[name] = dict(stl_watertight=bool(m.is_watertight), stl_winding=bool(m.is_winding_consistent),
                           step_valid=step_ok(OUT / f"{name}.step"), overhang=ov,
                           bbox=[round(v, 2) for v in (s.BoundingBox().xlen, s.BoundingBox().ylen, s.BoundingBox().zlen)])
    rep["print_parts"] = files

    # reference overhangs
    m = export_stl(ref, "/tmp/rev7_local.stl"); rep["rev7_onepiece_spur_down_overhang"] = overhang(m)[0]
    _, b0 = nd.bevel(PHASE_DEG)
    m = export_stl(b0, "/tmp/rev7_bevel.stl"); rep["rev7_bevel_back_down_overhang"] = overhang(m)[0]

    # ---- assembly in rev7 coordinates
    asm7 = cq.importers.importStep(str(nd.OUT / "neck_diff_assembly.step")).solids().vals()
    screws = screw_solids()
    new = {}
    for side, tag in ((1, "R"), (-1, "L")):
        new[f"bevel_{tag}"] = nd.place_input(bev, side)
        new[f"spur_{tag}"] = nd.place_input(spr, side)
        new[f"screws_{tag}"] = cq.Compound.makeCompound([nd.place_input(s, side) for s in screws])
    # confirm placement reproduces rev7 input gears
    rep["placement_check"] = dict(
        R_rev7_vs_rebuilt=round(nd.place_input(ref, 1).cut(asm7[2]).Volume() + asm7[2].cut(nd.place_input(ref, 1)).Volume(), 5))
    names = {0: "base", 1: "axle", 2: "input_R", 3: "input_L", 4: "output", 5: "carrier", 6: "bridge_cap",
             7: "axle_cap_R", 8: "axle_cap_L", 9: "output_shaft", 10: "head_plate"}
    for i in range(11, len(asm7)):
        names.setdefault(i, f"solid{i}")
    clashes = {}
    bush_expect = {}
    for k, s in new.items():
        for i, o in enumerate(asm7):
            if i in (2, 3):
                continue
            v = nd.inter_vol(s, o)
            if v > 1e-4:
                clashes[f"{k}|{names[i]}"] = round(v, 4)
    # new parts vs each other (other side)
    ks = list(new)
    for i in range(len(ks)):
        for j in range(i + 1, len(ks)):
            v = nd.inter_vol(new[ks[i]], new[ks[j]])
            if v > 1e-4:
                clashes[f"{ks[i]}|{ks[j]}"] = round(v, 4)
    rep["assembly_overlaps_mm3"] = clashes
    # bushing fit: bushing vs new host (should be ~0 like rev7)
    bf = {}
    for tag, (ib_, is_), (kb, ks_) in (("R", (21, 22), ("bevel_R", "spur_R")), ("L", (23, 24), ("bevel_L", "spur_L"))):
        bf[f"bush_bevel_{tag}_vs_rev7_input"] = round(nd.inter_vol(asm7[ib_], asm7[2 if tag == "R" else 3]), 4)
        bf[f"bush_bevel_{tag}_vs_new"] = round(nd.inter_vol(asm7[ib_], new[kb]), 4)
        bf[f"bush_spur_{tag}_vs_rev7_input"] = round(nd.inter_vol(asm7[is_], asm7[2 if tag == "R" else 3]), 4)
        bf[f"bush_spur_{tag}_vs_new"] = round(nd.inter_vol(asm7[is_], new[ks_]), 4)
    rep["bushing_overlap_mm3"] = bf
    # distance from new parts to neighbours (min)
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    dist = {}
    for k, s in new.items():
        ds = []
        for i, o in enumerate(asm7):
            if i in (1, 2, 3) or 21 <= i <= 24:
                continue
            ds.append((round(BRepExtrema_DistShapeShape(s.wrapped, o.wrapped).Value(), 3), names[i]))
        dist[k] = sorted(ds)[:3]
    rep["min_distance_to_neighbours_mm"] = dist
    # mesh overlap with output bevel and servo pinion (same as rev7 -> contact only)
    rep["mesh_overlap_mm3"] = dict(
        bevel_R_vs_output=round(nd.inter_vol(new["bevel_R"], asm7[4]), 4),
        bevel_L_vs_output=round(nd.inter_vol(new["bevel_L"], asm7[4]), 4),
        spur_R_vs_pinion=round(nd.inter_vol(new["spur_R"], asm7[19]), 4),
        spur_L_vs_pinion=round(nd.inter_vol(new["spur_L"], asm7[20]), 4),
        rev7_R_vs_output=round(nd.inter_vol(asm7[2], asm7[4]), 4),
        rev7_R_vs_pinion=round(nd.inter_vol(asm7[2], asm7[19]), 4))

    # assembled STEP in rev7 coordinates: neighbours + new parts
    A = cq.Assembly(name="rev7_with_split_input_gears")
    cols = {0: (0.55, 0.58, 0.62), 1: (0.8, 0.8, 0.82), 4: (0.30, 0.75, 0.35), 5: (0.85, 0.85, 0.80)}
    for i, o in enumerate(asm7):
        if i in (2, 3):
            continue
        c = nd.BUSH_COL if 21 <= i <= 27 else cols.get(i, (0.65, 0.65, 0.68))
        A.add(o, name=names[i], color=cq.Color(*c))
    for k, s in new.items():
        c = (0.93, 0.62, 0.15) if k.startswith("bevel") else ((0.25, 0.55, 0.9) if k.startswith("spur") else (0.3, 0.3, 0.3))
        A.add(s, name=k, color=cq.Color(*c))
    A.save(str(OUT / "assembled_rev7_coords.step"))
    rep["assembled_step_valid"] = step_ok(OUT / "assembled_rev7_coords.step")
    A2 = cq.Assembly(name="split_input_gears_only")
    for k, s in new.items():
        A2.add(s, name=k)
    A2.save(str(OUT / "input_gears_assembled_rev7_coords.step"))

    (OUT / "check_report.json").write_text(json.dumps(rep, indent=2, default=float))
    print(json.dumps(rep, indent=2, default=float))
    return dict(bev=bev, spr=spr, ref=ref, new=new, asm7=asm7, screws=screws)

if __name__ == "__main__":
    main()
