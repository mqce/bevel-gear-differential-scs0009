import sys, math
from pathlib import Path
import numpy as np, cadquery as cq, trimesh
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import bevel_print as bp, neck_diff as nd
sys.path.insert(0, str(HERE.parent))
import render as R
from PIL import Image, ImageDraw

bev, _ = bp.bevel_part(); spr, _ = bp.spur_part()
ref = bp.rev7_local()
screws = bp.screw_solids()
C_BEV = (0.93, 0.62, 0.15); C_SPR = (0.25, 0.55, 0.90); C_SCR = (0.25, 0.25, 0.28); C_REF = (0.62, 0.62, 0.62)
RD = HERE / "renders"; RD.mkdir(exist_ok=True)

def stand(s):
    """local -> axis vertical, bevel teeth up (assembly view)"""
    return s

# 1 iso of assembled split gear (local frame) + rev7 original beside
items = [(bev, C_BEV), (spr, C_SPR)] + [(s, C_SCR) for s in screws]
items_ref = [(ref.translate(cq.Vector(28, 0, 0)), C_REF)]
R.render(items + items_ref, (1.0, -1.2, 0.55), RD / "01_iso_assembled_vs_rev7.png",
         "Split input gear (bevel orange + spur/hub blue, 2x M2) | right: rev7 one-piece")
R.render([(bev, C_BEV), (spr, C_SPR)] + [(s, C_SCR) for s in screws], (-1.0, -1.2, -0.6), RD / "01b_iso_from_spur_side.png",
          "Split input gear seen from the spur side: flange + 45deg gusset, flush M2 heads")

# 2 exploded along axis
ex = [(bev.translate(cq.Vector(0, 0, 7)), C_BEV), (spr.translate(cq.Vector(0, 0, -5)), C_SPR)]
ex += [(s.translate(cq.Vector(0, 0, -13)), C_SCR) for s in screws]
# bushings in local frame: small-end bushing flange face at WEB_Z, body toward -z; spur bushing flange at Z_SPUR_OUT, body toward +z
bw = nd.place_bushing((0, 0, nd.WEB_Z), (0, 0, -1))
bs = nd.place_bushing((0, 0, bp.Z_SPUR_OUT), (0, 0, 1))
ex += [(bw.translate(cq.Vector(0, 0, 13)), nd.BUSH_COL), (bs.translate(cq.Vector(0, 0, -19)), nd.BUSH_COL)]
R.render(ex, (1.0, -1.2, 0.35), RD / "02_exploded.png",
         "Exploded: POM bushing / bevel part / spur part / POM bushing, 2x M2 flat-head from spur face")

# 3 section through axis (keep y<=0 half)
half = nd.box(-30, 30, -30, 0, -30, 30)
sec = []
for s, c in [(bev, C_BEV), (spr, C_SPR)] + [(x, C_SCR) for x in screws] + [(bw, nd.BUSH_COL), (bs, nd.BUSH_COL)]:
    t = s.intersect(half)
    if t.Volume() > 1e-6:
        sec.append((t, c))
sec = [(s.rotate((0, 0, 0), (1, 0, 0), -90), c) for s, c in sec]   # section plane faces viewer
R.render(sec, (0.0, -1.0, 0.0), RD / "03_section_axis.png",
         "Section through the axis: keys, M2 screws, bushing seats unchanged from rev7")

# 4 print orientation with overhang highlight
def coloured_mesh_items(path, base_col):
    m = trimesh.load(path)
    n = m.face_normals; z = m.triangles[:, :, 2]; zmin = m.bounds[0][2]
    bed = (z.max(axis=1) < zmin + 0.02) & (n[:, 2] < -0.999)
    ang = np.degrees(np.arcsin(np.clip(-n[:, 2], 0, 1)))
    steep = (n[:, 2] < 0) & (ang > 45.5) & ~bed
    tri = m.triangles
    out = []
    for mask, col in ((~steep, base_col), (steep, (0.85, 0.12, 0.12))):
        t = tri[mask]
        if len(t) == 0:
            continue
        nn = m.face_normals[mask]
        out.append((t.reshape(-1, 3).astype(np.float32), np.repeat(nn, 3, axis=0).astype(np.float32),
                    np.tile(np.array(col, dtype=np.float32), (3 * len(t), 1))))
    return out

_orig_tess = R.tess
def render_arrays(arrs, direction, path, title, size=(1400, 1050), scale=2):
    import moderngl
    ctx = moderngl.create_context(standalone=True, require=330)
    rw, rh = size[0] * scale, size[1] * scale
    fbo = ctx.framebuffer(color_attachments=[ctx.texture((rw, rh), 4, samples=4)], depth_attachment=ctx.depth_renderbuffer((rw, rh), samples=4))
    res = ctx.framebuffer(color_attachments=[ctx.texture((rw, rh), 4)])
    ctx.enable(moderngl.DEPTH_TEST)
    prog = ctx.program(vertex_shader=R.VERT, fragment_shader=R.FRAG)
    P = np.concatenate([a[0] for a in arrs]); N = np.concatenate([a[1] for a in arrs]); C = np.concatenate([a[2] for a in arrs])
    d = np.array(direction, dtype=np.float32); d /= np.linalg.norm(d)
    center = (P.min(0) + P.max(0)) / 2
    view = R.look_at(center + d * 300, center, np.array([0, 0, 1], dtype=np.float32))
    vv = (view @ np.c_[P, np.ones(len(P))].T).T[:, :3]
    mn, mx = vv.min(0), vv.max(0)
    cx, cy = (mn[:2] + mx[:2]) / 2
    hw, hh = (mx[0] - mn[0]) * 0.56, (mx[1] - mn[1]) * 0.56 + 4
    asp = rw / rh
    if hw / hh > asp: hh = hw / asp
    else: hw = hh * asp
    near, far = 1.0, 1000.0
    pr = np.zeros((4, 4), dtype=np.float32)
    pr[0, 0] = 1 / hw; pr[1, 1] = 1 / hh; pr[2, 2] = -2 / (far - near)
    pr[0, 3] = -cx / hw; pr[1, 3] = -(cy - 3) / hh; pr[2, 3] = -(far + near) / (far - near); pr[3, 3] = 1
    prog["u_mvp"].write((pr @ view).T.astype("f4").tobytes())
    prog["u_l1"].value = tuple((d + np.array([0.3, 0.2, 0.8])).tolist())
    prog["u_l2"].value = (-d[0], -d[1], 0.3)
    prog["u_v"].value = tuple(d.tolist())
    vao = ctx.vertex_array(prog, [(ctx.buffer(P.astype("f4").tobytes()), "3f", "in_pos"),
                                  (ctx.buffer(N.astype("f4").tobytes()), "3f", "in_n"),
                                  (ctx.buffer(C.astype("f4").tobytes()), "3f", "in_col")])
    fbo.use(); ctx.viewport = (0, 0, rw, rh); ctx.clear(*R.BG, 1.0)
    vao.render(moderngl.TRIANGLES)
    ctx.copy_framebuffer(res, fbo)
    img = Image.frombytes("RGB", (rw, rh), res.read(components=3, alignment=1)).transpose(Image.FLIP_TOP_BOTTOM).resize(size, Image.Resampling.LANCZOS)
    ImageDraw.Draw(img).text((24, 18), title, fill=(40, 40, 40))
    img.save(path); ctx.release(); print("wrote", path)

def shift(arrs, dx):
    o = []
    for P, N, C in arrs:
        P = P.copy(); P[:, 0] += dx; o.append((P, N, C))
    return o

bev_p = coloured_mesh_items(HERE / "bevel_part_print.stl", C_BEV)
spr_p = coloured_mesh_items(HERE / "spur_part_print.stl", C_SPR)
import tempfile
with tempfile.TemporaryDirectory() as _tmp:
    _ref_stl = str(Path(_tmp) / "rev7_local.stl")
    bp.export_stl(ref, _ref_stl)
    ref_p = coloured_mesh_items(_ref_stl, C_REF)
arrs = shift(bev_p, -26) + spr_p + shift(ref_p, 26)
render_arrays(arrs, (1.0, -1.1, -0.55), RD / "04_print_orientation_overhangs.png",
              "Print orientation, viewed from below: left bevel (back down) | middle spur part (outer face down) | right rev7 one-piece. Red = downward faces >45deg from vertical (excl. bed)")
render_arrays(shift(bev_p, -14) + shift(spr_p, 14), (1.0, -1.1, 0.8), RD / "04b_print_orientation_top.png",
              "Print orientation from above: bevel part back-down (left), spur part outer-face-down (right)")

# 5 assembly in rev7 coords, section
asm7 = cq.importers.importStep(str(nd.OUT / "neck_diff_assembly.step")).solids().vals()
items = []
for i, o in enumerate(asm7):
    if i in (2, 3):
        continue
    c = nd.BUSH_COL if 21 <= i <= 27 else (0.62, 0.64, 0.67)
    items.append((o, c))
for side in (1, -1):
    items.append((nd.place_input(bev, side), C_BEV))
    items.append((nd.place_input(spr, side), C_SPR))
    items += [(nd.place_input(s, side), C_SCR) for s in screws]
R.render(items, (1.05, -1.25, 0.9), RD / "05_assembly_rev7_iso.png", "rev7 assembly with split input gears (orange bevel / blue spur parts)")
halfy = nd.box(-60, 60, 0, 60, -60, 80)
cut = []
for s, c in items:
    t = s.intersect(halfy)
    if t.Volume() > 1e-6:
        cut.append((t, c))
R.render(cut, (0.35, -1.0, 0.25), RD / "06_assembly_section_y0.png", "rev7 assembly section Y=0 with split input gears")
