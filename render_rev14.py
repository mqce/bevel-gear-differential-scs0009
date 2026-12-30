#!/usr/bin/env python3
"""Offscreen PNG renders of the rev14 neck assembly (moderngl / llvmpipe)."""
import math
from pathlib import Path
import numpy as np
import moderngl
import cadquery as cq
from PIL import Image, ImageDraw, ImageFont
import neck_diff_rev14 as nd

BG = (0.93, 0.91, 0.87)
VERT = """
#version 330
uniform mat4 u_mvp; in vec3 in_pos; in vec3 in_n; in vec3 in_col;
out vec3 v_n; out vec3 v_col;
void main(){ v_n=in_n; v_col=in_col; gl_Position=u_mvp*vec4(in_pos,1.0);} """
FRAG = """
#version 330
in vec3 v_n; in vec3 v_col; out vec4 f; uniform vec3 u_l1; uniform vec3 u_l2; uniform vec3 u_v;
void main(){ vec3 n=normalize(v_n); if(!gl_FrontFacing) n=-n;
 float d1=max(dot(n,normalize(u_l1)),0.0); float d2=max(dot(n,normalize(u_l2)),0.0)*0.35;
 float sp=pow(max(dot(n,normalize(normalize(u_l1)+normalize(u_v))),0.0),40.0)*0.25;
 vec3 c=v_col*(0.30+0.12*(0.5*n.z+0.5)+0.65*d1+d2)+vec3(sp); f=vec4(clamp(c,0.0,1.0),1.0);} """


def tess(shape, col):
    vs, tris = shape.tessellate(0.02, 0.15)
    v = np.array([[p.x, p.y, p.z] for p in vs], dtype=np.float32)
    t = np.array(tris, dtype=np.int64)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    pos = tri.reshape(-1, 3)
    nor = np.repeat(n, 3, axis=0)
    c = np.tile(np.array(col, dtype=np.float32), (len(pos), 1))
    return pos, nor.astype(np.float32), c


def look_at(eye, target, up):
    f = target - eye; f /= np.linalg.norm(f)
    s = np.cross(f, up); s /= np.linalg.norm(s)
    u = np.cross(s, f)
    m = np.eye(4, dtype=np.float32); m[0, :3] = s; m[1, :3] = u; m[2, :3] = -f
    t = np.eye(4, dtype=np.float32); t[:3, 3] = -eye
    return m @ t


def render(items, direction, path, title, size=(1400, 1050), scale=2):
    ctx = moderngl.create_context(standalone=True, require=330)
    rw, rh = size[0] * scale, size[1] * scale
    fbo = ctx.framebuffer(color_attachments=[ctx.texture((rw, rh), 4, samples=4)],
                          depth_attachment=ctx.depth_renderbuffer((rw, rh), samples=4))
    res = ctx.framebuffer(color_attachments=[ctx.texture((rw, rh), 4)])
    ctx.enable(moderngl.DEPTH_TEST)
    prog = ctx.program(vertex_shader=VERT, fragment_shader=FRAG)
    P, N, C = (np.concatenate(a) for a in zip(*[tess(s, c) for s, c in items]))
    d = np.array(direction, dtype=np.float32); d /= np.linalg.norm(d)
    center = (P.min(0) + P.max(0)) / 2
    view = look_at(center + d * 300, center, np.array([0, 0, 1], dtype=np.float32))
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
    fbo.use(); ctx.viewport = (0, 0, rw, rh); ctx.clear(*BG, 1.0)
    vao.render(moderngl.TRIANGLES)
    ctx.copy_framebuffer(res, fbo)
    img = Image.frombytes("RGB", (rw, rh), res.read(components=3, alignment=1)).transpose(Image.FLIP_TOP_BOTTOM)
    img = img.resize(size, Image.Resampling.LANCZOS)
    dr = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 24)
    except Exception:
        font = ImageFont.load_default()
    dr.text((24, 18), title, fill=(40, 40, 40), font=font)
    img.save(path)
    ctx.release()
    print("wrote", path)


if __name__ == "__main__":
    parts, _ = nd.build(check=False, export=False)
    outdir = Path(__file__).resolve().parent / "renders_rev14"
    outdir.mkdir(exist_ok=True)
    iso = (1.05, -1.25, 0.9)
    P = lambda k, d=(0, 0, 0): (parts[k][0].translate(cq.Vector(*d)), parts[k][1])

    # 1. Full assembly iso
    render([v for v in parts.values()], iso, outdir / "01_assembly_iso.png",
           "rev14 - one-piece towers (rev13) + print-gear v3: filled input gears, deeper servo horn pocket, no head counterbore")

    # 2. Upper neck module exploded
    module_keys = ["carrier", "bridge_cap", "input_gear_R", "input_gear_L", "axle_3mm",
                   "output_gear", "output_shaft_3mm", "head_plate",
                   "bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel", "bush_inL_spur",
                   "bush_arm_R", "bush_arm_L", "bush_out"]
    offA = {"input_gear_R": (0, 0, -22), "input_gear_L": (0, 0, -22), "axle_3mm": (34, 0, 0),
            "output_gear": (0, 0, 16), "bridge_cap": (0, 0, 27), "output_shaft_3mm": (0, 0, 40),
            "head_plate": (0, 0, 50),
            "bush_inR_bevel": (-8, 0, -22), "bush_inR_spur": (8, 0, -22),
            "bush_inL_bevel": (8, 0, -22), "bush_inL_spur": (-8, 0, -22),
            "bush_arm_R": (6, 0, 0), "bush_arm_L": (-6, 0, 0),
            "bush_out": (0, 0, 20)}
    render([P(k, offA.get(k, (0, 0, 0))) for k in module_keys], iso, outdir / "02_exploded.png",
           "rev14 Exploded: differential neck module (bushings, gears, carrier, axle, cap, head)")

    # 3. Split base exploded (bottom_plate, servo_bracket + central rib, tower_R/L, locating pins, servos + horn-gears)
    base_keys = ["bottom_plate", "locating_pin_R", "locating_pin_L", "servo_bracket",
                 "tower_R", "tower_L",
                 "servo_SCS0009_R", "servo_SCS0009_L",
                 "servo_horn_R", "servo_horn_L", "servo_gear_R", "servo_gear_L",
                 "servo_screw_R", "servo_screw_L"]
    offB = {
        "bottom_plate": (0, 0, -24),
        "locating_pin_R": (0, 0, -12), "locating_pin_L": (0, 0, -12),
        "servo_bracket": (0, 0, 4),
        "tower_R": (24, 0, 0), "tower_L": (-24, 0, 0),
        "servo_SCS0009_R": (24, 0, 4), "servo_SCS0009_L": (-24, 0, 4),
        "servo_horn_R": (36, 0, 4), "servo_horn_L": (-36, 0, 4),
        "servo_gear_R": (44, 0, 4), "servo_gear_L": (-44, 0, 4),
        "servo_screw_R": (52, 0, 4), "servo_screw_L": (-52, 0, 4),
    }
    # Give base parts distinct readable colors in the base-split exploded view
    colB = {
        "bottom_plate": (0.38, 0.45, 0.56),
        "servo_bracket": (0.78, 0.56, 0.34),
        "tower_R": (0.42, 0.64, 0.54),
        "tower_L": (0.42, 0.64, 0.54),
    }
    render([(parts[k][0].translate(cq.Vector(*offB.get(k, (0, 0, 0)))), colB.get(k, parts[k][1])) for k in base_keys],
           (1.0, -1.35, 0.95), outdir / "03_base_split_exploded.png",
           "rev14 Split Base Exploded: bottom_plate + servo_bracket + one-piece tower_x2 + pins")

    # 4. Section Y=0
    half = nd.box(-60, 60, 0, 60, -60, 80)
    cut = []
    for k, (s, c) in parts.items():
        try:
            r = s.intersect(half)
            if r.Volume() > 1e-6:
                cut.append((r, c))
        except Exception:
            pass
    render(cut, (0.35, -1.0, 0.35), outdir / "04_section_y0.png",
           "rev14 Section Y=0: axle bushings, central rib, split bottom_plate + counterbores")

    # 5. Corner pose pitch -30 deg, yaw +45 deg
    pose = []
    yaw_grp = {"output_gear", "output_shaft_3mm", "head_plate"}
    pitch_grp = yaw_grp | {"carrier", "bridge_cap", "bush_arm_R", "bush_arm_L", "bush_out"}
    for k, (s, c) in parts.items():
        if k in yaw_grp:
            s = s.rotate((0, 0, 0), (0, 0, 1), 45)
        if k in pitch_grp:
            s = s.rotate((0, 0, 0), (1, 0, 0), -30)
        if k in ("servo_gear_R", "servo_horn_R", "servo_screw_R"):
            s = s.rotate((0, nd.MOTOR_Y, nd.MOTOR_Z), (1, nd.MOTOR_Y, nd.MOTOR_Z), -15)
        if k in ("servo_gear_L", "servo_horn_L", "servo_screw_L"):
            s = s.rotate((0, -nd.MOTOR_Y, nd.MOTOR_Z), (1, -nd.MOTOR_Y, nd.MOTOR_Z), 75)
        pose.append((s, c))
    render(pose, iso, outdir / "05_pose_pitch30_yaw45.png",
           "rev14 Pose: pitch -30 deg + yaw +45 deg (servo R -15 deg, L +75 deg) - 0 overlaps")

    # 6. Servos + central rib close-up (upper module hidden so rib & servo spacing are clearly visible)
    rib_keys = ["bottom_plate", "servo_bracket", "servo_SCS0009_R", "servo_SCS0009_L",
                "servo_horn_R", "servo_horn_L", "servo_gear_R", "servo_gear_L",
                "servo_screw_R", "servo_screw_L"]
    colR = {"servo_bracket": (0.82, 0.58, 0.32), "bottom_plate": (0.42, 0.48, 0.56)}
    render([(parts[k][0], colR.get(k, parts[k][1])) for k in rib_keys],
           (0.9, -0.5, 1.35), outdir / "06_servos_and_rib.png",
           "rev14 Servos + Central Rib (4.5mm thick, 0.2mm gap/side, MOTOR_Y=8.5mm, servo gear faces flush with spur)")
    bb = cq.Compound.makeCompound([v[0] for v in parts.values()]).BoundingBox()
    render([v for v in parts.values()], (0, -1, 0.0001), outdir / "07_front.png",
           f"rev14 Front view (from -Y)  {bb.xlen:.1f} x {bb.zlen:.1f} mm")
    render([v for v in parts.values()], (1, 0, 0.0001), outdir / "08_side.png",
           f"rev14 Side view (from +X)  {bb.ylen:.1f} x {bb.zlen:.1f} mm")

    # 9. Close-up section Y=0 through the input gears, showing the bushings
    half9 = nd.box(-60, 60, 0, 60, -60, 80)
    crop9 = nd.box(-24, 24, -30, 30, -9, 12)
    keys9 = ["input_gear_R", "input_gear_L", "output_gear", "axle_3mm", "carrier",
             "bush_inR_bevel", "bush_inR_spur", "bush_inL_bevel", "bush_inL_spur", "bush_arm_R", "bush_arm_L"]
    cut9 = []
    for k in keys9:
        s, c = parts[k]
        try:
            rr = s.intersect(half9).intersect(crop9)
            if rr.Volume() > 1e-6:
                cut9.append((rr, c))
        except Exception:
            pass
    render(cut9, (0.0, -1.0, 0.0001), outdir / "09_section_input_gear_bushings.png",
           "rev14 Section Y=0 close-up: input gear bore 4.20, counterbores 6.45x1.05, bushing gap 0.08")
