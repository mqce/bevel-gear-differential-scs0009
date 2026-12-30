#!/usr/bin/env python3
"""Offscreen PNG renders of the neck assembly (moderngl / llvmpipe)."""
import math
from pathlib import Path
import numpy as np
import moderngl
import cadquery as cq
from PIL import Image, ImageDraw, ImageFont
import neck_diff_rev8 as nd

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
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 26)
    except Exception:
        font = ImageFont.load_default()
    dr.text((24, 18), title, fill=(40, 40, 40), font=font)
    img.save(path)
    ctx.release()
    print("wrote", path)


if __name__ == "__main__":
    parts, _ = nd.build(check=False, export=False)
    outdir = Path(__file__).resolve().parent / "renders_rev8"
    outdir.mkdir(exist_ok=True)
    iso = (1.05, -1.25, 0.9)
    P = lambda k, d=(0, 0, 0): (parts[k][0].translate(cq.Vector(*d)), parts[k][1])
    render([v for v in parts.values()], iso, outdir / "01_assembly_iso.png",
           "rev8 - 24T:24T 1:1 (single-arm horn + M2x6), CD 19.2, POM bushings, SCS0009 x2")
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
           "Exploded: bushings into gears/arms/cap, then gears up into U, axle, output, cap, shaft")
    half = nd.box(-60, 60, 0, 60, -60, 80)
    cut = []
    for k, (s, c) in parts.items():
        try:
            r = s.intersect(half)
            if r.Volume() > 1e-6:
                cut.append((r, c))
        except Exception:
            pass
    render(cut, (0.35, -1.0, 0.35), outdir / "03_section_y0.png",
           "Section Y=0 through the axle: flush gear bushings + arm-flange thrust washers + cap bushing")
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
    render(pose, iso, outdir / "04_pose_pitch30_yaw45.png",
           "rev8 Pose: pitch -30 deg + yaw 45 deg (servo R -15 deg, L +75 deg)")
    drive_keys = ["servo_SCS0009_R", "servo_horn_R", "servo_gear_R", "servo_screw_R", "input_gear_R"]
    offD = {"servo_horn_R": (8, 0, 0), "servo_gear_R": (16, 0, 0), "servo_screw_R": (25, 0, 0)}
    render([P(k, offD.get(k, (0, 0, 0))) for k in drive_keys], (0.9, -1.3, 0.7),
           outdir / "05_drive_horn_exploded.png",
           "rev8 Servo drive exploded: SCS0009 + trimmed single-arm horn + 24T gear + M2x6 screw")
