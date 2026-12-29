import cadquery as cq
ID, OD, L, FD, FT = 3.0, 4.0, 4.0, 6.0, 1.0
flange = cq.Workplane("XY").circle(FD/2).circle(ID/2).extrude(FT)
body = cq.Workplane("XY").workplane(offset=FT).circle(OD/2).circle(ID/2).extrude(L-FT)
b = flange.union(body).edges("not %LINE").edges(">Z").chamfer(0.2) if False else flange.union(body)
import os
from pathlib import Path
os.chdir(Path(__file__).resolve().parent)
cq.exporters.export(b, "pom_flange_bushing_3x4x4_F6x1.step")
cq.exporters.export(b, "pom_flange_bushing_3x4x4_F6x1.stl", tolerance=0.01, angularTolerance=0.1)
s=b.val(); print("valid",s.isValid(),"vol",round(s.Volume(),3)); bb=s.BoundingBox(); print(bb.xlen,bb.ylen,bb.zlen)
