import trimesh, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import os
from pathlib import Path
os.chdir(Path(__file__).resolve().parent)
m=trimesh.load("pom_flange_bushing_3x4x4_F6x1.stl")
print("watertight",m.is_watertight)
fig=plt.figure(figsize=(9,4.5))
ax=fig.add_subplot(121,projection="3d")
ax.add_collection3d(Poly3DCollection(m.triangles,facecolor="#e8e4d8",edgecolor="#666",linewidths=0.15))
ax.set_xlim(-3.5,3.5);ax.set_ylim(-3.5,3.5);ax.set_zlim(-1.5,5.5);ax.set_box_aspect((1,1,1));ax.view_init(25,-60);ax.set_axis_off();ax.set_title("POM flange bushing")
ax2=fig.add_subplot(122)
for xs in ([1.5,2],[-2,-1.5]): ax2.fill_between(xs,[1,1],[4,4],color="#ccc",edgecolor="k")
for xs in ([1.5,3],[-3,-1.5]): ax2.fill_between(xs,[0,0],[1,1],color="#ccc",edgecolor="k")
ax2.set_xlim(-4,4);ax2.set_ylim(-0.5,4.5);ax2.set_aspect("equal");ax2.grid(alpha=.3)
ax2.set_title("Section (mm): ID3 / OD4 / L4 / flange 6 x t1")
plt.tight_layout();plt.savefig("bushing.png",dpi=130)
