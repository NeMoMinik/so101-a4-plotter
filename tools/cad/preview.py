"""Вид стартовой позы с геометрией, загруженной из экспортированного STEP."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import proj3d
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

from build import ROOT, reopen
from design.model import PARTS


def triangles(shape):
    BRepMesh_IncrementalMesh(shape, .20)
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        transform = location.Transformation()
        for i in range(1, mesh.NbTriangles() + 1):
            indices = mesh.Triangle(i).Get()
            if face.Orientation() == TopAbs_REVERSED:
                indices = indices[::-1]
            yield [mesh.Node(index).Transformed(transform).Coord() for index in indices]
        explorer.Next()


def render(step, output):
    shapes, _ = reopen(step)
    palette = {part.name: np.array(part.color[:3]) for group in PARTS.values() for part in group}
    xyz, colors = [], []
    light = np.array((.18, -.45, .87))
    elevation, azimuth = np.radians((29, -52))
    view = np.array((np.cos(elevation)*np.cos(azimuth), np.cos(elevation)*np.sin(azimuth), np.sin(elevation)))
    for name, shape in shapes.items():
        for face in triangles(shape):
            a, b, c = np.array(face)
            normal = np.cross(b - a, c - a)
            size = np.linalg.norm(normal)
            if size < 1e-12 or normal @ view <= 0:
                continue
            xyz.append(face)
            colors.append(palette[name] * (.60 + .40 * max(0, normal @ light / size)))
    fig = plt.figure(figsize=(10.5, 6.6), facecolor="#eef2f5")
    ax = fig.add_axes((.03, .075, .94, .815), projection="3d", facecolor="#eef2f5")
    ax.set_proj_type("ortho")
    ax.set(xlim=(-40, 216), ylim=(-45, 198), zlim=(-5, 155))
    ax.set_box_aspect((256, 243, 160), zoom=1.27)
    ax.view_init(elev=29, azim=-52)
    ax.add_collection3d(Poly3DCollection(xyz, facecolors=colors, linewidths=0, antialiased=False))
    ax.set_axis_off()
    fig.text(.055, .92, "SO-101  /  Сборка плоттера", size=22, color="#14283d", weight="bold")
    fig.text(.055, .88, "Вид экспортированного STEP в стартовой позе", size=11, color="#455d73")
    labels = [((0, 0, 20), (-99, -15), "Основание"), ((90, 0, 85), (-11, -64), "Плечо · 185 мм"),
              ((188, 70, 104), (-115, 66), "Предплечье · 170 мм"),
              ((181, 174, 129), (40, 32), "Подъём · 20 мм"), ((185, 170, 44), (29, -31), "Маркер")]
    for point, offset, label in labels:
        x, y, _ = proj3d.proj_transform(*point, ax.get_proj())
        ax.annotate(label, (x, y), xytext=offset, textcoords="offset points", size=10.4,
                    color="#1f344a", annotation_clip=False,
                    arrowprops={"arrowstyle": "-", "color": "#596e83", "lw": 1.1},
                    bbox={"facecolor": "#eef2f5", "edgecolor": "none", "pad": 2.0})
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step", type=Path, default=ROOT / "build/cad/assembly.step")
    parser.add_argument("--output", type=Path, default=ROOT / "build/cad/assembly.png")
    args = parser.parse_args()
    render(args.step, args.output)
