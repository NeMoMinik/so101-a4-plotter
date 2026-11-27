"""Общие детали, размеры и позы для STEP, MJCF и URDF. Размеры в мм."""
import json
import math
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads((ROOT / "design/candidate.json").read_text(encoding="utf-8"))


@dataclass(frozen=True)
class Part:
    name: str
    kind: str
    center: tuple
    size: tuple
    color: tuple
    density: float


def box(name, center, size, color, density=650):
    return Part(name, "box", center, size, color, density)


def cylinder(name, center, size, color, density=650):
    return Part(name, "cylinder", center, size, color, density)


DARK = (.15, .21, .29, 1)
BLUE = (.14, .40, .71, 1)
GOLD = (.95, .58, .19, 1)
STEEL = (.59, .69, .76, 1)
RED = (.79, .15, .24, 1)
A, B = CONFIG["link_mm"]
TIP = CONFIG["tip_offset_mm"]
PARTS = {
    "base": (
        box("mount_plate", (0, 0, 2), (76, 90, 8), DARK),
        cylinder("pedestal", (0, 0, 20), (24, 28), BLUE),
        box("shoulder_servo", (-7, 0, 53.3), (45, 26, 39), DARK, 1680),
    ),
    "upper_arm": (
        cylinder("shoulder_hub", (0, 0, -2.25), (14, 8.5), STEEL),
        box("upper_beam", (A / 2, 0, 0), (A - 16, 24, 12), BLUE),
        box("elbow_servo", (A - 12, 0, -6), (45, 26, 28), DARK, 2110),
        cylinder("elbow_bearing", (A, 0, 8), (12, 7.8), STEEL),
    ),
    "forearm": (
        cylinder("elbow_hub", (0, 0, -2), (13, 8), STEEL),
        box("lower_beam", ((9 + B - 15) / 2, 0, 0), (B - 24, 18, 10), GOLD),
        box("guide_mount", (B - 8, 15, -8.5), (18, 18.8, 8), GOLD),
        box("guide_left", (B - 12, 7, 7), (7, 10, 44), STEEL),
        box("guide_right", (B + 12, 7, 7), (7, 10, 44), STEEL),
        box("motor_bridge", (B, 14.5, 31), (31, 17, 4), BLUE),
        box("lift_motor", (B, 18, 39), (18, 18, 16), DARK, 1400),
        cylinder("lead_screw", (B, 18, 14), (2, 42), STEEL, 7800),
    ),
    "carriage": (
        box("guide_block", (0, 7, 1), (16, 8, 10), BLUE),
        box("nut_left", (-5, 15, 1), (5, 10, 8), DARK),
        box("nut_right", (5, 15, 1), (5, 10, 8), DARK),
        box("clamp_back", (0, 6, 1), (14, 1.6, 9), BLUE),
        box("clamp_front", (0, -6, 1), (14, 1.6, 9), BLUE),
        box("clamp_left", (-6, 0, 1), (1.6, 10.4, 9), BLUE),
        box("clamp_right", (6, 0, 1), (1.6, 10.4, 9), BLUE),
        cylinder("marker", (0, 0, (TIP + 3 + 15) / 2), (5, 15 - TIP - 3), RED, 380),
        Part("nib", "sphere", (0, 0, TIP + 2), (2,), DARK, 900),
    ),
}

JOINTS = ("shoulder", "elbow", "lift")
CHILDREN = ("upper_arm", "forearm", "carriage")
ORIGINS = ((0, 0, CONFIG["shoulder_height_mm"]), (A, 0, CONFIG["elbow_rise_mm"]), (B, 0, 0))
LIMITS = tuple(tuple(map(math.radians, CONFIG[key])) for key in ("shoulder_deg", "elbow_deg")) + (
    tuple(mm / 1000 for mm in CONFIG["lift_mm"]),
)
DAMPING = (.08, .04, 1.0)
EFFORTS = (2.94, 2.94, 15.0)
HOME = (*map(math.radians, CONFIG["home_deg_mm"][:2]), CONFIG["home_deg_mm"][2] / 1000)
CHECKPOINT = (-.45, 1.22, .012)
TIP_ZERO_MM = sum(o[2] for o in ORIGINS) + TIP


def frames(q):
    """Возвращает мировые начала звеньев в мм и углы вокруг Z в рад."""
    shoulder, elbow, lift = q
    z1 = ORIGINS[0][2]
    z2 = z1 + ORIGINS[1][2]
    x2, y2 = A * math.cos(shoulder), A * math.sin(shoulder)
    angle = shoulder + elbow
    x3, y3 = x2 + B * math.cos(angle), y2 + B * math.sin(angle)
    return {"base": ((0, 0, 0), 0), "upper_arm": ((0, 0, z1), shoulder),
            "forearm": ((x2, y2, z2), angle), "carriage": ((x3, y3, z2 + 1000 * lift), angle)}


def tip_mm(q):
    (x, y, z), _ = frames(q)["carriage"]
    return x, y, z + TIP


def paper():
    x, y, z = CONFIG["paper_origin_mm"]
    w, h = CONFIG["paper_size_mm"]
    return box("paper", (x + w / 2, y + h / 2, z - 1), (w, h, 2), (.97, .96, .90, 1))


def mass_properties(parts):
    properties = []
    for part in parts:
        dimensions = tuple(x / 1000 for x in part.size)
        if part.kind == "box":
            x, y, z = dimensions
            volume = x * y * z
            inertia = ((y*y + z*z) / 12, (x*x + z*z) / 12, (x*x + y*y) / 12)
        elif part.kind == "cylinder":
            r, h = dimensions
            volume = math.pi * r*r * h
            inertia = ((3*r*r + h*h) / 12,) * 2 + (r*r / 2,)
        else:
            r, = dimensions
            volume = 4 / 3 * math.pi * r**3
            inertia = (2 / 5 * r*r,) * 3
        properties.append((volume * part.density, tuple(c / 1000 for c in part.center), inertia))
    mass = sum(m for m, _, _ in properties)
    center = tuple(sum(m * c[i] for m, c, _ in properties) / mass for i in range(3))
    inertia = {key: 0 for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
    for m, position, diagonal in properties:
        x, y, z = [a - b for a, b in zip(position, center)]
        for key, value in zip(inertia, (diagonal[0] + y*y + z*z, -x*y, -x*z,
                                        diagonal[1] + x*x + z*z, -y*z, diagonal[2] + x*x + y*y)):
            inertia[key] += m * value
    return mass, center, inertia
