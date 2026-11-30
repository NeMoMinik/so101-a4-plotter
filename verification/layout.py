"""Предварительный расчёт геометрии. Выдаёт цели и углы, но не измерения симулятора."""
import argparse
import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def targets(width, height):
    for row in range(7):
        for col in range(5):
            yield "grid", width * col / 4, height * row / 6

    def polyline(points):
        yield points[0]
        for start, end in zip(points, points[1:]):
            steps = math.ceil(math.dist(start, end) / 5)
            for step in range(1, steps + 1):
                yield tuple(a + (b - a) * step / steps for a, b in zip(start, end))

    corners = [(0, 0), (width, 0), (width, height), (0, height), (0, 0)]
    for u, v in polyline(corners):
        yield "contour", u, v
    cx, cy = width / 2, height / 2
    for u, v in polyline([(cx-20, cy-20), (cx+20, cy-20), (cx+20, cy+20),
                          (cx-20, cy+20), (cx-20, cy-20)]):
        yield "square", u, v
    for i in range(65):
        angle = math.tau * i / 64
        yield "circle", cx + 35 * math.cos(angle), cy + 35 * math.sin(angle)


def inverse(x, y, cfg):
    a, b = cfg["link_mm"]
    cosine = (x*x + y*y - a*a - b*b) / (2*a*b)
    if abs(cosine) > 1 + 1e-12:
        return None
    elbow = math.acos(max(-1, min(1, cosine)))
    shoulder = math.atan2(y, x) - math.atan2(b*math.sin(elbow), a+b*math.cos(elbow))
    return math.degrees(shoulder), math.degrees(elbow)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, help="сохранить заданные позиции и расчётные углы")
    args = parser.parse_args()
    cfg = json.loads((ROOT / "design/candidate.json").read_text(encoding="utf-8"))
    ox, oy, oz = cfg["paper_origin_mm"]
    rows = []
    for kind, u, v in targets(*cfg["paper_size_mm"]):
        x, y = ox + u, oy + v
        angles = inverse(x, y, cfg)
        limits = (cfg["shoulder_deg"], cfg["elbow_deg"])
        ok = angles is not None and all(lo <= q <= hi for q, (lo, hi) in zip(angles, limits))
        rows.append((kind, u, v, x, y, oz, *(angles or ("", "")), ok))
    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        with args.csv.open("w", newline="", encoding="utf-8") as out:
            writer = csv.writer(out)
            writer.writerow(("path", "u_mm", "v_mm", "x_mm", "y_mm", "z_mm",
                             "shoulder_deg", "elbow_deg", "ik_within_limits"))
            writer.writerows(rows)
    for kind in ("grid", "contour", "square", "circle"):
        group = [r for r in rows if r[0] == kind]
        print(f"{kind}: {sum(r[-1] for r in group)}/{len(group)} целей в пределах углов")
    return int(any(not r[-1] for r in rows))


if __name__ == "__main__":
    raise SystemExit(main())
