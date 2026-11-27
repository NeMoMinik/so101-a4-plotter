"""Compare the paper workspace of the Menagerie SO-101 and the R–R–P plotter."""
import argparse
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from design.model import CONFIG, PARTS, mass_properties, paper  # noqa: E402
from verification.layout import inverse, targets  # noqa: E402

STOCK_TIP = (-.011, 0, -.145)
POSITION_LIMIT_MM = .75
INCLINATION_LIMIT_DEG = 1


def grid():
    ox, oy, oz = CONFIG["paper_origin_mm"]
    return [(ox + u, oy + v, oz) for kind, u, v in targets(*CONFIG["paper_size_mm"]) if kind == "grid"]


def workspace(cfg):
    x, y, _ = cfg["paper_origin_mm"]
    w, h = cfg["paper_size_mm"]
    a, b = cfg["link_mm"]
    # x > 0 and the Y interval crosses zero for the layouts being compared.
    r_min = x
    r_max = max(math.hypot(x + w, y), math.hypot(x + w, y + h))
    e_min, e_max = map(math.radians, cfg["elbow_deg"])

    def reach(angle):
        return math.sqrt(a*a + b*b + 2*a*b*math.cos(angle))

    # For a > b, the vector (a+b*cos(e), b*sin(e)) never exceeds asin(b/a) in direction.
    azimuth = [math.atan2(y, x), math.atan2(y + h, x)]
    shoulder_enclosure = [math.degrees(azimuth[0] - math.asin(b/a)), math.degrees(azimuth[1])]
    seen = []
    for xx, yy, _ in grid():
        q = inverse(xx, yy, cfg)
        if q and all(lo <= angle <= hi for angle, (lo, hi) in zip(q, (cfg["shoulder_deg"], cfg["elbow_deg"]))):
            seen.append(q)
    reach_min, reach_max = reach(e_max), reach(e_min)
    shoulder_lo, shoulder_hi = cfg["shoulder_deg"]
    return {"links_mm": cfg["link_mm"], "grid_reached": len(seen),
            "paper_radius_mm": [r_min, r_max], "mechanical_radius_mm": [reach_min, reach_max],
            "conservative_shoulder_enclosure_deg": shoulder_enclosure,
            "guaranteed_full_paper_in_xy": (reach_min <= r_min <= r_max <= reach_max
                                           and shoulder_lo <= shoulder_enclosure[0] <= shoulder_enclosure[1] <= shoulder_hi),
            "reachable_grid_intervals_deg": [list(pair) for pair in zip(np.min(seen, axis=0).tolist(),
                                                                          np.max(seen, axis=0).tolist())]}


def stock_model(xml):
    spec = mujoco.MjSpec.from_file(str(xml))
    gripper = spec.body("gripper")
    gripper.add_site(name="test_pen_tip", pos=STOCK_TIP, size=[.001, .001, .001])
    sheet = paper()
    spec.worldbody.add_geom(name="test_paper", type=mujoco.mjtGeom.mjGEOM_BOX,
                            pos=[v / 1000 for v in sheet.center], size=[v / 2000 for v in sheet.size])
    spec.worldbody.add_geom(name="test_table", type=mujoco.mjtGeom.mjGEOM_PLANE,
                            pos=[0, 0, -.002], size=[.6, .45, .02])
    return spec.compile()


def stock_reach(model, points):
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    joint_names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(model.njnt)]
    axes = [{"joint": name, "axis_at_zero": data.xaxis[i].tolist(), "anchor_mm_at_zero": (1000*data.xanchor[i]).tolist(),
             "limits_deg": np.degrees(model.jnt_range[i]).tolist()} for i, name in enumerate(joint_names)]
    spacing = (1000 * np.linalg.norm(np.diff(data.xanchor, axis=0), axis=1)).tolist()
    ranges = model.jnt_range[:5].T
    site = data.site("test_pen_tip")
    site_id = site.id
    gripper_id = model.site_bodyid[site_id]
    jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    rng = np.random.default_rng(101)
    seeds = [np.zeros(5), *(rng.uniform(*ranges) for _ in range(23))]
    rows = []
    upright = np.array((0, 0, 1.0))

    def update(q):
        data.qpos[:5] = q
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        return site.xmat.reshape(3, 3)[:, 2]

    for xyz in points:
        goal = np.array(xyz) / 1000

        def residual(q):
            direction = update(q)
            return np.r_[site.xpos - goal, .12 * (direction - upright)]

        def jacobian(q):
            direction = update(q)
            mujoco.mj_jac(model, data, jacp, jacr, site.xpos, gripper_id)
            return np.vstack((jacp[:, :5], .12 * np.cross(jacr[:, :5].T, direction).T))

        fits = []
        for seed in seeds:
            fit = least_squares(residual, seed, jac=jacobian, bounds=ranges, max_nfev=100,
                                ftol=1e-8, xtol=1e-8, gtol=1e-10)
            err = 1000 * np.linalg.norm(fit.fun[:3])
            inclination = math.degrees(math.asin(min(1.0, np.linalg.norm(fit.fun[3:]) / .24))) * 2
            passes = err <= POSITION_LIMIT_MM and inclination <= INCLINATION_LIMIT_DEG
            # Rank any geometrically feasible solution above infeasible ones, then prefer no stock collision.
            contact_names = set()
            if passes:
                data.qpos[:5] = fit.x
                mujoco.mj_forward(model, data)
                for c in data.contact:
                    g = list(map(int, c.geom))
                    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, k) or f"geom_{k}" for k in g]
                    contact_names.add("/".join(sorted(names)))
            fits.append((not passes, bool(contact_names), fit.cost, err, inclination, fit.x, sorted(contact_names)))
            if passes and not contact_names:
                break
        fail, collided, _, position_error, inclination, q, contacts = min(fits, key=lambda f: f[:3])
        rows.append((*xyz, not fail, not fail and not collided, position_error, inclination,
                     *np.degrees(q).tolist(), ";".join(contacts)))
    return axes, spacing, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stock", type=Path, required=True, help="robotstudio_so101/so101.xml из Menagerie")
    parser.add_argument("--output", type=Path, default=ROOT / "results")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    axes, spacing, rows = stock_reach(stock_model(args.stock), grid())
    with (args.output / "stock-grid.csv").open("w", newline="", encoding="utf-8") as out:
        writer = csv.writer(out)
        writer.writerow(("x_mm", "y_mm", "z_mm", "stock_pose_ik", "stock_pose_without_reported_contacts",
                         "xyz_error_mm", "axis_tilt_deg", "pan_deg", "lift_deg", "elbow_deg", "wrist_flex_deg",
                         "wrist_roll_deg", "contacts_in_best_reachable_pose"))
        writer.writerows(rows)
    worst = max(rows, key=lambda r: r[5])
    result = {"stock_mjcf_sha256": hashlib.sha256(args.stock.read_bytes()).hexdigest(),
              "stock_tip_gripper_frame_mm": [1000 * v for v in STOCK_TIP],
              "stock_limits": {"xyz_mm": POSITION_LIMIT_MM, "inclination_deg": INCLINATION_LIMIT_DEG},
              "stock_grid_reached": sum(row[3] for row in rows),
              "stock_grid_no_reported_contact": sum(row[4] for row in rows),
              "stock_worst_position_mm": {"target_mm": worst[:3], "error_mm": worst[5], "axis_tilt_deg": worst[6]},
              "stock_axes": axes, "stock_anchor_distance_mm_at_zero": spacing,
              "chosen": workspace(CONFIG), "shorter": workspace({**CONFIG, "link_mm": [170, 150]}),
              "moving_link_mass_g": {name: 1000 * mass_properties(parts)[0] for name, parts in PARTS.items()
                                     if name != "base"}}
    (args.output / "workspace.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
