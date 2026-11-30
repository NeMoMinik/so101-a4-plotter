"""Провести плоттер по А4 в MuJoCo и записать показания каждого шага."""
import argparse
import csv
import itertools
import json
import math
import sys
import time
from contextlib import nullcontext
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from design.model import CHECKPOINT, CONFIG, JOINTS, TIP_ZERO_MM, tip_mm  # noqa: E402
from verification.layout import inverse, targets  # noqa: E402

XY_LIMIT = 0.75  # мм
Z_LIMIT = 0.40  # мм
JOINT_TOLERANCE = 1e-5  # рад или м
SPEED = 60  # пиковая скорость XY, мм/с
FIELDS = ("time_s", "path", "phase", "point", "target_x_mm", "target_y_mm", "target_z_mm",
          "actual_x_mm", "actual_y_mm", "actual_z_mm", "xy_error_mm", "z_error_mm",
          "shoulder_rad", "elbow_rad", "lift_m", "shoulder_Nm", "elbow_Nm", "lift_N",
          "paper_contact", "forbidden_contacts", "joint_violations")


def waypoints(dt):
    ox, oy, oz = CONFIG["paper_origin_mm"]
    width, height = CONFIG["paper_size_mm"]
    up = CONFIG["travel_height_mm"]
    home = CONFIG["home_deg_mm"]
    current = np.array(tip_mm((math.radians(home[0]), math.radians(home[1]), home[2] / 1000)))

    def segment(end, kind, phase, duration, point=-1, curve=None):
        nonlocal current
        start = current
        end = np.array(end, dtype=float)
        count = math.ceil(duration / dt)
        for tick in range(1, count + 1):
            s = tick / count
            eased = s**3 * (10 + s * (-15 + 6 * s))
            xyz = start + eased * (end - start) if curve is None else curve(eased)
            yield kind, phase, point if tick == count else -1, xyz
        current = end

    def move(end, kind, phase):
        duration = max(.12, 1.875 * math.dist(current, end) / SPEED)
        if phase in ("lower", "raise"):
            duration = .30
        return segment(end, kind, phase, duration)

    for kind, group in itertools.groupby(targets(width, height), key=lambda t: t[0]):
        xy = [(ox + u, oy + v) for _, u, v in group]
        if kind == "grid":
            for index, (x, y) in enumerate(xy, 1):
                yield from move((x, y, up), kind, "travel")
                yield from move((x, y, oz), kind, "lower")
                yield from segment((x, y, oz), kind, "touch", .16, index)
                yield from move((x, y, up), kind, "raise")
            continue
        x, y = xy[0]
        yield from move((x, y, up), kind, "travel")
        yield from move((x, y, oz), kind, "lower")
        yield from segment((x, y, oz), kind, "touch", .12)
        if kind == "circle":
            cx, cy = ox + width / 2, oy + height / 2
            radius = x - cx

            def circle(s):
                angle = math.tau * s
                return np.array((cx + radius * math.cos(angle), cy + radius * math.sin(angle), oz))

            yield from segment((x, y, oz), kind, "draw", 1.875 * math.tau * radius / SPEED, curve=circle)
        else:
            # Поворот завершается в углу. Промежуточные точки лежат на той же прямой.
            for a, b, c in zip(xy, xy[1:], xy[2:]):
                if (b[0] - a[0]) * (c[1] - b[1]) != (b[1] - a[1]) * (c[0] - b[0]):
                    yield from move((*b, oz), kind, "draw")
            yield from move((*xy[-1], oz), kind, "draw")
        x, y = xy[-1]
        yield from segment((x, y, oz), kind, "touch", .12)
        yield from move((x, y, up), kind, "raise")


def contact_status(model, data, touch_allowed):
    forbidden = set()
    on_paper = False
    for contact in data.contact:
        pair = tuple(sorted(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom)
                            for geom in contact.geom))
        if pair == ("nib", "paper") and touch_allowed:
            on_paper = True
        else:
            forbidden.add("/".join(pair))
    return on_paper, forbidden


def detector_test(model):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    data.qpos[model.joint("lift").qposadr[0]] = -.006
    mujoco.mj_forward(model, data)
    _, forbidden = contact_status(model, data, False)
    if "nib/table" not in forbidden:
        raise RuntimeError(f"Проверочная поза не выявила касание наконечника со столом: {forbidden}")
    return sorted(forbidden)


def figure(path, traces, points):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    ox, oy, _ = CONFIG["paper_origin_mm"]
    w, h = CONFIG["paper_size_mm"]
    # При печати PDF в масштабе 100% один миллиметр на графике равен одному миллиметру на бумаге.
    pad = 22
    fig = plt.figure(figsize=((h + 2 * pad) / 25.4, (w + 2 * pad) / 25.4), facecolor="white")
    ax = fig.add_axes((0, 0, 1, 1), xlim=(-pad, h + pad), ylim=(-pad, w + pad), aspect="equal")
    ax.axis("off")
    ax.add_patch(Rectangle((0, 0), h, w, facecolor="#f7f6ef", edgecolor="#627080",
                           linewidth=.85, linestyle="--"))
    for kind, color in (("contour", "#1b4e85"), ("square", "#ba5929"), ("circle", "#197d70")):
        xyz = np.array(traces[kind])
        ax.plot(xyz[:, 1] - oy, xyz[:, 0] - ox, color=color, linewidth=1.35, label=kind)
    xy = np.array(points)
    ax.scatter(xy[:, 1] - oy, xy[:, 0] - ox, c="#202936", s=8, zorder=4)
    ax.text(0, w + 11, "SO-101  /  Измеренный след MuJoCo", fontsize=15, color="#172938", va="center")
    ax.text(0, -10, "210 × 297 мм  ·  Печать 100%  ·  Точки сетки, контур, квадрат и окружность",
            fontsize=8.5, color="#435568", va="center")
    fig.savefig(path)
    fig.savefig(path.with_suffix(".png"), dpi=120)
    plt.close(fig)


def run(output, view):
    model = mujoco.MjModel.from_xml_path(str(ROOT / "mujoco/scene.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    home = data.site("pen_tip").xpos.copy() * 1000
    if not np.allclose(home, tip_mm(data.qpos), atol=1e-7):
        raise RuntimeError("Стартовая поза MuJoCo расходится с прямой кинематикой")
    checkpoint = mujoco.MjData(model)
    checkpoint.qpos[:] = CHECKPOINT
    mujoco.mj_forward(model, checkpoint)
    measured_checkpoint = checkpoint.site("pen_tip").xpos * 1000
    if not np.allclose(measured_checkpoint, tip_mm(CHECKPOINT), atol=1e-7):
        raise RuntimeError("Контрольная поза MuJoCo расходится с прямой кинематикой")
    bad_pose = detector_test(model)
    dt = model.opt.timestep
    min_q, max_q = model.jnt_range.T
    static_lift_offset = model.body_mass[model.body("carriage").id] * 9.81 / model.actuator_gainprm[2, 0]
    draw_z = CONFIG["draw_command_mm"] + TIP_ZERO_MM
    output.mkdir(parents=True, exist_ok=True)
    traces = {key: [] for key in ("contour", "square", "circle")}
    points, rows, grid_results, measured, contacts, violations, stroke_gaps = [], [], {}, [], [], [], []
    min_seen, max_seen = data.qpos.copy(), data.qpos.copy()
    peak_effort = np.zeros(3)
    viewer_context = nullcontext()
    if view:
        from mujoco.viewer import launch_passive
        viewer_context = launch_passive(model, data)
    with viewer_context as viewer, (output / "trace.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        if viewer:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            viewer.cam.fixedcamid = model.camera("overview").id
        for step, (kind, phase, point, target) in enumerate(waypoints(dt)):
            start = time.monotonic()
            angles = inverse(*target[:2], CONFIG)
            if angles is None:
                raise RuntimeError(f"Обратная кинематика вне зоны: {target}")
            touching = phase in ("draw", "touch")
            command_z = target[2] + draw_z * max(0, 1 - target[2] / 3)**2
            data.ctrl[:] = (*map(math.radians, angles), (command_z - TIP_ZERO_MM) / 1000 + static_lift_offset)
            if np.any(data.ctrl < model.actuator_ctrlrange[:, 0]) or np.any(data.ctrl > model.actuator_ctrlrange[:, 1]):
                raise RuntimeError(f"Команда вне пределов: {data.ctrl}")
            mujoco.mj_step(model, data)
            mujoco.mj_forward(model, data)  # Обновляет координаты и контакты после интегрирования.
            xyz = data.site("pen_tip").xpos * 1000
            dx, dy, dz = xyz - target
            xy_error = math.hypot(dx, dy)
            # Касание может начаться в конце опускания и сохраняться на первых шагах подъёма.
            on_paper, forbidden = contact_status(model, data, phase != "travel")
            illegal_q = [name for name, q, lo, hi in zip(JOINTS, data.qpos, min_q, max_q)
                         if not lo - JOINT_TOLERANCE <= q <= hi + JOINT_TOLERANCE]
            min_seen = np.minimum(min_seen, data.qpos)
            max_seen = np.maximum(max_seen, data.qpos)
            peak_effort = np.maximum(peak_effort, np.abs(data.actuator_force))
            rows.append((kind, phase, xy_error, abs(dz)))
            if forbidden:
                contacts.append((round(data.time, 4), sorted(forbidden)))
            if illegal_q:
                violations.append((round(data.time, 4), illegal_q))
            if point > 0:
                found = xy_error <= XY_LIMIT and abs(dz) <= Z_LIMIT and on_paper
                grid_results[point] = bool(found)
                points.append(xyz)
            if touching:
                # Сводка точности включает штрихи и выдержки на бумаге, в том числе в узлах сетки.
                measured.append((kind, phase, xy_error, abs(dz), target.tolist()))
                if not on_paper:
                    stroke_gaps.append((round(data.time, 4), kind, phase))
            if kind != "grid" and phase == "draw":
                traces[kind].append(xyz)
            writer.writerow((f"{data.time:.4f}", kind, phase, point if point > 0 else "",
                             *(f"{value:.7f}" for value in (*target, *xyz, xy_error, dz, *data.qpos,
                                                           *data.actuator_force)),
                             int(on_paper), ";".join(sorted(forbidden)), ";".join(illegal_q)))
            if viewer:
                if not viewer.is_running():
                    raise RuntimeError("Окно закрыто до окончания демонстрации")
                if step % 10 == 0:
                    with viewer.lock():
                        if phase == "draw" and viewer.user_scn.ngeom < viewer.user_scn.maxgeom:
                            geom = viewer.user_scn.geoms[viewer.user_scn.ngeom]
                            dot = xyz / 1000
                            dot[2] = .0005
                            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, .00075),
                                                dot, np.eye(3).ravel(), np.array((.18, .10, .36, .95)))
                            viewer.user_scn.ngeom += 1
                    viewer.sync()
                time.sleep(max(0, dt - (time.monotonic() - start)))
    worst = max((row for row in measured if row[0] == "contour"), key=lambda row: row[2])
    global_xy = max(row[2] for row in measured)
    global_z = max(row[3] for row in measured)
    passed = (len(grid_results) == sum(grid_results.values()) == 35 and global_xy <= XY_LIMIT
              and global_z <= Z_LIMIT and not (contacts or violations or stroke_gaps))
    summary = {
        "passed": bool(passed), "mujoco": mujoco.__version__, "physics_steps": len(rows),
        "elapsed_sim_s": round(data.time, 3), "home_tip_mm": home.tolist(),
        "checkpoint_tip_mm": measured_checkpoint.tolist(),
        "grid_reached": sum(grid_results.values()), "grid_total": 35,
        "missed_grid_points": [i for i, hit in grid_results.items() if not hit],
        "drawing_limits_mm": {"xy": XY_LIMIT, "z": Z_LIMIT},
        "drawing_max_xy_mm": global_xy, "drawing_rms_xy_mm": math.sqrt(np.mean([r[2]**2 for r in measured])),
        "drawing_max_abs_z_mm": global_z,
        "worst_contour_xy": {"error_mm": worst[2], "target_mm": worst[4]},
        "all_phases_max_xy_mm": max(row[2] for row in rows),
        "all_phases_max_abs_z_mm": max(row[3] for row in rows),
        "forbidden_contact_steps": len(contacts), "first_forbidden_contacts": contacts[:10],
        "joint_limit_violation_steps": len(violations), "first_joint_violations": violations[:10],
        "missing_contact_steps": len(stroke_gaps), "first_stroke_gaps": stroke_gaps[:10],
        "observed_joint_ranges_rad_rad_m": list(zip(min_seen.tolist(), max_seen.tolist())),
        "peak_effort_Nm_Nm_N": peak_effort.tolist(), "collision_detector_negative_test": bad_pose,
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    figure(output / "drawing.pdf", traces, points)
    print(json.dumps(summary, indent=2))
    return 0 if passed else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "results/mujoco")
    parser.add_argument("--view", action="store_true")
    args = parser.parse_args()
    raise SystemExit(run(args.output, args.view))
