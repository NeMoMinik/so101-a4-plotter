"""Загрузить сцену MuJoCo, проверить отдельные приводы или открыть окно."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np


def exercise(model, data):
    report = []
    start = data.qpos.copy()
    compensation = data.ctrl.copy() - start
    for name, offset in (("shoulder", -.45), ("elbow", -.35), ("lift", -.010)):
        index = model.joint(name).qposadr[0]
        control = start.copy()
        control[index] += offset
        for fraction in np.linspace(0, 1, 501)[1:]:
            blend = fraction**3 * (10 + fraction * (-15 + 6 * fraction))
            data.ctrl[:] = start + blend * (control - start) + compensation
            mujoco.mj_step(model, data)
            mujoco.mj_forward(model, data)
            if data.ncon or np.any(data.qpos < model.jnt_range[:, 0]) or np.any(data.qpos > model.jnt_range[:, 1]):
                raise RuntimeError(f"{name}: контакт или нарушение пределов при пробном движении")
        for _ in range(150):
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        if not np.allclose(data.qpos, control, atol=1e-4, rtol=0):
            raise RuntimeError(f"{name}: измеренное положение {data.qpos} расходится с целью {control}")
        report.append({"joint": name, "q_command_rad_rad_m": control.tolist(),
                       "q_measured_rad_rad_m": data.qpos.tolist(),
                       "tip_mm": (1000 * data.site("pen_tip").xpos).tolist()})
        start = control
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="store_true")
    parser.add_argument("--exercise", type=Path, metavar="JSON", help="проверить три привода и сохранить измерения")
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    print("Стартовая позиция pen_tip, м:", data.site("pen_tip").xpos.copy())
    if args.exercise:
        result = json.dumps(exercise(model, data), indent=2) + "\n"
        args.exercise.parent.mkdir(parents=True, exist_ok=True)
        args.exercise.write_text(result, encoding="utf-8")
        print(result)
    if args.view:
        from mujoco.viewer import launch
        launch(model, data)


if __name__ == "__main__":
    main()
