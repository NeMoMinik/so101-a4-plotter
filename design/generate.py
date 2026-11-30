"""Обновить MJCF, URDF и SDF по общей геометрии из model.py."""
import argparse
from xml.etree import ElementTree as ET

from model import CHILDREN, DAMPING, EFFORTS, HOME, JOINTS, LIMITS, ORIGINS, PARTS, ROOT, TIP, mass_properties, paper


def values(numbers):
    return " ".join(f"{n:.12g}" for n in numbers)


def metres(numbers):
    return values(n / 1000 for n in numbers)


def element(parent, tag, text=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    node.text = text
    return node


def save(root, path, check):
    ET.indent(root, space="  ")
    body = '<!-- Сгенерировано design/generate.py. -->\n' + ET.tostring(root, encoding="unicode") + "\n"
    target = ROOT / path
    if check:
        if not target.exists() or target.read_text(encoding="utf-8") != body:
            raise SystemExit(f"Файл устарел: {path}")
    else:
        target.write_text(body, encoding="utf-8")


def mj_geom(parent, part):
    size = tuple(x / 2 for x in part.size) if part.kind == "box" else part.size
    if part.kind == "cylinder":
        size = (size[0], size[1] / 2)
    element(parent, "geom", name=part.name, type=part.kind, pos=metres(part.center),
            size=metres(size), rgba=values(part.color), density=str(part.density),
            **({"solref": "0.004 1.5", "friction": "0.05 0.004 0.0001"} if part.name in ("nib", "paper") else {}))


def mjcf(check):
    root = ET.Element("mujoco", model="so101_a4_plotter")
    element(root, "compiler", angle="radian", autolimits="true")
    element(root, "option", timestep="0.002", integrator="implicitfast", cone="elliptic", iterations="60")
    defaults = element(root, "default")
    element(defaults, "geom", friction="0.22 0.004 0.0001", solref="0.006 1",
            solimp="0.95 0.99 0.001")
    world = element(root, "worldbody")
    base = element(world, "body", name="base")
    for part in PARTS["base"]:
        mj_geom(base, part)
    parent = base
    actuator = element(root, "actuator")
    for name, body, origin, limits, damping, effort, kp, kv in zip(
            JOINTS, CHILDREN, ORIGINS, LIMITS, DAMPING, EFFORTS, (400, 240, 1500), (3.2, 1.4, 4)):
        parent = element(parent, "body", name=body, pos=metres(origin))
        element(parent, "joint", name=name, type="slide" if name == "lift" else "hinge",
                axis="0 0 1", range=values(limits), damping=str(damping),
                armature="0.001" if name == "lift" else "0.006")
        for part in PARTS[body]:
            mj_geom(parent, part)
        element(actuator, "position", name=f"{name}_motor", joint=name, kp=str(kp), kv=str(kv),
                ctrlrange=values(limits), forcerange=values((-effort, effort)))
    element(parent, "site", name="pen_tip", pos=metres((0, 0, TIP)), size="0.0012",
            rgba=".87 .12 .28 .60")
    contact = element(root, "contact")
    # MuJoCo отбрасывает контакты между соседними подвижными телами без явных пар.
    for upstream, downstream in zip(PARTS, tuple(PARTS)[1:]):
        for a in PARTS[upstream]:
            for b in PARTS[downstream]:
                element(contact, "pair", geom1=a.name, geom2=b.name,
                        solref="0.006 1", solimp="0.95 0.99 0.001")
    keys = element(root, "keyframe")
    # Компенсация статического веса каретки для стартовой позы.
    lift_ctrl = HOME[2] + mass_properties(PARTS["carriage"])[0] * 9.81 / 1500
    element(keys, "key", name="home", qpos=values(HOME), ctrl=values((*HOME[:2], lift_ctrl)))
    save(root, "mujoco/robot.xml", check)

    scene = ET.Element("mujoco", model="a4_scene")
    element(scene, "include", file="robot.xml")
    element(scene, "statistic", center="0.15 0 0.03", extent="0.52")
    visual = element(scene, "visual")
    element(visual, "global", offwidth="1200", offheight="900", azimuth="135", elevation="-56")
    world = element(scene, "worldbody")
    element(world, "light", pos="0.1 -0.3 0.65", dir="0.1 0.4 -1", diffuse=".88 .88 .88")
    element(world, "camera", name="top", pos="0.14 0 0.64", xyaxes="1 0 0 0 1 0", fovy="43")
    element(world, "camera", name="overview", pos="0.52 -0.54 0.52",
            xyaxes="0.82 0.57 0 -0.35 0.49 0.80", fovy="36")
    element(world, "geom", name="table", type="plane", pos="0 0 -.002", size=".55 .45 .02",
            rgba=".20 .25 .31 1")
    mj_geom(world, paper())
    save(scene, "mujoco/scene.xml", check)


def urdf_shape(node, part):
    element(node, "origin", xyz=metres(part.center), rpy="0 0 0")
    geom = element(node, "geometry")
    if part.kind == "box":
        element(geom, "box", size=metres(part.size))
    else:
        measures = {"radius": values((part.size[0] / 1000,))}
        if part.kind == "cylinder":
            measures["length"] = values((part.size[1] / 1000,))
        element(geom, part.kind, **measures)


def urdf(check):
    root = ET.Element("robot", name="so101_a4")
    element(root, "link", name="world")
    for name, parts in PARTS.items():
        link = element(root, "link", name=name)
        mass, center, inertia = mass_properties(parts)
        inertial = element(link, "inertial")
        element(inertial, "origin", xyz=values(center), rpy="0 0 0")
        element(inertial, "mass", value=values((mass,)))
        element(inertial, "inertia", **{key: values((v,)) for key, v in inertia.items()})
        for part in parts:
            visual = element(link, "visual", name=part.name)
            urdf_shape(visual, part)
            material = element(visual, "material", name=f"{part.name}_color")
            element(material, "color", rgba=values(part.color))
            urdf_shape(element(link, "collision", name=part.name), part)
    tip = element(root, "link", name="pen_tip")
    sight = element(tip, "visual", name="tip_indicator")
    element(element(sight, "geometry"), "sphere", radius="0.0011")
    element(element(sight, "material", name="tip_pink"), "color", rgba=".9 .1 .4 1")

    def joint(name, kind, parent, child, origin):
        node = element(root, "joint", name=name, type=kind)
        element(node, "parent", link=parent)
        element(node, "child", link=child)
        element(node, "origin", xyz=metres(origin), rpy="0 0 0")
        return node

    joint("world_anchor", "fixed", "world", "base", (0, 0, 0))
    joint("tip_frame", "fixed", "carriage", "pen_tip", (0, 0, TIP))
    element(element(root, "gazebo", reference="tip_frame"), "preserveFixedJoint", "true")
    element(root, "gazebo", reference="pen_tip").append(ET.fromstring(
        '<selfCollide>false</selfCollide>'))
    # Небольшая масса сохраняет систему координат кончика отдельным звеном в Gazebo.
    inertia = element(tip, "inertial")
    element(inertia, "mass", value="0.00001")
    element(inertia, "inertia", ixx="1e-11", ixy="0", ixz="0", iyy="1e-11", iyz="0", izz="1e-11")
    plugins = element(root, "gazebo")
    for parent, child, name, origin, limits, damping, effort, speed, home in zip(
            PARTS, CHILDREN, JOINTS, ORIGINS, LIMITS, DAMPING, EFFORTS, (1.4, 1.4, .06), HOME):
        node = joint(name, "prismatic" if name == "lift" else "revolute", parent, child, origin)
        element(node, "axis", xyz="0 0 1")
        element(node, "limit", lower=values(limits[:1]), upper=values(limits[1:]),
                effort=str(effort), velocity=str(speed))
        element(node, "dynamics", damping=str(damping), friction="0")
        controller = element(plugins, "plugin", name="gz::sim::systems::JointPositionController",
                             filename="gz-sim-joint-position-controller-system")
        element(controller, "joint_name", name)
        element(controller, "topic", f"/model/so101_a4/joint/{name}/cmd_pos")
        element(controller, "initial_position", values((home,)))
        element(controller, "use_velocity_commands", "true")
        element(controller, "cmd_max", str(speed))
    element(plugins, "plugin", name="gz::sim::systems::JointStatePublisher",
            filename="gz-sim-joint-state-publisher-system")
    pose = element(plugins, "plugin", name="gz::sim::systems::PosePublisher",
                   filename="gz-sim-pose-publisher-system")
    element(pose, "publish_link_pose", "true")
    element(pose, "use_pose_vector_msg", "true")
    element(pose, "update_frequency", "20")
    save(root, "gazebo/robot.urdf", check)


def sdf(check):
    root = ET.Element("sdf", version="1.9")
    world = element(root, "world", name="a4")
    physics = element(world, "physics", name="step_2ms", type="ignored")
    element(physics, "max_step_size", "0.002")
    element(physics, "real_time_factor", "1.0")
    for library, name in (("physics", "Physics"), ("user-commands", "UserCommands"),
                          ("scene-broadcaster", "SceneBroadcaster")):
        element(world, "plugin", filename=f"gz-sim-{library}-system", name=f"gz::sim::systems::{name}")
    scene = element(world, "scene")
    element(scene, "ambient", ".56 .57 .61 1")
    element(scene, "background", ".18 .23 .30 1")
    element(scene, "grid", "false")
    sun = element(world, "light", type="directional", name="overhead")
    element(sun, "direction", ".1 .35 -1")
    element(sun, "diffuse", ".92 .93 .98 1")
    for name, center, dimensions, color in (
            ("table", (135, 0, -17), (850, 750, 30), (.20, .25, .31, 1)),
            ("paper", paper().center, paper().size, paper().color)):
        model = element(world, "model", name=name)
        element(model, "static", "true")
        element(model, "pose", metres(center) + " 0 0 0")
        link = element(model, "link", name="surface")
        for kind in ("collision", "visual"):
            node = element(link, kind, name=name)
            element(element(element(node, "geometry"), "box"), "size", metres(dimensions))
            if kind == "visual":
                material = element(node, "material")
                for property_name in ("ambient", "diffuse"):
                    element(material, property_name, values(color))
    save(root, "gazebo/a4.sdf", check)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    mjcf(args.check)
    urdf(args.check)
    sdf(args.check)
