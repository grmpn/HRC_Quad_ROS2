"""Import the full URDF with MuJoCo and add the passive knee springs.

Run with the repository's .venv/bin/python. Regenerates quadruped.xml and the
chassis OBJ; scene.xml and the source URDF/meshes are kept separately.
"""

from pathlib import Path
import os
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


HERE = Path(__file__).resolve().parent
ROS_SRC = HERE.parents[1]
URDF = ROS_SRC / "body_full_assembly/urdf/body_full_assembly.urdf"

# McMaster 3630N382, from sim_ws/src/leg_assembly/mujoco/leg_test.py.
SPRING_RATE = 1.1 * 4.448222 * 1000  # N/m
SPRING_PRELOAD = 13.87 * 4.448222  # N
SPRING_FREE_LENGTH = 0.0814  # m
SPRING_REST_LENGTH = SPRING_FREE_LENGTH - SPRING_PRELOAD / SPRING_RATE
FOOT_CLEARANCE = 0.02  # m above the scene's z=0 floor
HIP_KP = 30.0  # N*m/rad, starting gains from the single-leg experiment
HIP_KV = 1.0  # N*m*s/rad


def convert_chassis_mesh(source):
    """Write a lossless OBJ to bypass MuJoCo's 200,000-face binary STL limit."""
    dtype = np.dtype([
        ("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2"),
    ])
    raw = source.read_bytes()
    count = int.from_bytes(raw[80:84], "little")
    if len(raw) != 84 + 50 * count:
        raise ValueError(f"Expected a binary STL: {source}")
    triangles = np.frombuffer(raw, dtype=dtype, offset=84)
    vertices, indices = np.unique(
        triangles["vertices"].reshape(-1, 3), axis=0, return_inverse=True,
    )
    target = HERE / "assets/base_link.obj"
    target.parent.mkdir(exist_ok=True)
    with target.open("w") as stream:
        np.savetxt(stream, vertices, fmt="v %.9g %.9g %.9g")
        np.savetxt(stream, indices.reshape(-1, 3) + 1, fmt="f %d %d %d")
    return target


def import_urdf():
    """Resolve ROS mesh paths and retain the URDF's bodies, visuals, and inertias."""
    root = ET.parse(URDF).getroot()
    chassis = convert_chassis_mesh(URDF.parent.parent / "meshes/base_link.STL")
    for mesh in root.iter("mesh"):
        path = ROS_SRC / mesh.get("filename").removeprefix("package://")
        mesh.set("filename", str(chassis if path.name == "base_link.STL" else path))
    extension = ET.SubElement(root, "mujoco")
    ET.SubElement(extension, "compiler", discardvisual="false", fusestatic="false",
                  strippath="false", inertiafromgeom="false")
    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))


def add_leg_dynamics(spec, leg):
    """Map the single-leg spring into the full URDF's mirrored link frames."""
    prefix = f"Leg_{leg}"
    quad = spec.body(f"{prefix}_Quad")
    shin = spec.body(f"{prefix}_Shin")
    knee = spec.joint(f"{prefix}_Knee")
    hip = spec.joint(f"{prefix}_Hip")

    # The spring is opposite the foot's x offset. Both anchors share a plane;
    # the mirrored shins have an extra -1 mm knee offset along local z.
    side = 1 if leg in (1, 2) else -1
    bottom = np.array([-side * 0.05, 0.0436, 0.00725])
    top = bottom + shin.pos + [0, SPRING_FREE_LENGTH, 0]
    for body, suffix, pos in ((quad, "top", top), (shin, "bottom", bottom)):
        body.add_site(name=f"{prefix}_spring_{suffix}", pos=pos, size=[0.003, 0, 0],
                      rgba=[1, 0.5, 0, 1])
    spring = spec.add_tendon(
        name=f"{prefix}_spring", stiffness=SPRING_RATE,
        springlength=[0, SPRING_REST_LENGTH], damping=0.05,
        width=0.002, rgba=[1, 0.5, 0, 1],
    )
    spring.wrap_site(f"{prefix}_spring_top")
    spring.wrap_site(f"{prefix}_spring_bottom")

    # Keep the imported URDF limits, including each mirrored joint's signs.
    knee.damping = 0.005
    knee.solref_limit = [0.005, 1]
    hip.damping = 0.01
    hip.armature = 0.0045
    motor = spec.add_actuator(
        name=f"{prefix}_hip_motor", target=hip.name,
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
        ctrllimited=True, ctrlrange=hip.range,
        forcelimited=True, forcerange=hip.actfrcrange,
    )
    motor.set_to_position(kp=HIP_KP, kv=HIP_KV)
    foot = spec.geom(f"{prefix}_Shin_foot_collision")
    # Provisional dry rubber-on-wood friction; keep floor friction in scene.xml aligned.
    foot.friction = [0.9, 0.005, 0.0001]
    foot.solref = [0.01, 0.7]


def main():
    """Generate a floating quadruped MJCF with portable mesh references."""
    spec = import_urdf()
    spec.option.timestep = 0.0005
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    base = spec.body("base_link")
    base.add_freejoint(name="root")
    for leg in range(1, 5):
        add_leg_dynamics(spec, leg)
    # Keep collision geometry available in viewer group 3, without double visuals.
    for geom in spec.geoms:
        if geom.contype or geom.conaffinity:
            geom.group = 3
            geom.rgba[3] = 0

    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    feet = [model.geom(f"Leg_{leg}_Shin_foot_collision").id for leg in range(1, 5)]
    lowest = min(data.geom_xpos[i, 2] - model.geom_size[i, 0] for i in feet)
    base.pos[2] += FOOT_CLEARANCE - lowest
    # Zero hip targets hold the assembly stance; knees settle against their stops.
    spec.add_key(name="stand", ctrl=[0, 0, 0, 0])

    # Export via MuJoCo, then make paths relative to this experiment directory.
    output = ET.fromstring(spec.to_xml())
    output.insert(0, ET.Comment(" Generated by convert.py; edit it to regenerate model changes. "))
    # MuJoCo's XML writer rounds floats; retain exact joint and target bounds.
    for joint in output.findall(".//joint[@range]"):
        joint.set("range", " ".join(str(v) for v in spec.joint(joint.get("name")).range))
    for motor in output.findall("actuator/*[@ctrlrange]"):
        motor.set("ctrlrange", " ".join(
            str(v) for v in spec.actuator(motor.get("name")).ctrlrange))
    for mesh in output.findall("asset/mesh"):
        mesh.set("file", os.path.relpath(mesh.get("file"), HERE))
    ET.indent(output, space="  ")
    target = HERE / "quadruped.xml"
    ET.ElementTree(output).write(target, encoding="unicode")
    with target.open("a") as stream:
        stream.write("\n")
    scene = mujoco.MjModel.from_xml_path(str(HERE / "scene.xml"))
    print(f"Wrote {target.relative_to(HERE.parents[1])}")
    print(f"Scene: {scene.nv} DOFs, {scene.nu} hip servos, {scene.ntendon} springs; "
          f"mass {scene.body_mass.sum():.6f} kg")


if __name__ == "__main__":
    main()
