"""Generate model/hexapod.xml (MuJoCo MJCF) from the builder's URDF plus model/params.yaml.

    uv run python model/build_mjcf.py

The URDF (params source.urdf, a clone of github.com/vitormhenrique/hexapod) supplies the
link frames, joint axes, masses, inertias and visual meshes. This script adds what the
URDF lacks and the simulation needs:
  - a free-floating root "hub" at the body centre (our frame: x forward, y left, z up);
  - joint signs flipped where needed so q follows kinematics.py (q = 0 is servos centred);
  - joint limits, damping, armature and position actuators from params.servo;
  - collision primitives: foot spheres with touch sites, thin femur/tibia capsules, a hub
    box (the URDF's collision boxes are dropped; meshes are visual only);
  - payload (computer, battery, depth camera + "head" camera), floor, lights, cameras,
    IMU sensors and the "stand" keyframe.
It checks that the URDF's joint axes agree with params.yaml's geometry to 0.5 mm.

MuJoCo cannot read the URDF's .dae meshes, so they are converted to binary STL in
model/meshes/ (git-ignored, rebuilt when missing).
"""
from __future__ import annotations

import os
import re
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hexapod.kinematics import Geometry, body_ik, leg_fk, leg_to_body, stance_feet  # noqa: E402

HERE = Path(__file__).resolve().parent
MESHES = HERE / "meshes"
FRONT_RGBA = [0.95, 0.45, 0.10, 1]   # front legs and heading arrow
JOINTS = ("coxa", "femur", "tibia")  # URDF joint names: leg_<n>_<joint>_joint
TOL = 5e-4                           # m, URDF vs params agreement


# --------------------------------------------------------------------------- meshes
def dae_to_stl(src: Path, dst: Path) -> None:
    """Convert a single-mesh Collada file (Fusion exporter: one <triangles>, metres) to STL."""
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    root = ET.parse(src).getroot()
    unit = root.find("c:asset/c:unit", ns)
    scale = float(unit.get("meter")) if unit is not None else 1.0
    tris = []
    for mesh in root.iterfind(".//c:mesh", ns):
        srcs = {s.get("id"): s for s in mesh.iterfind("c:source", ns)}
        verts = mesh.find("c:vertices", ns)
        pos_id = verts.find("c:input[@semantic='POSITION']", ns).get("source")[1:]
        pos = np.array(srcs[pos_id].find("c:float_array", ns).text.split(), float).reshape(-1, 3) * scale
        for t in mesh.iterfind("c:triangles", ns):
            inputs = t.findall("c:input", ns)
            stride = max(int(i.get("offset")) for i in inputs) + 1
            voff = next(int(i.get("offset")) for i in inputs if i.get("semantic") == "VERTEX")
            idx = np.array(t.find("c:p", ns).text.split(), int).reshape(-1, stride)[:, voff]
            tris.append(pos[idx.reshape(-1, 3)])
        if mesh.find("c:polylist", ns) is not None:
            raise ValueError(f"{src.name}: polylist meshes not supported")
    tri = np.concatenate(tris).astype(np.float32)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with dst.open("wb") as fh:
        fh.write(b"HexNav mesh converted from " + src.name.encode()[:40] + b"\0" * 80)
        fh.seek(80)
        fh.write(struct.pack("<I", len(tri)))
        fh.write(rec.tobytes())


def urdf_path(p: dict) -> Path:
    path = Path(os.environ.get("HEXNAV_URDF", p["source"]["urdf"]))
    path = path if path.is_absolute() else (ROOT / path).resolve()
    if not path.exists():
        raise SystemExit(f"URDF not found: {path} (set HEXNAV_URDF)")
    return path


def prepare_urdf(urdf: Path, root_xyz=None, root_yaw=0.0) -> str:
    """URDF text for MuJoCo: visuals as STL from the cache, no collision boxes, and (when
    root_xyz is given) a floating root link "hub" placed at the body centre."""
    txt = urdf.read_text()
    MESHES.mkdir(exist_ok=True)
    mesh_dir = urdf.parent.parent / "meshes"
    for m in sorted(set(re.findall(r'filename="package://[^"]*/([^/"]+)\.dae"', txt))):
        dst = MESHES / f"{m}.stl"
        if not dst.exists():
            dae_to_stl(next(mesh_dir.rglob(f"{m}.dae")), dst)
    txt = re.sub(r"<collision>.*?</collision>", "", txt, flags=re.S)
    txt = re.sub(r'filename="package://[^"]*/([^/"]+)\.dae"', r'filename="\1.stl"', txt)
    ext = (f'<mujoco><compiler meshdir="{MESHES}" discardvisual="false" fusestatic="true" '
           f'strippath="true" balanceinertia="true"/></mujoco>')
    if root_xyz is not None:
        ext += f"""
  <link name="world"/>
  <joint name="root" type="floating"><parent link="world"/><child link="hub"/></joint>
  <link name="hub"/>
  <joint name="hub_to_base" type="fixed"><parent link="hub"/><child link="base_link"/>
    <origin xyz="{' '.join(f'{v:.9g}' for v in root_xyz)}" rpy="0 0 {root_yaw:.12g}"/></joint>"""
    return re.sub(r"(<robot[^>]*>)", lambda mt: mt.group(1) + "\n  " + ext, txt, count=1)


# --------------------------------------------------------------------------- frames
def find_body_frame(urdf: Path, g: Geometry) -> tuple[np.ndarray, float]:
    """Pose of URDF base_link in our body frame: (xyz, yaw), from the joint anchors."""
    m = mujoco.MjModel.from_xml_string(prepare_urdf(urdf))
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)

    def anchor(i, j):
        return d.xanchor[m.joint(f"{g.names[i]}_{j}_joint").id].copy()

    coxa = np.array([anchor(i, "coxa")[:2] for i in range(g.n_legs)])
    centre = coxa.mean(axis=0)
    z0 = np.mean([anchor(i, "femur")[2] for i in range(g.n_legs)])
    # yaw that maps (coxa - centre) onto params mount_xy, least squares
    a, b = coxa - centre, g.mount_xy
    yaw = np.arctan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a * b))
    c, s = np.cos(yaw), np.sin(yaw)
    mapped = a @ np.array([[c, s], [-s, c]])
    err = np.abs(mapped - b).max()
    assert err < TOL, f"URDF coxa axes differ from params layout by {err * 1000:.2f} mm (wrong leg order or mirror?)"
    xyz = -np.array([c * centre[0] - s * centre[1], s * centre[0] + c * centre[1], z0])
    return xyz, float(yaw)


def build(params_path: Path = HERE / "params.yaml") -> str:
    p = yaml.safe_load(params_path.read_text())
    g = Geometry.load(params_path)
    sv, leg, st, pay = p["servo"], p["leg"], p["stance"], p["payload"]
    fr, lr = leg["foot_radius"], leg["link_radius"]
    assert fr > lr["tibia"], "foot sphere must exceed the tibia capsule or the shins take the contact"
    urdf = urdf_path(p)
    xyz, yaw = find_body_frame(urdf, g)

    spec = mujoco.MjSpec.from_string(prepare_urdf(urdf, xyz, yaw))
    spec.modelname = "hexnav"
    spec.compiler.degree = False
    spec.compiler.autolimits = True
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    hub = spec.body("hub")
    names = [[f"{n}_{j}_joint" for j in JOINTS] for n in g.names]

    # ---- joint signs: flip axes so +q matches kinematics.py
    m = spec.compile()
    d = mujoco.MjData(m)
    tip_world = np.array([leg_to_body(g, i, leg_fk(g, np.zeros(3))) for i in range(g.n_legs)])
    tibia_body = [int(m.joint(names[i][2]).bodyid[0]) for i in range(g.n_legs)]

    def tips(qadr_val=None):
        d.qpos[:] = m.qpos0
        if qadr_val:
            d.qpos[qadr_val[0]] += qadr_val[1]
        mujoco.mj_kinematics(m, d)
        return d

    d = tips()
    tip_local = []
    for i in range(g.n_legs):
        b = tibia_body[i]
        R, x0 = d.xmat[b].reshape(3, 3), d.xpos[b]
        tip_local.append(R.T @ (tip_world[i] - x0))
        knee = d.xanchor[m.joint(names[i][2]).id]
        want = leg_to_body(g, i, np.array([g.coxa + leg["femur"][0], 0.0, leg["femur"][1]]))
        # the anchor is any point on the knee axis: compare in the leg's radial/vertical plane
        phi = np.deg2rad(g.mount_deg[i])
        dirv = np.array([np.cos(phi), np.sin(phi), 0.0])
        err = abs((knee - want) @ dirv) + abs(knee[2] - want[2])
        assert err < TOL, f"leg {i + 1} knee axis off by {err * 1000:.2f} mm from params"
    eps = 1e-3
    for i in range(g.n_legs):
        for k, jn in enumerate(names[i]):
            jid = int(m.joint(jn).id)
            dq = np.zeros(3)
            dq[k] = eps
            want = leg_to_body(g, i, leg_fk(g, dq)) - tip_world[i]
            dd = tips((m.jnt_qposadr[jid], eps))
            b = tibia_body[i]
            got = dd.xmat[b].reshape(3, 3) @ tip_local[i] + dd.xpos[b] - tip_world[i]
            if got @ want < 0:
                spec.joint(jn).axis = -np.asarray(spec.joint(jn).axis)

    # ---- joints and actuators
    lim = {j: np.deg2rad(p["joint_limits_deg"][k]) for j, k in zip(JOINTS, ("coxa", "femur", "knee"))}
    for i in range(g.n_legs):
        for j, jn in zip(JOINTS, names[i]):
            jt = spec.joint(jn)
            jt.range = lim[j]
            jt.limited = mujoco.mjtLimited.mjLIMITED_TRUE
            jt.damping = [sv["damping"], 0, 0]
            jt.armature = sv["armature"]
            a = spec.add_actuator(name=jn.removesuffix("_joint"), target=jn,
                                  trntype=mujoco.mjtTrn.mjTRN_JOINT)
            a.set_to_position(kp=sv["kp"])
            a.ctrlrange = lim[j]
            a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
            a.forcerange = [-sv["torque_limit"], sv["torque_limit"]]
            a.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE

    # ---- visual meshes: no contact, recoloured
    front = {i for i in range(g.n_legs) if abs(((g.mount_deg[i] + 180) % 360) - 180) < 60}
    for geom in spec.geoms:
        mesh = geom.meshname
        geom.contype = geom.conaffinity = 0
        geom.group = 1
        geom.density = 0
        mt = re.match(r"leg_(\d)_(mx28_)?(coxa|femur|tibia)", mesh)
        if "mx28" in mesh:
            geom.rgba = [0.06, 0.06, 0.07, 1]
        elif mt and int(mt.group(1)) - 1 in front and mt.group(3) in ("femur", "tibia"):
            geom.rgba = FRONT_RGBA
        elif mt:
            geom.rgba = [0.72, 0.72, 0.74, 1]
        else:
            geom.rgba = [0.18, 0.22, 0.30, 1]
    for mesh in spec.meshes:
        mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL

    friction = [p["contact"]["friction"], 0.01, 0.001]

    def collider(body, **kw):
        args = dict(contype=1, conaffinity=0, group=3, mass=0, friction=friction, rgba=[0.3, 0.3, 0.3, 1])
        args.update(kw)
        return body.add_geom(**args)

    # ---- per-leg collision primitives and foot sites (in each body's local frame at q = 0)
    d = tips()
    for i in range(g.n_legs):
        tib = spec.body(m.body(tibia_body[i]).name)
        fem_id = int(m.joint(names[i][1]).bodyid[0])
        fem = spec.body(m.body(fem_id).name)

        def local(b, pw):
            return d.xmat[b].reshape(3, 3).T @ (pw - d.xpos[b])

        knee_w = leg_to_body(g, i, np.array([g.coxa + leg["femur"][0], 0, leg["femur"][1]]))
        femax_w = leg_to_body(g, i, np.array([g.coxa, 0, 0]))
        tip = tip_world[i]
        u = (knee_w - tip) / np.linalg.norm(knee_w - tip)
        centre = tip + fr * u                    # sphere touches the tip when the tibia is vertical
        b = tibia_body[i]
        collider(tib, name=f"foot{i}", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[fr, 0, 0],
                 pos=local(b, centre), group=0, rgba=[0.25, 0.25, 0.25, 1])
        tib.add_site(name=f"foot{i}", pos=local(b, tip), size=[1.6 * fr, 0, 0], rgba=[0.9, 0.2, 0.2, 0.25])
        collider(tib, type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[lr["tibia"], 0, 0],
                 fromto=[*local(b, knee_w), *local(b, centre + 0.5 * fr * u)])
        collider(fem, type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[lr["femur"], 0, 0],
                 fromto=[*local(fem_id, femax_w), *local(fem_id, knee_w)])

    # ---- hub: collision box, payload, heading arrow, cameras, IMU. Payload items are child
    # bodies: the hub has an explicit URDF inertia, so masses of geoms on it would be ignored.
    plate = np.array([0.253, 0.153, 0.033])      # base plate footprint x plate stack (CAD bbox)
    collider(hub, name="body", type=mujoco.mjtGeom.mjGEOM_BOX, size=plate / 2)
    top = plate[2] / 2                           # top plate surface
    pc, bat, cam = pay["computer"], pay["battery"], pay["camera"]
    hub.add_body(name="computer").add_geom(name="computer", type=mujoco.mjtGeom.mjGEOM_BOX, size=np.array(pc["size"]) / 2,
                 pos=[0, 0, top + pc["size"][2] / 2], mass=pc["mass"], rgba=[0.12, 0.35, 0.12, 1],
                 contype=1, conaffinity=0, friction=friction)
    hub.add_body(name="battery").add_geom(name="battery", type=mujoco.mjtGeom.mjGEOM_BOX, size=np.array(bat["size"]) / 2,
                 pos=[0, 0, -top - bat["size"][2] / 2], mass=bat["mass"], rgba=[0.15, 0.15, 0.45, 1],
                 contype=1, conaffinity=0, friction=friction)
    pitch = np.deg2rad(cam["mount"]["pitch_down_deg"])
    cx, cz = cam["mount"]["x"], cam["mount"]["z"]
    hub.add_body(name="depth_cam").add_geom(name="depth_cam", type=mujoco.mjtGeom.mjGEOM_BOX,
                 size=[cam["size"][1] / 2, cam["size"][0] / 2, cam["size"][2] / 2],
                 pos=[cx, 0, cz], euler=[0, pitch, 0], mass=cam["mass"], rgba=[0.6, 0.6, 0.62, 1],
                 contype=1, conaffinity=0, friction=friction)
    # MuJoCo cameras look along -z with +y up: x_cam = robot right, y_cam = up tilted forward
    c = hub.add_camera(name="head", fovy=cam["fovy_deg"], resolution=cam["resolution"],
                       pos=[cx + np.cos(pitch) * (cam["size"][1] / 2 + 0.002), 0,
                            cz - np.sin(pitch) * (cam["size"][1] / 2 + 0.002)])
    c.alt.type = mujoco.mjtOrientation.mjORIENTATION_XYAXES
    c.alt.xyaxes = [0, -1, 0, np.sin(pitch), 0, np.cos(pitch)]
    R = plate[1] / 2
    tri = [(0.75 * R, 0), (-0.25 * R, 0.4 * R), (-0.25 * R, -0.4 * R)]
    spec.add_mesh(name="heading", uservert=[c_ for z in (0.0, 0.004) for (x, y) in tri for c_ in (x, y, z)])
    hub.add_geom(name="heading", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="heading",
                 pos=[0, 0, top + pc["size"][2] + 0.001], contype=0, conaffinity=0, mass=0, rgba=FRONT_RGBA)
    hub.add_site(name="imu", size=[0.01, 0, 0])

    # ---- world
    span = float(np.mean(np.linalg.norm(stance_feet(g, st["foot_reach"], 0)[:, :2], axis=1)))
    spec.add_texture(name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, width=512, height=512,
                     rgb1=[0.72, 0.72, 0.70], rgb2=[0.66, 0.66, 0.64])
    mat = spec.add_material(name="floor", texrepeat=[16, 16], reflectance=0, emission=0.35)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"
    wb = spec.worldbody
    wb.add_light(type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, pos=[0, 0, 3], dir=[-0.3, 0.3, -1],
                 diffuse=[0.8, 0.8, 0.8], castshadow=False)   # shadows wash the floor white in MuJoCo 4.1 here
    wb.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.05], material="floor",
                contype=0, conaffinity=1, friction=friction)
    for name, pos in (("side", [2.7 * span, -2.0 * span, 1.15 * span]),
                      ("overhead", [1.07 * span, -1.25 * span, 3.0 * span])):
        wb.add_camera(name=name, mode=mujoco.mjtCamLight.mjCAMLIGHT_TARGETBODY, targetbody="hub", pos=pos)
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720
    spec.visual.headlight.ambient = [0.45] * 3
    spec.visual.headlight.diffuse = [0.5] * 3
    spec.visual.headlight.specular = [0.1] * 3

    # ---- sensors
    spec.add_sensor(name="body_quat", type=mujoco.mjtSensor.mjSENS_FRAMEQUAT,
                    objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu")
    spec.add_sensor(name="body_gyro", type=mujoco.mjtSensor.mjSENS_GYRO,
                    objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu")
    spec.add_sensor(name="body_acc", type=mujoco.mjtSensor.mjSENS_ACCELEROMETER,
                    objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu")
    for i in range(g.n_legs):
        spec.add_sensor(name=f"foot{i}_touch", type=mujoco.mjtSensor.mjSENS_TOUCH,
                        objtype=mujoco.mjtObj.mjOBJ_SITE, objname=f"foot{i}")

    # ---- standing keyframe: firmware home stance, foot spheres resting on the floor
    q_stand = body_ik(g, stance_feet(g, st["foot_reach"], st["body_height"]))
    hub.pos = [0, 0, st["body_height"]]
    spec.add_key(name="stand", qpos=[0, 0, st["body_height"], 1, 0, 0, 0, *q_stand.ravel()],
                 ctrl=q_stand.ravel())

    # the robot's friction holds on any surface: a contact takes the larger friction of its two
    # geoms unless one has the higher priority (world and terrain geoms have contype 0)
    for g in spec.geoms:
        if g.contype:
            g.priority = 1
    # servo chain for sim/servo.py ServoIO: bus write rate, goal-to-action delay, gear play
    sv = p["servo"]
    spec.add_numeric(name="servo_io", data=[float(sv["bus_hz"]), float(sv["delay"]),
                                            float(np.deg2rad(sv["backlash_deg"])),
                                            float(sv["profile_velocity"]), float(sv["profile_accel"])])
    spec.compile()                               # fail here rather than at load time
    src = p["source"]
    head = (f"<!-- GENERATED by model/build_mjcf.py from {src['repo']} ({src['commit']}) URDF and "
            f"model/params.yaml. Do not edit by hand. -->\n")
    xml = spec.to_xml()
    # mesh paths relative to model/hexapod.xml, so the file works from any checkout
    xml = re.sub(r'meshdir="[^"]*"', 'meshdir="meshes"', xml, count=1)
    return head + xml


if __name__ == "__main__":
    out = HERE / "hexapod.xml"
    out.write_text(build())
    m = mujoco.MjModel.from_xml_path(str(out))
    print(f"wrote {out.relative_to(ROOT)}: {m.nbody} bodies, {m.njnt} joints, {m.nu} actuators, "
          f"mass {m.body_subtreemass[1]:.2f} kg")
