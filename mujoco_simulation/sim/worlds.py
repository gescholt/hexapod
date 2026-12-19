"""Terrain scenes for the sim: things to walk on, over and around.

    uv run python sim/teleop.py --world playground     # drive around all of them
    uv run python sim/worlds.py --list                 # names and what is in each
    uv run python sim/worlds.py --world playground     # overhead render -> runs/world_playground.png

A world is the robot model (model/hexapod.xml, unchanged) plus geoms added to the world body
through MjSpec. Terrain collides with the feet like the floor does (contype 0, conaffinity 1),
and lives on body 0, so the head camera's robot mask leaves it alone.

Sizes are set against this robot: ~130 mm body height, ~250 mm foot circle, firmware step
height up to 50 mm. Most features sit at or below that; the posts and walls are for steering
around, not over. The robot starts at the origin facing +x, and every world keeps a clear
circle of WORLD_CLEAR around it.

Each builder returns a list of Feature records (what and where, top height) so tests and
demos can compare what the camera sees with the truth.
"""
from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

MODEL = ROOT / "model" / "hexapod.xml"
WORLD_CLEAR = 0.45          # m, clear radius around the start pose
PLAYGROUND_R = 1.3          # m, playground spokes start here (neighbours 45 deg apart must not overlap)
BOX, CYL, HF = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_HFIELD

# colours by kind, so the viewer and the RGB camera tell them apart
WOOD = [0.62, 0.46, 0.30, 1]
CONCRETE = [0.58, 0.58, 0.62, 1]
STONE = [0.45, 0.50, 0.44, 1]
RUBBLE = [0.52, 0.40, 0.36, 1]
POST = [0.30, 0.42, 0.62, 1]
SOIL = [0.48, 0.42, 0.33, 1]


@dataclass
class Feature:
    kind: str                 # box, ramp, cylinder, hfield
    name: str
    pos: tuple                # centre x, y (world), m
    size: tuple               # half sizes (box/ramp), (radius, half height) for cylinders
    top: float                # highest point above the floor, m
    yaw: float = 0.0          # rad


class _Builder:
    def __init__(self, spec: mujoco.MjSpec, origin=(0.0, 0.0), yaw: float = 0.0):
        self.spec, self.o, self.yaw = spec, np.asarray(origin, float), yaw
        self.features: list[Feature] = []
        self.n = 0

    def _world(self, x, y):
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        return self.o + np.array([c * x - s * y, s * x + c * y])

    def _name(self, stem):
        self.n += 1
        return f"{stem}_{self.n}"

    def box(self, stem, x, y, half, rgba, z0=0.0, yaw=0.0, pitch=0.0):
        """Box with local centre (x, y); bottom at z0 unless pitched (ramps set z directly)."""
        wx, wy = self._world(x, y)
        a = self.yaw + yaw
        quat = np.zeros(4)
        mujoco.mju_euler2Quat(quat, [0.0, pitch, a], "xyz")
        name = self._name(stem)
        self.spec.worldbody.add_geom(name=name, type=BOX, size=list(half), pos=[wx, wy, z0 + half[2]],
                                     quat=list(quat), contype=0, conaffinity=1, rgba=rgba)
        top = z0 + half[2] + abs(np.sin(pitch)) * half[0] + np.cos(pitch) * half[2]
        self.features.append(Feature("ramp" if pitch else "box", name, (wx, wy), tuple(half),
                                     float(top if pitch else z0 + 2 * half[2]), float(a)))

    def cylinder(self, stem, x, y, r, h, rgba):
        wx, wy = self._world(x, y)
        name = self._name(stem)
        self.spec.worldbody.add_geom(name=name, type=CYL, size=[r, h / 2, 0], pos=[wx, wy, h / 2],
                                     contype=0, conaffinity=1, rgba=rgba)
        self.features.append(Feature("cylinder", name, (wx, wy), (r, h / 2), h))


# ---------------------------------------------------------------- features (local frame: +x away from start)
def stairs(b: _Builder, x0=0.0, rise=0.025, tread=0.22, n=3, width=0.8, top_len=0.4):
    """n steps up, a landing, n steps down. Rise 25 mm default: half the firmware step height."""
    x = x0
    for i in range(1, n + 1):
        b.box("stair", x + tread / 2, 0, (tread / 2, width / 2, i * rise / 2), CONCRETE); x += tread
    b.box("landing", x + top_len / 2, 0, (top_len / 2, width / 2, n * rise / 2), CONCRETE); x += top_len
    for i in range(n, 0, -1):
        b.box("stair", x + tread / 2, 0, (tread / 2, width / 2, i * rise / 2), CONCRETE); x += tread
    return x


def ramp(b: _Builder, x0=0.0, height=0.05, slope_deg=8.0, width=0.7, top_len=0.4):
    """Ramp up, a platform, ramp down. The ramps are pitched thin boxes resting on the floor."""
    th = np.deg2rad(slope_deg)
    run = height / np.tan(th)
    hl, t = run / 2 / np.cos(th), 0.01            # half length along the slope, half thickness
    # centre so the top surface runs from (x0, 0) to (x0 + run, height)
    for sgn, xs in ((+1, x0), (-1, x0 + run + top_len + run)):
        cx = xs + sgn * run / 2 + np.sin(th) * t * sgn
        cz = height / 2 - np.cos(th) * t
        b.box("ramp", cx, 0, (hl, width / 2, t), WOOD, z0=cz - t, pitch=-sgn * th)
    b.box("platform", x0 + run + top_len / 2, 0, (top_len / 2, width / 2, height / 2), WOOD)
    return x0 + 2 * run + top_len


def stepping_stones(b: _Builder, rng, x0=0.0, nx=6, ny=6, pitch=0.13, gap=0.01, hmax=0.04, z_step=0.01):
    """A grid of square blocks with random heights 0..hmax (quantised): uneven ground with edges."""
    s = pitch - gap
    for i in range(nx):
        for j in range(ny):
            h = z_step * rng.integers(0, int(round(hmax / z_step)) + 1)
            if h <= 0:
                continue
            b.box("stone", x0 + (i + 0.5) * pitch, (j - (ny - 1) / 2) * pitch, (s / 2, s / 2, h / 2), STONE)
    return x0 + nx * pitch


def rubble(b: _Builder, rng, x0=0.0, length=1.0, width=1.0, n=45, hmin=0.008, hmax=0.03):
    """Loose-looking scattered small boxes at random yaw (fixed to the world)."""
    for _ in range(n):
        half = (rng.uniform(0.015, 0.05), rng.uniform(0.015, 0.05), rng.uniform(hmin, hmax) / 2)
        b.box("rubble", x0 + rng.uniform(0, length), rng.uniform(-width / 2, width / 2), half, RUBBLE,
              yaw=rng.uniform(0, np.pi))
    return x0 + length


def slats(b: _Builder, x0=0.0, n=5, spacing=0.18, height=0.015, width=0.8):
    """Low bars across the path (like cables or door sills), 15 mm default."""
    for i in range(n):
        b.box("slat", x0 + i * spacing, 0, (0.012, width / 2, height / 2), WOOD)
    return x0 + n * spacing


def posts(b: _Builder, rng, x0=0.0, n=4, spacing=0.45, offset=0.25, r=(0.03, 0.06), h=0.3):
    """Tall posts to steer around: a slalom (the robot is ~0.4 m across), not something to climb."""
    for k in range(n):
        y = (offset if k % 2 else -offset) + rng.uniform(-0.04, 0.04)
        b.cylinder("post", x0 + 0.2 + k * spacing, y, rng.uniform(*r), h, POST)
    return x0 + 0.2 + n * spacing


def wall(b: _Builder, x, y, length, yaw=0.0, height=0.25):
    """Wall of `length` across the local x axis (yaw 0), or along it (yaw pi/2)."""
    b.box("wall", x, y, (0.02, length / 2, height / 2), CONCRETE, yaw=yaw)


def corridor(b: _Builder, x0=0.0, length=1.4, half_width=0.42, baffle=0.3):
    """Walled corridor with a baffle from one side halfway along: steer round it."""
    wall(b, x0 + length / 2, half_width, length, yaw=np.pi / 2)
    wall(b, x0 + length / 2, -half_width, length, yaw=np.pi / 2)
    wall(b, x0 + length / 2, half_width - baffle / 2, baffle)
    return x0 + length


def rough(b: _Builder, rng, x0=0.0, size=1.0, amp=0.03, cell=0.02, smooth=4):
    """Smooth random bumps (heightfield) up to `amp`, tapered to the floor at the edges."""
    n = int(round(size / cell)) + 1
    z = rng.standard_normal((n, n))
    k = np.exp(-0.5 * (np.arange(-3 * smooth, 3 * smooth + 1) / smooth) ** 2)
    for ax in (0, 1):
        z = np.apply_along_axis(lambda v: np.convolve(v, k / k.sum(), mode="same"), ax, z)
    z = (z - z.min()) / np.ptp(z)
    u = np.linspace(0, 1, n)
    taper = np.minimum(1, 8 * np.minimum(u, 1 - u))
    z *= np.outer(taper, taper)
    name = b._name("rough")
    b.spec.add_hfield(name=name, size=[size / 2, size / 2, amp, 0.01], nrow=n, ncol=n,
                      userdata=z.astype(np.float32).ravel().tolist())
    wx, wy = b._world(x0 + size / 2, 0)
    b.spec.worldbody.add_geom(name=name, type=HF, hfieldname=name, pos=[wx, wy, 0], contype=0,
                              conaffinity=1, rgba=SOIL, quat=[np.cos(b.yaw / 2), 0, 0, np.sin(b.yaw / 2)])
    b.features.append(Feature("hfield", name, (wx, wy), (size / 2, size / 2, amp), float(amp * z.max()), b.yaw))
    return x0 + size


# ---------------------------------------------------------------- worlds
# (name, centre x, y, half sizes) in the world frame
OBSTACLES = [
    ("box", (0.75, 0.0), (0.10, 0.15, 0.025)),     # 50 mm tall
    ("step", (1.45, 0.0), (0.25, 0.60, 0.04)),     # 80 mm tall
]


def _obstacles(spec, rng):
    """The original camera test scene: a 50 mm box and an 80 mm step ahead (geom names as listed)."""
    feats = []
    for name, (x, y), half in OBSTACLES:
        spec.worldbody.add_geom(name=name, type=BOX, size=list(half), pos=[x, y, half[2]],
                                contype=0, conaffinity=1, rgba=WOOD)
        feats.append(Feature("box", name, (x, y), half, 2 * half[2]))
    return feats


def _lane(fn):
    """A single feature straight ahead of the start."""
    def build(spec, rng):
        b = _Builder(spec)
        fn(b, rng)
        return b.features
    return build


def _playground(spec, rng):
    """Everything, in spokes around a 1.3 m open circle: drive out along any heading.
    +x stairs, +y stepping stones, -x ramp, -y rubble; diagonals: slats (45), rough ground
    (135), a post slalom (225) and a walled corridor (315)."""
    r0 = PLAYGROUND_R
    spokes = [
        (0, lambda b: stairs(b, r0)),
        (90, lambda b: stepping_stones(b, rng, r0)),
        (180, lambda b: ramp(b, r0)),
        (270, lambda b: rubble(b, rng, r0)),
        (45, lambda b: slats(b, r0)),
        (135, lambda b: rough(b, rng, r0)),
        (225, lambda b: posts(b, rng, r0)),
        (315, lambda b: corridor(b, r0)),
    ]
    feats = []
    for deg, f in spokes:
        b = _Builder(spec, yaw=np.deg2rad(deg))
        b.n = len(feats)                      # unique geom names across spokes
        f(b)
        feats += b.features
    return feats


WORLDS = {
    "flat": (lambda spec, rng: [], "the bare floor"),
    "obstacles": (_obstacles, "50 mm box at 0.75 m and an 80 mm step at 1.45 m ahead (camera tests)"),
    "stairs": (_lane(lambda b, rng: stairs(b, WORLD_CLEAR)), "3 x 25 mm steps up, landing, 3 down, ahead"),
    "ramp": (_lane(lambda b, rng: ramp(b, WORLD_CLEAR)), "8 deg ramp to a 50 mm platform and down, ahead"),
    "stones": (_lane(lambda b, rng: stepping_stones(b, rng, WORLD_CLEAR)), "6 x 6 blocks, 0-40 mm, ahead"),
    "stones_hard": (_lane(lambda b, rng: stepping_stones(b, rng, WORLD_CLEAR, nx=7, ny=6, pitch=0.13, gap=0.035,
                                                         hmax=0.05)),
                    "7 x 6 blocks, 0-50 mm, 35 mm gaps a foot can drop into, ahead"),
    "rubble": (_lane(lambda b, rng: rubble(b, rng, WORLD_CLEAR)), "45 small boxes 8-30 mm, random yaw, ahead"),
    "slats": (_lane(lambda b, rng: slats(b, WORLD_CLEAR)), "5 low 15 mm bars across the path, ahead"),
    "rough": (_lane(lambda b, rng: rough(b, rng, WORLD_CLEAR)), "1.0 m heightfield patch, bumps up to 30 mm, ahead"),
    "posts": (_lane(lambda b, rng: posts(b, rng, WORLD_CLEAR)), "slalom of 4 posts 30 cm tall, ahead"),
    "corridor": (_lane(lambda b, rng: corridor(b, WORLD_CLEAR)), "0.84 m walled corridor with a baffle, ahead"),
    "playground": (_playground, "all of the above in spokes around a 1.3 m open circle"),
}


def build(world: str = "flat", seed: int = 0, model: Path = MODEL, edit=None) -> tuple[mujoco.MjModel, list[Feature]]:
    """Compile the robot plus a world. Random worlds are fixed by `seed`. `edit(spec)` runs
    before compiling (sim/scene.py stores model-variant settings that way)."""
    if world not in WORLDS:
        raise ValueError(f"unknown world {world!r}; choose from {', '.join(WORLDS)}")
    spec = mujoco.MjSpec.from_file(str(model))
    feats = WORLDS[world][0](spec, np.random.default_rng(seed))
    if edit is not None:
        edit(spec)
    return spec.compile(), feats


def terrain_model(world: str = "flat", seed: int = 0) -> tuple[mujoco.MjModel, list[Feature]]:
    """The world without the robot (floor plane + features): for ground-truth height queries."""
    spec = mujoco.MjSpec()
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.05])
    feats = WORLDS[world][0](spec, np.random.default_rng(seed))
    return spec.compile(), feats


def overhead(m: mujoco.MjModel, path: Path, extent: float) -> None:
    import cv2
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, 720, 1280)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0, 0, 0]
    cam.distance, cam.elevation, cam.azimuth = 2.0 * extent, -55, 200
    r.update_scene(d, camera=cam)
    cv2.imwrite(str(path), cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", default="playground", choices=list(WORLDS))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    if a.list:
        for k, (_, doc) in WORLDS.items():
            print(f"  {k:11s} {doc}")
        return
    m, feats = build(a.world, a.seed)
    kinds = {}
    for f in feats:
        kinds.setdefault(f.kind, []).append(f.top)
    print(f"{a.world}: {len(feats)} features, {m.ngeom} geoms")
    for k, tops in kinds.items():
        print(f"  {k:9s} x{len(tops):3d}, top {min(tops) * 1000:.0f}-{max(tops) * 1000:.0f} mm")
    extent = max([np.hypot(*f.pos) for f in feats] + [1.0])
    out = ROOT / "runs" / f"world_{a.world}.png"
    out.parent.mkdir(exist_ok=True)
    overhead(m, out, extent)
    print(f"wrote {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
