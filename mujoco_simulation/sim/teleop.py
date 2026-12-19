"""Drive the simulated hexapod in the MuJoCo viewer with a gamepad or the keyboard.

    uv run python sim/teleop.py                  # viewer window; gamepad if one is plugged in
    uv run python sim/teleop.py --headless --video   # scripted drive, writes runs/teleop_demo.mp4
    uv run python sim/teleop.py --world stairs   # other terrain (sim/worlds.py --list); default playground
    uv run python sim/teleop.py --controller odom_imu --world stones   # step executor + camera footholds

--controller picks what drives the legs: blind (default; the teleop gait, open loop) or
one of the foothold controllers (sim/footholds.py): contact (step executor landing on the
foot sensors, default footholds), planned (footholds from the true terrain), camera (from
the head camera's map, true pose), odom (camera map with the robot's own leg-odometry
pose) or odom_imu (odom plus roll and pitch from an IMU). The foothold controllers keep a
fixed rhythm (they step even when stopped), cap speed at 0.1 m/s, and keep their own body
height. On screen with them: green spheres = swing targets from the planner, yellow =
default footholds; dots = the map the planner uses, coloured by height (blue 0, red 60 mm),
drawn where the robot believes they are; magenta = the pose estimate (odom modes).

The default world is the playground: an open circle with terrain on spokes around it
(stairs ahead, stepping stones left, ramp behind, rubble right; slats, rough ground, a post
slalom and a walled corridor on the diagonals).

Gamepad (any pad SDL recognises: Xbox, PlayStation, 8BitDo, ...; plug in any time):
  left stick        walk (forward/back, strafe left/right)
  right stick X     turn
  D-pad up/down     raise / lower body
  A / Cross         stop (zero command)
  Start / Options   reset robot to standing
  hold LB / L1      slow mode (40%)

Keyboard (click the viewer window first). Directions are relative to the robot, and the
camera sits behind it, so Up is always "into the screen":
  arrows            move that way: press again to go faster, press the opposite way to slow
                    down, press a side arrow to change direction at the same speed
  numpad 8 4 6 2    same as the arrows; 7 9 1 3 move diagonally; 5 stops
  Home / End        turn left / right (numpad / and * too); each press steps the turn rate
  Page Up / Down    raise / lower body (numpad + and - too)
  Enter             STOP (also numpad Enter, 5 or 0); or press the opposite arrow until 0
  Delete            reset robot to standing (Backspace too)
  Insert            show / hide the body-camera picture; with a foothold controller it
                    cycles: camera + overlays, overlays, camera, neither
  numpad .          body camera: what the robot perceives / plain picture

Avoid Space: it is the viewer's own pause key and does nothing useful here.

Body camera: top right of the window, what the camera on the front of the hub sees
(payload.camera in params.yaml), refreshed 15 times a second, overlaid with what the robot
makes of its depth frames (5 Hz, noisy): ground it could step on, green to yellow by height
(0-60 mm); red = edges (not steppable); grey = its own legs; dark = no depth; untinted =
seen but not enough around it to judge. Rings = where the planner wants each leg to step
next (leg colours, also drawn as discs on the terrain), dots = swinging legs' targets.

On screen: orange legs and the orange arrowhead mark the front. On the floor, the orange
arrow is the commanded motion and the blue arrow the actual motion; both reach past the feet and grow with speed.

The viewer keeps its own mouse and key controls (drag to orbit, double-click a body to
select, Ctrl+right-drag to push it). The camera follows behind the robot; drag to look from
another side (it keeps that angle as the robot turns); Esc frees it.
"""
from __future__ import annotations

import argparse
import os
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

os.environ.setdefault("MUJOCO_GL", "egl")   # offscreen body-camera renderer; the viewer window uses GLFW
# Mesa on Wayland: with vsync the viewer's eglSwapBuffers waits for the compositor's frame
# callback, which never comes while the window is hidden (screen asleep, minimised, other
# desktop); the render thread then blocks and the sim loop with it. No vsync: no wait.
os.environ.setdefault("vblank_mode", "0")
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from hexapod.teleop import TeleopController  # noqa: E402
from sim.footholds import PLAN_MODES, FootholdDriver  # noqa: E402
from sim.rollout import rollout, teleop_policy  # noqa: E402
from sim.scene import Scene, model  # noqa: E402
from sim.servo import ServoIO  # noqa: E402
from sim.viz import (CONTACT_NAMES, EST_RGBA, TRUE_RGBA, FeetView, MapSurface, SupportView,  # noqa: E402
                     Trail)
from sim.worlds import WORLDS  # noqa: E402

CTRL_DT = 0.01          # 100 Hz servo commands, as on a typical bus-servo controller
FRAME_DT = 1 / 60
DEADZONE = 0.12

# GLFW key codes (what the MuJoCo viewer passes to key_callback)
K_UP, K_DOWN, K_LEFT, K_RIGHT = 265, 264, 263, 262
K_HOME, K_END, K_PGUP, K_PGDN = 268, 269, 266, 267
K_BACKSPACE, K_DELETE, K_ENTER, K_INSERT = 259, 261, 257, 260
KP_DECIMAL, KP_ENTER = 330, 335
KP = {i: 320 + i for i in range(10)}            # numpad 0..9
KP_DIVIDE, KP_MULTIPLY, KP_SUBTRACT, KP_ADD = 331, 332, 333, 334

_D = 1 / np.sqrt(2)
# key -> direction of travel in the body frame (x forward, y left)
DIRECTION = {
    K_UP: (1, 0), K_DOWN: (-1, 0), K_LEFT: (0, 1), K_RIGHT: (0, -1),
    KP[8]: (1, 0), KP[2]: (-1, 0), KP[4]: (0, 1), KP[6]: (0, -1),
    KP[7]: (_D, _D), KP[9]: (_D, -_D), KP[1]: (-_D, _D), KP[3]: (-_D, -_D),
}
TURN = {K_HOME: 1, KP_DIVIDE: 1, K_END: -1, KP_MULTIPLY: -1}
HEIGHT = {K_PGUP: 0.01, KP_ADD: 0.01, K_PGDN: -0.01, KP_SUBTRACT: -0.01}
STOP = {K_ENTER, KP_ENTER, KP[5], KP[0]}
# Backspace is MuJoCo's own "reset" (to the all-zero pose, a heap on the floor); we treat it
# as reset-to-standing and redo our reset after the viewer applies its own.
RESET = {K_DELETE, K_BACKSPACE}
BODYCAM_TOGGLE = {K_INSERT}
PERCEIVE_TOGGLE = {KP_DECIMAL}
SPEED_STEP = 0.04      # m/s per press
TURN_STEP = 0.15       # rad/s per press


class Command:
    """Shared command state written by input handlers, read by the sim loop."""

    def __init__(self, v_max: float, wz_max: float):
        self.lock = threading.Lock()
        self.v_max, self.wz_max = v_max, wz_max
        self.key = np.zeros(3)       # keyboard target (vx, vy, wz), derived from the two below
        self.direction = np.array([1.0, 0.0])   # keyboard direction of travel (unit, body frame)
        self.speed = 0.0             # keyboard speed along it, >= 0
        self.pad = np.zeros(3)       # gamepad target, continuous
        self.pad_active = False
        self.height_delta = 0.0      # pending body-height change, m
        self.reset = False
        self.bodycam = True          # show the body-camera inset
        self.overlay = True          # foothold controllers: targets, map, pose estimate
        self.view = 0
        self.perceive = True         # body camera shows what the robot perceives

    def target(self) -> tuple[float, float, float]:
        with self.lock:
            return tuple(self.pad if self.pad_active else self.key)

    def on_key(self, key: int) -> None:
        with self.lock:
            k = self.key
            if key in DIRECTION:
                d = np.array(DIRECTION[key], float)
                along = float(d @ self.direction)
                if self.speed == 0 or along > 0.99:       # start, or same way: faster
                    self.direction = d
                    self.speed += SPEED_STEP
                elif along < -0.99:                       # opposite way: slow down
                    self.speed = max(0.0, self.speed - SPEED_STEP)
                else:                                     # new heading, same speed
                    self.direction = d
                self.speed = min(self.speed, self.v_max)
            elif key in TURN:
                k[2] = np.clip(k[2] + TURN[key] * TURN_STEP, -self.wz_max, self.wz_max)
            elif key in HEIGHT:
                self.height_delta += HEIGHT[key]
            elif key in STOP:
                self.speed, k[2] = 0.0, 0.0
            elif key in RESET:
                self.speed, k[2] = 0.0, 0.0
                self.reset = True
            elif key in PERCEIVE_TOGGLE:
                self.perceive = not self.perceive
                return
            elif key in BODYCAM_TOGGLE:
                self.view = (self.view + 1) % 4
                self.bodycam, self.overlay = self.view in (0, 2), self.view in (0, 1)
                return
            else:
                return
            k[:2] = self.speed * self.direction
            self.pad_active = False


class Gamepad:
    """Polls SDL game controllers through pygame. Silent no-op if pygame is unavailable."""

    def __init__(self, cmd: Command):
        self.cmd, self.ctrl, self.name, self.ok = cmd, None, None, False
        try:
            os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
            os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
            import pygame
            from pygame._sdl2 import controller
            pygame.display.init()
            pygame.joystick.init()
            controller.init()
            self.pg, self.sdlc = pygame, controller
            self.ok = True
            self._open_first()
        except Exception as e:  # noqa: BLE001
            print(f"gamepad support off ({e}); keyboard only")
        self._dpad_prev = (False, False)
        self._btn_prev = {}

    def _open_first(self) -> None:
        for i in range(self.pg.joystick.get_count()):
            if self.sdlc.is_controller(i):
                self.ctrl = self.sdlc.Controller(i)
                self.name = self.ctrl.name
                print(f"gamepad: {self.name}")
                return

    def _axis(self, a) -> float:
        v = self.ctrl.get_axis(a) / 32767.0
        return 0.0 if abs(v) < DEADZONE else (v - np.sign(v) * DEADZONE) / (1 - DEADZONE)

    def _pressed(self, b) -> bool:
        now = bool(self.ctrl.get_button(b))
        was = self._btn_prev.get(b, False)
        self._btn_prev[b] = now
        return now and not was

    def poll(self) -> None:
        if not self.ok:
            return
        pg = self.pg
        for ev in pg.event.get():
            if ev.type == pg.CONTROLLERDEVICEADDED and self.ctrl is None:
                self._open_first()
            elif ev.type == pg.CONTROLLERDEVICEREMOVED and self.ctrl is not None and not self.ctrl.attached():
                print(f"gamepad disconnected: {self.name}")
                self.ctrl = self.name = None
                with self.cmd.lock:
                    self.cmd.pad[:] = 0
                    self.cmd.pad_active = False
        if self.ctrl is None:
            return
        c = pg
        lx, ly, rx = (self._axis(c.CONTROLLER_AXIS_LEFTX), self._axis(c.CONTROLLER_AXIS_LEFTY),
                      self._axis(c.CONTROLLER_AXIS_RIGHTX))
        slow = 0.4 if self.ctrl.get_button(c.CONTROLLER_BUTTON_LEFTSHOULDER) else 1.0
        target = np.array([-ly * self.cmd.v_max, -lx * self.cmd.v_max, -rx * self.cmd.wz_max]) * slow
        stop = self._pressed(c.CONTROLLER_BUTTON_A)
        reset = self._pressed(c.CONTROLLER_BUTTON_START)
        up = self._pressed(c.CONTROLLER_BUTTON_DPAD_UP)
        down = self._pressed(c.CONTROLLER_BUTTON_DPAD_DOWN)
        with self.cmd.lock:
            touched = np.any(target != 0) or stop or reset or up or down
            if touched:
                self.cmd.pad_active = True
            if self.cmd.pad_active:
                self.cmd.pad[:] = 0 if stop else target
            if up: self.cmd.height_delta += 0.01
            if down: self.cmd.height_delta -= 0.01
            if reset:
                self.cmd.reset = True
                self.cmd.pad[:] = 0


class SceneOverlays:
    """What every controller shows: support polygon and centre of mass, foot contact states
    (and the executor's latched feet), the true path and, with a pose estimate, the
    estimated path. One instance per viewer or video; clear() on reset."""

    def __init__(self, m: mujoco.MjModel):
        self.support, self.feet = SupportView(m), FeetView(m)
        self.true, self.est = Trail(TRUE_RGBA), Trail(EST_RGBA)
        self.margin, self.contact, self.latched, self.holding = None, None, None, False

    def clear(self) -> None:
        self.true.clear()
        self.est.clear()

    def draw(self, scn: mujoco.MjvScene, ctl, d: mujoco.MjData) -> None:
        self.margin = self.support.draw(scn, d)
        states, latched, pose = None, (), None
        if isinstance(ctl, FootholdDriver):
            states, latched, pose = ctl.policy.sensors.est.state, ctl.ex.down(), ctl.policy.state["pose"]
            self.holding = ctl.ex.holding
        self.latched = None if not isinstance(ctl, FootholdDriver) else len(latched)
        self.contact = self.feet.draw(scn, d, states, latched)
        self.true.add(d.qpos[:3])
        if pose is not None:
            self.est.add(pose.t)
        self.true.draw(scn)
        self.est.draw(scn)


def hud(ctl: TeleopController, d: mujoco.MjData, pad_name: str | None, pad_active: bool,
        ovl: SceneOverlays | None = None) -> tuple[str, str]:
    s = ctl.status()
    rows = ["input", "command vx, vy", "turn", "gait", "body height", "speed (sim)", "time"]
    extra = []
    if ovl is not None and ovl.margin is not None:
        rows.append("support margin")
        extra.append("fewer than 3 feet loaded" if not np.isfinite(ovl.margin) else
                     f"{1e3 * ovl.margin:+.0f} mm  (green > 40, yellow > 15, red < 0)")
        rows.append("feet 1-6")
        c = " ".join(CONTACT_NAMES[int(x)] for x in ovl.contact)
        if ovl.latched is None:
            extra.append(f"{c}   (touch sensors: L loaded, A air)")
        else:
            extra.append(f"{c}   latched {ovl.latched}" + ("   HOLDING for touchdown" if ovl.holding else ""))
        rows.append("colours")
        extra.append("feet: grey air, blue near, yellow touch, green loaded, orange release; white disc latched"
                     + ("" if ovl.latched is None else "; paths: blue true, magenta estimate"))
    if isinstance(ctl, FootholdDriver):
        ov = ctl.overlay()
        rows += ["controller", "map"]
        known = 0 if ov["map"] is None else int(np.isfinite(ov["map"].z).sum())
        extra += [f"{ctl.mode}  (planned targets {sum(t[1] for t in ov['targets'])}/{len(ov['targets'])} swinging)",
                  "-" if ov["map"] is None else f"{ov['map_frames']} frames, {known * 1e-4:.2f} m^2 known"]
        if ov["map"] is not None:
            rows.append("map colour")
            extra.append("blue well seen ... red about to expire, grey = height step")
        if ov["pose"] is not None:
            e = ov["pose"].t - d.qpos[:3]
            rows.append("pose error")
            extra.append(f"x {1e3 * e[0]:+.0f}  y {1e3 * e[1]:+.0f}  z {1e3 * e[2]:+.0f} mm, "
                         f"yaw {np.rad2deg(ov['pose'].rpy[2] - yaw_of(d)):+.1f} deg")
    left = "\n".join(rows)
    v_world = np.hypot(d.qvel[0], d.qvel[1])
    src = (pad_name or "gamepad") if pad_active else "keyboard"
    right = "\n".join([
        src + ("" if pad_name else "  (no gamepad found)"),
        f"{s['vx']:+.2f}, {s['vy']:+.2f} m/s",
        f"{s['wz']:+.2f} rad/s",
        f"beta {s['beta']:.2f}  T {s['period']:g} s" + ("  (blending)" if s["blending"] else "")
        + ("" if s["lift"] > 0 else "  (standing)"),
        f"{s['height']:.3f} m",
        f"{v_world:.2f} m/s",
        f"{d.time:.1f} s",
    ] + extra)
    return left, right


def cam_distance(ctl: TeleopController) -> float:
    return 4.6 * ctl.foot_radius     # frames the whole robot at any scale


ARROW_AHEAD = 3.0      # s of travel added to the arrow length, on top of reaching past the feet
CMD_RGBA = np.array([0.95, 0.45, 0.10, 0.9], np.float32)
ACT_RGBA = np.array([0.15, 0.55, 0.95, 0.9], np.float32)


def yaw_of(d: mujoco.MjData) -> float:
    w, x, y, z = d.qpos[3:7]
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def draw_arrows(scn: mujoco.MjvScene, d: mujoco.MjData, cmd_body: np.ndarray, radius: float,
                clear: bool = True) -> None:
    """Floor arrows from under the hub: commanded (body-frame command turned to world) and
    actual (hub velocity). Drawn just above the floor; skipped when shorter than 2 cm.
    clear=False appends (for a Renderer scene that already holds the model)."""
    if clear:
        scn.ngeom = 0
    yaw = yaw_of(d)
    c, s = np.cos(yaw), np.sin(yaw)
    cmd_world = np.array([c * cmd_body[0] - s * cmd_body[1], s * cmd_body[0] + c * cmd_body[1]])
    start = np.array([d.qpos[0], d.qpos[1], 0.004])
    # the actual-motion arrow is thinner and drawn on top, so the command shows around it
    for vel, rgba, z, w in ((cmd_world, CMD_RGBA, 0.004, 0.08), (d.qvel[:2], ACT_RGBA, 0.012, 0.04)):
        vel = np.asarray(vel)
        speed = float(np.hypot(*vel))
        if speed < 0.01 or scn.ngeom >= scn.maxgeom:
            continue
        # always reach past the feet, so the arrow is visible outside the robot; longer = faster
        vec = vel / speed * (1.2 * radius + ARROW_AHEAD * speed)
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW1, np.zeros(3), np.zeros(3), np.eye(3).ravel(), rgba)
        a = start + [0, 0, z]
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW1, w * radius, a, a + [vec[0], vec[1], 0])
        g.size[2] *= 2   # MuJoCo 4.1 draws connector arrows at half their size[2]; checked against a capsule
        scn.ngeom += 1


MAP_R = 0.6     # m around the robot drawn as the map surface


def _sphere(scn, pos, r, rgba) -> bool:
    if scn.ngeom >= scn.maxgeom:
        return False
    mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([r, r, r]),
                        np.asarray(pos, float), np.eye(3).ravel(), np.asarray(rgba, np.float32))
    scn.ngeom += 1
    return True


def draw_overlay(scn: mujoco.MjvScene, drv: FootholdDriver, d: mujoco.MjData) -> None:
    """Appends the foothold controller's view: the map near the robot as a surface coloured
    by confidence (sim/viz.MapSurface: blue well seen -> red about to expire, grey at a
    height step), swing targets, pose estimate. Positions are in the planner's frame
    (world, or the robot's estimate frame in odom modes), so drift shows against the real
    terrain."""
    ov = drv.overlay()
    M, pose = ov["map"], ov["pose"]
    centre = pose.t if pose is not None else d.qpos[:3]
    if M is not None:
        if getattr(drv, "_surface", None) is None:
            drv._surface = MapSurface(radius=MAP_R)
        cfg = ov["planner_cfg"]
        drv._surface.update(M, centre, cfg.foot_margin, cfg.max_edge)
        drv._surface.draw(scn)
    from sim.camera_feed import LEG_RGB
    for leg, p in ov["steps"]:                 # where the latest plan wants each leg next: discs
        if scn.ngeom >= scn.maxgeom:
            break
        rgba = np.array([*np.array(LEG_RGB[leg]) / 255, 0.9], np.float32)
        mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_CYLINDER, np.array([0.016, 0.016, 0.0015]),
                            p + [0, 0, 0.002], np.eye(3).ravel(), rgba)
        scn.ngeom += 1
    for p, planned, leg in ov["targets"]:
        _sphere(scn, p + [0, 0, 0.008], 0.01, (0.1, 0.9, 0.2, 0.9) if planned else (0.95, 0.85, 0.1, 0.9))
    if pose is not None and scn.ngeom < scn.maxgeom - 1:
        _sphere(scn, pose.t, 0.012, (0.9, 0.1, 0.8, 0.9))
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                            np.array([0.9, 0.1, 0.8, 0.9], np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.004, pose.t, pose.to_odom(np.array([0.15, 0, 0])))
        scn.ngeom += 1


class ChaseCam:
    """Keeps the tracking camera behind the robot. A mouse drag changes the offset angle,
    which is then kept as the robot turns."""

    def __init__(self, offset_deg: float = 0.0):
        self.offset, self.last = offset_deg, None

    def update(self, cam: mujoco.MjvCamera, d: mujoco.MjData) -> None:
        if cam.type != mujoco.mjtCamera.mjCAMERA_TRACKING:
            self.last = None            # camera freed (Esc): leave it alone
            return
        if self.last is not None:       # the user dragged since our last set: keep that offset
            self.offset += (cam.azimuth - self.last + 180) % 360 - 180
        cam.azimuth = np.rad2deg(yaw_of(d)) + self.offset
        self.last = cam.azimuth


class BodyCam:
    """Renders the robot's own camera (`head`) offscreen for a picture-in-picture inset, at
    the camera's aspect. With `perceive`, overlays what the robot makes of its latest depth
    frame (sim/camera_feed.perception_overlay) and the planner's footholds. The depth frame
    comes from the foothold controller's camera map, or (blind/contact/planned) from an own
    CameraMapper with the true pose, so the view is there whatever drives the legs."""
    FPS = 15.0

    def __init__(self, m: mujoco.MjModel, name: str = "head", drv=None):
        from sim.footholds import CameraMapper, PlannerConfig
        self.m, self.name, self.drv = m, name, drv
        w, h = m.cam_resolution[m.cam(name).id]
        self.r = mujoco.Renderer(m, int(round(480 * h / w)), 480)
        self.cid = m.cam(name).id
        self.fovy = float(m.cam_fovy[self.cid])
        self.img, self.t = None, -1.0
        own = drv is None or getattr(drv.policy, "mapper", None) is None
        self.mapper = CameraMapper(m) if own else drv.policy.mapper
        self.own = own
        self.cfg = PlannerConfig()

    def update(self, d: mujoco.MjData, now: float, perceive: bool = True) -> bool:
        """Re-render if due; returns True when the picture changed."""
        if now - self.t < 1 / self.FPS:
            return False
        import cv2
        from sim.camera_feed import perception_overlay
        if self.own and perceive:
            self.mapper.update(d.time, d)
        self.r.update_scene(d, camera=self.name)
        img = self.r.render().copy()
        label = "body camera"
        if perceive and self.mapper.last is not None:
            ov = self.drv.overlay() if self.drv is not None else {"targets": [], "steps": [], "planner_cfg": self.cfg}
            cfg = ov["planner_cfg"]
            img = perception_overlay(img, self.mapper.last, self.fovy, self.mapper.map, cfg.foot_margin, cfg.max_edge,
                                     (d.cam_xpos[self.cid].copy(), d.cam_xmat[self.cid].reshape(3, 3).copy()),
                                     ov["targets"], ov["steps"], self.mapper.max_range)
            label = f"what the robot perceives ({self.mapper.hz:g} Hz depth; num . = plain)"
        cv2.rectangle(img, (0, 0), (img.shape[1] - 1, img.shape[0] - 1), (240, 120, 30), 3)
        cv2.putText(img, label, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA)
        self.img, self.t = img, now
        return True

    def inset(self, size) -> tuple[mujoco.MjrRect, np.ndarray] | None:
        """Top-right inset sized to ~30% of the window width; size = (width, height) or None."""
        if self.img is None or size is None or size[0] < 200:
            return None
        import cv2
        width, height = size
        w = int(np.clip(0.3 * width, 200, 640))
        h = w * self.img.shape[0] // self.img.shape[1]
        margin = 10
        rect = mujoco.MjrRect(width - w - margin, height - h - margin, w, h)
        return rect, cv2.resize(self.img, (w, h), interpolation=cv2.INTER_AREA)


HINT = "arrows/numpad move   Home End turn   ENTER stop   Delete reset   PgUp PgDn height   Insert camera   num . perception"


def reset_robot(m, d, ctl: TeleopController) -> None:
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    if isinstance(ctl, FootholdDriver):
        ctl.reset()
    else:
        ctl.__init__(ctl.g, ctl.params, ctl.bands, ctl.lim, ctl.control)
    d.ctrl[:] = ctl.q.ravel()
    mujoco.mj_forward(m, d)


def run_viewer(m, d, ctl: TeleopController, cmd: Command, seconds: float | None) -> None:
    """Real-time loop paced by the wall clock and the user's keys; the one sim loop that does
    not go through sim/rollout.py (same 100 Hz control and 2 ms physics)."""
    import mujoco.viewer
    pad = Gamepad(cmd)
    substeps = int(round(CTRL_DT / m.opt.timestep))
    before = set(threading.enumerate())
    try:
        _viewer_loop(m, d, ctl, cmd, seconds, pad, substeps)
    finally:
        # The viewer draws on its own daemon thread, and close() only asks it to stop. If the
        # script ends first (normally or on an exception), MuJoCo's exit hook calls
        # glfw.terminate under a thread still in glfwSwapBuffers: SIGSEGV/SIGABRT. Wait for it.
        for t in set(threading.enumerate()) - before:
            if t is not threading.current_thread() and t.daemon:
                t.join(timeout=5.0)


def window_size(v) -> tuple[int, int] | None:
    """The viewer window's size, or None once it is closing. Handle.viewport (unlike the
    setters) skips the handle's exit check and reads the C++ viewer directly, which the render
    thread destroys right after a window close: read every frame, it segfaulted on close."""
    if not v.is_running():
        return None
    vp = v.viewport
    return None if vp is None else (vp.width, vp.height)


def _viewer_loop(m, d, ctl, cmd: "Command", seconds, pad, substeps) -> None:
    import mujoco.viewer
    with mujoco.viewer.launch_passive(m, d, key_callback=cmd.on_key) as v:
        with v.lock():
            v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            v.cam.trackbodyid = m.body("hub").id
            v.cam.distance, v.cam.elevation = cam_distance(ctl), -22
        chase = ChaseCam()
        bodycam = BodyCam(m, drv=ctl if isinstance(ctl, FootholdDriver) else None)
        ovl = SceneOverlays(m)
        io = ServoIO(m, d)                 # servo bus rate, delay, backlash when the scene has them
        cam_shown = False
        size, size_t = None, -1.0      # window size, re-read every 0.5 s (see window_size)
        t_start = time.perf_counter()
        sim_t0 = d.time
        next_ctrl = d.time
        while v.is_running():
            frame_start = time.perf_counter()
            pad.poll()
            with cmd.lock:
                dh, cmd.height_delta = cmd.height_delta, 0.0
                do_reset, cmd.reset = cmd.reset, False
            if dh:
                ctl.set_height(ctl.height_target + dh)
            target = cmd.target()
            with v.lock():
                if do_reset:
                    reset_robot(m, d, ctl)
                    io = ServoIO(m, d)
                    ovl.clear()
                    sim_t0, t_start, next_ctrl = d.time, time.perf_counter(), d.time
                # run the sim up to wall-clock time (catch up at most 0.1 s per frame)
                wall = time.perf_counter() - t_start
                goal = min(sim_t0 + wall, d.time + 0.1)
                while d.time < goal:
                    if d.time >= next_ctrl:
                        io.command(ctl.step(CTRL_DT, target))
                        next_ctrl += CTRL_DT
                    for _ in range(substeps):
                        io.step()
                chase.update(v.cam, d)
                draw_arrows(v.user_scn, d, np.array(target), ctl.foot_radius)
                if cmd.overlay:
                    ovl.draw(v.user_scn, ctl, d)
                if isinstance(ctl, FootholdDriver) and cmd.overlay:
                    draw_overlay(v.user_scn, ctl, d)
                left, right = hud(ctl, d, pad.name, cmd.pad_active, ovl if cmd.overlay else None)
                inset = None
                if cmd.bodycam:
                    bodycam.update(d, time.perf_counter(), cmd.perceive)
                    if time.perf_counter() - size_t > 0.5:
                        size, size_t = window_size(v), time.perf_counter()
                    inset = bodycam.inset(size)
            # Outside v.lock(): set_texts/set_images/clear_images take the viewer lock and wait
            # for the render thread to pick them up. Called under the lock they deadlock as soon
            # as the render thread is waiting for it (frozen window, main thread spinning).
            v.set_texts([(mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, left, right),
                         (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, HINT, "")])
            if inset is not None:
                v.set_images(inset)
                cam_shown = True
            elif cam_shown and not cmd.bodycam:
                v.clear_images()
                cam_shown = False
            v.sync()
            if do_reset:
                # Backspace also triggers the viewer's own reset (to the zero pose) inside sync();
                # put the robot back on its feet after it
                with v.lock():
                    reset_robot(m, d, ctl)
                    io = ServoIO(m, d)
                    ovl.clear()
                    sim_t0, t_start, next_ctrl = d.time, time.perf_counter(), d.time
            if seconds is not None and time.perf_counter() - t_start > seconds:
                break
            time.sleep(max(0.0, FRAME_DT - (time.perf_counter() - frame_start)))
    wall = time.perf_counter() - t_start
    print(f"viewer closed: simulated {d.time - sim_t0:.1f} s in {wall:.1f} s wall time")


# A scripted drive for headless checks: (duration s, (vx, vy, wz), height or None)
# Speeds are fractions of the controller's top speed, heights fractions of stance height.
DEMO = [
    (1.0, (0.0, 0.0, 0.0), None),
    (4.0, (0.33, 0.0, 0.0), None),
    (4.0, (0.93, 0.0, 0.0), None),     # crosses several gait bands
    (3.0, (0.0, 0.27, 0.0), None),     # strafe
    (3.0, (0.0, 0.0, 0.6), None),      # turn in place (rad/s)
    (2.0, (0.0, 0.0, 0.0), 0.75),      # stop, lower body
    (2.0, (0.0, 0.0, 0.0), 1.0),
]


def run_headless(m, d, ctl: TeleopController, video: bool) -> dict:
    os.environ.setdefault("MUJOCO_GL", "egl")
    frames, renderer = [], None
    if video:
        renderer = mujoco.Renderer(m, 360, 640)
        cam = mujoco.MjvCamera()
        cam.type, cam.trackbodyid = mujoco.mjtCamera.mjCAMERA_TRACKING, m.body("hub").id
        cam.distance, cam.elevation = cam_distance(ctl), -22
        chase = ChaseCam(offset_deg=-35)   # a little to the side, so legs read in the video
        bodycam = BodyCam(m, drv=ctl if isinstance(ctl, FootholdDriver) else None)
        ovl = SceneOverlays(m)
        vp = mujoco.MjrRect(0, 0, 640, 360)
    log = []
    min_z = np.inf
    vm, h0 = ctl.lim.v_max, ctl.params["stance"]["body_height"]
    for dur, (fx, fy, wz), h in DEMO:
        target = (fx * vm, fy * vm, wz)
        if h is not None:
            ctl.set_height(h * h0)
        t_end = d.time + dur
        x0 = d.qpos[:3].copy()
        yaw0 = 2 * np.arctan2(d.qpos[6], d.qpos[3])
        z_seg = []

        def on_step(d):
            z_seg.append(d.qpos[2])
            if renderer and len(frames) < d.time * 30:
                chase.update(cam, d)
                renderer.update_scene(d, camera=cam)
                draw_arrows(renderer.scene, d, ctl.cmd, ctl.foot_radius, clear=False)
                ovl.draw(renderer.scene, ctl, d)
                if isinstance(ctl, FootholdDriver):
                    draw_overlay(renderer.scene, ctl, d)
                img = renderer.render().copy()
                bodycam.update(d, d.time)
                ins = bodycam.inset((vp.width, vp.height))
                if ins is not None:
                    r_, im = ins
                    img[360 - r_.bottom - r_.height:360 - r_.bottom, r_.left:r_.left + r_.width] = im
                frames.append(img)
        rollout(m, teleop_policy(ctl, target), t_end - 1e-6, settle=0.0, d=d, reset=False,
                fall_z=None, on_step=on_step)
        min_z = min(min_z, min(z_seg))
        yaw1 = 2 * np.arctan2(d.qpos[6], d.qpos[3])
        log.append({"target": target, "dx": d.qpos[0] - x0[0], "dy": d.qpos[1] - x0[1],
                    "dyaw": (yaw1 - yaw0 + np.pi) % (2 * np.pi) - np.pi, "z": d.qpos[2],
                    "beta": ctl.band.beta, "period": ctl.band.period, "lift": ctl.lift})
    if frames:
        import cv2
        out = ROOT / "runs" / ("teleop_demo.mp4" if not isinstance(ctl, FootholdDriver) else f"teleop_demo_{ctl.mode}.mp4")
        out.parent.mkdir(exist_ok=True)
        vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), 30, (640, 360))
        for fr in frames:
            vw.write(cv2.cvtColor(fr, cv2.COLOR_RGB2BGR))
        vw.release()
        print(f"video: {out.relative_to(ROOT)}")
    return {"segments": log, "min_z": min_z, "ik_misses": ctl.ik_misses}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--headless", action="store_true", help="scripted drive, no window")
    ap.add_argument("--video", action="store_true", help="with --headless: write runs/teleop_demo.mp4")
    ap.add_argument("--seconds", type=float, default=None, help="viewer: close after this long")
    ap.add_argument("--world", choices=list(WORLDS), default=None,
                    help="terrain from sim/worlds.py (default: playground in the viewer, flat headless)")
    ap.add_argument("--seed", type=int, default=0, help="layout of the random features")
    ap.add_argument("--controller", choices=["blind", *PLAN_MODES], default="blind",
                    help="blind teleop gait, or a step-executor foothold controller (see above)")
    a = ap.parse_args()

    scene = Scene(world=a.world or ("flat" if a.headless else "playground"), seed=a.seed)
    m = model(scene)
    d = mujoco.MjData(m)
    ctl = TeleopController() if a.controller == "blind" else FootholdDriver(scene, a.controller, d)
    reset_robot(m, d, ctl)

    if a.headless:
        r = run_headless(m, d, ctl, a.video)
        for s in r["segments"]:
            vx, vy, wz = s["target"]
            print(f"cmd ({vx:+.2f},{vy:+.2f},{wz:+.2f}): moved dx {s['dx']:+.3f} dy {s['dy']:+.3f} m, "
                  f"yaw {np.rad2deg(s['dyaw']):+.0f} deg, z {s['z']:.3f}, "
                  f"gait beta {s['beta']:.2f} T {s['period']:g}, lift {s['lift']:.2f}")
        print(f"min body z {r['min_z']:.3f} m, IK misses {r['ik_misses']}")
        return
    cmd = Command(ctl.lim.v_max, ctl.lim.wz_max)
    print(__doc__.split("\n\n", 2)[2])
    run_viewer(m, d, ctl, cmd, a.seconds)


if __name__ == "__main__":
    main()
