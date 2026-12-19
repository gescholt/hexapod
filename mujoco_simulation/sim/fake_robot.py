"""Stand-in robot: the firmware's serial protocol over TCP, backed by this MuJoCo sim.

    uv run python sim/fake_robot.py                  # tcp://127.0.0.1:5561?token=hexapod-sim
    # then, in companion/:
    uv run python tools/analysis/twist_sequence_test.py \
        --port "tcp://127.0.0.1:5561?token=hexapod-sim" --yes
    uv run hexapod-cli status -p "tcp://127.0.0.1:5561?token=hexapod-sim"

For rehearsing robot sessions before the robot is there: the companion's own client
(`ProtocolClient`, `SessionLogger`, the CLI and the tools in `companion/tools/analysis`)
talks to this as it would to the OpenRB-150 over USB, and the session it records goes
through `hexapod-cli analyze` like a real one.

Built on the ROS SIL's `SimulatedFirmware` (handshake, subscriptions, arming, motion
commands; `robot_ros_simulation/.../companion_sim_protocol.py`, which needs no ROS), plus:

- maintenance lock (enter / heartbeat / exit, 2 s TTL as in the firmware), the control
  mode, joint targets in joint-target mode;
- DXL jobs: power, scan (18 MX-28 on the Protocol 1.0 table, as the firmware assumes by
  default), torque, get/set logical parameters. Moving Speed / Goal Acceleration (or
  Profile Velocity / Acceleration) change the simulated servos' motion profile, so a
  `--profile` A/B means something here;
- streams at the firmware's rate caps from the simulated robot: joint_state,
  servo_goals (the gait's goals while motion is allowed; else, and in 2% of frames, the
  empty maintenance targets, as the firmware sends when its goal lock is busy),
  servo_status (positions, round-robin load), contact_state (the firmware's contact state
  machine in the loop, pressure delta cast to 16 bits as the firmware does), i2c_sensors_raw,
  control_state, health;
- the gait is the firmware's own `GaitPipeline` (sim/firmware.py), stepped at 100 Hz on
  the sim clock; robot time = sim time, paced to the wall clock.

Not modelled: the RC link and arming checks, the firmware's command shaper (twist ramps),
servo temperature and voltage, contact calibration (the sim's thresholds are in
params.yaml; the robot's default to 0 until calibrated), torque-off collapse (the sim robot
keeps standing). Servos start stock (no motion profile), like the firmware.
"""
from __future__ import annotations

import argparse
import math
import os
import struct
import sys
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MONO = ROOT.parent
sys.path.insert(0, str(ROOT))
for p in (MONO / "protocol" / "python",
          MONO / "robot_ros_simulation" / "hexapod_controller_ros" / "scripts"):
    sys.path.insert(0, str(p))

from companion_sim_protocol import (  # noqa: E402
    SimulatedFirmware,
    SimulatedFirmwareServer,
)
from hexapod_protocol import api  # noqa: E402
from hexapod_protocol import telemetry as tlm  # noqa: E402

from sim.firmware import Firmware, build  # noqa: E402
from sim.scene import Scene, model  # noqa: E402
from sim.sensors import Sensors  # noqa: E402
from sim.servo import ServoIO  # noqa: E402

os.environ.setdefault("vblank_mode", "0")  # see sim/teleop.py: vsync freezes a hidden window

DEFAULT_PORT = 5561          # the ROS SIL uses 5560
TOKEN = "hexapod-sim"
CTRL_MS = 10                 # firmware control task, 100 Hz
MAINT_TTL_MS = 2000          # firmware MaintenanceApi::kDefaultTtlMs
S = tlm.StreamId
RATE_CAP = {S.HEALTH: 10, S.CONTROL_STATE: 100, S.SERVO_STATUS: 50, S.CONTACT_STATE: 100,
            S.I2C_SENSORS_RAW: 100, S.JOINT_STATE: 50, S.SERVO_GOALS: 50}
MX28_P1 = 29                 # model number, MX-28 on Protocol 1.0
EMPTY_GOALS = 0.02           # share of servo_goals frames sent empty: app/tasks.cpp falls back to
                             # the maintenance targets when the goal mutex is busy
JOB_S = {api.MSG_DXL_SCAN: 0.8, api.MSG_DXL_POWER: 0.05}   # how long a job runs; else 10 ms


def _profile_rad(param: int, raw: int) -> tuple[str, float]:
    """A logical DXL parameter -> ('velocity' rad/s | 'accel' rad/s^2, value), or ('', 0)."""
    if param == api.DXL_PARAM_MOVING_SPEED:          # P1.0: 0.114 rpm, 0 = no limit
        return "velocity", raw * 0.114 * 2 * math.pi / 60
    if param == api.DXL_PARAM_GOAL_ACCELERATION:     # P1.0: 8.583 deg/s^2, 0 = no limit
        return "accel", math.radians(raw * 8.583)
    if param == api.DXL_PARAM_PROFILE_VELOCITY:      # MX(2.0): 0.229 rpm
        return "velocity", raw * 0.229 * 2 * math.pi / 60
    if param == api.DXL_PARAM_PROFILE_ACCELERATION:  # MX(2.0): 214.577 rev/min^2
        return "accel", raw * 214.577 * 2 * math.pi / 3600
    return "", 0.0


class SimRobot:
    """The simulated robot, stepped in real time on its own thread."""

    def __init__(self, scene: Scene = Scene(profile_velocity=0.0, profile_accel=0.0),
                 seed: int = 0, realtime: float = 1.0, truth: Path | None = None):
        build()
        self.m = model(scene)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_resetDataKeyframe(self.m, self.d, self.m.key("stand").id)
        mujoco.mj_forward(self.m, self.d)
        self.io = ServoIO(self.m, self.d)
        self.sensors = Sensors(self.m, seed=seed, estimator="firmware")
        self.fw = Firmware()
        self.fw.set_gait("stand")
        self.stand = self.d.ctrl.copy()
        self.goal = self.stand.copy()
        self.clamped = np.zeros(18, bool)
        self.joint_targets: np.ndarray | None = None
        self.gait_mode = False                # maintenance control mode GaitPipeline
        self.torque = False
        self.obs = self.sensors.update(self.d, self.goal)
        self.realtime = realtime
        self.seed = seed
        self.truth = None
        if truth is not None:             # the true hub pose at 10 Hz on the robot clock
            self.truth = open(truth, "w", buffering=1)
            self.truth.write("robot_ms,x_m,y_m,z_m,yaw_deg\n")
        self.lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="sim-robot", daemon=True)

    def now_ms(self) -> int:
        return int(round(1000 * self.d.time))

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)

    def set_profile(self, **kw: float) -> None:
        with self.lock:
            self.io.set_profile(**kw)

    def _tick(self) -> None:
        if self.torque and self.gait_mode:
            q, clamped, _, _ = self.fw.update(CTRL_MS)
            self.goal, self.clamped = np.asarray(q).ravel(), np.asarray(clamped).ravel()
        elif self.torque and self.joint_targets is not None:
            self.goal = self.joint_targets.copy()
        self.io.command(self.goal)
        every = int(round(CTRL_MS / 1000 / self.m.opt.timestep))
        for _ in range(every):
            self.io.step()
        self.obs = self.sensors.update(self.d, self.goal)
        ms = self.now_ms()
        if self.truth is not None and ms % 100 == 0:
            w, x, y, z = self.d.qpos[3:7]
            yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
            q = self.d.qpos
            self.truth.write(f"{ms},{q[0]:.5f},{q[1]:.5f},{q[2]:.5f},{yaw:.3f}\n")

    def _run(self) -> None:
        t0 = time.monotonic() - self.d.time / self.realtime
        while not self._stop.is_set():
            with self.lock:
                self._tick()
                ahead = t0 + self.d.time / self.realtime - time.monotonic()
            if ahead > 0:
                time.sleep(ahead)


class FakeFirmware(SimulatedFirmware):
    """SimulatedFirmware with maintenance, DXL jobs and the robot's own streams."""

    def __init__(self, robot: SimRobot):
        super().__init__(clock_ms=robot.now_ms)
        self.robot = robot
        self.token = 0
        self.last_hb = 0
        self.power = False
        self.params: dict[tuple[int, int], int] = {}
        self.job_id = 0
        self.job: tuple[int, float, int, bytes] | None = None   # id, done at, code, data
        self.rng = np.random.default_rng(robot.seed + 1)

    # ------------------------------------------------------------------ safety
    def motion_allowed(self) -> bool:
        return self.safety_state().state in (int(tlm.SafetyState.RC_MANUAL),
                                             int(tlm.SafetyState.MAC_MAINTENANCE))

    def _maint_held(self) -> bool:
        with self._lock:
            if self._state != int(tlm.SafetyState.MAC_MAINTENANCE):
                return False
            if self.uptime_ms() - self.last_hb > MAINT_TTL_MS:
                self._leave_maintenance()     # lock expired: power is force-cut
                return False
            return True

    def _leave_maintenance(self) -> None:
        self._state = int(tlm.SafetyState.DISARMED)
        self.token = 0
        self.power = False
        with self.robot.lock:
            self.robot.torque = self.robot.gait_mode = False
            self.robot.joint_targets = None
            self.robot.fw.set_twist(0.0, 0.0, 0.0)
            self.robot.fw.set_gait("stand")

    # ---------------------------------------------------------------- commands
    def _handle_command(self, msg_id: int, payload: bytes):
        try:
            return self._dispatch(msg_id, payload)
        except (IndexError, struct.error):    # short payload: what the firmware answers
            return bytes([api.ERR_BAD_REQUEST]), api.FLAG_ERROR, None

    def _dispatch(self, msg_id: int, payload: bytes):
        if msg_id == api.MSG_ENTER_MAINTENANCE:
            with self._lock:
                if self._state != int(tlm.SafetyState.DISARMED):
                    return bytes([api.MAINT_BUSY, self._state]), 0, None
                self._state = int(tlm.SafetyState.MAC_MAINTENANCE)
                self.token = int(np.random.default_rng().integers(1, 2**32))
                self.last_hb = self.uptime_ms()
                return bytes([api.MAINT_OK, self._state]) + struct.pack("<I", self.token), 0, None
        if msg_id in (api.MSG_EXIT_MAINTENANCE, api.MSG_MAINT_HEARTBEAT):
            with self._lock:
                ok = (self._maint_held() and len(payload) >= 4
                      and struct.unpack_from("<I", payload)[0] == self.token)
                if not ok:
                    return bytes([api.MAINT_BAD_TOKEN, self._state]), 0, None
                if msg_id == api.MSG_EXIT_MAINTENANCE:
                    self._leave_maintenance()
                else:
                    self.last_hb = self.uptime_ms()
                return bytes([api.MAINT_OK, self._state]), 0, None
        if msg_id == api.MSG_SET_MAINT_CONTROL_MODE:
            if not self._maint_held() or not payload or payload[0] > api.MAINT_CONTROL_GAIT_PIPELINE:
                return bytes([api.MAINT_TARGET_REJECTED, self._state]), 0, None
            with self.robot.lock:
                gait = payload[0] == api.MAINT_CONTROL_GAIT_PIPELINE
                if gait and not self.robot.gait_mode:
                    self.robot.fw.reset_phase()
                self.robot.gait_mode = gait
            return bytes([api.MAINT_TARGET_OK, self._state, payload[0]]), 0, None
        if msg_id == api.MSG_SET_ALL_JOINT_TARGETS:
            if not self._maint_held() or len(payload) < 36:
                return bytes([api.MAINT_TARGET_REJECTED, self._state]), 0, None
            cdeg = np.array(struct.unpack_from("<18h", payload), float)
            with self.robot.lock:
                self.robot.joint_targets = np.radians(cdeg / 100)
            return bytes([api.MAINT_TARGET_OK, self._state, 18, 0, 0, 0]), 0, None
        if msg_id == api.MSG_SET_JOINT_TARGET:
            if not self._maint_held() or len(payload) < 4:
                return bytes([api.MAINT_TARGET_REJECTED, self._state]), 0, None
            leg, joint, cdeg = struct.unpack_from("<BBh", payload)
            with self.robot.lock:
                if self.robot.joint_targets is None:
                    self.robot.joint_targets = self.robot.goal.copy()
                self.robot.joint_targets[3 * leg + joint] = math.radians(cdeg / 100)
            tick = 2048 + round(cdeg / 100 * 4096 / 360)
            return bytes([api.MAINT_TARGET_OK, self._state, 0, 0]) + struct.pack("<H", tick), 0, None
        if msg_id == api.MSG_DXL_GET_RESULT:
            return self._dxl_result(payload), 0, None
        if api.MSG_DXL_SCAN <= msg_id <= api.MSG_DXL_POWER:
            return self._dxl_submit(msg_id, payload), 0, None
        response = super()._handle_command(msg_id, payload)
        if api.MSG_SET_GAIT <= msg_id <= api.MSG_STOP_MOTION and response[2] is not None:
            self._apply_motion(msg_id, payload)
        return response

    def _apply_motion(self, msg_id: int, payload: bytes) -> None:
        """The accepted motion command, unclamped as the firmware takes it."""
        fw = self.robot.fw
        with self.robot.lock:
            if msg_id == api.MSG_SET_GAIT:
                fw.set_gait(int(payload[0]))
            elif msg_id == api.MSG_SET_GAIT_PARAMS:
                fw.set_params(*struct.unpack_from("<HHHBB", payload))
            elif msg_id == api.MSG_SET_BODY_TWIST:
                fw.set_twist(*(v / 1000 for v in struct.unpack_from("<hhh", payload)))
            elif msg_id == api.MSG_STOP_MOTION:
                fw.set_twist(0.0, 0.0, 0.0)
                fw.set_gait("stand")

    # ---------------------------------------------------------------- DXL jobs
    def _dxl_submit(self, msg_id: int, payload: bytes) -> bytes:
        with self._lock:
            if not self._maint_held():
                return bytes([api.DXL_SUBMIT_REJECTED, 0, api.DXL_SLOT_EMPTY])
            code, data = api.DXL_CODE_OK, b""
            if msg_id == api.MSG_DXL_POWER:
                self.power = bool(payload[0])
                if not self.power:
                    with self.robot.lock:
                        self.robot.torque = False
                data = bytes([int(self.power), 1])
            elif not self.power:
                code = api.DXL_CODE_POWER_OFF
            elif msg_id == api.MSG_DXL_SCAN:
                first, last = payload[0], payload[1]
                ids = [i for i in range(1, 19) if first <= i <= last]
                data = bytes([len(ids)]) + b"".join(
                    struct.pack("<BHBBB", i, MX28_P1, 41, 1, 0) for i in ids)
            elif msg_id == api.MSG_DXL_TORQUE:
                with self.robot.lock:
                    self.robot.torque = bool(payload[0])
                    if (self.robot.torque and not self.robot.gait_mode
                            and self.robot.joint_targets is None):
                        self.robot.joint_targets = self.robot.goal.copy()
            elif msg_id == api.MSG_DXL_SET_PARAM:
                sid, param, value = struct.unpack_from("<BBi", payload)
                self.params[(sid, param)] = value
                kind, v = _profile_rad(param, value)
                if kind:
                    self.robot.set_profile(**{kind: v})
                data = bytes([param, 2]) + struct.pack("<ii", value, value) + b"\x01"
            elif msg_id == api.MSG_DXL_GET_PARAM:
                sid, param = payload[0], payload[1]
                data = bytes([param, 0, 2]) + struct.pack("<i", self.params.get((sid, param), 0))
            self.job_id = self.job_id % 255 + 1
            done = time.monotonic() + JOB_S.get(msg_id, 0.01)
            self.job = (self.job_id, done, code, data)
            return bytes([api.DXL_SUBMIT_ACCEPTED, self.job_id, api.DXL_SLOT_PENDING])

    def _dxl_result(self, payload: bytes) -> bytes:
        with self._lock:
            if self.job is None or not payload or payload[0] != self.job[0]:
                return bytes([api.DXL_SLOT_EMPTY, api.DXL_CODE_OK, 0])
            _, done, code, data = self.job
            if time.monotonic() < done:
                return bytes([api.DXL_SLOT_RUNNING, api.DXL_CODE_OK, 0])
            return bytes([api.DXL_SLOT_DONE, code, len(data)]) + data

    # ---------------------------------------------------------------- telemetry
    def _handle_subscription(self, payload: bytes) -> bytes:
        if len(payload) != 3:
            return bytes([api.SUB_BAD_REQUEST, 0, 0, 0])
        sid = payload[0]
        rate = struct.unpack_from("<H", payload, 1)[0]
        if sid not in {int(s) for s in RATE_CAP} or rate == 0:
            return struct.pack("<BBH", api.SUB_BAD_STREAM, sid, 0)
        rate = min(rate, RATE_CAP[S(sid)])
        with self._lock:
            previous = self._subscriptions.get(sid, (rate, 0, 0))
            self._subscriptions[sid] = (rate, 0, previous[2])
        return struct.pack("<BBH", api.SUB_OK, sid, rate)

    def _telemetry_payload(self, stream_id: int, uptime_ms: int) -> bytes | None:
        self._maint_held()                    # expire a lapsed lock even when nobody asks
        r = self.robot
        with r.lock:
            obs, goal, clamped, torque = r.obs, r.goal.copy(), r.clamped.copy(), r.torque
            p_raw = r.sensors.p_held.copy()
        state = self.safety_state().state
        if stream_id == S.HEALTH:
            return struct.pack("<IBBIH", uptime_ms, state, 0, 0, 12000)
        if stream_id == S.CONTROL_STATE:
            maint = state == int(tlm.SafetyState.MAC_MAINTENANCE)
            return bytes([int(tlm.CommandSource.MAC_MAINTENANCE) if maint else int(tlm.CommandSource.RC),
                          int(self.motion_allowed()), 0, state, 0, int(self.motion_allowed())])
        if stream_id == S.JOINT_STATE:
            return bytes([18]) + b"".join(
                struct.pack("<BBh", i // 3, i % 3, round(100 * math.degrees(obs.q[i])))
                for i in range(18))
        if stream_id == S.SERVO_GOALS:
            if not self.motion_allowed() or self.rng.random() < EMPTY_GOALS:
                return bytes([0])             # the (empty) maintenance targets
            return bytes([18]) + b"".join(
                struct.pack("<BBhB", i // 3, i % 3, round(100 * math.degrees(goal[i])),
                            int(clamped[i])) for i in range(18))
        if stream_id == S.SERVO_STATUS:
            ticks = np.round(obs.q / r.sensors.tick_rad).astype(int) + 2048
            load = np.round(np.nan_to_num(obs.load) * 1000).astype(int)   # 0.1 % units
            return bytes([18]) + b"".join(
                struct.pack("<BIhhHbBB", i + 1, int(ticks[i]), 0, int(load[i]), 12000, 38, 0,
                            int(torque)) for i in range(18))
        if stream_id == S.CONTACT_STATE:
            # app/tasks.cpp: put16(static_cast<uint16_t>(pressure_delta)): wraps past 32767
            return b"".join(
                struct.pack("<BBH", int(obs.contact[i]), 255, int(obs.pressure_delta[i]) & 0xFFFF)
                for i in range(6))
        if stream_id == S.I2C_SENSORS_RAW:
            return b"".join(struct.pack("<Hi", int(obs.proximity[i]), int(round(p_raw[i])))
                            for i in range(6))
        return super()._telemetry_payload(stream_id, uptime_ms)


def serve(port: int = DEFAULT_PORT, token: str = TOKEN,
          **robot_kw) -> tuple[SimulatedFirmwareServer, SimRobot]:
    robot = SimRobot(**robot_kw)
    # 2 ms socket polls: the SIL default (50 ms) caps every stream near 20 Hz
    server = SimulatedFirmwareServer(FakeFirmware(robot), port=port, token=token, poll_s=0.002)
    robot.start()
    server.start()
    return server, robot


def watch(robot: SimRobot) -> None:
    """MuJoCo viewer on the simulated robot (chase camera) until the window closes. The
    viewer draws its own copy of the state: the sim thread keeps stepping the real one."""
    m, dv = robot.m, mujoco.MjData(robot.m)
    before = set(threading.enumerate())
    try:
        with mujoco.viewer.launch_passive(m, dv) as v:
            with v.lock():
                v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                v.cam.trackbodyid = m.body("hub").id
                v.cam.distance, v.cam.elevation, v.cam.azimuth = 1.1, -25.0, 135.0
            while v.is_running():
                with robot.lock:
                    dv.qpos[:], dv.qvel[:], dv.time = robot.d.qpos, robot.d.qvel, robot.d.time
                with v.lock():
                    mujoco.mj_forward(m, dv)
                v.sync()                  # outside v.lock(): it takes the lock itself
                time.sleep(1 / 30)
    finally:
        # as in sim/teleop.py: let the viewer's render thread finish before exit
        for t in set(threading.enumerate()) - before:
            if t is not threading.current_thread() and t.daemon and t.name != "sim-robot":
                t.join(timeout=5.0)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--token", default=TOKEN)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--truth", type=Path, help="CSV of the true hub pose (10 Hz, robot clock)")
    ap.add_argument("--view", action="store_true", help="watch it in the MuJoCo viewer")
    args = ap.parse_args()
    server, robot = serve(args.port, args.token, seed=args.seed, truth=args.truth)
    print(f"fake robot on tcp://127.0.0.1:{server.port}?token={args.token} (Ctrl-C to stop)",
          flush=True)
    try:
        if args.view:
            watch(robot)
            return
        while True:
            time.sleep(5)
            x, y = robot.d.qpos[0], robot.d.qpos[1]
            print(f"  t {robot.d.time:7.1f} s  hub x {x:+.3f} y {y:+.3f} m  z {robot.d.qpos[2]:.3f}",
                  flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
        robot.stop()


if __name__ == "__main__":
    main()
