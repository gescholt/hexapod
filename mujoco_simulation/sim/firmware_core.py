"""Vitor's full firmware controller (ControllerCore) as a Python object.

    core = FirmwareCore()                     # builds firmware/build/libhexsim_core.so once
    core.set_safety(armed=True, autonomy=True)
    core.set_motion("tripod", vx=0.5)         # what the Jetson sends (SET_MOTION)
    send, q_goal, clamped, info = core.step(10, q_present)

This is the same controller the robot runs, not a copy: the library compiles every
Arduino-free source under ``firmware/openrb150/src``, chosen by the exclusion list in
``firmware/openrb150/CMakeLists.txt`` (``HEXAPOD_EMBEDDED_SOURCES``, read from that file
so it follows Vitor's source policy), plus ``firmware/hexsim_core.cpp``, a port of his
ROS 2 SIL adapter (``robot_ros_simulation/hexapod_controller_ros``) without ROS. So the
sim walks through his safety state machine (Disarmed -> ArmingChecks -> StandReady ->
JetsonAssisted), command shaper, gait pipeline, body IK and joint clamps.

Joint arrays are joint-index order leg * 3 + joint, in the firmware's servo angle
convention, radians (the same as ``sim.firmware.Firmware``). Foot contacts are not fed
to the controller yet.
"""

from __future__ import annotations

import ctypes
import os
import re
import subprocess
from pathlib import Path

import numpy as np

SIM_ROOT = Path(__file__).resolve().parent.parent
FW_ROOT = SIM_ROOT.parent / "firmware" / "openrb150"
SHIM = SIM_ROOT / "firmware" / "hexsim_core.cpp"
BUILD = SIM_ROOT / "firmware" / "build"
LIB = BUILD / "libhexsim_core.so"

GAITS = {"stand": 0, "sit": 1, "tripod": 2, "ripple": 3, "wave": 4, "crawl": 5}
STATES = ("Boot", "ConfigLoad", "Disarmed", "ArmingChecks", "StandReady", "RcManual",
          "ContactTerrain", "JetsonAssisted", "MacMaintenance", "PassivePoseStream",
          "FaultSoft", "FaultHard", "Estop")                  # safety/system_state.h
FAULTS = ("None", "RcKill", "HostEstop", "RcLinkLost", "BatteryLow", "Watchdog",
          "DxlHardware", "ArmingTimeout")                     # safety/state_machine.h


def embedded_sources() -> set[Path]:
    """Sources Vitor's CMakeLists.txt keeps out of the portable controller (physical I/O,
    RTOS tasks, the Arduino entry point)."""
    text = (FW_ROOT / "CMakeLists.txt").read_text()
    names = re.findall(r'"\$\{CMAKE_CURRENT_SOURCE_DIR\}/(src/[^"]+\.cpp)"', text)
    if not names:
        raise RuntimeError("no HEXAPOD_EMBEDDED_SOURCES found in firmware/openrb150/CMakeLists.txt")
    return {FW_ROOT / n for n in names}


def sources() -> list[Path]:
    """The portable controller's sources: every src/**/*.cpp minus the embedded ones."""
    skip = embedded_sources()
    return sorted(p for p in (FW_ROOT / "src").rglob("*.cpp") if p not in skip)


def build(force: bool = False) -> Path:
    """Compile the shared library if it is missing or older than any source or header."""
    srcs = [*sources(), SHIM]
    deps = srcs + list((FW_ROOT / "src").rglob("*.h")) + list((FW_ROOT / "lib").rglob("*.h"))
    newest = max(p.stat().st_mtime for p in deps + [FW_ROOT / "CMakeLists.txt"])
    if not force and LIB.exists() and LIB.stat().st_mtime >= newest:
        return LIB
    BUILD.mkdir(parents=True, exist_ok=True)
    tmp = LIB.with_suffix(".so.tmp")
    cmd = [os.environ.get("CXX", "g++"), "-std=c++17", "-O2", "-fPIC", "-shared",
           "-Wl,--no-undefined", f"-I{FW_ROOT / 'src'}", f"-I{FW_ROOT / 'lib' / 'ChannelPack'}",
           *map(str, srcs), "-o", str(tmp)]
    res = subprocess.run(cmd, check=False, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"firmware controller build failed:\n{res.stderr[-4000:]}")
    tmp.replace(LIB)
    return LIB


_lib = None


def _load() -> ctypes.CDLL:
    global _lib
    if _lib is None:
        lib = ctypes.CDLL(str(build()))
        vp, f, i, u32, P = ctypes.c_void_p, ctypes.c_float, ctypes.c_int, ctypes.c_uint32, ctypes.POINTER
        sig = {
            "hc_create": ([], vp),
            "hc_destroy": ([vp], None),
            "hc_config_valid": ([vp], i),
            "hc_set_safety": ([vp, i, i, i, i, i, i], None),
            "hc_set_motion": ([vp, i, i, i, i, i, i, f, f, f, P(f), i], None),
            "hc_step": ([vp, u32, P(f), P(f), P(ctypes.c_uint8), P(i)], i),
        }
        for name, (args, res) in sig.items():
            fn = getattr(lib, name)
            fn.argtypes, fn.restype = args, res
        _lib = lib
    return _lib


def _ptr(a: np.ndarray, ctype):
    return a.ctypes.data_as(ctypes.POINTER(ctype))


class FirmwareCore:
    """One ControllerCore with the default robot config (the measured CAD profile)."""

    def __init__(self) -> None:
        self._lib = _load()
        self._h = self._lib.hc_create()
        if not self._lib.hc_config_valid(self._h):
            raise RuntimeError("firmware default RobotConfig does not validate")
        self._fb = np.zeros(18, np.float32)
        self._goal = np.zeros(18, np.float32)
        self._clamped = np.zeros(18, np.uint8)
        self._info = np.zeros(6, np.int32)

    def __del__(self) -> None:
        h, self._h = getattr(self, "_h", None), None
        if h:
            self._lib.hc_destroy(h)

    def set_safety(self, *, rc_seen: bool = True, kill: bool = False, armed: bool = False,
                   autonomy: bool = False, estop: bool = False, battery_mv: int = 12000) -> None:
        """RC switches and host inputs. Defaults: transmitter on, kill released, disarmed."""
        self._lib.hc_set_safety(self._h, rc_seen, kill, armed, autonomy, estop, battery_mv)

    def set_motion(self, gait: int | str = "tripod", vx: float = 0.0, vy: float = 0.0,
                   wz: float = 0.0, *, body_height_mm: int = 132, stride_mm: int = 60,
                   step_height_mm: int = 30, duty_x255: int = 159, speed_x255: int = 128,
                   pose=None, validity_ms: int = 1000) -> None:
        """A Jetson SET_MOTION: twist normalised to [-1, 1] (forward, left, yaw CCW),
        held for `validity_ms` of controller time."""
        g = GAITS[gait] if isinstance(gait, str) else int(gait)
        p = None if pose is None else _ptr(np.asarray(pose, np.float32), ctypes.c_float)
        self._lib.hc_set_motion(self._h, g, body_height_mm, stride_mm, step_height_mm,
                                duty_x255, speed_x255, vx, vy, wz, p, validity_ms)

    def step(self, dt_ms: int, q_present) -> tuple[bool, np.ndarray, np.ndarray, dict]:
        """One control tick. Returns (send, q_goal rad, clamped, info); when `send` is
        False the servos should keep their previous goal."""
        self._fb[:] = q_present
        r = self._lib.hc_step(self._h, dt_ms, _ptr(self._fb, ctypes.c_float),
                              _ptr(self._goal, ctypes.c_float),
                              _ptr(self._clamped, ctypes.c_uint8), _ptr(self._info, ctypes.c_int))
        if r < 0:
            raise ValueError("joint feedback outside the servo map")
        s, fault, src, gate, valid, complete = (int(x) for x in self._info)
        info = {"state": STATES[s] if s < len(STATES) else s,
                "fault": FAULTS[fault] if fault < len(FAULTS) else fault,
                "source": src, "motion_gate": bool(gate), "goal_valid": bool(valid),
                "complete": bool(complete)}
        return bool(r), self._goal.copy(), self._clamped.astype(bool), info
