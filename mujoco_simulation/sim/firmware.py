"""The robot's own firmware, in the loop: the OpenRB-150 gait pipeline and foot contact
estimator compiled for the host and called through ctypes.

    from sim.firmware import Firmware
    fw = Firmware()                      # builds firmware/build/libhexsim_firmware.so once
    fw.set_gait(fw.TRIPOD); fw.set_twist(0.5, 0.0, 0.0)
    q, clamped, feet_B, flags = fw.update(10)   # 18 joint goals (rad), as the servos get them

Sources: the firmware's gait (``src/gait/*.cpp``), config schema, servo map and contact
estimator, the part of the host-portable target (``hexapod::controller_portable``) the
sim calls, linked with no undefined symbols, plus ``firmware/hexsim_firmware.cpp`` (a
C ABI, no logic). The whole portable target does not compile at 1eecca7
(``dxl_params.cpp`` uses ``LogicalParam::GoalPosition``, missing from the enum), and
the sim needs none of the rest. The library is rebuilt when any source is newer. Needs a C++17 compiler (``CXX``, default ``g++``); no
CMake, no Python packages.

Conventions: joint angles are URDF-zero-relative radians after the servo map and its
travel clamp (what ``servo_goals`` publishes), leg-major coxa/femur/tibia, i.e. our
joint order and signs; foot targets are mm in firmware body frame B (x right, y
forward; ours = (y_B, -x_B)). Contact states are the telemetry numbers 0..6.
"""

from __future__ import annotations

import ctypes
import os
import subprocess
from pathlib import Path

import numpy as np

SIM_ROOT = Path(__file__).resolve().parent.parent
FW_ROOT = SIM_ROOT.parent / "firmware" / "openrb150"
SHIM = SIM_ROOT / "firmware" / "hexsim_firmware.cpp"
BUILD = SIM_ROOT / "firmware" / "build"
LIB = BUILD / "libhexsim_firmware.so"

GAITS = {"stand": 0, "sit": 1, "tripod": 2, "ripple": 3, "wave": 4, "crawl": 5}
LEG_SWING, LEG_REACHABLE, LEG_CLAMPED = 1, 2, 4


SOURCES = ("gait/*.cpp", "config/config_schema.cpp", "dxl/servo_map.cpp",
           "sensors/contact_estimator.cpp")


def sources() -> list[Path]:
    """Firmware sources compiled into the library (portable, Arduino-free)."""
    return sorted(p for pattern in SOURCES for p in (FW_ROOT / "src").glob(pattern))


def build(force: bool = False) -> Path:
    """Compile the shared library if it is missing or older than any source."""
    srcs = [*sources(), SHIM]
    headers = list((FW_ROOT / "src").rglob("*.h"))
    newest = max(p.stat().st_mtime for p in srcs + headers)
    if not force and LIB.exists() and LIB.stat().st_mtime >= newest:
        return LIB
    BUILD.mkdir(parents=True, exist_ok=True)
    cxx = os.environ.get("CXX", "g++")
    cmd = [
        cxx, "-std=c++17", "-O2", "-fPIC", "-shared", "-Wl,--no-undefined",
        f"-I{FW_ROOT / 'src'}", f"-I{FW_ROOT / 'lib' / 'ChannelPack'}",
        *map(str, srcs), "-o", str(LIB),
    ]
    tmp = LIB.with_suffix(".so.tmp")
    cmd[-1] = str(tmp)
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"firmware build failed:\n{res.stderr[-4000:]}")
    tmp.replace(LIB)
    return LIB


_lib = None


def _load() -> ctypes.CDLL:
    global _lib
    if _lib is None:
        lib = ctypes.CDLL(str(build()))
        vp, f, i, u32 = ctypes.c_void_p, ctypes.c_float, ctypes.c_int, ctypes.c_uint32
        P = ctypes.POINTER
        sig = {
            "hx_create": ([], vp),
            "hx_destroy": ([vp], None),
            "hx_set_gait": ([vp, i], None),
            "hx_set_params": ([vp, i, i, i, i, i], None),
            "hx_set_twist": ([vp, f, f, f], None),
            "hx_set_body_pose": ([vp, f, f, f, f, f, f], None),
            "hx_reset_phase": ([vp], None),
            "hx_seed_goal": ([vp, i, i], None),
            "hx_update": ([vp, u32, P(f), P(ctypes.c_uint8), P(f), P(ctypes.c_uint8)], i),
            "hx_contact_configure": ([vp, P(ctypes.c_int32), i, i, i], None),
            "hx_contact_update": ([vp, i, i, ctypes.c_int32, i, u32], None),
            "hx_contact_tick": ([vp, u32], None),
            "hx_contact_read": ([vp, P(ctypes.c_uint8), P(ctypes.c_int32), P(ctypes.c_uint8)], None),
        }
        for name, (args, res) in sig.items():
            fn = getattr(lib, name)
            fn.argtypes, fn.restype = args, res
        _lib = lib
    return _lib


def _ptr(a: np.ndarray, ctype):
    return a.ctypes.data_as(ctypes.POINTER(ctype))


class Firmware:
    """One firmware instance (default robot config: the measured CAD profile)."""

    STAND, SIT, TRIPOD, RIPPLE, WAVE, CRAWL = range(6)

    def __init__(self) -> None:
        self._lib = _load()
        self._h = self._lib.hx_create()
        self._q = np.zeros(18, np.float32)
        self._clamped = np.zeros(18, np.uint8)
        self._feet = np.zeros(18, np.float32)
        self._flags = np.zeros(6, np.uint8)
        self._states = np.zeros(6, np.uint8)
        self._deltas = np.zeros(6, np.int32)
        self._conf = np.zeros(6, np.uint8)

    def __del__(self) -> None:
        h, self._h = getattr(self, "_h", None), None
        if h:
            self._lib.hx_destroy(h)

    # --- gait pipeline ------------------------------------------------------
    def set_gait(self, gait: int | str) -> None:
        self._lib.hx_set_gait(self._h, GAITS[gait] if isinstance(gait, str) else int(gait))

    def set_params(self, body_height_mm: int = 132, stride_mm: int = 60, step_height_mm: int = 30,
                   duty_x255: int = 159, speed_x255: int = 128) -> None:
        self._lib.hx_set_params(self._h, body_height_mm, stride_mm, step_height_mm, duty_x255, speed_x255)

    def set_twist(self, vx: float, vy: float, wz: float) -> None:
        """Normalised -1..1: forward, left, yaw CCW (SET_BODY_TWIST's command frame;
        rotated into frame B by the controller's own commandPlanarToBody). The
        controller's command shaper (ramps) is not in the loop."""
        self._lib.hx_set_twist(self._h, vx, vy, wz)

    def set_body_pose(self, x_mm=0.0, y_mm=0.0, z_mm=0.0, roll=0.0, pitch=0.0, yaw=0.0) -> None:
        """Body pose offset in the command frame (x forward, y left, mm; roll about
        forward, pitch about left, yaw; rad), as SET_BODY_POSE carries it."""
        self._lib.hx_set_body_pose(self._h, x_mm, y_mm, z_mm, roll, pitch, yaw)

    def reset_phase(self) -> None:
        self._lib.hx_reset_phase(self._h)

    def update(self, dt_ms: int) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Advance dt_ms: (q (18,) rad, clamped (18,) bool, feet (6, 3) mm in B, leg flags (6,))."""
        self._lib.hx_update(self._h, int(dt_ms), _ptr(self._q, ctypes.c_float),
                            _ptr(self._clamped, ctypes.c_uint8), _ptr(self._feet, ctypes.c_float),
                            _ptr(self._flags, ctypes.c_uint8))
        return (self._q.astype(float), self._clamped.astype(bool),
                self._feet.reshape(6, 3).astype(float), self._flags.copy())

    # --- contact estimator ----------------------------------------------------
    def contact_configure(self, baseline, near: int, touch: int, load: int) -> None:
        b = np.ascontiguousarray(baseline, dtype=np.int32)
        self._lib.hx_contact_configure(self._h, _ptr(b, ctypes.c_int32), int(near), int(touch), int(load))

    def contact_update(self, leg: int, proximity: int, pressure: int, now_ms: int, ok: bool = True) -> None:
        self._lib.hx_contact_update(self._h, leg, int(proximity), int(pressure), int(ok), int(now_ms))

    def contact_tick(self, now_ms: int) -> None:
        self._lib.hx_contact_tick(self._h, int(now_ms))

    def contact_read(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(states (6,) 0..6, pressure deltas (6,), confidence (6,))."""
        self._lib.hx_contact_read(self._h, _ptr(self._states, ctypes.c_uint8),
                                  _ptr(self._deltas, ctypes.c_int32), _ptr(self._conf, ctypes.c_uint8))
        return self._states.astype(int), self._deltas.astype(int), self._conf.astype(int)
