"""The stand-in robot (sim/fake_robot.py) speaks the firmware protocol well enough for the
companion's walking session: maintenance, DXL power/scan/profile/torque, gait pipeline,
twist, and the robot's streams at their rates. Protocol-level, with the monorepo's
hexapod_protocol package (no companion install needed)."""
import socket
import struct
import sys
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim import fake_robot as fr  # noqa: E402  (puts the monorepo's protocol package on the path)
from hexapod_protocol import api  # noqa: E402
from hexapod_protocol import telemetry as tlm  # noqa: E402
from hexapod_protocol.framing import MsgType, decode_frame_body  # noqa: E402


class Link:
    def __init__(self, port: int):
        self.s = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        self.s.sendall(f"HEXAPOD_RELAY/1 {fr.TOKEN}\n".encode())
        assert self.s.recv(3) == b"OK\n"
        self.buf = bytearray()
        self.seq = 0
        self.telemetry: list[tuple[int, int]] = []      # (stream id, robot ms)
        self.token = 0                                  # maintenance lock: heartbeat it
        self.last_hb = 0.0

    def _frames(self):
        while True:
            start = self.buf.find(b"\x00")
            end = self.buf.find(b"\x00", start + 1) if start >= 0 else -1
            if end < 0:
                return
            wire = bytes(self.buf[start:end + 1])
            del self.buf[:end + 1]
            if len(wire) > 2:
                yield decode_frame_body(wire[1:-1])

    def pump(self, seconds: float, want_seq: int | None = None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                self.buf.extend(self.s.recv(65536))
            except TimeoutError:
                pass
            for header, payload in self._frames():
                if header.msg_type == int(MsgType.TELEMETRY):
                    self.telemetry.append((header.msg_id - api.MSG_TELEMETRY_BASE, header.timestamp_ms))
                elif header.seq == want_seq:
                    return payload
        return None

    def call(self, frame_builder, *args):
        if self.token and time.monotonic() - self.last_hb > 0.05:   # client: every 0.25 s
            self.last_hb = time.monotonic()
            self.call(api.build_maint_heartbeat, self.token)
        self.seq = (self.seq + 1) & 0xFF
        self.s.sendall(frame_builder(*args, seq=self.seq))
        payload = self.pump(2.0, self.seq)
        assert payload is not None, frame_builder.__name__
        return payload

    def dxl(self, frame_builder, *args):
        sub = api.parse_dxl_submit(self.call(frame_builder, *args))
        assert sub.accepted, frame_builder.__name__
        for _ in range(200):
            res = api.parse_dxl_result(self.call(api.build_dxl_get_result, sub.job_id))
            if res.done:
                return res
            time.sleep(0.01)
        raise AssertionError("DXL job never finished")


@pytest.fixture(scope="module")
def robot():
    server, sim = fr.serve(port=0, realtime=4.0)
    yield server, sim
    server.stop()
    sim.stop()


def test_walking_session(robot):
    server, sim = robot
    link = Link(server.port)
    assert api.parse_dxl_submit(link.call(api.build_dxl_power, True)).result == api.DXL_SUBMIT_REJECTED  # no lock
    m = api.parse_maint_result(link.call(api.build_enter_maintenance))
    assert m.ok and m.token
    link.token = m.token
    assert link.dxl(api.build_dxl_power, True).power().power_on
    scan = link.dxl(api.build_dxl_scan, 1, 18).servos()
    assert [s.id for s in scan] == list(range(1, 19)) and {s.protocol for s in scan} == {1}
    sp = link.dxl(api.build_dxl_set_param, 1, api.DXL_PARAM_MOVING_SPEED, 482).set_param()
    assert sp.verified and sp.readback == 482
    assert sim.io.pv == pytest.approx(5.76, abs=0.01)
    for sid, rate in ((tlm.StreamId.JOINT_STATE, 50), (tlm.StreamId.CONTACT_STATE, 200)):
        granted = struct.unpack_from("<BBH", link.call(api.build_subscribe, int(sid), rate))
        assert granted[0] == api.SUB_OK and granted[2] == min(rate, fr.RATE_CAP[sid])
    mode = api.parse_maint_control_mode_result(
        link.call(api.build_set_maint_control_mode, api.MAINT_CONTROL_GAIT_PIPELINE))
    assert mode.ok
    assert link.dxl(api.build_dxl_torque, True).code == api.DXL_CODE_OK
    link.call(api.build_set_gait, api.GAIT_TRIPOD)
    link.call(api.build_set_gait_params, 132, 60, 30, 159, 128)
    x0 = sim.d.qpos[0]
    t0 = sim.d.time
    while sim.d.time - t0 < 4.0:                       # 4 s of robot time, forward 0.6
        res = api.parse_motion_result(link.call(api.build_set_body_twist, 0.6, 0.0, 0.0))
        assert res.ok and res.motion_allowed
        link.pump(0.05)
    assert sim.d.qpos[0] - x0 > 0.25                   # the model's +x is forward
    joint_ms = [ms for sid, ms in link.telemetry if sid == tlm.StreamId.JOINT_STATE]
    contact_ms = [ms for sid, ms in link.telemetry if sid == tlm.StreamId.CONTACT_STATE]
    span = (joint_ms[-1] - joint_ms[0]) / 1000
    assert len(joint_ms) / span == pytest.approx(50, rel=0.15)
    assert len(contact_ms) / span == pytest.approx(100, rel=0.15)
    link.token = 0
    assert api.parse_maint_result(link.call(api.build_exit_maintenance, m.token)).ok
    assert not sim.torque and sim.fw is not None


def test_lock_expires(robot):
    server, sim = robot
    link = Link(server.port)
    m = api.parse_maint_result(link.call(api.build_enter_maintenance))
    assert m.ok
    link.dxl(api.build_dxl_power, True)
    time.sleep((fr.MAINT_TTL_MS / 1000 + 0.3) / 4.0)  # robot clock runs 4x
    link.pump(0.1)
    assert api.parse_maint_result(link.call(api.build_maint_heartbeat, m.token)).bad_token
    assert api.parse_dxl_submit(link.call(api.build_dxl_scan, 1, 18)).result == api.DXL_SUBMIT_REJECTED
