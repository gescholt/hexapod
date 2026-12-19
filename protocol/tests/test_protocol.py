"""Host tests for the wire protocol, including shared golden-vector checks."""

from __future__ import annotations

import json
import struct
from pathlib import Path

import pytest

from hexapod_protocol import (
    DecodeError,
    Header,
    MsgType,
    VERSION_MAJOR,
    VERSION_MINOR,
    cobs_decode,
    cobs_encode,
    crc16,
    decode_frame_body,
    encode_frame,
    version_compatible,
)
from hexapod_protocol import api, telemetry as tlm


def test_firmware_state_and_mode_enum_parity():
    assert [(state.name, int(state)) for state in tlm.SafetyState] == [
        ("BOOT", 0),
        ("CONFIG_LOAD", 1),
        ("DISARMED", 2),
        ("ARMING_CHECKS", 3),
        ("STAND_READY", 4),
        ("RC_MANUAL", 5),
        ("CONTACT_TERRAIN", 6),
        ("JETSON_ASSISTED", 7),
        ("MAC_MAINTENANCE", 8),
        ("PASSIVE_POSE_STREAM", 9),
        ("FAULT_SOFT", 10),
        ("FAULT_HARD", 11),
        ("ESTOP", 12),
    ]
    assert list(tlm.CommandSource) == [
        tlm.CommandSource.NONE,
        tlm.CommandSource.RC,
        tlm.CommandSource.JETSON,
        tlm.CommandSource.MAC_MAINTENANCE,
    ]
    assert [int(source) for source in tlm.CommandSource] == [0, 1, 2, 3]
    assert [int(mode) for mode in tlm.ControllerMode] == [0, 1, 2]
    assert [
        api.GAIT_STAND,
        api.GAIT_SIT,
        api.GAIT_TRIPOD,
        api.GAIT_RIPPLE,
        api.GAIT_WAVE,
        api.GAIT_CRAWL,
    ] == list(range(6))

VECTORS = json.loads((Path(__file__).parent / "vectors" / "frames.json").read_text())


# --------------------------------------------------------------------------- #
# CRC16
# --------------------------------------------------------------------------- #
def test_crc16_check_value():
    # The canonical CRC-16/CCITT-FALSE check value for "123456789".
    assert crc16(b"123456789") == 0x29B1


@pytest.mark.parametrize("case", VECTORS["crc16_ccitt_false"])
def test_crc16_golden(case):
    assert crc16(bytes.fromhex(case["input"])) == case["crc"]


# --------------------------------------------------------------------------- #
# COBS
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("case", VECTORS["cobs"])
def test_cobs_golden(case):
    decoded = bytes.fromhex(case["decoded"])
    encoded = bytes.fromhex(case["encoded"])
    assert cobs_encode(decoded) == encoded
    assert cobs_decode(encoded) == decoded
    assert 0 not in encoded  # encoded stream is delimiter-safe


@pytest.mark.parametrize("n", [0, 1, 2, 253, 254, 255, 256, 600])
def test_cobs_roundtrip(n):
    data = bytes((i * 7) & 0xFF for i in range(n))
    assert cobs_decode(cobs_encode(data)) == data


def test_cobs_decode_rejects_zero():
    # A 0x00 landing on a code-byte position is malformed COBS.
    with pytest.raises(ValueError):
        cobs_decode(bytes([0x01, 0x00]))


def test_cobs_decode_rejects_overrun():
    # Code points past the end of the buffer.
    with pytest.raises(ValueError):
        cobs_decode(bytes([0x05, 0x11, 0x22]))


# --------------------------------------------------------------------------- #
# Frames
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("case", VECTORS["frames"])
def test_frame_golden_encode(case):
    h = Header(
        msg_type=case["msg_type"],
        msg_id=case["msg_id"],
        flags=case["flags"],
        seq=case["seq"],
        timestamp_ms=case["timestamp_ms"],
    )
    wire = encode_frame(h, bytes.fromhex(case["payload"]))
    assert wire.hex() == case["wire"]


@pytest.mark.parametrize("case", VECTORS["frames"])
def test_frame_golden_decode(case):
    wire = bytes.fromhex(case["wire"])
    assert wire[0] == 0x00 and wire[-1] == 0x00
    header, payload = decode_frame_body(wire[1:-1])
    assert header.msg_type == case["msg_type"]
    assert header.msg_id == case["msg_id"]
    assert header.flags == case["flags"]
    assert header.seq == case["seq"]
    assert header.timestamp_ms == case["timestamp_ms"]
    assert payload == bytes.fromhex(case["payload"])


def test_frame_roundtrip():
    h = Header(msg_type=2, msg_id=42, flags=0x03, seq=7, timestamp_ms=123456)
    payload = bytes([0x10, 0x00, 0x20, 0x00, 0x30])
    wire = encode_frame(h, payload)
    header, out = decode_frame_body(wire[1:-1])
    assert out == payload
    assert header.seq == 7


# --------------------------------------------------------------------------- #
# Corruption rejection
# --------------------------------------------------------------------------- #
def test_decode_rejects_bit_flip():
    h = Header(msg_type=2, msg_id=1, seq=1, timestamp_ms=10)
    wire = bytearray(encode_frame(h, bytes([0xAA, 0xBB, 0xCC])))
    body = bytearray(wire[1:-1])
    body[-3] ^= 0x01  # flip a bit inside the encoded body
    with pytest.raises(DecodeError):
        decode_frame_body(bytes(body))


def test_decode_rejects_bad_magic():
    h = Header(msg_type=0, msg_id=0, seq=0, timestamp_ms=0)
    wire = encode_frame(h, b"")
    body = cobs_decode(wire[1:-1])
    body = bytearray(body)
    body[0] ^= 0xFF  # corrupt magic
    bad = cobs_encode(bytes(body))
    with pytest.raises(DecodeError):
        decode_frame_body(bad)


# --------------------------------------------------------------------------- #
# Protocol version mismatch (4sa.5)
#
# The frame layer is version-CARRYING, not version-GATING: a frame with the
# right magic + CRC but a different protocol version decodes fine (the version
# rides in the header), so the API/handshake layer can diagnose a mismatch
# instead of the decoder silently dropping the frame. These lock that contract
# on the host side; test_version_mismatch.cpp mirrors it on the firmware side.
# --------------------------------------------------------------------------- #
def test_decode_preserves_mismatched_major_version():
    # A frame from a hypothetical future major version still decodes (magic and
    # CRC are valid); the mismatched version is preserved in the header.
    h = Header(msg_type=0, msg_id=api.MSG_HELLO, seq=3, timestamp_ms=0)
    h.version_major = VERSION_MAJOR + 7
    h.version_minor = VERSION_MINOR + 2
    wire = encode_frame(h, b"")
    header, payload = decode_frame_body(wire[1:-1])
    assert header.version_major == VERSION_MAJOR + 7
    assert header.version_minor == VERSION_MINOR + 2
    assert header.msg_id == api.MSG_HELLO
    assert payload == b""


def test_version_compatible_major_gates():
    # Exact major match (any minor) is compatible; a different major is not.
    assert version_compatible(VERSION_MAJOR, VERSION_MINOR) is True
    assert version_compatible(VERSION_MAJOR, VERSION_MINOR + 5) is True
    assert version_compatible(VERSION_MAJOR + 1, VERSION_MINOR) is False
    assert version_compatible(VERSION_MAJOR + 1, 0) is False


def test_hello_response_surfaces_firmware_version():
    # The diagnostic surface: a HELLO reply carries the firmware's protocol
    # version in both the frame header and the payload, so a host on a different
    # version can detect the mismatch from the handshake.
    fw_major, fw_minor = VERSION_MAJOR + 3, VERSION_MINOR + 1
    payload = bytes([fw_major, fw_minor, 0, 1, 0]) + b"HexNav\x00"
    resp = Header(msg_type=int(MsgType.RESPONSE), msg_id=api.MSG_HELLO, seq=1)
    wire = encode_frame(resp, payload)
    header, body = decode_frame_body(wire[1:-1])
    info = api.parse_hello(body)
    assert (info.proto_major, info.proto_minor) == (fw_major, fw_minor)
    assert not version_compatible(info.proto_major, info.proto_minor)


def test_decode_rejects_truncation():
    h = Header(msg_type=0, msg_id=0, seq=0, timestamp_ms=0)
    wire = encode_frame(h, bytes([0x01, 0x02, 0x03]))
    body = wire[1:-1]
    with pytest.raises(DecodeError):
        decode_frame_body(body[:5])  # chop the body short


# --------------------------------------------------------------------------- #
# Schema-version detection
# --------------------------------------------------------------------------- #
def test_decoded_header_exposes_schema_version():
    """A decoded frame surfaces the magic + schema version for negotiation."""
    from hexapod_protocol.framing import MAGIC, VERSION_MAJOR, VERSION_MINOR

    h = Header(msg_type=2, msg_id=1, seq=3, timestamp_ms=99)
    wire = encode_frame(h, bytes([0xDE, 0xAD]))
    header, _ = decode_frame_body(wire[1:-1])
    assert header.magic == MAGIC
    assert header.version_major == VERSION_MAJOR
    assert header.version_minor == VERSION_MINOR


def test_schema_version_mismatch_is_detectable():
    """A client can detect an incompatible major version from the header."""
    from hexapod_protocol.framing import VERSION_MAJOR

    h = Header(msg_type=2, msg_id=1, seq=0, timestamp_ms=0)
    h.version_major = VERSION_MAJOR + 1  # firmware speaks a newer major schema
    wire = encode_frame(h, b"")  # CRC still valid for the bumped version
    header, _ = decode_frame_body(wire[1:-1])
    # Decoding succeeds (CRC ok) but the major version differs -> caller rejects.
    assert header.version_major != VERSION_MAJOR


# --------------------------------------------------------------------------- #
# USB API v0
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("case", VECTORS["api"]["cases"])
def test_api_request_golden(case):
    # build_command must reproduce the golden request bytes.
    wire = api.build_command(case["msg_id"], seq=case["seq"])
    assert wire.hex() == case["request"]


def test_api_parse_hello():
    case = next(c for c in VECTORS["api"]["cases"] if c["name"] == "hello")
    header, payload = api.parse_response(bytes.fromhex(case["response"]))
    info = api.parse_hello(payload)
    dev = VECTORS["api"]["device"]
    assert header.seq == case["seq"]
    assert info.fw_major == dev["fw_major"]
    assert info.fw_minor == dev["fw_minor"]
    assert info.fw_patch == dev["fw_patch"]
    assert info.device_name == dev["device_name"]


def test_api_parse_status():
    case = next(c for c in VECTORS["api"]["cases"] if c["name"] == "get_status")
    header, payload = api.parse_response(bytes.fromhex(case["response"]))
    st = api.parse_status(payload)
    want = VECTORS["api"]["status"]
    assert st.uptime_ms == want["uptime_ms"]
    assert st.state == want["state"]
    assert st.dxl_power == want["dxl_power"]
    assert st.dxl_power_control == want["dxl_power_control"]
    assert st.battery_mv == want["battery_mv"]
    assert st.watchdog_missed == want["watchdog_missed"]
    assert st.reset_cause == want["reset_cause"]
    assert st.last_reset_watchdog_missed == want["last_reset_watchdog_missed"]
    assert st.last_reset_progress_marker == want["last_reset_progress_marker"]
    assert st.control_stack_free_words == want["control_stack_free_words"]
    assert st.dxl_stack_free_words == want["dxl_stack_free_words"]
    assert st.last_reset_control_progress == want["last_reset_control_progress"]
    assert st.last_reset_safety_state == want["last_reset_safety_state"]
    assert st.dxl_power_transitions == want["dxl_power_transitions"]
    assert st.hil_output_disabled is True
    assert st.hil_flags == want["hil_flags"]
    assert st.blocked_power_enable == want["blocked_power_enable"]
    assert st.blocked_torque_enable == want["blocked_torque_enable"]
    assert st.blocked_goal_write == want["blocked_goal_write"]
    assert st.blocked_dxl_write == want["blocked_dxl_write"]
    assert st.last_goal_sequence == want["last_goal_sequence"]
    assert st.last_goal_count == want["last_goal_count"]
    assert st.last_fault_reason == want["last_fault_reason"]
    assert st.last_fault_timestamp_ms == want["last_fault_timestamp_ms"]
    assert st.last_fatal_reason == want["last_fatal_reason"]
    assert st.last_fatal_stage == want["last_fatal_stage"]
    assert st.last_fatal_task_name == want["last_fatal_task_name"]
    assert st.last_fault_stack_pointer == want["last_fault_stack_pointer"]
    assert st.last_fault_exception_return == want["last_fault_exception_return"]
    assert [
        st.last_fault_r0,
        st.last_fault_r1,
        st.last_fault_r2,
        st.last_fault_r3,
        st.last_fault_r12,
        st.last_fault_lr,
        st.last_fault_pc,
        st.last_fault_xpsr,
    ] == want["last_fault_registers"]


def test_api_parse_legacy_status_defaults_reset_cause():
    st = api.parse_status(bytes.fromhex("40e201000202182e00000000"))
    assert st.reset_cause == 0
    assert st.last_reset_watchdog_missed == 0
    assert st.last_reset_progress_marker == 0
    assert st.control_stack_free_words == 0
    assert st.dxl_stack_free_words == 0
    assert st.last_reset_control_progress == 0
    assert st.last_reset_safety_state == 0
    assert st.dxl_power_transitions == 0
    assert st.hil_output_disabled is False
    assert st.hil_flags == 0
    assert st.blocked_power_enable == 0
    assert st.blocked_torque_enable == 0
    assert st.blocked_goal_write == 0
    assert st.blocked_dxl_write == 0
    assert st.last_goal_sequence == 0
    assert st.last_goal_count == 0
    assert st.last_fault_reason == 0
    assert st.last_fault_timestamp_ms == 0
    assert st.last_fatal_reason == 0
    assert st.last_fatal_task_name == ""
    assert st.last_fault_pc == 0


def test_decode_health_hil_guard_extension():
    legacy = struct.pack("<IBBIH", 123456, 2, 0, 0, 11800)
    extended = legacy + struct.pack(
        "<BIIIIIBBI", 0x1F, 11, 12, 13, 14, 15, 2, 4, 120000
    )

    st = tlm.decode_health(extended)
    assert st.uptime_ms == 123456
    assert st.hil_flags == 0x1F
    assert st.blocked_power_enable == 11
    assert st.blocked_torque_enable == 12
    assert st.blocked_goal_write == 13
    assert st.blocked_dxl_write == 14
    assert st.last_goal_sequence == 15
    assert st.last_goal_count == 2
    assert st.last_fault_reason == 4
    assert st.last_fault_timestamp_ms == 120000

    legacy_status = tlm.decode_health(legacy)
    assert legacy_status.hil_flags == 0
    assert legacy_status.blocked_power_enable == 0
    assert legacy_status.last_fault_reason == 0
    assert legacy_status.last_fault_timestamp_ms == 0


def test_api_parse_capabilities():
    case = next(c for c in VECTORS["api"]["cases"] if c["name"] == "get_capabilities")
    header, payload = api.parse_response(bytes.fromhex(case["response"]))
    caps = api.parse_capabilities(payload)
    dev = VECTORS["api"]["device"]
    assert caps.feature_bits == dev["feature_bits"]
    assert caps.device_name == dev["device_name"]
    assert caps.build_flags == dev["build_flags"]
    assert caps.hil_output_disabled is True


def test_api_unknown_is_error():
    case = next(c for c in VECTORS["api"]["cases"] if c["name"] == "unknown")
    header, payload = api.parse_response(bytes.fromhex(case["response"]))
    assert header.flags & api.FLAG_ERROR
    assert payload == bytes([api.ERR_UNKNOWN_MSG])


_SESSION_BUILDERS = {
    "hello": api.build_hello,
    "heartbeat": api.build_heartbeat,
    "jetson_heartbeat": api.build_jetson_heartbeat,
    "get_status": api.build_get_status,
    "get_capabilities": api.build_get_capabilities,
}


@pytest.mark.parametrize("name", list(_SESSION_BUILDERS))
def test_session_builders_match_golden(name):
    # Dedicated session builders must reproduce the golden request frames.
    case = next(c for c in VECTORS["api"]["cases"] if c["name"] == name)
    wire = _SESSION_BUILDERS[name](seq=case["seq"])
    assert wire.hex() == case["request"]


def test_jetson_heartbeat_response_decodes_like_heartbeat():
    # The JETSON_HEARTBEAT reply mirrors HEARTBEAT (uptime_ms, state); the state
    # byte is how the Jetson learns whether it holds authority (JetsonAssisted).
    case = next(c for c in VECTORS["api"]["cases"] if c["name"] == "jetson_heartbeat")
    header, payload = api.parse_response(bytes.fromhex(case["response"]))
    uptime_ms, state = api.parse_heartbeat(payload)
    want = VECTORS["api"]["status"]
    assert header.seq == case["seq"]
    assert uptime_ms == want["uptime_ms"]
    assert state == want["state"]


_CONFIG_CMD_BUILDERS = {
    "cfg_get_summary": lambda c: api.build_cfg_get_summary(seq=1),
    "cfg_get_block": lambda c: api.build_cfg_get_block(16, 32, seq=2),
    "cfg_set_block": lambda c: api.build_cfg_set_block(
        c["offset"], bytes.fromhex(c["data"]), seq=3
    ),
    "cfg_validate": lambda c: api.build_cfg_validate(seq=4),
    "cfg_commit": lambda c: api.build_cfg_commit(seq=5),
    "cfg_reset_defaults": lambda c: api.build_cfg_reset_defaults(seq=6),
}


@pytest.mark.parametrize("case", VECTORS["config_cmds"]["cases"])
def test_config_command_request_golden(case):
    # The config command builders must reproduce the golden request bytes.
    wire = _CONFIG_CMD_BUILDERS[case["name"]](case)
    assert wire.hex() == case["request"]


def test_config_command_builder_decode_roundtrip():
    # A SET_BLOCK request decodes back to the same offset/len/data via the
    # firmware-mirrored layout ([offset u16, len u16, data]).
    data = bytes(range(8))
    wire = api.build_cfg_set_block(16, data, seq=7)
    header, payload = api.parse_response(wire)
    assert header.msg_id == api.MSG_CFG_SET_BLOCK
    off, length = struct.unpack("<HH", payload[:4])
    assert off == 16 and length == len(data)
    assert payload[4:] == data
    # GET_BLOCK request carries just the window.
    gwire = api.build_cfg_get_block(64, 96, seq=8)
    _, gpayload = api.parse_response(gwire)
    assert struct.unpack("<HH", gpayload[:4]) == (64, 96)


def test_parse_cfg_result_and_block_ack():
    assert api.parse_cfg_result(bytes([api.CFG_OK])).ok is True
    assert api.parse_cfg_result(bytes([api.CFG_VOLATILE])).ok is False
    assert api.parse_cfg_result(b"").ok is False  # defensive default
    ack = api.parse_cfg_block_ack(struct.pack("<HH", 12, 34))
    assert ack.offset == 12 and ack.length == 34
    assert api.parse_cfg_block_ack(b"\x01") == api.CfgBlockAck(0, 0)


_CONTROL_BUILDERS = {
    "estop": lambda: api.build_estop(seq=1),
    "clear_fault": lambda: api.build_clear_fault(seq=2),
    "set_arming_disarm": lambda: api.build_set_arming(False, seq=3),
    "set_arming_arm": lambda: api.build_set_arming(True, seq=4),
    "set_mode_disarmed": lambda: api.build_set_mode(2, seq=5),
    "set_mode_estop": lambda: api.build_set_mode(12, seq=6),
}


@pytest.mark.parametrize("case", VECTORS["control"]["cases"])
def test_control_request_golden(case):
    # The safety-control builders must reproduce the golden request bytes.
    wire = _CONTROL_BUILDERS[case["name"]]()
    assert wire.hex() == case["request"]


def test_parse_control_result():
    cr = api.parse_control_result(bytes([api.CTRL_OK, 12, 2]))
    assert cr.ok and cr.state == 12 and cr.fault == 2
    rej = api.parse_control_result(bytes([api.CTRL_REJECTED, 4, 0]))
    assert rej.rejected and not rej.ok
    bad = api.parse_control_result(bytes([api.CTRL_BAD_REQUEST]))
    assert bad.result == api.CTRL_BAD_REQUEST and bad.state == 0


_MOTION_BUILDERS = {
    "set_gait_tripod": lambda: api.build_set_gait(api.GAIT_TRIPOD, seq=1),
    "set_gait_params": lambda: api.build_set_gait_params(40, 60, 30, 128, 160, seq=2),
    "set_body_twist": lambda: api.build_set_body_twist(0.5, -0.25, 1.0, seq=3),
    "set_body_pose": lambda: api.build_set_body_pose(10, -20, 15, 5, -5, 10, seq=4),
    "stop_motion": lambda: api.build_stop_motion(seq=5),
}


@pytest.mark.parametrize("case", VECTORS["motion"]["cases"])
def test_motion_request_golden(case):
    # The motion builders must reproduce the golden request bytes.
    wire = _MOTION_BUILDERS[case["name"]]()
    assert wire.hex() == case["request"]


def test_parse_motion_result():
    mr = api.parse_motion_result(bytes([api.MOTION_OK, 5, 1]))
    assert mr.ok and mr.state == 5 and mr.motion_allowed
    rej = api.parse_motion_result(bytes([api.MOTION_REJECTED, 5, 0]))
    assert rej.rejected and not rej.motion_allowed
    bad = api.parse_motion_result(bytes([api.MOTION_BAD_REQUEST]))
    assert bad.result == api.MOTION_BAD_REQUEST and not bad.motion_allowed


_FEATURE_BUILDERS = {
    "feature_get": lambda: api.build_feature_get(seq=1),
    "feature_set_enable": lambda: api.build_feature_set(
        api.FEATURE_FOOT_CONTACT, True, seq=2
    ),
    "feature_set_disable": lambda: api.build_feature_set(
        api.FEATURE_SENSOR_POLLING, False, seq=3
    ),
    "feature_get_reasons": lambda: api.build_feature_get_reasons(seq=4),
    "feature_reset_defaults": lambda: api.build_feature_reset_defaults(seq=5),
}


@pytest.mark.parametrize("case", VECTORS["feature"]["cases"])
def test_feature_request_golden(case):
    # The feature-flag builders must reproduce the golden request bytes.
    wire = _FEATURE_BUILDERS[case["name"]]()
    assert wire.hex() == case["request"]


def test_parse_feature_list():
    # FEATURE_GET layout: [state, count, {id, available, enabled, reason} x count]
    payload = (
        bytes([2, 2])
        + bytes([api.FEATURE_FOOT_CONTACT, 1, 1, api.FEATURE_REASON_NONE])
        + bytes([api.FEATURE_TERRAIN_LEVELING, 0, 0, api.FEATURE_REASON_DEPENDENCY_OFF])
    )
    fl = api.parse_feature_list(payload)
    assert fl.state == 2 and len(fl.features) == 2
    fc = fl.get(api.FEATURE_FOOT_CONTACT)
    assert fc.available and fc.enabled and fc.reason == api.FEATURE_REASON_NONE
    tl = fl.get(api.FEATURE_TERRAIN_LEVELING)
    assert not tl.enabled and tl.reason == api.FEATURE_REASON_DEPENDENCY_OFF


def test_parse_feature_list_reset_layout():
    # FEATURE_RESET_DEFAULTS prefixes a result byte before [state, count, ...].
    payload = bytes([api.FEATURE_OK, 3, 1]) + bytes(
        [api.FEATURE_SENSOR_POLLING, 1, 1, api.FEATURE_REASON_NONE]
    )
    fl = api.parse_feature_list(payload)
    assert fl.state == 3 and len(fl.features) == 1
    sp = fl.get(api.FEATURE_SENSOR_POLLING)
    assert sp.available and sp.enabled


def test_parse_feature_reasons():
    payload = (
        bytes([4, 2])
        + bytes([api.FEATURE_FOOT_CONTACT, api.FEATURE_REASON_HARDWARE_MISSING])
        + bytes([api.FEATURE_PASSIVE_POSE, api.FEATURE_REASON_NOT_IMPLEMENTED])
    )
    fr = api.parse_feature_reasons(payload)
    assert fr.state == 4 and len(fr.reasons) == 2
    assert fr.reasons[0].feature == api.FEATURE_FOOT_CONTACT
    assert fr.reasons[0].reason == api.FEATURE_REASON_HARDWARE_MISSING


def test_parse_feature_set_result():
    ok = api.parse_feature_set_result(
        bytes(
            [api.FEATURE_OK, 2, api.FEATURE_FOOT_CONTACT, 1, 1, api.FEATURE_REASON_NONE]
        )
    )
    assert ok.ok and ok.feature == api.FEATURE_FOOT_CONTACT and ok.enabled
    rej = api.parse_feature_set_result(
        bytes(
            [
                api.FEATURE_REJECTED,
                4,
                api.FEATURE_TERRAIN_LEVELING,
                0,
                0,
                api.FEATURE_REASON_HARDWARE_MISSING,
            ]
        )
    )
    assert rej.rejected and not rej.available
    assert rej.reason == api.FEATURE_REASON_HARDWARE_MISSING
    bad = api.parse_feature_set_result(bytes([api.FEATURE_BAD_REQUEST]))
    assert bad.result == api.FEATURE_BAD_REQUEST and not bad.enabled


_SENSOR_BUILDERS = {
    "contact_enable": lambda: api.build_contact_enable(seq=1),
    "contact_disable": lambda: api.build_contact_disable(seq=2),
    "contact_set_thresholds": lambda: api.build_contact_set_thresholds(
        3, 1200, 800, 1500, seq=3
    ),
    "leveling_enable": lambda: api.build_leveling_enable(seq=4),
    "leveling_disable": lambda: api.build_leveling_disable(seq=5),
    "leveling_set_params": lambda: api.build_leveling_set_params(5000, 200, 64, seq=6),
    "i2c_scan": lambda: api.build_i2c_scan(seq=7),
    "i2c_get_topology": lambda: api.build_i2c_get_topology(seq=8),
    "sensor_get_status": lambda: api.build_sensor_get_status(seq=9),
    "sensor_set_rate": lambda: api.build_sensor_set_rate(50, seq=10),
    "contact_calibrate": lambda: api.build_contact_calibrate(2, seq=11),
    "contact_calibrate_all": lambda: api.build_contact_calibrate(
        api.SENSOR_CALIBRATE_ALL, seq=12
    ),
    "sensor_calibrate": lambda: api.build_sensor_calibrate(seq=13),
}


@pytest.mark.parametrize("case", VECTORS["sensor"]["cases"])
def test_sensor_request_golden(case):
    # The sensor/contact/leveling builders must reproduce the golden bytes.
    wire = _SENSOR_BUILDERS[case["name"]]()
    assert wire.hex() == case["request"]


def test_parse_sensor_feature_result():
    ok = api.parse_sensor_feature_result(
        bytes([api.SENSOR_OK, 2, 1, 1, api.FEATURE_REASON_NONE])
    )
    assert ok.ok and ok.available and ok.enabled
    rej = api.parse_sensor_feature_result(
        bytes([api.SENSOR_REJECTED, 2, 0, 0, api.FEATURE_REASON_HARDWARE_MISSING])
    )
    assert rej.rejected and not rej.enabled
    assert rej.reason == api.FEATURE_REASON_HARDWARE_MISSING
    bad = api.parse_sensor_feature_result(bytes([api.SENSOR_BAD_REQUEST]))
    assert bad.result == api.SENSOR_BAD_REQUEST and not bad.enabled


def test_parse_contact_threshold_result():
    ok = api.parse_contact_threshold_result(
        struct.pack("<BBHHH", api.SENSOR_OK, 3, 1200, 800, 1500)
    )
    assert ok.ok and ok.foot == 3
    assert ok.near == 1200 and ok.touch == 800 and ok.load == 1500
    bad = api.parse_contact_threshold_result(bytes([api.SENSOR_BAD_REQUEST]))
    assert bad.result == api.SENSOR_BAD_REQUEST and not bad.ok


def test_parse_leveling_params_result():
    ok = api.parse_leveling_params_result(
        struct.pack("<BHHH", api.SENSOR_OK, 5000, 200, 64)
    )
    assert ok.ok and ok.max_tilt_mdeg == 5000
    assert ok.rate_mdeg_s == 200 and ok.response_x255 == 64
    bad = api.parse_leveling_params_result(bytes([api.SENSOR_BAD_REQUEST]))
    assert bad.result == api.SENSOR_BAD_REQUEST and not bad.ok


def test_parse_i2c_scan_result():
    ok = api.parse_i2c_scan_result(struct.pack("<BH", api.SENSOR_OK, 7))
    assert ok.ok and ok.scan_seq == 7
    bad = api.parse_i2c_scan_result(bytes([api.SENSOR_BAD_REQUEST]))
    assert bad.result == api.SENSOR_BAD_REQUEST and not bad.ok


def test_parse_i2c_topology_result():
    payload = bytearray([1, 1, api.SENSOR_NUM_CHANNELS])
    for ch in range(api.SENSOR_NUM_CHANNELS):
        if ch == 2:
            payload += bytes([1, 1, 1, 2, 1])  # present board
        else:
            payload += bytes([0, 0, 0, 0, 0])
    topo = api.parse_i2c_topology_result(bytes(payload))
    assert topo.mux_present and topo.eeprom_present
    assert len(topo.channels) == api.SENSOR_NUM_CHANNELS
    assert topo.channels[2].vcnl_present and topo.channels[2].lps_present
    assert topo.channels[2].device_count == 2 and topo.channels[2].state == 1
    assert not topo.channels[0].scanned
    short = api.parse_i2c_topology_result(b"")
    assert short.channels == []


def test_parse_sensor_status_result():
    payload = bytearray([api.SENSOR_NUM_FEET, 0x05, 1])
    for foot in range(api.SENSOR_NUM_FEET):
        if foot == 2:
            payload += struct.pack("<BBHhB", 3, 210, 1234, -50, 0x04)
        else:
            payload += struct.pack("<BBHhB", 0, 0, 0, 0, 0)
    status = api.parse_sensor_status_result(bytes(payload))
    assert status.present_mask == 0x05 and status.polling_enabled
    assert len(status.feet) == api.SENSOR_NUM_FEET
    f = status.feet[2]
    assert f.state == 3 and f.confidence == 210
    assert f.proximity == 1234 and f.pressure_delta == -50
    assert f.loaded and not f.stale
    short = api.parse_sensor_status_result(b"")
    assert short.feet == []


def test_parse_sensor_rate_result():
    ok = api.parse_sensor_rate_result(struct.pack("<BH", api.SENSOR_OK, 50))
    assert ok.ok and ok.rate_hz == 50
    bad = api.parse_sensor_rate_result(bytes([api.SENSOR_BAD_REQUEST]))
    assert bad.result == api.SENSOR_BAD_REQUEST and not bad.ok


def test_parse_sensor_calibrate_result():
    ok = api.parse_sensor_calibrate_result(bytes([api.SENSOR_OK, 0x3F]))
    assert ok.ok and ok.mask == 0x3F
    rej = api.parse_sensor_calibrate_result(bytes([api.SENSOR_REJECTED, 0x3F]))
    assert not rej.ok and rej.mask == 0x3F
    bad = api.parse_sensor_calibrate_result(bytes([api.SENSOR_BAD_REQUEST]))
    assert bad.result == api.SENSOR_BAD_REQUEST and not bad.ok


_MAINT_BUILDERS = {
    "enter_maintenance": lambda: api.build_enter_maintenance(seq=1),
    "exit_maintenance": lambda: api.build_exit_maintenance(0x01020304, seq=2),
    "maint_heartbeat": lambda: api.build_maint_heartbeat(0x01020304, seq=3),
    "set_leg_target": lambda: api.build_set_leg_target(0, 120, -30, -45, seq=4),
    "set_joint_target": lambda: api.build_set_joint_target(2, 1, 3000, seq=5),
}


@pytest.mark.parametrize("case", VECTORS["maintenance"]["cases"])
def test_maintenance_request_golden(case):
    # The maintenance-lock builders must reproduce the golden request bytes.
    wire = _MAINT_BUILDERS[case["name"]]()
    assert wire.hex() == case["request"]


def test_parse_maint_result():
    ent = api.parse_maint_result(bytes([api.MAINT_OK, 2, 0x04, 0x03, 0x02, 0x01]))
    assert ent.ok and ent.state == 2 and ent.token == 0x01020304
    busy = api.parse_maint_result(bytes([api.MAINT_BUSY, 2]))
    assert busy.busy and busy.token == 0
    bad = api.parse_maint_result(bytes([api.MAINT_BAD_TOKEN, 8]))
    assert bad.bad_token
    err = api.parse_maint_result(bytes([api.MAINT_BAD_REQUEST]))
    assert err.result == api.MAINT_BAD_REQUEST and err.state == 0


def test_parse_leg_target_result():
    ok = api.parse_leg_target_result(
        bytes([api.MAINT_TARGET_OK, 8, 1, 0, 0]) + struct.pack("<HHH", 2048, 2100, 1990)
    )
    assert ok.ok and ok.reachable and ok.ticks == (2048, 2100, 1990)
    unreach = api.parse_leg_target_result(
        bytes([api.MAINT_TARGET_UNREACHABLE, 8, 0, 0, 0])
        + struct.pack("<HHH", 1024, 1024, 3072)
    )
    assert not unreach.reachable and unreach.result == api.MAINT_TARGET_UNREACHABLE
    rej = api.parse_leg_target_result(bytes([api.MAINT_TARGET_REJECTED, 2]))
    assert rej.result == api.MAINT_TARGET_REJECTED and rej.ticks == (0, 0, 0)


def test_parse_joint_target_result():
    ok = api.parse_joint_target_result(
        bytes([api.MAINT_TARGET_OK, 8, 0, 0]) + struct.pack("<H", 2389)
    )
    assert ok.ok and ok.tick == 2389 and not ok.clamped_high
    clamp = api.parse_joint_target_result(
        bytes([api.MAINT_TARGET_OK, 8, 0, 1]) + struct.pack("<H", 3072)
    )
    assert clamp.clamped_high and clamp.tick == 3072
    rej = api.parse_joint_target_result(bytes([api.MAINT_TARGET_REJECTED, 2]))
    assert rej.result == api.MAINT_TARGET_REJECTED and rej.tick == 0


def test_build_set_all_joint_targets_roundtrip():
    angles = list(range(-800, 1000, 100))  # 18 distinct in-range values
    assert len(angles) == 18
    wire = api.build_set_all_joint_targets(angles, seq=11)
    # 14-byte header + 36-byte payload; msg id sits in the maintenance block.
    hdr, payload = decode_frame_body(wire[1:-1])
    assert hdr.msg_id == api.MSG_SET_ALL_JOINT_TARGETS == 0x55
    assert list(struct.unpack("<18h", payload)) == angles


def test_build_set_all_joint_targets_requires_18():
    with pytest.raises(ValueError):
        api.build_set_all_joint_targets([0] * 17)


def test_maintenance_control_mode_roundtrip():
    wire = api.build_set_maint_control_mode(
        api.MAINT_CONTROL_GAIT_PIPELINE, seq=12
    )
    hdr, payload = decode_frame_body(wire[1:-1])
    assert hdr.msg_id == api.MSG_SET_MAINT_CONTROL_MODE == 0x56
    assert payload == bytes([api.MAINT_CONTROL_GAIT_PIPELINE])

    result = api.parse_maint_control_mode_result(
        bytes([api.MAINT_TARGET_OK, 8, api.MAINT_CONTROL_GAIT_PIPELINE])
    )
    assert result.ok and result.state == 8
    assert result.mode == api.MAINT_CONTROL_GAIT_PIPELINE

    with pytest.raises(ValueError):
        api.build_set_maint_control_mode(2)


def test_parse_all_joint_target_result():
    ok = api.parse_all_joint_target_result(
        bytes([api.MAINT_TARGET_OK, 8, 18, 0x00, 0x00, 0x00])
    )
    assert ok.ok and ok.stored_count == 18 and ok.clamp_mask == 0
    # clamp mask is little-endian across 3 bytes (bit = leg*3 + joint).
    clamp = api.parse_all_joint_target_result(
        bytes([api.MAINT_TARGET_OK, 8, 18, 0x01, 0x00, 0x02])
    )
    assert clamp.clamp_mask == 0x020001 and clamp.stored_count == 18
    rej = api.parse_all_joint_target_result(bytes([api.MAINT_TARGET_REJECTED, 2]))
    assert rej.result == api.MAINT_TARGET_REJECTED and rej.stored_count == 0


_DXL_BUILDERS = {
    "dxl_scan": lambda: api.build_dxl_scan(1, 18, seq=1),
    "dxl_ping": lambda: api.build_dxl_ping(5, seq=2),
    "dxl_torque": lambda: api.build_dxl_torque(True, seq=3),
    "dxl_get_servo_profile": lambda: api.build_dxl_get_servo_profile(12, seq=4),
    "dxl_get_result": lambda: api.build_dxl_get_result(7, seq=5),
    "dxl_get_param": lambda: api.build_dxl_get_param(
        3, api.DXL_PARAM_CCW_ANGLE_LIMIT, seq=6
    ),
    "dxl_set_param": lambda: api.build_dxl_set_param(
        5, api.DXL_PARAM_MOVING_SPEED, 1000, seq=7
    ),
    "dxl_set_servo_limits": lambda: api.build_dxl_set_servo_limits(7, 100, 3900, seq=8),
    "dxl_read_register": lambda: api.build_dxl_read_register(3, 36, 2, seq=9),
    "dxl_write_register": lambda: api.build_dxl_write_register(
        5, 6, 2, 100, is_eeprom=True, seq=10
    ),
    "dxl_power": lambda: api.build_dxl_power(True, seq=11),
}


@pytest.mark.parametrize("case", VECTORS["dxl"]["cases"])
def test_dxl_request_golden(case):
    # The DXL maintenance builders must reproduce the golden request bytes.
    wire = _DXL_BUILDERS[case["name"]]()
    assert wire.hex() == case["request"]


def test_parse_dxl_submit():
    acc = api.parse_dxl_submit(
        bytes([api.DXL_SUBMIT_ACCEPTED, 7, api.DXL_SLOT_PENDING])
    )
    assert acc.accepted and acc.job_id == 7 and acc.slot == api.DXL_SLOT_PENDING
    busy = api.parse_dxl_submit(bytes([api.DXL_SUBMIT_BUSY, 0, api.DXL_SLOT_RUNNING]))
    assert not busy.accepted and busy.result == api.DXL_SUBMIT_BUSY
    rej = api.parse_dxl_submit(bytes([api.DXL_SUBMIT_REJECTED]))
    assert rej.result == api.DXL_SUBMIT_REJECTED and rej.job_id == 0


def test_parse_dxl_result_pending_and_scan():
    pend = api.parse_dxl_result(bytes([api.DXL_SLOT_PENDING, api.DXL_CODE_OK, 0]))
    assert not pend.done and pend.slot == api.DXL_SLOT_PENDING and pend.servos() == []

    # A DONE scan result: count=2 then two 6-byte servo records.
    data = bytes([2, 1, 29, 0, 40, 1, 1, 2, 30, 0, 42, 2, 2])
    done = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, len(data)]) + data
    )
    assert done.done and done.code == api.DXL_CODE_OK
    servos = done.servos()
    assert len(servos) == 2
    assert servos[0] == api.DxlServoRecord(1, 29, 40, 1, 1)
    assert servos[1] == api.DxlServoRecord(2, 30, 42, 2, 2)


def test_parse_dxl_result_not_found():
    nf = api.parse_dxl_result(bytes([api.DXL_SLOT_DONE, api.DXL_CODE_NOT_FOUND, 0]))
    assert nf.done and nf.code == api.DXL_CODE_NOT_FOUND and nf.servos() == []


def test_parse_dxl_power_result():
    # A DONE DXL_POWER result: [power_on(1), has_control(1)].
    data = bytes([1, 1])
    done = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, len(data)]) + data
    )
    pr = done.power()
    assert pr is not None and pr.power_on and pr.has_control
    off = api.parse_dxl_result(bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, 2, 0, 1]))
    pr_off = off.power()
    assert pr_off is not None and not pr_off.power_on and pr_off.has_control
    # Not-yet-DONE slot yields no decode.
    pend = api.parse_dxl_result(bytes([api.DXL_SLOT_PENDING, api.DXL_CODE_OK, 0]))
    assert pend.power() is None


def test_parse_dxl_get_param_result():
    # [param, table, len, value(i32)] -> CcwAngleLimit=4, legacy table, 2 bytes.
    data = struct.pack("<BBBi", api.DXL_PARAM_CCW_ANGLE_LIMIT, 1, 2, 3000)
    res = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, len(data)]) + data
    )
    pv = res.param()
    assert pv is not None
    assert pv.param == api.DXL_PARAM_CCW_ANGLE_LIMIT
    assert pv.table_kind == 1 and pv.length == 2 and pv.value == 3000
    # A signed value (e.g. HomingOffset) round-trips through the i32 decode.
    sdata = struct.pack("<BBBi", api.DXL_PARAM_HOMING_OFFSET, 2, 4, -128)
    sres = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, len(sdata)]) + sdata
    )
    assert sres.param().value == -128
    # Pending result yields no param decode.
    assert (
        api.parse_dxl_result(bytes([api.DXL_SLOT_PENDING, api.DXL_CODE_OK, 0])).param()
        is None
    )


def test_parse_dxl_set_param_result():
    # [param, len, written(i32), readback(i32), verified].
    data = struct.pack("<BBiiB", api.DXL_PARAM_MOVING_SPEED, 2, 1000, 1000, 1)
    res = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, len(data)]) + data
    )
    sp = res.set_param()
    assert sp is not None
    assert sp.param == api.DXL_PARAM_MOVING_SPEED and sp.length == 2
    assert sp.written == 1000 and sp.readback == 1000 and sp.verified
    # A verify mismatch is surfaced.
    bad = struct.pack("<BBiiB", api.DXL_PARAM_MOVING_SPEED, 2, 1000, 999, 0)
    badres = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_VERIFY_FAILED, len(bad)]) + bad
    )
    assert badres.code == api.DXL_CODE_VERIFY_FAILED
    assert not badres.set_param().verified


def test_dxl_goal_position_logical_param_id_is_stable():
    assert api.DXL_PARAM_GOAL_POSITION == 24
    assert api.DXL_PARAM_COUNT == 25


def test_parse_dxl_servo_limits_result():
    # [table, min(i32), max(i32), verified].
    data = struct.pack("<BiiB", 2, 100, 3900, 1)
    res = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, len(data)]) + data
    )
    lim = res.servo_limits()
    assert lim is not None
    assert lim.table_kind == 2 and lim.min_tick == 100
    assert lim.max_tick == 3900 and lim.verified


def test_parse_dxl_read_register_result():
    # [addr(u16), len, value(i32)].
    data = struct.pack("<HBi", 36, 2, 2048)
    res = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, len(data)]) + data
    )
    rv = res.read_register()
    assert rv is not None
    assert rv.address == 36 and rv.length == 2 and rv.value == 2048
    # Pending result yields no decode.
    assert (
        api.parse_dxl_result(
            bytes([api.DXL_SLOT_PENDING, api.DXL_CODE_OK, 0])
        ).read_register()
        is None
    )


def test_parse_dxl_write_register_result():
    # [addr(u16), len, written(i32), readback(i32), verified].
    data = struct.pack("<HBiiB", 6, 2, 100, 100, 1)
    res = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_OK, len(data)]) + data
    )
    wr = res.write_register()
    assert wr is not None
    assert wr.address == 6 and wr.length == 2
    assert wr.written == 100 and wr.readback == 100 and wr.verified
    # A verify mismatch surfaces.
    bad = struct.pack("<HBiiB", 6, 2, 100, 99, 0)
    badres = api.parse_dxl_result(
        bytes([api.DXL_SLOT_DONE, api.DXL_CODE_VERIFY_FAILED, len(bad)]) + bad
    )
    assert badres.code == api.DXL_CODE_VERIFY_FAILED
    assert not badres.write_register().verified


_PASSIVE_BUILDERS = {
    "passive_enter": lambda: api.build_passive_enter(seq=1),
    "passive_exit": lambda: api.build_passive_exit(seq=2),
    "passive_set_stream_rate": lambda: api.build_passive_set_stream_rate(100, seq=3),
    "passive_zero_reference": lambda: api.build_passive_zero_reference(seq=4),
}


@pytest.mark.parametrize("case", VECTORS["passive"]["cases"])
def test_passive_request_golden(case):
    # The passive pose builders must reproduce the golden request bytes.
    wire = _PASSIVE_BUILDERS[case["name"]]()
    assert wire.hex() == case["request"]


def test_parse_passive_result():
    ok = api.parse_passive_result(bytes([api.PASSIVE_OK, 9]))
    assert ok.ok and ok.state == 9
    rej = api.parse_passive_result(bytes([api.PASSIVE_REJECTED, 4]))
    assert rej.rejected and rej.state == 4
    bad = api.parse_passive_result(bytes([api.PASSIVE_BAD_REQUEST]))
    assert bad.result == api.PASSIVE_BAD_REQUEST and not bad.ok


def test_parse_passive_rate_result():
    ok = api.parse_passive_rate_result(struct.pack("<BBH", api.PASSIVE_OK, 9, 100))
    assert ok.ok and ok.state == 9 and ok.rate_hz == 100
    bad = api.parse_passive_rate_result(bytes([api.PASSIVE_BAD_REQUEST]))
    assert bad.result == api.PASSIVE_BAD_REQUEST and not bad.ok


# --------------------------------------------------------------------------- #
# Telemetry stream decoders
# --------------------------------------------------------------------------- #
from hexapod_protocol import telemetry  # noqa: E402


@pytest.mark.parametrize("case", VECTORS["telemetry"]["cases"])
def test_telemetry_golden_decode(case):
    # decode_stream must reproduce the expected fields from the golden payload.
    sid = telemetry.stream_id_from_name(case["stream"])
    rec = telemetry.decode_stream(int(sid), bytes.fromhex(case["payload"]))
    if case["name"] == "joint_state":
        assert isinstance(rec, telemetry.JointStateTelemetry)
        assert len(rec.joints) == len(case["joints"])
        for got, want in zip(rec.joints, case["joints"]):
            assert got.leg == want["leg"]
            assert got.joint == want["joint"]
            assert got.angle_centideg == want["angle_centideg"]
    elif case["name"] == "servo_goals":
        assert isinstance(rec, telemetry.ServoGoalsTelemetry)
        assert len(rec.goals) == len(case["goals"])
        for got, want in zip(rec.goals, case["goals"]):
            assert got.leg == want["leg"]
            assert got.joint == want["joint"]
            assert got.angle_centideg == want["angle_centideg"]
            assert got.clamped == want["clamped"]
    elif case["name"] == "servo_status":
        assert isinstance(rec, telemetry.ServoStatusTelemetry)
        assert len(rec.servos) == len(case["servos"])
        for got, want in zip(rec.servos, case["servos"]):
            assert got.id == want["id"]
            assert got.position == want["position"]
            assert got.velocity == want["velocity"]
            assert got.load == want["load"]
            assert got.voltage_mv == want["voltage_mv"]
            assert got.temperature_c == want["temperature_c"]
            assert got.hardware_error == want["hardware_error"]
            assert got.torque_enabled == want["torque_enabled"]
    elif case["name"] == "leg_state":
        assert isinstance(rec, telemetry.LegStateTelemetry)
        assert len(rec.legs) == len(case["legs"])
        for got, want in zip(rec.legs, case["legs"]):
            assert got.leg == want["leg"]
            assert got.foot_x_mm == want["foot_x_mm"]
            assert got.foot_y_mm == want["foot_y_mm"]
            assert got.foot_z_mm == want["foot_z_mm"]
            assert got.reachable == want["reachable"]
            assert got.clamped == want["clamped"]
    elif case["name"] == "controller_state":
        assert isinstance(rec, telemetry.ControllerStateTelemetry)
        for field_name, want in case["expect"].items():
            got = getattr(rec, field_name)
            if isinstance(want, float):
                assert got == pytest.approx(want, abs=1e-6)
            else:
                assert got == want
        raw = case["raw"]
        assert rec.raw.gimbal == raw["gimbal"]
        assert rec.raw.pot == raw["pot"]
        assert rec.raw.encoder == raw["encoder"]
        assert rec.raw.switches == raw["switches"]
        assert rec.raw.buttons == raw["buttons"]
        assert rec.raw.toggles == raw["toggles"]
    elif case["name"] == "rc_diagnostics":
        assert isinstance(rec, telemetry.RcDiagnosticsTelemetry)
        for field_name, want in case["expect"].items():
            assert getattr(rec, field_name) == want
        assert rec.raw_ticks == case["raw_ticks"]
        ls = case["link_stats"]
        for field_name, want in ls.items():
            assert getattr(rec.link_stats, field_name) == want
        # Derived signed-dBm helpers: active_antenna=1 selects antenna 2.
        assert rec.link_stats.up_rssi_dbm == -ls["up_rssi_ant2"]
        assert rec.link_stats.down_rssi_dbm == -ls["down_rssi"]


def test_decode_joint_state_fields():
    # count(1) then leg, joint, angle_centideg(int16): center, +30deg, -45deg.
    payload = bytes([3]) + struct.pack("<BBh", 0, 0, 0)
    payload += struct.pack("<BBh", 1, 1, 3000)
    payload += struct.pack("<BBh", 2, 2, -4500)
    js = telemetry.decode_joint_state(payload)
    assert len(js.joints) == 3
    assert js.joints[0].angle_deg == 0.0 and js.joints[0].joint_name == "coxa"
    assert js.joints[1].angle_deg == 30.0 and js.joints[1].joint_name == "femur"
    assert js.joints[2].angle_deg == -45.0 and js.joints[2].joint_name == "tibia"
    # Defensive: empty / short payloads yield a partial record, not an error.
    assert telemetry.decode_joint_state(b"").joints == []
    assert telemetry.decode_joint_state(bytes([2, 0, 0, 0])).joints == []


def test_joint_state_via_decode_stream():
    payload = bytes([1]) + struct.pack("<BBh", 5, 2, -1234)
    rec = telemetry.decode_stream(int(telemetry.StreamId.JOINT_STATE), payload)
    assert isinstance(rec, telemetry.JointStateTelemetry)
    assert rec.joints[0].leg == 5 and rec.joints[0].angle_centideg == -1234


def test_decode_servo_goals_fields():
    # count(1) then leg, joint, angle_centideg(int16), flags(1).
    payload = bytes([3]) + struct.pack("<BBhB", 0, 0, 0, 0)
    payload += struct.pack("<BBhB", 1, 1, 3000, 1)
    payload += struct.pack("<BBhB", 2, 2, -4500, 0)
    sg = telemetry.decode_servo_goals(payload)
    assert len(sg.goals) == 3
    assert sg.goals[0].angle_deg == 0.0 and not sg.goals[0].clamped
    assert sg.goals[1].angle_deg == 30.0 and sg.goals[1].clamped
    assert sg.goals[1].joint_name == "femur"
    assert sg.goals[2].angle_deg == -45.0 and not sg.goals[2].clamped
    # Defensive: empty / short payloads yield a partial record, not an error.
    assert telemetry.decode_servo_goals(b"").goals == []
    assert telemetry.decode_servo_goals(bytes([2, 0, 0, 0, 0])).goals == []


def test_servo_goals_via_decode_stream():
    payload = bytes([1]) + struct.pack("<BBhB", 5, 2, -1234, 1)
    rec = telemetry.decode_stream(int(telemetry.StreamId.SERVO_GOALS), payload)
    assert isinstance(rec, telemetry.ServoGoalsTelemetry)
    assert rec.goals[0].leg == 5 and rec.goals[0].angle_centideg == -1234
    assert rec.goals[0].clamped is True


def test_decode_leg_state_fields():
    # count(1) then leg, foot_x/y/z(int16), flags(1): reachable+unclamped,
    # then unreachable+clamped.
    payload = bytes([2]) + struct.pack("<BhhhB", 0, 127, 0, -45, 0x01)
    payload += struct.pack("<BhhhB", 3, 400, -20, 30, 0x02)
    ls = telemetry.decode_leg_state(payload)
    assert len(ls.legs) == 2
    assert ls.legs[0].leg == 0 and ls.legs[0].foot_x_mm == 127
    assert ls.legs[0].foot_z_mm == -45
    assert ls.legs[0].reachable and not ls.legs[0].clamped
    assert ls.legs[1].leg == 3 and ls.legs[1].foot_y_mm == -20
    assert not ls.legs[1].reachable and ls.legs[1].clamped
    # Defensive: empty / short payloads yield a partial record, not an error.
    assert telemetry.decode_leg_state(b"").legs == []
    assert telemetry.decode_leg_state(bytes([2, 0, 0, 0])).legs == []


def test_leg_state_via_decode_stream():
    payload = bytes([1]) + struct.pack("<BhhhB", 4, -100, 50, -33, 0x03)
    rec = telemetry.decode_stream(int(telemetry.StreamId.LEG_STATE), payload)
    assert isinstance(rec, telemetry.LegStateTelemetry)
    assert rec.legs[0].leg == 4 and rec.legs[0].foot_x_mm == -100
    assert rec.legs[0].reachable and rec.legs[0].clamped


def test_decode_servo_status_includes_torque_enable():
    # count(1) then 14 bytes/servo: id,pos(u32),vel(i16),load(i16),volt(u16),
    # temp(i8),err(u8),torque(u8). Two servos: torque on/off.
    payload = bytes([2])
    payload += struct.pack("<BIhhHbBB", 1, 2048, 12, -34, 1200, 31, 0, 1)
    payload += struct.pack("<BIhhHbBB", 7, 1700, -5, 0, 1180, 29, 0, 0)
    rec = telemetry.decode_servo_status(payload)
    assert len(rec.servos) == 2
    assert rec.servos[0].id == 1 and rec.servos[0].torque_enabled is True
    assert rec.servos[0].velocity == 12 and rec.servos[0].load == -34
    assert rec.servos[0].temperature_c == 31
    assert rec.servos[1].id == 7 and rec.servos[1].torque_enabled is False
    # Defensive: a short final record is dropped, not an error.
    assert telemetry.decode_servo_status(bytes([1, 0])).servos == []


def test_decode_hw_error_bits():
    assert telemetry.decode_hw_error(0x00) == []
    assert telemetry.decode_hw_error(0x01) == ["input voltage"]
    assert telemetry.decode_hw_error(0x04) == ["overheating"]
    assert telemetry.decode_hw_error(0x20) == ["overload"]
    # Multiple bits, reported low bit first.
    assert telemetry.decode_hw_error(0x21) == ["input voltage", "overload"]
    # bit1 is unused on MX(2.0); it is ignored.
    assert telemetry.decode_hw_error(0x02) == []


def test_telemetry_stream_count_includes_joint_state():
    # api_stats carries one dropped counter per stream; new streams (hil_status
    # 12, benchmark 13, imu 14) are appended without renumbering.
    assert telemetry.NUM_STREAMS == 15
    assert telemetry.stream_id_from_name("imu") == telemetry.StreamId.IMU == 14
    assert (
        telemetry.stream_id_from_name("joint_state") == telemetry.StreamId.JOINT_STATE
    )
    assert (
        telemetry.stream_id_from_name("servo_goals") == telemetry.StreamId.SERVO_GOALS
    )
    assert telemetry.stream_id_from_name("leg_state") == telemetry.StreamId.LEG_STATE
    assert (
        telemetry.stream_id_from_name("controller_state")
        == telemetry.StreamId.CONTROLLER_STATE
    )
    assert (
        telemetry.stream_id_from_name("rc_diagnostics")
        == telemetry.StreamId.RC_DIAGNOSTICS
    )
    assert telemetry.stream_id_from_name("hil_status") == telemetry.StreamId.HIL_STATUS


def test_decode_api_stats_with_rx_health_tail():
    # tx_backlog(4), dropped(4) x NUM_STREAMS, then the hexapod_src-lv6 rx tail:
    # rx_frames(4), rx_bad(4), rx_overflow(4).
    dropped = list(range(telemetry.NUM_STREAMS))
    payload = struct.pack("<I", 3)
    payload += b"".join(struct.pack("<I", d) for d in dropped)
    payload += struct.pack("<III", 1000, 7, 2)
    rec = telemetry.decode_api_stats(payload)
    assert rec.tx_backlog == 3
    assert rec.dropped_per_stream == dropped
    assert rec.rx_frames == 1000
    assert rec.rx_bad == 7
    assert rec.rx_overflow == 2
    # Firmware that predates the tail had 12 streams: counters default to zero.
    legacy_payload = struct.pack("<I", 3) + b"".join(struct.pack("<I", d) for d in range(12))
    legacy = telemetry.decode_api_stats(legacy_payload)
    assert legacy.dropped_per_stream == list(range(12))
    assert legacy.rx_frames == 0 and legacy.rx_bad == 0 and legacy.rx_overflow == 0
    # Firmware with fewer streams than this host (13 or 14) still decodes the tail.
    for n in (13, 14):
        older = struct.pack("<I", 3) + b"".join(struct.pack("<I", d) for d in range(n))
        older += struct.pack("<III", 1000, 7, 2)
        rec_n = telemetry.decode_api_stats(older)
        assert rec_n.dropped_per_stream == list(range(n))
        assert (rec_n.rx_frames, rec_n.rx_bad, rec_n.rx_overflow) == (1000, 7, 2)
    # Routed through the generic stream decoder as well.
    rec2 = telemetry.decode_stream(int(telemetry.StreamId.API_STATS), payload)
    assert isinstance(rec2, telemetry.ApiStatsTelemetry)
    assert rec2.rx_overflow == 2


def test_decode_hil_status_records_blocked_goal_ticks():
    payload = struct.pack("<BBIIIII", 0x1F, 2, 15, 11, 12, 13, 14)
    payload += struct.pack("<BiBi", 1, 2048, 2, 3072)
    rec = telemetry.decode_hil_status(payload)
    assert rec.hil_flags == 0x1F
    assert rec.last_goal_sequence == 15
    assert rec.blocked_power_enable == 11
    assert rec.blocked_torque_enable == 12
    assert rec.blocked_goal_write == 13
    assert rec.blocked_dxl_write == 14
    assert [(goal.id, goal.tick) for goal in rec.goals] == [(1, 2048), (2, 3072)]
    assert isinstance(
        telemetry.decode_stream(int(telemetry.StreamId.HIL_STATUS), payload),
        telemetry.HilStatusTelemetry,
    )


# --------------------------------------------------------------------------- #
# Controller command group (oha.4)
# --------------------------------------------------------------------------- #
_CONTROLLER_BUILDERS = {
    "controller_get_state": lambda: api.build_controller_get_state(seq=1),
    "controller_get_bindings": lambda: api.build_controller_get_bindings(seq=2),
    "controller_set_bindings_default": lambda: api.build_controller_set_bindings(
        api.ControllerBindings(), seq=3
    ),
}


@pytest.mark.parametrize("case", VECTORS["controller"]["cases"])
def test_controller_request_golden(case):
    # The controller builders must reproduce the golden request bytes.
    wire = _CONTROLLER_BUILDERS[case["name"]]()
    assert wire.hex() == case["request"]


def test_controller_bindings_round_trip():
    # serialize -> parse must reproduce the current 83-byte binding table.
    b = api.ControllerBindings()
    wire = api.serialize_controller_bindings(b)
    assert len(wire) == api.CONTROLLER_BINDINGS_LEN
    back = api.parse_controller_bindings(wire)
    assert back == b
    # A non-default table also round-trips, including invert + deadband scaling.
    b.walk_forward = api.ControllerAxisBinding(api.AXIS_POT2, True, 0.123)
    b.tricks[0] = api.ControllerTrickBinding(api.BOOL_NAV2_RIGHT, api.TRICK_DANCE_LOOP)
    back2 = api.parse_controller_bindings(api.serialize_controller_bindings(b))
    assert back2.walk_forward.source == api.AXIS_POT2
    assert back2.walk_forward.invert is True
    assert back2.walk_forward.deadband == pytest.approx(0.123, abs=1e-3)
    assert back2.tricks[0].source == api.BOOL_NAV2_RIGHT
    assert back2.tricks[0].trick == api.TRICK_DANCE_LOOP


def test_legacy_controller_bindings_insert_spider_attack_binding():
    current = api.serialize_controller_bindings(api.ControllerBindings())
    legacy = bytearray(current[:api.CONTROLLER_LEGACY_BINDINGS_LEN])
    trick_offset = 13 * 4 + 2 + 11
    legacy[trick_offset + 6 * 2 : trick_offset + 6 * 2 + 2] = bytes(
        [api.BOOL_NAV2_LEFT, api.TRICK_LEAN_LOOK]
    )
    legacy[trick_offset + 7 * 2 : trick_offset + 7 * 2 + 2] = bytes(
        [api.BOOL_NAV2_CENTER, api.TRICK_DANCE_LOOP]
    )

    parsed = api.parse_controller_bindings(bytes(legacy))
    assert parsed.tricks[6] == api.ControllerTrickBinding(
        api.BOOL_NAV2_LEFT, api.TRICK_LEAN_LOOK
    )
    assert parsed.tricks[7] == api.ControllerTrickBinding(
        api.BOOL_NAV2_RIGHT, api.TRICK_SPIDER_ATTACK
    )
    assert parsed.tricks[8] == api.ControllerTrickBinding(
        api.BOOL_NAV2_CENTER, api.TRICK_DANCE_LOOP
    )


def test_controller_default_bindings_match_set_payload():
    # The SET_BINDINGS golden payload carries the serialized default table.
    case = next(
        c
        for c in VECTORS["controller"]["cases"]
        if c["name"] == "controller_set_bindings_default"
    )
    payload = api.serialize_controller_bindings(api.ControllerBindings())
    assert payload.hex() == case["bindings"]


def test_parse_controller_result():
    ok = api.parse_controller_result(bytes([api.CONTROLLER_OK]))
    assert ok.ok and ok.result == api.CONTROLLER_OK
    bad = api.parse_controller_result(bytes([api.CONTROLLER_BAD_REQUEST]))
    assert not bad.ok and bad.result == api.CONTROLLER_BAD_REQUEST
    empty = api.parse_controller_result(b"")
    assert empty.result == api.CONTROLLER_BAD_REQUEST


def test_parse_controller_state_matches_telemetry():
    # The CONTROLLER_GET_STATE response payload is identical to the
    # controller_state telemetry stream, so api.parse_controller_state reuses
    # the telemetry decoder.
    case = next(
        c for c in VECTORS["telemetry"]["cases"] if c["name"] == "controller_state"
    )
    rec = api.parse_controller_state(bytes.fromhex(case["payload"]))
    assert isinstance(rec, telemetry.ControllerStateTelemetry)
    assert rec.mode == case["expect"]["mode"]
    assert rec.twist_vx == pytest.approx(case["expect"]["twist_vx"], abs=1e-6)


# --------------------------------------------------------------------------- #
# RobotConfig decoder + servo-map / tick<->angle helpers
# --------------------------------------------------------------------------- #
from hexapod_protocol import config as cfgmod  # noqa: E402

CFG = VECTORS["config"]


def test_config_payload_size_matches_vector():
    assert cfgmod.CONFIG_PAYLOAD_SIZE == CFG["payload_size"]
    assert len(bytes.fromhex(CFG["default_payload"])) == CFG["payload_size"]


def test_default_config_encode_matches_golden():
    # The host default + serializer must reproduce the firmware's exact bytes.
    payload = cfgmod.encode_robot_config(cfgmod.default_robot_config())
    assert payload.hex() == CFG["default_payload"]
    assert crc16(payload) == CFG["default_payload_crc"]


def test_decode_robot_config_golden_fields():
    cfg = cfgmod.decode_robot_config(bytes.fromhex(CFG["default_payload"]))
    assert cfg.schema_version == CFG["schema_version"]
    assert cfg.robot_name == CFG["robot_name"]
    assert cfg.feature_defaults == CFG["feature_defaults"]
    assert cfg.links.coxa_cmm == CFG["links"]["coxa_cmm"]
    assert cfg.links.femur_cmm == CFG["links"]["femur_cmm"]
    assert cfg.links.tibia_cmm == CFG["links"]["tibia_cmm"]
    assert cfg.gait.body_height_mm == CFG["gait"]["body_height_mm"]
    assert cfg.gait.gait == CFG["gait"]["gait"]
    assert len(cfg.servos) == cfgmod.NUM_SERVOS
    assert len(cfg.legs) == cfgmod.NUM_LEGS
    assert len(cfg.rc_input.channels) == cfgmod.NUM_RC_ANALOG_INPUTS
    assert len(cfg.feet) == cfgmod.NUM_FOOT_SENSORS
    assert cfg.rc_input.channels[0].source == 1
    assert cfg.rc_input.channels[0].min_raw == -1000
    assert cfg.rc_input.channels[0].center_raw == 0
    assert cfg.rc_input.channels[0].max_raw == 1000
    assert cfg.rc_input.channels[0].deadband_x255 == 13
    assert cfg.rc_input.channels[0].filter_tau_ms == 60
    assert cfg.rc_input.channels[0].expo_x255 == 0
    assert cfg.rc_input.channels[4].type == cfgmod.RC_UNIPOLAR_ANALOG
    assert cfg.rc_input.channels[4].filter_tau_ms == 120
    assert cfg.body_command.max_forward_milli == 1000
    assert cfg.body_command.max_reverse_milli == 1000
    assert cfg.body_command.forward_accel_milli_per_s == 1200
    assert cfg.body_command.forward_decel_milli_per_s == 1800
    assert cfg.body_command.pose_translation_rate_mm_per_s == 60
    assert cfg.body_command.pose_rotation_rate_millirad_per_s == 500
    for want in CFG["servos"]:
        s = cfg.servos[want["index"]]
        assert s.id == want["id"]
        assert s.leg == want["leg"]
        assert s.joint == want["joint"]
        assert s.sign == want["sign"]
        assert s.trim_ticks == want["trim_ticks"]
        assert s.min_tick == want["min_tick"]
        assert s.max_tick == want["max_tick"]


def test_decode_robot_config_roundtrip():
    cfg = cfgmod.default_robot_config()
    again = cfgmod.decode_robot_config(cfgmod.encode_robot_config(cfg))
    assert again == cfg


def _legacy_sequential_config():
    legacy = cfgmod.default_robot_config()
    legacy.links = cfgmod.LinkLengths(5608, 6651, 2486)
    legacy.geometry = cfgmod.BodyGeometry(12700, -4455, 2100)
    for index, servo in enumerate(legacy.servos):
        servo.id = index + 1
        servo.leg = index // cfgmod.JOINTS_PER_LEG
        servo.joint = index % cfgmod.JOINTS_PER_LEG
        servo.sign = 1
        servo.trim_ticks = 0
        servo.min_tick = 1024
        servo.max_tick = 3072
    legacy.gait = cfgmod.GaitDefaults(40, 60, 30, 128, 128, 0)
    return legacy


def test_decode_robot_config_migrates_v3_and_v4_payloads():
    current = cfgmod.encode_robot_config(_legacy_sequential_config())
    rc_offset = (
        cfgmod.LEGACY_CONFIG_PAYLOAD_SIZE_V3
        - cfgmod.NUM_FOOT_SENSORS * (4 + 2 + 2 + 2 + 1)
        - 4
    )
    rc_bytes = cfgmod.NUM_RC_ANALOG_INPUTS * 15
    body_bytes = 28

    v3 = bytearray(
        current[:rc_offset] + current[rc_offset + rc_bytes + body_bytes :]
    )
    struct.pack_into("<H", v3, 0, cfgmod.LEGACY_SCHEMA_VERSION_V3)
    v3_config = cfgmod.decode_robot_config(bytes(v3))
    assert v3_config.schema_version == cfgmod.SCHEMA_VERSION
    assert v3_config.rc_input.channels[0].filter_tau_ms == 60
    assert v3_config.body_command.forward_accel_milli_per_s == 1200

    v4 = bytearray(
        current[: rc_offset + rc_bytes]
        + current[rc_offset + rc_bytes + body_bytes :]
    )
    struct.pack_into("<H", v4, 0, cfgmod.LEGACY_SCHEMA_VERSION_V4)
    v4_config = cfgmod.decode_robot_config(bytes(v4))
    assert v4_config.schema_version == cfgmod.SCHEMA_VERSION
    assert v4_config.rc_input.channels[0].filter_tau_ms == 60
    assert v4_config.body_command.forward_accel_milli_per_s == 1200


def test_decode_robot_config_migrates_v5_kinematics_preserving_servos():
    legacy = _legacy_sequential_config()
    legacy.schema_version = cfgmod.LEGACY_SCHEMA_VERSION_V5
    legacy.robot_name = "LegacyV5"
    legacy.servos[6].trim_ticks = 77  # physical ID 7
    legacy.servos[6].min_tick = 1300
    legacy.servos[6].max_tick = 2800
    legacy.gait.stride_len_mm = 80
    legacy.rc_input.channels[0].filter_tau_ms = 85

    migrated = cfgmod.decode_robot_config(cfgmod.encode_robot_config(legacy))

    assert migrated.schema_version == cfgmod.SCHEMA_VERSION
    assert migrated.robot_name == "LegacyV5"
    # Measured CAD kinematics replace the stale v5 model...
    assert migrated.links.tibia_cmm == 11716
    assert migrated.geometry.home_radius_cmm == 12675
    assert migrated.gait.stride_len_mm == 60
    assert migrated.gait.body_height_mm == 132
    # ...while measured servo calibration survives.
    assert migrated.servos[6].id == 7
    assert migrated.servos[6].trim_ticks == 77
    assert migrated.servos[6].min_tick == 1300
    assert migrated.servos[6].max_tick == 2800
    assert migrated.rc_input.channels[0].filter_tau_ms == 85
    assert cfgmod.validate_robot_config(migrated) == []


def test_decode_robot_config_corrects_v6_mark_iii_profile():
    legacy = cfgmod.default_robot_config()
    legacy.schema_version = cfgmod.LEGACY_SCHEMA_VERSION_V6
    wrong_ids = [7, 9, 11, 8, 10, 12, 14, 16, 18, 2, 4, 6, 19, 3, 5, 13, 15, 17]
    for servo, wrong_id in zip(legacy.servos, wrong_ids):
        servo.id = wrong_id
    legacy.servos[4].trim_ticks = 412
    legacy.links = cfgmod.LinkLengths(5200, 6600, 13300)
    legacy.geometry = cfgmod.BodyGeometry(14700, -2500, 0)

    migrated = cfgmod.decode_robot_config(cfgmod.encode_robot_config(legacy))

    assert [servo.id for servo in migrated.servos] == list(range(1, 19))
    assert migrated.links == cfgmod.LinkLengths(5200, 6651, 11716)
    assert migrated.geometry == cfgmod.BodyGeometry(12675, -13173, 0)
    assert migrated.servos[4].trim_ticks == 0
    assert migrated.servos[4].sign == 1
    assert migrated.servos[4].min_tick == 1024
    assert migrated.servos[4].max_tick == 3072
    assert cfgmod.validate_robot_config(migrated) == []


def test_decode_robot_config_corrects_v7_mark_iii_profile():
    legacy = cfgmod.default_robot_config()
    legacy.schema_version = cfgmod.LEGACY_SCHEMA_VERSION_V7
    legacy.links = cfgmod.LinkLengths(5200, 6600, 13300)
    legacy.geometry = cfgmod.BodyGeometry(14700, -2500, 0)
    legacy.servos[5].sign = -1
    legacy.servos[5].trim_ticks = -1038
    legacy.gait.body_height_mm = 60

    migrated = cfgmod.decode_robot_config(cfgmod.encode_robot_config(legacy))

    assert migrated.schema_version == cfgmod.SCHEMA_VERSION
    assert migrated.links == cfgmod.LinkLengths(5200, 6651, 11716)
    assert migrated.servos[5].sign == 1
    assert migrated.servos[5].trim_ticks == 0
    assert migrated.gait.body_height_mm == 132
    assert cfgmod.validate_robot_config(migrated) == []


def test_decode_robot_config_migrates_v8_kinematics_preserving_servos():
    legacy = cfgmod.default_robot_config()
    legacy.schema_version = cfgmod.LEGACY_SCHEMA_VERSION_V8
    legacy.links = cfgmod.LinkLengths(5608, 6651, 2486)
    legacy.geometry = cfgmod.BodyGeometry(12700, -4455, 2100)
    legacy.gait.body_height_mm = 40
    legacy.servos[5].sign = -1
    legacy.servos[5].trim_ticks = -212
    legacy.servos[5].min_tick = 1100
    legacy.servos[5].max_tick = 2900

    migrated = cfgmod.decode_robot_config(cfgmod.encode_robot_config(legacy))

    assert migrated.schema_version == cfgmod.SCHEMA_VERSION
    assert migrated.links == cfgmod.LinkLengths(5200, 6651, 11716)
    assert migrated.geometry == cfgmod.BodyGeometry(12675, -13173, 0)
    assert migrated.gait.body_height_mm == 132
    # Measured servo calibration preserved exactly.
    assert migrated.servos[5].sign == -1
    assert migrated.servos[5].trim_ticks == -212
    assert migrated.servos[5].min_tick == 1100
    assert migrated.servos[5].max_tick == 2900
    assert cfgmod.validate_robot_config(migrated) == []


def test_calibration_config_validation_matches_firmware_rules():
    import copy

    config = cfgmod.default_robot_config()
    assert cfgmod.validate_robot_config(config) == []

    no_home_radius = copy.deepcopy(config)
    no_home_radius.geometry.home_radius_cmm = 0
    assert "home radius" in "\n".join(cfgmod.validate_robot_config(no_home_radius))

    unreachable_home = copy.deepcopy(config)
    unreachable_home.geometry.home_radius_cmm = 30000
    assert "two-link reach" in "\n".join(
        cfgmod.validate_robot_config(unreachable_home)
    )

    invalid_servo = copy.deepcopy(config)
    invalid_servo.servos[0].min_tick = invalid_servo.servos[0].max_tick
    assert "min tick" in "\n".join(cfgmod.validate_robot_config(invalid_servo))

    invalid_sensor = copy.deepcopy(config)
    invalid_sensor.feet[0].enabled = 1
    invalid_sensor.feet[0].near_thresh = 100
    invalid_sensor.feet[0].touch_thresh = 300
    invalid_sensor.feet[0].load_thresh = 200
    assert "load threshold" in "\n".join(cfgmod.validate_robot_config(invalid_sensor))

    invalid_rc = copy.deepcopy(config)
    invalid_rc.rc_input.channels[0].center_raw = invalid_rc.rc_input.channels[0].min_raw
    assert "centered range" in "\n".join(cfgmod.validate_robot_config(invalid_rc))

    invalid_limits = copy.deepcopy(config)
    invalid_limits.body_command.forward_accel_milli_per_s = 0
    assert "forward acceleration" in "\n".join(
        cfgmod.validate_robot_config(invalid_limits)
    )


def test_decode_robot_config_rejects_bad_length_and_schema():
    with pytest.raises(cfgmod.ConfigDecodeError):
        cfgmod.decode_robot_config(b"\x00" * (cfgmod.CONFIG_PAYLOAD_SIZE - 1))
    payload = bytearray(cfgmod.encode_robot_config(cfgmod.default_robot_config()))
    payload[0] = 0x63  # bogus schema version (low byte)
    with pytest.raises(cfgmod.ConfigDecodeError):
        cfgmod.decode_robot_config(bytes(payload))


@pytest.mark.parametrize("case", CFG["tick_to_angle"])
def test_tick_to_angle_golden(case):
    cfg = cfgmod.default_robot_config()
    smap = cfgmod.ServoMap(cfg)
    ang = smap.tick_to_angle(case["leg"], case["joint"], case["tick"])
    assert ang == pytest.approx(case["angle_rad"], abs=1e-9)
    assert ang * cfgmod.RAD_TO_DEG == pytest.approx(case["angle_deg"], abs=1e-6)


@pytest.mark.parametrize("case", CFG["angle_to_tick"])
def test_angle_to_tick_golden(case):
    cfg = cfgmod.default_robot_config()
    smap = cfgmod.ServoMap(cfg)
    cmd = smap.angle_to_tick(
        case["leg"], case["joint"], case["angle_deg"] * cfgmod.DEG_TO_RAD
    )
    assert cmd.tick == case["tick"]
    assert cmd.clamped_low == case["clamped_low"]
    assert cmd.clamped_high == case["clamped_high"]


def test_tick_angle_roundtrip_within_travel():
    # Inside the configured travel window the conversion round-trips to the tick.
    cfg = cfgmod.default_robot_config()
    smap = cfgmod.ServoMap(cfg)
    for tick in (1024, 1500, 2048, 2600, 3072):
        ang = smap.tick_to_angle(0, 1, tick)
        cmd = smap.angle_to_tick(0, 1, ang)
        assert cmd.tick == tick
        assert not cmd.clamped_low and not cmd.clamped_high


def test_servo_map_lookup_and_unmapped():
    cfg = cfgmod.default_robot_config()
    smap = cfgmod.ServoMap(cfg)
    assert smap.servo_for(0, 0).id == 1  # left-rear coxa
    assert smap.servo_for(0, 1).id == 2  # left-rear femur
    assert smap.servo_for_id(3).leg == 0 and smap.servo_for_id(3).joint == 2
    assert smap.servo_for_id(13).leg == 4 and smap.servo_for_id(13).joint == 0
    assert smap.servo_for(9, 0) is None  # leg out of range
    assert smap.tick_to_angle(9, 0, 2048) == 0.0
    assert smap.angle_to_tick(9, 0, 0.5).unmapped


def test_config_summary_decode():
    payload = (
        struct.pack(
            "<HHH",
            cfgmod.SCHEMA_VERSION,
            cfgmod.CONFIG_PAYLOAD_SIZE,
            cfgmod.CFG_BLOCK_MAX,
        )
        + bytes([0x03])  # persistent + staged valid
        + struct.pack("<I", cfgmod.FEAT_SENSOR_POLLING)
        + b"HexNav".ljust(cfgmod.ROBOT_NAME_LEN, b"\x00")
    )
    summary = cfgmod.decode_config_summary(payload)
    assert summary.schema_version == cfgmod.SCHEMA_VERSION
    assert summary.payload_size == cfgmod.CONFIG_PAYLOAD_SIZE
    assert summary.block_max == cfgmod.CFG_BLOCK_MAX
    assert summary.persistent and summary.staged_valid
    assert summary.feature_defaults == cfgmod.FEAT_SENSOR_POLLING
    assert summary.robot_name == "HexNav"


def test_config_block_reassembly():
    # Window the default payload into CFG_BLOCK_MAX-sized CFG_GET_BLOCK responses
    # and reassemble it back into the same RobotConfig.
    payload = cfgmod.encode_robot_config(cfgmod.default_robot_config())
    asm = cfgmod.ConfigBlockAssembler(len(payload))
    off = 0
    while off < len(payload):
        n = min(cfgmod.CFG_BLOCK_MAX, len(payload) - off)
        block_resp = struct.pack("<HH", off, n) + payload[off : off + n]
        assert not asm.complete
        asm.add_block_response(block_resp)
        off += n
    assert asm.complete
    assert asm.payload() == payload
    assert asm.decode() == cfgmod.default_robot_config()


def test_config_block_decode_and_bounds():
    off, data = cfgmod.decode_config_block(struct.pack("<HH", 4, 3) + b"\xaa\xbb\xcc")
    assert off == 4 and data == b"\xaa\xbb\xcc"
    with pytest.raises(cfgmod.ConfigDecodeError):
        cfgmod.decode_config_block(b"\x00\x00")  # too short
    asm = cfgmod.ConfigBlockAssembler(10)
    with pytest.raises(cfgmod.ConfigDecodeError):
        asm.add_block(8, b"\x00\x00\x00\x00")  # runs past the end


def test_servo_status_fallback_matches_joint_state_shape():
    # When the joint_state stream is unavailable, the host reproduces the same
    # mapped angles from raw servo_status ticks via the config servo map.
    cfg = cfgmod.default_robot_config()
    status = telemetry.ServoStatusTelemetry(
        servos=[
            telemetry.ServoStatus(1, 2048, 0, 0, 0, 0, 0),  # left-rear coxa
            telemetry.ServoStatus(2, 1994, 0, 0, 0, 0, 0),  # left-rear femur, +30deg
            telemetry.ServoStatus(4, 1536, 0, 0, 0, 0, 0),  # right-rear coxa
            telemetry.ServoStatus(200, 2048, 0, 0, 0, 0, 0),  # unmapped id -> skipped
        ]
    )
    joints = cfgmod.servo_status_to_joint_angles(cfg, status)
    assert len(joints) == 3  # unmapped servo dropped
    assert joints[0].leg == 0 and joints[0].joint == 0 and joints[0].angle_centideg == 0
    # Zero-centered calibration maps the raw offset directly.
    assert joints[1].leg == 0 and joints[1].joint == 1
    assert joints[1].angle_centideg == round(
        cfgmod.tick_to_angle(cfg.servos[1], 1994) * cfgmod.RAD_TO_DEG * 100
    )
    # All default signs are positive, so a tick below center is negative.
    assert joints[2].leg == 1 and joints[2].joint == 0
    assert joints[2].angle_centideg < 0


def test_servo_status_fallback_clamps_out_of_range_ticks():
    cfg = cfgmod.default_robot_config()
    status = telemetry.ServoStatusTelemetry(
        servos=[telemetry.ServoStatus(1, 99999, 0, 0, 0, 0, 0)]
    )
    joints = cfgmod.servo_status_to_joint_angles(cfg, status)
    # Clamped to 4095 -> same as tick_to_angle(servo, 4095).
    expected = round(
        cfgmod.tick_to_angle(cfg.servos[0], 4095) * cfgmod.RAD_TO_DEG * 100
    )
    assert joints[0].angle_centideg == expected


def test_decode_imu():
    payload = bytes([0x03, 3]) + struct.pack("<hhhH", -150, 275, -17999, 40)
    rec = telemetry.decode_stream(int(telemetry.StreamId.IMU), payload)
    assert isinstance(rec, telemetry.ImuTelemetry)
    assert rec.present and rec.fresh and rec.calibration == 3
    assert (rec.roll_deg, rec.pitch_deg, rec.yaw_deg) == (-1.5, 2.75, -179.99)
    assert rec.age_ms == 40
    stale = telemetry.decode_imu(bytes([0x01, 0]) + struct.pack("<hhhH", 0, 0, 0, 300))
    assert stale.present and not stale.fresh and stale.age_ms == 300
    assert telemetry.decode_imu(b"\x01") == telemetry.ImuTelemetry()
