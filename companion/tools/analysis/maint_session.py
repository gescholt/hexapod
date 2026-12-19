"""Shared set-up for scripted maintenance tests that record a session.

``maintenance_session()`` does what every bench script repeats: open the link,
start a ``SessionLogger`` (raw frames + decoded JSONL), take the maintenance lock
and keep it alive, power the DYNAMIXEL bus, wait for all 18 servos to answer a
scan and subscribe the streams. On exit, error or not, it disables torque, cuts
servo power, leaves maintenance, unsubscribes and closes the session. The same
order as straight_walk_test.py.

    with maintenance_session(args, notes, STREAMS) as s:
        s.client.set_maint_control_mode(...)
        s.logger.mark_event("segment", "forward")
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Iterator

sys.path.insert(0, "src")

from data import SessionLogger  # noqa: E402
from hexapod_protocol import api  # noqa: E402
from hexapod_protocol import telemetry as tlm  # noqa: E402
from transport import list_serial_ports, open_transport  # noqa: E402
from transport.protocol_client import ProtocolClient  # noqa: E402

SERVO_IDS = list(range(1, 19))
HEARTBEAT_S = 0.25  # the firmware drops the lock 2 s after the last heartbeat


@dataclass
class Session:
    client: ProtocolClient
    logger: SessionLogger
    servos: list = field(default_factory=list)  # api.DxlServoRecord from the scan

    @property
    def dir(self) -> Path:
        return self.logger.dir


def add_common_args(ap: argparse.ArgumentParser, name: str) -> None:
    """--out --name --port --baud --dry-run --yes, as every bench script takes."""
    ap.add_argument("--out", type=Path, default=Path("data/sessions"))
    ap.add_argument("--name", default=name, help="session name suffix")
    ap.add_argument("--port", help="serial port or tcp://host:port?token=... "
                    "(default: the OpenRB-150)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--dry-run", action="store_true", help="print the plan and exit")


def find_port() -> str:
    for p in list_serial_ports():
        if "openrb" in f"{p.device} {p.description}".lower():
            return p.device
    raise RuntimeError("OpenRB port not found (pass --port)")


def _scan(client: ProtocolClient) -> list:
    for _ in range(6):
        scan = client.dxl_run(api.build_dxl_scan(1, 18), timeout=20.0)
        servos = scan.servos() if scan else []
        print(f"scan: {len(servos)} servos")
        if sorted(s.id for s in servos) == SERVO_IDS:
            return servos
        time.sleep(2.0)
    raise RuntimeError(f"expected servo IDs 1..18, found {[s.id for s in servos]}")


@contextmanager
def maintenance_session(
    args: argparse.Namespace,
    notes: str,
    streams: tuple,
    on_record: Callable[[str, object], None] | None = None,
) -> Iterator[Session]:
    """Powered, scanned, subscribed and recording; torque still off."""
    link = open_transport(args.port or find_port(), baud=args.baud)
    if link is None:
        raise RuntimeError(f"could not open {args.port or 'the OpenRB port'}")
    client = ProtocolClient(link)
    client.start()
    hello = client.hello()
    firmware = None
    if hello:
        firmware = {"device": hello.device_name,
                    "fw": f"{hello.fw_major}.{hello.fw_minor}.{hello.fw_patch}"}
    logger = SessionLogger(out_dir=args.out, robot_name=args.name, firmware=firmware)
    logger.set_notes(notes)
    client.on_raw_frame(logger.log_raw_frame)

    def on_telemetry(stream_id, record, header):
        name = tlm.STREAM_NAMES.get(tlm.StreamId(stream_id), str(stream_id))
        logger.log_record(name, record, robot_time_ms=header.timestamp_ms)
        if on_record is not None:
            on_record(name, record)

    client.on_telemetry(on_telemetry)
    token = 0
    stop_hb = threading.Event()
    print(f"recording -> {logger.dir}")
    try:
        entered = client.enter_maintenance()
        if not (entered and entered.ok and entered.token):
            raise RuntimeError(f"maintenance rejected: {entered}")
        token = entered.token

        def heartbeat():
            while not stop_hb.is_set():
                client.maint_heartbeat(token)
                time.sleep(HEARTBEAT_S)

        threading.Thread(target=heartbeat, daemon=True).start()
        powered = client.dxl_power(True)
        if powered is None or powered.code != 0:
            raise RuntimeError(f"DXL power failed: {powered}")
        time.sleep(4.0)
        servos = _scan(client)
        time.sleep(0.5)
        for sid, rate in streams:
            client.subscribe(int(sid), rate)
        yield Session(client, logger, servos)
    finally:
        try:
            client.dxl_torque(False)
            client.dxl_power(False)
            if token:
                client.exit_maintenance(token)
        except Exception as exc:  # noqa: BLE001
            print("cleanup:", exc)
        stop_hb.set()
        for sid, _ in streams:
            try:
                client.unsubscribe(int(sid))
            except Exception:  # noqa: BLE001
                pass
        client.stop()
        logger.close()


def enable_torque(client: ProtocolClient) -> None:
    torque = client.dxl_torque(True)
    if torque is None or torque.code != 0:
        raise RuntimeError(f"DXL torque enable failed: {torque}")
