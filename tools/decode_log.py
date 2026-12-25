#!/usr/bin/env python3
"""
Zero-dependency decoder for Nanopb length-delimited FPV Drone log files (LOG000.BIN).

Matches proto/log.proto (drone.LogPacket encoded via pb_encode_delimited).
Requires only Python 3 standard library (no protobuf / protoc install needed).

Examples:
    python tools/decode_log.py E:\\LOG000.BIN
    python tools/decode_log.py E:\\LOG000.BIN --text-only
    python tools/decode_log.py E:\\LOG000.BIN --telemetry-only --csv telemetry.csv
    python tools/decode_log.py E:\\LOG000.BIN --jsonl
    python tools/decode_log.py --self-test
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Any, Iterator

SEVERITY_NAMES = {
    0: "INFO",
    1: "WARN",
    2: "ERROR",
}


class TruncatedStreamError(Exception):
    """Raised when a packet is cut off at EOF (e.g., power loss before flush)."""


def _decode_varint(buf: memoryview, pos: int) -> tuple[int, int]:
    """Decode an unsigned base-128 protobuf varint starting at pos."""
    result = 0
    shift = 0
    n = len(buf)
    while True:
        if pos >= n:
            raise TruncatedStreamError("Unexpected EOF while reading varint")
        b = buf[pos]
        pos += 1
        result |= (b & 0x7F) << shift
        if (b & 0x80) == 0:
            return result, pos
        shift += 7
        if shift > 63:
            raise ValueError("Malformed varint (> 64 bits)")


def _zigzag_decode(n: int) -> int:
    """Decode protobuf sint32/sint64 ZigZag encoding."""
    return (n >> 1) ^ -(n & 1)


def _skip_field(buf: memoryview, pos: int, wire_type: int) -> int:
    """Skip an unknown protobuf field so forward-compatible fields don't break decoding."""
    if wire_type == 0:  # Varint
        _, pos = _decode_varint(buf, pos)
    elif wire_type == 1:  # 64-bit fixed
        pos += 8
    elif wire_type == 2:  # Length-delimited
        length, pos = _decode_varint(buf, pos)
        pos += length
    elif wire_type == 5:  # 32-bit fixed
        pos += 4
    else:
        raise ValueError(f"Unsupported wire type {wire_type}")

    if pos > len(buf):
        raise TruncatedStreamError("Unexpected EOF while skipping field")
    return pos


def _decode_packed_varints(buf: memoryview, zigzag: bool = False) -> list[int]:
    values: list[int] = []
    pos = 0
    n = len(buf)
    while pos < n:
        val, pos = _decode_varint(buf, pos)
        values.append(_zigzag_decode(val) if zigzag else val)
    return values


def _decode_text_log(buf: memoryview) -> dict[str, Any]:
    severity = 0
    message = ""
    pos = 0
    n = len(buf)
    while pos < n:
        tag, pos = _decode_varint(buf, pos)
        field_num = tag >> 3
        wire_type = tag & 0x07

        if field_num == 1 and wire_type == 0:
            severity, pos = _decode_varint(buf, pos)
        elif field_num == 2 and wire_type == 2:
            length, pos = _decode_varint(buf, pos)
            if pos + length > n:
                raise TruncatedStreamError("Truncated TextLog.message")
            message = bytes(buf[pos : pos + length]).decode("utf-8", errors="replace")
            pos += length
        else:
            pos = _skip_field(buf, pos, wire_type)

    return {
        "severity": SEVERITY_NAMES.get(severity, f"UNKNOWN({severity})"),
        "message": message,
    }


def _decode_telemetry_frame(buf: memoryview) -> dict[str, Any]:
    gyro_mdps: list[int] = []
    accel_mg: list[int] = []
    motor: list[int] = []
    vbat_mv = 0

    pos = 0
    n = len(buf)
    while pos < n:
        tag, pos = _decode_varint(buf, pos)
        field_num = tag >> 3
        wire_type = tag & 0x07

        if field_num == 1:  # repeated sint32 gyro_mdps
            if wire_type == 2:
                length, pos = _decode_varint(buf, pos)
                if pos + length > n:
                    raise TruncatedStreamError("Truncated gyro_mdps")
                gyro_mdps.extend(_decode_packed_varints(buf[pos : pos + length], zigzag=True))
                pos += length
            elif wire_type == 0:
                val, pos = _decode_varint(buf, pos)
                gyro_mdps.append(_zigzag_decode(val))
            else:
                pos = _skip_field(buf, pos, wire_type)

        elif field_num == 2:  # repeated sint32 accel_mg
            if wire_type == 2:
                length, pos = _decode_varint(buf, pos)
                if pos + length > n:
                    raise TruncatedStreamError("Truncated accel_mg")
                accel_mg.extend(_decode_packed_varints(buf[pos : pos + length], zigzag=True))
                pos += length
            elif wire_type == 0:
                val, pos = _decode_varint(buf, pos)
                accel_mg.append(_zigzag_decode(val))
            else:
                pos = _skip_field(buf, pos, wire_type)

        elif field_num == 3:  # repeated uint32 motor
            if wire_type == 2:
                length, pos = _decode_varint(buf, pos)
                if pos + length > n:
                    raise TruncatedStreamError("Truncated motor")
                motor.extend(_decode_packed_varints(buf[pos : pos + length], zigzag=False))
                pos += length
            elif wire_type == 0:
                val, pos = _decode_varint(buf, pos)
                motor.append(val)
            else:
                pos = _skip_field(buf, pos, wire_type)

        elif field_num == 4 and wire_type == 0:  # uint32 vbat_mv
            vbat_mv, pos = _decode_varint(buf, pos)

        else:
            pos = _skip_field(buf, pos, wire_type)

    return {
        "gyro_mdps": gyro_mdps,
        "accel_mg": accel_mg,
        "motor": motor,
        "vbat_mv": vbat_mv,
    }


def _decode_log_packet(buf: memoryview) -> dict[str, Any]:
    packet: dict[str, Any] = {
        "timestamp_us": 0,
        "type": "empty",
    }
    pos = 0
    n = len(buf)
    while pos < n:
        tag, pos = _decode_varint(buf, pos)
        field_num = tag >> 3
        wire_type = tag & 0x07

        if field_num == 1 and wire_type == 0:
            packet["timestamp_us"], pos = _decode_varint(buf, pos)
        elif field_num == 2 and wire_type == 2:
            length, pos = _decode_varint(buf, pos)
            if pos + length > n:
                raise TruncatedStreamError("Truncated LogPacket.text")
            packet["type"] = "text"
            packet["text"] = _decode_text_log(buf[pos : pos + length])
            pos += length
        elif field_num == 3 and wire_type == 2:
            length, pos = _decode_varint(buf, pos)
            if pos + length > n:
                raise TruncatedStreamError("Truncated LogPacket.telemetry")
            packet["type"] = "telemetry"
            packet["telemetry"] = _decode_telemetry_frame(buf[pos : pos + length])
            pos += length
        else:
            pos = _skip_field(buf, pos, wire_type)

    return packet


def iter_delimited_packets(data: bytes) -> Iterator[tuple[int, dict[str, Any]]]:
    """Yield (byte_offset, decoded_packet) from a pb_encode_delimited binary stream."""
    view = memoryview(data)
    pos = 0
    total = len(view)

    while pos < total:
        offset = pos
        try:
            msg_len, pos = _decode_varint(view, pos)
            if msg_len == 0:
                continue
            if pos + msg_len > total:
                raise TruncatedStreamError(
                    f"Packet at offset {offset} expects {msg_len} bytes, "
                    f"only {total - pos} remaining"
                )
            pkt = _decode_log_packet(view[pos : pos + msg_len])
            pos += msg_len
            yield offset, pkt
        except TruncatedStreamError as exc:
            print(f"[decoder warning] Stopped at EOF: {exc}", file=sys.stderr)
            break


def _format_human(pkt: dict[str, Any]) -> str:
    ts_s = pkt["timestamp_us"] / 1_000_000.0
    if pkt["type"] == "text":
        t = pkt["text"]
        return f"[{ts_s:9.3f}s] {t['severity']:5s} | {t['message']}"
    if pkt["type"] == "telemetry":
        d = pkt["telemetry"]
        vbat_v = d["vbat_mv"] / 1000.0
        return (
            f"[{ts_s:9.3f}s] TELEM | "
            f"gyro_mdps={d['gyro_mdps']}  "
            f"accel_mg={d['accel_mg']}  "
            f"motor={d['motor']}  "
            f"vbat={vbat_v:.2f}V"
        )
    return f"[{ts_s:9.3f}s] EMPTY"


def _encode_varint(val: int) -> bytes:
    out = bytearray()
    while True:
        b = val & 0x7F
        val >>= 7
        if val:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def _zigzag_encode(n: int) -> int:
    return (n << 1) ^ (n >> 31)


def _run_self_test() -> int:
    """Build synthetic length-delimited packets matching nanopb wire format and decode them."""
    # Packet 1: TextLog(severity=WARN, message="test ok") at timestamp_us=1234000
    msg_bytes = b"test ok"
    text_body = (
        bytes([(1 << 3) | 0]) + _encode_varint(1)
        + bytes([(2 << 3) | 2]) + _encode_varint(len(msg_bytes)) + msg_bytes
    )
    pkt1 = (
        bytes([(1 << 3) | 0]) + _encode_varint(1234000)
        + bytes([(2 << 3) | 2]) + _encode_varint(len(text_body)) + text_body
    )

    # Packet 2: TelemetryFrame(gyro=[-1000, 0, 250], accel=[0, 0, -1000], motor=[1001,1026,1051,1076], vbat=15800)
    gyro_packed = b"".join(_encode_varint(_zigzag_encode(x)) for x in (-1000, 0, 250))
    accel_packed = b"".join(_encode_varint(_zigzag_encode(x)) for x in (0, 0, -1000))
    motor_packed = b"".join(_encode_varint(x) for x in (1001, 1026, 1051, 1076))
    telem_body = (
        bytes([(1 << 3) | 2]) + _encode_varint(len(gyro_packed)) + gyro_packed
        + bytes([(2 << 3) | 2]) + _encode_varint(len(accel_packed)) + accel_packed
        + bytes([(3 << 3) | 2]) + _encode_varint(len(motor_packed)) + motor_packed
        + bytes([(4 << 3) | 0]) + _encode_varint(15800)
    )
    pkt2 = (
        bytes([(1 << 3) | 0]) + _encode_varint(2000000)
        + bytes([(3 << 3) | 2]) + _encode_varint(len(telem_body)) + telem_body
    )

    stream = _encode_varint(len(pkt1)) + pkt1 + _encode_varint(len(pkt2)) + pkt2
    decoded = [pkt for _, pkt in iter_delimited_packets(stream)]

    assert len(decoded) == 2, f"Expected 2 packets, got {len(decoded)}"
    assert decoded[0] == {
        "timestamp_us": 1234000,
        "type": "text",
        "text": {"severity": "WARN", "message": "test ok"},
    }, decoded[0]
    assert decoded[1] == {
        "timestamp_us": 2000000,
        "type": "telemetry",
        "telemetry": {
            "gyro_mdps": [-1000, 0, 250],
            "accel_mg": [0, 0, -1000],
            "motor": [1001, 1026, 1051, 1076],
            "vbat_mv": 15800,
        },
    }, decoded[1]

    for pkt in decoded:
        print(_format_human(pkt))
    print("Self-test PASSED.")
    return 0


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description="Decode Nanopb length-delimited FPV Drone log files (LOG000.BIN)."
    )
    parser.add_argument("logfile", nargs="?", type=Path, help="Path to LOGxxx.BIN file")
    parser.add_argument("--text-only", action="store_true", help="Show only TextLog packets")
    parser.add_argument("--telemetry-only", action="store_true", help="Show only TelemetryFrame packets")
    parser.add_argument("--jsonl", action="store_true", help="Output decoded packets as JSON Lines")
    parser.add_argument("--csv", type=Path, help="Export TelemetryFrame packets to a CSV file")
    parser.add_argument("--self-test", action="store_true", help="Run built-in wire-format self-test")
    args = parser.parse_args(argv)

    if args.self_test:
        return _run_self_test()

    if args.logfile is None:
        parser.error("the following arguments are required: logfile (or pass --self-test)")

    if not args.logfile.is_file():
        print(f"Error: file not found: {args.logfile}", file=sys.stderr)
        return 1

    raw = args.logfile.read_bytes()
    csv_file = None
    csv_writer = None
    if args.csv:
        csv_file = args.csv.open("w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(
            [
                "timestamp_us",
                "gyro_r_mdps",
                "gyro_p_mdps",
                "gyro_y_mdps",
                "accel_x_mg",
                "accel_y_mg",
                "accel_z_mg",
                "motor1",
                "motor2",
                "motor3",
                "motor4",
                "vbat_mv",
            ]
        )

    text_count = 0
    telem_count = 0
    try:
        for _, pkt in iter_delimited_packets(raw):
            pkt_type = pkt["type"]
            if pkt_type == "text":
                text_count += 1
                if args.telemetry_only:
                    continue
            elif pkt_type == "telemetry":
                telem_count += 1
                if csv_writer is not None:
                    t = pkt["telemetry"]
                    g = (t["gyro_mdps"] + [0, 0, 0])[:3]
                    a = (t["accel_mg"] + [0, 0, 0])[:3]
                    m = (t["motor"] + [0, 0, 0, 0])[:4]
                    csv_writer.writerow([pkt["timestamp_us"], *g, *a, *m, t["vbat_mv"]])
                if args.text_only:
                    continue

            if args.jsonl:
                print(json.dumps(pkt))
            else:
                print(_format_human(pkt))
    finally:
        if csv_file is not None:
            csv_file.close()

    summary = (
        f"--- Decoded {text_count + telem_count} packets "
        f"({text_count} text, {telem_count} telemetry) from {args.logfile.name} "
        f"({len(raw)} bytes) ---"
    )
    print(summary, file=sys.stderr if args.jsonl else sys.stdout)
    if args.csv:
        print(f"Wrote {telem_count} telemetry rows to {args.csv}", file=sys.stderr if args.jsonl else sys.stdout)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
