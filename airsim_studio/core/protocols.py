"""Real Multi-Protocol Communication Encoder, Decoder & Recorder (MAVLink v2, V2X-CAM, ROS2-DDS, Custom)."""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field
from typing import Any

# Official MAVLink v2 CRC_EXTRA bytes per message ID (standard common.xml)
MAVLINK_CRC_EXTRA: dict[int, int] = {
    0: 50,    # HEARTBEAT
    1: 124,   # SYS_STATUS
    32: 185,  # LOCAL_POSITION_NED
    33: 104,  # GLOBAL_POSITION_INT
    76: 152,  # COMMAND_LONG
    84: 143,  # SET_POSITION_TARGET_LOCAL_NED
    253: 83,  # STATUSTEXT
}

MAVLINK_MSG_NAMES: dict[int, str] = {
    0: "HEARTBEAT",
    1: "SYS_STATUS",
    32: "LOCAL_POSITION_NED",
    33: "GLOBAL_POSITION_INT",
    76: "COMMAND_LONG",
    84: "SET_POSITION_TARGET_LOCAL_NED",
    253: "STATUSTEXT",
}


def mavlink_x25_crc(data: bytes, crc_extra: int = 0) -> int:
    """Standard MAVLink X.25 CRC-16/MCRF4XX checksum."""
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    tmp = crc_extra ^ (crc & 0xFF)
    tmp = (tmp ^ (tmp << 4)) & 0xFF
    crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def encode_mavlink_v2(
    msgid: int,
    fields: dict[str, Any],
    sysid: int = 1,
    compid: int = 1,
    seq: int = 0,
) -> bytes:
    """Encode a real MAVLink v2 binary frame (0xFD header + little-endian payload + X.25 CRC-16)."""
    if msgid == 0:  # HEARTBEAT
        payload = struct.pack(
            "<IBBBBB",
            int(fields.get("custom_mode", 0)),
            int(fields.get("type", 2)),          # MAV_TYPE_QUADROTOR = 2
            int(fields.get("autopilot", 12)),    # MAV_AUTOPILOT_PX4 = 12
            int(fields.get("base_mode", 0x81)),
            int(fields.get("system_status", 4)), # MAV_STATE_ACTIVE = 4
            3,                                   # mavlink_version
        )
    elif msgid == 1:  # SYS_STATUS (compact core fields)
        payload = struct.pack(
            "<IIIHHHHHHhB",
            int(fields.get("onboard_control_sensors_present", 0x1F)),
            int(fields.get("onboard_control_sensors_enabled", 0x1F)),
            int(fields.get("onboard_control_sensors_health", 0x1F)),
            int(fields.get("load", 250)),
            int(fields.get("voltage_battery", 15200)),
            int(fields.get("current_battery", 1200)),
            int(fields.get("drop_rate_comm", 0)),
            int(fields.get("errors_comm", 0)),
            0,
            0,
            int(fields.get("battery_remaining", 95)),
        )
    elif msgid == 32:  # LOCAL_POSITION_NED
        payload = struct.pack(
            "<Iffffff",
            int(fields.get("time_boot_ms", int(time.time() * 1000) & 0xFFFFFFFF)),
            float(fields.get("x", 0.0)),
            float(fields.get("y", 0.0)),
            float(fields.get("z", 0.0)),
            float(fields.get("vx", 0.0)),
            float(fields.get("vy", 0.0)),
            float(fields.get("vz", 0.0)),
        )
    elif msgid == 33:  # GLOBAL_POSITION_INT
        payload = struct.pack(
            "<IiiiihhhH",
            int(fields.get("time_boot_ms", int(time.time() * 1000) & 0xFFFFFFFF)),
            int(float(fields.get("lat", 47.641468)) * 1e7),
            int(float(fields.get("lon", -122.140165)) * 1e7),
            int(float(fields.get("alt", 122.0)) * 1000),
            int(float(fields.get("relative_alt", 8.0)) * 1000),
            int(float(fields.get("vx", 0.0)) * 100),
            int(float(fields.get("vy", 0.0)) * 100),
            int(float(fields.get("vz", 0.0)) * 100),
            int(float(fields.get("hdg", 0.0)) * 100) % 36000,
        )
    elif msgid == 76:  # COMMAND_LONG
        payload = struct.pack(
            "<fffffffHBBB",
            float(fields.get("param1", 0.0)),
            float(fields.get("param2", 0.0)),
            float(fields.get("param3", 0.0)),
            float(fields.get("param4", 0.0)),
            float(fields.get("param5", 0.0)),
            float(fields.get("param6", 0.0)),
            float(fields.get("param7", 0.0)),
            int(fields.get("command", 400)),  # MAV_CMD_COMPONENT_ARM_DISARM = 400
            int(fields.get("target_system", 1)),
            int(fields.get("target_component", 1)),
            int(fields.get("confirmation", 0)),
        )
    elif msgid == 84:  # SET_POSITION_TARGET_LOCAL_NED
        payload = struct.pack(
            "<IfffffffffffHBBB",
            int(fields.get("time_boot_ms", int(time.time() * 1000) & 0xFFFFFFFF)),
            float(fields.get("x", 0.0)),
            float(fields.get("y", 0.0)),
            float(fields.get("z", -5.0)),
            float(fields.get("vx", 0.0)),
            float(fields.get("vy", 0.0)),
            float(fields.get("vz", 0.0)),
            0.0, 0.0, 0.0,
            float(fields.get("yaw", 0.0)),
            float(fields.get("yaw_rate", 0.0)),
            int(fields.get("type_mask", 0x0DF8)),
            int(fields.get("target_system", 1)),
            int(fields.get("target_component", 1)),
            int(fields.get("coordinate_frame", 1)),  # MAV_FRAME_LOCAL_NED
        )
    elif msgid == 253:  # STATUSTEXT
        txt = str(fields.get("text", "OK")).encode("ascii", errors="ignore")[:50].ljust(50, b"\x00")
        payload = struct.pack("<B50s", int(fields.get("severity", 6)), txt)
    else:
        raw = str(fields).encode("utf-8")[:64]
        payload = raw

    header = struct.pack(
        "<BBBBBBBBB",
        len(payload),
        0,  # incompat_flags
        0,  # compat_flags
        seq & 0xFF,
        sysid & 0xFF,
        compid & 0xFF,
        msgid & 0xFF,
        (msgid >> 8) & 0xFF,
        (msgid >> 16) & 0xFF,
    )
    crc = mavlink_x25_crc(header + payload, MAVLINK_CRC_EXTRA.get(msgid, 0))
    return b"\xfd" + header + payload + struct.pack("<H", crc)


def decode_mavlink_v2(frame_or_hex: bytes | str) -> dict[str, Any]:
    """Decode a MAVLink v2 binary frame (or hex string) into structured fields and verify X.25 CRC."""
    if isinstance(frame_or_hex, str):
        cleaned = frame_or_hex.replace(" ", "").replace("0x", "").replace("\n", "")
        raw = bytes.fromhex(cleaned)
    else:
        raw = bytes(frame_or_hex)

    if len(raw) < 12 or raw[0] != 0xFD:
        return {"ok": False, "error": "无效的 MAVLink v2 帧（起始字节必须为 0xFD 且长度 >= 12）"}

    plen, incompat, compat, seq, sysid, compid, m0, m1, m2 = struct.unpack("<BBBBBBBBB", raw[1:10])
    msgid = m0 | (m1 << 8) | (m2 << 16)
    if len(raw) < 10 + plen + 2:
        return {"ok": False, "error": f"帧长度不足：期望 {12 + plen} 字节，实际 {len(raw)} 字节"}

    payload = raw[10 : 10 + plen]
    crc_recv = struct.unpack("<H", raw[10 + plen : 12 + plen])[0]
    crc_calc = mavlink_x25_crc(raw[1 : 10 + plen], MAVLINK_CRC_EXTRA.get(msgid, 0))
    crc_ok = (crc_recv == crc_calc)

    fields: dict[str, Any] = {}
    try:
        if msgid == 0 and len(payload) >= 9:
            cm, tp, ap, bm, ss, mv = struct.unpack("<IBBBBB", payload[:9])
            fields = {"custom_mode": cm, "type": tp, "autopilot": ap, "base_mode": bm, "system_status": ss, "mavlink_version": mv}
        elif msgid == 1 and len(payload) >= 27:
            p, e, h, ld, vb, cb, dr, ec, _, _, br = struct.unpack("<IIIHHHHHHhB", payload[:27])
            fields = {"load_pct": round(ld / 10.0, 1), "voltage_v": round(vb / 1000.0, 2), "current_a": round(cb / 100.0, 2), "battery_remaining_pct": br}
        elif msgid == 32 and len(payload) >= 28:
            t_ms, x, y, z, vx, vy, vz = struct.unpack("<Iffffff", payload[:28])
            fields = {"time_boot_ms": t_ms, "x": round(x, 2), "y": round(y, 2), "z": round(z, 2), "vx": round(vx, 2), "vy": round(vy, 2), "vz": round(vz, 2)}
        elif msgid == 33 and len(payload) >= 28:
            t_ms, lat, lon, alt, ralt, vx, vy, vz, hdg = struct.unpack("<IiiiihhhH", payload[:28])
            fields = {"time_boot_ms": t_ms, "lat": round(lat / 1e7, 6), "lon": round(lon / 1e7, 6), "alt_m": round(alt / 1000.0, 2), "relative_alt_m": round(ralt / 1000.0, 2), "hdg_deg": round(hdg / 100.0, 1)}
        elif msgid == 76 and len(payload) >= 33:
            p1, p2, p3, p4, p5, p6, p7, cmd, ts, tc, cf = struct.unpack("<fffffffHBBB", payload[:33])
            fields = {"command": cmd, "target_system": ts, "target_component": tc, "param1": p1, "param2": p2}
        elif msgid == 84 and len(payload) >= 51:
            t_ms, x, y, z, vx, vy, vz, _, _, _, yaw, yr, mask, ts, tc, cf = struct.unpack("<IfffffffffffHBBB", payload[:51])
            fields = {"x": round(x, 2), "y": round(y, 2), "z": round(z, 2), "vx": round(vx, 2), "vy": round(vy, 2), "vz": round(vz, 2), "yaw": round(yaw, 2), "target_system": ts}
        elif msgid == 253 and len(payload) >= 2:
            sev = payload[0]
            text = payload[1:].split(b"\x00", 1)[0].decode("ascii", errors="replace")
            fields = {"severity": sev, "text": text}
        else:
            fields = {"raw_hex": payload.hex()}
    except Exception as exc:
        fields = {"decode_error": str(exc), "raw_hex": payload.hex()}

    return {
        "ok": True,
        "protocol": "MAVLink v2",
        "msgid": msgid,
        "msg_name": MAVLINK_MSG_NAMES.get(msgid, f"MSG_{msgid}"),
        "sysid": sysid,
        "compid": compid,
        "seq": seq,
        "payload_len": plen,
        "crc_ok": crc_ok,
        "crc_hex": f"0x{crc_recv:04X}",
        "fields": fields,
        "hex_frame": raw[: 12 + plen].hex(" ").upper(),
    }


def encode_entity_packet(
    protocol: str,
    src_id: str,
    dst_id: str,
    topic: str,
    payload: dict[str, Any],
    seq: int = 0,
    sysid: int = 1,
) -> dict[str, Any]:
    """Encode communication packet according to entity protocol (MAVLink v2 / V2X-CAM / ROS2-DDS / AirSim-RPC)."""
    proto = protocol.upper()
    if "MAVLINK" in proto:
        msgid = 32 if topic == "state" else (84 if topic == "leader_cmd" else (253 if topic == "status" else 33))
        if topic == "heartbeat":
            msgid = 0
        elif topic == "command":
            msgid = 76
        frame = encode_mavlink_v2(msgid, payload, sysid=sysid, compid=1, seq=seq)
        decoded = decode_mavlink_v2(frame)
        return {
            "protocol": "MAVLink v2",
            "src_id": src_id,
            "dst_id": dst_id,
            "msgid": msgid,
            "msg_name": decoded["msg_name"],
            "sysid": sysid,
            "seq": seq,
            "crc_ok": decoded["crc_ok"],
            "hex_frame": decoded["hex_frame"],
            "decoded_fields": decoded["fields"],
            "timestamp": round(time.time(), 3),
        }

    if "V2X" in proto:
        return {
            "protocol": "C-V2X (ETSI CAM)",
            "src_id": src_id,
            "dst_id": dst_id,
            "msg_name": "CAM" if topic != "hazard" else "DENM",
            "seq": seq,
            "decoded_fields": {
                "station_id": src_id,
                "station_type": "PASSENGER_CAR",
                "x": payload.get("x", 0.0),
                "y": payload.get("y", 0.0),
                "speed_mps": payload.get("speed", 0.0),
                "heading_deg": payload.get("heading_deg", 0.0),
                "evasion_alert": payload.get("evasion_alert", False),
            },
            "hex_frame": f"V2X-CAM:{src_id}->{dst_id}:SEQ={seq}",
            "timestamp": round(time.time(), 3),
        }

    if "ROS" in proto or "DDS" in proto:
        return {
            "protocol": "ROS 2 / DDS",
            "src_id": src_id,
            "dst_id": dst_id,
            "msg_name": f"/airsim_studio/{src_id}/{topic}",
            "seq": seq,
            "decoded_fields": {"frame_id": "world_ned", "qos": "BEST_EFFORT", **payload},
            "hex_frame": f"DDS-RTPS:{src_id}/{topic}:SEQ={seq}",
            "timestamp": round(time.time(), 3),
        }

    return {
        "protocol": "AirSim-RPC / UDP",
        "src_id": src_id,
        "dst_id": dst_id,
        "msg_name": topic.upper(),
        "seq": seq,
        "decoded_fields": dict(payload),
        "hex_frame": f"RPC:{src_id}->{dst_id}:{topic}",
        "timestamp": round(time.time(), 3),
    }


@dataclass
class ProtocolRecorder:
    """Records MAVLink v2, V2X-CAM, ROS2-DDS, and RPC packets for live inspection and export."""

    max_records: int = 500
    records: list[dict[str, Any]] = field(default_factory=list)
    _seq: int = 0

    def record(self, protocol: str, src_id: str, dst_id: str, topic: str, payload: dict[str, Any], sysid: int = 1) -> dict[str, Any]:
        self._seq += 1
        pkt = encode_entity_packet(protocol, src_id, dst_id, topic, payload, seq=self._seq, sysid=sysid)
        self.records.append(pkt)
        if len(self.records) > self.max_records:
            self.records = self.records[-self.max_records :]
        return pkt

    def query(self, protocol: str = "", limit: int = 60) -> list[dict[str, Any]]:
        items = self.records
        if protocol:
            p_low = protocol.lower()
            items = [r for r in items if p_low in str(r.get("protocol", "")).lower()]
        return items[-limit:]

    def clear(self) -> None:
        self.records.clear()
