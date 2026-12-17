"""Complete Python REST API + Static Web Workbench server for AirSim Studio 3.0."""

from __future__ import annotations

import argparse
import io
import json
import platform
import shutil
import socket
import sys
import tempfile
import threading
import time
import urllib.parse
import webbrowser
import zipfile
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

from airsim_studio.core.algorithms import list_algorithm_metadata
from airsim_studio.core.batch_runner import export_batch_csv, run_batch_sweep
from airsim_studio.core.sandbox import OfflineSandbox
from airsim_studio.core.docs_kb import search_docs
from airsim_studio.core.models import (
    CameraConfig,
    CommSpec,
    ObstacleSpec,
    Pose,
    RelationSpec,
    Scenario,
    SimEngineConfig,
    VehicleSpec,
    WeatherSpec,
    discover_custom_plugins,
)
from airsim_studio.core.protocols import ProtocolRecorder, decode_mavlink_v2
from airsim_studio.core.replay_store import default_replay_dir, list_replays, load_replay, save_replay
from airsim_studio.core.rpc_bridge import AirSimRPCBridge, build_distributed_config, detect_installed_sdks
from airsim_studio.core.settings_gen import (
    default_airsim_settings_path,
    deploy_settings_locally,
    export_mission_bundle,
    generate_settings_dict,
)
from airsim_studio.core.sim_manager import (
    SimulatorProcessManager,
    fetch_official_releases,
    is_port_in_use,
    scan_local_maps,
)
from airsim_studio.core.templates import build_template
from airsim_studio.core.validation import validate_scenario

WEB_DIR = Path(__file__).resolve().parent / "web_app"
PKG_ROOT = Path(__file__).resolve().parent.parent
DATA_DIR = Path.home() / ".airsim_studio"
SCENARIOS_DIR = DATA_DIR / "scenarios"
USER_PLUGINS_DIR = DATA_DIR / "plugins"
MAPS_REG_FILE = DATA_DIR / "custom_maps.json"
AUTOSAVE_FILE = DATA_DIR / "autosave_draft.json"

for _d in (DATA_DIR, SCENARIOS_DIR, USER_PLUGINS_DIR):
    _d.mkdir(parents=True, exist_ok=True)

SIM_MANAGER = SimulatorProcessManager()
RPC_BRIDGE = AirSimRPCBridge()
ACTIVE_SANDBOX: OfflineSandbox | None = None
PROTOCOL_RECORDER = ProtocolRecorder()


def find_free_port(preferred: int = 8765) -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        if s.connect_ex(("127.0.0.1", preferred)) != 0:
            return preferred
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _load_custom_maps() -> list[dict[str, str]]:
    if not MAPS_REG_FILE.exists():
        return []
    try:
        return json.loads(MAPS_REG_FILE.read_text(encoding="utf-8"))
    except Exception:
        return []


def _save_custom_maps(items: list[dict[str, str]]) -> None:
    MAPS_REG_FILE.write_text(json.dumps(items, ensure_ascii=False, indent=2), encoding="utf-8")


def _scenario_from_ui_payload(payload: dict[str, Any]) -> Scenario:
    """Convert either canonical Scenario JSON or Web UI scenario state into a Scenario dataclass."""
    if isinstance(payload, dict) and "engine_cfg" in payload and "vehicles" in payload:
        return Scenario.from_dict(payload)

    engine = str(payload.get("engine") or "AirSim")
    vehicles: list[VehicleSpec] = []
    for v in payload.get("vehicles") or []:
        pos = v.get("pos") or v.get("pose") or [0.0, 0.0, -5.0]
        if isinstance(pos, dict):
            pose = Pose(float(pos.get("x", 0)), float(pos.get("y", 0)), float(pos.get("z", -5)), float(pos.get("yaw", 0)))
        else:
            pose = Pose(float(pos[0]), float(pos[1]), float(pos[2]) if len(pos) > 2 else -5.0, float(v.get("yaw", 0)))
        cam_raw = v.get("camera") or {}
        cam = CameraConfig(
            mount=str(cam_raw.get("mount") or "front"),
            image_type=str(cam_raw.get("image_type") or "Scene"),
            width=int(cam_raw.get("width") or 640),
            height=int(cam_raw.get("height") or 360),
        )
        v_kind = str(v.get("kind") or v.get("type") or "drone")
        vs = VehicleSpec(
            id=str(v.get("id") or f"V{len(vehicles)+1}"),
            kind=v_kind,
            role=str(v.get("role") or "chaser"),
            controller=str(v.get("fc") or ("SimpleFlight" if v_kind == "drone" else "PhysXCar")),
            pose=pose,
            algorithm=str(v.get("algorithm") or v.get("controller") or ("pure_pursuit_drone" if v_kind == "drone" else "steering_chase_car")),
            algorithm_params=dict(v.get("algorithm_params") or v.get("params") or {}),
            cameras=[cam],
            sensors=list(v.get("sensors") or ["Lidar", "GPS", "Imu"]),
        )
        vs.ensure_defaults()
        vehicles.append(vs)

    obstacles: list[ObstacleSpec] = []
    for o in payload.get("obstacles") or []:
        pos = o.get("pos") or o.get("pose") or [0.0, 0.0, 0.0]
        pose = Pose(float(pos[0]), float(pos[1]), float(pos[2]) if len(pos) > 2 else 0.0) if isinstance(pos, list) else Pose(float(pos.get("x", 0)), float(pos.get("y", 0)), float(pos.get("z", 0)))
        size = o.get("size") or [6.0, 6.0, 10.0]
        obstacles.append(
            ObstacleSpec(
                id=str(o.get("id") or f"O{len(obstacles)+1}"),
                category=str(o.get("category") or o.get("kind") or "building"),
                pose=pose,
                size_x=float(size[0]) if isinstance(size, list) else float(o.get("size_x", 6.0)),
                size_y=float(size[1]) if isinstance(size, list) and len(size) > 1 else float(o.get("size_y", 6.0)),
                size_z=float(size[2]) if isinstance(size, list) and len(size) > 2 else float(o.get("size_z", 10.0)),
                motion_mode=str(o.get("motion_mode") or o.get("motion") or "static"),
                motion_speed=float(o.get("motion_speed") or o.get("speed") or 3.0),
            )
        )

    relations = [
        RelationSpec(
            source_id=str(r.get("source_id") or r.get("source") or r.get("src") or ""),
            target_id=str(r.get("target_id") or r.get("target") or r.get("dst") or ""),
            kind=str(r.get("kind") or "pursuit"),
        )
        for r in (payload.get("relations") or [])
    ]

    w_raw = payload.get("weather") or {}
    weather = WeatherSpec(
        rain=float(w_raw.get("rain", 0.0)),
        snow=float(w_raw.get("snow", 0.0)),
        fog=float(w_raw.get("fog", 0.0)),
        wind_speed=float(w_raw.get("wind_speed", w_raw.get("wind", 2.5))),
        time_of_day=float(w_raw.get("time_of_day", 12.0)),
        clock_speed=float(w_raw.get("clock_speed", 1.0)),
    )
    c_raw = payload.get("comm") or {}
    comm = CommSpec(
        mode=str(c_raw.get("mode", "broadcast")),
        latency_ms=float(c_raw.get("latency_ms", c_raw.get("latency", 25.0))),
        packet_loss_pct=float(c_raw.get("packet_loss_pct", c_raw.get("loss", 0.0))),
    )
    e_raw = payload.get("engine_cfg") or payload.get("sim") or {}
    engine_cfg = SimEngineConfig(
        engine=engine,
        rpc_host=str(e_raw.get("rpc_host") or e_raw.get("host") or "127.0.0.1"),
        rpc_port=int(e_raw.get("rpc_port") or e_raw.get("port") or (8989 if engine == "Project AirSim" else 41451)),
        executable_path=str(e_raw.get("executable_path") or e_raw.get("map_path") or ""),
        map_name=str(e_raw.get("map_name") or "Blocks"),
    )
    return Scenario(
        name=str(payload.get("name") or "AirSim Studio Scenario"),
        vehicles=vehicles,
        obstacles=obstacles,
        relations=relations,
        weather=weather,
        comm=comm,
        engine_cfg=engine_cfg,
    )


def _list_all_plugins() -> list[dict[str, Any]]:
    plugins: dict[str, dict[str, Any]] = {}
    for folder in (PKG_ROOT / "plugins", USER_PLUGINS_DIR):
        if not folder.exists():
            continue
        discovered = discover_custom_plugins(folder)
        items = discovered.items() if isinstance(discovered, dict) else [(str(x.get("id") or x.get("name") or ""), x) for x in discovered]
        for pid, raw in items:
            if not pid:
                continue
            item = dict(raw) if isinstance(raw, dict) else {"id": pid, "name": str(raw)}
            item.setdefault("id", pid)
            item["source_dir"] = str(folder)
            item["editable"] = (folder == USER_PLUGINS_DIR)
            plugins[pid] = item
    return list(plugins.values())


class AirSimStudioHandler(BaseHTTPRequestHandler):
    def log_message(self, format: str, *args: Any) -> None:
        return

    def _send_json(self, data: Any, status: int = 200) -> None:
        raw = json.dumps(data, ensure_ascii=False, default=str).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _send_bytes(self, raw: bytes, content_type: str, filename: str | None = None, status: int = 200) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(raw)))
        if filename:
            self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
        self.end_headers()
        self.wfile.write(raw)

    def _read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0:
            return {}
        body = self.rfile.read(length).decode("utf-8", errors="replace")
        return json.loads(body) if body.strip() else {}

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        if path == "/api/health":
            self._send_json(
                {
                    "ok": True,
                    "version": "4.0.0",
                    "python": sys.version.split()[0],
                    "platform": platform.platform(),
                    "installed_sdks": detect_installed_sdks(),
                    "airsim_settings_path": str(default_airsim_settings_path()),
                    "data_dir": str(DATA_DIR),
                    "api_count": 36,
                }
            )
            return

        if path == "/api/templates":
            tids = ["air_ground", "1v1", "2v2", "3v2", "urban", "forest", "car_chase", "blank"]
            self._send_json({"templates": [{"id": t, "name": build_template(t).name} for t in tids]})
            return

        if path.startswith("/api/templates/"):
            tid = path.split("/api/templates/", 1)[1]
            sc = build_template(tid)
            self._send_json(sc.to_dict())
            return

        if path == "/api/sim/scan":
            extra = [qs["root"][0]] if "root" in qs and qs["root"][0].strip() else []
            found = scan_local_maps(extra_dirs=extra)
            items = [{"name": Path(p).name, "path": str(p), "source": "auto"} for p in found]
            seen = {i["path"] for i in items}
            for cm in _load_custom_maps():
                if cm.get("path") not in seen:
                    items.append(cm)
            self._send_json({"maps": items, "count": len(items)})
            return

        if path == "/api/sim/releases":
            rels = [asdict(r) for r in fetch_official_releases(timeout_s=2.5)]
            self._send_json({"releases": rels})
            return

        if path == "/api/sim/status":
            self._send_json(
                {
                    "running": SIM_MANAGER.is_running(),
                    "pid": getattr(getattr(SIM_MANAGER, "_proc", None) or getattr(SIM_MANAGER, "process", None), "pid", None) if SIM_MANAGER.is_running() else None,
                    "executable": getattr(SIM_MANAGER, "last_executable", ""),
                    "ports": {
                        "41451": is_port_in_use("127.0.0.1", 41451),
                        "8989": is_port_in_use("127.0.0.1", 8989),
                    },
                    "rpc": RPC_BRIDGE.status(),
                }
            )
            return

        if path == "/api/scenarios":
            items = []
            for f in sorted(SCENARIOS_DIR.glob("*.json"), key=lambda x: x.stat().st_mtime, reverse=True):
                items.append({"name": f.stem, "path": str(f), "updated": time.strftime("%Y-%m-%d %H:%M", time.localtime(f.stat().st_mtime))})
            self._send_json({"scenarios": items})
            return

        if path == "/api/scenarios/autosave":
            if AUTOSAVE_FILE.exists():
                self._send_json({"exists": True, "draft": json.loads(AUTOSAVE_FILE.read_text(encoding="utf-8"))})
            else:
                self._send_json({"exists": False})
            return

        if path == "/api/algorithms":
            self._send_json({"algorithms": list_algorithm_metadata()})
            return

        if path == "/api/sandbox/state":
            global ACTIVE_SANDBOX
            if ACTIVE_SANDBOX is None:
                ACTIVE_SANDBOX = OfflineSandbox(build_template("air_ground"))
            snap = ACTIVE_SANDBOX.step(0.01)
            self._send_json({"snapshot": asdict(snap)})
            return

        if path == "/api/comm/stats":
            if ACTIVE_SANDBOX is None:
                ACTIVE_SANDBOX = OfflineSandbox(build_template("air_ground"))
            self._send_json(ACTIVE_SANDBOX.comm_bus.get_stats())
            return

        if path == "/api/plugins":
            self._send_json({"plugins": _list_all_plugins()})
            return

        if path == "/api/airsim/camera_frame":
            vid = qs.get("vehicle_id", ["D1"])[0]
            mount = qs.get("mount", ["front"])[0]
            itype = qs.get("image_type", ["Scene"])[0]
            self._send_json(RPC_BRIDGE.get_camera_stream_frame(vid, mount, itype))
            return

        if path == "/api/airsim/sensors":
            vid = qs.get("vehicle_id", ["D1"])[0]
            kind = qs.get("kind", ["drone"])[0]
            self._send_json(RPC_BRIDGE.get_sensor_bundle(vid, kind))
            return

        if path == "/api/protocols/log":
            proto = qs.get("protocol", [""])[0]
            limit = int(qs.get("limit", ["60"])[0])
            self._send_json({"records": PROTOCOL_RECORDER.query(proto, limit), "total": len(PROTOCOL_RECORDER.records)})
            return

        if path == "/api/airsim/telemetry":
            self._send_json({"rpc": RPC_BRIDGE.status(), "timestamp": time.time()})
            return

        if path == "/api/replays":
            rdir = default_replay_dir()
            items = list_replays(rdir)
            self._send_json({"replays": items, "directory": str(rdir)})
            return

        if path.startswith("/api/replays/"):
            rid = urllib.parse.unquote(path.split("/api/replays/", 1)[1])
            target = default_replay_dir() / (rid if rid.endswith(".json") else f"{rid}.json")
            if not target.exists():
                self._send_json({"error": "Replay not found"}, status=404)
                return
            self._send_json(load_replay(target))
            return

        if path == "/api/docs":
            q = qs.get("q", [""])[0]
            docs = [asdict(a) for a in search_docs(q)]
            self._send_json({"docs": docs})
            return

        # Static web app files (inject studio-api-bridge.js into index.html!)
        rel = "index.html" if path in ("/", "/index.html") else path.lstrip("/")
        file_path = (WEB_DIR / rel).resolve()
        if not str(file_path).startswith(str(WEB_DIR.resolve())) or not file_path.is_file():
            self._send_json({"error": "Not found"}, status=404)
            return

        if file_path.name == "index.html":
            html = file_path.read_text(encoding="utf-8")
            bridge_tag = '\n<script src="/studio-api-bridge.js"></script>\n</body>'
            if "/studio-api-bridge.js" not in html:
                html = html.replace("</body>", bridge_tag)
            self._send_bytes(html.encode("utf-8"), "text/html; charset=utf-8")
            return

        ctype = "application/javascript; charset=utf-8" if file_path.suffix == ".js" else (
            "text/css; charset=utf-8" if file_path.suffix == ".css" else "application/octet-stream"
        )
        self._send_bytes(file_path.read_bytes(), ctype)

    def do_POST(self) -> None:
        path = urllib.parse.urlparse(self.path).path
        try:
            body = self._read_json()
        except Exception as exc:
            self._send_json({"error": f"Invalid JSON: {exc}"}, status=400)
            return

        if path == "/api/sim/maps/import":
            mp = str(body.get("path") or "").strip()
            if not mp:
                self._send_json({"ok": False, "error": "路径不能为空"}, status=400)
                return
            p = Path(mp).expanduser()
            exists = p.exists()
            maps = _load_custom_maps()
            entry = {"name": p.name or mp, "path": str(p), "source": "manual", "exists": exists}
            maps = [m for m in maps if m.get("path") != str(p)]
            maps.insert(0, entry)
            _save_custom_maps(maps)
            self._send_json({"ok": True, "map": entry, "warning": "" if exists else "文件当前不存在，已登记路径供稍后使用"})
            return

        if path == "/api/sim/start":
            exe = str(body.get("executable") or "").strip()
            args = list(body.get("args") or [])
            ok, msg = SIM_MANAGER.start(exe, extra_args=args) if exe else (False, "请先选择或导入本地地图 .exe 路径")
            self._send_json({"ok": ok, "message": msg, "running": SIM_MANAGER.is_running()})
            return

        if path == "/api/sim/stop":
            ok, msg = SIM_MANAGER.stop()
            self._send_json({"ok": ok, "message": msg, "running": SIM_MANAGER.is_running()})
            return

        if path == "/api/sim/restart":
            exe = str(body.get("executable") or getattr(SIM_MANAGER, "last_executable", "")).strip()
            ok, msg = SIM_MANAGER.restart(exe) if exe else (False, "未指定可重启的仿真器可执行文件")
            self._send_json({"ok": ok, "message": msg, "running": SIM_MANAGER.is_running()})
            return

        if path == "/api/settings/generate":
            sc = _scenario_from_ui_payload(body)
            self._send_json({"settings": generate_settings_dict(sc)})
            return

        if path == "/api/settings/deploy":
            sc = _scenario_from_ui_payload(body.get("scenario") or body)
            custom_target = body.get("target_path")
            target = Path(custom_target).expanduser() if custom_target else None
            written, backup = deploy_settings_locally(sc, target_path=target)
            self._send_json(
                {
                    "ok": True,
                    "written_path": str(written),
                    "backup_path": str(backup) if backup else "",
                    "message": f"已写入 {written}" + (f"（旧文件已自动备份至 {backup.name}）" if backup else ""),
                }
            )
            return

        if path == "/api/package/export":
            sc = _scenario_from_ui_payload(body.get("scenario") or body)
            hosts = body.get("hosts") or ["127.0.0.1:41451"]
            with tempfile.TemporaryDirectory() as tmp:
                out_dir = Path(tmp) / "airsim_mission_bundle"
                export_mission_bundle(sc, out_dir)
                dist_cfg = build_distributed_config(body.get("scenario") or body, hosts)
                (out_dir / "distributed_config.json").write_text(json.dumps(dist_cfg, ensure_ascii=False, indent=2), encoding="utf-8")
                buf = io.BytesIO()
                with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
                    for f in sorted(out_dir.rglob("*")):
                        if f.is_file():
                            zf.write(f, Path("airsim_mission_bundle") / f.relative_to(out_dir))
                self._send_bytes(buf.getvalue(), "application/zip", filename="airsim_mission_bundle.zip")
            return

        if path == "/api/distributed/config":
            hosts = body.get("hosts") or ["127.0.0.1:41451", "192.168.1.102:41451"]
            cfg = build_distributed_config(body.get("scenario") or body, hosts)
            self._send_json(cfg)
            return

        if path == "/api/validate":
            sc = _scenario_from_ui_payload(body)
            issues = [asdict(i) for i in validate_scenario(sc)]
            self._send_json({"ok": not any(i["severity"] == "error" for i in issues), "issues": issues})
            return

        if path == "/api/scenarios/save":
            name = str(body.get("name") or "scenario").strip().replace("/", "_")
            target = SCENARIOS_DIR / f"{name}.json"
            target.write_text(json.dumps(body, ensure_ascii=False, indent=2), encoding="utf-8")
            self._send_json({"ok": True, "path": str(target)})
            return

        if path == "/api/scenarios/autosave":
            AUTOSAVE_FILE.write_text(json.dumps(body, ensure_ascii=False, indent=2), encoding="utf-8")
            self._send_json({"ok": True})
            return

        if path == "/api/plugins/save":
            pid = str(body.get("id") or f"custom_{int(time.time())}").strip().replace("/", "_")
            plugin_data = {
                "id": pid,
                "name": str(body.get("name") or pid),
                "vehicle_type": str(body.get("vehicle_type") or "drone"),
                "description": str(body.get("description") or "自定义控制算法插件"),
                "params": dict(body.get("params") or {"max_speed": 10.0, "kp": 1.5}),
                "code": str(body.get("code") or "def step(state, target, params):\n    return {'vx': 0, 'vy': 0, 'vz': 0}\n"),
            }
            target = USER_PLUGINS_DIR / f"{pid}.json"
            target.write_text(json.dumps(plugin_data, ensure_ascii=False, indent=2), encoding="utf-8")
            self._send_json({"ok": True, "plugin": plugin_data, "path": str(target)})
            return

        if path == "/api/airsim/connect":
            res = RPC_BRIDGE.connect(
                engine=str(body.get("engine") or "AirSim"),
                host=str(body.get("host") or "127.0.0.1"),
                port=int(body.get("port") or 41451),
            )
            self._send_json(res)
            return

        if path == "/api/airsim/disconnect":
            self._send_json(RPC_BRIDGE.disconnect())
            return

        if path == "/api/sandbox/start":
            global ACTIVE_SANDBOX
            sc = _scenario_from_ui_payload(body.get("scenario") or body)
            ACTIVE_SANDBOX = OfflineSandbox(sc, seed=int(body.get("seed") or 42))
            snap = ACTIVE_SANDBOX.step(0.05)
            self._send_json({"ok": True, "snapshot": asdict(snap)})
            return

        if path == "/api/sandbox/step":
            if ACTIVE_SANDBOX is None:
                ACTIVE_SANDBOX = OfflineSandbox(build_template("air_ground"))
            steps = max(1, min(50, int(body.get("steps") or 1)))
            dt = float(body.get("dt") or 0.05)
            snap = None
            for _ in range(steps):
                snap = ACTIVE_SANDBOX.step(dt)
            self._send_json({"ok": True, "snapshot": asdict(snap)})
            return

        if path == "/api/obstacles/control":
            if ACTIVE_SANDBOX is None:
                ACTIVE_SANDBOX = OfflineSandbox(build_template("air_ground"))
            oid = str(body.get("obstacle_id") or "")
            pose = tuple(body["pose"]) if isinstance(body.get("pose"), list) and len(body["pose"]) == 3 else None
            sb_res = ACTIVE_SANDBOX.update_obstacle_control(
                obstacle_id=oid,
                motion_mode=body.get("motion_mode"),
                motion_speed=body.get("motion_speed"),
                patrol_radius=body.get("patrol_radius"),
                pose=pose,
                waypoints=body.get("waypoints"),
            )
            rpc_res = None
            if pose is not None:
                rpc_res = RPC_BRIDGE.set_obstacle_pose(oid, pose[0], pose[1], pose[2], float(body.get("yaw", 0.0)))
            self._send_json({"ok": sb_res.get("ok", False), "sandbox": sb_res, "rpc": rpc_res})
            return

        if path == "/api/comm/config":
            if ACTIVE_SANDBOX is None:
                ACTIVE_SANDBOX = OfflineSandbox(build_template("air_ground"))
            stats = ACTIVE_SANDBOX.comm_bus.configure(
                mode=body.get("mode"),
                latency_ms=body.get("latency_ms"),
                jitter_ms=body.get("jitter_ms"),
                packet_loss_pct=body.get("packet_loss_pct"),
                max_range_m=body.get("max_range_m"),
                los_occlusion=body.get("los_occlusion"),
                jamming=body.get("jamming"),
            )
            self._send_json({"ok": True, "comm_stats": stats})
            return

        if path == "/api/comm/send":
            if ACTIVE_SANDBOX is None:
                ACTIVE_SANDBOX = OfflineSandbox(build_template("air_ground"))
            res = ACTIVE_SANDBOX.inject_comm_message(
                src_id=str(body.get("src_id") or "D1"),
                dst_id=str(body.get("dst_id") or "*"),
                topic=str(body.get("topic") or "leader_cmd"),
                payload=dict(body.get("payload") or {"cmd": "encircle"}),
            )
            proto = str(body.get("protocol") or "MAVLink v2")
            pkt = PROTOCOL_RECORDER.record(proto, str(body.get("src_id") or "D1"), str(body.get("dst_id") or "*"), str(body.get("topic") or "leader_cmd"), dict(body.get("payload") or {}))
            res["recorded_packet"] = pkt
            self._send_json(res)
            return

        if path == "/api/protocols/encode":
            pkt = PROTOCOL_RECORDER.record(
                protocol=str(body.get("protocol") or "MAVLink v2"),
                src_id=str(body.get("src_id") or "D1"),
                dst_id=str(body.get("dst_id") or "D2"),
                topic=str(body.get("topic") or "state"),
                payload=dict(body.get("payload") or {}),
                sysid=int(body.get("sysid") or 1),
            )
            self._send_json({"ok": True, "packet": pkt})
            return

        if path == "/api/protocols/decode":
            hex_str = str(body.get("hex") or "")
            self._send_json(decode_mavlink_v2(hex_str))
            return

        if path == "/api/airsim/command":
            res = RPC_BRIDGE.send_command(
                vehicle_id=str(body.get("vehicle_id") or "D1"),
                command=str(body.get("command") or "hover"),
                params=dict(body.get("params") or {}),
            )
            self._send_json(res)
            return

        if path == "/api/airsim/weather":
            res = RPC_BRIDGE.apply_weather(
                rain=float(body.get("rain", 0.0)),
                snow=float(body.get("snow", 0.0)),
                fog=float(body.get("fog", 0.0)),
                wind_speed=float(body.get("wind_speed", 0.0)),
                time_of_day=float(body.get("time_of_day", 12.0)),
            )
            self._send_json(res)
            return

        if path == "/api/airsim/teleop":
            res = RPC_BRIDGE.send_teleop(
                vehicle_id=str(body.get("vehicle_id") or "D1"),
                vehicle_type=str(body.get("vehicle_type") or "drone"),
                cmd=dict(body.get("cmd") or {}),
            )
            self._send_json(res)
            return

        if path == "/api/batch/run":
            sc = _scenario_from_ui_payload(body.get("scenario") or body)
            runs = max(1, min(30, int(body.get("runs") or 6)))
            duration = max(5.0, min(120.0, float(body.get("duration") or 20.0)))
            max_wind = max(0.0, min(30.0, float(body.get("max_wind") or 8.0)))
            summary = run_batch_sweep(sc, runs=runs, duration_s=duration, max_wind=max_wind, replay_dir=default_replay_dir())
            with tempfile.NamedTemporaryFile(suffix=".csv", delete=False) as tf:
                csv_path = Path(tf.name)
            export_batch_csv(summary, csv_path)
            csv_text = csv_path.read_text(encoding="utf-8")
            csv_path.unlink(missing_ok=True)
            self._send_json({"summary": asdict(summary), "csv": csv_text})
            return

        if path == "/api/replays/save":
            name = str(body.get("name") or f"replay_{int(time.time())}")
            saved = save_replay(body, directory=default_replay_dir(), name=name)
            self._send_json({"ok": True, "path": str(saved), "id": saved.stem})
            return

        self._send_json({"error": f"Unknown endpoint: {path}"}, status=404)

    def do_DELETE(self) -> None:
        path = urllib.parse.urlparse(self.path).path
        if path.startswith("/api/plugins/"):
            pid = urllib.parse.unquote(path.split("/api/plugins/", 1)[1])
            target = USER_PLUGINS_DIR / f"{pid}.json"
            if target.exists():
                target.unlink()
                self._send_json({"ok": True})
                return
            self._send_json({"ok": False, "error": "Plugin not found or built-in"}, status=404)
            return

        if path.startswith("/api/replays/"):
            rid = urllib.parse.unquote(path.split("/api/replays/", 1)[1])
            target = default_replay_dir() / (rid if rid.endswith(".json") else f"{rid}.json")
            if target.exists():
                target.unlink()
                self._send_json({"ok": True})
                return
            self._send_json({"ok": False, "error": "Replay not found"}, status=404)
            return

        self._send_json({"error": "Not found"}, status=404)


def create_server(host: str = "127.0.0.1", port: int = 0) -> ThreadingHTTPServer:
    actual_port = port or find_free_port(8765)
    return ThreadingHTTPServer((host, actual_port), AirSimStudioHandler)


def main() -> None:
    parser = argparse.ArgumentParser(description="Launch AirSim Studio 3.1 Full-Stack Workbench")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=0, help="Port (0 = auto)")
    parser.add_argument("--no-browser", action="store_true", help="Do not open browser automatically")
    parser.add_argument("--desktop", action="store_true", help="Open inside native desktop window (requires pywebview)")
    args = parser.parse_args()

    server = create_server(args.host, args.port)
    port = server.server_address[1]
    url = f"http://{args.host}:{port}/index.html"
    print(f"AirSim Studio 3.1 running at {url} (22 REST APIs active)")

    if args.desktop:
        try:
            import webview  # type: ignore
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            webview.create_window("AirSim Studio 3.1", url, width=1440, height=900, background_color="#0b0c0e")
            webview.start()
            server.shutdown()
            return
        except ImportError:
            print("pywebview not installed; falling back to default browser.")

    if not args.no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nAirSim Studio stopped.")
    finally:
        SIM_MANAGER.stop()
        server.server_close()


if __name__ == "__main__":
    main()
