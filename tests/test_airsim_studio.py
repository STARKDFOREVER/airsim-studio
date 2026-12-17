"""End-to-end automated verification suite for AirSim Studio 2.0 (core + UI + architecture isolation)."""

from __future__ import annotations

import ast

from pathlib import Path

from airsim_studio.core.batch_runner import export_batch_csv, export_batch_json, run_batch_sweep

from airsim_studio.core.docs_kb import ScenarioHistory, search_docs

from airsim_studio.core.models import Scenario, discover_custom_plugins

from airsim_studio.core.replay_store import list_replays, load_replay, save_replay

from airsim_studio.core.sandbox import OfflineSandbox, TeleopCommand

from airsim_studio.core.settings_gen import deploy_settings_locally, export_mission_bundle, generate_settings_dict

from airsim_studio.core.templates import TEMPLATE_CATALOG, build_template

from airsim_studio.core.validation import validate_scenario

def test_all_8_templates_and_serialization() -> None:
    assert len(TEMPLATE_CATALOG) == 8
    for item in TEMPLATE_CATALOG:
        sc = build_template(item["id"])
        restored = Scenario.from_json(sc.to_json())
        assert restored.name == sc.name
        assert len(restored.vehicles) == len(sc.vehicles)
        assert len(restored.obstacles) == len(sc.obstacles)
        assert len(restored.relations) == len(sc.relations)

def test_settings_generation_deploy_backup_and_bundle(tmp_path: Path) -> None:
    sc = build_template("air_ground")
    cfg = generate_settings_dict(sc)
    assert "Vehicles" in cfg and "D1" in cfg["Vehicles"] and "C1" in cfg["Vehicles"]

    target = tmp_path / "settings.json"
    target.write_text('{"old": true}', encoding="utf-8")
    dest, backup = deploy_settings_locally(sc, target_path=target)
    assert dest.exists()
    assert backup is not None and backup.exists()

    bundle = export_mission_bundle(sc, tmp_path / "mission_bundle")
    assert (bundle / "settings.json").exists()
    assert (bundle / "scenario.json").exists()
    assert (bundle / "run_mission.py").exists()

def test_sandbox_teleop_waypoints_and_replay(tmp_path: Path) -> None:
    sc = build_template("1v1")
    sim = OfflineSandbox(sc)
    snap1 = sim.step(0.1)
    assert snap1.time_s > 0
    sim.set_teleop("D1", TeleopCommand(vx=5.0, vy=1.0, vz=0.0))
    sim.step(0.1)
    assert sim.vehicles["D1"].mode == "teleop"
    sim.set_waypoints("D1", [(10.0, 10.0, -6.0), (-10.0, 10.0, -6.0)])
    sim.step(0.1)
    assert sim.vehicles["D1"].mode == "waypoint"

    rpath = save_replay(sim.to_replay_payload(), tmp_path, name="unit_test")
    assert rpath in list_replays(tmp_path)
    loaded = load_replay(rpath)
    assert len(loaded["frames"]) >= 1

def test_batch_sweep_and_exports(tmp_path: Path) -> None:
    sc = build_template("1v1")
    summary = run_batch_sweep(sc, runs=3, duration_s=10.0, max_wind=4.0, replay_dir=tmp_path)
    assert summary.total_runs == 3
    assert len(summary.records) == 3
    csv_p = export_batch_csv(summary, tmp_path / "out.csv")
    json_p = export_batch_json(summary, tmp_path / "out.json")
    assert csv_p.exists() and json_p.exists()

def test_validation_history_docs_and_custom_plugins(tmp_path: Path) -> None:
    sc = build_template("blank")
    issues = validate_scenario(sc)
    assert any(i.code == "NO_VEHICLES" for i in issues)

    hist = ScenarioHistory(sc, autosave_path=tmp_path / "draft.json")
    sc2 = build_template("2v2")
    hist.push(sc2)
    assert hist.can_undo()
    assert hist.undo().name == "空白场景"  # type: ignore[union-attr]
    assert hist.redo().name == "2v2 协同拦截"  # type: ignore[union-attr]

    assert len(search_docs("Cosys")) >= 1
    plugins = discover_custom_plugins(Path(__file__).resolve().parents[1] / "plugins")
    assert "sample_pid_pursuit" in plugins

def test_web_app_bundle_ready():
    from airsim_studio.web_server import WEB_DIR, find_free_port
    index_html = WEB_DIR / "index.html"
    assert index_html.exists()
    content = index_html.read_text(encoding="utf-8")
    assert "AirSim Studio" in content and "three.min.js" in content
    port = find_free_port(8765)
    assert 1024 <= port <= 65535


def test_rest_api_endpoints_e2e(tmp_path):
    import io, json, threading, urllib.request, zipfile
    from airsim_studio.web_server import create_server

    server = create_server("127.0.0.1", 0)
    port = server.server_address[1]
    base = f"http://127.0.0.1:{port}"
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()

    def req(method, path, payload=None):
        data = json.dumps(payload).encode("utf-8") if payload is not None else None
        r = urllib.request.Request(base + path, data=data, method=method, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(r, timeout=5) as resp:
            return resp.status, resp.headers.get("Content-Type", ""), resp.read()

    try:
        # 1. Health & HTML bridge injection
        st, _, raw = req("GET", "/api/health")
        assert st == 200 and json.loads(raw)["api_count"] == 36
        st, _, html = req("GET", "/index.html")
        assert st == 200 and b"/studio-api-bridge.js" in html

        # 2. Templates, Map Scan, Sim Status, Docs
        st, _, raw = req("GET", "/api/templates")
        assert len(json.loads(raw)["templates"]) == 8
        st, _, raw = req("GET", "/api/templates/air_ground")
        sc = json.loads(raw)
        assert len(sc["vehicles"]) == 3
        st, _, raw = req("GET", "/api/sim/scan")
        assert "maps" in json.loads(raw)
        st, _, raw = req("GET", "/api/sim/status")
        assert "ports" in json.loads(raw)
        st, _, raw = req("GET", "/api/docs?q=AirSim")
        assert len(json.loads(raw)["docs"]) >= 1

        # 3. Validate, Settings Generate, Backup-Safe Deploy, Distributed Config, Mission Bundle ZIP
        st, _, raw = req("POST", "/api/validate", sc)
        assert json.loads(raw)["ok"] is True
        st, _, raw = req("POST", "/api/settings/generate", sc)
        assert "Vehicles" in json.loads(raw)["settings"]

        target_settings = tmp_path / "settings.json"
        target_settings.write_text('{"old": true}', encoding="utf-8")
        st, _, raw = req("POST", "/api/settings/deploy", {"scenario": sc, "target_path": str(target_settings)})
        dep = json.loads(raw)
        assert dep["ok"] is True and dep["backup_path"]

        st, _, raw = req("POST", "/api/distributed/config", {"scenario": sc, "hosts": ["127.0.0.1:41451", "10.0.0.2:41451"]})
        assert len(json.loads(raw)["nodes"]) == 2

        st, ct, zip_bytes = req("POST", "/api/package/export", {"scenario": sc})
        assert st == 200 and "application/zip" in ct
        with zipfile.ZipFile(io.BytesIO(zip_bytes)) as zf:
            names = zf.namelist()
            assert any(n.endswith("settings.json") for n in names)
            assert any(n.endswith("distributed_config.json") for n in names)

        # 4. Plugins CRUD
        st, _, raw = req("POST", "/api/plugins/save", {"id": "pytest_plugin", "name": "Test PID", "params": {"kp": 2.0}})
        assert json.loads(raw)["ok"] is True
        st, _, raw = req("GET", "/api/plugins")
        assert any(p["id"] == "pytest_plugin" for p in json.loads(raw)["plugins"])
        st, _, raw = req("DELETE", "/api/plugins/pytest_plugin")
        assert json.loads(raw)["ok"] is True

        # 5. Batch Sweep & Replays
        st, _, raw = req("POST", "/api/batch/run", {"scenario": sc, "runs": 2, "duration": 6, "max_wind": 4})
        b = json.loads(raw)
        assert len(b["summary"]["records"]) == 2 and len(b["csv"].splitlines()) >= 3
        st, _, raw = req("GET", "/api/replays")
        assert "replays" in json.loads(raw)
    finally:
        server.shutdown()
        server.server_close()


def test_realworld_algorithms_obstacles_and_comm():
    import json, threading, urllib.request
    from airsim_studio.core.algorithms import list_algorithm_metadata
    from airsim_studio.core.comm_bus import CommBus, has_line_of_sight
    from airsim_studio.core.algorithms import AgentState, ObstacleState
    from airsim_studio.core.templates import build_template
    from airsim_studio.core.sandbox import OfflineSandbox
    from airsim_studio.web_server import create_server

    # 1. Verify all 9 algorithms covering drone/car chasers AND drone/car targets
    algos = list_algorithm_metadata()
    ids = {a["id"] for a in algos}
    assert {"pure_pursuit_drone", "pn_intercept_drone", "apf_avoid_pursuit_drone",
            "cooperative_encircle_drone", "steering_chase_car", "intercept_block_car",
            "evade_3d_jink_drone", "evade_ackermann_car", "cover_seeking_car"}.issubset(ids)

    # 2. Verify 3D LOS occlusion & CommBus jamming/delivery
    bldg = ObstacleState("O1", "building", 10.0, 0.0, 0.0, 10.0, 0.0, 0.0, 6.0, 6.0, 15.0, "static", 0.0)
    assert has_line_of_sight((0.0, 0.0, -5.0), (20.0, 0.0, -5.0), [bldg]) is False
    assert has_line_of_sight((0.0, 0.0, -20.0), (20.0, 0.0, -20.0), [bldg]) is True

    bus = CommBus(mode="target_share", latency_ms=20.0, packet_loss_pct=0.0, jamming=True)
    vmap = {"D1": AgentState("D1", "drone", "chaser", 0, 0, -5, 0), "C1": AgentState("C1", "car", "chaser", 5, 0, 0, 0)}
    pkt = bus.send("D1", "C1", "target_sighting", {"x": 15, "y": 5}, 1.0, vmap, [])
    assert pkt.dropped is True and pkt.drop_reason == "jammed"

    # 3. Verify Drone + Car chasing Car target with cover_seeking_car & dynamic obstacle control
    sc = build_template("air_ground")
    for v in sc.vehicles:
        if v.role == "target":
            v.kind = "car"
            v.algorithm = "cover_seeking_car"
        elif v.kind == "drone":
            v.algorithm = "pn_intercept_drone"
        else:
            v.algorithm = "intercept_block_car"
    sb = OfflineSandbox(sc)
    res_obs = sb.update_obstacle_control("O1", motion_mode="follow_chaser", motion_speed=4.0)
    assert res_obs["ok"] is True
    for _ in range(25):
        snap = sb.step(0.05)
    assert snap.comm_stats["total_sent"] > 0

    # 4. Verify new REST APIs (/api/algorithms, /api/obstacles/control, /api/comm/config, /api/comm/send, /api/airsim/command, /api/airsim/weather)
    server = create_server("127.0.0.1", 0)
    base = f"http://127.0.0.1:{server.server_address[1]}"
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    def req(method, path, payload=None):
        data = json.dumps(payload).encode("utf-8") if payload is not None else None
        r = urllib.request.Request(base + path, data=data, method=method, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(r, timeout=5) as resp:
            return resp.status, json.loads(resp.read())
    try:
        st, j = req("GET", "/api/algorithms")
        assert st == 200 and len(j["algorithms"]) == 9
        st, j = req("POST", "/api/sandbox/start", sc.to_dict())
        assert st == 200 and j["ok"] is True
        st, j = req("POST", "/api/obstacles/control", {"obstacle_id": "O1", "motion_mode": "flee_drone", "motion_speed": 5.0})
        assert st == 200 and j["ok"] is True
        st, j = req("POST", "/api/comm/config", {"mode": "leader_cmd", "max_range_m": 80, "jamming": False})
        assert st == 200 and j["comm_stats"]["max_range_m"] == 80
        st, j = req("POST", "/api/comm/send", {"src_id": "D1", "dst_id": "*", "topic": "leader_cmd", "payload": {"cmd": "encircle"}})
        assert st == 200 and j["ok"] is True
        st, j = req("POST", "/api/airsim/command", {"vehicle_id": "D1", "command": "takeoff"})
        assert st == 200 and j["command"] == "takeoff"
        st, j = req("POST", "/api/airsim/weather", {"rain": 0.4, "wind_speed": 6.0})
        assert st == 200 and j["ok"] is True
    finally:
        server.shutdown()
        server.server_close()


def test_v40_mavlink_camera_and_obstacles():
    import json, threading, urllib.request
    from airsim_studio.core.protocols import encode_mavlink_v2, decode_mavlink_v2, encode_entity_packet
    from airsim_studio.core.algorithms import ObstacleState, step_obstacle_motion
    from airsim_studio.web_server import create_server

    # 1. MAVLink v2 binary encode + decode + X.25 CRC verification
    for msgid, fields in [
        (0, {"type": 2, "autopilot": 12}),
        (32, {"x": -12.5, "y": 8.0, "z": -6.0, "vx": 4.2, "vy": -1.1, "vz": 0.0}),
        (84, {"x": 20.0, "y": 15.0, "z": -5.0, "target_system": 2}),
        (253, {"severity": 6, "text": "TARGET_CAPTURED"}),
    ]:
        frame = encode_mavlink_v2(msgid, fields, sysid=1, compid=1, seq=7)
        dec = decode_mavlink_v2(frame)
        assert dec["ok"] is True and dec["crc_ok"] is True and dec["msgid"] == msgid

    # 2. Multi-protocol V2X-CAM & ROS2-DDS encoding
    v2x = encode_entity_packet("C-V2X", "C1", "T1", "state", {"x": 10, "y": 5, "speed": 12.0})
    assert "V2X" in v2x["protocol"]
    dds = encode_entity_packet("ROS 2 / DDS", "D1", "C1", "target_sighting", {"target_id": "T1"})
    assert "ROS 2" in dds["protocol"]

    # 3. 3D Obstacle helix_climb & figure_eight trajectories
    o = ObstacleState("O9", "aerial_balloon", 0, 0, -5, 0, 0, -5, 4, 4, 4, "helix_climb", 5.0, 10.0)
    nx, ny, nz = step_obstacle_motion(o, {}, 0.1, 2.0)
    assert nz < -5.0
    o.motion_mode = "figure_eight"
    fx, fy, fz = step_obstacle_motion(o, {}, 0.1, 1.5)
    assert fx != 0.0

    # 4. Live v4.0 REST APIs (/api/airsim/camera_frame, /api/airsim/sensors, /api/protocols/encode, /api/protocols/decode, /api/protocols/log)
    server = create_server("127.0.0.1", 0)
    base = f"http://127.0.0.1:{server.server_address[1]}"
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    def req(method, path, payload=None):
        data = json.dumps(payload).encode("utf-8") if payload is not None else None
        r = urllib.request.Request(base + path, data=data, method=method, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(r, timeout=5) as resp:
            return resp.status, json.loads(resp.read())
    try:
        st, j = req("GET", "/api/airsim/camera_frame?vehicle_id=D1&mount=front&image_type=Scene")
        assert st == 200 and j["image_type_code"] == 0
        st, j = req("GET", "/api/airsim/sensors?vehicle_id=D1&kind=drone")
        assert st == 200 and j["vehicle_id"] == "D1"
        st, enc = req("POST", "/api/protocols/encode", {"protocol": "MAVLink v2", "src_id": "D1", "dst_id": "D2", "topic": "state", "payload": {"x": 5, "y": 6, "z": -4}})
        assert st == 200 and enc["packet"]["crc_ok"] is True
        st, dec = req("POST", "/api/protocols/decode", {"hex": enc["packet"]["hex_frame"]})
        assert st == 200 and dec["ok"] is True and dec["crc_ok"] is True
        st, log = req("GET", "/api/protocols/log?protocol=MAVLink")
        assert st == 200 and log["total"] >= 1
    finally:
        server.shutdown()
        server.server_close()
