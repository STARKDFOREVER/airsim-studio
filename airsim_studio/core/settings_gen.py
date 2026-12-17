"""Automatic settings.json generator, one-click local deploy with backup, and portable mission bundle exporter."""

from __future__ import annotations

import json
import shutil
from datetime import datetime
from pathlib import Path
from typing import Any

from airsim_studio.core.models import Scenario


def generate_settings_dict(scenario: Scenario) -> dict[str, Any]:
    """Generate AirSim / Cosys-AirSim / Project AirSim compatible settings dictionary."""
    sim_mode = scenario.effective_sim_mode()
    vehicles: dict[str, Any] = {}

    for v in scenario.vehicles:
        vehicle_type = v.controller
        if v.kind == "car" and vehicle_type not in ("PhysXCar", "OffRoadCar", "TrackedVehicle"):
            vehicle_type = "PhysXCar"
        elif v.kind == "drone" and vehicle_type not in ("SimpleFlight", "PX4", "ArduCopter"):
            vehicle_type = "SimpleFlight"

        cams: dict[str, Any] = {}
        for idx, c in enumerate(v.cameras):
            cams[f"{c.mount}_{idx}"] = {
                "CaptureSettings": [
                    {
                        "ImageType": _image_type_code(c.image_type),
                        "Width": c.width,
                        "Height": c.height,
                        "FOV_Degrees": c.fov_degrees,
                    }
                ],
                "X": 0.4 if "front" in c.mount else (-0.4 if "back" in c.mount else 0.0),
                "Y": -0.3 if "left" in c.mount else (0.3 if "right" in c.mount else 0.0),
                "Z": 0.2 if "bottom" in c.mount else 0.0,
            }

        sensors: dict[str, Any] = {}
        for s in v.sensors:
            sensors[s] = {"SensorType": _sensor_type_code(s), "Enabled": True}

        vehicles[v.id] = {
            "VehicleType": vehicle_type,
            "X": round(v.pose.x, 3),
            "Y": round(v.pose.y, 3),
            "Z": round(v.pose.z, 3),
            "Yaw": round(v.pose.yaw, 2),
            "Cameras": cams,
            "Sensors": sensors,
        }

    cfg: dict[str, Any] = {
        "SettingsVersion": 1.2 if scenario.engine_cfg.engine != "Project AirSim" else 2.0,
        "SimMode": sim_mode,
        "Engine": scenario.engine_cfg.engine,
        "ClockSpeed": round(scenario.weather.clock_speed, 2),
        "ViewMode": scenario.engine_cfg.view_mode,
        "LocalHostIp": scenario.engine_cfg.rpc_host,
        "ApiServerPort": int(scenario.engine_cfg.rpc_port),
        "RpcEnabled": True,
        "TimeOfDay": {
            "Enabled": True,
            "StartDateTime": f"2026-06-15 {int(scenario.weather.time_of_day):02d}:00:00",
        },
        "Recording": {
            "RecordOnMove": bool(scenario.engine_cfg.record_enabled),
            "RecordInterval": 0.05,
        },
        "Vehicles": vehicles,
    }
    return cfg


def generate_settings_json(scenario: Scenario) -> str:
    return json.dumps(generate_settings_dict(scenario), ensure_ascii=False, indent=2)


def default_airsim_settings_path() -> Path:
    return Path.home() / "Documents" / "AirSim" / "settings.json"


def deploy_settings_locally(scenario: Scenario, target_path: Path | None = None) -> tuple[Path, Path | None]:
    """Write settings.json to local AirSim folder with automatic timestamped backup if existing."""
    dest = target_path or default_airsim_settings_path()
    dest.parent.mkdir(parents=True, exist_ok=True)
    backup_path: Path | None = None
    if dest.exists():
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        backup_path = dest.with_name(f"settings.backup_{stamp}.json")
        shutil.copy2(dest, backup_path)
    dest.write_text(generate_settings_json(scenario), encoding="utf-8")
    return dest, backup_path


def export_mission_bundle(scenario: Scenario, output_dir: Path) -> Path:
    """Export a standalone portable mission folder with settings.json, scenario.json, and run_mission.py."""
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / "settings.json").write_text(generate_settings_json(scenario), encoding="utf-8")
    (output_dir / "scenario.json").write_text(scenario.to_json(), encoding="utf-8")

    runner_script = f'''"""Portable mission runner exported by AirSim Studio."""
import json
from pathlib import Path

def main():
    here = Path(__file__).parent
    scenario = json.loads((here / "scenario.json").read_text(encoding="utf-8"))
    settings = json.loads((here / "settings.json").read_text(encoding="utf-8"))
    print(f"Mission: {{scenario['name']}} | Engine: {{settings.get('Engine')}} | Port: {{settings.get('ApiServerPort')}}")
    print(f"Vehicles: {{list(settings.get('Vehicles', {{}}).keys())}}")
    print("Copy settings.json to ~/Documents/AirSim/settings.json and start your simulator to connect via RPC.")

if __name__ == "__main__":
    main()
'''
    (output_dir / "run_mission.py").write_text(runner_script, encoding="utf-8")
    return output_dir


def _image_type_code(name: str) -> int:
    mapping = {
        "Scene": 0,
        "DepthPlanar": 1,
        "DepthPerspective": 2,
        "DepthVis": 3,
        "DisparityNormalized": 4,
        "Segmentation": 5,
        "SurfaceNormals": 6,
        "Infrared": 7,
        "OpticalFlow": 8,
        "OpticalFlowVis": 9,
    }
    return mapping.get(name, 0)


def _sensor_type_code(name: str) -> int:
    mapping = {
        "Barometer": 1,
        "IMU": 2,
        "GPS": 3,
        "Magnetometer": 4,
        "Distance": 5,
        "Lidar": 6,
        "GPULidar": 6,
        "Radar": 7,
        "Sonar": 5,
    }
    return mapping.get(name, 1)
