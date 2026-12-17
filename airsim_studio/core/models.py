"""Clean, strongly-typed domain models for AirSim Studio."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

# Supported Simulator Engines
ENGINES = ("AirSim", "Cosys-AirSim", "Project AirSim")

# Vehicle controllers / chassis
DRONE_CONTROLLERS = ("SimpleFlight", "PX4", "ArduCopter")
CAR_CONTROLLERS = ("PhysXCar", "OffRoadCar", "TrackedVehicle")

# 10 Camera Types
CAMERA_TYPES = (
    ("Scene", "彩色图 (RGB)"),
    ("DepthPlanar", "平面深度图"),
    ("DepthPerspective", "透视深度图"),
    ("DepthVis", "可视化深度"),
    ("Segmentation", "语义分割图"),
    ("Infrared", "红外热成像"),
    ("OpticalFlow", "光流图"),
    ("OpticalFlowVis", "可视化光流"),
    ("DisparityNormalized", "视差图"),
    ("SurfaceNormals", "表面法线图"),
)

CAMERA_MOUNTS = (
    ("front_center", "前视"),
    ("back_center", "后视"),
    ("left_center", "左视"),
    ("right_center", "右视"),
    ("bottom_center", "下视"),
)

# 9 Non-Camera Sensors
SENSOR_TYPES = (
    ("Lidar", "激光雷达 (LiDAR)"),
    ("GPULidar", "GPU 激光雷达"),
    ("Radar", "毫米波雷达"),
    ("Sonar", "超声波声呐"),
    ("GPS", "GPS 定位"),
    ("IMU", "惯导 (IMU)"),
    ("Barometer", "气压计"),
    ("Magnetometer", "磁力计"),
    ("Distance", "测距仪"),
)

# Obstacle Categories & 6 Motion Modes
OBSTACLE_CATEGORIES = (
    ("building", "建筑"),
    ("fence", "围栏"),
    ("barrier", "路障"),
    ("tree", "树木"),
    ("bridge", "桥梁"),
    ("platform", "移动平台"),
)

OBSTACLE_MOTIONS = (
    ("static", "静止固定"),
    ("waypoints", "航点往返"),
    ("patrol_rect", "矩形巡逻"),
    ("spline_curve", "平滑曲线"),
    ("evade_drone", "遇机逃逸"),
    ("follow_chaser", "跟随追逐者"),
)

# Built-in Control Algorithm Plugins
BUILTIN_ALGORITHMS: dict[str, dict[str, Any]] = {
    "pure_pursuit_drone": {
        "name": "无人机纯追踪 (Pure Pursuit)",
        "vehicle_kind": "drone",
        "description": "经典多旋翼前视纯追踪拦截算法，支持速度上限与高度保持。",
        "default_params": {
            "max_speed": 12.0,
            "lookahead_m": 4.5,
            "kp_xy": 1.6,
            "kp_z": 1.2,
            "capture_radius": 2.5,
        },
        "code": (
            "def compute_velocity(self_pos, target_pos, params):\n"
            "    dx = target_pos.x - self_pos.x\n"
            "    dy = target_pos.y - self_pos.y\n"
            "    dz = target_pos.z - self_pos.z\n"
            "    dist = (dx*dx + dy*dy + dz*dz) ** 0.5 + 1e-6\n"
            "    speed = min(params['max_speed'], dist * params['kp_xy'])\n"
            "    return (dx/dist * speed, dy/dist * speed, dz/dist * speed * params['kp_z'])\n"
        ),
    },
    "ackermann_car_pursuit": {
        "name": "车辆阿克曼转向追踪 (Ackermann)",
        "vehicle_kind": "car",
        "description": "面向地面车辆的前轮阿克曼转向几何追逐算法，平滑限制转弯半径。",
        "default_params": {
            "max_speed": 14.0,
            "wheelbase_m": 2.7,
            "max_steer_deg": 35.0,
            "lookahead_m": 6.0,
            "capture_radius": 3.0,
        },
        "code": (
            "import math\n"
            "def compute_ackermann(self_pose, target_pos, params):\n"
            "    dx = target_pos.x - self_pose.x\n"
            "    dy = target_pos.y - self_pose.y\n"
            "    alpha = math.atan2(dy, dx) - self_pose.yaw\n"
            "    steer = math.atan2(2.0 * params['wheelbase_m'] * math.sin(alpha), params['lookahead_m'])\n"
            "    max_rad = math.radians(params['max_steer_deg'])\n"
            "    return max(-max_rad, min(max_rad, steer))\n"
        ),
    },
    "evasive_maneuver": {
        "name": "智能机动逃逸 (Evasive Target)",
        "vehicle_kind": "any",
        "description": "目标载具自主规避追逐者并沿曲线机动，用于测试拦截算法鲁棒性。",
        "default_params": {
            "cruise_speed": 8.5,
            "turn_rate": 0.45,
            "evade_gain": 1.4,
        },
        "code": (
            "import math\n"
            "def compute_evade(self_pos, chaser_pos, t, params):\n"
            "    dx = self_pos.x - chaser_pos.x\n"
            "    dy = self_pos.y - chaser_pos.y\n"
            "    ang = math.atan2(dy, dx) + 0.35 * math.sin(t * params['turn_rate'])\n"
            "    v = params['cruise_speed']\n"
            "    return (math.cos(ang) * v, math.sin(ang) * v, 0.0)\n"
        ),
    },
}


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    z: float = -5.0
    yaw: float = 0.0


@dataclass
class CameraConfig:
    mount: str = "front_center"
    image_type: str = "Scene"
    width: int = 640
    height: int = 480
    fov_degrees: float = 90.0


@dataclass
class VehicleSpec:
    id: str
    kind: str = "drone"  # "drone" | "car"
    role: str = "chaser"  # "chaser" | "target" | "ally"
    controller: str = "SimpleFlight"
    pose: Pose = field(default_factory=Pose)
    algorithm: str = "pure_pursuit_drone"
    algorithm_params: dict[str, float] = field(default_factory=dict)
    cameras: list[CameraConfig] = field(default_factory=lambda: [CameraConfig()])
    sensors: list[str] = field(default_factory=lambda: ["GPS", "IMU"])
    waypoints: list[tuple[float, float, float]] = field(default_factory=list)

    def ensure_defaults(self) -> None:
        if not self.algorithm_params:
            algo = BUILTIN_ALGORITHMS.get(self.algorithm)
            if algo:
                self.algorithm_params = dict(algo["default_params"])


@dataclass
class ObstacleSpec:
    id: str
    category: str = "building"
    pose: Pose = field(default_factory=lambda: Pose(12.0, 0.0, 0.0))
    size_x: float = 4.0
    size_y: float = 4.0
    size_z: float = 8.0
    motion_mode: str = "static"  # static, waypoints, patrol_rect, spline_curve, evade_drone, follow_chaser
    motion_speed: float = 3.0
    patrol_radius: float = 10.0


@dataclass
class RelationSpec:
    source_id: str
    target_id: str
    kind: str = "pursuit"  # "pursuit" | "comm" | "perception_share"
    capture_radius: float = 2.8


@dataclass
class WeatherSpec:
    rain: float = 0.0
    snow: float = 0.0
    fog: float = 0.0
    wind_speed: float = 2.0
    wind_dir_deg: float = 45.0
    time_of_day: float = 10.0  # 0..24
    clock_speed: float = 1.0


@dataclass
class CommSpec:
    mode: str = "broadcast"  # "broadcast" | "leader_cmd" | "target_share"
    latency_ms: float = 25.0
    packet_loss_pct: float = 1.0


@dataclass
class SimEngineConfig:
    engine: str = "AirSim"
    executable_path: str = ""
    map_name: str = "Blocks"
    render_mode: str = "windowed"  # "windowed" | "headless"
    sim_mode: str = "auto"  # "auto" | "Multirotor" | "Car"
    view_mode: str = "FlyWithMe"
    rpc_host: str = "127.0.0.1"
    rpc_port: int = 41451
    record_enabled: bool = True
    distributed_nodes: int = 1


@dataclass
class Scenario:
    name: str = "未命名场景"
    description: str = ""
    vehicles: list[VehicleSpec] = field(default_factory=list)
    obstacles: list[ObstacleSpec] = field(default_factory=list)
    relations: list[RelationSpec] = field(default_factory=list)
    weather: WeatherSpec = field(default_factory=WeatherSpec)
    comm: CommSpec = field(default_factory=CommSpec)
    engine_cfg: SimEngineConfig = field(default_factory=SimEngineConfig)

    def get_vehicle(self, vid: str) -> VehicleSpec | None:
        return next((v for v in self.vehicles if v.id == vid), None)

    def get_obstacle(self, oid: str) -> ObstacleSpec | None:
        return next((o for o in self.obstacles if o.id == oid), None)

    def all_entity_ids(self) -> list[str]:
        return [v.id for v in self.vehicles] + [o.id for o in self.obstacles]

    def effective_sim_mode(self) -> str:
        if self.engine_cfg.sim_mode != "auto":
            return self.engine_cfg.sim_mode
        if self.vehicles and all(v.kind == "car" for v in self.vehicles):
            return "Car"
        return "Multirotor"

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False, indent=2)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Scenario":
        vehicles = []
        for vd in data.get("vehicles", []):
            pose = Pose(**vd.get("pose", {}))
            cams = [CameraConfig(**c) for c in vd.get("cameras", [])] or [CameraConfig()]
            wps = [tuple(w) for w in vd.get("waypoints", [])]
            v = VehicleSpec(
                id=vd["id"],
                kind=vd.get("kind", "drone"),
                role=vd.get("role", "chaser"),
                controller=vd.get("controller", "SimpleFlight"),
                pose=pose,
                algorithm=vd.get("algorithm", "pure_pursuit_drone"),
                algorithm_params=dict(vd.get("algorithm_params", {})),
                cameras=cams,
                sensors=list(vd.get("sensors", ["GPS", "IMU"])),
                waypoints=wps,
            )
            v.ensure_defaults()
            vehicles.append(v)

        obstacles = []
        for od in data.get("obstacles", []):
            obstacles.append(
                ObstacleSpec(
                    id=od["id"],
                    category=od.get("category", "building"),
                    pose=Pose(**od.get("pose", {})),
                    size_x=float(od.get("size_x", 4.0)),
                    size_y=float(od.get("size_y", 4.0)),
                    size_z=float(od.get("size_z", 8.0)),
                    motion_mode=od.get("motion_mode", "static"),
                    motion_speed=float(od.get("motion_speed", 3.0)),
                    patrol_radius=float(od.get("patrol_radius", 10.0)),
                )
            )

        relations = [RelationSpec(**rd) for rd in data.get("relations", [])]
        weather = WeatherSpec(**data.get("weather", {}))
        comm = CommSpec(**data.get("comm", {}))
        engine_cfg = SimEngineConfig(**data.get("engine_cfg", {}))
        return cls(
            name=data.get("name", "未命名场景"),
            description=data.get("description", ""),
            vehicles=vehicles,
            obstacles=obstacles,
            relations=relations,
            weather=weather,
            comm=comm,
            engine_cfg=engine_cfg,
        )

    @classmethod
    def from_json(cls, raw: str) -> "Scenario":
        return cls.from_dict(json.loads(raw))


def discover_custom_plugins(plugins_dir: Path | None = None) -> dict[str, dict[str, Any]]:
    """Discover optional user JSON/Python algorithm plugins in `plugins/`."""
    found = dict(BUILTIN_ALGORITHMS)
    if plugins_dir is None or not plugins_dir.exists():
        return found
    for manifest in sorted(plugins_dir.glob("*.json")):
        try:
            data = json.loads(manifest.read_text(encoding="utf-8"))
            pid = str(data.get("id") or manifest.stem)
            found[pid] = {
                "name": str(data.get("name", pid)),
                "vehicle_kind": str(data.get("vehicle_kind", "any")),
                "description": str(data.get("description", "用户自定义控制算法插件")),
                "default_params": {k: float(v) for k, v in data.get("default_params", {}).items()},
                "code": str(data.get("code", "# Custom user algorithm plugin")),
            }
        except Exception:
            continue
    return found


def distance_3d(a: Pose, b: Pose) -> float:
    return math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)
