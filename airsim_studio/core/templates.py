"""8 built-in scenario templates for instant one-click startup."""

from __future__ import annotations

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
)

TEMPLATE_CATALOG: list[dict[str, str]] = [
    {"id": "blank", "title": "空白画布", "subtitle": "从零搭建自定义仿真任务", "badge": "自由", "accent": "#64748B"},
    {"id": "1v1", "title": "1v1 经典追逐", "subtitle": "单架追逐机锁定高速机动目标", "badge": "入门", "accent": "#3B82F6"},
    {"id": "2v2", "title": "2v2 协同拦截", "subtitle": "双机编队通信共享目标协同围堵", "badge": "编队", "accent": "#6366F1"},
    {"id": "3v2", "title": "3v2 蜂群围捕", "subtitle": "三机多角度合围两架机动目标", "badge": "集群", "accent": "#8B5CF6"},
    {"id": "urban", "title": "城市建筑穿梭", "subtitle": "密集楼宇群 + 动态移动障碍", "badge": "城市", "accent": "#0EA5E9"},
    {"id": "forest", "title": "密林障碍绕飞", "subtitle": "树林密集障碍与激光雷达避障", "badge": "避障", "accent": "#10B981"},
    {"id": "car_chase", "title": "地面车辆追逐", "subtitle": "阿克曼物理车高速道路追击", "badge": "地面", "accent": "#F59E0B"},
    {"id": "air_ground", "title": "空地协同追逐", "subtitle": "无人机空中侦察 + 地面车辆合围", "badge": "空地", "accent": "#EC4899"},
]


def _drone(vid: str, role: str, x: float, y: float, z: float = -6.0, controller: str = "SimpleFlight") -> VehicleSpec:
    algo = "pure_pursuit_drone" if role != "target" else "evasive_maneuver"
    v = VehicleSpec(
        id=vid,
        kind="drone",
        role=role,
        controller=controller,
        pose=Pose(x, y, z),
        algorithm=algo,
        cameras=[CameraConfig("front_center", "Scene"), CameraConfig("front_center", "DepthVis")],
        sensors=["GPS", "IMU", "Lidar"],
    )
    v.ensure_defaults()
    return v


def _car(vid: str, role: str, x: float, y: float, controller: str = "PhysXCar") -> VehicleSpec:
    algo = "ackermann_car_pursuit" if role != "target" else "evasive_maneuver"
    v = VehicleSpec(
        id=vid,
        kind="car",
        role=role,
        controller=controller,
        pose=Pose(x, y, 0.0),
        algorithm=algo,
        cameras=[CameraConfig("front_center", "Scene"), CameraConfig("front_center", "Segmentation")],
        sensors=["GPS", "IMU", "Radar"],
    )
    v.ensure_defaults()
    return v


def build_template(template_id: str) -> Scenario:
    if template_id == "blank":
        return Scenario(name="空白场景", description="从零开始自由配置载具、障碍与环境。")

    if template_id == "1v1":
        return Scenario(
            name="1v1 经典追逐",
            description="单架 SimpleFlight 追逐机拦截机动目标机。",
            vehicles=[
                _drone("D1", "chaser", -18.0, 0.0, -6.0),
                _drone("T1", "target", 18.0, 6.0, -6.0),
            ],
            obstacles=[
                ObstacleSpec("O1", "building", Pose(0.0, -10.0, 0.0), 5.0, 5.0, 12.0, "static"),
            ],
            relations=[RelationSpec("D1", "T1", "pursuit", 2.8)],
        )

    if template_id == "2v2":
        return Scenario(
            name="2v2 协同拦截",
            description="双机通过通信与感知共享协同拦截两架目标机。",
            vehicles=[
                _drone("D1", "chaser", -22.0, -10.0, -6.0),
                _drone("D2", "chaser", -22.0, 10.0, -7.0),
                _drone("T1", "target", 20.0, -8.0, -6.0),
                _drone("T2", "target", 22.0, 10.0, -7.0),
            ],
            obstacles=[
                ObstacleSpec("O1", "building", Pose(0.0, 0.0, 0.0), 5.0, 5.0, 14.0, "static"),
                ObstacleSpec("O2", "platform", Pose(4.0, 16.0, -5.0), 3.0, 3.0, 2.0, "patrol_rect", 3.5, 8.0),
            ],
            relations=[
                RelationSpec("D1", "T1", "pursuit", 2.8),
                RelationSpec("D2", "T2", "pursuit", 2.8),
                RelationSpec("D1", "D2", "comm"),
                RelationSpec("D1", "D2", "perception_share"),
            ],
            comm=CommSpec("target_share", 20.0, 1.0),
        )

    if template_id == "3v2":
        return Scenario(
            name="3v2 蜂群围捕",
            description="三架多旋翼编队围捕两架高机动目标机。",
            vehicles=[
                _drone("D1", "chaser", -26.0, -14.0, -6.0),
                _drone("D2", "chaser", -28.0, 0.0, -7.0),
                _drone("D3", "chaser", -26.0, 14.0, -6.0),
                _drone("T1", "target", 22.0, -10.0, -6.0),
                _drone("T2", "target", 24.0, 12.0, -7.0),
            ],
            obstacles=[
                ObstacleSpec("O1", "building", Pose(-2.0, -6.0, 0.0), 4.5, 4.5, 12.0, "static"),
                ObstacleSpec("O2", "building", Pose(6.0, 8.0, 0.0), 4.5, 4.5, 12.0, "static"),
            ],
            relations=[
                RelationSpec("D1", "T1", "pursuit", 2.8),
                RelationSpec("D2", "T1", "pursuit", 2.8),
                RelationSpec("D3", "T2", "pursuit", 2.8),
                RelationSpec("D1", "D2", "comm"),
                RelationSpec("D2", "D3", "comm"),
            ],
            comm=CommSpec("leader_cmd", 18.0, 0.5),
        )

    if template_id == "urban":
        return Scenario(
            name="城市建筑穿梭",
            description="高密度楼宇与动态巡逻障碍物中的追逐任务。",
            vehicles=[
                _drone("D1", "chaser", -26.0, -12.0, -8.0),
                _drone("T1", "target", 24.0, 14.0, -8.0),
            ],
            obstacles=[
                ObstacleSpec("B1", "building", Pose(-8.0, -6.0, 0.0), 6.0, 6.0, 18.0, "static"),
                ObstacleSpec("B2", "building", Pose(6.0, -8.0, 0.0), 6.0, 6.0, 20.0, "static"),
                ObstacleSpec("B3", "building", Pose(-4.0, 10.0, 0.0), 6.0, 6.0, 16.0, "static"),
                ObstacleSpec("B4", "bridge", Pose(12.0, 6.0, 0.0), 8.0, 3.0, 10.0, "static"),
                ObstacleSpec("M1", "platform", Pose(0.0, 2.0, -6.0), 3.0, 3.0, 2.0, "waypoints", 4.0, 12.0),
            ],
            relations=[RelationSpec("D1", "T1", "pursuit", 2.8)],
            weather=WeatherSpec(fog=0.15, wind_speed=3.5, wind_dir_deg=60.0, time_of_day=17.5),
            engine_cfg=SimEngineConfig(map_name="CityEnviron"),
        )

    if template_id == "forest":
        return Scenario(
            name="密林障碍绕飞",
            description="树木密集障碍群与激光雷达/深度视觉避障追逐。",
            vehicles=[
                _drone("D1", "chaser", -24.0, 0.0, -5.0),
                _drone("T1", "target", 22.0, 4.0, -5.0),
            ],
            obstacles=[
                ObstacleSpec("TR1", "tree", Pose(-10.0, -8.0, 0.0), 3.0, 3.0, 10.0, "static"),
                ObstacleSpec("TR2", "tree", Pose(-6.0, 6.0, 0.0), 3.0, 3.0, 11.0, "static"),
                ObstacleSpec("TR3", "tree", Pose(2.0, -3.0, 0.0), 3.5, 3.5, 12.0, "static"),
                ObstacleSpec("TR4", "tree", Pose(8.0, 9.0, 0.0), 3.0, 3.0, 10.0, "static"),
                ObstacleSpec("TR5", "tree", Pose(14.0, -7.0, 0.0), 3.0, 3.0, 11.0, "static"),
            ],
            relations=[RelationSpec("D1", "T1", "pursuit", 2.8)],
            weather=WeatherSpec(rain=0.2, fog=0.2, wind_speed=2.5, time_of_day=8.5),
            engine_cfg=SimEngineConfig(map_name="LandscapeMountains"),
        )

    if template_id == "car_chase":
        return Scenario(
            name="地面车辆追逐",
            description="阿克曼转向物理车在路障与动态障碍中的高速追击。",
            vehicles=[
                _car("C1", "chaser", -22.0, -4.0, "PhysXCar"),
                _car("C2", "target", 18.0, 6.0, "OffRoadCar"),
            ],
            obstacles=[
                ObstacleSpec("BAR1", "barrier", Pose(-2.0, 2.0, 0.0), 6.0, 2.0, 2.0, "static"),
                ObstacleSpec("F1", "fence", Pose(8.0, -10.0, 0.0), 8.0, 1.5, 2.5, "static"),
            ],
            relations=[RelationSpec("C1", "C2", "pursuit", 3.5)],
            engine_cfg=SimEngineConfig(sim_mode="Car", view_mode="SpringArmChase", map_name="Neighborhood"),
        )

    # Default: air_ground
    return Scenario(
        name="空地协同追逐",
        description="空中无人机侦察共享目标位置，地面车辆与无人机联合围堵。",
        vehicles=[
            _drone("D1", "chaser", -20.0, -12.0, -8.0),
            _car("C1", "chaser", -20.0, 10.0, "PhysXCar"),
            _car("T1", "target", 22.0, 2.0, "OffRoadCar"),
        ],
        obstacles=[
            ObstacleSpec("O1", "building", Pose(0.0, -4.0, 0.0), 5.0, 5.0, 12.0, "static"),
            ObstacleSpec("O2", "barrier", Pose(8.0, 10.0, 0.0), 5.0, 2.0, 2.0, "spline_curve", 2.5, 8.0),
        ],
        relations=[
            RelationSpec("D1", "T1", "pursuit", 3.0),
            RelationSpec("C1", "T1", "pursuit", 3.5),
            RelationSpec("D1", "C1", "perception_share"),
            RelationSpec("D1", "C1", "comm"),
        ],
        comm=CommSpec("target_share", 22.0, 1.5),
        weather=WeatherSpec(wind_speed=2.5, time_of_day=11.0),
    )
