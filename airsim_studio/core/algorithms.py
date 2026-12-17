"""Pluggable Vehicle Pursuit/Evasion & Obstacle Motion Algorithm Interfaces for AirSim Studio."""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any


@dataclass
class AgentState:
    id: str
    kind: str  # "drone" | "car"
    role: str  # "chaser" | "target" | "relay"
    x: float
    y: float
    z: float
    yaw: float
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    battery_pct: float = 100.0


@dataclass
class ObstacleState:
    id: str
    category: str
    x: float
    y: float
    z: float
    origin_x: float
    origin_y: float
    origin_z: float
    size_x: float
    size_y: float
    size_z: float
    motion_mode: str
    motion_speed: float
    patrol_radius: float = 12.0
    waypoints: list[tuple[float, float, float]] = field(default_factory=list)
    wp_index: int = 0


@dataclass
class AgentContext:
    self_state: AgentState
    target_state: AgentState | None
    all_vehicles: dict[str, AgentState]
    obstacles: list[ObstacleState]
    inbox: list[dict[str, Any]]
    time_s: float
    dt: float
    params: dict[str, Any] = field(default_factory=dict)
    has_direct_los: bool = True
    chaser_index: int = 0
    chaser_count: int = 1


@dataclass
class ControlOutput:
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0
    throttle: float = 0.0
    steering: float = 0.0
    brake: float = 0.0
    mode_note: str = ""


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def _obstacle_repulsion(x: float, y: float, z: float, obstacles: list[ObstacleState], margin: float = 5.0) -> tuple[float, float]:
    rx, ry = 0.0, 0.0
    for o in obstacles:
        dx = x - o.x
        dy = y - o.y
        rad = max(o.size_x, o.size_y) * 0.5 + margin
        dist = math.hypot(dx, dy)
        if 0.01 < dist < rad:
            strength = ((rad - dist) / rad) ** 2 * 14.0
            rx += (dx / dist) * strength
            ry += (dy / dist) * strength
    return rx, ry


class BaseAlgorithmController(ABC):
    id: str = ""
    label: str = ""
    compatible_kinds: tuple[str, ...] = ("drone", "car")
    compatible_roles: tuple[str, ...] = ("chaser", "target", "relay")
    default_params: dict[str, Any] = {}
    description: str = ""

    @abstractmethod
    def compute(self, ctx: AgentContext) -> ControlOutput:
        raise NotImplementedError


# ---------------------------------------------------------------------------
# 1. DRONE CHASER ALGORITHMS
# ---------------------------------------------------------------------------

class PurePursuitDrone(BaseAlgorithmController):
    id = "pure_pursuit_drone"
    label = "无人机纯追踪 (Pure Pursuit)"
    compatible_kinds = ("drone",)
    compatible_roles = ("chaser",)
    default_params = {"max_speed": 12.0, "kp_xy": 1.6, "altitude_offset_m": -3.5, "capture_radius": 3.0}
    description = "3D 视线追踪，支持追逐无人机或地面车辆（对车辆自动保持俯视高度偏移）。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me, tgt = ctx.self_state, ctx.target_state
        if tgt is None:
            return ControlOutput(mode_note="no_target")
        p = {**self.default_params, **ctx.params}
        max_spd = float(p["max_speed"])
        kp = float(p["kp_xy"])
        desired_z = tgt.z + float(p["altitude_offset_m"]) if tgt.kind == "car" else tgt.z
        dx, dy, dz = tgt.x - me.x, tgt.y - me.y, desired_z - me.z
        dist = math.hypot(dx, dy) + 1e-6
        spd = min(max_spd, dist * kp)
        return ControlOutput(
            vx=(dx / dist) * spd,
            vy=(dy / dist) * spd,
            vz=_clamp(dz * 1.2, -5.0, 5.0),
            mode_note="pure_pursuit",
        )


class ProportionalNavDrone(BaseAlgorithmController):
    id = "pn_intercept_drone"
    label = "无人机比例导引拦截 (PN Intercept)"
    compatible_kinds = ("drone",)
    compatible_roles = ("chaser",)
    default_params = {"max_speed": 15.0, "lead_gain": 1.35, "nav_constant": 3.0, "altitude_offset_m": -3.0}
    description = "根据高速汽车或无人机目标的速度矢量计算提前拦截点，大幅缩短捕获时间。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me, tgt = ctx.self_state, ctx.target_state
        if tgt is None:
            return ControlOutput(mode_note="no_target")
        p = {**self.default_params, **ctx.params}
        max_spd = float(p["max_speed"])
        lead_gain = float(p["lead_gain"])
        dist = math.hypot(tgt.x - me.x, tgt.y - me.y)
        t_go = _clamp(dist / max(max_spd, 1.0), 0.0, 3.0) * lead_gain
        pred_x = tgt.x + tgt.vx * t_go
        pred_y = tgt.y + tgt.vy * t_go
        desired_z = (tgt.z + float(p["altitude_offset_m"])) if tgt.kind == "car" else (tgt.z + tgt.vz * t_go * 0.5)
        dx, dy, dz = pred_x - me.x, pred_y - me.y, desired_z - me.z
        d = math.hypot(dx, dy) + 1e-6
        return ControlOutput(
            vx=(dx / d) * max_spd,
            vy=(dy / d) * max_spd,
            vz=_clamp(dz * 1.4, -6.0, 6.0),
            mode_note="pn_intercept",
        )


class APFAvoidPursuitDrone(BaseAlgorithmController):
    id = "apf_avoid_pursuit_drone"
    label = "无人机人工势场避障追逐 (APF)"
    compatible_kinds = ("drone",)
    compatible_roles = ("chaser",)
    default_params = {"max_speed": 13.0, "safety_margin_m": 6.0, "repulsion_gain": 1.2}
    description = "结合目标引力与静态/动态障碍物斥力，在城市楼宇与动态障碍环境中安全追逐。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me, tgt = ctx.self_state, ctx.target_state
        if tgt is None:
            return ControlOutput()
        p = {**self.default_params, **ctx.params}
        max_spd = float(p["max_speed"])
        dx, dy = tgt.x - me.x, tgt.y - me.y
        d = math.hypot(dx, dy) + 1e-6
        ax, ay = (dx / d) * max_spd, (dy / d) * max_spd
        rx, ry = _obstacle_repulsion(me.x, me.y, me.z, ctx.obstacles, float(p["safety_margin_m"]))
        gain = float(p["repulsion_gain"])
        vx, vy = ax + rx * gain, ay + ry * gain
        mag = math.hypot(vx, vy)
        if mag > max_spd:
            vx, vy = vx / mag * max_spd, vy / mag * max_spd
        desired_z = -4.5 if tgt.kind == "car" else tgt.z
        return ControlOutput(vx=vx, vy=vy, vz=_clamp((desired_z - me.z) * 1.1, -5.0, 5.0), mode_note="apf_avoid")


class CooperativeEncircleDrone(BaseAlgorithmController):
    id = "cooperative_encircle_drone"
    label = "多机协同包抄合围 (Cooperative Encircle)"
    compatible_kinds = ("drone",)
    compatible_roles = ("chaser",)
    default_params = {"max_speed": 13.5, "encircle_radius_m": 7.0, "tighten_dist_m": 16.0}
    description = "利用多机通信链路分配不同包围方位角，防止追逐者相撞并封堵目标逃逸方向。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me, tgt = ctx.self_state, ctx.target_state
        if tgt is None:
            return ControlOutput()
        p = {**self.default_params, **ctx.params}
        max_spd = float(p["max_speed"])
        n = max(1, ctx.chaser_count)
        slot_angle = (2.0 * math.pi * ctx.chaser_index) / n + ctx.time_s * 0.15
        dist_now = math.hypot(tgt.x - me.x, tgt.y - me.y)
        r = float(p["encircle_radius_m"]) if dist_now > float(p["tighten_dist_m"]) else 1.5
        goal_x = tgt.x + math.cos(slot_angle) * r
        goal_y = tgt.y + math.sin(slot_angle) * r
        rx, ry = _obstacle_repulsion(me.x, me.y, me.z, ctx.obstacles, 4.5)
        dx, dy = goal_x - me.x + rx * 0.4, goal_y - me.y + ry * 0.4
        d = math.hypot(dx, dy) + 1e-6
        spd = min(max_spd, max(4.0, d * 1.4))
        desired_z = -4.0 - (ctx.chaser_index % 3) * 1.5 if tgt.kind == "car" else tgt.z
        return ControlOutput(vx=(dx / d) * spd, vy=(dy / d) * spd, vz=_clamp((desired_z - me.z) * 1.1, -4.0, 4.0), mode_note="encircle")


# ---------------------------------------------------------------------------
# 2. GROUND CAR CHASER ALGORITHMS
# ---------------------------------------------------------------------------

class SteeringChaseCar(BaseAlgorithmController):
    id = "steering_chase_car"
    label = "车辆阿克曼转向追逐 (Ackermann Chase)"
    compatible_kinds = ("car",)
    compatible_roles = ("chaser",)
    default_params = {"max_speed": 14.0, "max_steer_rad": 0.62, "safety_margin_m": 4.5}
    description = "遵循地面车辆阿克曼转向几何约束，带急弯自动减速与障碍物绕行。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me, tgt = ctx.self_state, ctx.target_state
        if tgt is None:
            return ControlOutput(brake=1.0)
        p = {**self.default_params, **ctx.params}
        max_spd = float(p["max_speed"])
        rx, ry = _obstacle_repulsion(me.x, me.y, 0.0, ctx.obstacles, float(p["safety_margin_m"]))
        dx, dy = (tgt.x - me.x) + rx * 0.8, (tgt.y - me.y) + ry * 0.8
        desired_yaw = math.atan2(dy, dx)
        err = _norm_angle(desired_yaw - me.yaw)
        steer = _clamp(err / float(p["max_steer_rad"]), -1.0, 1.0)
        throttle = _clamp(1.0 - abs(steer) * 0.45, 0.25, 1.0)
        spd = max_spd * throttle
        return ControlOutput(
            vx=math.cos(me.yaw) * spd,
            vy=math.sin(me.yaw) * spd,
            vz=0.0,
            yaw_rate=steer * 1.8,
            throttle=throttle,
            steering=steer,
            mode_note="ackermann_chase",
        )


class InterceptBlockCar(BaseAlgorithmController):
    id = "intercept_block_car"
    label = "车辆前向预判封堵 (Roadblock Intercept)"
    compatible_kinds = ("car",)
    compatible_roles = ("chaser",)
    default_params = {"max_speed": 15.5, "lead_time_s": 1.6, "safety_margin_m": 4.5}
    description = "预测目标汽车或低空无人机的未来地面投影位置，提前切入封堵路线。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me, tgt = ctx.self_state, ctx.target_state
        if tgt is None:
            return ControlOutput(brake=1.0)
        p = {**self.default_params, **ctx.params}
        t_lead = float(p["lead_time_s"])
        gx, gy = tgt.x + tgt.vx * t_lead, tgt.y + tgt.vy * t_lead
        rx, ry = _obstacle_repulsion(me.x, me.y, 0.0, ctx.obstacles, float(p["safety_margin_m"]))
        desired_yaw = math.atan2((gy - me.y) + ry * 0.7, (gx - me.x) + rx * 0.7)
        err = _norm_angle(desired_yaw - me.yaw)
        steer = _clamp(err / 0.6, -1.0, 1.0)
        throttle = _clamp(1.0 - abs(steer) * 0.35, 0.35, 1.0)
        spd = float(p["max_speed"]) * throttle
        return ControlOutput(
            vx=math.cos(me.yaw) * spd,
            vy=math.sin(me.yaw) * spd,
            vz=0.0,
            yaw_rate=steer * 2.0,
            throttle=throttle,
            steering=steer,
            mode_note="roadblock_intercept",
        )


# ---------------------------------------------------------------------------
# 3. TARGET EVASION ALGORITHMS (BOTH DRONE TARGETS AND CAR TARGETS!)
# ---------------------------------------------------------------------------

class Evade3DJinkDrone(BaseAlgorithmController):
    id = "evade_3d_jink_drone"
    label = "无人机目标 3D 机动逃逸 (3D Jink Evade)"
    compatible_kinds = ("drone",)
    compatible_roles = ("target",)
    default_params = {"max_speed": 10.5, "jink_freq": 0.9, "boundary_m": 46.0}
    description = "被追逐无人机感知最近追逐者方向，结合横向蛇形机动、高度变轨与障碍物避让。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me = ctx.self_state
        p = {**self.default_params, **ctx.params}
        max_spd = float(p["max_speed"])
        chasers = [v for v in ctx.all_vehicles.values() if v.role == "chaser"]
        fx, fy = 0.0, 0.0
        for c in chasers:
            dx, dy = me.x - c.x, me.y - c.y
            d = math.hypot(dx, dy) + 0.5
            w = 1.0 / (d * d)
            fx += (dx / d) * w
            fy += (dy / d) * w
        if math.hypot(fx, fy) < 1e-6:
            fx, fy = math.cos(ctx.time_s * 0.5), math.sin(ctx.time_s * 0.5)
        # Lateral jink perpendicular to flee vector
        n = math.hypot(fx, fy) + 1e-6
        fx, fy = fx / n, fy / n
        jink = math.sin(ctx.time_s * float(p["jink_freq"]) * 2.0) * 0.55
        vx = (fx - fy * jink) * max_spd
        vy = (fy + fx * jink) * max_spd
        rx, ry = _obstacle_repulsion(me.x, me.y, me.z, ctx.obstacles, 5.0)
        vx += rx * 0.7
        vy += ry * 0.7
        # Soft arena boundary return
        b = float(p["boundary_m"])
        if abs(me.x) > b:
            vx -= math.copysign(max_spd * 0.8, me.x)
        if abs(me.y) > b:
            vy -= math.copysign(max_spd * 0.8, me.y)
        mag = math.hypot(vx, vy) + 1e-6
        if mag > max_spd:
            vx, vy = vx / mag * max_spd, vy / mag * max_spd
        desired_z = -7.0 + math.sin(ctx.time_s * 0.8) * 3.0
        return ControlOutput(vx=vx, vy=vy, vz=_clamp((desired_z - me.z) * 1.2, -4.0, 4.0), mode_note="evade_3d_jink")


class EvadeAckermannCar(BaseAlgorithmController):
    id = "evade_ackermann_car"
    label = "汽车目标地面机动逃逸 (Ackermann Evade)"
    compatible_kinds = ("car",)
    compatible_roles = ("target",)
    default_params = {"max_speed": 11.5, "weave_amp": 0.45, "boundary_m": 46.0}
    description = "被追逐汽车遵循阿克曼转向约束，综合躲避空中无人机与地面警车追捕并绕开建筑障碍。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me = ctx.self_state
        p = {**self.default_params, **ctx.params}
        max_spd = float(p["max_speed"])
        chasers = [v for v in ctx.all_vehicles.values() if v.role == "chaser"]
        fx, fy = 0.0, 0.0
        for c in chasers:
            dx, dy = me.x - c.x, me.y - c.y
            d = math.hypot(dx, dy) + 1.0
            fx += (dx / d) / d
            fy += (dy / d) / d
        rx, ry = _obstacle_repulsion(me.x, me.y, 0.0, ctx.obstacles, 5.5)
        fx += rx * 0.08
        fy += ry * 0.08
        b = float(p["boundary_m"])
        if abs(me.x) > b:
            fx -= math.copysign(0.4, me.x)
        if abs(me.y) > b:
            fy -= math.copysign(0.4, me.y)
        base_yaw = math.atan2(fy, fx) if math.hypot(fx, fy) > 1e-6 else me.yaw
        desired_yaw = base_yaw + math.sin(ctx.time_s * 1.1) * float(p["weave_amp"])
        err = _norm_angle(desired_yaw - me.yaw)
        steer = _clamp(err / 0.6, -1.0, 1.0)
        throttle = _clamp(1.0 - abs(steer) * 0.35, 0.35, 1.0)
        spd = max_spd * throttle
        return ControlOutput(
            vx=math.cos(me.yaw) * spd,
            vy=math.sin(me.yaw) * spd,
            vz=0.0,
            yaw_rate=steer * 1.9,
            throttle=throttle,
            steering=steer,
            mode_note="car_evade",
        )


class CoverSeekingCar(BaseAlgorithmController):
    id = "cover_seeking_car"
    label = "汽车目标寻掩体脱锁 (Cover Seeking Car)"
    compatible_kinds = ("car",)
    compatible_roles = ("target",)
    default_params = {"max_speed": 11.0, "standoff_m": 4.5}
    description = "被追逐汽车主动寻找最近建筑物的背光盲区位置，试图切断空中无人机的视觉与通信视线。"

    def compute(self, ctx: AgentContext) -> ControlOutput:
        me = ctx.self_state
        p = {**self.default_params, **ctx.params}
        chasers = [v for v in ctx.all_vehicles.values() if v.role == "chaser"]
        if not chasers or not ctx.obstacles:
            return EvadeAckermannCar().compute(ctx)
        nearest_c = min(chasers, key=lambda c: math.hypot(c.x - me.x, c.y - me.y))
        nearest_o = min(ctx.obstacles, key=lambda o: math.hypot(o.x - me.x, o.y - me.y))
        # Hide on the opposite side of the obstacle relative to nearest chaser
        dx, dy = nearest_o.x - nearest_c.x, nearest_o.y - nearest_c.y
        d = math.hypot(dx, dy) + 1e-6
        standoff = max(nearest_o.size_x, nearest_o.size_y) * 0.5 + float(p["standoff_m"])
        cover_x = nearest_o.x + (dx / d) * standoff
        cover_y = nearest_o.y + (dy / d) * standoff
        desired_yaw = math.atan2(cover_y - me.y, cover_x - me.x)
        err = _norm_angle(desired_yaw - me.yaw)
        steer = _clamp(err / 0.6, -1.0, 1.0)
        dist_cover = math.hypot(cover_x - me.x, cover_y - me.y)
        throttle = _clamp(dist_cover / 6.0, 0.15, 1.0)
        spd = float(p["max_speed"]) * throttle
        return ControlOutput(
            vx=math.cos(me.yaw) * spd,
            vy=math.sin(me.yaw) * spd,
            vz=0.0,
            yaw_rate=steer * 1.9,
            throttle=throttle,
            steering=steer,
            mode_note="cover_seeking",
        )


# ---------------------------------------------------------------------------
# 4. OBSTACLE MOTION CONTROLLERS (6 REAL-WORLD MODES)
# ---------------------------------------------------------------------------

def step_obstacle_motion(obs: ObstacleState, vehicles: dict[str, AgentState], dt: float, time_s: float) -> tuple[float, float, float]:
    """Execute one step of obstacle motion control across all 6 modes."""
    mode = obs.motion_mode
    spd = max(0.0, float(obs.motion_speed))
    r = max(2.0, float(obs.patrol_radius))

    if mode == "static" or spd <= 0.0:
        return obs.x, obs.y, obs.z

    if mode == "rect_patrol":
        corners = [
            (obs.origin_x - r, obs.origin_y - r),
            (obs.origin_x + r, obs.origin_y - r),
            (obs.origin_x + r, obs.origin_y + r),
            (obs.origin_x - r, obs.origin_y + r),
        ]
        tx, ty = corners[obs.wp_index % 4]
        dx, dy = tx - obs.x, ty - obs.y
        d = math.hypot(dx, dy)
        if d < 0.8:
            obs.wp_index = (obs.wp_index + 1) % 4
            return obs.x, obs.y, obs.z
        step = min(d, spd * dt)
        return obs.x + (dx / d) * step, obs.y + (dy / d) * step, obs.z

    if mode == "waypoint_patrol":
        wps = obs.waypoints or [
            (obs.origin_x - r, obs.origin_y, obs.origin_z),
            (obs.origin_x + r, obs.origin_y + r * 0.5, obs.origin_z),
        ]
        tx, ty, tz = wps[obs.wp_index % len(wps)]
        dx, dy, dz = tx - obs.x, ty - obs.y, tz - obs.z
        d = math.sqrt(dx * dx + dy * dy + dz * dz)
        if d < 0.8:
            obs.wp_index = (obs.wp_index + 1) % len(wps)
            return obs.x, obs.y, obs.z
        step = min(d, spd * dt)
        return obs.x + (dx / d) * step, obs.y + (dy / d) * step, obs.z + (dz / d) * step

    if mode == "helix_climb":
        ang = time_s * (spd / max(r, 3.0))
        nx = obs.origin_x + math.cos(ang) * r
        ny = obs.origin_y + math.sin(ang) * r
        nz = obs.origin_z - abs(math.sin(ang * 0.5)) * min(18.0, r)
        return nx, ny, nz

    if mode == "figure_eight":
        ang = time_s * (spd / max(r, 3.5))
        nx = obs.origin_x + math.sin(ang) * r
        ny = obs.origin_y + math.sin(ang) * math.cos(ang) * r
        nz = obs.origin_z - abs(math.cos(ang)) * 4.0
        return nx, ny, nz

    if mode == "random_walk":
        ang = math.sin(time_s * 1.3 + obs.origin_x) * math.pi
        return _clamp(obs.x + math.cos(ang) * spd * dt, -48.0, 48.0), _clamp(obs.y + math.sin(ang) * spd * dt, -48.0, 48.0), obs.z

    if mode == "spline_curve":
        ang = time_s * (spd / max(r, 4.0))
        nx = obs.origin_x + math.sin(ang) * r
        ny = obs.origin_y + math.sin(ang * 2.0) * (r * 0.55)
        return nx, ny, obs.z

    if mode == "flee_drone":
        drones = [v for v in vehicles.values() if v.kind == "drone"]
        if not drones:
            return obs.x, obs.y, obs.z
        nearest = min(drones, key=lambda v: math.hypot(v.x - obs.x, v.y - obs.y))
        dx, dy = obs.x - nearest.x, obs.y - nearest.y
        d = math.hypot(dx, dy)
        if 0.01 < d < r * 2.0:
            return _clamp(obs.x + (dx / d) * spd * dt, -48.0, 48.0), _clamp(obs.y + (dy / d) * spd * dt, -48.0, 48.0), obs.z
        return obs.x, obs.y, obs.z

    if mode == "follow_chaser":
        chasers = [v for v in vehicles.values() if v.role == "chaser"]
        if not chasers:
            return obs.x, obs.y, obs.z
        nearest = min(chasers, key=lambda v: math.hypot(v.x - obs.x, v.y - obs.y))
        dx, dy = nearest.x - obs.x, nearest.y - obs.y
        d = math.hypot(dx, dy)
        if d > 5.0:
            step = min(d - 4.5, spd * dt)
            return obs.x + (dx / d) * step, obs.y + (dy / d) * step, obs.z
        return obs.x, obs.y, obs.z

    return obs.x, obs.y, obs.z


BUILTIN_ALGORITHMS: dict[str, BaseAlgorithmController] = {
    ctrl.id: ctrl
    for ctrl in [
        PurePursuitDrone(),
        ProportionalNavDrone(),
        APFAvoidPursuitDrone(),
        CooperativeEncircleDrone(),
        SteeringChaseCar(),
        InterceptBlockCar(),
        Evade3DJinkDrone(),
        EvadeAckermannCar(),
        CoverSeekingCar(),
    ]
}


def get_algorithm(algo_id: str, kind: str = "drone", role: str = "chaser") -> BaseAlgorithmController:
    if algo_id in BUILTIN_ALGORITHMS:
        return BUILTIN_ALGORITHMS[algo_id]
    if role == "target":
        return EvadeAckermannCar() if kind == "car" else Evade3DJinkDrone()
    return SteeringChaseCar() if kind == "car" else PurePursuitDrone()


def list_algorithm_metadata() -> list[dict[str, Any]]:
    return [
        {
            "id": a.id,
            "label": a.label,
            "compatible_kinds": list(a.compatible_kinds),
            "compatible_roles": list(a.compatible_roles),
            "default_params": dict(a.default_params),
            "description": a.description,
        }
        for a in BUILTIN_ALGORITHMS.values()
    ]
