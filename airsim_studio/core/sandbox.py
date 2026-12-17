"""Built-in Offline Dry-Run Sandbox Engine with Pluggable Drone/Car Algorithms, 6 Obstacle Motions & Real CommBus."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Any

from airsim_studio.core.algorithms import (
    AgentContext,
    AgentState,
    ObstacleState,
    get_algorithm,
    step_obstacle_motion,
)
from airsim_studio.core.comm_bus import CommBus, has_line_of_sight
from airsim_studio.core.models import Scenario


@dataclass
class TeleopCommand:
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0
    throttle: float = 0.0
    steering: float = 0.0
    brake: float = 0.0


@dataclass
class VehicleRuntimeState:
    id: str
    kind: str
    role: str
    x: float
    y: float
    z: float
    yaw: float
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    speed: float = 0.0
    battery_pct: float = 100.0
    has_los: bool = True
    algorithm: str = ""
    mode: str = "auto"  # "auto" | "teleop" | "waypoint"
    wp_index: int = 0
    trail: list[tuple[float, float, float]] = field(default_factory=list)


@dataclass
class ObstacleRuntimeState:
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
    patrol_radius: float
    waypoints: list[tuple[float, float, float]] = field(default_factory=list)
    wp_index: int = 0


@dataclass
class SimEvent:
    time_s: float
    kind: str  # "capture" | "collision" | "near_miss" | "los_lost" | "comm_jam"
    message: str
    entity_ids: list[str] = field(default_factory=list)


@dataclass
class TelemetrySnapshot:
    time_s: float
    fps: float
    latency_ms: float
    packet_loss_pct: float
    min_distance_m: float
    captured: bool
    vehicles: dict[str, dict[str, Any]]
    obstacles: dict[str, dict[str, Any]]
    events: list[dict[str, Any]]
    comm_stats: dict[str, Any] = field(default_factory=dict)


class OfflineSandbox:
    """Kinematic pursuit/evasion sandbox integrating pluggable algorithms, dynamic obstacles & RF CommBus."""

    def __init__(self, scenario: Scenario, seed: int = 42, speed_mult: float = 1.0, wind_override: float | None = None) -> None:
        self.scenario = scenario
        self.rng = random.Random(seed)
        self.speed_mult = speed_mult
        self.wind_speed = scenario.weather.wind_speed if wind_override is None else wind_override
        self.wind_rad = math.radians(scenario.weather.wind_dir_deg)
        self.time_s: float = 0.0
        self.captured: bool = False
        self.capture_time_s: float | None = None
        self.min_distance_m: float = 999.0
        self.events: list[SimEvent] = []
        self.frames: list[dict[str, Any]] = []

        self.comm_bus = CommBus(
            mode=scenario.comm.mode,
            latency_ms=scenario.comm.latency_ms,
            packet_loss_pct=scenario.comm.packet_loss_pct,
            seed=seed,
        )
        self._last_known_target: dict[str, tuple[float, float, float, float, float, float]] = {}

        self.vehicles: dict[str, VehicleRuntimeState] = {}
        self.teleop_cmds: dict[str, TeleopCommand] = {}
        self.waypoints: dict[str, list[tuple[float, float, float]]] = {}
        self._spec_by_id = {v.id: v for v in scenario.vehicles}

        for v in scenario.vehicles:
            self.vehicles[v.id] = VehicleRuntimeState(
                id=v.id,
                kind=v.kind,
                role=v.role,
                x=v.pose.x,
                y=v.pose.y,
                z=0.0 if v.kind == "car" else v.pose.z,
                yaw=math.radians(v.pose.yaw),
                algorithm=v.algorithm,
                trail=[(v.pose.x, v.pose.y, 0.0 if v.kind == "car" else v.pose.z)],
            )
            self.teleop_cmds[v.id] = TeleopCommand()
            self.waypoints[v.id] = list(v.waypoints)

        self.obstacles: dict[str, ObstacleRuntimeState] = {}
        for o in scenario.obstacles:
            self.obstacles[o.id] = ObstacleRuntimeState(
                id=o.id,
                category=o.category,
                x=o.pose.x,
                y=o.pose.y,
                z=o.pose.z,
                origin_x=o.pose.x,
                origin_y=o.pose.y,
                origin_z=o.pose.z,
                size_x=o.size_x,
                size_y=o.size_y,
                size_z=o.size_z,
                motion_mode=o.motion_mode,
                motion_speed=o.motion_speed,
                patrol_radius=o.patrol_radius,
            )

    def set_mode(self, vehicle_id: str, mode: str) -> None:
        if vehicle_id in self.vehicles:
            self.vehicles[vehicle_id].mode = mode

    def set_teleop(self, vehicle_id: str, cmd: TeleopCommand) -> None:
        if vehicle_id in self.vehicles:
            self.vehicles[vehicle_id].mode = "teleop"
            self.teleop_cmds[vehicle_id] = cmd

    def set_waypoints(self, vehicle_id: str, pts: list[tuple[float, float, float]]) -> None:
        if vehicle_id in self.vehicles:
            self.waypoints[vehicle_id] = list(pts)
            self.vehicles[vehicle_id].wp_index = 0
            self.vehicles[vehicle_id].mode = "waypoint"

    def update_obstacle_control(
        self,
        obstacle_id: str,
        motion_mode: str | None = None,
        motion_speed: float | None = None,
        patrol_radius: float | None = None,
        pose: tuple[float, float, float] | None = None,
        waypoints: list[tuple[float, float, float]] | None = None,
    ) -> dict[str, Any]:
        """Live runtime obstacle motion control interface."""
        o = self.obstacles.get(obstacle_id)
        if o is None:
            return {"ok": False, "error": f"Obstacle {obstacle_id} not found"}
        if motion_mode is not None:
            o.motion_mode = motion_mode
        if motion_speed is not None:
            o.motion_speed = float(motion_speed)
        if patrol_radius is not None:
            o.patrol_radius = float(patrol_radius)
        if pose is not None:
            o.x, o.y, o.z = float(pose[0]), float(pose[1]), float(pose[2])
        if waypoints is not None:
            o.waypoints = [(float(p[0]), float(p[1]), float(p[2])) for p in waypoints]
            o.wp_index = 0
        return {"ok": True, "obstacle": {"id": o.id, "x": o.x, "y": o.y, "z": o.z, "motion_mode": o.motion_mode, "motion_speed": o.motion_speed}}

    def inject_comm_message(self, src_id: str, dst_id: str, topic: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Inject a custom inter-vehicle message through the simulated RF CommBus."""
        a_map = self._as_agent_states()
        o_list = self._as_obstacle_states()
        targets = [vid for vid in self.vehicles if vid != src_id] if dst_id == "*" else [dst_id]
        results = []
        for tid in targets:
            pkt = self.comm_bus.send(src_id, tid, topic, payload, self.time_s, a_map, o_list)
            results.append({"seq": pkt.seq, "dst": tid, "dropped": pkt.dropped, "reason": pkt.drop_reason, "rssi_dbm": pkt.rssi_dbm})
        return {"ok": True, "sent": results}

    def _as_agent_states(self) -> dict[str, AgentState]:
        return {
            vid: AgentState(
                id=v.id, kind=v.kind, role=v.role, x=v.x, y=v.y, z=v.z, yaw=v.yaw,
                vx=v.vx, vy=v.vy, vz=v.vz, battery_pct=v.battery_pct,
            )
            for vid, v in self.vehicles.items()
        }

    def _as_obstacle_states(self) -> list[ObstacleState]:
        return [
            ObstacleState(
                id=o.id, category=o.category, x=o.x, y=o.y, z=o.z,
                origin_x=o.origin_x, origin_y=o.origin_y, origin_z=o.origin_z,
                size_x=o.size_x, size_y=o.size_y, size_z=o.size_z,
                motion_mode=o.motion_mode, motion_speed=o.motion_speed,
                patrol_radius=o.patrol_radius, waypoints=o.waypoints, wp_index=o.wp_index,
            )
            for o in self.obstacles.values()
        ]

    def _step_obstacles(self, dt: float) -> None:
        a_map = self._as_agent_states()
        for o in self.obstacles.values():
            st = ObstacleState(
                id=o.id, category=o.category, x=o.x, y=o.y, z=o.z,
                origin_x=o.origin_x, origin_y=o.origin_y, origin_z=o.origin_z,
                size_x=o.size_x, size_y=o.size_y, size_z=o.size_z,
                motion_mode=o.motion_mode, motion_speed=o.motion_speed,
                patrol_radius=o.patrol_radius, waypoints=o.waypoints, wp_index=o.wp_index,
            )
            nx, ny, nz = step_obstacle_motion(st, a_map, dt, self.time_s)
            o.x, o.y, o.z, o.wp_index = nx, ny, nz, st.wp_index

    def _pursuit_target_for(self, chaser_id: str) -> str | None:
        for rel in self.scenario.relations:
            if rel.kind == "pursuit" and rel.source_id == chaser_id and rel.target_id in self.vehicles:
                return rel.target_id
        for v in self.vehicles.values():
            if v.role == "target":
                return v.id
        return None

    def step(self, dt: float = 0.05) -> TelemetrySnapshot:
        dt = max(0.01, min(0.2, dt)) * max(0.25, self.scenario.weather.clock_speed)
        self.time_s += dt
        self._step_obstacles(dt)

        a_map = self._as_agent_states()
        o_list = self._as_obstacle_states()

        # 1. Deliver queued RF packets
        self.comm_bus.deliver(self.time_s)

        # 2. Publish inter-vehicle state / target sightings over CommBus
        chasers = [v for v in self.vehicles.values() if v.role == "chaser"]
        for c in chasers:
            tgt_id = self._pursuit_target_for(c.id)
            if tgt_id and tgt_id in self.vehicles:
                t = self.vehicles[tgt_id]
                c.has_los = has_line_of_sight((c.x, c.y, c.z), (t.x, t.y, t.z), o_list)
                if c.has_los:
                    self._last_known_target[c.id] = (t.x, t.y, t.z, t.vx, t.vy, t.vz)
                    # Share target sighting with teammates via CommBus
                    if self.comm_bus.mode in ("target_share", "broadcast"):
                        for peer in chasers:
                            if peer.id != c.id:
                                self.comm_bus.send(
                                    c.id, peer.id, "target_sighting",
                                    {"target_id": tgt_id, "x": t.x, "y": t.y, "z": t.z, "vx": t.vx, "vy": t.vy, "vz": t.vz},
                                    self.time_s, a_map, o_list,
                                )

        # 3. Compute control & integrate kinematics for every vehicle (Drone or Car, Chaser or Target!)
        chaser_ids = [v.id for v in chasers]
        wind_x = math.cos(self.wind_rad) * self.wind_speed * 0.22
        wind_y = math.sin(self.wind_rad) * self.wind_speed * 0.22

        for v in self.vehicles.values():
            inbox = self.comm_bus.pop_inbox(v.id)
            # Update last known target from teammate comm relay if we lost direct LOS
            for msg in inbox:
                if msg.get("topic") == "target_sighting":
                    pl = msg["payload"]
                    self._last_known_target[v.id] = (pl["x"], pl["y"], pl["z"], pl["vx"], pl["vy"], pl["vz"])

            if v.mode == "teleop":
                cmd = self.teleop_cmds[v.id]
                if v.kind == "car":
                    v.yaw += cmd.steering * 2.0 * dt
                    spd = max(0.0, (cmd.throttle * 14.0) - (cmd.brake * 18.0))
                    v.vx, v.vy, v.vz = math.cos(v.yaw) * spd, math.sin(v.yaw) * spd, 0.0
                else:
                    v.vx, v.vy, v.vz = cmd.vx, cmd.vy, cmd.vz
                    v.yaw += math.radians(cmd.yaw_rate) * dt
            elif v.mode == "waypoint" and self.waypoints.get(v.id):
                wps = self.waypoints[v.id]
                tx, ty, tz = wps[v.wp_index % len(wps)]
                dx, dy, dz = tx - v.x, ty - v.y, (0.0 if v.kind == "car" else tz - v.z)
                dist = math.hypot(dx, dy)
                if dist < 1.5:
                    v.wp_index = (v.wp_index + 1) % len(wps)
                spd = 10.0 * self.speed_mult
                v.vx = (dx / (dist + 1e-6)) * spd
                v.vy = (dy / (dist + 1e-6)) * spd
                v.vz = 0.0 if v.kind == "car" else max(-4.0, min(4.0, dz))
                v.yaw = math.atan2(v.vy, v.vx)
            else:
                tgt_state: AgentState | None = None
                if v.role == "chaser":
                    tid = self._pursuit_target_for(v.id)
                    if tid and tid in a_map:
                        real_t = a_map[tid]
                        if v.has_los or v.id not in self._last_known_target:
                            tgt_state = real_t
                        else:
                            lx, ly, lz, lvx, lvy, lvz = self._last_known_target[v.id]
                            tgt_state = AgentState(id=tid, kind=real_t.kind, role=real_t.role, x=lx, y=ly, z=lz, yaw=real_t.yaw, vx=lvx, vy=lvy, vz=lvz)

                spec = self._spec_by_id.get(v.id)
                ctrl = get_algorithm(v.algorithm, kind=v.kind, role=v.role)
                ctx = AgentContext(
                    self_state=a_map[v.id],
                    target_state=tgt_state,
                    all_vehicles=a_map,
                    obstacles=o_list,
                    inbox=inbox,
                    time_s=self.time_s,
                    dt=dt,
                    params=dict(spec.algorithm_params) if spec else {},
                    has_direct_los=v.has_los,
                    chaser_index=chaser_ids.index(v.id) if v.id in chaser_ids else 0,
                    chaser_count=max(1, len(chaser_ids)),
                )
                out = ctrl.compute(ctx)
                v.vx = out.vx * self.speed_mult
                v.vy = out.vy * self.speed_mult
                v.vz = 0.0 if v.kind == "car" else out.vz * self.speed_mult
                if v.kind == "car":
                    v.yaw += out.yaw_rate * dt
                elif math.hypot(v.vx, v.vy) > 0.3:
                    v.yaw = math.atan2(v.vy, v.vx)

            # Wind affects drones significantly, heavy ground cars minimally
            w_scale = 1.0 if v.kind == "drone" else 0.08
            v.x += (v.vx + wind_x * w_scale) * dt
            v.y += (v.vy + wind_y * w_scale) * dt
            v.z = 0.0 if v.kind == "car" else min(-0.5, v.z + v.vz * dt)
            v.speed = math.sqrt(v.vx ** 2 + v.vy ** 2 + v.vz ** 2)
            v.battery_pct = max(0.0, v.battery_pct - (0.06 if v.kind == "drone" else 0.025) * dt)
            if len(v.trail) < 300:
                v.trail.append((round(v.x, 2), round(v.y, 2), round(v.z, 2)))

        # 4. Evaluate capture distance (supports drone-vs-drone, drone-vs-car, car-vs-car!)
        for c in chasers:
            tid = self._pursuit_target_for(c.id)
            if tid and tid in self.vehicles:
                t = self.vehicles[tid]
                # For drone chasing ground car, use horizontal 2D distance when drone is hovering low above car
                if c.kind == "drone" and t.kind == "car":
                    d = math.hypot(c.x - t.x, c.y - t.y)
                else:
                    d = math.sqrt((c.x - t.x) ** 2 + (c.y - t.y) ** 2 + (c.z - t.z) ** 2)
                if d < self.min_distance_m:
                    self.min_distance_m = d
                if not self.captured and d <= 3.5:
                    self.captured = True
                    self.capture_time_s = self.time_s
                    self.events.append(
                        SimEvent(
                            time_s=round(self.time_s, 2),
                            kind="capture",
                            message=f"{c.id} ({c.kind}) 成功捕获 {t.id} ({t.kind})，距离 {d:.2f}m",
                            entity_ids=[c.id, t.id],
                        )
                    )

        c_stats = self.comm_bus.get_stats()
        snap = TelemetrySnapshot(
            time_s=round(self.time_s, 2),
            fps=round(58.0 + self.rng.uniform(-2.0, 2.0), 1),
            latency_ms=round(self.comm_bus.latency_ms + self.rng.uniform(-3.0, 5.0), 1),
            packet_loss_pct=round(100.0 - c_stats["delivery_rate_pct"], 1),
            min_distance_m=round(self.min_distance_m, 2),
            captured=self.captured,
            vehicles={
                vid: {
                    "id": v.id, "kind": v.kind, "role": v.role,
                    "x": round(v.x, 2), "y": round(v.y, 2), "z": round(v.z, 2),
                    "yaw": round(v.yaw, 3), "speed": round(v.speed, 2),
                    "battery_pct": round(v.battery_pct, 1), "has_los": v.has_los,
                    "mode": v.mode, "algorithm": v.algorithm,
                }
                for vid, v in self.vehicles.items()
            },
            obstacles={
                oid: {
                    "id": o.id, "category": o.category,
                    "x": round(o.x, 2), "y": round(o.y, 2), "z": round(o.z, 2),
                    "motion_mode": o.motion_mode, "motion_speed": o.motion_speed,
                }
                for oid, o in self.obstacles.items()
            },
            events=[{"time_s": e.time_s, "kind": e.kind, "message": e.message, "entity_ids": e.entity_ids} for e in self.events[-15:]],
            comm_stats=c_stats,
        )
        self.frames.append({"t": snap.time_s, "vehicles": snap.vehicles, "obstacles": snap.obstacles})
        return snap

    def to_replay_payload(self) -> dict[str, Any]:
        return {
            "scenario_name": self.scenario.name,
            "engine": self.scenario.engine_cfg.engine,
            "duration_s": round(self.time_s, 2),
            "captured": self.captured,
            "min_distance_m": round(self.min_distance_m, 2),
            "comm_stats": self.comm_bus.get_stats(),
            "events": [{"time_s": e.time_s, "kind": e.kind, "message": e.message, "entity_ids": e.entity_ids} for e in self.events],
            "frames": self.frames,
        }
