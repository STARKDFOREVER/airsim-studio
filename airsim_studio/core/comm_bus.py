"""Multi-Vehicle RF Communication Bus Simulator (Delay Queue, Packet Loss, 3D LOS Occlusion, Jamming & Routing)."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Any

from airsim_studio.core.algorithms import AgentState, ObstacleState


def segment_intersects_aabb(
    p1: tuple[float, float, float],
    p2: tuple[float, float, float],
    box_min: tuple[float, float, float],
    box_max: tuple[float, float, float],
) -> bool:
    """3D slab test for line-of-sight occlusion against an axis-aligned building/obstacle."""
    tmin, tmax = 0.0, 1.0
    for i in range(3):
        d = p2[i] - p1[i]
        if abs(d) < 1e-8:
            if p1[i] < box_min[i] or p1[i] > box_max[i]:
                return False
        else:
            inv_d = 1.0 / d
            t1 = (box_min[i] - p1[i]) * inv_d
            t2 = (box_max[i] - p1[i]) * inv_d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return False
    return True


def has_line_of_sight(
    p1: tuple[float, float, float],
    p2: tuple[float, float, float],
    obstacles: list[ObstacleState],
) -> bool:
    """Return True if no obstacle blocks the 3D segment between p1 and p2 (NED coordinates, z<=0 is up)."""
    for o in obstacles:
        hx, hy = o.size_x * 0.5, o.size_y * 0.5
        # In NED, ground is z=0 and building rises to -size_z
        z_top = o.z - o.size_z
        z_bot = o.z + 0.5
        if segment_intersects_aabb(p1, p2, (o.x - hx, o.y - hy, z_top), (o.x + hx, o.y + hy, z_bot)):
            return False
    return True


@dataclass
class CommPacket:
    seq: int
    src_id: str
    dst_id: str
    topic: str  # "state" | "target_sighting" | "leader_cmd" | "custom"
    payload: dict[str, Any]
    sent_at: float
    deliver_at: float
    rssi_dbm: float
    dropped: bool = False
    drop_reason: str = ""


class CommBus:
    """Realistic multi-agent communication channel with delay queue, packet loss, RF range & obstacle occlusion."""

    def __init__(
        self,
        mode: str = "broadcast",
        latency_ms: float = 25.0,
        jitter_ms: float = 8.0,
        packet_loss_pct: float = 1.5,
        max_range_m: float = 120.0,
        los_occlusion: bool = True,
        jamming: bool = False,
        seed: int = 42,
    ) -> None:
        self.mode = mode
        self.latency_ms = latency_ms
        self.jitter_ms = jitter_ms
        self.packet_loss_pct = packet_loss_pct
        self.max_range_m = max_range_m
        self.los_occlusion = los_occlusion
        self.jamming = jamming
        self.rng = random.Random(seed)

        self._seq = 0
        self._queue: list[CommPacket] = []
        self._inboxes: dict[str, list[dict[str, Any]]] = {}
        self._recent_log: list[dict[str, Any]] = []

        self.total_sent = 0
        self.total_delivered = 0
        self.dropped_loss = 0
        self.dropped_range = 0
        self.dropped_occluded = 0
        self.dropped_jammed = 0

    def configure(self, **kwargs: Any) -> dict[str, Any]:
        for k in ("mode", "latency_ms", "jitter_ms", "packet_loss_pct", "max_range_m", "los_occlusion", "jamming"):
            if k in kwargs and kwargs[k] is not None:
                setattr(self, k, kwargs[k])
        return self.get_stats()

    def send(
        self,
        src_id: str,
        dst_id: str,
        topic: str,
        payload: dict[str, Any],
        now: float,
        vehicles: dict[str, AgentState],
        obstacles: list[ObstacleState],
    ) -> CommPacket:
        self._seq += 1
        self.total_sent += 1

        src = vehicles.get(src_id)
        dst = vehicles.get(dst_id)
        dist = 0.0
        occluded = False
        if src and dst:
            dist = math.sqrt((src.x - dst.x) ** 2 + (src.y - dst.y) ** 2 + (src.z - dst.z) ** 2)
            if self.los_occlusion:
                occluded = not has_line_of_sight((src.x, src.y, src.z), (dst.x, dst.y, dst.z), obstacles)

        # Free-space path loss + obstacle shadowing
        rssi = -40.0 - 20.0 * math.log10(max(dist, 1.0)) - (18.0 if occluded else 0.0)
        dropped = False
        reason = ""

        if self.jamming:
            dropped, reason = True, "jammed"
            self.dropped_jammed += 1
        elif dist > self.max_range_m:
            dropped, reason = True, "out_of_range"
            self.dropped_range += 1
        else:
            effective_loss = self.packet_loss_pct + (22.0 if occluded else 0.0)
            if self.rng.random() * 100.0 < effective_loss:
                dropped = True
                reason = "occluded_loss" if occluded else "random_loss"
                if occluded:
                    self.dropped_occluded += 1
                else:
                    self.dropped_loss += 1

        delay_s = max(0.0, (self.latency_ms + self.rng.uniform(-self.jitter_ms, self.jitter_ms)) / 1000.0)
        pkt = CommPacket(
            seq=self._seq,
            src_id=src_id,
            dst_id=dst_id,
            topic=topic,
            payload=payload,
            sent_at=now,
            deliver_at=now + delay_s,
            rssi_dbm=round(rssi, 1),
            dropped=dropped,
            drop_reason=reason,
        )
        if not dropped:
            self._queue.append(pkt)
        self._recent_log.append(
            {
                "seq": pkt.seq,
                "src": src_id,
                "dst": dst_id,
                "topic": topic,
                "rssi_dbm": pkt.rssi_dbm,
                "dropped": dropped,
                "reason": reason,
                "t": round(now, 2),
            }
        )
        if len(self._recent_log) > 40:
            self._recent_log = self._recent_log[-40:]
        return pkt

    def deliver(self, now: float) -> dict[str, list[dict[str, Any]]]:
        """Deliver all queued packets whose arrival timestamp has been reached."""
        remaining: list[CommPacket] = []
        delivered_now: dict[str, list[dict[str, Any]]] = {}
        for pkt in self._queue:
            if pkt.deliver_at <= now:
                self.total_delivered += 1
                msg = {
                    "src": pkt.src_id,
                    "topic": pkt.topic,
                    "payload": pkt.payload,
                    "rssi_dbm": pkt.rssi_dbm,
                    "sent_at": pkt.sent_at,
                }
                delivered_now.setdefault(pkt.dst_id, []).append(msg)
                self._inboxes.setdefault(pkt.dst_id, []).append(msg)
            else:
                remaining.append(pkt)
        self._queue = remaining
        return delivered_now

    def pop_inbox(self, agent_id: str) -> list[dict[str, Any]]:
        msgs = self._inboxes.pop(agent_id, [])
        return msgs

    def get_stats(self) -> dict[str, Any]:
        rate = (self.total_delivered / self.total_sent * 100.0) if self.total_sent > 0 else 100.0
        return {
            "mode": self.mode,
            "latency_ms": self.latency_ms,
            "packet_loss_pct": self.packet_loss_pct,
            "max_range_m": self.max_range_m,
            "los_occlusion": self.los_occlusion,
            "jamming": self.jamming,
            "total_sent": self.total_sent,
            "total_delivered": self.total_delivered,
            "delivery_rate_pct": round(rate, 1),
            "in_flight": len(self._queue),
            "dropped": {
                "loss": self.dropped_loss,
                "range": self.dropped_range,
                "occluded": self.dropped_occluded,
                "jammed": self.dropped_jammed,
            },
            "recent_packets": self._recent_log[-12:],
        }
