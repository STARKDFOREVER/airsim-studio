"""Batch experiment runner with multi-parameter sweep, KPI summary, CSV/JSON export, and replay capture."""

from __future__ import annotations

import csv
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable

from airsim_studio.core.models import Scenario
from airsim_studio.core.replay_store import save_replay
from airsim_studio.core.sandbox import OfflineSandbox


@dataclass
class BatchRunRecord:
    run_index: int
    speed_mult: float
    wind_speed: float
    captured: bool
    capture_time_s: float | None
    min_distance_m: float
    replay_path: str


@dataclass
class BatchSummary:
    total_runs: int
    capture_rate_pct: float
    avg_capture_time_s: float | None
    avg_min_distance_m: float
    records: list[BatchRunRecord]


def run_batch_sweep(
    scenario: Scenario,
    runs: int = 6,
    duration_s: float = 16.0,
    max_wind: float = 5.0,
    replay_dir: Path | None = None,
    progress_cb: Callable[[int, int], None] | None = None,
) -> BatchSummary:
    records: list[BatchRunRecord] = []
    runs = max(1, int(runs))

    for i in range(runs):
        frac = i / max(1, runs - 1) if runs > 1 else 0.0
        speed_mult = round(0.85 + frac * 0.45, 2)
        wind_spd = round(frac * max_wind, 2)
        sim = OfflineSandbox(scenario, seed=100 + i, speed_mult=speed_mult, wind_override=wind_spd)
        steps = int(duration_s / 0.1)
        for _ in range(steps):
            sim.step(0.1)
            if sim.captured:
                break

        rpath = ""
        if replay_dir is not None:
            saved = save_replay(
                sim.to_replay_payload(),
                replay_dir,
                name=f"batch_run_{i + 1:02d}_v{speed_mult}_w{wind_spd}",
            )
            rpath = str(saved)

        records.append(
            BatchRunRecord(
                run_index=i + 1,
                speed_mult=speed_mult,
                wind_speed=wind_spd,
                captured=sim.captured,
                capture_time_s=round(sim.capture_time_s, 2) if sim.capture_time_s is not None else None,
                min_distance_m=round(sim.min_distance_m if sim.min_distance_m < 900 else 0.0, 2),
                replay_path=rpath,
            )
        )
        if progress_cb:
            progress_cb(i + 1, runs)

    cap_records = [r for r in records if r.captured and r.capture_time_s is not None]
    cap_rate = round(len(cap_records) / runs * 100.0, 1)
    avg_cap_t = round(sum(r.capture_time_s for r in cap_records if r.capture_time_s is not None) / len(cap_records), 2) if cap_records else None
    avg_min_d = round(sum(r.min_distance_m for r in records) / runs, 2)
    return BatchSummary(
        total_runs=runs,
        capture_rate_pct=cap_rate,
        avg_capture_time_s=avg_cap_t,
        avg_min_distance_m=avg_min_d,
        records=records,
    )


def export_batch_csv(summary: BatchSummary, path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(["Run", "SpeedMult", "WindSpeed(m/s)", "Captured", "CaptureTime(s)", "MinDistance(m)", "ReplayFile"])
        for r in summary.records:
            writer.writerow([r.run_index, r.speed_mult, r.wind_speed, "YES" if r.captured else "NO", r.capture_time_s or "-", r.min_distance_m, r.replay_path])
    return path


def export_batch_json(summary: BatchSummary, path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload: dict[str, Any] = {
        "total_runs": summary.total_runs,
        "capture_rate_pct": summary.capture_rate_pct,
        "avg_capture_time_s": summary.avg_capture_time_s,
        "avg_min_distance_m": summary.avg_min_distance_m,
        "records": [asdict(r) for r in summary.records],
    }
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return path
