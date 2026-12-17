"""Standard replay storage and loader for offline dry-runs, batch sweeps, and live recordings."""

from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path
from typing import Any


def default_replay_dir() -> Path:
    d = Path.home() / ".airsim_studio" / "replays"
    d.mkdir(parents=True, exist_ok=True)
    return d


def save_replay(payload: dict[str, Any], directory: Path | None = None, name: str = "dryrun") -> Path:
    out_dir = directory or default_replay_dir()
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    safe = "".join(ch if ch.isalnum() or ch in ("_", "-", ".") else "_" for ch in name)
    path = out_dir / f"{stamp}_{safe}.asreplay.json"
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return path


def load_replay(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def list_replays(directory: Path | None = None) -> list[Path]:
    out_dir = directory or default_replay_dir()
    if not out_dir.exists():
        return []
    return sorted(out_dir.glob("*.asreplay.json"), reverse=True)
