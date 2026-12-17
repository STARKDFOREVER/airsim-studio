"""Simulator discovery, official GitHub release metadata, port diagnostics, and subprocess lifecycle."""

from __future__ import annotations

import json
import socket
import subprocess
import urllib.request
from dataclasses import dataclass
from pathlib import Path


@dataclass
class ReleaseInfo:
    engine: str
    version: str
    published: str
    asset_name: str
    download_url: str
    release_page: str
    cached: bool = False


CACHED_RELEASES: list[ReleaseInfo] = [
    ReleaseInfo(
        engine="AirSim",
        version="v1.8.1-windows",
        published="2022-07-18",
        asset_name="Blocks.zip",
        download_url="https://github.com/microsoft/AirSim/releases/download/v1.8.1-windows/Blocks.zip",
        release_page="https://github.com/microsoft/AirSim/releases",
        cached=True,
    ),
    ReleaseInfo(
        engine="Cosys-AirSim",
        version="5.8-v4.0.0",
        published="2026-12-05",
        asset_name="Blocks_packaged_Windows_58_350.zip",
        download_url="https://github.com/Cosys-Lab/Cosys-AirSim/releases",
        release_page="https://github.com/Cosys-Lab/Cosys-AirSim/releases",
        cached=True,
    ),
    ReleaseInfo(
        engine="Project AirSim",
        version="v1.1.0",
        published="2026-09-24",
        asset_name="Blocks-Windows-1.1.0.zip",
        download_url="https://github.com/iamaisim/ProjectAirSim/releases",
        release_page="https://github.com/iamaisim/ProjectAirSim/releases",
        cached=True,
    ),
]


def fetch_official_releases(timeout_s: float = 3.0) -> list[ReleaseInfo]:
    """Query GitHub latest releases for all 3 AirSim ecosystems, falling back gracefully to cache."""
    repos = [
        ("AirSim", "microsoft/AirSim"),
        ("Cosys-AirSim", "Cosys-Lab/Cosys-AirSim"),
        ("Project AirSim", "iamaisim/ProjectAirSim"),
    ]
    results: list[ReleaseInfo] = []
    for idx, (engine, repo) in enumerate(repos):
        fallback = CACHED_RELEASES[idx]
        url = f"https://api.github.com/repos/{repo}/releases/latest"
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "AirSim-Studio/2.0"})
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            tag = str(data.get("tag_name") or fallback.version)
            pub = str(data.get("published_at") or fallback.published)[:10]
            assets = data.get("assets") or []
            pick = next((a for a in assets if "blocks" in str(a.get("name", "")).lower()), assets[0] if assets else None)
            results.append(
                ReleaseInfo(
                    engine=engine,
                    version=tag,
                    published=pub,
                    asset_name=str(pick.get("name")) if pick else fallback.asset_name,
                    download_url=str(pick.get("browser_download_url")) if pick else fallback.download_url,
                    release_page=str(data.get("html_url") or fallback.release_page),
                    cached=False,
                )
            )
        except Exception:
            results.append(fallback)
    return results


def scan_local_maps(extra_dirs: list[Path] | None = None) -> list[Path]:
    """Scan common folders for packaged Unreal/AirSim map executables or .uproject files."""
    candidates: list[Path] = []
    search_roots = [
        Path.home() / "Documents" / "AirSim",
        Path.home() / "Downloads",
        Path.home() / "Desktop",
    ]
    if extra_dirs:
        search_roots.extend(extra_dirs)

    keywords = ("blocks", "airsim", "cityenviron", "neighborhood", "landscape", "zhangjiajie", "africa")
    seen: set[Path] = set()
    for root in search_roots:
        if not root.exists() or not root.is_dir():
            continue
        try:
            for item in root.iterdir():
                if item.is_file() and item.suffix.lower() in (".exe", ".sh", ".uproject"):
                    if any(k in item.name.lower() for k in keywords) and item not in seen:
                        seen.add(item)
                        candidates.append(item)
                elif item.is_dir() and any(k in item.name.lower() for k in keywords):
                    for sub in item.glob("*"):
                        if sub.is_file() and sub.suffix.lower() in (".exe", ".sh", ".uproject") and sub not in seen:
                            seen.add(sub)
                            candidates.append(sub)
        except PermissionError:
            continue
    return sorted(candidates)


def is_port_in_use(host: str, port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.2)
        return s.connect_ex((host, port)) == 0


class SimulatorProcessManager:
    """Clean subprocess controller for starting, stopping, and restarting a local simulator binary."""

    def __init__(self) -> None:
        self._proc: subprocess.Popen[str] | None = None
        self.status: str = "stopped"  # stopped | running | error
        self.last_message: str = "仿真器未启动"

    def is_running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def start(self, exe_path: str, rpc_host: str = "127.0.0.1", rpc_port: int = 41451, render_mode: str = "windowed") -> tuple[bool, str]:
        if self.is_running():
            return True, "仿真器已在运行中。"
        if not exe_path or not Path(exe_path).exists():
            self.status = "stopped"
            self.last_message = "未配置有效的本机仿真器可执行文件（可使用右上角「离线演练」或下载官方地图）。"
            return False, self.last_message
        if is_port_in_use(rpc_host, rpc_port):
            self.status = "error"
            self.last_message = f"端口冲突：{rpc_host}:{rpc_port} 已被占用，请在配置中更换 RPC 端口或关闭已有进程。"
            return False, self.last_message

        cmd = [exe_path]
        if render_mode == "headless":
            cmd.extend(["-RenderOffscreen", "-nullrhi"])
        else:
            cmd.extend(["-windowed", "-ResX=1280", "-ResY=720"])

        try:
            self._proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            self.status = "running"
            self.last_message = f"仿真器已启动（PID {self._proc.pid}，RPC {rpc_port}）。"
            return True, self.last_message
        except Exception as exc:
            self.status = "error"
            self.last_message = f"启动失败：{exc}"
            return False, self.last_message

    def stop(self) -> str:
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
        self._proc = None
        self.status = "stopped"
        self.last_message = "仿真器已停止。"
        return self.last_message

    def restart(self, exe_path: str, rpc_host: str = "127.0.0.1", rpc_port: int = 41451, render_mode: str = "windowed") -> tuple[bool, str]:
        self.stop()
        return self.start(exe_path, rpc_host, rpc_port, render_mode)
