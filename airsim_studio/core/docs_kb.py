"""Official-API-aligned built-in documentation hub & scenario history/autosave."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from airsim_studio.core.models import Scenario


@dataclass
class DocArticle:
    id: str
    category: str
    title: str
    summary: str
    body: str


DOC_ARTICLES: list[DocArticle] = [
    DocArticle(
        id="airsim_api",
        category="Microsoft AirSim",
        title="AirSim 官方 Python API 与 settings.json 规范",
        summary="严格对齐 microsoft/AirSim v1.8.1 官方文档：MultirotorClient / CarClient / simGetImages / SettingsVersion 1.2。",
        body="""1. 配置文件路径：~/Documents/AirSim/settings.json（Windows 为 %USERPROFILE%/Documents/AirSim/settings.json）。
2. 核心结构：SettingsVersion=1.2，SimMode 支持 Multirotor / Car / ComputerVision；Vehicles 下声明多机初始 X/Y/Z（NED 坐标系，Z 向下为正，空中为负）。
3. 官方相机回读：
   responses = client.simGetImages([
       airsim.ImageRequest("0", airsim.ImageType.Scene, False, True),
       airsim.ImageRequest("0", airsim.ImageType.DepthPlanar, True, False),
   ], vehicle_name="D1")
4. 官方飞控与车辆控制：
   client.enableApiControl(True, "D1"); client.armDisarm(True, "D1")
   client.takeoffAsync(vehicle_name="D1").join()
   client.moveByVelocityAsync(vx, vy, vz, duration, vehicle_name="D1")
   client.setCarControls(airsim.CarControls(throttle=0.6, steering=0.2), vehicle_name="C1")""",
    ),
    DocArticle(
        id="cosys_airsim",
        category="Cosys-AirSim",
        title="Cosys-AirSim (UE 5.x) 扩展传感器与差异说明",
        summary="对齐 Cosys-Lab/Cosys-AirSim 官方文档：UE 5.4–5.8、GPU LiDAR、毫米波雷达、Echo 声呐与实例分割。",
        body="""1. SDK 包名：pip install cosysairsim（导入 import cosysairsim as airsim，接口与原版高度兼容）。
2. 扩展传感器类型（settings.json Sensors）：
   - GPULidar（SensorType=6 + DrawDebugPoints / HorizontalFOVStart）
   - Radar（毫米波雷达，返回距离、方位角与多普勒速度）
   - Echo（主动声呐/超声波回波）
3. 图像与标注：新增高质量实例分割（Instance Segmentation）与点云反射强度输出。""",
    ),
    DocArticle(
        id="project_airsim",
        category="Project AirSim",
        title="Project AirSim (v1.x) 架构与官方 API 对照",
        summary="对齐 iamaisim/ProjectAirSim：ProjectAirSimClient、World、Drone/Rover 对象与 8989 端口 JSONC 场景配置。",
        body="""1. 默认 RPC 端口为 8989（区别于原版 AirSim 的 41451）。
2. 官方调用范式：
   client = ProjectAirSimClient(address="127.0.0.1", port=8989)
   client.connect()
   world = World(client, "scene_basic_drone.jsonc", delay_after_load_sec=2)
   drone = Drone(client, world, "D1")
   drone.enable_api_control(); drone.arm()
   await drone.takeoff_async()""",
    ),
    DocArticle(
        id="live_video_stream",
        category="实时画面与传感器",
        title="接入真实 AirSim 后的视频流回读与传感器同步机制",
        summary="连接真实仿真器后自动从离线合成画面切换为 simGetImages 真实视频流与 IMU/GPS/LiDAR 实测数据。",
        body="""1. 离线模式（未启动 UE）：前端使用 Three.js 3D 视口 + 合成传感器画面进行算法验证与离线演练。
2. 实时模式（连接 AirSim/Cosys-AirSim 后）：
   - 后端通过 GET /api/airsim/camera_frame 调用官方 client.simGetImages([ImageRequest(...)])，将真实 Unreal 渲染的 PNG/JPEG 帧实时回传前端显示。
   - 后端通过 GET /api/airsim/sensors 同步回读 getLidarData()、getImuData()、getGpsData() 与 simGetVehiclePose()。""",
    ),
    DocArticle(
        id="mavlink_protocol",
        category="通信协议与解码",
        title="无人机 MAVLink v2 报文规范与 X.25 CRC-16 解码器",
        summary="支持 HEARTBEAT(0)、SYS_STATUS(1)、LOCAL_POSITION_NED(32)、GLOBAL_POSITION_INT(33)、COMMAND_LONG(76)、SET_POSITION_TARGET_LOCAL_NED(84) 等标准报文。",
        body="""1. 帧结构：[0xFD STX][LEN][INCOMPAT][COMPAT][SEQ][SYSID][COMPID][MSGID 3B][PAYLOAD][CRC-16 2B]。
2. 本工具内置真实二进制编解码器（core/protocols.py），可录制每次多机通信的十六进制原始帧、校验 X.25 CRC-16 并逐字段解码。
3. 除无人机间 MAVLink v2 外，异构实体间同时支持 C-V2X (ETSI CAM/DENM，车-车/路侧)、ROS 2 / DDS（空地协同感知）与 AirSim Msgpack-RPC。""",
    ),
    DocArticle(
        id="dynamic_obstacles",
        category="障碍物与轨迹",
        title="动态障碍物形状、类别与 3D 轨迹控制（simSpawnObject / simSetObjectPose）",
        summary="支持 8 种几何体/UE 资产、12 种真实障碍类别、9 种 3D 运动轨迹与视线遮挡配置。",
        body="""1. 形状支持：box / cylinder / sphere / cone / capsule / wall / arch_bridge / custom_mesh（可填 UE StaticMesh 资产名）。
2. 轨迹控制：static、waypoint_patrol、rect_patrol、spline_curve、helix_climb（3D 螺旋升降）、figure_eight（3D 8字航线）、flee_drone、follow_chaser、random_walk。
3. 真实 AirSim 同步：通过 POST /api/obstacles/control 自动调用官方 client.simSpawnObject() / simSetObjectPose() / simSetObjectScale() 实时驱动 Unreal 场景中的动态障碍物。""",
    ),
    DocArticle(
        id="desktop_exe",
        category="桌面客户端打包",
        title="现代 Web 前端打包为独立 Windows 桌面 EXE（零 Qt 依赖）",
        summary="基于 PyWebView（调用 Windows 原生 Edge WebView2 内核）+ PyInstaller 打包为无浏览器地址栏的独立桌面软件。",
        body="""1. 为什么比 PySide6/Qt 更优：
   - 视觉上限达到 Unreal / DaVinci Resolve / Foxglove Studio 级（WebGL/Three.js + 精致暗色矢量 UI）；
   - Windows 10/11 原生内置 Microsoft Edge WebView2，无需打包 150MB Chromium，也彻底避开 Conda/Python 3.14 的 QtCore DLL 加载崩溃。
2. 一键打包命令：
   powershell -ExecutionPolicy Bypass -File scripts/build_exe.ps1
3. 运行产物 dist/AirSimStudio/AirSimStudio.exe 即以原生独立桌面窗口启动（自带全部 36 个本地 Python 后端接口与真实 AirSim RPC）。""",
    ),
]


def search_docs(query: str = "") -> list[DocArticle]:
    q = query.strip().lower()
    if not q:
        return list(DOC_ARTICLES)
    return [a for a in DOC_ARTICLES if q in a.title.lower() or q in a.category.lower() or q in a.summary.lower() or q in a.body.lower()]


class ScenarioHistory:
    """Undo/Redo stack + crash-safe autosave draft manager."""

    def __init__(self, initial: Scenario, autosave_path: Path | None = None) -> None:
        self._stack: list[str] = [initial.to_json()]
        self._idx: int = 0
        self.autosave_path = autosave_path or (Path.home() / ".airsim_studio" / "autosave_draft.json")

    def push(self, scenario: Scenario) -> None:
        snap = scenario.to_json()
        if snap == self._stack[self._idx]:
            return
        self._stack = self._stack[: self._idx + 1]
        self._stack.append(snap)
        if len(self._stack) > 60:
            self._stack.pop(0)
        self._idx = len(self._stack) - 1
        self._write_autosave(snap)

    def can_undo(self) -> bool:
        return self._idx > 0

    def can_redo(self) -> bool:
        return self._idx < len(self._stack) - 1

    def undo(self) -> Scenario | None:
        if not self.can_undo():
            return None
        self._idx -= 1
        return Scenario.from_json(self._stack[self._idx])

    def redo(self) -> Scenario | None:
        if not self.can_redo():
            return None
        self._idx += 1
        return Scenario.from_json(self._stack[self._idx])

    def _write_autosave(self, snap: str) -> None:
        try:
            self.autosave_path.parent.mkdir(parents=True, exist_ok=True)
            self.autosave_path.write_text(snap, encoding="utf-8")
        except Exception:
            pass
