"""Pre-flight scenario validator with one-click jump hints."""

from __future__ import annotations

from dataclasses import dataclass

from airsim_studio.core.models import Scenario


@dataclass
class ValidationIssue:
    severity: str  # "error" | "warning"
    code: str
    message: str
    target_id: str = ""
    page_index: int = 1  # 0=Home/Engine, 1=SceneStudio


def validate_scenario(scenario: Scenario) -> list[ValidationIssue]:
    issues: list[ValidationIssue] = []

    if not scenario.vehicles:
        issues.append(
            ValidationIssue(
                "warning",
                "NO_VEHICLES",
                "当前场景还没有无人机或车辆，请先添加载具或选择模板。",
                page_index=1,
            )
        )

    seen: set[str] = set()
    for v in scenario.vehicles:
        if not v.id.strip():
            issues.append(ValidationIssue("error", "EMPTY_ID", "存在空白 ID 的载具。", page_index=1))
        elif v.id in seen:
            issues.append(ValidationIssue("error", "DUPLICATE_ID", f"载具 ID 重复：{v.id}", target_id=v.id, page_index=1))
        seen.add(v.id)

        if v.kind == "drone" and v.pose.z > 0.5:
            issues.append(
                ValidationIssue(
                    "warning",
                    "DRONE_UNDERGROUND",
                    f"无人机 {v.id} 的 NED 高度 Z={v.pose.z:.1f}m 大于 0（可能位于地下）。",
                    target_id=v.id,
                    page_index=1,
                )
            )

    for o in scenario.obstacles:
        if o.id in seen:
            issues.append(ValidationIssue("error", "DUPLICATE_ID", f"障碍物 ID 冲突：{o.id}", target_id=o.id, page_index=1))
        seen.add(o.id)

    valid_ids = set(scenario.all_entity_ids())
    for rel in scenario.relations:
        if rel.source_id not in valid_ids or rel.target_id not in valid_ids:
            issues.append(
                ValidationIssue(
                    "error",
                    "BROKEN_RELATION",
                    f"关系 {rel.source_id} -> {rel.target_id} 引用了不存在的实体。",
                    page_index=1,
                )
            )
        if rel.source_id == rel.target_id:
            issues.append(
                ValidationIssue(
                    "error",
                    "SELF_RELATION",
                    f"实体 {rel.source_id} 不能与自身建立 {rel.kind} 关系。",
                    target_id=rel.source_id,
                    page_index=1,
                )
            )

    if not (1024 <= scenario.engine_cfg.rpc_port <= 65535):
        issues.append(
            ValidationIssue(
                "error",
                "INVALID_PORT",
                f"RPC 端口 {scenario.engine_cfg.rpc_port} 超出合法范围 (1024-65535)。",
                page_index=0,
            )
        )

    if scenario.vehicles and not any(r.kind == "pursuit" for r in scenario.relations):
        issues.append(
            ValidationIssue(
                "warning",
                "NO_PURSUIT",
                "尚未建立任何追逐连线，演练时载具将仅保持悬停或遥控状态。",
                page_index=1,
            )
        )

    return issues
