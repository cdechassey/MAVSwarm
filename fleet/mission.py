"""Schéma missions / objectifs et états."""
from __future__ import annotations

import time
import uuid
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Literal

MissionKind = Literal["orbit", "converge", "hold", "patrol", "loiter", "goto"]
SelectionKind = Literal["all", "quads", "planes", "ids"]


class ObjectiveState(str, Enum):
    DRAFT = "draft"
    ASSIGNED = "assigned"
    ACTIVE = "active"
    REACHED = "reached"
    INTERRUPTED = "interrupted"


class FlightPhase(str, Enum):
    GROUND = "ground"
    TAKEOFF = "takeoff"
    AIRBORNE = "airborne"


@dataclass
class Geometry:
    center: dict[str, float] | None = None  # lat, lon
    radius_m: float = 200.0
    points: list[dict[str, float]] = field(default_factory=list)
    alt_m: float | None = None
    formation: str = "circle"
    spacing_m: float = 35.0


@dataclass
class Objective:
    id: str
    name: str
    kind: MissionKind
    geometry: Geometry
    assigned_sysids: list[int] = field(default_factory=list)
    state: ObjectiveState = ObjectiveState.DRAFT
    created_at: float = field(default_factory=time.time)

    def to_dict(self) -> dict[str, Any]:
        arrived = getattr(self, "_arrived_count", 0)
        total = len(self.assigned_sysids)
        return {
            "id": self.id,
            "name": self.name,
            "kind": self.kind,
            "state": self.state.value,
            "geometry": {
                "center": self.geometry.center,
                "radius_m": self.geometry.radius_m,
                "points": self.geometry.points,
                "alt_m": self.geometry.alt_m,
                "formation": self.geometry.formation,
                "spacing_m": self.geometry.spacing_m,
            },
            "assigned_sysids": self.assigned_sysids,
            "progress": {"arrived": arrived, "assigned": total},
        }


def new_objective_id() -> str:
    return uuid.uuid4().hex[:12]


def validate_assign(body: dict[str, Any]) -> dict[str, Any]:
    sel = body.get("selection")
    if not isinstance(sel, dict):
        raise ValueError("selection manquante")
    kind = sel.get("kind")
    if kind not in ("all", "quads", "planes", "ids"):
        raise ValueError("selection.kind invalide")
    if kind == "ids" and not isinstance(sel.get("ids"), list):
        raise ValueError("selection.ids requis")
    mission = body.get("mission")
    if mission not in ("orbit", "converge", "hold"):
        raise ValueError("mission invalide")
    geom = body.get("geometry") or {}
    if mission == "orbit" and not geom.get("center"):
        raise ValueError("geometry.center requis pour orbit")
    if geom.get("formation"):
        from fleet.formation import normalize

        normalize(str(geom["formation"]))
    return {
        "selection": sel,
        "mission": mission,
        "geometry": geom,
        "name": body.get("name") or mission.capitalize(),
    }


def validate_target(body: dict[str, Any]) -> dict[str, Any]:
    mission = body.get("mission")
    if mission not in ("patrol", "loiter", "goto"):
        raise ValueError("mission cible invalide")
    geom = body.get("geometry") or {}
    if mission in ("loiter", "goto") and not geom.get("center") and not geom.get("points"):
        raise ValueError("geometry requise")
    if mission == "patrol" and not geom.get("points"):
        raise ValueError("geometry.points requis pour patrol")
    return {
        "mission": mission,
        "geometry": geom,
        "name": body.get("name") or f"Cible {mission}",
    }


def validate_ai_payload(data: dict[str, Any]) -> list[dict[str, Any]]:
    """Retourne une liste d'actions assign ou target."""
    actions: list[dict[str, Any]] = []
    if "assign" in data:
        a = data["assign"]
        actions.append(
            validate_assign(
                {
                    "selection": a.get("selection"),
                    "mission": a.get("mission"),
                    "geometry": a.get("geometry"),
                    "name": a.get("name"),
                }
            )
        )
    if "target" in data:
        t = data["target"]
        actions.append(
            {
                "target": True,
                **validate_target(
                    {
                        "mission": t.get("mission"),
                        "geometry": t.get("geometry"),
                        "name": t.get("name"),
                    }
                ),
            }
        )
    if not actions:
        raise ValueError("JSON sans assign ni target")
    return actions


def update_objective_state(obj: Objective, arrived: int) -> None:
    obj._arrived_count = arrived  # type: ignore[attr-defined]
    total = len(obj.assigned_sysids)
    if obj.state == ObjectiveState.DRAFT:
        return
    if total == 0:
        return
    if arrived >= total:
        obj.state = ObjectiveState.REACHED
    elif arrived > 0 or obj.state == ObjectiveState.ASSIGNED:
        obj.state = ObjectiveState.ACTIVE
