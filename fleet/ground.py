"""Cibles fixes au sol (radar, usine) — pas de SITL."""
from __future__ import annotations

import uuid
from dataclasses import dataclass
from typing import Literal

GroundKind = Literal["radar", "factory"]
LABELS = {"radar": "Radar", "factory": "Usine"}


@dataclass
class GroundSite:
    id: str
    kind: GroundKind
    lat: float
    lon: float
    name: str
    destroyed: bool = False

    def to_dict(self) -> dict:
        return {
            "id": self.id,
            "kind": self.kind,
            "lat": self.lat,
            "lon": self.lon,
            "name": self.name,
            "destroyed": self.destroyed,
            "role": "ground",
        }


def hint_sysid(site_id: str) -> int:
    """Clé mind (< 0) distincte des sysid air."""
    n = 5381
    for b in site_id.encode():
        n = ((n << 5) + n + b) & 0x7FFFFFFF
    return -1 - (n % 90_000)


def make_site(kind: str, lat: float, lon: float, index: int) -> GroundSite:
    if kind not in LABELS:
        raise ValueError("type au sol : radar ou usine")
    label = LABELS[kind]
    return GroundSite(
        id=uuid.uuid4().hex[:8],
        kind=kind,  # type: ignore[arg-type]
        lat=float(lat),
        lon=float(lon),
        name=f"{label} {index}",
    )
