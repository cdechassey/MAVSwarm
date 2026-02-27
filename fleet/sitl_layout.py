"""Ports MAVLink TCP et pads sol (grille) par instance SITL."""
from __future__ import annotations

from fleet.fleet_spec import FleetMember
from fleet.geo import LatLon, offset_m


def mavlink_tcp_port(instance: int, cfg: dict) -> int:
    base = int(cfg["sitl"]["serial0_tcp_base"])
    step = int(cfg["sitl"]["serial0_tcp_step"])
    return base + step * instance


def members_sorted(members: list[FleetMember]) -> list[FleetMember]:
    return sorted(members, key=lambda m: m.instance)


def pad_offset_m(instance: int, cfg: dict) -> tuple[float, float]:
    """Lignes de `pad_cols`, écart `pad_spacing_m` (est, nord)."""
    fleet = cfg.get("fleet") or {}
    cols = max(1, int(fleet.get("pad_cols", 10)))
    spacing = float(fleet.get("pad_spacing_m", 1.0))
    col = instance % cols
    row = instance // cols
    return col * spacing, row * spacing


def pad_home(home: LatLon, instance: int, cfg: dict) -> LatLon:
    east_m, north_m = pad_offset_m(instance, cfg)
    return offset_m(home, east_m, north_m)
