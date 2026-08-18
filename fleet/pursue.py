"""Faits MAVLink vers le drone. Mind pose FOLL_SYSID ; 255 = élection firmware."""
from __future__ import annotations

import struct
from dataclasses import dataclass

# Sysid synthétique pour une cible au sol (pas de SITL).
GROUND_SYSID = 90
_DESIGNATE_GROUND = 2
COORD_PAYLOAD = 32768
MIND_PAYLOAD = 32769

_INTERCEPT_PARAMS = (
    ("FOLL_ENABLE", 1.0),
    ("FOLL_OPTIONS", 2.0),
    ("FOLL_DIST_MAX", 0.0),
    ("FOLL_OFS_X", 0.0),
    ("FOLL_OFS_Y", 0.0),
    ("FOLL_OFS_Z", 0.0),
    ("FOLL_ALT_TYPE", 1.0),
    ("P2P_SR_COORD", 4.0),
)


@dataclass(frozen=True)
class TargetFix:
    sysid: int
    lat: float
    lon: float
    alt_amsl_m: float
    rel_alt_m: float
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    hdg_deg: float = 0.0


def configure_intercept(link, foll_sysid: int = 255) -> None:
    link.set_param("FOLL_SYSID", float(int(foll_sysid) if foll_sysid else 255))
    for name, value in _INTERCEPT_PARAMS:
        link.set_param(name, value)


def feed_target(link, fix: TargetFix) -> None:
    link.feed_target_position(
        fix.sysid,
        fix.lat,
        fix.lon,
        fix.alt_amsl_m,
        fix.rel_alt_m,
        fix.vn,
        fix.ve,
        fix.vd,
        fix.hdg_deg,
    )


def send_ground_designation(link, lat: float, lon: float) -> None:
    """TUNNEL task 2 vers la passerelle. Pas de choix de drone ici."""
    payload = struct.pack(
        "<6B3i6h",
        1,
        0,
        _DESIGNATE_GROUND,
        0,
        0,
        0,
        int(lat * 1e7),
        int(lon * 1e7),
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    link.send_tunnel(COORD_PAYLOAD, payload)


def feed_gateway(link, air: list[TargetFix], ground: tuple[float, float] | None) -> None:
    for fix in air:
        feed_target(link, fix)
    if ground is not None:
        send_ground_designation(link, ground[0], ground[1])
