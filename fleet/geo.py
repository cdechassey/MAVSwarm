"""Géodésie locale (home = origine)."""
from __future__ import annotations

import math
from dataclasses import dataclass

M_PER_DEG_LAT = 111_320.0


@dataclass(frozen=True)
class LatLon:
    lat: float
    lon: float
    alt_m: float = 0.0


def m_per_deg_lon(lat_deg: float) -> float:
    return M_PER_DEG_LAT * math.cos(math.radians(lat_deg))


def offset_m(home: LatLon, east_m: float, north_m: float, alt_m: float | None = None) -> LatLon:
    lat = home.lat + north_m / M_PER_DEG_LAT
    lon = home.lon + east_m / m_per_deg_lon(home.lat)
    return LatLon(lat, lon, alt_m if alt_m is not None else home.alt_m)


def en_m(home: LatLon, p: LatLon) -> tuple[float, float]:
    """Est / nord (m) de home → p."""
    de = (p.lon - home.lon) * m_per_deg_lon(home.lat)
    dn = (p.lat - home.lat) * M_PER_DEG_LAT
    return de, dn


def distance_m(a: LatLon, b: LatLon) -> float:
    de = (b.lon - a.lon) * m_per_deg_lon(a.lat)
    dn = (b.lat - a.lat) * M_PER_DEG_LAT
    dz = b.alt_m - a.alt_m
    return math.hypot(math.hypot(de, dn), dz)


def point_on_circle(center: LatLon, radius_m: float, angle_rad: float, alt_m: float) -> LatLon:
    east = radius_m * math.cos(angle_rad)
    north = radius_m * math.sin(angle_rad)
    p = offset_m(center, east, north, alt_m)
    return LatLon(p.lat, p.lon, alt_m)
