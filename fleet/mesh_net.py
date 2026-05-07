"""Portée radio mesh (SITL multicast est infini — le filtre est ici).

Passerelle SAT = sysid gateway. Un nœud est commandable s'il a un chemin
RF ≤ range_m jusqu'à la passerelle. Sinon il cherche le dernier fix connu.
Séparation ≥ separation_m entre voisins RF, sauf mission converge.
"""
from __future__ import annotations

import math

from fleet.geo import M_PER_DEG_LAT, LatLon, m_per_deg_lon


def horiz_m(a: tuple[float, float], b: tuple[float, float]) -> float:
    lat, lon = a
    de = (b[1] - lon) * m_per_deg_lon(lat)
    dn = (b[0] - lat) * M_PER_DEG_LAT
    return math.hypot(de, dn)


def rf_neighbors(
    pos: dict[int, tuple[float, float]], range_m: float
) -> dict[int, list[int]]:
    ids = list(pos)
    nbrs: dict[int, list[int]] = {sid: [] for sid in ids}
    for i, a in enumerate(ids):
        for b in ids[i + 1 :]:
            if horiz_m(pos[a], pos[b]) <= range_m:
                nbrs[a].append(b)
                nbrs[b].append(a)
    return nbrs


def reachable(gateway: int, nbrs: dict[int, list[int]]) -> set[int]:
    if gateway not in nbrs:
        return set()
    seen = {gateway}
    q = [gateway]
    while q:
        u = q.pop()
        for v in nbrs.get(u, []):
            if v not in seen:
                seen.add(v)
                q.append(v)
    return seen


def push_apart(slot: LatLon, others: list[LatLon], min_m: float) -> LatLon:
    """Repousse slot jusqu'à ≥ min_m de chaque voisin (horizontal)."""
    lat, lon = slot.lat, slot.lon
    for _ in range(4):
        moved = False
        for o in others:
            de = (lon - o.lon) * m_per_deg_lon(lat)
            dn = (lat - o.lat) * M_PER_DEG_LAT
            d = math.hypot(de, dn)
            if d < 0.4:
                de, dn, d = min_m, 0.0, 0.4
            if d >= min_m:
                continue
            push = min_m - d + 0.5
            lat += (dn / d) * push / M_PER_DEG_LAT
            lon += (de / d) * push / m_per_deg_lon(lat)
            moved = True
        if not moved:
            break
    return LatLon(lat, lon, slot.alt_m)
