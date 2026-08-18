"""Portée radio mesh (SITL multicast est infini — le filtre est ici).

Passerelle SAT = sysid gateway. Commandable = chemin RF jusqu'à la SAT,
en passant par les relais de sous-mesh. leave_mesh coupe ce chemin.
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


def living_gateway(preferred: int, alive: list[int]) -> int | None:
    """Racine SAT. Un nœud crashé ne garde pas le rôle."""
    if preferred in alive:
        return preferred
    return min(alive) if alive else None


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


SAT_MESH = 0


def _mesh_link(
    a: int,
    b: int,
    mesh_id: dict[int, int],
    parent: dict[int, int],
    relay: dict[int, bool],
) -> bool:
    ma = mesh_id.get(a, SAT_MESH)
    mb = mesh_id.get(b, SAT_MESH)
    if ma == mb:
        return True
    if relay.get(a, False) and parent.get(a, SAT_MESH) == mb:
        return True
    if relay.get(b, False) and parent.get(b, SAT_MESH) == ma:
        return True
    return False


def mesh_neighbors(
    rf: dict[int, list[int]],
    mesh_id: dict[int, int],
    parent: dict[int, int],
    relay: dict[int, bool],
) -> dict[int, list[int]]:
    """Voisins RF du même mesh, plus relais ↔ parent."""
    out: dict[int, list[int]] = {sid: [] for sid in rf}
    for a, nlist in rf.items():
        for b in nlist:
            if a != b and _mesh_link(a, b, mesh_id, parent, relay):
                out[a].append(b)
    return out


def edge_kind(a: int, b: int, mesh_id: dict[int, int], relay: dict[int, bool]) -> str:
    ma = mesh_id.get(a, SAT_MESH)
    mb = mesh_id.get(b, SAT_MESH)
    if ma == mb:
        return "mesh" if ma == SAT_MESH else "submesh"
    if relay.get(a, False) or relay.get(b, False):
        return "relay"
    return "mesh"


def command_reach(
    gateway: int | None,
    logical: dict[int, list[int]],
    mesh_id: dict[int, int],
) -> set[int]:
    """BFS depuis la passerelle SAT. Un mesh parti sans relais reste dehors."""
    if gateway is None or gateway not in logical:
        return set()
    if mesh_id.get(gateway, SAT_MESH) != SAT_MESH:
        return {gateway}
    return reachable(gateway, logical)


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
