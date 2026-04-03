"""Offsets de formation (repère corps, mètres est/nord)."""
from __future__ import annotations

import math
from typing import Literal

FormationKind = Literal["square", "circle", "spiral", "star", "rond"]

ALIASES = {"rond": "circle", "cercle": "circle", "carre": "square", "carré": "square", "etoile": "star", "étoile": "star"}


def normalize(kind: str) -> FormationKind:
    k = (kind or "circle").lower().strip()
    k = ALIASES.get(k, k)
    if k not in ("square", "circle", "spiral", "star"):
        raise ValueError(f"formation invalide: {kind}")
    return k  # type: ignore[return-value]


def _center(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if not points:
        return points
    n = len(points)
    ce = sum(p[0] for p in points) / n
    cn = sum(p[1] for p in points) / n
    return [(e - ce, n - cn) for e, n in points]


def offsets(n: int, kind: FormationKind, spacing: float) -> list[tuple[float, float]]:
    if n <= 0:
        return []
    s = max(8.0, spacing)
    pts: list[tuple[float, float]] = []

    if kind == "circle":
        r = s * max(1.2, math.sqrt(n) * 0.65)
        for i in range(n):
            ang = 2 * math.pi * i / n
            pts.append((r * math.cos(ang), r * math.sin(ang)))

    elif kind == "square":
        cols = max(1, math.ceil(math.sqrt(n)))
        rows = math.ceil(n / cols)
        for i in range(n):
            row, col = i // cols, i % cols
            pts.append(((col - (cols - 1) / 2) * s, (row - (rows - 1) / 2) * s))

    elif kind == "spiral":
        for i in range(n):
            ang = i * 0.9
            r = s * (0.5 + i * 0.28)
            pts.append((r * math.cos(ang), r * math.sin(ang)))

    elif kind == "star":
        outer = s * 2.2
        inner = s * 0.85
        star_vertices: list[tuple[float, float]] = []
        for k in range(10):
            ang = -math.pi / 2 + k * math.pi / 5
            r = outer if k % 2 == 0 else inner
            star_vertices.append((r * math.cos(ang), r * math.sin(ang)))
        for i in range(n):
            pts.append(star_vertices[i % len(star_vertices)])

    return _center(pts)


def rotate_offset(east_m: float, north_m: float, heading_rad: float) -> tuple[float, float]:
    c, sn = math.cos(heading_rad), math.sin(heading_rad)
    return east_m * c - north_m * sn, east_m * sn + north_m * c
