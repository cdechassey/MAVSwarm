"""Drone-cible — patrouille, loiter, goto (copter ou plane)."""
from __future__ import annotations

import math
import random
import time
from dataclasses import dataclass, field
from typing import Literal

from fleet.geo import LatLon, distance_m, en_m, offset_m
from fleet.mission import FlightPhase, MissionKind
from fleet.takeoff import reset_climb, tick_copter_climb, tick_plane_climb

VehicleKind = Literal["copter", "plane"]


@dataclass
class TargetController:
    sysid: int
    vehicle: VehicleKind = "plane"
    mission: MissionKind | None = "patrol"
    objective_id: str | None = None
    patrol_points: list[LatLon] = field(default_factory=list)
    patrol_index: int = 0
    loiter_center: LatLon | None = None
    loiter_radius_m: float = 150.0
    target_alt_m: float = 120.0
    phase: FlightPhase = FlightPhase.GROUND
    arrived: bool = False
    dist_to_slot_m: float = 0.0
    _takeoff_sent: bool = False
    _last_takeoff_cmd: float = 0.0
    _climb_ref_alt: float = 0.0
    _landing_sent: bool = False
    _guided: bool = False
    _airborne_latched: bool = False
    _last_goto: float = 0.0
    pad: LatLon | None = None
    crashed: bool = False
    _crash_cmd: float = 0.0
    batt_pct: float = 100.0
    batt_rtl: bool = False
    _wander: bool = True
    _wander_until: float = 0.0
    _whome: LatLon | None = None
    _we0: float = 0.0
    _we1: float = 300.0
    _wn0: float = 0.0
    _wn1: float = 200.0
    _walt0: float = 70.0
    _walt1: float = 180.0
    _wdwell: tuple[float, float] = (5.0, 22.0)
    _wloiter: tuple[float, float] = (40.0, 240.0)
    _rng: random.Random = field(default_factory=random.Random)
    _nav_key: tuple | None = None
    _nav_at: float = 0.0

    def to_dict(self) -> dict:
        return {
            "sysid": self.sysid,
            "vehicle": self.vehicle,
            "role": "target",
            "mission": self.mission,
            "objective_id": self.objective_id,
            "phase": self.phase.value,
            "arrived": self.arrived,
            "dist_to_slot_m": round(self.dist_to_slot_m, 1),
            "target_alt_m": self.target_alt_m,
            "crashed": self.crashed,
            "batt_pct": round(self.batt_pct, 1),
            "batt_rtl": self.batt_rtl,
            "wander": self._wander,
        }


def parse_view(src: dict | None) -> dict[str, float] | None:
    if not isinstance(src, dict):
        return None
    try:
        south, west = float(src["south"]), float(src["west"])
        north, east = float(src["north"]), float(src["east"])
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(x) for x in (south, west, north, east)):
        return None
    if south >= north or west >= east:
        return None
    return {"south": south, "west": west, "north": north, "east": east}


def view_ring(view: dict[str, float]) -> list[dict[str, float]]:
    s, w, n, e = view["south"], view["west"], view["north"], view["east"]
    return [
        {"lat": s, "lon": w},
        {"lat": s, "lon": e},
        {"lat": n, "lon": e},
        {"lat": n, "lon": w},
        {"lat": s, "lon": w},
    ]


def view_en(home: LatLon, view: dict[str, float], inset: float = 0.1) -> tuple[float, float, float, float]:
    e0, n0 = en_m(home, LatLon(view["south"], view["west"]))
    e1, n1 = en_m(home, LatLon(view["north"], view["east"]))
    e_lo, e_hi = min(e0, e1), max(e0, e1)
    n_lo, n_hi = min(n0, n1), max(n0, n1)
    de = max(0.0, (e_hi - e_lo) * inset)
    dn = max(0.0, (n_hi - n_lo) * inset)
    e_lo, e_hi = e_lo + de, e_hi - de
    n_lo, n_hi = n_lo + dn, n_hi - dn
    if e_hi - e_lo < 80:
        mid = (e_lo + e_hi) / 2
        e_lo, e_hi = mid - 40, mid + 40
    if n_hi - n_lo < 80:
        mid = (n_lo + n_hi) / 2
        n_lo, n_hi = mid - 40, mid + 40
    return e_lo, e_hi, n_lo, n_hi


def _cfg_box(home: LatLon, cfg: dict) -> tuple[float, float, float, float]:
    tp = cfg.get("target_patrol") or {}
    margin = float(tp.get("margin_m", 140.0))
    raw = tp.get("points") or [[80, 0], [250, 200]]
    es = [float(p[0]) for p in raw]
    ns = [float(p[1]) for p in raw]
    return min(es) - margin, max(es) + margin, min(ns) - margin, max(ns) + margin


def _tune_wander(ctrl: TargetController, cfg: dict) -> None:
    tp = cfg.get("target_patrol") or {}
    dwell = tp.get("dwell_s") or [5, 22]
    loit = tp.get("loiter_m") or [40, 240]
    ctrl._walt0 = float(tp.get("alt_min_m", 70))
    ctrl._walt1 = float(tp.get("alt_max_m", 180))
    ctrl._wdwell = (float(dwell[0]), float(dwell[1]))
    ctrl._wloiter = (float(loit[0]), float(loit[1]))


def _in_box(ctrl: TargetController, p: LatLon) -> bool:
    if ctrl._whome is None:
        return False
    e, n = en_m(ctrl._whome, p)
    return ctrl._we0 <= e <= ctrl._we1 and ctrl._wn0 <= n <= ctrl._wn1


def _set_box(ctrl: TargetController, home: LatLon, e0: float, e1: float, n0: float, n1: float) -> None:
    ctrl._whome = home
    ctrl._we0, ctrl._we1 = e0, e1
    ctrl._wn0, ctrl._wn1 = n0, n1


def arm_wander(ctrl: TargetController, home: LatLon, cfg: dict, view: dict | None = None) -> None:
    """Errance dans l'écran (view) ou bbox config. Chaque ★ tire ses WP."""
    _tune_wander(ctrl, cfg)
    ctrl.mission = "patrol"
    ctrl._wander = True
    ctrl._rng = random.Random(time.time_ns() ^ (ctrl.sysid * 0x9E3779B9))
    box = view_en(home, view) if view else _cfg_box(home, cfg)
    _set_box(ctrl, home, *box)
    roll_wander(ctrl)


def bind_view(ctrl: TargetController, home: LatLon, view: dict, cfg: dict) -> None:
    """Met à jour la zone écran. Re-tire seulement si le but sort du cadre."""
    _tune_wander(ctrl, cfg)
    _set_box(ctrl, home, *view_en(home, view))
    ctrl._wander = True
    if ctrl.mission != "patrol":
        return
    goal = ctrl.patrol_points[0] if ctrl.patrol_points else None
    if goal is None or not _in_box(ctrl, goal):
        roll_wander(ctrl)


def roll_wander(ctrl: TargetController) -> None:
    home = ctrl._whome
    if home is None:
        return
    rng = ctrl._rng
    e = rng.uniform(ctrl._we0, ctrl._we1)
    n = rng.uniform(ctrl._wn0, ctrl._wn1)
    alt = rng.uniform(ctrl._walt0, ctrl._walt1)
    ctrl.target_alt_m = alt
    span = min(abs(ctrl._we1 - ctrl._we0), abs(ctrl._wn1 - ctrl._wn0))
    lo_hi = min(ctrl._wloiter[1], max(25.0, span * 0.12))
    if ctrl.vehicle == "plane":
        lo_hi = min(lo_hi, 80.0)
    lo_lo = min(ctrl._wloiter[0], lo_hi)
    ctrl.loiter_radius_m = rng.uniform(lo_lo, lo_hi)
    ctrl._nav_key = None
    goal = offset_m(home, e, n, alt)
    ctrl.patrol_points = [goal]
    ctrl.patrol_index = 0
    ctrl.loiter_center = goal
    ctrl._wander_until = time.time() + rng.uniform(*ctrl._wdwell)
    ctrl.arrived = False


def maybe_roll_wander(ctrl: TargetController, now: float) -> None:
    if not ctrl._wander or ctrl.mission != "patrol":
        return
    due = now >= ctrl._wander_until
    empty = not ctrl.patrol_points
    if empty or due or (ctrl.arrived and now - ctrl._last_goto > 1.2):
        roll_wander(ctrl)
        ctrl._last_goto = now


def current_goal(ctrl: TargetController) -> LatLon | None:
    if ctrl.mission == "patrol" and ctrl.patrol_points:
        return ctrl.patrol_points[ctrl.patrol_index % len(ctrl.patrol_points)]
    if ctrl.mission in ("loiter", "goto") and ctrl.loiter_center:
        return ctrl.loiter_center
    return None


def _tick_land(ctrl: TargetController, relative_alt: float, link) -> None:
    if relative_alt >= 2.0 or ctrl._airborne_latched:
        if not ctrl._landing_sent:
            if ctrl.vehicle == "plane":
                link.set_mode("RTL")
            else:
                pad = ctrl.pad
                if pad:
                    link.set_position(pad.lat, pad.lon, 0)
                link.land()
            ctrl._landing_sent = True
        return
    if link.armed and not ctrl._landing_sent:
        link.disarm()
        ctrl._landing_sent = True
    reset_climb(ctrl)
    ctrl._guided = False


def tick_target(
    ctrl: TargetController,
    pos: LatLon,
    relative_alt: float,
    link,
    arrive_m: float,
    launched: bool = False,
) -> None:
    if relative_alt < 2.0:
        ctrl.phase = FlightPhase.GROUND
    elif relative_alt < ctrl.target_alt_m * 0.85:
        ctrl.phase = FlightPhase.TAKEOFF
    else:
        ctrl.phase = FlightPhase.AIRBORNE

    if not link.linked():
        return

    if ctrl.crashed:
        ctrl.phase = FlightPhase.AIRBORNE if relative_alt >= 2.5 else FlightPhase.GROUND
        return

    if ctrl.batt_rtl:
        if (link.mode or "").upper() != "RTL":
            link.set_mode("RTL")
        return

    if not launched:
        _tick_land(ctrl, relative_alt, link)
        return

    ctrl._landing_sent = False
    now = time.time()
    climbing = tick_plane_climb if ctrl.vehicle == "plane" else tick_copter_climb
    if climbing(ctrl, link, relative_alt, now):
        return
    if (link.mode or "").upper() != "GUIDED":
        link.set_guided()
        return

    maybe_roll_wander(ctrl, now)
    goal = current_goal(ctrl)
    if not goal:
        return
    ctrl.dist_to_slot_m = distance_m(pos, goal)
    near = max(arrive_m, ctrl.loiter_radius_m + 15.0) if ctrl.vehicle == "plane" else arrive_m
    ctrl.arrived = ctrl.dist_to_slot_m <= near

    if ctrl.mission in ("patrol", "loiter", "goto"):
        _push_goal(ctrl, link, goal, now)


def _push_goal(ctrl: TargetController, link, goal: LatLon, now: float) -> None:
    """DO_REPOSITION 20 Hz + CHANGE_MODE = l'avion ne part jamais."""
    key = (
        round(goal.lat, 5),
        round(goal.lon, 5),
        round(ctrl.target_alt_m, 0),
        round(ctrl.loiter_radius_m, 0),
    )
    if key == ctrl._nav_key and now - ctrl._nav_at < 2.0:
        return
    link.reposition(goal.lat, goal.lon, ctrl.target_alt_m, ctrl.loiter_radius_m)
    ctrl._nav_key = key
    ctrl._nav_at = now
