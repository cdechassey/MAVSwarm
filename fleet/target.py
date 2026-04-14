"""Drone-cible — patrouille, loiter, goto (copter ou plane)."""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Literal

from fleet.geo import LatLon, distance_m
from fleet.mission import FlightPhase, MissionKind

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
    _landing_sent: bool = False
    _guided: bool = False
    _airborne_latched: bool = False
    _last_goto: float = 0.0
    pad: LatLon | None = None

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
        }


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
    ctrl._takeoff_sent = False
    ctrl._airborne_latched = False
    ctrl._guided = False


def _tick_copter_air(ctrl: TargetController, relative_alt: float, link, pos_ok: bool, now: float) -> bool:
    """True si encore en phase arm/takeoff (pas prêt pour nav)."""
    mode = (link.mode or "").upper()
    if not link.armed:
        if mode != "STABILIZE":
            link.set_mode("STABILIZE")
            return True
        if not pos_ok:
            return True
        link.arm(force=True)
        return True
    if mode != "GUIDED":
        link.set_guided()
        ctrl._guided = False
        return True
    ctrl._guided = True
    if relative_alt >= 2.5:
        ctrl._airborne_latched = True
    if relative_alt < 2.5 and not ctrl._airborne_latched:
        if not ctrl._takeoff_sent or (now - ctrl._last_goto > 8.0):
            link.takeoff(ctrl.target_alt_m)
            ctrl._takeoff_sent = True
            ctrl._last_goto = now
        return True
    return False


def _tick_plane_air(ctrl: TargetController, relative_alt: float, link, now: float) -> bool:
    """True si encore en phase arm/takeoff (pas prêt pour nav)."""
    mode = (link.mode or "").upper()
    if mode in ("INITIALISING", ""):
        return True
    if relative_alt >= 8.0:
        ctrl._airborne_latched = True
    if not ctrl._airborne_latched and relative_alt < 8.0:
        if mode != "TAKEOFF":
            link.set_mode("TAKEOFF")
        if not link.armed:
            link.arm(force=True)
        ctrl._takeoff_sent = True
        return True
    if mode != "GUIDED":
        link.set_guided()
        ctrl._guided = False
        return True
    ctrl._guided = True
    return False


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

    if not launched:
        _tick_land(ctrl, relative_alt, link)
        return

    ctrl._landing_sent = False
    gps_fix = abs(getattr(link, "lat", 0) or 0) > 1e-4 and abs(getattr(link, "lon", 0) or 0) > 1e-4
    try:
        pos_ok = link.position_ok() or gps_fix
    except Exception:
        pos_ok = gps_fix
    now = time.time()

    if ctrl.vehicle == "plane":
        if _tick_plane_air(ctrl, relative_alt, link, now):
            return
    else:
        if _tick_copter_air(ctrl, relative_alt, link, pos_ok, now):
            return

    goal = current_goal(ctrl)
    if not goal:
        return
    ctrl.dist_to_slot_m = distance_m(pos, goal)
    ctrl.arrived = ctrl.dist_to_slot_m <= arrive_m

    if ctrl.mission == "patrol":
        link.reposition(goal.lat, goal.lon, ctrl.target_alt_m, ctrl.loiter_radius_m)
        if ctrl.arrived and time.time() - ctrl._last_goto > 2.0:
            ctrl.patrol_index += 1
            ctrl._last_goto = time.time()
    elif ctrl.mission in ("loiter", "goto"):
        link.reposition(goal.lat, goal.lon, ctrl.target_alt_m, ctrl.loiter_radius_m)
