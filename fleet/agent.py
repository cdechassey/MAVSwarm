"""Agent essaim — créneau, formation et exécution mission."""
from __future__ import annotations

import math
from dataclasses import dataclass

from fleet.formation import FormationKind, normalize, offsets
from fleet.geo import LatLon, distance_m, offset_m, point_on_circle
from fleet.mesh_net import push_apart
from fleet.mission import FlightPhase, MissionKind, Objective
from fleet.speeds import plane_cruise_m_s  # apply via orch / assign


@dataclass
class AgentState:
    sysid: int
    vehicle: str  # copter | plane
    role: str = "swarm"
    mission: MissionKind | None = None
    objective_id: str | None = None
    phase: FlightPhase = FlightPhase.GROUND
    slot_index: int = 0
    group_size: int = 1
    target_alt_m: float = 50.0
    arrive_m: float = 25.0
    arrived: bool = False
    dist_to_slot_m: float = 0.0
    orbit_center: LatLon | None = None
    orbit_radius_m: float = 200.0
    orbit_angle: float = 0.0
    formation_kind: FormationKind = "circle"
    formation_e: float = 0.0
    formation_n: float = 0.0
    formation_heading: float = 0.0
    _takeoff_sent: bool = False
    _landing_sent: bool = False
    _guided: bool = False
    _airborne_latched: bool = False
    _last_takeoff_cmd: float = 0.0
    _last_nav: float = 0.0
    sim_alt_m: float = 0.0
    pad: LatLon | None = None
    # mesh : mis à jour par l'orch chaque tick
    satcom: bool = False
    mesh_reachable: bool = True
    mesh_peers: int = 0
    _sep: list | None = None
    _gw_lat: float | None = None
    _gw_lon: float | None = None
    _search_angle: float = 0.0

    def to_dict(self) -> dict:
        return {
            "sysid": self.sysid,
            "vehicle": self.vehicle,
            "role": self.role,
            "mission": self.mission,
            "objective_id": self.objective_id,
            "phase": self.phase.value,
            "arrived": self.arrived,
            "dist_to_slot_m": round(self.dist_to_slot_m, 1),
            "target_alt_m": self.target_alt_m,
            "formation": self.formation_kind,
        }


def assign_slots(
    agents: list[AgentState],
    mission: MissionKind,
    objective: Objective,
    formation: str,
    spacing_m: float,
) -> None:
    kind = normalize(formation)
    offs = offsets(len(agents), kind, spacing_m)
    for i, a in enumerate(agents):
        a.mission = mission
        a.objective_id = objective.id
        a.slot_index = i
        a.group_size = len(agents)
        a.formation_kind = kind
        if i < len(offs):
            a.formation_e, a.formation_n = offs[i]
        a.arrived = False
        if a.phase == FlightPhase.GROUND:
            a._takeoff_sent = False
            a._airborne_latched = False
        a._guided = False


def bearing_en(origin: LatLon, dest: LatLon) -> float:
    """Cap math (E/N) origine → dest — même convention que rotate_offset."""
    de = (dest.lon - origin.lon) * 111320 * math.cos(math.radians(origin.lat))
    dn = (dest.lat - origin.lat) * 111320
    return math.atan2(dn, de)


def _slot_from_anchor(anchor: LatLon, heading: float, agent: AgentState) -> LatLon:
    from fleet.formation import rotate_offset

    e, n = rotate_offset(agent.formation_e, agent.formation_n, heading)
    return offset_m(anchor, e, n, agent.target_alt_m)


def slot_position(
    agent: AgentState,
    home: LatLon,
    cfg: dict,
    target_pos: LatLon | None,
) -> LatLon:
    mission = agent.mission
    if mission == "orbit" and agent.orbit_center:
        anchor = point_on_circle(
            agent.orbit_center,
            agent.orbit_radius_m,
            agent.orbit_angle,
            agent.target_alt_m,
        )
        heading = agent.orbit_angle + math.pi / 2
        return _slot_from_anchor(anchor, heading, agent)
    if mission == "converge" and target_pos:
        heading = agent.formation_heading
        return _slot_from_anchor(target_pos, heading, agent)
    if mission == "hold":
        anchor = LatLon(home.lat, home.lon, agent.target_alt_m)
        return _slot_from_anchor(anchor, agent.formation_heading, agent)
    return home


def _mesh_commandable(agent: AgentState) -> bool:
    return bool(agent.satcom or agent.mesh_reachable)


def _search_signal(agent: AgentState, link, now: float) -> None:
    """Vole vers le dernier fix de la passerelle SAT, puis orbite de recherche."""
    alt = agent.target_alt_m
    if now - agent._last_nav < 0.25:
        return
    agent._last_nav = now
    def _goto(lat: float, lon: float) -> None:
        if agent.vehicle == "plane":
            link.reposition(lat, lon, alt, 80.0)
        else:
            link.set_position(lat, lon, alt)

    if agent._gw_lat is None or agent._gw_lon is None:
        _goto(link.lat, link.lon)
        return
    goal = LatLon(agent._gw_lat, agent._gw_lon, alt)
    here = LatLon(link.lat, link.lon, 0)
    if distance_m(here, goal) > 40.0:
        _goto(goal.lat, goal.lon)
        return
    agent._search_angle += 0.25
    radius = 60.0 + 40.0 * (0.5 + 0.5 * math.sin(agent._search_angle * 0.12))
    spot = point_on_circle(goal, radius, agent._search_angle, alt)
    _goto(spot.lat, spot.lon)


def _maybe_separate(agent: AgentState, slot: LatLon, cfg: dict) -> LatLon:
    if agent.mission == "converge" or not agent._sep:
        return slot
    min_m = float((cfg.get("mesh") or {}).get("separation_m", 15.0))
    return push_apart(slot, agent._sep, min_m)


def tick_agent(
    agent: AgentState,
    pos: LatLon,
    relative_alt: float,
    link,
    home: LatLon,
    cfg: dict,
    target_pos: LatLon | None,
    now: float,
    swarm_launched: bool = True,
) -> None:
    if relative_alt >= 2.5:
        agent._airborne_latched = True
    if not agent._airborne_latched and relative_alt < 2.0 and not agent._takeoff_sent:
        agent.phase = FlightPhase.GROUND
    elif relative_alt < agent.target_alt_m * 0.85 and not agent._airborne_latched:
        agent.phase = FlightPhase.TAKEOFF
    elif relative_alt < agent.target_alt_m * 0.85:
        agent.phase = FlightPhase.TAKEOFF
    else:
        agent.phase = FlightPhase.AIRBORNE

    if not link.linked():
        return

    # hors chemin RF vers SAT : UI ignorée ; en l'air → cherche le signal
    if not _mesh_commandable(agent):
        if relative_alt >= 2.5 or agent._airborne_latched:
            agent._airborne_latched = True
            agent.phase = FlightPhase.AIRBORNE
            if (link.mode or "").upper() != "GUIDED":
                if agent.vehicle == "copter":
                    link.set_guided()
                else:
                    link.set_mode("GUIDED")
                return
            _search_signal(agent, link, now)
        return

    if not swarm_launched:
        if relative_alt >= 2.0 or agent._airborne_latched:
            if not agent._landing_sent:
                pad = agent.pad or home
                if agent.vehicle == "plane":
                    link.set_mode("RTL")
                else:
                    link.set_position(pad.lat, pad.lon, 0)
                    link.land()
                agent._landing_sent = True
        else:
            if link.armed and not agent._landing_sent:
                link.disarm()
                agent._landing_sent = True
            agent._takeoff_sent = False
            agent._airborne_latched = False
            agent._guided = False
        return

    agent._landing_sent = False
    if relative_alt >= 2.5:
        agent._airborne_latched = True

    mode = (link.mode or "").upper()
    if agent.vehicle == "copter":
        # Arm en STABILIZE (fiable SITL), puis GUIDED + takeoff
        gps_fix = abs(getattr(link, "lat", 0) or 0) > 1e-4 and abs(getattr(link, "lon", 0) or 0) > 1e-4
        try:
            pos_ok = link.position_ok() or gps_fix
        except Exception:
            pos_ok = gps_fix
        if not link.armed:
            # après 1er takeoff : rester GUIDED + re-arm (STABILIZE annule le climb)
            if agent._takeoff_sent:
                if mode != "GUIDED":
                    link.set_guided()
                link.arm(force=True)
                return
            if mode != "STABILIZE":
                link.set_mode("STABILIZE")
                return
            if not pos_ok:
                return
            link.arm(force=True)
            return
        if mode != "GUIDED":
            link.set_guided()
            agent._guided = False
            return
        agent._guided = True
    else:
        if mode in ("INITIALISING", ""):
            return
        if relative_alt < 8.0 and mode != "TAKEOFF" and not agent._airborne_latched:
            link.set_mode("TAKEOFF")
        elif (relative_alt >= 8.0 or agent._airborne_latched) and mode != "GUIDED":
            link.set_mode("GUIDED")
        if not link.armed:
            link.arm()
            return
        agent._guided = mode == "GUIDED"

    pad = agent.pad or home
    # GPI peut flasher à 0 — une fois décollé, ne plus re-locker sur le pad
    on_pad = (not agent._airborne_latched) and relative_alt < 2.5
    if on_pad:
        if agent.vehicle == "plane":
            link.set_mode("TAKEOFF")
            return
        # NAV_TAKEOFF seul — set_position pendant TakeOff annule le climb
        if not agent._takeoff_sent or (now - agent._last_takeoff_cmd) > 12.0:
            link.takeoff(agent.target_alt_m)
            agent._last_takeoff_cmd = now
            agent._takeoff_sent = True
        return

    if not agent.mission:
        if now - agent._last_nav >= 0.2:
            agent._last_nav = now
            slot = _maybe_separate(
                agent, LatLon(pad.lat, pad.lon, agent.target_alt_m), cfg
            )
            if agent.vehicle == "plane":
                link.reposition(slot.lat, slot.lon, agent.target_alt_m, 80.0)
            else:
                link.set_position(slot.lat, slot.lon, agent.target_alt_m)
        return

    # formation_heading : figé / sync orch (pas recalculé ici — sinon créneau tourne)

    if agent.mission in ("orbit", "converge", "hold"):
        if now - agent._last_nav < 0.2:
            slot = slot_position(agent, home, cfg, target_pos)
            agent.dist_to_slot_m = distance_m(pos, slot)
            return
        agent._last_nav = now
        # orbite: avancer l'angle seulement au rythme des commandes nav (~5 Hz)
        if agent.mission == "orbit":
            agent.orbit_angle += 0.05
        slot = slot_position(agent, home, cfg, target_pos)
        agent.dist_to_slot_m = distance_m(pos, slot)
        agent.arrived = (
            relative_alt >= agent.target_alt_m * 0.7 or agent._airborne_latched
        ) and agent.dist_to_slot_m <= agent.arrive_m
        slot = _maybe_separate(agent, slot, cfg)
        if agent.vehicle == "copter":
            link.set_position(slot.lat, slot.lon, agent.target_alt_m)
        else:
            if agent.mission == "converge":
                link._cmd(178, 0, plane_cruise_m_s(cfg), -1, 0, 0, 0, 0)
            loiter = cfg["converge"]["plane_loiter_m"]
            if agent.mission == "orbit":
                loiter = max(loiter, agent.orbit_radius_m * 0.5)
            link.reposition(slot.lat, slot.lon, agent.target_alt_m, loiter)
