"""Agent essaim — créneau, formation et exécution mission."""
from __future__ import annotations

import math
from dataclasses import dataclass

from fleet.formation import FormationKind, normalize, offsets
from fleet.geo import LatLon, distance_m, offset_m, point_on_circle
from fleet.pursue import GROUND_SYSID, TargetFix, configure_intercept
from fleet.mesh_net import SAT_MESH, push_apart
from fleet.mission import FlightPhase, MissionKind, Objective
from fleet.speeds import converge_speed, plane_cruise_m_s
from fleet.takeoff import reset_climb, tick_copter_climb, tick_plane_climb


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
    _climb_ref_alt: float = 0.0
    _last_nav: float = 0.0
    sim_alt_m: float = 0.0
    pad: LatLon | None = None
    # mesh : mis à jour par l'orch chaque tick
    satcom: bool = False
    mesh_reachable: bool = True
    mesh_peers: int = 0
    mesh_id: int = SAT_MESH
    parent_mesh_id: int = SAT_MESH
    mesh_relay: bool = False
    mind_rule: str = ""
    _rf: list | None = None
    _sep: list | None = None
    _gw_lat: float | None = None
    _gw_lon: float | None = None
    _search_angle: float = 0.0
    crashed: bool = False
    _crash_cmd: float = 0.0
    ground_id: str | None = None
    engage_sysid: int | None = None
    batt_pct: float = 100.0
    batt_rtl: bool = False
    _last_spd: float = 0.0
    _follow_sysid: int = 0
    rtl_hold: bool = False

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
            "crashed": self.crashed,
            "ground_id": self.ground_id,
            "engage_sysid": self.engage_sysid,
            "mesh_id": self.mesh_id,
            "mesh_relay": self.mesh_relay,
            "mind_rule": self.mind_rule,
            "batt_pct": round(self.batt_pct, 1),
            "batt_rtl": self.batt_rtl,
            "rtl_hold": self.rtl_hold,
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
        a.ground_id = None
        a.engage_sysid = None
        a.mesh_id = SAT_MESH
        a.parent_mesh_id = SAT_MESH
        a.mesh_relay = False
        a.mind_rule = ""
        a._follow_sysid = 0
        if a.phase == FlightPhase.GROUND:
            reset_climb(a)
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
        return LatLon(target_pos.lat, target_pos.lon, target_pos.alt_m)
    if mission == "hold":
        anchor = LatLon(home.lat, home.lon, agent.target_alt_m)
        return _slot_from_anchor(anchor, agent.formation_heading, agent)
    return home


def _mesh_commandable(agent: AgentState) -> bool:
    if agent.satcom or agent.mesh_reachable:
        return True
    return agent.mesh_id != SAT_MESH and agent.mission is not None


def _has_target(agent: AgentState) -> bool:
    return bool(agent.ground_id or agent.engage_sysid)


def _lost_swarm(agent: AgentState) -> bool:
    return not agent.satcom and not agent.mesh_reachable


def _rtl_no_land(agent: AgentState, link, home: LatLon, now: float) -> None:
    """Retour pad à l'altitude de croisière. Pas de LAND — réalloc dès le mesh."""
    agent.rtl_hold = True
    mode = (link.mode or "").upper()
    if agent.vehicle == "copter":
        if mode != "GUIDED":
            agent._follow_sysid = 0
            link.set_guided()
            return
    elif mode != "GUIDED":
        link.set_mode("GUIDED")
        return
    if now - agent._last_nav < 0.25:
        return
    agent._last_nav = now
    pad = agent.pad or home
    alt = agent.target_alt_m
    if agent.vehicle == "plane":
        link.reposition(pad.lat, pad.lon, alt, 80.0)
    else:
        link.set_position(pad.lat, pad.lon, alt)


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
    target_fix: TargetFix | None = None,
) -> None:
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

    if agent.crashed:
        agent.phase = FlightPhase.AIRBORNE if relative_alt >= 2.5 else FlightPhase.GROUND
        return

    if agent.batt_rtl:
        agent.phase = FlightPhase.AIRBORNE if relative_alt >= 2.5 or agent._airborne_latched else FlightPhase.GROUND
        if (link.mode or "").upper() != "RTL":
            link.set_mode("RTL", min_period_s=1.0)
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
            reset_climb(agent)
            agent._guided = False
        return

    agent._landing_sent = False
    if agent.vehicle == "copter":
        if tick_copter_climb(agent, link, relative_alt, now):
            return
    elif tick_plane_climb(agent, link, relative_alt, now):
        return

    # hors swarm + plus de cible → RTL sans atterrir ; mesh revient → mind réalloue
    if _lost_swarm(agent) and not _has_target(agent):
        _rtl_no_land(agent, link, home, now)
        return
    if agent.rtl_hold:
        agent.rtl_hold = False

    # hors chemin RF vers SAT : mission ignorée ; en l'air → cherche le signal
    if not _mesh_commandable(agent) and not _has_target(agent):
        if (link.mode or "").upper() != "GUIDED":
            if agent.vehicle == "copter":
                link.set_guided()
            else:
                link.set_mode("GUIDED")
            return
        _search_signal(agent, link, now)
        return

    mode = (link.mode or "").upper()
    if agent.vehicle == "copter":
        # FOLLOW seulement après la montée : avant, il fige le quad à quelques mètres.
        if agent.mission == "converge":
            mind_on = bool((cfg.get("mind") or {}).get("enabled", True))
            if mind_on:
                want = GROUND_SYSID if agent.ground_id else (agent.engage_sysid or 255)
            else:
                want = 255
            if agent._follow_sysid != want:
                configure_intercept(link, want)
                agent._follow_sysid = want
            if mode != "FOLLOW":
                link.set_mode("FOLLOW")
                agent._guided = False
                return
        elif mode != "GUIDED":
            agent._follow_sysid = 0
            link.set_guided()
            agent._guided = False
            return
        else:
            agent._guided = True
    elif mode != "GUIDED":
        link.set_mode("GUIDED")
        return
    else:
        agent._guided = True

    pad = agent.pad or home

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
        if (
            agent.vehicle == "copter"
            and agent.mission == "converge"
            and agent._airborne_latched
        ):
            # ArduPilot FOLLOW tient la cible. Pas de set_position ici.
            if target_fix is not None:
                ref = LatLon(target_fix.lat, target_fix.lon, target_fix.rel_alt_m)
                agent.dist_to_slot_m = distance_m(pos, ref)
                hit = float((cfg.get("converge") or {}).get("hit_m", agent.arrive_m))
                agent.arrived = agent.dist_to_slot_m <= hit
            if now - agent._last_spd >= 1.0:
                agent._last_spd = now
                converge_speed(link, agent.vehicle, cfg)
            return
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
        if agent.mission == "converge" and now - agent._last_spd >= 1.0:
            agent._last_spd = now
            converge_speed(link, agent.vehicle, cfg)
        if agent.vehicle == "copter":
            link.set_position(slot.lat, slot.lon, agent.target_alt_m)
        else:
            if agent.mission == "converge":
                link._cmd(178, 0, plane_cruise_m_s(cfg), -1, 0, 0, 0, 0)
            loiter = cfg["converge"]["plane_loiter_m"]
            if agent.mission == "orbit":
                loiter = max(loiter, agent.orbit_radius_m * 0.5)
            link.reposition(slot.lat, slot.lon, agent.target_alt_m, loiter)
