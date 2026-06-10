"""Orchestrateur — MAVLink, missions, HTTP/SSE."""
from __future__ import annotations

import json
import logging
import math
import os
import queue
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import yaml

from fleet.agent import AgentState, assign_slots, bearing_en, slot_position, tick_agent
from fleet.ai import interpret_phrase
from fleet.geo import LatLon, distance_m, offset_m
from fleet.link import MavlinkLink
from fleet.mission import (
    FlightPhase,
    Geometry,
    Objective,
    ObjectiveState,
    new_objective_id,
    update_objective_state,
    validate_assign,
    validate_target,
)
from fleet.link_status import mavlink_ui
from fleet.fleet_spec import (
    FleetMember,
    load_members,
    next_instance,
    next_sysid,
    save_members,
    sync_config_counts,
)
from fleet.mesh import mesh_from_cfg
from fleet.mesh_net import horiz_m, reachable, rf_neighbors
from fleet.sitl_layout import mavlink_tcp_port, members_sorted, pad_home
from fleet.speeds import apply_vehicle_speeds
from fleet.target import TargetController, tick_target

log = logging.getLogger(__name__)
ROOT = Path(__file__).resolve().parents[1]


class FleetOrchestrator:
    def __init__(self, cfg: dict, mock: bool = False):
        self.cfg = cfg
        self.mock = mock
        self.home = LatLon(cfg["home"]["lat"], cfg["home"]["lon"], cfg["home"]["alt_m"])
        self.objectives: list[Objective] = []
        self.agents: dict[int, AgentState] = {}
        self.targets: dict[int, TargetController] = {}
        self.links: dict[int, MavlinkLink] = {}
        self._mock_pos: dict[int, LatLon] = {}
        self._lock = threading.Lock()
        self._sse_clients: list[Any] = []
        self._sim_start = time.time()
        self._last_tick = time.time()
        self.realtime_ratio = 1.0
        self._reconnect_at: dict[int, float] = {}
        self.swarm_launched = False
        self.target_launched = False
        self._target_mesh_off_at: dict[int, float] = {}
        self._rf_links: list[dict] = []
        self._speed_at: dict[int, float] = {}
        self.members: list[FleetMember] = load_members(cfg)
        sync_config_counts(self.cfg, self.members)
        self._sitl_pids: dict[int, int] = {}
        self._spawn_q: queue.Queue[tuple[FleetMember, str]] = queue.Queue()
        self._spawn_pending: set[int] = set()
        self._reconnect_rr = 0
        self._poll_rr = 0
        self._sitl_up_cache = 0
        self._sitl_up_at = 0.0
        self._sitl_counting = False
        self.mesh = mesh_from_cfg(cfg)
        if not mock and self.mesh.enabled:
            self.mesh.start()
        if not mock:
            threading.Thread(target=self._spawn_worker, daemon=True, name="sitl-spawn").start()
        self._build_fleet()

    @property
    def target(self) -> TargetController | None:
        """Cible primaire (plus petit sysid) — converge / UI rétrocompat."""
        if not self.targets:
            return None
        return self.targets[min(self.targets)]

    def _build_fleet(self) -> None:
        alt_base_c = self.cfg["orbit"]["copter_alt_base_m"]
        alt_base_p = self.cfg["orbit"]["plane_alt_base_m"]
        alt_step = self.cfg["orbit"]["alt_step_m"]
        copter_i = 0
        tgt_i = 0
        self.agents.clear()
        self.links.clear()
        self._mock_pos.clear()
        self.targets.clear()

        for member in members_sorted(self.members):
            sid = member.sysid
            port = mavlink_tcp_port(member.instance, self.cfg)
            self.links[sid] = MavlinkLink(sid, port, member.vehicle, transport="tcp")
            pad = pad_home(self.home, member.instance, self.cfg)
            if member.role == "target":
                tgt_alt = alt_base_p if member.vehicle == "plane" else alt_base_c + 5
                loiter_r = float(
                    self.cfg["converge"]["plane_loiter_m"]
                    if member.vehicle == "plane"
                    else 100
                )
                ctrl = TargetController(
                    sysid=sid,
                    vehicle=member.vehicle,  # type: ignore[arg-type]
                    target_alt_m=tgt_alt,
                    loiter_radius_m=loiter_r,
                    pad=pad,
                )
                # décaler la patrouille par cible (est) pour ne pas se superposer
                shift_e = tgt_i * 400.0
                pts = []
                for e, n in self.cfg["target_patrol"]["points"]:
                    pts.append(offset_m(self.home, e + shift_e, n, ctrl.target_alt_m))
                ctrl.patrol_points = pts
                self.targets[sid] = ctrl
                self._mock_pos[sid] = pad
                tgt_i += 1
            elif member.vehicle == "copter":
                self.agents[sid] = AgentState(
                    sid,
                    "copter",
                    target_alt_m=alt_base_c + copter_i * alt_step,
                    arrive_m=self.cfg["converge"]["arrive_m"],
                    pad=pad,
                )
                self._mock_pos[sid] = pad
                copter_i += 1
            else:
                self.agents[sid] = AgentState(
                    sid,
                    "plane",
                    target_alt_m=alt_base_p,
                    arrive_m=self.cfg["converge"]["arrive_m"],
                    pad=pad,
                )
                self._mock_pos[sid] = pad

    def _enqueue_spawn(self, members: list[FleetMember], vehicle: str = "") -> int:
        n = 0
        for member in members:
            if member.instance in self._spawn_pending:
                continue
            self._spawn_pending.add(member.instance)
            self._spawn_q.put((member, vehicle or member.vehicle))
            n += 1
        return n

    def _spawn_worker(self) -> None:
        from sitl.vehicle import spawn_vehicle, port_listening

        delay = float(self.cfg["sitl"].get("spawn_delay_s", 0.35))
        while True:
            member, vehicle = self._spawn_q.get()
            try:
                port = mavlink_tcp_port(member.instance, self.cfg)
                if not port_listening(port):
                    pid = spawn_vehicle(
                        self.cfg, vehicle, member.instance, member.sysid, role=member.role
                    )
                    with self._lock:
                        self._sitl_pids[member.sysid] = pid
                    for _ in range(40):
                        if port_listening(port):
                            break
                        time.sleep(0.1)
                link = self.links.get(member.sysid)
                if link:
                    link.ensure_connected(timeout=0)
            except Exception as e:
                log.error("SITL sysid %s instance %s: %s", member.sysid, member.instance, e)
            finally:
                self._spawn_pending.discard(member.instance)
                self._spawn_q.task_done()
                time.sleep(delay)

    def queue_spawn_missing(self) -> dict[str, int]:
        if self.mock:
            return {"queued": 0, "sitl_up": 0, "total": len(self.members)}
        from sitl.vehicle import listening_tcp_ports

        members = members_sorted(self.members)
        listen = listening_tcp_ports()
        sitl_up = 0
        missing: list[FleetMember] = []
        for member in members:
            port = mavlink_tcp_port(member.instance, self.cfg)
            if port in listen:
                sitl_up += 1
            elif member.instance not in self._spawn_pending:
                missing.append(member)
        queued = self._enqueue_spawn(missing)
        if queued:
            log.info("SITL file: +%s (ports ok %s/%s)", queued, sitl_up, len(members))
        return {"queued": queued, "sitl_up": sitl_up, "total": len(members)}

    def _count_sitl_up(self) -> int:
        from sitl.vehicle import listening_tcp_ports

        listen = listening_tcp_ports()
        return sum(1 for m in self.members if mavlink_tcp_port(m.instance, self.cfg) in listen)

    def _refresh_sitl_cache(self) -> None:
        if self._sitl_counting:
            return
        self._sitl_counting = True

        def run() -> None:
            try:
                n = self._count_sitl_up()
                with self._lock:
                    self._sitl_up_cache = n
                    self._sitl_up_at = time.time()
            finally:
                self._sitl_counting = False

        threading.Thread(target=run, daemon=True, name="sitl-count").start()

    def _mavlink_reconnect_batch(self, now: float, limit: int = 10) -> None:
        """Rétablit sockets mortes / HB zombie — jamais wait_heartbeat (bloque le tick)."""
        links = list(self.links.values())
        n = len(links)
        if not n:
            return
        tried = 0
        step = 0
        while tried < limit and step < n:
            link = links[(self._reconnect_rr + step) % n]
            step += 1
            if now < self._reconnect_at.get(link.sysid, 0):
                continue
            if link.linked():
                continue
            # TCP up, en attente 1er HB : patience 12s puis reopen
            if link.socket_alive() and not link.last_heartbeat:
                waited = now - (link._connected_at or now)
                if waited < 12.0:
                    continue
                link.reset_for_sitl_restart()
            elif link.socket_alive() and link.hb_age_s() >= 30.0:
                # half-open : reopen
                link.reset_for_sitl_restart()
            elif link.socket_alive():
                continue
            self._reconnect_at[link.sysid] = now + 8.0
            link.connect(timeout=0)
            tried += 1
        self._reconnect_rr = (self._reconnect_rr + max(step, 1)) % n

    def _register_swarm_member(self, member: FleetMember) -> None:
        sid = member.sysid
        port = mavlink_tcp_port(member.instance, self.cfg)
        self.links[sid] = MavlinkLink(sid, port, member.vehicle, transport="tcp")
        alt_base_c = self.cfg["orbit"]["copter_alt_base_m"]
        alt_base_p = self.cfg["orbit"]["plane_alt_base_m"]
        alt_step = self.cfg["orbit"]["alt_step_m"]
        copter_i = sum(1 for a in self.agents.values() if a.vehicle == "copter")
        pad = pad_home(self.home, member.instance, self.cfg)
        if member.vehicle == "copter":
            self.agents[sid] = AgentState(
                sid,
                "copter",
                target_alt_m=alt_base_c + copter_i * alt_step,
                arrive_m=self.cfg["converge"]["arrive_m"],
                pad=pad,
            )
        else:
            self.agents[sid] = AgentState(
                sid,
                "plane",
                target_alt_m=alt_base_p,
                arrive_m=self.cfg["converge"]["arrive_m"],
                pad=pad,
            )
        self._mock_pos[sid] = pad

    def _assign_new_to_active_objectives(self, new_sysids: list[int]) -> None:
        swarm_kinds = ("orbit", "converge", "hold")
        for obj in self.objectives:
            if obj.state in (ObjectiveState.INTERRUPTED, ObjectiveState.REACHED):
                continue
            if obj.kind not in swarm_kinds:
                continue
            for sid in new_sysids:
                if sid not in obj.assigned_sysids:
                    obj.assigned_sysids.append(sid)
            formation = obj.geometry.formation or self.cfg.get("formation", {}).get("default", "circle")
            spacing = float(obj.geometry.spacing_m or self.cfg.get("formation", {}).get("spacing_m", 35))
            agents = [self.agents[s] for s in obj.assigned_sysids if s in self.agents]
            assign_slots(agents, obj.kind, obj, formation, spacing)
            if obj.geometry.center:
                c = LatLon(obj.geometry.center["lat"], obj.geometry.center["lon"], self.home.alt_m)
            else:
                c = self.home
            for a in agents:
                if obj.kind == "orbit":
                    a.orbit_center = c
                    a.orbit_radius_m = obj.geometry.radius_m

    def add_drones(self, vehicle: str, count: int = 1) -> dict[str, Any]:
        if vehicle not in ("copter", "plane"):
            raise ValueError("vehicle copter ou plane")
        count = int(count)
        if count < 1 or count > 50:
            raise ValueError("count entre 1 et 50")
        max_v = int(self.cfg.get("fleet", {}).get("max_vehicles", 100))
        if len(self.agents) + count > max_v:
            raise ValueError(f"plafond essaim {max_v}")
        tid = int(self.cfg["target_sysid"])
        added: list[int] = []
        to_spawn: list[FleetMember] = []
        with self._lock:
            for _ in range(count):
                member = FleetMember(
                    next_sysid(self.members, tid),
                    next_instance(self.members),
                    vehicle,
                    "swarm",
                )
                self.members.append(member)
                self._register_swarm_member(member)
                to_spawn.append(member)
                added.append(member.sysid)
            sync_config_counts(self.cfg, self.members)
            self._assign_new_to_active_objectives(added)
            save_members(self.members)
        spawn_queued = 0
        if not self.mock and to_spawn:
            spawn_queued = self._enqueue_spawn(to_spawn, vehicle)
        log.info("effectif +%s %s → sysids %s", count, vehicle, added)
        return {
            "added": added,
            "copters": int(self.cfg["copters"]),
            "planes": int(self.cfg["planes"]),
            "swarm": len(self.agents),
            "spawn_queued": spawn_queued,
        }

    def connect_all(self) -> None:
        if self.mock:
            return
        for link in self.links.values():
            if link.transport == "tcp":
                log.info("sysid %s MAVLink tcp:%s (après SITL)", link.sysid, link.port)
            else:
                link.bind()
                log.info("sysid %s MAVLink %s %s", link.sysid, link.transport, link.port)

    def _default_objectives(self) -> None:
        orbit = Objective(
            new_objective_id(),
            "Orbite initiale",
            "orbit",
            Geometry(center={"lat": self.home.lat, "lon": self.home.lon}, radius_m=self.cfg["orbit"]["default_radius_m"]),
            assigned_sysids=list(self.agents.keys()),
            state=ObjectiveState.ASSIGNED,
        )
        self.objectives.append(orbit)
        agents = list(self.agents.values())
        spacing = float(self.cfg.get("formation", {}).get("spacing_m", 35))
        assign_slots(agents, "orbit", orbit, self.cfg.get("formation", {}).get("default", "circle"), spacing)
        for a in agents:
            a.orbit_center = self.home
            a.orbit_radius_m = orbit.geometry.radius_m
            a.orbit_angle = 0.0

        for ctrl in self.targets.values():
            patrol_pts = [{"lat": p.lat, "lon": p.lon} for p in ctrl.patrol_points]
            tgt_obj = Objective(
                new_objective_id(),
                f"Patrouille cible {ctrl.sysid}",
                "patrol",
                Geometry(points=patrol_pts, radius_m=100),
                assigned_sysids=[ctrl.sysid],
                state=ObjectiveState.ASSIGNED,
            )
            self.objectives.append(tgt_obj)
            ctrl.objective_id = tgt_obj.id
            ctrl.mission = "patrol"

    def reconnect_mavlink(self) -> dict[str, int]:
        if self.mock:
            return {"queued": 0, "sitl_up": 0, "total": len(self.members)}
        # hors _lock : connect/wait_heartbeat ne doit pas bloquer tick/HTTP
        self._reconnect_mavlink_unlocked()
        return {"queued": 0, "sitl_up": self._sitl_up_cache, "total": len(self.members)}

    def _reconnect_mavlink_unlocked(self) -> None:
        """Attache / répare. HB zombie (>30s) → reopen. Pas de wait_heartbeat long."""
        now = time.time()
        links = list(self.links.values())
        for i, link in enumerate(links):
            fresh = link.linked()
            if fresh:
                try:
                    link._request_streams(force=True)
                except Exception:
                    pass
                self._reconnect_at[link.sysid] = now + 30.0
                continue
            # mort ou HB périmé : coupe + reconnect non-bloquant
            link.reset_for_sitl_restart()
            self._reconnect_at[link.sysid] = now + 0.05 * i
        for link in links:
            if link.linked():
                continue
            if time.time() < self._reconnect_at.get(link.sysid, 0):
                continue
            link.connect(timeout=0)
            self._reconnect_at[link.sysid] = time.time() + 1.5

    def command_swarm(self, action: str, sysids: list[int] | None = None) -> None:
        if action not in ("takeoff", "land"):
            raise ValueError("action takeoff ou land")
        with self._lock:
            self._command_swarm_unlocked(action, sysids)

    def _command_swarm_unlocked(self, action: str, sysids: list[int] | None = None) -> None:
        """sysids=None → tout l'essaim (pas la cible). Sinon filtre agents + cible."""
        ids = set(int(x) for x in sysids) if sysids is not None else None
        takeoff = action == "takeoff"
        if ids is None:
            self.swarm_launched = takeoff
        else:
            swarm_ids = ids & set(self.agents.keys())
            if swarm_ids:
                # sélection partielle : bascule globale seulement si tout l'essaim
                if swarm_ids >= set(self.agents.keys()):
                    self.swarm_launched = takeoff
                elif takeoff:
                    self.swarm_launched = True
        for agent in self.agents.values():
            if ids is not None and agent.sysid not in ids:
                continue
            if not (agent.satcom or agent.mesh_reachable):
                continue
            if takeoff:
                agent._takeoff_sent = False
                agent._landing_sent = False
                agent.sim_alt_m = 0.0
            else:
                agent._landing_sent = False
                agent.sim_alt_m = 0.0
        # cibles seulement si listées dans sysids
        hit_tgt = False
        for tid, ctrl in self.targets.items():
            if ids is None or tid not in ids:
                continue
            hit_tgt = True
            if takeoff:
                ctrl._takeoff_sent = False
                ctrl._landing_sent = False
                ctrl._airborne_latched = False
                link = self.links.get(tid)
                if link and not link.armed:
                    link.clear_arm_desync()
            else:
                ctrl._landing_sent = False
        if hit_tgt:
            self.target_launched = takeoff

    def resolve_selection(self, sel: dict) -> list[int]:
        kind = sel["kind"]
        if kind == "all":
            return list(self.agents.keys())
        if kind == "quads":
            return [s for s, a in self.agents.items() if a.vehicle == "copter"]
        if kind == "planes":
            return [s for s, a in self.agents.items() if a.vehicle == "plane"]
        return [int(x) for x in sel.get("ids", []) if int(x) in self.agents]

    def apply_assign(self, body: dict) -> Objective:
        with self._lock:
            return self._apply_assign_unlocked(body)

    def _apply_assign_unlocked(self, body: dict) -> Objective:
        v = validate_assign(body)
        sysids = [s for s in self.resolve_selection(v["selection"]) if self._commandable(s)]
        if not sysids:
            raise ValueError("sélection vide ou hors réseau mesh")
        mission = v["mission"]
        geom = v["geometry"]
        center = geom.get("center")
        if center:
            c = LatLon(center["lat"], center["lon"], self.home.alt_m)
        else:
            c = self.home
        radius = float(geom.get("radius_m", self.cfg["orbit"]["default_radius_m"]))

        for obj in self.objectives:
            if obj.state not in (ObjectiveState.INTERRUPTED, ObjectiveState.REACHED) and set(obj.assigned_sysids) & set(
                sysids
            ):
                obj.state = ObjectiveState.INTERRUPTED

        formation = str(geom.get("formation", self.cfg.get("formation", {}).get("default", "circle")))
        spacing = float(geom.get("spacing_m", self.cfg.get("formation", {}).get("spacing_m", 35)))
        objective = Objective(
            new_objective_id(),
            v["name"],
            mission,
            Geometry(
                center={"lat": c.lat, "lon": c.lon},
                radius_m=radius,
                formation=formation,
                spacing_m=spacing,
            ),
            assigned_sysids=sysids,
            state=ObjectiveState.ASSIGNED,
        )
        self.objectives.append(objective)
        agents = [self.agents[s] for s in sysids]
        assign_slots(agents, mission, objective, formation, spacing)
        converge_h = None
        if mission == "converge":
            # cap partagé home → cible (évite créneau qui tourne par drone)
            dest = None
            if self.target and self.target.sysid in self.links:
                tl = self.links[self.target.sysid]
                if abs(tl.lat) > 1e-4:
                    dest = LatLon(tl.lat, tl.lon, 0)
            if dest is None and c is not None:
                dest = c
            if dest is not None:
                converge_h = bearing_en(self.home, dest)
        for a in agents:
            if mission == "orbit":
                a.orbit_center = c
                a.orbit_radius_m = radius
            elif mission == "hold":
                a.orbit_center = c
            if mission == "converge":
                if converge_h is not None:
                    a.formation_heading = converge_h
                # forcer re-push vitesses max au prochain tick
                self._speed_at[a.sysid] = 0.0
                if not self.mock and a.sysid in self.links:
                    link = self.links[a.sysid]
                    if link.linked() and (a._airborne_latched or link.relative_alt_m >= 5.0):
                        try:
                            apply_vehicle_speeds(link, a.vehicle, self.cfg)
                        except Exception:
                            pass
        if not self.swarm_launched:
            self._command_swarm_unlocked("takeoff")
        return objective

    def apply_target(self, body: dict) -> Objective:
        with self._lock:
            return self._apply_target_unlocked(body)

    def _apply_target_unlocked(self, body: dict) -> Objective:
        v = validate_target(body)
        if not self.target:
            raise ValueError("pas de cible")
        mission = v["mission"]
        geom = v["geometry"]
        self.target.mission = mission
        if self.target.phase == FlightPhase.GROUND:
            self.target._takeoff_sent = False
        self.target._guided = False
        # guider = autoriser le vol cible
        self.target_launched = True

        if mission == "patrol":
            pts = [LatLon(p["lat"], p["lon"], self.target.target_alt_m) for p in geom["points"]]
            self.target.patrol_points = pts
            self.target.patrol_index = 0
        else:
            center = geom.get("center") or (geom.get("points") or [{}])[0]
            self.target.loiter_center = LatLon(center["lat"], center["lon"], self.target.target_alt_m)
            self.target.loiter_radius_m = float(geom.get("radius_m", 100))

        for obj in self.objectives:
            if self.target.sysid in obj.assigned_sysids and obj.state not in (
                ObjectiveState.INTERRUPTED,
                ObjectiveState.REACHED,
            ):
                obj.state = ObjectiveState.INTERRUPTED

        objective = Objective(
            new_objective_id(),
            v["name"],
            mission,
            Geometry(
                center=geom.get("center"),
                points=geom.get("points", []),
                radius_m=float(geom.get("radius_m", 100)),
            ),
            assigned_sysids=[self.target.sysid],
            state=ObjectiveState.ASSIGNED,
        )
        self.objectives.append(objective)
        self.target.objective_id = objective.id
        return objective

    def _mock_motion(self) -> None:
        if not self.swarm_launched:
            for sid, agent in self.agents.items():
                self._mock_pos[sid] = agent.pad or self.home
                agent.phase = __import__("fleet.mission", fromlist=["FlightPhase"]).FlightPhase.GROUND
            for tid, ctrl in self.targets.items():
                self._mock_pos[tid] = ctrl.pad or self.home
            return
        t = time.time() - self._sim_start
        for sid, agent in self.agents.items():
            pos = self._mock_pos[sid]
            tp = self._mock_pos[self.target.sysid] if self.target else None
            if agent.mission == "orbit" and agent.orbit_center:
                agent.orbit_angle += 0.02
                slot = slot_position(agent, self.home, self.cfg, tp)
                self._mock_pos[sid] = slot
                agent.dist_to_slot_m = 0
                agent.arrived = True
                agent.phase = __import__("fleet.mission", fromlist=["FlightPhase"]).FlightPhase.AIRBORNE
            elif agent.mission == "converge" and tp:
                slot = slot_position(agent, self.home, self.cfg, tp)
                self._mock_pos[sid] = LatLon(
                    pos.lat + (slot.lat - pos.lat) * 0.05,
                    pos.lon + (slot.lon - pos.lon) * 0.05,
                    agent.target_alt_m,
                )
                agent.dist_to_slot_m = distance_m(self._mock_pos[sid], slot)
                agent.arrived = agent.dist_to_slot_m < self.cfg["converge"]["arrive_m"]
            else:
                self._mock_pos[sid] = LatLon(pos.lat, pos.lon, agent.target_alt_m)
        for tid, ctrl in self.targets.items():
            pts = ctrl.patrol_points
            if pts:
                idx = int(t / 8) % len(pts)
                ctrl.patrol_index = idx
                self._mock_pos[tid] = pts[idx]

    def _commandable(self, sid: int) -> bool:
        agent = self.agents.get(sid)
        if agent is None:
            return False
        return bool(agent.satcom or agent.mesh_reachable)

    def _apply_mesh_radio(self) -> None:
        """Portée RF, chemin jusqu'à la passerelle SAT, voisins pour la séparation."""
        mesh_cfg = self.cfg.get("mesh") or {}
        range_m = float(mesh_cfg.get("range_m", 200.0))
        gw = int(mesh_cfg.get("gateway_sysid", 1))
        pos: dict[int, tuple[float, float]] = {}
        for sid in self.agents:
            if self.mock:
                p = self._mock_pos.get(sid)
                if p is None:
                    continue
                lat, lon = p.lat, p.lon
            else:
                link = self.links.get(sid)
                if not link or abs(link.lat) < 1e-4:
                    continue
                lat, lon = link.lat, link.lon
            pos[sid] = (lat, lon)
        nbrs = rf_neighbors(pos, range_m) if pos else {}
        reach = reachable(gw, nbrs) if gw in pos else set(self.agents)
        edges: list[dict] = []
        seen: set[tuple[int, int]] = set()
        for a, nlist in nbrs.items():
            for b in nlist:
                key = (a, b) if a < b else (b, a)
                if key in seen or key[0] == key[1]:
                    continue
                seen.add(key)
                edges.append(
                    {
                        "a": key[0],
                        "b": key[1],
                        "pkts": 1,
                        "bytes": 0,
                        "kind": "mesh",
                        "age_ms": 0,
                        "dist_m": round(horiz_m(pos[key[0]], pos[key[1]]), 1),
                    }
                )
        self._rf_links = edges
        gw_ll = pos.get(gw)
        for sid, agent in self.agents.items():
            agent.satcom = sid == gw
            if sid not in pos:
                agent.mesh_reachable = True
                agent.mesh_peers = 0
                agent._sep = []
                continue
            agent.mesh_peers = len(nbrs.get(sid, []))
            agent.mesh_reachable = sid in reach or agent.satcom
            agent._sep = [LatLon(pos[n][0], pos[n][1], 0) for n in nbrs.get(sid, [])]
            if agent.mesh_reachable and gw_ll is not None:
                agent._gw_lat, agent._gw_lon = gw_ll

    def _sync_converge_headings(self, target_pos: LatLon) -> None:
        """Un cap partagé centroid→cible pour toute la formation converge."""
        by_obj: dict[str, list[AgentState]] = {}
        for agent in self.agents.values():
            if agent.mission != "converge" or not agent.objective_id:
                continue
            by_obj.setdefault(agent.objective_id, []).append(agent)
        for agents in by_obj.values():
            lats: list[float] = []
            lons: list[float] = []
            for a in agents:
                if self.mock:
                    p = self._mock_pos.get(a.sysid)
                    if p is None:
                        continue
                    lat, lon = p.lat, p.lon
                else:
                    link = self.links.get(a.sysid)
                    if not link or abs(link.lat) < 1e-4:
                        continue
                    lat, lon = link.lat, link.lon
                lats.append(lat)
                lons.append(lon)
            origin = (
                LatLon(sum(lats) / len(lats), sum(lons) / len(lons), 0)
                if lats
                else self.home
            )
            h = bearing_en(origin, target_pos)
            for a in agents:
                a.formation_heading = h

    def _kinematic_fallback(self, sid: int, agent: AgentState, target_pos: LatLon | None, dt: float) -> None:
        """Si le SITL n'élève pas l'altitude, simuler montée + déplacement vers le slot (carte / 3D)."""
        if link := self.links.get(sid):
            if link.relative_alt_m >= 2.0:
                agent.sim_alt_m = link.relative_alt_m
                agent._airborne_latched = True
                return
            if agent._airborne_latched:
                # GPI flash : ne pas écraser avec une fausse montée depuis 0
                return
        climb = 8.0 if agent.vehicle == "plane" else 5.0
        agent.sim_alt_m = min(agent.target_alt_m, agent.sim_alt_m + climb * dt)
        if agent.mission == "orbit":
            agent.orbit_angle += 0.04
        slot = slot_position(agent, self.home, self.cfg, target_pos)
        mp = self._mock_pos.get(sid) or agent.pad or self.home
        a = min(1.0, 0.12 if agent.vehicle == "copter" else 0.06)
        self._mock_pos[sid] = LatLon(
            mp.lat + (slot.lat - mp.lat) * a,
            mp.lon + (slot.lon - mp.lon) * a,
            agent.sim_alt_m,
        )
        agent.dist_to_slot_m = distance_m(self._mock_pos[sid], slot)
        agent.arrived = agent.dist_to_slot_m <= agent.arrive_m
        if agent.sim_alt_m >= agent.target_alt_m * 0.85:
            agent.phase = __import__("fleet.mission", fromlist=["FlightPhase"]).FlightPhase.AIRBORNE

    def tick(self) -> None:
        now = time.time()
        dt = now - self._last_tick
        if dt > 0:
            self.realtime_ratio = min(10.0, 0.05 / dt) if dt > 0.2 else 1.0
        self._last_tick = now

        if self.mock:
            self._mock_motion()
        else:
            if now - self._sitl_up_at >= 8.0:
                self._refresh_sitl_cache()
            # sockets mortes seulement (pas de close prophylactique)
            self._mavlink_reconnect_batch(now, limit=6)
            links = list(self.links.values())
            n = len(links)
            if n:
                # ≤40: poll tous chaque tick — HB ne vieillit jamais par starvation
                batch = n if n <= 40 else min(n, 40)
                start = self._poll_rr
                for i in range(batch):
                    links[(start + i) % n].poll()
                self._poll_rr = (start + batch) % n

        target_pos = None
        if self.target:
            tp = self._mock_pos[self.target.sysid] if self.mock else LatLon(
                self.links[self.target.sysid].lat,
                self.links[self.target.sysid].lon,
                self.links[self.target.sysid].relative_alt_m,
            )
            target_pos = tp

        if target_pos is not None:
            self._sync_converge_headings(target_pos)

        self._apply_mesh_radio()

        for sid, agent in self.agents.items():
            if self.mock:
                pos = self._mock_pos[sid]
                rel = agent.target_alt_m if self.swarm_launched and agent.phase.value != "ground" else 0
            else:
                link = self.links[sid]
                # vitesses après décollage ; converge → refresh plus souvent
                speed_period = 2.0 if agent.mission == "converge" else 10.0
                if (
                    link.linked()
                    and (agent._airborne_latched or link.relative_alt_m >= 5.0)
                    and now - self._speed_at.get(sid, 0) > speed_period
                ):
                    try:
                        apply_vehicle_speeds(link, agent.vehicle, self.cfg)
                    except Exception:
                        pass
                    self._speed_at[sid] = now
                pos = LatLon(link.lat, link.lon, link.relative_alt_m)
                rel = link.relative_alt_m
                try:
                    tick_agent(
                        agent, pos, rel, link, self.home, self.cfg, target_pos, now, self.swarm_launched
                    )
                except Exception:
                    log.debug("agent %s tick", sid, exc_info=True)
                # fallback cinématique seulement si pas de fix EKF après longtemps
                if (
                    self.swarm_launched
                    and link.relative_alt_m < 2.0
                    and not agent._airborne_latched
                    and not link.position_ok()
                    and (now - self._sim_start) > 25.0
                ):
                    self._kinematic_fallback(sid, agent, target_pos, max(dt, 0.05))

        if not self.mock:
            for tid, ctrl in self.targets.items():
                link = self.links.get(tid)
                if not link:
                    continue
                if (
                    link.linked()
                    and (ctrl._airborne_latched or link.relative_alt_m >= 5.0)
                    and now - self._speed_at.get(tid, 0) > 10.0
                ):
                    try:
                        apply_vehicle_speeds(link, ctrl.vehicle, self.cfg)
                    except Exception:
                        pass
                    self._speed_at[tid] = now
                pos = LatLon(link.lat, link.lon, link.relative_alt_m)
                if link.linked() and now - self._target_mesh_off_at.get(tid, 0) > 8.0:
                    try:
                        link.set_param("P2P_TYPE", 0.0)
                    except Exception:
                        pass
                    self._target_mesh_off_at[tid] = now
                tick_target(
                    ctrl,
                    pos,
                    link.relative_alt_m,
                    link,
                    self.cfg["converge"]["arrive_m"],
                    launched=self.target_launched,
                )

        for obj in self.objectives:
            if obj.state in (ObjectiveState.DRAFT, ObjectiveState.INTERRUPTED):
                continue
            arrived = 0
            for sid in obj.assigned_sysids:
                if sid in self.targets:
                    if self.targets[sid].arrived:
                        arrived += 1
                elif sid in self.agents and self.agents[sid].arrived:
                    arrived += 1
            update_objective_state(obj, arrived)

    def snapshot(self) -> dict[str, Any]:
        drones = []
        for sid, agent in sorted(self.agents.items()):
            link = self.links.get(sid)
            lat, lon, alt = self._mock_pos[sid].lat, self._mock_pos[sid].lon, agent.target_alt_m
            if not self.mock and link:
                lat, lon, alt = link.lat, link.lon, link.relative_alt_m
                # ne jamais masquer un vrai GPS 0 m par le fallback cinématique si armé/en l'air
                if link.relative_alt_m < 2.0 and not link.armed and not agent._airborne_latched:
                    if agent.sim_alt_m > alt:
                        alt = agent.sim_alt_m
                if abs(lat) < 1e-5 and abs(lon) < 1e-5:
                    pad = agent.pad or self._mock_pos[sid]
                    lat, lon = pad.lat, pad.lon
                elif link.relative_alt_m < 0.5 and agent._airborne_latched and agent.sim_alt_m > 2.0:
                    # GPI flash à 0 : garder dernière alt affichée via sim cache
                    alt = max(alt, agent.sim_alt_m)
            hdg, gs = 0.0, 0.0
            if self.mock:
                hdg = (math.degrees(agent.orbit_angle) + 90) % 360
                gs = 8.0 if agent.mission == "converge" else 3.0
            elif link:
                hdg, gs = link.hdg, link.groundspeed_m_s
            meta = mavlink_ui(link, self.mock, agent.sim_alt_m)
            drones.append(
                {
                    **agent.to_dict(),
                    "lat": lat,
                    "lon": lon,
                    "alt_m": alt,
                    "hdg": hdg,
                    "groundspeed_m_s": gs,
                    **meta,
                }
            )
        for tid, ctrl in sorted(self.targets.items()):
            link = self.links.get(tid)
            lat, lon = self._mock_pos[tid].lat, self._mock_pos[tid].lon
            alt_t = ctrl.target_alt_m
            if not self.mock and link:
                lat, lon = link.lat, link.lon
                alt_t = link.relative_alt_m
                if abs(lat) < 1e-5 and abs(lon) < 1e-5:
                    pad = ctrl.pad or self._mock_pos[tid]
                    lat, lon = pad.lat, pad.lon
            hdg, gs = 0.0, 0.0
            if not self.mock and link:
                hdg, gs = link.hdg, link.groundspeed_m_s
            meta = mavlink_ui(link, self.mock, alt_t if alt_t > 1 else 0)
            drones.append(
                {
                    **ctrl.to_dict(),
                    "lat": lat,
                    "lon": lon,
                    "alt_m": alt_t,
                    "hdg": hdg,
                    "groundspeed_m_s": gs,
                    **meta,
                }
            )
        linked = sum(1 for d in drones if d["linked"])
        known = [d["sysid"] for d in drones]
        tids = list(self.targets.keys())
        mesh = (
            self.mesh.snapshot(known, exclude_sysids=tids)
            if (self.mesh and self.mesh.enabled)
            else {"enabled": False, "links": []}
        )
        mesh["links"] = self._rf_links
        mesh["n_links"] = len(self._rf_links)
        mesh["range_m"] = float((self.cfg.get("mesh") or {}).get("range_m", 200))
        tid_set = set(tids)
        by_sid = {a.sysid: a for a in self.agents.values()}
        for d in drones:
            agent = by_sid.get(d["sysid"])
            if d["sysid"] in tid_set or d.get("role") == "target":
                d["mesh_tx"] = False
                d["mesh_peers"] = 0
                d["mesh_isolated"] = True
                d["mesh_reachable"] = False
                d["satcom"] = False
            elif agent is not None:
                d["satcom"] = agent.satcom
                d["mesh_reachable"] = agent.mesh_reachable
                d["mesh_peers"] = agent.mesh_peers
                d["mesh_tx"] = agent.mesh_reachable
                d["mesh_isolated"] = not agent.mesh_reachable and not agent.satcom
            else:
                d["satcom"] = False
                d["mesh_reachable"] = True
                d["mesh_tx"] = False
                d["mesh_peers"] = 0
                d["mesh_isolated"] = False
        primary = int(self.cfg["target_sysid"])
        return {
            "home": {"lat": self.home.lat, "lon": self.home.lon},
            "drones": drones,
            "mesh": mesh,
            "objectives": [o.to_dict() for o in self.objectives],
            "stats": {
                "linked": linked,
                "total": len(drones),
                "sitl_up": self._sitl_up_cache,
                "sitl_total": len(self.members),
                "mesh_links": mesh.get("n_links", 0),
                "mesh_pkts": mesh.get("packets_total", 0),
                "spawn_pending": len(self._spawn_pending),
                "realtime_ratio": round(self.realtime_ratio, 2),
            },
            "target_sysid": primary,
            "target_sysids": tids,
            "swarm_launched": self.swarm_launched,
            "target_launched": self.target_launched,
            "fleet": {
                "copters": int(self.cfg["copters"]),
                "planes": int(self.cfg["planes"]),
                "targets": len(self.targets),
                "swarm": len(self.agents),
            },
        }


DEV_REVISION = ROOT / ".dev_revision"


def make_handler(orch: FleetOrchestrator, dev: bool = False):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            log.debug(fmt, *args)

        def _json(self, code: int, data: dict) -> None:
            body = json.dumps(data).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.end_headers()

        def do_GET(self):
            try:
                self._do_GET()
            except (BrokenPipeError, ConnectionResetError):
                return
            except Exception:
                log.exception("GET %s", self.path)
                try:
                    self._json(500, {"error": "serveur"})
                except Exception:
                    pass

        def _do_GET(self):
            if self.path == "/api/health":
                self._json(HTTPStatus.OK, {"ok": True})
                return
            if self.path == "/api/dev/revision":
                if not dev:
                    self.send_error(404)
                    return
                rev = DEV_REVISION.read_text().strip() if DEV_REVISION.is_file() else "0"
                self._json(HTTPStatus.OK, {"rev": rev})
                return
            if self.path == "/api/state":
                self._json(HTTPStatus.OK, orch.snapshot())
                return
            if self.path == "/api/events":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                try:
                    while True:
                        data = json.dumps(orch.snapshot())
                        self.wfile.write(f"data: {data}\n\n".encode())
                        self.wfile.flush()
                        time.sleep(0.25)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            if self.path.startswith("/viewer/") or self.path in ("/", "/index.html"):
                rel = self.path.lstrip("/")
                if rel in ("", "index.html"):
                    rel = "viewer/index.html"
                fp = (ROOT / rel).resolve()
                if not str(fp).startswith(str(ROOT.resolve())):
                    self.send_error(403)
                    return
                if fp.is_file():
                    ctype = "text/html" if fp.suffix == ".html" else "application/javascript"
                    if fp.suffix == ".css":
                        ctype = "text/css"
                    self.send_response(200)
                    self.send_header("Content-Type", ctype)
                    if dev:
                        self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(fp.read_bytes())
                    return
            self.send_error(404)

        def do_POST(self):
            try:
                self._do_POST()
            except (BrokenPipeError, ConnectionResetError):
                return
            except Exception:
                log.exception("POST %s", self.path)
                try:
                    self._json(500, {"error": "serveur"})
                except Exception:
                    pass

        def _do_POST(self):
            length = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(length) if length else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except json.JSONDecodeError:
                self._json(400, {"error": "JSON invalide"})
                return
            if self.path == "/api/mavlink/reconnect":
                sitl = orch.reconnect_mavlink()
                self._json(200, {"ok": True, **sitl})
                return
            if self.path == "/api/fleet/spawn":
                try:
                    sitl = orch.queue_spawn_missing()
                    self._json(200, {"ok": True, **sitl})
                except ValueError as e:
                    self._json(400, {"error": str(e)})
                return
            if self.path == "/api/swarm":
                try:
                    raw_ids = body.get("sysids")
                    sysids = [int(x) for x in raw_ids] if raw_ids is not None else None
                    orch.command_swarm(body.get("action", ""), sysids)
                    self._json(
                        200,
                        {
                            "ok": True,
                            "swarm_launched": orch.swarm_launched,
                            "target_launched": orch.target_launched,
                        },
                    )
                except ValueError as e:
                    self._json(400, {"error": str(e)})
                return
            if self.path == "/api/fleet/add":
                try:
                    vehicle = body.get("vehicle", "copter")
                    count = body.get("count", 1)
                    out = orch.add_drones(vehicle, count)
                    self._json(200, {"ok": True, **out})
                except ValueError as e:
                    self._json(400, {"error": str(e)})
                return
            if self.path == "/api/mission":
                try:
                    tgt = body.get("target")
                    if isinstance(tgt, dict):
                        obj = orch.apply_target(tgt)
                    elif tgt:
                        obj = orch.apply_target(body)
                    else:
                        obj = orch.apply_assign(body)
                    self._json(200, {"ok": True, "objective": obj.to_dict()})
                except ValueError as e:
                    self._json(400, {"error": str(e)})
                return
            if self.path == "/api/phrase":
                try:
                    actions = interpret_phrase(
                        body.get("phrase", ""),
                        orch.cfg["openrouter"]["model"],
                        orch.cfg["home"],
                    )
                    results = []
                    for act in actions:
                        tgt = act.get("target")
                        if isinstance(tgt, dict):
                            results.append(orch.apply_target(tgt).to_dict())
                        elif tgt:
                            results.append(orch.apply_target(act).to_dict())
                        else:
                            results.append(orch.apply_assign(act).to_dict())
                    self._json(200, {"ok": True, "objectives": results})
                except ValueError as e:
                    self._json(400, {"error": str(e)})
                return
            self.send_error(404)

    return Handler


def run_server(cfg: dict, mock: bool = False, dev: bool = False) -> None:
    logging.basicConfig(level=logging.INFO)
    orch = FleetOrchestrator(cfg, mock=mock)
    orch._default_objectives()
    if not mock:
        orch.connect_all()

    def loop():
        while True:
            try:
                with orch._lock:
                    orch.tick()
            except Exception:
                log.exception("tick")
            time.sleep(0.05)

    threading.Thread(target=loop, daemon=True).start()
    host = cfg["server"]["host"]
    port = int(cfg["server"]["port"])
    pid_path = ROOT / ".orch.pid"
    pid_path.write_text(str(os.getpid()))

    class Server(ThreadingHTTPServer):
        daemon_threads = True
        allow_reuse_address = True
        request_queue_size = 128

    httpd = None
    for attempt in range(20):
        try:
            httpd = Server((host, port), make_handler(orch, dev=dev))
            break
        except OSError as e:
            log.warning("bind %s:%s échec (%s) retry", host, port, e)
            time.sleep(0.25)
    if httpd is None:
        raise OSError(f"impossible d'écouter {host}:{port}")
    log.info("http://%s:%s/viewer/index.html (mock=%s dev=%s)", host, port, mock, dev)
    try:
        httpd.serve_forever()
    finally:
        httpd.server_close()


def load_config() -> dict:
    with open(ROOT / "config.yaml") as f:
        cfg = yaml.safe_load(f)
    cfg["sitl"]["ardupilot_dir"] = os.path.expanduser(cfg["sitl"]["ardupilot_dir"])
    return cfg
