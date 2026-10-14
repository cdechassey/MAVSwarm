"""Orchestrateur — MAVLink, missions, HTTP/SSE."""
from __future__ import annotations

import json
import logging
import math
import os
import queue
import signal
import socket
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import yaml

from fleet.agent import AgentState, assign_slots, bearing_en, slot_position, tick_agent
from fleet.pursue import GROUND_SYSID, TargetFix, feed_gateway, feed_target, send_ground_designation
from fleet.battery import drain, load_battery, needs_rtl, save_battery
from fleet.ai import interpret_phrase
from fleet.mind import DEFAULT_RULES, LocalView, Mind, TargetHint, merge_routes, route_mail
from fleet.geo import LatLon, distance_m
from fleet.ground import GroundSite, hint_sysid, make_site
from fleet.link import HB_RESET_S, MavlinkLink, link_heal_action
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
from fleet.mesh_net import (
    SAT_MESH,
    command_reach,
    edge_kind,
    horiz_m,
    living_gateway,
    mesh_neighbors,
    rf_neighbors,
)
from fleet.sitl_layout import mavlink_tcp_port, members_sorted, pad_home
from fleet.speeds import apply_vehicle_speeds
from fleet.takeoff import reset_climb
from fleet.target import (
    TargetController,
    arm_wander,
    bind_view,
    current_goal,
    maybe_roll_wander,
    parse_view,
    tick_target,
    view_ring,
)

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
        self.ground: dict[str, GroundSite] = {}
        self._ground_lock = threading.Lock()
        self.links: dict[int, MavlinkLink] = {}
        self._mock_pos: dict[int, LatLon] = {}
        self._lock = threading.Lock()
        self._sse_clients: list[Any] = []
        self._sim_start = time.time()
        self._last_tick = time.time()
        self.realtime_ratio = 1.0
        self._reconnect_at: dict[int, float] = {}
        self._unlinked_since: dict[int, float] = {}
        self._respawn_not_before: dict[int, float] = {}
        self._last_respawn = 0.0
        self._listen_ports: set[int] = set()
        self.swarm_launched = False
        self.target_launched = False
        self._target_mesh_off_at: dict[int, float] = {}
        self._rf_links: list[dict] = []
        self._speed_at: dict[int, float] = {}
        self.members: list[FleetMember] = load_members(cfg)
        sync_config_counts(self.cfg, self.members)
        self._sitl_pids: dict[int, int] = {}
        self._spawn_q: queue.Queue[tuple[FleetMember, str, bool]] = queue.Queue()
        self._spawn_pending: set[int] = set()
        self._reconnect_rr = 0
        self._poll_rr = 0
        self._sitl_up_cache = 0
        self._sitl_up_at = 0.0
        self._sitl_counting = False
        self.battery = load_battery(cfg)
        self.mesh = mesh_from_cfg(cfg)
        self._mesh_gw: int | None = None
        self._wreck: dict[int, tuple[float, float, float, float]] = {}
        self._sitl_halted: set[int] = set()
        self.mind = Mind(cfg)
        self._view: dict[str, float] | None = None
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
        self.agents.clear()
        self.links.clear()
        self._mock_pos.clear()
        self._wreck.clear()
        self._sitl_halted.clear()
        self.targets.clear()
        self.mind.reset()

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
                arm_wander(ctrl, self.home, self.cfg, view=self._view)
                self.targets[sid] = ctrl
                self._mock_pos[sid] = pad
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

    def _enqueue_spawn(self, members: list[FleetMember], vehicle: str = "", restart: bool = False) -> int:
        n = 0
        for member in members:
            if self._is_crashed(member.sysid) or member.instance in self._spawn_pending:
                continue
            self._spawn_pending.add(member.instance)
            self._spawn_q.put((member, vehicle or member.vehicle, restart))
            n += 1
        return n

    def _spawn_worker(self) -> None:
        from sitl.vehicle import listen_pid, spawn_vehicle

        delay = float(self.cfg["sitl"].get("spawn_delay_s", 0.35))
        while True:
            member, vehicle, restart = self._spawn_q.get()
            try:
                if self._is_crashed(member.sysid):
                    continue
                port = mavlink_tcp_port(member.instance, self.cfg)
                pid = spawn_vehicle(
                    self.cfg,
                    vehicle,
                    member.instance,
                    member.sysid,
                    role=member.role,
                    restart=restart,
                )
                with self._lock:
                    self._sitl_pids[member.sysid] = pid
                for _ in range(40):
                    if listen_pid(port) is not None:
                        break
                    time.sleep(0.1)
                link = self.links.get(member.sysid)
                if link:
                    link.reset_for_sitl_restart()
                    link.ensure_connected(timeout=0)
            except Exception as e:
                log.error("SITL sysid %s instance %s: %s", member.sysid, member.instance, e)
            finally:
                self._spawn_pending.discard(member.instance)
                self._spawn_q.task_done()
                time.sleep(delay)

    def _kill_listener(self, sid: int, port: int) -> None:
        from sitl.vehicle import listen_pid

        pid = listen_pid(port)
        if pid is None:
            return
        log.warning("sysid %s TCP :%s muet — kill SITL pid %s", sid, port, pid)
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            return
        for _ in range(25):
            if listen_pid(port) is None:
                return
            time.sleep(0.1)

    def queue_spawn_missing(self) -> dict[str, int]:
        if self.mock:
            return {"queued": 0, "sitl_up": 0, "total": len(self.members)}
        from sitl.vehicle import kill_all_sitl

        nkill = kill_all_sitl()
        for link in self.links.values():
            link.reset_for_sitl_restart()
        members = [
            m
            for m in members_sorted(self.members)
            if not self._is_crashed(m.sysid)
        ]
        queued = self._enqueue_spawn(members)
        log.info("SITL launch: wipe %s, file %s/%s", nkill, queued, len(self.members))
        return {"queued": queued, "sitl_up": 0, "total": len(self.members)}

    def _count_sitl_up(self) -> tuple[int, set[int]]:
        from sitl.vehicle import listening_tcp_ports

        listen = listening_tcp_ports()
        ours = {mavlink_tcp_port(m.instance, self.cfg) for m in self.members}
        up = ours & listen
        return len(up), up

    def _refresh_sitl_cache(self) -> None:
        if self._sitl_counting:
            return
        self._sitl_counting = True

        def run() -> None:
            try:
                n, ports = self._count_sitl_up()
                with self._lock:
                    self._sitl_up_cache = n
                    self._listen_ports = ports
                    self._sitl_up_at = time.time()
            finally:
                self._sitl_counting = False

        threading.Thread(target=run, daemon=True, name="sitl-count").start()

    def _member_for(self, sid: int) -> FleetMember | None:
        for member in self.members:
            if member.sysid == sid:
                return member
        return None

    def _heal_links(self, now: float) -> None:
        """Un TCP muet ne bloque pas le tick. Half-open → RST, puis respawn SITL."""
        links = list(self.links.values())
        n = len(links)
        if not n:
            return
        acted = 0
        for i in range(n):
            link = links[(self._reconnect_rr + i) % n]
            if self._is_crashed(link.sysid):
                continue
            if link.linked():
                self._unlinked_since.pop(link.sysid, None)
                continue
            since = self._unlinked_since.setdefault(link.sysid, now)
            action = link_heal_action(now - since, link.socket_alive())
            if action == "wait":
                continue
            if now < self._reconnect_at.get(link.sysid, 0):
                continue
            if action == "respawn":
                member = self._member_for(link.sysid)
                port = mavlink_tcp_port(member.instance, self.cfg) if member else 0
                wedged = port in self._listen_ports
                # port muet alors que le reste de la flotte écoute : SITL mort
                missing = bool(self._listen_ports) and not wedged
                if (
                    (wedged or missing)
                    and member is not None
                    and now >= self._respawn_not_before.get(link.sysid, 0)
                    and now - self._last_respawn >= 3.0
                ):
                    self._last_respawn = now
                    self._respawn_not_before[link.sysid] = now + 30.0
                    self._unlinked_since[link.sysid] = now
                    link.reset_for_sitl_restart()
                    self._enqueue_spawn([member], restart=wedged)
                    self._reconnect_rr = (self._reconnect_rr + i + 1) % n
                    return
                action = "reset"
            if link.socket_alive() and (now - link._connected_at) < HB_RESET_S:
                continue
            link.reset_for_sitl_restart()
            self._reconnect_at[link.sysid] = now + 2.0
            link.connect(timeout=0)
            acted += 1
            self._reconnect_rr = (self._reconnect_rr + i + 1) % n
            if acted >= 1:
                return
        self._reconnect_rr = (self._reconnect_rr + 1) % n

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

        sids = list(self.targets.keys())
        if sids:
            view = self._view
            tgt_obj = Objective(
                new_objective_id(),
                "Patrouille écran",
                "patrol",
                Geometry(
                    points=view_ring(view) if view else [],
                    radius_m=100,
                    view=view,
                ),
                assigned_sysids=sids,
                state=ObjectiveState.ASSIGNED,
            )
            self.objectives.append(tgt_obj)
            for ctrl in self.targets.values():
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
            # muet : RST. Le tick reconnecte un véhicule à la fois.
            link.reset_for_sitl_restart()
            self._reconnect_at[link.sysid] = 0.0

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
            if agent.batt_rtl:
                continue
            if not takeoff and not (agent.satcom or agent.mesh_reachable):
                continue
            if takeoff:
                reset_climb(agent)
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
                reset_climb(ctrl)
                ctrl._landing_sent = False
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
        sysids = [
            s
            for s in self.resolve_selection(v["selection"])
            if self._commandable(s) and not self.agents[s].batt_rtl
        ]
        if not sysids:
            raise ValueError("sélection vide, hors réseau mesh ou batterie en RTL")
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
                gid = str(geom.get("ground_id") or "")
                site = self.ground.get(gid)
                a.ground_id = gid if site and not site.destroyed else None
                # pas de site choisi → mind alloue sol + air
                a.engage_sysid = None
                self.mind.mark(a.sysid)
                if a.ground_id and site:
                    a.formation_heading = bearing_en(self.home, LatLon(site.lat, site.lon, 0))
                elif converge_h is not None:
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
        ctrls = list(self.targets.values())
        if not ctrls:
            raise ValueError("pas de cible")
        mission = v["mission"]
        geom = v["geometry"]
        view = parse_view(geom.get("view")) or self._view
        if view:
            self._view = view
        self.target_launched = True

        for ctrl in ctrls:
            ctrl.mission = mission
            if ctrl.phase == FlightPhase.GROUND:
                reset_climb(ctrl)
            ctrl._guided = False
            if mission == "patrol":
                arm_wander(ctrl, self.home, self.cfg, view=view)
            else:
                ctrl._wander = False
                center = geom.get("center") or (geom.get("points") or [{}])[0]
                ctrl.loiter_center = LatLon(center["lat"], center["lon"], ctrl.target_alt_m)
                ctrl.loiter_radius_m = float(geom.get("radius_m", 100))

        sids = [c.sysid for c in ctrls]
        sid_set = set(sids)
        for obj in self.objectives:
            if sid_set.intersection(obj.assigned_sysids) and obj.state not in (
                ObjectiveState.INTERRUPTED,
                ObjectiveState.REACHED,
            ):
                obj.state = ObjectiveState.INTERRUPTED

        g_pts = view_ring(view) if (mission == "patrol" and view) else geom.get("points", [])
        objective = Objective(
            new_objective_id(),
            v["name"],
            mission,
            Geometry(
                center=geom.get("center"),
                points=g_pts,
                radius_m=float(geom.get("radius_m", 100)),
                view=view if mission == "patrol" else None,
            ),
            assigned_sysids=sids,
            state=ObjectiveState.ASSIGNED,
        )
        self.objectives.append(objective)
        for ctrl in ctrls:
            ctrl.objective_id = objective.id
        return objective

    def set_view(self, body: dict) -> dict[str, float]:
        view = parse_view(body)
        if not view:
            raise ValueError("bornes carte invalides")
        with self._lock:
            self._view = view
            for ctrl in self.targets.values():
                if ctrl._wander and ctrl.mission == "patrol":
                    bind_view(ctrl, self.home, view, self.cfg)
            for obj in reversed(self.objectives):
                if obj.kind == "patrol" and obj.state not in (
                    ObjectiveState.INTERRUPTED,
                    ObjectiveState.REACHED,
                ):
                    obj.geometry.view = view
                    obj.geometry.points = view_ring(view)
                    break
        return view

    def _mock_motion(self) -> None:
        if not self.swarm_launched:
            for sid, agent in self.agents.items():
                self._mock_pos[sid] = agent.pad or self.home
                agent.phase = __import__("fleet.mission", fromlist=["FlightPhase"]).FlightPhase.GROUND
            for tid, ctrl in self.targets.items():
                self._mock_pos[tid] = ctrl.pad or self.home
            return
        for sid, agent in self.agents.items():
            if agent.crashed:
                continue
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
            if ctrl.crashed:
                continue
            maybe_roll_wander(ctrl, time.time())
            goal = current_goal(ctrl)
            p = self._mock_pos.get(tid)
            if goal is None or p is None:
                continue
            self._mock_pos[tid] = LatLon(
                p.lat + (goal.lat - p.lat) * 0.06,
                p.lon + (goal.lon - p.lon) * 0.06,
                goal.alt_m,
            )

    def _commandable(self, sid: int) -> bool:
        agent = self.agents.get(sid)
        if agent is None:
            return False
        return bool(agent.satcom or agent.mesh_reachable)

    def _local_view(self, agent: AgentState) -> LocalView:
        pos = self._pos_of(agent.sysid)
        lat, lon = (pos.lat, pos.lon) if pos else (0.0, 0.0)
        mesh_of = {s: a.mesh_id for s, a in self.agents.items() if not a.crashed}
        gw = self._mesh_gw
        rf_map = {s: list(a._rf or []) for s, a in self.agents.items() if not a.crashed}
        near_sat = [
            n
            for n in agent._rf or []
            if n == gw or (gw is not None and gw in rf_map.get(n, []))
        ]
        open_book = agent.mesh_reachable or agent.satcom
        targets: list[TargetHint] = []
        for tid, ctrl in self.targets.items():
            if ctrl.crashed:
                continue
            if not open_book and tid != agent.engage_sysid:
                continue
            p = self._pos_of(tid)
            if p is None:
                continue
            targets.append(TargetHint(tid, p.lat, p.lon))
        for site in self._ground_list():
            if site.destroyed:
                continue
            if not open_book and site.id != agent.ground_id:
                continue
            targets.append(
                TargetHint(hint_sysid(site.id), site.lat, site.lon, ground_id=site.id)
            )
        engage = (
            hint_sysid(agent.ground_id)
            if agent.ground_id
            else agent.engage_sysid
        )
        return LocalView(
            sysid=agent.sysid,
            lat=lat,
            lon=lon,
            batt=agent.batt_pct,
            mission=agent.mission,
            mesh_id=agent.mesh_id,
            parent_mesh_id=agent.parent_mesh_id,
            mesh_relay=agent.mesh_relay,
            satcom=agent.satcom,
            mesh_reachable=agent.mesh_reachable,
            rf=list(agent._rf or []),
            engage=engage,
            ground_id=agent.ground_id,
            targets=targets,
            mesh_of=mesh_of,
            gateway=gw,
            near_sat=near_sat,
            ttl=int((self.cfg.get("mind") or {}).get("ttl", 3)),
        )

    def _tick_mind(self, now: float) -> None:
        if not self._mind_on():
            return
        views: dict[int, LocalView] = {}
        for sid, agent in self.agents.items():
            if agent.crashed:
                self.mind.drop(sid)
                continue
            views[sid] = self._local_view(agent)
        decisions = self.mind.tick(views, now)
        for sid, dec in decisions.items():
            agent = self.agents.get(sid)
            if agent is None or agent.crashed:
                continue
            if agent.mission == "converge":
                gid = self._ground_id_for_hint(dec.engage_sysid)
                if gid:
                    agent.ground_id = gid
                    agent.engage_sysid = None
                else:
                    agent.ground_id = None
                    agent.engage_sysid = dec.engage_sysid
            agent.mesh_id = dec.mesh_id
            agent.parent_mesh_id = dec.parent_mesh_id
            agent.mesh_relay = dec.mesh_relay
            agent.mind_rule = dec.label
        rf = {sid: list(a._rf or []) for sid, a in self.agents.items() if not a.crashed}
        mesh_of = {sid: a.mesh_id for sid, a in self.agents.items() if not a.crashed}
        parts = [
            route_mail(sid, msg, rf, mesh_of)
            for sid, dec in decisions.items()
            for msg in dec.outbound
        ]
        if parts:
            self.mind.deliver(merge_routes(parts))

    def _ground_id_for_hint(self, hid: int | None) -> str | None:
        if hid is None or hid >= 0:
            return None
        for site in self._ground_list():
            if not site.destroyed and hint_sysid(site.id) == hid:
                return site.id
        return None

    def _fill_unassigned_converge(self) -> None:
        """Si mind n'a pas choisi : sol le plus proche (cap), sinon ★ air."""
        hunters = [
            a for a in self.agents.values() if a.mission == "converge" and not a.crashed
        ]
        if not hunters:
            return
        sites = [s for s in self._ground_list() if not s.destroyed]
        cap = int(DEFAULT_RULES["max_per_target"])
        counts: dict[str, int] = {}
        for a in hunters:
            if a.ground_id:
                counts[a.ground_id] = counts.get(a.ground_id, 0) + 1
        air = self.target.sysid if self.target and not self.target.crashed else None
        for a in hunters:
            if a.ground_id or a.engage_sysid:
                continue
            pos = self._pos_of(a.sysid)
            if pos is not None and sites:
                pick = min(
                    sites,
                    key=lambda s: (
                        counts.get(s.id, 0) >= cap,
                        distance_m(pos, LatLon(s.lat, s.lon, 0.0)),
                    ),
                )
                if counts.get(pick.id, 0) < cap or air is None:
                    a.ground_id = pick.id
                    counts[pick.id] = counts.get(pick.id, 0) + 1
                    continue
            if air is not None:
                a.engage_sysid = air

    def _converge_anchor(self, agent: AgentState, aircraft: LatLon | None) -> LatLon | None:
        pos = self._engagement_pos(agent)
        return pos if pos is not None else aircraft

    def _engagement_pos(self, agent: AgentState) -> LatLon | None:
        if agent.ground_id:
            site = self.ground.get(agent.ground_id)
            if site and not site.destroyed:
                return LatLon(site.lat, site.lon, 0.0)
            return None
        sid = agent.engage_sysid
        if sid is None and self.target and not self.target.crashed:
            sid = self.target.sysid
        if sid is None:
            return None
        ctrl = self.targets.get(sid)
        if ctrl is None or ctrl.crashed:
            return None
        return self._pos_of(sid)

    def _aircraft_fix(self, sysid: int) -> TargetFix | None:
        ctrl = self.targets.get(sysid)
        if ctrl is None or ctrl.crashed:
            return None
        if self.mock:
            p = self._mock_pos.get(sysid)
            if p is None:
                return None
            return TargetFix(sysid, p.lat, p.lon, self.home.alt_m + p.alt_m, p.alt_m)
        link = self.links.get(sysid)
        if link is None or abs(link.lat) < 1e-4:
            return None
        return TargetFix(
            sysid,
            link.lat,
            link.lon,
            link.alt_m,
            link.relative_alt_m,
            link.vn_m_s,
            link.ve_m_s,
            link.vd_m_s,
            link.hdg,
        )

    def _target_fix(self, agent: AgentState) -> TargetFix | None:
        """Position réelle de la cible engagée. ArduPilot fait l'asservissement."""
        if agent.mission != "converge" or agent.vehicle != "copter":
            return None
        if agent.ground_id:
            site = self.ground.get(agent.ground_id)
            if site is None or site.destroyed:
                return None
            return TargetFix(GROUND_SYSID, site.lat, site.lon, self.home.alt_m, 0.0)
        sid = agent.engage_sysid
        if sid is None and self.target and not self.target.crashed:
            sid = self.target.sysid
        if sid is None:
            return None
        return self._aircraft_fix(sid)

    def _assigned_ground(self) -> GroundSite | None:
        sites: list[GroundSite] = []
        pts: list[LatLon] = []
        seen: set[str] = set()
        for agent in self.agents.values():
            if agent.crashed or agent.mission != "converge" or not agent.ground_id:
                continue
            site = self.ground.get(agent.ground_id)
            if site is None or site.destroyed:
                continue
            pos = self._pos_of(agent.sysid)
            if pos is not None:
                pts.append(pos)
            if site.id not in seen:
                seen.add(site.id)
                sites.append(site)
        if not sites:
            return None
        if len(sites) == 1 or not pts:
            return sites[0]
        origin = LatLon(
            sum(p.lat for p in pts) / len(pts),
            sum(p.lon for p in pts) / len(pts),
            0.0,
        )
        return min(sites, key=lambda s: distance_m(origin, LatLon(s.lat, s.lon, 0.0)))

    def _mind_on(self) -> bool:
        return bool((self.cfg.get("mind") or {}).get("enabled", True))

    def _feed_designations(self) -> None:
        """Cible choisie vers chaque drone (mind) ou panier passerelle."""
        if self.mock:
            return
        if self._mind_on():
            self._feed_per_drone()
            return
        if not any(
            a.mission == "converge" and not a.crashed and a.vehicle == "copter"
            for a in self.agents.values()
        ):
            return
        gw = self._mesh_gw
        link = self.links.get(gw) if gw is not None else None
        if link is None or not link.linked():
            return
        air = [
            fix
            for tid, ctrl in self.targets.items()
            if not ctrl.crashed and (fix := self._aircraft_fix(tid)) is not None
        ]
        site = self._assigned_ground()
        feed_gateway(link, air, (site.lat, site.lon) if site is not None else None)

    def _feed_per_drone(self) -> None:
        for sid, agent in self.agents.items():
            if agent.crashed or agent.mission != "converge" or agent.vehicle != "copter":
                continue
            link = self.links.get(sid)
            if link is None or not link.linked():
                continue
            if agent.ground_id:
                site = self.ground.get(agent.ground_id)
                if site is None or site.destroyed:
                    continue
                feed_target(
                    link, TargetFix(GROUND_SYSID, site.lat, site.lon, self.home.alt_m, 0.0)
                )
                send_ground_designation(link, site.lat, site.lon)
                continue
            fix = self._target_fix(agent)
            if fix is not None:
                feed_target(link, fix)

    def _pos_of(self, sid: int) -> LatLon | None:
        if self.mock:
            p = self._mock_pos.get(sid)
            return p
        link = self.links.get(sid)
        if not link or abs(link.lat) < 1e-4:
            return None
        return LatLon(link.lat, link.lon, link.relative_alt_m)

    def _capture_pose(self, sid: int) -> tuple[float, float, float, float]:
        """lat, lon, alt relative, cap — figés au crash."""
        if self.mock:
            p = self._mock_pos.get(sid)
            if p is not None:
                return (p.lat, p.lon, p.alt_m, 0.0)
        else:
            link = self.links.get(sid)
            if link is not None and abs(link.lat) > 1e-4:
                return (link.lat, link.lon, link.relative_alt_m, link.hdg)
        owner = self.agents.get(sid) or self.targets.get(sid)
        pad = (owner.pad if owner is not None else None) or self.home
        return (pad.lat, pad.lon, 0.0, 0.0)

    def _pin_wreck(
        self, sid: int, lat: float, lon: float, alt: float, hdg: float, gs: float
    ) -> tuple[float, float, float, float, float]:
        wreck = self._wreck.get(sid)
        if wreck is None:
            return lat, lon, alt, hdg, gs
        return wreck[0], wreck[1], wreck[2], wreck[3], 0.0

    def _is_crashed(self, sid: int) -> bool:
        agent = self.agents.get(sid)
        if agent is not None and agent.crashed:
            return True
        ctrl = self.targets.get(sid)
        return ctrl is not None and ctrl.crashed

    def _stop_sitl(self, sid: int) -> None:
        """Tue le process SITL. Pas de respawn : le heal ignore les crashés."""
        if self.mock or sid in self._sitl_halted:
            return
        self._sitl_halted.add(sid)
        link = self.links.get(sid)
        if link is not None:
            link.reset_for_sitl_restart()
        member = self._member_for(sid)
        if member is None:
            return
        inst = member.instance

        def run() -> None:
            from sitl.vehicle import kill_instance

            kill_instance(inst)
            log.info("SITL sysid %s instance %s arrêté", sid, inst)

        threading.Thread(target=run, daemon=True, name=f"sitl-halt-{sid}").start()

    def _mark_crashed(self, owner, sid: int) -> None:
        self._wreck.setdefault(sid, self._capture_pose(sid))
        owner.crashed = True
        owner._crash_cmd = time.time()
        self.mind.drop(sid)
        self._stop_sitl(sid)

    def _closest_striker(self, tpos: LatLon, hit_m: float) -> tuple[int, float] | None:
        best_sid: int | None = None
        best_d = hit_m
        for sid, agent in self.agents.items():
            if agent.crashed or agent.mission != "converge":
                continue
            pos = self._pos_of(sid)
            # pas au sol : les pads sont à 1 m, ça percuterait au spawn
            if pos is None or pos.alt_m < 5.0:
                continue
            dist = distance_m(pos, tpos)
            if dist <= best_d:
                best_sid, best_d = sid, dist
        if best_sid is None:
            return None
        return best_sid, best_d

    def _pursuit_alive(self) -> bool:
        for ctrl in self.targets.values():
            if not ctrl.crashed:
                return True
        for agent in self.agents.values():
            if agent.crashed or agent.mission != "converge" or not agent.ground_id:
                continue
            site = self.ground.get(agent.ground_id)
            if site is not None and not site.destroyed:
                return True
        return False

    def _finish_strike(self, striker: AgentState, label: str) -> None:
        if not self._pursuit_alive():
            for other in self.agents.values():
                if other.mission == "converge" and not other.crashed:
                    other.mission = None
                    other.ground_id = None
                    other.engage_sysid = None
            for obj in self.objectives:
                if obj.id == striker.objective_id and obj.state not in (
                    ObjectiveState.INTERRUPTED,
                    ObjectiveState.REACHED,
                ):
                    obj.state = ObjectiveState.REACHED
        for other in self.agents.values():
            if other.mission == "converge" and not other.crashed:
                self.mind.mark(other.sysid)
        log.info("percussion %s", label)

    def _strike_targets(self) -> None:
        """Percussion : un drone en traitement à ≤ hit_m crash avec la cible (vol ou sol)."""
        hit_m = float((self.cfg.get("converge") or {}).get("hit_m", 15.0))
        for tid, ctrl in self.targets.items():
            if ctrl.crashed:
                continue
            tpos = self._pos_of(tid)
            if tpos is None:
                continue
            hit = self._closest_striker(tpos, hit_m)
            if hit is None:
                continue
            sid, dist = hit
            striker = self.agents[sid]
            self._mark_crashed(striker, sid)
            self._mark_crashed(ctrl, tid)
            self._finish_strike(striker, f"sysid {sid} → cible {tid} ({dist:.1f} m)")
            return
        for site in self._ground_list():
            if site.destroyed:
                continue
            hit = self._closest_striker(LatLon(site.lat, site.lon, 0.0), hit_m)
            if hit is None:
                continue
            sid, dist = hit
            striker = self.agents[sid]
            site.destroyed = True
            self._mark_crashed(striker, sid)
            self._finish_strike(striker, f"sysid {sid} → {site.name} ({dist:.1f} m)")
            return

    def _ground_list(self) -> list[GroundSite]:
        with self._ground_lock:
            return list(self.ground.values())

    def add_ground(self, kind: str, lat: float, lon: float) -> GroundSite:
        with self._ground_lock:
            n = 1 + sum(1 for s in self.ground.values() if s.kind == kind)
            site = make_site(kind, lat, lon, n)
            self.ground[site.id] = site
        for a in self.agents.values():
            if a.mission == "converge" and not a.crashed:
                self.mind.mark(a.sysid)
        log.info("sol %s %s %.5f %.5f", site.kind, site.id, site.lat, site.lon)
        return site

    def remove_ground(self, site_id: str) -> None:
        with self._ground_lock:
            if site_id not in self.ground:
                raise ValueError("cible au sol inconnue")
            del self.ground[site_id]
        for a in self.agents.values():
            if a.ground_id == site_id:
                a.ground_id = None
                self.mind.mark(a.sysid)

    def _living_gateway(self) -> int | None:
        pref = int((self.cfg.get("mesh") or {}).get("gateway_sysid", 1))
        alive = [sid for sid, agent in self.agents.items() if not agent.crashed]
        return living_gateway(pref, alive)

    def _apply_mesh_radio(self) -> None:
        """Portée RF entre vivants. Un crash n'est ni relais, ni voisin, ni racine."""
        mesh_cfg = self.cfg.get("mesh") or {}
        range_m = float(mesh_cfg.get("range_m", 200.0))
        gw = self._living_gateway()
        self._mesh_gw = gw
        pos: dict[int, tuple[float, float]] = {}
        for sid, agent in self.agents.items():
            if agent.crashed:
                continue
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
        mesh_id = {sid: a.mesh_id for sid, a in self.agents.items() if not a.crashed}
        parent = {sid: a.parent_mesh_id for sid, a in self.agents.items() if not a.crashed}
        relay = {sid: a.mesh_relay for sid, a in self.agents.items() if not a.crashed}
        logical = mesh_neighbors(nbrs, mesh_id, parent, relay)
        if gw is not None and gw in pos:
            reach = command_reach(gw, logical, mesh_id)
        else:
            reach = set(pos)
        edges: list[dict] = []
        seen: set[tuple[int, int]] = set()
        for a, nlist in logical.items():
            for b in nlist:
                key = (a, b) if a < b else (b, a)
                if key in seen or key[0] == key[1] or key[0] not in pos or key[1] not in pos:
                    continue
                seen.add(key)
                edges.append(
                    {
                        "a": key[0],
                        "b": key[1],
                        "pkts": 1,
                        "bytes": 0,
                        "kind": edge_kind(key[0], key[1], mesh_id, relay),
                        "age_ms": 0,
                        "dist_m": round(horiz_m(pos[key[0]], pos[key[1]]), 1),
                    }
                )
        self._rf_links = edges
        gw_ll = pos.get(gw)
        for sid, agent in self.agents.items():
            if agent.crashed:
                agent.satcom = False
                agent.mesh_reachable = False
                agent.mesh_peers = 0
                agent._sep = []
                agent._rf = []
                continue
            agent.satcom = sid == gw and agent.mesh_id == SAT_MESH
            if sid not in pos:
                agent.mesh_reachable = True
                agent.mesh_peers = 0
                agent._sep = []
                agent._rf = []
                continue
            agent._rf = list(nbrs.get(sid, []))
            agent.mesh_peers = len(logical.get(sid, []))
            agent.mesh_reachable = sid in reach or agent.satcom
            agent._sep = [LatLon(pos[n][0], pos[n][1], 0) for n in nbrs.get(sid, [])]
            if agent.mesh_reachable and gw_ll is not None:
                agent._gw_lat, agent._gw_lon = gw_ll

    def _sync_converge_headings(self) -> None:
        """Cap partagé centroid→cible, par cible engagée."""
        groups: dict[tuple[str, int | str | None], list[AgentState]] = {}
        for agent in self.agents.values():
            if agent.crashed or agent.mission != "converge" or not agent.objective_id:
                continue
            key = ("ground", agent.ground_id) if agent.ground_id else ("air", agent.engage_sysid)
            groups.setdefault(key, []).append(agent)
        for agents in groups.values():
            target_pos = self._engagement_pos(agents[0])
            if target_pos is None:
                continue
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

    def _tick_battery(self, dt: float) -> None:
        step = min(max(dt, 0.0), 1.0)
        batt = self.battery

        def one(obj, link, launched: bool) -> None:
            airborne = False
            if not obj.crashed:
                if self.mock:
                    airborne = launched and obj.phase.value != "ground"
                elif link is not None and (obj._airborne_latched or link.relative_alt_m >= 2.5):
                    airborne = True
            if airborne:
                obj.batt_pct = drain(obj.batt_pct, step, obj.vehicle, batt)
            if airborne and not obj.batt_rtl and needs_rtl(obj.batt_pct, batt):
                obj.batt_rtl = True
                obj.mission = None
                if link is not None and link.linked():
                    link.set_mode("RTL", min_period_s=1.0)

        for agent in self.agents.values():
            one(agent, None if self.mock else self.links.get(agent.sysid), self.swarm_launched)
        for ctrl in self.targets.values():
            one(ctrl, None if self.mock else self.links.get(ctrl.sysid), self.target_launched)

    def update_battery(self, body: dict) -> dict:
        self.battery = save_battery({**self.battery, **(body or {})})
        self.cfg["battery"] = dict(self.battery)
        return self.battery

    def recharge_batteries(self) -> None:
        for obj in (*self.agents.values(), *self.targets.values()):
            obj.batt_pct = 100.0
            obj.batt_rtl = False

    def tick(self) -> None:
        now = time.time()
        dt = now - self._last_tick
        if dt > 0:
            self.realtime_ratio = min(10.0, 0.05 / dt) if dt > 0.2 else 1.0
        self._last_tick = now
        self._tick_battery(dt)

        if self.mock:
            self._mock_motion()
        else:
            if now - self._sitl_up_at >= 8.0:
                self._refresh_sitl_cache()
            # un connect max / tick — un half-open ne fige pas l'UI
            self._heal_links(now)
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

        self._apply_mesh_radio()
        self._tick_mind(now)
        self._fill_unassigned_converge()
        self._feed_designations()
        self._strike_targets()
        self._sync_converge_headings()

        for sid, agent in self.agents.items():
            if self.mock:
                pos = self._mock_pos[sid]
                rel = agent.target_alt_m if self.swarm_launched and agent.phase.value != "ground" else 0
            else:
                link = self.links[sid]
                # vitesses après décollage ; converge → refresh plus souvent
                speed_period = 2.0 if agent.mission == "converge" else 10.0
                if (
                    not agent.crashed
                    and link.linked()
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
                anchor = self._converge_anchor(agent, target_pos)
                try:
                    tick_agent(
                        agent,
                        pos,
                        rel,
                        link,
                        self.home,
                        self.cfg,
                        anchor,
                        now,
                        self.swarm_launched,
                        self._target_fix(agent),
                    )
                except Exception:
                    log.debug("agent %s tick", sid, exc_info=True)
                # fallback cinématique seulement si pas de fix EKF après longtemps
                if (
                    self.swarm_launched
                    and not agent.crashed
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
                    not ctrl.crashed
                    and link.linked()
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
            if obj.state in (ObjectiveState.DRAFT, ObjectiveState.INTERRUPTED, ObjectiveState.REACHED):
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
            lat, lon, alt, hdg, gs = self._pin_wreck(sid, lat, lon, alt, hdg, gs)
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
            lat, lon, alt_t, hdg, gs = self._pin_wreck(tid, lat, lon, alt_t, hdg, gs)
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
            elif agent is not None and agent.crashed:
                d["satcom"] = False
                d["mesh_reachable"] = False
                d["mesh_peers"] = 0
                d["mesh_tx"] = False
                d["mesh_isolated"] = False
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
            "ground": [s.to_dict() for s in self._ground_list()],
            "fleet": {
                "copters": int(self.cfg["copters"]),
                "planes": int(self.cfg["planes"]),
                "targets": len(self.targets),
                "swarm": len(self.agents),
            },
            "battery": self.battery,
            "mind": self.mind.snapshot(),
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
                # Un onglet qui ne lit plus ne doit pas remplir les buffers noyau
                # (ENOBUFS) : ça fige le SITL derrière.
                try:
                    self.connection.settimeout(1.0)
                    self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
                except OSError:
                    pass
                try:
                    while True:
                        data = json.dumps(orch.snapshot())
                        self.wfile.write(f"data: {data}\n\n".encode())
                        self.wfile.flush()
                        time.sleep(0.25)
                except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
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
            if self.path == "/api/battery":
                try:
                    orch.update_battery(body)
                    self._json(200, {"ok": True, "battery": orch.battery})
                except (TypeError, ValueError) as e:
                    self._json(400, {"error": str(e) or "batterie invalide"})
                return
            if self.path == "/api/battery/recharge":
                orch.recharge_batteries()
                self._json(200, {"ok": True})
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
            if self.path == "/api/ground":
                try:
                    site = orch.add_ground(
                        str(body.get("kind") or ""),
                        float(body["lat"]),
                        float(body["lon"]),
                    )
                    self._json(200, {"ok": True, "site": site.to_dict()})
                except (KeyError, TypeError, ValueError) as e:
                    self._json(400, {"error": str(e) or "cible au sol invalide"})
                return
            if self.path == "/api/ground/remove":
                try:
                    orch.remove_ground(str(body.get("id") or ""))
                    self._json(200, {"ok": True})
                except ValueError as e:
                    self._json(400, {"error": str(e)})
                return
            if self.path == "/api/view":
                try:
                    orch.set_view(body)
                    self._json(200, {"ok": True})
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

    def loop():
        while True:
            try:
                # Pas de _lock ici : un send TCP ne doit pas bloquer /api/mission.
                orch.tick()
            except Exception:
                log.exception("tick")
            time.sleep(0.05)

    # tick seulement après bind : un échec de port ne laisse pas de TCP SITL orphelins
    threading.Thread(target=loop, daemon=True, name="tick").start()
    log.info("http://%s:%s/viewer/index.html (mock=%s dev=%s)", host, port, mock, dev)
    try:
        httpd.serve_forever()
    finally:
        httpd.server_close()
        for link in list(orch.links.values()):
            link.reset_for_sitl_restart()


def load_dotenv() -> None:
    """Charge .env local sans écraser l'environnement déjà défini."""
    path = ROOT / ".env"
    if not path.is_file():
        return
    for raw in path.read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, _, val = line.partition("=")
        key = key.strip()
        val = val.strip().strip("'").strip('"')
        if key and key not in os.environ:
            os.environ[key] = val


def load_config() -> dict:
    load_dotenv()
    with open(ROOT / "config.yaml") as f:
        cfg = yaml.safe_load(f)
    cfg["sitl"]["ardupilot_dir"] = os.path.expanduser(cfg["sitl"]["ardupilot_dir"])
    return cfg
