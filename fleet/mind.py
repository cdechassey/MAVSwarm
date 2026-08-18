"""Mind essaim — une session par SITL, règles JSON, file OpenRouter unique."""
from __future__ import annotations

import json
import logging
import queue
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Any

from fleet.mesh_net import SAT_MESH, horiz_m

log = logging.getLogger(__name__)

KIND_FIX, KIND_CLAIM, KIND_BATT, KIND_SUMMARY = 1, 2, 3, 4
_ACTIONS = (
    "claim_nearest",
    "release_target",
    "share",
    "leave_mesh",
    "form_submesh",
    "rejoin",
)
_SHARE = ("fix", "claim", "battery")
_WEIGHTS = ("w_dist", "w_batt", "w_crowd", "w_close")
_LABEL = {
    "claim_nearest": "claim",
    "release_target": "relâche",
    "share": "partage",
    "leave_mesh": "solo",
    "form_submesh": "sous-mesh",
    "rejoin": "retour",
}

DEFAULT_RULES: dict[str, Any] = {
    "w_dist": 1.0,
    "w_batt": 0.35,
    "w_crowd": 0.8,
    "w_close": 0.25,
    "max_per_target": 2,
    "share": ["fix", "claim", "battery"],
    "order": list(_ACTIONS),
    "leave_if_isolated": True,
    "submesh_if_dist_m": 180.0,
    "rejoin_if_parent_peer": True,
    "release_if_crowd_gt": 3,
}

RULES_PROMPT = """Tu es le cerveau d'un drone d'essaim. Réponds UNIQUEMENT un JSON règles, sans markdown.
Schéma:
{"w_dist":1,"w_batt":0.35,"w_crowd":0.8,"w_close":0.25,"max_per_target":2,"share":["fix","claim","battery"],"order":["claim_nearest","release_target","share","leave_mesh","form_submesh","rejoin"],"leave_if_isolated":true,"submesh_if_dist_m":180,"rejoin_if_parent_peer":true,"release_if_crowd_gt":3}
Objectif: fiabilité et vitesse d'interception. Pool = ★ air + cibles sol (radar/usine). Ajuste poids, seuils, ordre. Pas d'autre clé."""


@dataclass(frozen=True)
class TargetHint:
    sysid: int
    lat: float
    lon: float
    ground_id: str | None = None


@dataclass
class LocalView:
    sysid: int
    lat: float
    lon: float
    batt: float
    mission: str | None
    mesh_id: int
    parent_mesh_id: int
    mesh_relay: bool
    satcom: bool
    mesh_reachable: bool
    rf: list[int]
    engage: int | None
    ground_id: str | None
    targets: list[TargetHint]
    mesh_of: dict[int, int]
    gateway: int | None = None
    near_sat: list[int] = field(default_factory=list)
    ttl: int = 3


@dataclass(frozen=True)
class MindMsg:
    origin: int
    ttl: int
    kind: int
    target: int
    batt: int
    mesh_id: int
    lat: float
    lon: float
    extra: int = 0


@dataclass
class Decision:
    engage_sysid: int | None
    mesh_id: int
    parent_mesh_id: int
    mesh_relay: bool
    outbound: list[MindMsg]
    label: str = ""


@dataclass
class Session:
    sysid: int
    rules: dict[str, Any] = field(default_factory=lambda: dict(DEFAULT_RULES))
    inbox: list[MindMsg] = field(default_factory=list)
    known: dict[int, TargetHint] = field(default_factory=dict)
    claims: dict[int, int] = field(default_factory=dict)
    crowds: dict[int, int] = field(default_factory=dict)
    last_dist: dict[int, float] = field(default_factory=dict)
    dirty: bool = True
    queued: bool = False
    last_prompt_at: float = 0.0
    last_share_at: float = 0.0
    last_mission: str | None = None
    last_mesh: int = SAT_MESH
    facts: str = ""
    last_facts: str = ""
    last_reply: str = ""
    last_error: str = ""


def sanitize_rules(raw: Any) -> dict[str, Any] | None:
    if not isinstance(raw, dict):
        return None
    out = dict(DEFAULT_RULES)
    for k in _WEIGHTS:
        if k not in raw:
            continue
        try:
            out[k] = max(0.0, min(5.0, float(raw[k])))
        except (TypeError, ValueError):
            pass
    if "max_per_target" in raw:
        try:
            out["max_per_target"] = max(1, min(8, int(raw["max_per_target"])))
        except (TypeError, ValueError):
            pass
    if "release_if_crowd_gt" in raw:
        try:
            out["release_if_crowd_gt"] = max(1, min(12, int(raw["release_if_crowd_gt"])))
        except (TypeError, ValueError):
            pass
    if "submesh_if_dist_m" in raw:
        try:
            out["submesh_if_dist_m"] = max(40.0, min(2000.0, float(raw["submesh_if_dist_m"])))
        except (TypeError, ValueError):
            pass
    if "share" in raw and isinstance(raw["share"], list):
        out["share"] = [s for s in raw["share"] if s in _SHARE]
    if "order" in raw and isinstance(raw["order"], list):
        seen: list[str] = []
        for a in raw["order"]:
            if a in _ACTIONS and a not in seen:
                seen.append(a)
        if seen:
            out["order"] = seen
    if "leave_if_isolated" in raw:
        out["leave_if_isolated"] = bool(raw["leave_if_isolated"])
    if "rejoin_if_parent_peer" in raw:
        out["rejoin_if_parent_peer"] = bool(raw["rejoin_if_parent_peer"])
    return out


def pack_msg(msg: MindMsg) -> bytes:
    return struct.pack(
        "<6B2iB",
        msg.origin & 0xFF,
        msg.ttl & 0xFF,
        msg.kind & 0xFF,
        msg.target & 0xFF,
        msg.batt & 0xFF,
        msg.mesh_id & 0xFF,
        int(msg.lat * 1e7),
        int(msg.lon * 1e7),
        msg.extra & 0xFF,
    )


def unpack_msg(data: bytes) -> MindMsg | None:
    if len(data) < 15:
        return None
    origin, ttl, kind, target, batt, mesh_id, ilat, ilon, extra = struct.unpack_from(
        "<6B2iB", data
    )
    return MindMsg(
        origin, ttl, kind, target, batt, mesh_id, ilat / 1e7, ilon / 1e7, extra
    )


def merge_routes(parts: list[dict[int, list[MindMsg]]]) -> dict[int, list[MindMsg]]:
    inbox: dict[int, list[MindMsg]] = {}
    for part in parts:
        for sid, msgs in part.items():
            inbox.setdefault(sid, []).extend(msgs)
    return inbox


def route_mail(
    origin: int,
    msg: MindMsg,
    rf: dict[int, list[int]],
    mesh_of: dict[int, int],
) -> dict[int, list[MindMsg]]:
    """Flood même mesh, ttl hops. Résumé seul vers le parent (mesh_id du msg)."""
    inbox: dict[int, list[MindMsg]] = {}
    dest = msg.mesh_id
    if mesh_of.get(origin, SAT_MESH) == dest:
        frontier = list(rf.get(origin, []))
    else:
        frontier = [n for n in rf.get(origin, []) if mesh_of.get(n, SAT_MESH) == dest]
    seen = {origin}
    q: list[tuple[int, int]] = []
    for v in frontier:
        if v in seen or mesh_of.get(v, SAT_MESH) != dest:
            continue
        seen.add(v)
        hop = MindMsg(
            msg.origin, msg.ttl, msg.kind, msg.target, msg.batt, msg.mesh_id,
            msg.lat, msg.lon, msg.extra,
        )
        inbox.setdefault(v, []).append(hop)
        q.append((v, msg.ttl - 1))
    while q:
        u, ttl = q.pop()
        if ttl <= 0:
            continue
        for v in rf.get(u, []):
            if v in seen or mesh_of.get(v, SAT_MESH) != dest:
                continue
            seen.add(v)
            hop = MindMsg(
                msg.origin, ttl, msg.kind, msg.target, msg.batt, msg.mesh_id,
                msg.lat, msg.lon, msg.extra,
            )
            inbox.setdefault(v, []).append(hop)
            q.append((v, ttl - 1))
    return inbox


def _crowd(claims: dict[int, int], tid: int) -> int:
    return sum(1 for t in claims.values() if t == tid)


def _eval(session: Session, view: LocalView, now: float) -> Decision:
    rules = session.rules
    here = (view.lat, view.lon)
    isolated = (not view.mesh_reachable) and view.mesh_id == SAT_MESH and not view.satcom
    parent_peers = [n for n in view.rf if view.mesh_of.get(n, SAT_MESH) == view.parent_mesh_id]
    sat_peers = [n for n in view.rf if view.mesh_of.get(n, SAT_MESH) == SAT_MESH]

    for msg in session.inbox:
        if msg.kind == KIND_FIX and msg.target:
            session.known[msg.target] = TargetHint(msg.target, msg.lat, msg.lon)
        elif msg.kind == KIND_CLAIM and msg.origin and msg.target:
            session.claims[msg.origin] = msg.target
        elif msg.kind == KIND_SUMMARY:
            if msg.target:
                session.crowds[msg.target] = max(session.crowds.get(msg.target, 0), msg.extra)
            session.claims[msg.origin] = msg.target
    session.inbox.clear()

    if view.mission != "converge":
        return Decision(view.engage, SAT_MESH, SAT_MESH, False, [], "")

    hints = list(view.targets)
    if not hints and (view.mesh_reachable or view.satcom):
        hints = list(session.known.values())
    for h in hints:
        session.known[h.sysid] = h

    engage = view.engage
    mesh_id = view.mesh_id
    parent = view.parent_mesh_id
    relay = view.mesh_relay
    was_split = view.mesh_id != SAT_MESH
    fired: list[str] = []
    outbound: list[MindMsg] = []
    claims = dict(session.claims)
    claims[view.sysid] = engage or 0

    def score(tid: int, lat: float, lon: float) -> float:
        dist = horiz_m(here, (lat, lon))
        prev = session.last_dist.get(tid)
        closing = (prev - dist) if prev is not None and prev > dist else 0.0
        session.last_dist[tid] = dist
        crowd = _crowd(claims, tid) + session.crowds.get(tid, 0)
        return (
            float(rules["w_dist"]) * dist
            - float(rules["w_batt"]) * view.batt
            + float(rules["w_crowd"]) * crowd
            - float(rules["w_close"]) * closing
        )

    def best_target() -> int | None:
        cap = int(rules["max_per_target"])
        ranked: list[tuple[float, int]] = []
        for h in hints:
            hunters = _crowd(claims, h.sysid)
            if hunters >= cap and claims.get(view.sysid) != h.sysid:
                continue
            ranked.append((score(h.sysid, h.lat, h.lon), h.sysid))
        if not ranked:
            return engage if engage and any(h.sysid == engage for h in hints) else None
        ranked.sort()
        best = ranked[0][1]
        if engage and any(s == engage for _, s in ranked):
            cur = next(sc for sc, s in ranked if s == engage)
            if cur <= ranked[0][0] * 1.2:
                return engage
        return best

    def pack() -> list[int]:
        return [n for n in view.rf if claims.get(n) == engage and engage]

    for action in rules.get("order", _ACTIONS):
        if action == "claim_nearest":
            pick = best_target()
            if pick != engage:
                engage = pick
                claims[view.sysid] = pick or 0
                fired.append(action)
        elif action == "release_target" and engage:
            hunters = [h for h, t in claims.items() if t == engage]
            if len(hunters) > int(rules["release_if_crowd_gt"]) and view.sysid != min(hunters):
                engage = None
                claims[view.sysid] = 0
                fired.append(action)
        elif (
            action == "leave_mesh"
            and rules.get("leave_if_isolated")
            and isolated
            and not view.satcom
        ):
            mates = [n for n in pack() if n != view.gateway]
            mesh_id = min([view.sysid, *mates])
            parent = SAT_MESH
            relay = False
            fired.append(action)
        elif (
            action == "form_submesh"
            and mesh_id == SAT_MESH
            and engage
            and not isolated
            and not view.satcom
        ):
            dist = 0.0
            for h in hints:
                if h.sysid == engage:
                    dist = horiz_m(here, (h.lat, h.lon))
                    break
            mates = [n for n in pack() if n != view.gateway]
            stretched = view.gateway not in view.rf
            if dist >= float(rules["submesh_if_dist_m"]) and stretched and (mates or view.rf):
                mesh_id = min([view.sysid, *mates])
                parent = SAT_MESH
                relay = any(n in view.near_sat for n in view.rf)
                fired.append(action)
        elif action == "rejoin" and rules.get("rejoin_if_parent_peer") and was_split:
            peers = parent_peers if parent != SAT_MESH else sat_peers
            if peers:
                mesh_id = SAT_MESH
                parent = SAT_MESH
                relay = False
                fired.append(action)
        elif action == "share":
            if now - session.last_share_at < 0.5:
                continue
            session.last_share_at = now
            kinds = set(rules.get("share") or [])
            ttl = view.ttl
            batt = max(0, min(255, int(view.batt)))
            if "fix" in kinds:
                for h in hints[:4]:
                    outbound.append(
                        MindMsg(view.sysid, ttl, KIND_FIX, h.sysid, batt, mesh_id, h.lat, h.lon)
                    )
            if "claim" in kinds and engage:
                outbound.append(
                    MindMsg(
                        view.sysid, ttl, KIND_CLAIM, engage, batt, mesh_id, view.lat, view.lon
                    )
                )
            if "battery" in kinds:
                outbound.append(
                    MindMsg(
                        view.sysid, ttl, KIND_BATT, engage or 0, batt, mesh_id, view.lat, view.lon
                    )
                )
            if relay:
                outbound.append(
                    MindMsg(
                        view.sysid,
                        ttl,
                        KIND_SUMMARY,
                        engage or 0,
                        batt,
                        parent,
                        view.lat,
                        view.lon,
                        extra=1 + len(pack()),
                    )
                )
            fired.append(action)

    session.claims = {k: v for k, v in claims.items() if v}
    pref = [a for a in fired if a in ("leave_mesh", "form_submesh", "rejoin", "claim_nearest", "release_target")]
    tag = (pref or fired or [""])[0]
    label = _LABEL.get(tag, tag)
    return Decision(engage, mesh_id, parent, relay, outbound, label)


def _facts(view: LocalView, session: Session) -> str:
    tg = ",".join(
        f"{('sol:' + h.ground_id) if h.ground_id else h.sysid}:{int(horiz_m((view.lat, view.lon), (h.lat, h.lon)))}m"
        for h in view.targets[:6]
    )
    cl = ",".join(f"{a}:{t}" for a, t in list(session.claims.items())[:8])
    return (
        f"sid={view.sysid} mesh={view.mesh_id} batt={int(view.batt)} "
        f"engage={view.engage or 0} peers={len(view.rf)} reachable={int(view.mesh_reachable)} "
        f"targets={tg or '-'} claims={cl or '-'}"
    )


class Mind:
    def __init__(self, cfg: dict):
        mind = cfg.get("mind") or {}
        self.enabled = bool(mind.get("enabled", True))
        self.interval_s = float(mind.get("interval_s", 20))
        self.timeout_s = float(mind.get("timeout_s", 20))
        self.ttl = int(mind.get("ttl", 3))
        self.model = str((cfg.get("openrouter") or {}).get("model") or "")
        self.sessions: dict[int, Session] = {}
        self._lock = threading.Lock()
        self._q: queue.Queue[int] = queue.Queue()
        self._stop = False
        if self.enabled:
            threading.Thread(target=self._worker, daemon=True, name="mind-or").start()

    def snapshot(self) -> dict[str, Any]:
        from fleet import ai as or_ai

        now = time.time()
        with self._lock:
            sessions = [
                {
                    "sysid": sid,
                    "queued": s.queued,
                    "dirty": s.dirty,
                    "mission": s.last_mission,
                    "mesh_id": s.last_mesh,
                    "facts": s.facts,
                    "rules": s.rules,
                    "reply": s.last_reply,
                    "error": s.last_error,
                    "prompt_age_s": round(now - s.last_prompt_at, 1) if s.last_prompt_at else None,
                }
                for sid, s in sorted(self.sessions.items())
            ]
            queued = sum(1 for s in self.sessions.values() if s.queued)
        flying = or_ai.inflight()
        key = or_ai.has_key()
        if not self.enabled:
            status = "off"
        elif not key:
            status = "clé absente — eval local, aucun POST"
        elif flying:
            who = flying.get("sysid")
            status = f"POST {flying.get('kind')}{f' #{who}' if who else ''}…"
        elif queued:
            status = f"file {queued}"
        else:
            status = "prêt"
        return {
            "enabled": self.enabled,
            "model": self.model,
            "key": key,
            "interval_s": self.interval_s,
            "timeout_s": self.timeout_s,
            "queue": queued,
            "busy": flying is not None,
            "inflight": flying,
            "status": status,
            "sessions": sessions,
            "calls": or_ai.call_log(),
        }

    def reset(self) -> None:
        with self._lock:
            self.sessions.clear()

    def drop(self, sysid: int) -> None:
        with self._lock:
            self.sessions.pop(sysid, None)

    def mark(self, sysid: int) -> None:
        with self._lock:
            s = self.sessions.get(sysid)
            if s is not None:
                s.dirty = True

    def deliver(self, inbox: dict[int, list[MindMsg]]) -> None:
        with self._lock:
            for sid, msgs in inbox.items():
                s = self.sessions.get(sid)
                if s is None:
                    continue
                s.inbox.extend(msgs)

    def tick(self, views: dict[int, LocalView], now: float) -> dict[int, Decision]:
        out: dict[int, Decision] = {}
        with self._lock:
            live = set(views)
            for sid in list(self.sessions):
                if sid not in live:
                    self.sessions.pop(sid, None)
            for sid, view in views.items():
                view.ttl = self.ttl
                s = self.sessions.get(sid)
                if s is None:
                    s = Session(sid)
                    self.sessions[sid] = s
                if view.mission == "converge" and s.last_mission != "converge":
                    s.dirty = True
                if view.mesh_id != s.last_mesh:
                    s.dirty = True
                if s.claims.get(sid) and s.claims[sid] not in {h.sysid for h in view.targets}:
                    if view.mesh_reachable or view.satcom:
                        s.dirty = True
                s.last_mission = view.mission
                s.last_mesh = view.mesh_id
                out[sid] = _eval(s, view, now)
                s.facts = _facts(view, s)
                if view.mission == "converge" and self._want_prompt(s, now):
                    s.queued = True
                    s.dirty = False
                    self._q.put(sid)
        return out

    def _want_prompt(self, s: Session, now: float) -> bool:
        if s.queued:
            return False
        from fleet.ai import has_key

        if not has_key():
            s.last_error = "clé absente"
            return False
        if s.dirty:
            return True
        return now - s.last_prompt_at >= self.interval_s

    def _worker(self) -> None:
        while not self._stop:
            try:
                sid = self._q.get(timeout=0.5)
            except queue.Empty:
                continue
            self._prompt(sid)

    def _prompt(self, sid: int) -> None:
        with self._lock:
            s = self.sessions.get(sid)
            if s is None:
                return
            facts = s.facts
            hist_u, hist_a = s.last_facts, s.last_reply
        if not facts:
            with self._lock:
                if sid in self.sessions:
                    self.sessions[sid].queued = False
            return
        messages = [{"role": "system", "content": RULES_PROMPT}]
        if hist_u and hist_a:
            messages.append({"role": "user", "content": hist_u})
            messages.append({"role": "assistant", "content": hist_a})
        messages.append({"role": "user", "content": facts})
        new: dict[str, Any] | None = None
        err = ""
        try:
            from fleet.ai import complete, parse_json_from_text

            text = complete(
                messages,
                self.model,
                temperature=0.2,
                timeout=self.timeout_s,
                kind="mind",
                sysid=sid,
            )
            new = sanitize_rules(parse_json_from_text(text))
            if new is None:
                err = "JSON règles invalide"
        except Exception as e:
            err = str(e)[:180]
            log.debug("mind OpenRouter sysid %s", sid, exc_info=True)
        with self._lock:
            s = self.sessions.get(sid)
            if s is None:
                return
            if new:
                s.rules = new
                s.last_reply = json.dumps(new, separators=(",", ":"))
                s.last_error = ""
            else:
                s.last_error = err or "échec"
            s.last_facts = facts
            s.last_prompt_at = time.time()
            s.queued = False


__all__ = [
    "Mind",
    "LocalView",
    "TargetHint",
    "MindMsg",
    "Decision",
    "merge_routes",
    "pack_msg",
    "unpack_msg",
    "route_mail",
]
