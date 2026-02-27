"""Effectif dynamique — sysid, instance SITL, type."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Literal

ROOT = Path(__file__).resolve().parents[1]
RUNTIME_FILE = ROOT / ".fleet.runtime.json"

VehicleKind = Literal["copter", "plane"]
FleetRole = Literal["swarm", "target"]


@dataclass
class FleetMember:
    sysid: int
    instance: int
    vehicle: VehicleKind
    role: FleetRole = "swarm"


def target_sysids_from_cfg(cfg: dict) -> list[int]:
    """Liste des sysid cibles (★★…) — base = target_sysid, count = targets."""
    base = int(cfg.get("target_sysid", 100))
    n = max(1, int(cfg.get("targets", 1)))
    return [base + i for i in range(n)]


def members_from_config(cfg: dict) -> list[FleetMember]:
    out: list[FleetMember] = []
    inst = 0
    tids = set(target_sysids_from_cfg(cfg))
    sid = 1
    for _ in range(int(cfg["copters"])):
        while sid in tids:
            sid += 1
        out.append(FleetMember(sid, inst, "copter", "swarm"))
        inst += 1
        sid += 1
    tgt_v: VehicleKind = "plane" if str(cfg.get("target_vehicle", "copter")) == "plane" else "copter"
    for tid in target_sysids_from_cfg(cfg):
        out.append(FleetMember(tid, inst, tgt_v, "target"))
        inst += 1
    used = {m.sysid for m in out}
    for _ in range(int(cfg.get("planes", 0))):
        while sid in used or sid in tids:
            sid += 1
        out.append(FleetMember(sid, inst, "plane", "swarm"))
        used.add(sid)
        inst += 1
        sid += 1
    return out


def sync_config_counts(cfg: dict, members: list[FleetMember]) -> None:
    cfg["copters"] = sum(1 for m in members if m.role == "swarm" and m.vehicle == "copter")
    cfg["planes"] = sum(1 for m in members if m.role == "swarm" and m.vehicle == "plane")
    cfg["targets"] = sum(1 for m in members if m.role == "target")
    tids = [m.sysid for m in members if m.role == "target"]
    if tids:
        cfg["target_sysid"] = min(tids)


def next_sysid(members: list[FleetMember], target_sysid: int) -> int:
    used = {m.sysid for m in members}
    reserved = {m.sysid for m in members if m.role == "target"} | {int(target_sysid)}
    for sid in range(1, 250):
        if sid not in used and sid not in reserved:
            return sid
    raise ValueError("plus de sysid libre")


def next_instance(members: list[FleetMember]) -> int:
    if not members:
        return 0
    return max(m.instance for m in members) + 1


def load_members(cfg: dict) -> list[FleetMember]:
    if RUNTIME_FILE.is_file():
        try:
            data = json.loads(RUNTIME_FILE.read_text())
            return [FleetMember(**m) for m in data.get("members", [])]
        except (json.JSONDecodeError, TypeError, KeyError):
            pass
    return members_from_config(cfg)


def save_members(members: list[FleetMember]) -> None:
    RUNTIME_FILE.write_text(json.dumps({"members": [asdict(m) for m in members]}, indent=2) + "\n")
