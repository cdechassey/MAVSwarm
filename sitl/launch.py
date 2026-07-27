#!/usr/bin/env python3
"""Lance / arrête les instances SITL headless. start tue tout SITL machine puis spawn."""
from __future__ import annotations

import argparse
import os
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

_venv = ROOT / ".venv"
_venv_py = _venv / "bin" / "python"
if _venv_py.is_file() and Path(sys.prefix).resolve() != _venv.resolve():
    os.execv(_venv_py, [_venv_py, str(Path(__file__).resolve()), *sys.argv[1:]])

import yaml

from fleet.fleet_spec import load_members
from fleet.sitl_layout import members_sorted
from sitl.vehicle import kill_all_sitl, spawn_vehicle, write_pid_file


def load_config() -> dict:
    with open(ROOT / "config.yaml") as f:
        cfg = yaml.safe_load(f)
    cfg["sitl"]["ardupilot_dir"] = os.path.expanduser(cfg["sitl"]["ardupilot_dir"])
    return cfg


def launch_all(cfg: dict, reset: bool = False) -> list[int]:
    members = load_members(cfg)
    killed = kill_all_sitl()
    pids: list[int] = []
    for m in members_sorted(members):
        pid = spawn_vehicle(
            cfg,
            m.vehicle,
            m.instance,
            m.sysid,
            record_pid=False,
            role=m.role,
            restart=True,
        )
        pids.append(pid)
    write_pid_file(pids)
    print(f"SITL wipe {killed} process, {len(pids)} lancés, MAVLink TCP")
    _notify_orchestrator_reconnect(cfg)
    return pids


def stop_all() -> None:
    n = kill_all_sitl()
    time.sleep(0.3)
    print(f"SITL arrêté ({n} process)")


def wait_orchestrator(cfg: dict, timeout_s: float = 8.0) -> bool:
    port = int(cfg["server"]["port"])
    url = f"http://127.0.0.1:{port}/api/state"
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        try:
            with urllib.request.urlopen(url, timeout=1.5) as r:
                if r.status == 200:
                    return True
        except (urllib.error.URLError, TimeoutError, OSError):
            pass
        time.sleep(0.3)
    return False


def _notify_orchestrator_reconnect(cfg: dict) -> None:
    if not wait_orchestrator(cfg):
        print("Orchestrateur absent — SITL ok, reconnect plus tard")
        return
    url = f"http://127.0.0.1:{int(cfg['server']['port'])}/api/mavlink/reconnect"
    try:
        req = urllib.request.Request(url, data=b"{}", method="POST")
        urllib.request.urlopen(req, timeout=5)
        print("Orchestrateur MAVLink reconnecté")
    except (urllib.error.URLError, TimeoutError, OSError) as e:
        print(f"Reconnect orchestrateur échoué: {e}", file=sys.stderr)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["start", "stop"])
    parser.add_argument(
        "--reset",
        action="store_true",
        help="No-op : start tue déjà tout SITL/ArduPilot machine.",
    )
    args = parser.parse_args()
    if args.action == "stop":
        stop_all()
        return
    launch_all(load_config(), reset=args.reset)


if __name__ == "__main__":
    main()
