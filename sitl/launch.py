#!/usr/bin/env python3
"""Lance / arrête les instances SITL headless."""
from __future__ import annotations

import argparse
import os
import signal
import subprocess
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
from sitl.vehicle import PID_FILE, spawn_vehicle

LOG_DIR = ROOT / "sitl" / "logs"


def load_config() -> dict:
    with open(ROOT / "config.yaml") as f:
        cfg = yaml.safe_load(f)
    cfg["sitl"]["ardupilot_dir"] = os.path.expanduser(cfg["sitl"]["ardupilot_dir"])
    return cfg


def launch_all(cfg: dict) -> list[int]:
    members = load_members(cfg)
    PID_FILE.unlink(missing_ok=True)
    pids: list[int] = []
    for m in members_sorted(members):
        pids.append(
            spawn_vehicle(cfg, m.vehicle, m.instance, m.sysid, record_pid=False, role=m.role)
        )
    PID_FILE.write_text("\n".join(str(x) for x in pids))
    from fleet.sitl_layout import mavlink_tcp_port

    ports = [mavlink_tcp_port(m.instance, cfg) for m in members]
    print(f"SITL lancé: {len(pids)} processus, MAVLink TCP {ports}")
    time.sleep(1.0)
    _notify_orchestrator_reconnect(cfg)
    return pids


def stop_all() -> None:
    if PID_FILE.exists():
        for line in PID_FILE.read_text().splitlines():
            try:
                os.kill(int(line.strip()), signal.SIGTERM)
            except ProcessLookupError:
                pass
        PID_FILE.unlink(missing_ok=True)
    for name in ("arducopter", "arduplane"):
        subprocess.run(["pkill", "-9", "-f", f"build/sitl/bin/{name}"], check=False)
    time.sleep(1.0)
    print("SITL arrêté")


def wait_orchestrator(cfg: dict, timeout_s: float = 30.0) -> bool:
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
    args = parser.parse_args()
    if args.action == "stop":
        stop_all()
        return
    cfg = load_config()
    stop_all()
    if not wait_orchestrator(cfg):
        print(
            "Orchestrateur injoignable. Lancer d'abord: ./scripts/dev.sh (ou python main.py)",
            file=sys.stderr,
        )
        sys.exit(1)
    launch_all(cfg)


if __name__ == "__main__":
    main()
