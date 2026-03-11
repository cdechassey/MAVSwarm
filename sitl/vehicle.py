"""Lancement d'une instance SITL (partagé launch + orchestrateur)."""
from __future__ import annotations

import os
import shlex
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOG_DIR = ROOT / "sitl" / "logs"
PID_FILE = ROOT / ".sitl_pids"


def listening_tcp_ports() -> set[int]:
    """Ports TCP LISTEN — sans connect (SERIAL0 SITL = 1 client)."""
    try:
        out = subprocess.run(
            ["lsof", "-nP", "-iTCP", "-sTCP:LISTEN"],
            capture_output=True,
            text=True,
            check=False,
        ).stdout
    except FileNotFoundError:
        return set()
    found: set[int] = set()
    for line in out.splitlines():
        if "LISTEN" not in line:
            continue
        for tok in line.split():
            if ":" not in tok:
                continue
            try:
                found.add(int(tok.rsplit(":", 1)[-1]))
            except ValueError:
                continue
    return found


def port_listening(port: int, cache: set[int] | None = None) -> bool:
    ports = listening_tcp_ports() if cache is None else cache
    return port in ports


def binaries(cfg: dict) -> tuple[Path, Path]:
    ap = Path(cfg["sitl"]["ardupilot_dir"]).expanduser()
    copter = ap / "build/sitl/bin/arducopter"
    plane = ap / "build/sitl/bin/arduplane"
    if not copter.exists() or not plane.exists():
        raise FileNotFoundError("Binaires SITL manquants (./waf copter plane)")
    return copter, plane


def spawn_vehicle(
    cfg: dict,
    vehicle: str,
    instance: int,
    sysid: int,
    record_pid: bool = True,
    role: str = "swarm",
) -> int:
    copter_bin, plane_bin = binaries(cfg)
    binary = copter_bin if vehicle == "copter" else plane_bin
    if role == "target":
        defaults = ROOT / "sitl/target.parm"
    elif vehicle == "copter":
        defaults = ROOT / "sitl/copter.parm"
    else:
        defaults = ROOT / "sitl/plane.parm"
    from fleet.geo import LatLon
    from fleet.sitl_layout import pad_home

    origin = LatLon(cfg["home"]["lat"], cfg["home"]["lon"], cfg["home"]["alt_m"])
    pad = pad_home(origin, instance, cfg)
    lat, lon, alt = pad.lat, pad.lon, pad.alt_m
    # frame +:json relatif au cwd binaire (FS SITL refuse les chemins absolus)
    if vehicle == "copter":
        src = ROOT / "sitl" / "copter_fast.json"
        dst = binary.parent / "copter_fast.json"
        if (not dst.exists()) or src.stat().st_mtime > dst.stat().st_mtime:
            dst.write_bytes(src.read_bytes())
        model = "+:copter_fast.json"
    else:
        model = "plane"
    cmd = [
        str(binary),
        f"-I{instance}",
        "--model",
        model,
        f"--speedup={cfg['sitl']['speedup']}",
        f"--defaults={defaults}",
        f"--home={lat},{lon},{alt},0",
        f"--sysid={sysid}",
    ]
    # wipe EEPROM → nos .parm s'appliquent (ARMING_CHECK 0, etc.)
    cmd.append("-w")
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOG_DIR / f"{binary.stem}_I{instance}.log"
    log_path.write_text("")
    line = " ".join(shlex.quote(c) for c in cmd)
    proc = subprocess.Popen(
        f"{line} >> {shlex.quote(str(log_path))} 2>&1",
        cwd=str(binary.parent),
        shell=True,
        env=os.environ.copy(),
        start_new_session=True,
    )
    if record_pid:
        _append_pid(proc.pid)
    delay = float(cfg["sitl"].get("spawn_delay_s", 0.2))
    time.sleep(delay)
    return proc.pid


def _append_pid(pid: int) -> None:
    existing = []
    if PID_FILE.exists():
        existing = [ln.strip() for ln in PID_FILE.read_text().splitlines() if ln.strip()]
    existing.append(str(pid))
    PID_FILE.write_text("\n".join(existing))
