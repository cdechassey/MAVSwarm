"""Lancement d'une instance SITL (partagé launch + orchestrateur)."""
from __future__ import annotations

import fcntl
import os
import shlex
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOG_DIR = ROOT / "sitl" / "logs"
PID_FILE = ROOT / ".sitl_pids"
LOCK_FILE = ROOT / ".sitl.lock"

_SITL_BINS = frozenset({"arducopter", "arduplane", "ardurover", "ardusub", "antennatracker"})


def listening_tcp_ports() -> set[int]:
    """Ports TCP LISTEN — sans connect (SERIAL0 SITL = 1 client)."""
    try:
        out = subprocess.run(
            ["lsof", "-nP", "-iTCP", "-sTCP:LISTEN"],
            capture_output=True,
            text=True,
            check=False,
            timeout=2,
        ).stdout
    except (FileNotFoundError, subprocess.TimeoutExpired, OSError):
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


def instance_pids(instance: int) -> list[int]:
    """Tous les SITL de cette instance, y compris le shell. -I1 ne touche pas -I10."""
    token = f"-I{instance}"
    try:
        out = subprocess.run(
            ["ps", "-ax", "-o", "pid=,command="],
            capture_output=True,
            text=True,
            check=False,
            timeout=2,
        ).stdout
    except (OSError, subprocess.TimeoutExpired):
        return []
    pids: list[int] = []
    for line in out.splitlines():
        pid_s, _, cmd = line.strip().partition(" ")
        if not pid_s.isdigit() or token not in cmd.split():
            continue
        if "arducopter" not in cmd and "arduplane" not in cmd:
            continue
        pids.append(int(pid_s))
    return pids


def sitl_ensure_action(*, listening: bool, has_process: bool, restart: bool) -> str:
    """reuse | respawn | spawn — un seul process par instance."""
    if restart or (has_process and not listening):
        return "respawn"
    if listening:
        return "reuse"
    return "spawn"


@contextmanager
def _instance_lock():
    LOCK_FILE.touch()
    fh = open(LOCK_FILE, "a")
    try:
        fcntl.flock(fh, fcntl.LOCK_EX)
        yield
    finally:
        fcntl.flock(fh, fcntl.LOCK_UN)
        fh.close()


def sitl_process_pids() -> list[int]:
    """Tous les ArduPilot/SITL de la machine (pas l'orch Python)."""
    try:
        out = subprocess.run(
            ["ps", "-ax", "-o", "pid=,command="],
            capture_output=True,
            text=True,
            check=False,
            timeout=2,
        ).stdout
    except (OSError, subprocess.TimeoutExpired):
        return []
    me = {os.getpid(), os.getppid()}
    pids: list[int] = []
    for line in out.splitlines():
        pid_s, _, cmd = line.strip().partition(" ")
        if not pid_s.isdigit():
            continue
        pid = int(pid_s)
        if pid in me:
            continue
        names = {Path(tok).name.lower() for tok in cmd.split()}
        if names & _SITL_BINS:
            pids.append(pid)
            continue
        norm = cmd.replace("\\", "/")
        if "build/sitl/bin/" in norm or "sim_vehicle.py" in norm:
            pids.append(pid)
    return pids


def kill_all_sitl() -> int:
    """SIGKILL tout SITL/ArduPilot machine. SERIAL0 propre avant un launch."""
    n = 0
    for _ in range(25):
        pids = sitl_process_pids()
        if not pids:
            break
        for pid in pids:
            try:
                os.kill(pid, 9)
                n += 1
            except OSError:
                pass
        time.sleep(0.08)
    PID_FILE.unlink(missing_ok=True)
    return n


def kill_instance(instance: int) -> None:
    """Tue l'instance même si elle n'écoute plus (doublon = simu figée)."""
    for _ in range(20):
        pids = instance_pids(instance)
        if not pids:
            return
        for pid in pids:
            try:
                os.kill(pid, 9)
            except OSError:
                pass
        time.sleep(0.1)


def listen_pid(port: int) -> int | None:
    """PID qui LISTEN sur ce port, ou None. Un seul lsof ciblé (pas tout le TCP)."""
    try:
        out = subprocess.run(
            ["lsof", "-nP", f"-iTCP:{port}", "-sTCP:LISTEN", "-t"],
            capture_output=True,
            text=True,
            check=False,
            timeout=2,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    for line in out.stdout.splitlines():
        line = line.strip()
        if line.isdigit():
            return int(line)
    return None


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
    restart: bool = False,
) -> int:
    """Un SITL par -I. Déjà LISTEN et pas restart → pid existant, pas de doublon."""
    from fleet.sitl_layout import mavlink_tcp_port

    port = mavlink_tcp_port(instance, cfg)
    with _instance_lock():
        return _spawn_unlocked(
            cfg, vehicle, instance, sysid, port, record_pid, role, restart
        )


def _spawn_unlocked(
    cfg: dict,
    vehicle: str,
    instance: int,
    sysid: int,
    port: int,
    record_pid: bool,
    role: str,
    restart: bool,
) -> int:
    action = sitl_ensure_action(
        listening=listen_pid(port) is not None,
        has_process=bool(instance_pids(instance)),
        restart=restart,
    )
    if action == "reuse":
        pid = listen_pid(port)
        if pid is None:
            action = "spawn"
        else:
            if record_pid:
                _append_pid(pid)
            return pid
    if action == "respawn":
        kill_instance(instance)
        t0 = time.time()
        while listen_pid(port) is not None and time.time() - t0 < 3.0:
            kill_instance(instance)
            time.sleep(0.1)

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
    delay = float(cfg["sitl"].get("spawn_delay_s", 0.2))
    time.sleep(delay)
    t0 = time.time()
    while time.time() - t0 < 4.0:
        live = listen_pid(port)
        if live is not None:
            if record_pid:
                _append_pid(live)
            return live
        time.sleep(0.1)
    if record_pid:
        _append_pid(proc.pid)
    return proc.pid


def _append_pid(pid: int) -> None:
    seen: list[str] = []
    if PID_FILE.exists():
        for ln in PID_FILE.read_text().splitlines():
            s = ln.strip()
            if s and s not in seen:
                seen.append(s)
    p = str(int(pid))
    if p not in seen:
        seen.append(p)
    PID_FILE.write_text("\n".join(seen) + "\n")


def write_pid_file(pids: list[int]) -> None:
    seen: list[str] = []
    for pid in pids:
        s = str(int(pid))
        if s not in seen:
            seen.append(s)
    PID_FILE.write_text("\n".join(seen) + ("\n" if seen else ""))
