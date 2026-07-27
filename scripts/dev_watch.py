#!/usr/bin/env python3
"""Dev : supervise main.py, restart sur crash / port mort / modif backend."""
from __future__ import annotations

import argparse
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VENV_PY = ROOT / ".venv" / "bin" / "python"
LOG = ROOT / "logs" / "orchestrator.log"
PID_FILE = ROOT / ".orch.pid"
REVISION = ROOT / ".dev_revision"
WATCH_ORCH = [
    ROOT / "fleet",
    ROOT / "config.yaml",
    ROOT / "main.py",
    ROOT / "sitl" / "launch.py",
    ROOT / "sitl" / "vehicle.py",
]
WATCH_UI = [ROOT / "viewer"]
POLL_S = 0.8
DEBOUNCE_S = 0.4
UNHEALTHY_RESTART_S = 3.0


def port() -> int:
    import yaml

    return int(yaml.safe_load((ROOT / "config.yaml").read_text())["server"]["port"])


def _mtime_tree(bases: list[Path]) -> dict[Path, float]:
    out: dict[Path, float] = {}
    for base in bases:
        if base.is_file():
            out[base] = base.stat().st_mtime
            continue
        if not base.is_dir():
            continue
        for p in base.rglob("*"):
            if not p.is_file():
                continue
            if any(part in {".pyc", "__pycache__", "logs"} or part.endswith(".log") for part in p.parts):
                continue
            if p.suffix == ".log":
                continue
            out[p] = p.stat().st_mtime
    return out


def write_revision() -> None:
    REVISION.write_text(str(time.time()))


def listen_pids(p: int) -> list[int]:
    """PIDs qui ÉCOUTENT :p — pas les clients TCP (Cursor/browser faussent lsof -ti :p)."""
    try:
        out = subprocess.run(
            ["lsof", "-nP", f"-iTCP:{p}", "-sTCP:LISTEN", "-t"],
            capture_output=True,
            text=True,
            check=False,
        )
    except FileNotFoundError:
        return []
    pids: list[int] = []
    for line in out.stdout.splitlines():
        line = line.strip()
        if line.isdigit():
            pids.append(int(line))
    return pids


def kill_port_listeners(p: int) -> None:
    for pid in listen_pids(p):
        subprocess.run(["kill", "-9", str(pid)], check=False)


def wait_port_free(p: int, timeout_s: float = 8.0) -> bool:
    """Ne pas relancer tant que l'ancien LISTEN tient le port (process stuck in exit)."""
    kill_port_listeners(p)
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        if not listen_pids(p):
            return True
        kill_port_listeners(p)
        time.sleep(0.25)
    return not listen_pids(p)


class _PidProc:
    """Process déjà lancé (adopté) — poll via kill(pid, 0)."""

    def __init__(self, pid: int) -> None:
        self.pid = pid
        self.returncode: int | None = None

    def poll(self) -> int | None:
        try:
            import os

            os.kill(self.pid, 0)
            return None
        except OSError:
            self.returncode = 1
            return 1

    def terminate(self) -> None:
        subprocess.run(["kill", str(self.pid)], check=False)

    def kill(self) -> None:
        subprocess.run(["kill", "-9", str(self.pid)], check=False)


class Supervisor:
    def __init__(self, mock: bool) -> None:
        self.mock = mock
        self.proc: subprocess.Popen | None = None
        self._log_fh = None
        self._unhealthy_since: float | None = None
        self._starting = False

    def _cmd(self) -> list[str]:
        cmd = [str(VENV_PY), str(ROOT / "main.py"), "--dev"]
        if self.mock:
            cmd.append("--mock")
        return cmd

    def healthy(self) -> bool:
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port()}/api/health", timeout=2.0) as r:
                return r.status == 200
        except (urllib.error.URLError, TimeoutError, OSError):
            return False

    def stop(self) -> None:
        pid_file = None
        if PID_FILE.exists():
            try:
                pid_file = int(PID_FILE.read_text().strip())
            except ValueError:
                pid_file = None
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            for _ in range(30):
                if self.proc.poll() is not None:
                    break
                time.sleep(0.1)
            if self.proc.poll() is None:
                self.proc.kill()
        elif pid_file:
            subprocess.run(["kill", str(pid_file)], check=False)
        self.proc = None
        if self._log_fh:
            self._log_fh.close()
            self._log_fh = None
        PID_FILE.unlink(missing_ok=True)
        kill_port_listeners(port())
        time.sleep(0.15)

    def _adopt_running(self) -> bool:
        """Si main.py écoute déjà :port, adopter (évite ERR_CONNECTION_REFUSED au boot)."""
        if not self.healthy():
            return False
        pids = listen_pids(port())
        if not pids:
            return False
        pid = pids[0]
        self.proc = _PidProc(pid)  # type: ignore[assignment]
        PID_FILE.write_text(str(pid))
        print(f"[dev_watch] déjà up pid {pid}", flush=True)
        self._unhealthy_since = None
        return True

    def start(self, *, force: bool = False) -> None:
        self._starting = True
        try:
            if not force and self._adopt_running():
                return
            self.stop()
            if not wait_port_free(port()):
                print(f"[dev_watch] port {port()} encore pris, retry", flush=True)
                return
            write_revision()
            LOG.parent.mkdir(parents=True, exist_ok=True)
            self._log_fh = open(LOG, "a")
            self.proc = subprocess.Popen(
                self._cmd(),
                cwd=ROOT,
                stdout=self._log_fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            PID_FILE.write_text(str(self.proc.pid))
            t0 = time.time()
            while time.time() - t0 < 12.0:
                if self.proc.poll() is not None:
                    print(f"[dev_watch] exit {self.proc.returncode}, voir {LOG}", flush=True)
                    return
                if self.healthy():
                    print(
                        f"[dev_watch] http://127.0.0.1:{port()}/viewer/index.html (pid {self.proc.pid})",
                        flush=True,
                    )
                    self._unhealthy_since = None
                    return
                time.sleep(0.2)
            print(f"[dev_watch] pas encore prêt, retry auto (voir {LOG})", flush=True)
        finally:
            self._starting = False

    def ensure_up(self) -> None:
        if self._starting:
            return
        dead = self.proc is None or self.proc.poll() is not None
        if dead:
            code = self.proc.returncode if self.proc else "?"
            print(f"[dev_watch] redémarrage (exit {code})", flush=True)
            self.start()
            return
        if self.healthy():
            self._unhealthy_since = None
            return
        now = time.time()
        if self._unhealthy_since is None:
            self._unhealthy_since = now
            return
        if now - self._unhealthy_since >= UNHEALTHY_RESTART_S:
            print("[dev_watch] port mort → redémarrage", flush=True)
            self._unhealthy_since = None
            self.start()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mock", action="store_true")
    args = parser.parse_args()
    sup = Supervisor(args.mock)

    def on_sig(*_):
        sup.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    while True:
        try:
            sup.start()
            if sup.healthy() or (sup.proc and sup.proc.poll() is None):
                break
        except Exception as e:
            print(f"[dev_watch] start: {e}", flush=True)
        time.sleep(1.0)

    prev_orch = _mtime_tree(WATCH_ORCH)
    prev_ui = _mtime_tree(WATCH_UI)
    pending_orch = 0.0
    pending_ui = 0.0
    while True:
        time.sleep(POLL_S)
        try:
            sup.ensure_up()
            cur_orch = _mtime_tree(WATCH_ORCH)
            cur_ui = _mtime_tree(WATCH_UI)
            if cur_orch != prev_orch:
                prev_orch = cur_orch
                pending_orch = time.time()
            if cur_ui != prev_ui:
                prev_ui = cur_ui
                pending_ui = time.time()
            if pending_ui and time.time() - pending_ui >= DEBOUNCE_S:
                pending_ui = 0.0
                write_revision()
            if pending_orch and time.time() - pending_orch >= DEBOUNCE_S:
                pending_orch = 0.0
                prev_orch = _mtime_tree(WATCH_ORCH)
                print("[dev_watch] backend → restart", flush=True)
                # force=True : ne pas adopter l'ancien process (sinon code mort)
                sup.start(force=True)
        except Exception:
            print("[dev_watch] boucle: exception, continue", flush=True)
            time.sleep(1.0)


if __name__ == "__main__":
    main()
