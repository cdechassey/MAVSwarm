#!/usr/bin/env python3
"""Vérifie que l’orchestrateur mock tient N drones (sans SITL)."""
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from fleet.orchestrator import FleetOrchestrator, load_config


def main() -> None:
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 100
    cfg = load_config()
    cfg["copters"] = max(1, n // 2)
    cfg["planes"] = max(0, n - cfg["copters"] - 1)
    orch = FleetOrchestrator(cfg, mock=True)
    orch._default_objectives()
    t0 = time.time()
    for _ in range(50):
        orch.tick()
    snap = orch.snapshot()
    dt = time.time() - t0
    print(f"mock total={snap['stats']['total']} objectives={len(snap['objectives'])} tick_50={dt:.2f}s")


if __name__ == "__main__":
    main()
