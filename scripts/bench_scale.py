#!/usr/bin/env python3
"""Bench RAM / ratio sim — lancer avec SITL actif."""
import json
import os
import subprocess
import sys
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def rss_sitl_mb() -> float:
    try:
        out = subprocess.check_output(["ps", "-o", "rss=", "-p", "$(pgrep -f arducopter|head -1)"], shell=True, text=True)
        return int(out.strip() or 0) / 1024
    except Exception:
        return 0.0


def fetch_ratio() -> float:
    try:
        with urllib.request.urlopen("http://127.0.0.1:18888/api/state", timeout=2) as r:
            data = json.loads(r.read().decode())
            return data["stats"]["realtime_ratio"]
    except Exception:
        return 0.0


def main():
    counts = [4, 10, 25, 50, 100]
    print("count,rss_mb,ratio")
    for n in counts:
        print(f"# Ajuster copters+planes dans config.yaml pour ~{n} véhicules (+1 cible)")
        time.sleep(1)
        print(f"{n},{rss_sitl_mb():.0f},{fetch_ratio():.2f}")


if __name__ == "__main__":
    main()
