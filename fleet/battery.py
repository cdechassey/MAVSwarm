"""SOC simulé. Décharge en l'air seulement. Sous le seuil → RTL."""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STORE = ROOT / "battery.json"

DEFAULTS = {
    "capacity_wh": 400.0,
    "copter_w": 900.0,
    "plane_w": 250.0,
    "rtl_pct": 20.0,
}


def _clamp(value: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, value))


def normalize(raw: dict | None) -> dict:
    src = raw or {}
    return {
        "capacity_wh": _clamp(float(src.get("capacity_wh", DEFAULTS["capacity_wh"])), 10.0, 100_000.0),
        "copter_w": _clamp(float(src.get("copter_w", DEFAULTS["copter_w"])), 1.0, 20_000.0),
        "plane_w": _clamp(float(src.get("plane_w", DEFAULTS["plane_w"])), 1.0, 20_000.0),
        "rtl_pct": _clamp(float(src.get("rtl_pct", DEFAULTS["rtl_pct"])), 5.0, 80.0),
    }


def load_battery(cfg: dict) -> dict:
    data = dict(DEFAULTS)
    data.update(cfg.get("battery") or {})
    if STORE.is_file():
        try:
            data.update(json.loads(STORE.read_text()))
        except (OSError, json.JSONDecodeError, TypeError):
            pass
    return normalize(data)


def save_battery(batt: dict) -> dict:
    clean = normalize(batt)
    STORE.write_text(json.dumps(clean))
    return clean


def watts(vehicle: str, batt: dict) -> float:
    return float(batt["copter_w"] if vehicle == "copter" else batt["plane_w"])


def drain(pct: float, dt_s: float, vehicle: str, batt: dict) -> float:
    """dt plafonné par l'appelant. Capacité Wh, conso W."""
    cap = float(batt["capacity_wh"])
    if cap <= 0 or dt_s <= 0:
        return pct
    used_wh = watts(vehicle, batt) * dt_s / 3600.0
    return max(0.0, pct - used_wh / cap * 100.0)


def needs_rtl(pct: float, batt: dict) -> bool:
    return pct <= float(batt["rtl_pct"])
