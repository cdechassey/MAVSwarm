"""État MAVLink affiché (ready, heartbeat)."""
from __future__ import annotations

import time

from fleet.link import MavlinkLink

_BAD_MODE = ("INITIALISING", "PREARM", "CALIBR", "UNKNOWN")


def mavlink_ui(link: MavlinkLink | None, mock: bool, sim_alt_m: float = 0.0) -> dict:
    if mock:
        return {
            "linked": True,
            "heartbeat_age_ms": 0,
            "ready_to_fly": True,
            "armed": True,
            "mode": "GUIDED",
        }
    if not link:
        return {
            "linked": False,
            "heartbeat_age_ms": -1,
            "ready_to_fly": False,
            "armed": False,
            "mode": "",
        }
    age_ms = (
        int((time.time() - link.last_heartbeat) * 1000)
        if link.last_heartbeat
        else 999_999
    )
    # TCP vivant + HB récent → linked ; socket mort → down
    linked = link.linked() or (link.socket_alive() and age_ms < 12000)
    mode = link.mode or ""
    mode_u = mode.upper()
    bad_mode = any(k in mode_u for k in _BAD_MODE)
    gps_ok = abs(link.lat) > 1e-5 or abs(link.lon) > 1e-5 or sim_alt_m > 1.0
    ready = linked and age_ms < 8000 and not bad_mode and (gps_ok or link.armed)
    return {
        "linked": linked,
        "heartbeat_age_ms": age_ms,
        "ready_to_fly": ready,
        "armed": link.armed,
        "mode": mode,
        "tcp_alive": link.socket_alive(),
    }
