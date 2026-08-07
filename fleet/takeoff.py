"""Décollage quad et avion. Une seule séquence, tenue jusqu'à l'altitude.

Pas de FOLLOW, pas de set_position, pas de STABILIZE pendant la montée :
chacun annule NAV_TAKEOFF ou désarme. On ne lâche le véhicule qu'à
85 % de l'altitude cible.
"""
from __future__ import annotations

_GAIN_M = 2.0
_RETRY_COPTER_S = 4.0
_RETRY_PLANE_S = 8.0
# MAV_RESULT_ACCEPTED=0, IN_PROGRESS=5. Le reste = échec, on renvoie.
_ACK_OK = (None, 0, 5)


def reset_climb(owner) -> None:
    owner._takeoff_sent = False
    owner._airborne_latched = False
    owner._last_takeoff_cmd = 0.0
    owner._climb_ref_alt = 0.0


def position_ready(link) -> bool:
    """EKF horiz. Un gps_fix seul donne Arm: Need Position Estimate."""
    try:
        return bool(link.position_ok())
    except Exception:
        return False


def climb_finished(owner, alt_m: float) -> bool:
    """True une fois l'altitude tenue. Un flash à 0 ne relance pas la montée."""
    target = float(owner.target_alt_m)
    if alt_m >= max(8.0, target * 0.85):
        owner._airborne_latched = True
        return True
    if owner._airborne_latched:
        if alt_m >= 2.0:
            return True
        owner._airborne_latched = False
    return False


def _retry(owner, alt_m: float, now: float, period_s: float) -> bool:
    """Renvoie si la montée n'a pas gagné `_GAIN_M` depuis `period_s`."""
    if not owner._takeoff_sent:
        return True
    if alt_m >= owner._climb_ref_alt + _GAIN_M:
        owner._climb_ref_alt = alt_m
        owner._last_takeoff_cmd = now
        return False
    return now - owner._last_takeoff_cmd >= period_s


def _note_cmd(owner, alt_m: float, now: float) -> None:
    owner._takeoff_sent = True
    owner._last_takeoff_cmd = now
    owner._climb_ref_alt = alt_m


def tick_copter_climb(owner, link, alt_m: float, now: float) -> bool:
    """True : encore en montée, l'appelant ne navigue pas."""
    if climb_finished(owner, alt_m):
        return False
    mode = (link.mode or "").upper()
    if mode != "GUIDED":
        # Un changement de mode tue le takeoff en cours.
        link.set_guided()
        owner._takeoff_sent = False
        return True
    if not link.armed:
        if position_ready(link):
            link.arm(force=True)
        return True
    failed = getattr(link, "takeoff_result", None) not in _ACK_OK
    due = _retry(owner, alt_m, now, 1.0 if failed else _RETRY_COPTER_S)
    if due:
        link.takeoff(owner.target_alt_m)
        _note_cmd(owner, alt_m, now)
    return True


# TAKEOFF SITL lâche ~TKOFF_ALT (30 m). Ne pas attendre l'alt wander (70–180).
_PLANE_AIR_M = 22.0


def tick_plane_climb(owner, link, alt_m: float, now: float) -> bool:
    """True : encore en montée. GUIDED+wander dès ~TKOFF_ALT, pas l'alt de croisière."""
    mode = (link.mode or "").upper()
    if owner._airborne_latched and alt_m >= 8.0:
        return False
    if alt_m >= _PLANE_AIR_M or (
        owner._takeoff_sent and mode in ("GUIDED", "FBWA", "AUTO", "CRUISE", "LOITER")
    ):
        owner._airborne_latched = True
        return False
    if mode in ("INITIALISING", ""):
        return True
    stalled = owner._takeoff_sent and _retry(owner, alt_m, now, _RETRY_PLANE_S)
    if mode != "TAKEOFF" or stalled:
        link.set_mode("TAKEOFF", min_period_s=0.25)
        _note_cmd(owner, alt_m, now)
        return True
    if not link.armed:
        if position_ready(link):
            link.arm(force=True)
        return True
    return True
