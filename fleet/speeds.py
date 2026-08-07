"""Vitesses essaim / cible — quads = ratio × croisière avion.

ArduCopter SI (swarmmesh) : WP_SPD / LOIT_SPEED_MS en m/s.
ArduPlane : AIRSPEED_* en m/s.
"""
from __future__ import annotations


def plane_cruise_m_s(cfg: dict) -> float:
    return float(cfg.get("speeds", {}).get("plane_m_s", 20.0))


def copter_speed_m_s(cfg: dict) -> float:
    sp = cfg.get("speeds", {})
    ratio = float(sp.get("copter_plane_ratio", 3.0))
    return plane_cruise_m_s(cfg) * ratio


def converge_speed(link, vehicle: str, cfg: dict) -> None:
    """Dash traitement autonome : quad = ratio × croisière avion."""
    if vehicle == "copter":
        m_s = copter_speed_m_s(cfg)
        link.set_param("WP_SPD", m_s)
        link.set_param("LOIT_SPEED_MS", m_s)
        link._cmd(178, 1, m_s, -1, 0, 0, 0, 0)
        return
    cruise = plane_cruise_m_s(cfg)
    link._cmd(178, 0, cruise, -1, 0, 0, 0, 0)


def apply_vehicle_speeds(link, vehicle: str, cfg: dict) -> None:
    """Push params MAVLink + DO_CHANGE_SPEED (m/s)."""
    if vehicle == "plane":
        cruise = plane_cruise_m_s(cfg)
        link.set_param("AIRSPEED_CRUISE", cruise)
        link.set_param("AIRSPEED_MIN", max(8.0, cruise * 0.5))
        link.set_param("AIRSPEED_MAX", cruise * 1.4)
        link.set_param("TRIM_ARSPD_KTS", cruise * 1.94384)
        link._cmd(178, 0, cruise, -1, 0, 0, 0, 0)
        return
    m_s = copter_speed_m_s(cfg)
    # préfixe WP_ (pas WPNAV_) sur firmware SI
    link.set_param("WP_SPD", m_s)
    link.set_param("WP_SPD_UP", min(m_s * 0.5, 30.0))
    link.set_param("WP_SPD_DN", min(m_s * 0.4, 20.0))
    link.set_param("LOIT_SPEED_MS", m_s)
    # accel / angle : sans ça SITL plafonne ~10 m/s (ATC_ANGLE_MAX défaut 30°)
    link.set_param("WP_ACC", min(max(m_s * 0.3, 8.0), 25.0))
    link.set_param("WP_JERK", min(max(m_s * 0.15, 5.0), 12.0))
    link.set_param("LOIT_ACC_MAX_M", min(max(m_s * 0.35, 10.0), 25.0))
    link.set_param("ATC_ANGLE_MAX", 70.0)  # degrés SI
    link.set_param("SIM_ENGINE_MUL", 1.0)  # 0 = thrust mort (SITL)
    link._cmd(178, 1, m_s, -1, 0, 0, 0, 0)
