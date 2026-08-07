"""MAVLink — seul module qui émet vers SITL.

TCP SERIAL0 = 1 client. Un socket half-open (SITL encore ESTABLISHED,
plus aucun heartbeat) fige l'essaim : le tick ne doit jamais bloquer
dedans. Connect court, pas d'autoreconnect pymavlink, RST au close.
L'orch décide reset puis respawn du SITL muet.
"""
from __future__ import annotations

import logging
import math
import socket
import struct
import sys
import threading
import time
from typing import Any, Callable

from pymavlink import mavutil

log = logging.getLogger(__name__)

MAV_FRAME_LOCAL_NED = 1
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6
# ignore vel/accel/yaw — position seule
POSITION_TARGET_TYPEMASK = 0x0DF8
# ignore pos/accel/yaw — vitesse NED seule
VELOCITY_TARGET_TYPEMASK = 0x0DC7

_MSG_GLOBAL_POSITION_INT = 33
_MSG_VFR_HUD = 74
_MSG_HEARTBEAT = 0

# UI / agent : lien « frais »
HB_OK_S = 6.0
# silence long sans pour autant tuer le TCP
HB_WARN_S = 12.0
# heal orch : reset socket, puis respawn SITL si toujours muet
HB_RESET_S = 8.0
HB_RESPAWN_S = 25.0
CONNECT_TIMEOUT_S = 0.4
_CONNECT_GATE = threading.Lock()


def link_heal_action(dead_for: float, socket_up: bool) -> str:
    """wait | reset | respawn. Le tick n'ouvre qu'un TCP à la fois."""
    if dead_for < HB_RESET_S and socket_up:
        return "wait"
    if dead_for >= HB_RESPAWN_S:
        return "respawn"
    return "reset"


class MavlinkLink:
    def __init__(self, sysid: int, port: int, vehicle: str, transport: str = "tcp"):
        self.sysid = sysid
        self.port = port
        self.vehicle = vehicle
        self.transport = transport
        self.conn: mavutil.mavfile | None = None
        self.last_heartbeat = 0.0
        self.lat = 0.0
        self.lon = 0.0
        self.alt_m = 0.0
        self.relative_alt_m = 0.0
        self.armed = False
        self._disarm_since = 0.0
        self.arm_result: int | None = None
        self.takeoff_result: int | None = None
        self.mode = ""
        self.hdg = 0.0
        self.groundspeed_m_s = 0.0
        self.vn_m_s = 0.0
        self.ve_m_s = 0.0
        self.vd_m_s = 0.0
        self.ekf_pos_ok = False
        self.gps_fix = 0
        self._gcs_hb_at = 0.0
        self._streams_at = 0.0
        self._last_arm_at = 0.0
        self._last_mode_at = 0.0
        self._reconnect_after = 0.0
        self._fail_streak = 0
        self._drops = 0
        self._connects = 0
        self._connected_at = 0.0
        self._lock = threading.RLock()
        # source_system unique par véhicule → évite collisions multi-TCP
        self._src_system = 200 + (int(sysid) % 50)

    def _url(self) -> str:
        if self.transport == "tcp":
            return f"tcp:127.0.0.1:{self.port}"
        return f"udpin:127.0.0.1:{self.port}"

    def _sock(self) -> socket.socket | None:
        if not self.conn:
            return None
        port = getattr(self.conn, "port", None)
        return port if isinstance(port, socket.socket) else None

    def socket_alive(self) -> bool:
        """TCP établi. Un HB récent ne masque pas un socket déjà mort."""
        sock = self._sock()
        if sock is None:
            return False
        try:
            err = sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
            if err:
                return False
            sock.getpeername()
            return True
        except OSError:
            return False

    def _tune_socket(self) -> None:
        sock = self._sock()
        if sock is None:
            return
        try:
            # Bloquant = le tick tient orch._lock dans send() et la simu gèle.
            sock.setblocking(False)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            if sys.platform == "darwin":
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPALIVE, 5)
            else:
                if hasattr(socket, "TCP_KEEPIDLE"):
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, 5)
                if hasattr(socket, "TCP_KEEPINTVL"):
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 1)
                if hasattr(socket, "TCP_KEEPCNT"):
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPCNT, 3)
        except OSError:
            pass

    def connect(self, timeout: float = 5.0) -> bool:
        """Ouvre TCP si absent. Ne ferme jamais un socket vivant."""
        with self._lock:
            if self.socket_alive():
                return True
            now = time.time()
            if now < self._reconnect_after:
                return False
            if self.conn is not None:
                self._silent_close()
            url = self._url()
            with _CONNECT_GATE:
                return self._connect_bounded(url)

    def _connect_bounded(self, url: str) -> bool:
        """Appelé sous self._lock et _CONNECT_GATE."""
        prev_timeout = socket.getdefaulttimeout()
        try:
            # pymavlink connect() est bloquant : plafond court, 1 essai
            socket.setdefaulttimeout(CONNECT_TIMEOUT_S)
            self.conn = mavutil.mavlink_connection(
                url,
                source_system=self._src_system,
                source_component=190,
                dialect="ardupilotmega",
                autoreconnect=False,
                retries=1,
                reconnect_delay=0,
            )
            self.conn.target_system = self.sysid
            self.conn.target_component = 1
            # EOF/reset ne doit pas rappeler do_connect() dans recv()
            self.conn.autoreconnect = False
            self.conn.handle_eof = lambda: None
            self.conn.handle_disconnect = lambda: None
            self._tune_socket()
            self._connects += 1
            self._connected_at = time.time()
            # jamais wait_heartbeat ici : race avec poll() sur le même conn
            self.last_heartbeat = 0.0
            self._request_streams(force=True)
            self._fail_streak = 0
            self._reconnect_after = 0.0
            log.info("sysid %s TCP %s connecté (#%s)", self.sysid, self.port, self._connects)
            return True
        except Exception as e:
            self._fail_streak += 1
            delay = min(30.0, 0.5 * (1.7 ** min(self._fail_streak, 10)))
            self._reconnect_after = time.time() + delay
            log.warning("sysid %s connect %s échoué (retry %.1fs): %s", self.sysid, url, delay, e)
            self._silent_close()
            return False
        finally:
            socket.setdefaulttimeout(prev_timeout)

    def bind(self) -> None:
        if self.conn:
            return
        self.conn = mavutil.mavlink_connection(
            self._url(),
            source_system=self._src_system,
            source_component=190,
            dialect="ardupilotmega",
            autoreconnect=True,
        )
        self.conn.target_system = self.sysid
        self.conn.target_component = 1

    def ensure_connected(self, timeout: float = 0.0) -> bool:
        """Alias soft — non-bloquant (timeout ignoré, évite race poll/wait_hb)."""
        return self.connect(timeout=0)

    def maintain(self) -> bool:
        """Socket établi seulement. Reconnect = heal orch, jamais dans poll."""
        return self.socket_alive()

    def reset_for_sitl_restart(self) -> None:
        """SITL relancé : anciennes sockets mortes — close propre + reconnect immédiat autorisé."""
        self.last_heartbeat = 0.0
        self.armed = False
        self._disarm_since = 0.0
        self.takeoff_result = None
        self.arm_result = None
        self._connected_at = 0.0
        self._reconnect_after = 0.0
        self._fail_streak = 0
        self._streams_at = 0.0
        self._silent_close()

    def _silent_close(self) -> None:
        sock = self._sock()
        if sock is not None:
            try:
                # RST : SITL lâche le slot SERIAL0 tout de suite
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
            except OSError:
                pass
        if self.conn:
            try:
                self.conn.close()
            except Exception:
                pass
            self._drops += 1
        self.conn = None

    def _recover_socket(self) -> None:
        """Peer mort. Pas de reconnect pymavlink (bloquant, sous le lock du tick)."""
        self._silent_close()

    def _recv_batch(self, limit: int = 2000) -> list[Any]:
        self._tune_socket()
        out: list[Any] = []
        deadline = time.monotonic() + 0.02
        for _ in range(limit):
            if out and time.monotonic() >= deadline:
                break
            msg = self.conn.recv_match(blocking=False)
            if msg is None:
                break
            out.append(msg)
        return out

    def _gcs_heartbeat(self) -> None:
        if not self.conn:
            return
        try:
            self.conn.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                0,
            )
        except (ConnectionResetError, BrokenPipeError, OSError):
            self._recover_socket()
        except Exception:
            pass

    def _request_streams(self, force: bool = False) -> None:
        if not self.conn:
            return
        now = time.time()
        if not force and now - self._streams_at < 8.0:
            return
        self._streams_at = now
        try:
            mav = self.conn.mav
            for stream, rate in (
                (mavutil.mavlink.MAV_DATA_STREAM_POSITION, 8),
                (mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, 4),
                (mavutil.mavlink.MAV_DATA_STREAM_EXTRA2, 4),
                (mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2),
            ):
                mav.request_data_stream_send(self.sysid, 1, stream, rate, 1)
            # 193 = EKF_STATUS_REPORT, 253 = STATUSTEXT, 77 = COMMAND_ACK
            for msg_id, hz in (
                (_MSG_GLOBAL_POSITION_INT, 8),
                (_MSG_VFR_HUD, 4),
                (_MSG_HEARTBEAT, 1),
                (193, 2),
                (24, 2),
                (253, 2),
                (77, 2),
            ):
                mav.command_long_send(
                    self.sysid,
                    1,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    msg_id,
                    1e6 / hz,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
        except Exception:
            pass

    def _from_vehicle(self, msg: Any) -> bool:
        try:
            src = int(msg.get_srcSystem())
        except Exception:
            return True
        return src in (0, self.sysid)

    def _accept_hb(self, msg: Any) -> bool:
        if int(getattr(msg, "type", -1)) == mavutil.mavlink.MAV_TYPE_GCS:
            return False
        if int(getattr(msg, "autopilot", -1)) == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            return False
        return True

    def poll(self) -> None:
        with self._lock:
            self._poll_unlocked()

    def _poll_unlocked(self) -> None:
        if not self.maintain():
            return
        now = time.time()
        if now - self._gcs_hb_at >= 0.8:
            self._gcs_hb_at = now
            self._gcs_heartbeat()
            self._request_streams()
        try:
            batch = self._recv_batch(256)
        except (ConnectionResetError, BrokenPipeError):
            self._recover_socket()
            return
        except OSError as e:
            err = getattr(e, "errno", None)
            if err in (104, 32, 54):
                self._recover_socket()
            return
        for msg in batch:
            if msg is None:
                break
            if not self._from_vehicle(msg):
                continue
            t = msg.get_type()
            if t == "HEARTBEAT":
                if not self._accept_hb(msg):
                    continue
                self.last_heartbeat = time.time()
                self._note_armed(bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
                try:
                    self.mode = mavutil.mode_string_v10(msg)
                except Exception:
                    self.mode = ""
            elif t == "GLOBAL_POSITION_INT":
                lat = msg.lat / 1e7
                lon = msg.lon / 1e7
                rel = msg.relative_alt / 1000.0
                if abs(lat) < 1e-5 and abs(lon) < 1e-5 and rel < 0.5:
                    continue
                self.lat = lat
                self.lon = lon
                self.alt_m = msg.alt / 1000.0
                self.vn_m_s = msg.vx / 100.0
                self.ve_m_s = msg.vy / 100.0
                self.vd_m_s = msg.vz / 100.0
                if rel >= 0.5 or self.relative_alt_m < 2.0:
                    self.relative_alt_m = rel
            elif t == "VFR_HUD":
                self.hdg = float(msg.heading)
                self.groundspeed_m_s = float(msg.groundspeed)
            elif t == "GPS_RAW_INT":
                self.gps_fix = int(msg.fix_type)
            elif t == "EKF_STATUS_REPORT":
                flags = int(msg.flags)
                self.ekf_pos_ok = bool(flags & (8 | 16 | 256 | 512))
            elif t == "COMMAND_ACK":
                cmd = int(getattr(msg, "command", 0))
                result = int(getattr(msg, "result", -1))
                if cmd == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    self.arm_result = result
                elif cmd == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                    self.takeoff_result = result
                if cmd in (
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                ):
                    log.info("sysid %s ACK cmd=%s result=%s", self.sysid, cmd, result)
            elif t == "STATUSTEXT":
                txt = (
                    msg.text
                    if isinstance(msg.text, str)
                    else bytes(msg.text).split(b"\0")[0].decode("utf-8", "ignore")
                )
                if "using GPS" in txt:
                    self.ekf_pos_ok = True
                if any(k in txt for k in ("PreArm", "Arm:", "takeoff", "Takeoff", "EKF", "GPS", "GUIDED", "Arming", "follow", "Follow", "Flight mode", "swarm")):
                    log.info("sysid %s %s", self.sysid, txt[:80])

    def _note_armed(self, armed: bool) -> None:
        """Un heartbeat désarmé isolé ne doit pas couper un décollage."""
        now = time.time()
        if armed:
            self.armed = True
            self._disarm_since = 0.0
            return
        if not self.armed:
            return
        if self._disarm_since == 0.0:
            self._disarm_since = now
        elif now - self._disarm_since >= 1.2:
            self.armed = False
            self._disarm_since = 0.0

    def linked(self, max_age_s: float = HB_OK_S) -> bool:
        return self.socket_alive() and self.last_heartbeat > 0 and (time.time() - self.last_heartbeat) < max_age_s

    def hb_age_s(self) -> float:
        if not self.last_heartbeat:
            return 9999.0
        return time.time() - self.last_heartbeat

    def position_ok(self) -> bool:
        """EKF horiz only — gps_fix seul → Arm: Need Position Estimate."""
        if self.relative_alt_m >= 1.0:
            return True
        return bool(self.ekf_pos_ok) and abs(self.lat) > 1e-4

    def _master(self) -> mavutil.mavfile:
        if not self.conn or not self.socket_alive():
            if not self.maintain():
                raise RuntimeError("non connecté")
        if not self.conn:
            raise RuntimeError("non connecté")
        return self.conn

    def _io(self, fn: Callable[[], None]) -> None:
        self._tune_socket()
        try:
            fn()
        except (ConnectionResetError, BrokenPipeError):
            self._recover_socket()
        except OSError as e:
            err = getattr(e, "errno", None)
            # 11/35: buffer plein, on n'attend pas — le tick doit continuer à lire
            if err in (11, 35):
                return
            if err in (104, 32, 54):
                self._recover_socket()
            else:
                log.warning("sysid %s send OSError: %s", self.sysid, e)
        except Exception as e:
            log.warning("sysid %s send: %s", self.sysid, e)

    def arm(self, force: bool = True, min_period_s: float = 1.5) -> None:
        now = time.time()
        if now - self._last_arm_at < min_period_s:
            return
        self._last_arm_at = now
        # magic force-arm ArduPilot (GCS.h magic_force_arm_disarm_value)
        # Ne pas pré-disarmer ici : HB armé peut laguer → on se désarmerait soi-même.
        p2 = 21196.0 if force else 0.0
        self._cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0, p2, 0, 0, 0, 0, 0)
        log.info("sysid %s ARM force=%s", self.sysid, force)

    def clear_arm_desync(self) -> None:
        """Force-disarm pour clear AP_Arming stuck (motors déjà off)."""
        if self.armed:
            return
        self._cmd(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0.0, 21196.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        )

    def set_guided(self) -> None:
        # période courte : arm STABILIZE → GUIDED takeoff sans attendre 1 s
        self.set_mode("GUIDED", min_period_s=0.25)

    def takeoff(self, alt_m: float) -> None:
        def send() -> None:
            m = self._master()
            alt = float(alt_m)
            # command_long only — frame GLOBAL_RELATIVE_ALT via mav_frame_for_command_long
            m.mav.command_long_send(
                self.sysid,
                1,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                alt,
            )

        self.takeoff_result = None
        self._io(send)
        log.info("sysid %s TAKEOFF %.1fm", self.sysid, alt_m)

    def land(self) -> None:
        self._cmd(mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0)

    def set_param(self, name: str, value: float, ptype: int = 9) -> None:
        """MAV_PARAM_TYPE_REAL32=9 — best-effort, fire-and-forget."""
        if not self.conn:
            return
        try:
            pid = name.encode("ascii")[:16]
            self.conn.mav.param_set_send(self.sysid, 1, pid, float(value), ptype)
        except Exception:
            pass

    def disarm(self) -> None:
        self._cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def crash(self) -> None:
        """Chute SITL : poussée nulle, piqué, flight termination."""
        self.set_param("SIM_ENGINE_MUL", 0.0)
        self.set_param("SIM_ENGINE_FAIL", 1.0)
        term = getattr(mavutil.mavlink, "MAV_CMD_DO_FLIGHTTERMINATION", 185)
        self._cmd(term, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        pitch = math.radians(-75.0)
        half = pitch / 2.0
        q = [math.cos(half), 0.0, math.sin(half), 0.0]

        def send() -> None:
            m = self._master()
            # ignore body rates ; attitude + thrust 0
            m.mav.set_attitude_target_send(0, self.sysid, 1, 0b00000111, q, 0.0, 0.0, 0.0, 0.0)

        self._io(send)
        log.info("sysid %s CRASH SITL", self.sysid)

    _COPTER_MODES = {"STABILIZE": 0, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9, "POSHOLD": 16, "FOLLOW": 23}
    _PLANE_MODES = {"MANUAL": 0, "FBWA": 5, "AUTO": 10, "RTL": 11, "LOITER": 12, "TAKEOFF": 13, "GUIDED": 15}

    def set_mode(self, mode: str, min_period_s: float = 1.0) -> bool:
        now = time.time()
        if now - self._last_mode_at < min_period_s:
            return False
        try:
            m = self._master()
        except RuntimeError:
            return False
        table = self._PLANE_MODES if self.vehicle == "plane" else self._COPTER_MODES
        mode_id = table.get(mode)
        if mode_id is None:
            mode_id = (m.mode_mapping() or {}).get(mode)
        if mode_id is None:
            return False
        self._last_mode_at = now

        def send() -> None:
            # set_mode_send seul — DO_SET_MODE en double flood → ACK FAILED
            # Sans SAFETY_ARMED, ArduPilot désarme sur le SET_MODE.
            base = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if self.armed:
                base |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            m.mav.set_mode_send(self.sysid, base, int(mode_id))

        self._io(send)
        return self.socket_alive()

    def reposition(self, lat: float, lon: float, alt_m: float, radius_m: float = 0) -> None:
        def send() -> None:
            m = self._master()
            m.mav.command_int_send(
                self.sysid,
                1,
                MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                0,
                0,
                -1,
                mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,
                float(radius_m),
                0,
                int(lat * 1e7),
                int(lon * 1e7),
                float(alt_m),
            )

        self._io(send)

    def set_position(self, lat: float, lon: float, alt_m: float) -> None:
        def send() -> None:
            m = self._master()
            m.mav.set_position_target_global_int_send(
                0,
                self.sysid,
                1,
                MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                POSITION_TARGET_TYPEMASK,
                int(lat * 1e7),
                int(lon * 1e7),
                float(alt_m),
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            )

        self._io(send)

    def feed_target_position(
        self,
        sysid: int,
        lat: float,
        lon: float,
        alt_amsl_m: float,
        rel_alt_m: float,
        vn: float,
        ve: float,
        vd: float,
        hdg_deg: float,
    ) -> None:
        """GLOBAL_POSITION_INT au sysid de la cible — AP_Follow le consomme."""

        def send() -> None:
            mav = self._master().mav
            prev = mav.srcSystem
            hdg = int(hdg_deg * 100)
            if hdg < 0 or hdg > 36000:
                hdg = 65535
            try:
                mav.srcSystem = int(sysid) & 0xFF
                mav.global_position_int_send(
                    int(time.monotonic() * 1000) & 0xFFFFFFFF,
                    int(lat * 1e7),
                    int(lon * 1e7),
                    int(alt_amsl_m * 1000),
                    int(rel_alt_m * 1000),
                    int(vn * 100),
                    int(ve * 100),
                    int(vd * 100),
                    hdg,
                )
            finally:
                mav.srcSystem = prev

        self._io(send)

    def send_tunnel(self, payload_type: int, payload: bytes) -> None:
        """MAVLink2 TUNNEL (id 385, crc 147). Le dialecte pymavlink ne le connaît pas."""

        def send() -> None:
            from pymavlink.generator.mavcrc import x25crc

            mav = self._master().mav
            body = bytearray(133)
            struct.pack_into("<H", body, 0, payload_type & 0xFFFF)
            body[2] = self.sysid & 0xFF
            body[3] = 1
            body[4] = min(len(payload), 128)
            body[5 : 5 + body[4]] = payload[: body[4]]
            seq = int(getattr(mav, "seq", 0)) & 0xFF
            mav.seq = (seq + 1) & 0xFF
            header = bytes(
                [
                    133,
                    0,
                    0,
                    seq,
                    int(mav.srcSystem) & 0xFF,
                    int(mav.srcComponent) & 0xFF,
                    385 & 0xFF,
                    (385 >> 8) & 0xFF,
                    0,
                ]
            )
            crc = x25crc()
            crc.accumulate(header)
            crc.accumulate(bytes(body))
            crc.accumulate(bytes([147]))
            self._master().write(bytes([0xFD]) + header + bytes(body) + struct.pack("<H", crc.crc))

        self._io(send)

    def set_velocity_ned(self, vn_m_s: float, ve_m_s: float, vd_m_s: float = 0.0) -> None:
        """GUIDED vitesse NED (m/s) via LOCAL_NED — fiable vs GLOBAL+lat0."""

        def send() -> None:
            m = self._master()
            m.mav.set_position_target_local_ned_send(
                0,
                self.sysid,
                1,
                MAV_FRAME_LOCAL_NED,
                VELOCITY_TARGET_TYPEMASK,
                0.0,
                0.0,
                0.0,
                float(vn_m_s),
                float(ve_m_s),
                float(vd_m_s),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )

        self._io(send)

    def _cmd(self, cmd: int, *params: float) -> None:
        p = [float(params[i]) if i < len(params) else 0.0 for i in range(7)]

        def send() -> None:
            m = self._master()
            m.mav.command_long_send(
                self.sysid, 1, cmd, 0, p[0], p[1], p[2], p[3], p[4], p[5], p[6]
            )

        self._io(send)

    def snapshot(self) -> dict[str, Any]:
        return {
            "sysid": self.sysid,
            "vehicle": self.vehicle,
            "lat": self.lat,
            "lon": self.lon,
            "alt_m": self.alt_m,
            "relative_alt_m": self.relative_alt_m,
            "linked": self.linked(),
            "armed": self.armed,
            "mode": self.mode,
            "tcp_alive": self.socket_alive(),
            "connects": self._connects,
            "drops": self._drops,
        }
