"""AP_SwarmMesh — écoute multicast SITL (239.65.83.0:57733).

Parse le header peer 23 o pour savoir qui émet / vers qui / via quel relay.
Voir https://github.com/ArduPilot/ardupilot/pull/33881
"""
from __future__ import annotations

import logging
import socket
import struct
import threading
import time
from collections import defaultdict
from dataclasses import dataclass, field

log = logging.getLogger(__name__)

MCAST_ADDR = "239.65.83.0"
MCAST_PORT = 57733
SYNC1, SYNC2 = 0xAD, 0xBC
HEADER_SIZE = 23
# lien considéré actif si paquet vu dans cette fenêtre
LINK_TTL_S = 3.0

# struct: stx1 stx2 ver type flags origin dest prev ttl seq(u16) origin_time(u64) deadline(u16) plen crc
# 9×u8 + u16 + u64 + u16 + 2×u8 = 23 o (PR #33881 p2p_header_t)
_HDR = struct.Struct("<BBBBBBBBBHQHBB")
assert _HDR.size == HEADER_SIZE


@dataclass
class MeshLink:
    origin: int
    dest: int  # 0 = broadcast
    prev: int  # dernier hop (relay) ; == origin si direct
    pkts: int = 0
    bytes: int = 0
    last_seen: float = 0.0
    ttl: int = 0


@dataclass
class MeshMonitor:
    enabled: bool = True
    mcast_addr: str = MCAST_ADDR
    mcast_port: int = MCAST_PORT
    link_ttl_s: float = LINK_TTL_S
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)
    # clé (origin, dest, prev) → MeshLink
    _links: dict[tuple[int, int, int], MeshLink] = field(default_factory=dict, repr=False)
    _tx_counts: dict[int, int] = field(default_factory=lambda: defaultdict(int), repr=False)
    _rx_peers: dict[int, set[int]] = field(default_factory=lambda: defaultdict(set), repr=False)
    _sock: socket.socket | None = field(default=None, repr=False)
    _thread: threading.Thread | None = field(default=None, repr=False)
    _stop: threading.Event = field(default_factory=threading.Event, repr=False)
    packets_total: int = 0
    last_pkt_at: float = 0.0

    def start(self) -> None:
        if not self.enabled or self._thread:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="swarm-mesh", daemon=True)
        self._thread.start()
        log.info("SwarmMesh monitor %s:%s", self.mcast_addr, self.mcast_port)

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def _run(self) -> None:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if hasattr(socket, "SO_REUSEPORT"):
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                except OSError:
                    pass
            sock.bind(("", self.mcast_port))
            mreq = struct.pack("4sL", socket.inet_aton(self.mcast_addr), socket.INADDR_ANY)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.settimeout(0.5)
            self._sock = sock
        except OSError as e:
            log.warning("SwarmMesh join failed: %s", e)
            return
        while not self._stop.is_set():
            try:
                data, _ = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                self._ingest(data)
            except Exception:
                log.debug("mesh ingest", exc_info=True)

    def _ingest(self, data: bytes) -> None:
        if len(data) < HEADER_SIZE or data[0] != SYNC1 or data[1] != SYNC2:
            return
        try:
            (
                _s1,
                _s2,
                _ver,
                _typ,
                _flags,
                origin,
                dest,
                prev,
                ttl,
                _seq,
                _ots,
                _dl,
                plen,
                _crc,
            ) = _HDR.unpack_from(data, 0)
        except struct.error:
            return
        if origin == 0:
            return
        now = time.time()
        key = (origin, dest, prev)
        with self._lock:
            link = self._links.get(key)
            if not link:
                link = MeshLink(origin=origin, dest=dest, prev=prev)
                self._links[key] = link
            link.pkts += 1
            link.bytes += len(data)
            link.last_seen = now
            link.ttl = ttl
            self._tx_counts[origin] += 1
            # broadcast: tout le monde « entend » origin ; directed: dest/prev
            if dest == 0:
                self._rx_peers[origin].add(0)  # marker broadcast
            else:
                self._rx_peers[dest].add(origin)
            self.packets_total += 1
            self.last_pkt_at = now

    def snapshot(
        self,
        known_sysids: list[int] | None = None,
        exclude_sysids: list[int] | None = None,
    ) -> dict:
        """Liens actifs pour la carte : edges undirected origin↔hearers."""
        now = time.time()
        known = set(known_sysids or [])
        exclude = set(exclude_sysids or [])
        with self._lock:
            # prune
            dead = [k for k, L in self._links.items() if now - L.last_seen > self.link_ttl_s]
            for k in dead:
                del self._links[k]

            # émetteurs actifs sur le bus (ont TX récemment)
            active_tx = {
                L.origin
                for L in self._links.values()
                if now - L.last_seen <= self.link_ttl_s and L.origin not in exclude
            }
            if known:
                active_tx &= known - exclude

            edges: dict[tuple[int, int], dict] = {}
            for L in self._links.values():
                if now - L.last_seen > self.link_ttl_s:
                    continue
                if L.origin in exclude or L.dest in exclude:
                    continue
                age_ms = int((now - L.last_seen) * 1000)
                if L.dest == 0:
                    # bus partagé SITL : chaque paire d'émetteurs actifs s'entend
                    for other in active_tx:
                        if other == L.origin:
                            continue
                        a, b = sorted((L.origin, other))
                        e = edges.setdefault(
                            (a, b),
                            {"a": a, "b": b, "pkts": 0, "bytes": 0, "kind": "mesh", "age_ms": 99999},
                        )
                        e["pkts"] += 1
                        e["bytes"] += L.bytes
                        e["age_ms"] = min(e["age_ms"], age_ms)
                else:
                    a, b = sorted((L.origin, L.dest))
                    kind = "relay" if L.prev not in (0, L.origin) else "direct"
                    e = edges.setdefault(
                        (a, b),
                        {"a": a, "b": b, "pkts": 0, "bytes": 0, "kind": kind, "age_ms": 99999},
                    )
                    e["pkts"] += L.pkts
                    e["bytes"] += L.bytes
                    e["age_ms"] = min(e["age_ms"], age_ms)
                    if kind == "relay":
                        e["via"] = L.prev

            tx = {
                int(k): int(v)
                for k, v in self._tx_counts.items()
                if k not in exclude and (k in active_tx or not known)
            }
            n_links = len(edges)
            recent = sum(1 for L in self._links.values() if now - L.last_seen < 1.0)
            pkt_hz = float(recent)

        return {
            "enabled": self.enabled,
            "mcast": f"{self.mcast_addr}:{self.mcast_port}",
            "packets_total": self.packets_total,
            "pkt_recent": pkt_hz,
            "transmitters": tx,
            "links": list(edges.values()),
            "n_links": n_links,
            "last_pkt_age_ms": int((now - self.last_pkt_at) * 1000) if self.last_pkt_at else -1,
            "exclude": sorted(exclude),
        }


def mesh_from_cfg(cfg: dict) -> MeshMonitor:
    m = (cfg.get("mesh") or {}) if cfg else {}
    return MeshMonitor(
        enabled=bool(m.get("enabled", True)),
        mcast_addr=str(m.get("mcast_addr", MCAST_ADDR)),
        mcast_port=int(m.get("mcast_port", MCAST_PORT)),
        link_ttl_s=float(m.get("link_ttl_s", LINK_TTL_S)),
    )
