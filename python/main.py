#!/usr/bin/env python3
"""
A self-hosted NTRIP caster for the Arduino UNO Q.

Rovers connect straight to the UNO Q on port 2101. The caster speaks NTRIP v1
and v2 on that one port, for both directions:

  clients (rovers)   GET /<mount>             v1 "ICY 200 OK" or v2 chunked
  servers (bases)    SOURCE <pw> /<mount>     v1
                     POST /<mount>            v2, Basic auth, chunked or raw
  everyone           GET /                    source table, generated live
  browsers           GET /                    HTML status page
                     GET /status.json         the same, as JSON

Each mount point gets its corrections from one of four places:

  bridge   the sketch on the STM32 reads the simpleRTK2B and forwards
           CRC-checked RTCM over the Router Bridge (the default)
  serial   a receiver on a serial/USB port, via pyserial
  push     a remote base station connects in and feeds it
  relay    the caster pulls a stream from another caster and re-serves it

and any mount can optionally be pushed *up* to another caster (an "uplink"),
while the UNO Q keeps serving local rovers.

The source table is built from the stream itself: the station position comes
from RTCM 1005/1006, the message list and rates from what actually arrives,
and the constellations from the MSM message types.

Everything is configured in caster.json in the app folder. Standard library
only; the serial source additionally needs pyserial.
"""

import asyncio
import base64
import binascii
import html
import json
import math
import os
import re
import signal
import sys
import threading
import time
from collections import Counter, deque
from email.utils import formatdate

VERSION = "1.1"
SERVER_NAME = f"UNO-Q-Caster/{VERSION}"

APP_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_PATH = os.environ.get("CASTER_CONFIG", os.path.join(APP_ROOT, "caster.json"))

# Rovers that cannot keep up are dropped rather than buffered without limit.
# 64 KiB is over a minute of a typical 1 Hz MSM4 stream.
MAX_CLIENT_BACKLOG = 64 * 1024

HEADER_TIMEOUT_S = 10.0
MAX_HEADER_LINES = 64
MAX_HEADER_BYTES = 8192

# A mount fed by a local receiver counts as online while data keeps arriving.
ONLINE_GRACE_S = 15.0

# Public casters tend to block addresses that reconnect aggressively, so
# uplinks and relays back off between attempts.
RECONNECT_MIN_S = 5.0
RECONNECT_MAX_S = 120.0

STATS_INTERVAL_S = 60.0
BITRATE_WINDOW_S = 60.0

MOUNT_NAME_RE = re.compile(r"^[A-Za-z0-9_\-]{1,100}$")
EMAIL_RE = re.compile(r"^[^@\s:]+@[^@\s:]+\.[^@\s:]+$")
GGA_RE = re.compile(rb"\$(?:GP|GN|GL|GA|GB|BD|GQ)GGA,[^\r\n$]*")

DEFAULT_CONFIG = {
    "port": 2101,
    "caster": {
        "identifier": "UNO Q Caster",
        "operator": "",
        "country": "USA",
        "host": "",
        "lat": None,
        "lon": None,
    },
    # How rovers authenticate, unless a mount point overrides it:
    #   open   anyone may connect
    #   email  any syntactically valid email as the username
    #   users  username/password must match the "users" table
    "client_auth": "email",
    "users": {},
    # Per-IP limit on new connections, so one misbehaving device cannot
    # exhaust the board.
    "rate_limit": {"connections_per_minute": 30, "ban_minutes": 5},
    # Unconfigured mount points a base may create by pushing to them. Off by
    # default: every mount point has to be listed under "mountpoints".
    "dynamic_mounts": {"enabled": False, "password": ""},
    "mountpoints": {},
    "uplinks": [],
    "status_page": True,
}


# ---------------------------------------------------------------------------
# Logging and small helpers
# ---------------------------------------------------------------------------


def log(msg: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def http_date() -> str:
    return formatdate(usegmt=True)


def read_secret_file(name: str) -> str:
    """First line of a file in the app folder, or "" if it does not exist."""
    path = name if os.path.isabs(name) else os.path.join(APP_ROOT, name)
    try:
        # utf-8-sig strips the BOM a Windows editor may have written.
        with open(path, "r", encoding="utf-8-sig") as fh:
            return fh.readline().strip()
    except OSError:
        return ""


def resolve_password(cfg: dict) -> str:
    """A password given inline, or via "password_file" in the app folder."""
    if cfg.get("password"):
        return str(cfg["password"])
    if cfg.get("password_file"):
        return read_secret_file(cfg["password_file"])
    return ""


def parse_basic_auth(value: str):
    """Returns (user, password) from a Basic Authorization header, or None."""
    if not value:
        return None
    scheme, _, token = value.strip().partition(" ")
    if scheme.lower() != "basic" or not token:
        return None
    try:
        decoded = base64.b64decode(token.strip(), validate=False).decode("utf-8", "replace")
    except (binascii.Error, ValueError):
        return None
    user, _, password = decoded.partition(":")
    return user, password


def basic_auth_header(user: str, password: str) -> str:
    token = base64.b64encode(f"{user}:{password}".encode("utf-8")).decode("ascii")
    return f"Basic {token}"


def haversine_km(lat1, lon1, lat2, lon2) -> float:
    r = 6371.0088
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def ecef_to_llh(x: float, y: float, z: float):
    """WGS84 ECEF metres to (lat deg, lon deg, ellipsoidal height m)."""
    a = 6378137.0
    f = 1 / 298.257223563
    e2 = f * (2 - f)
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1 - e2))
    h = 0.0
    for _ in range(6):
        n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1 - e2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def fmt_bytes(n: float) -> str:
    for unit in ("B", "KiB", "MiB", "GiB"):
        if n < 1024 or unit == "GiB":
            return f"{n:.0f} {unit}" if unit == "B" else f"{n:.1f} {unit}"
        n /= 1024
    return f"{n:.1f} GiB"


def fmt_duration(seconds: float) -> str:
    s = int(seconds)
    d, s = divmod(s, 86400)
    h, s = divmod(s, 3600)
    m, s = divmod(s, 60)
    if d:
        return f"{d}d {h}h"
    if h:
        return f"{h}h {m}m"
    if m:
        return f"{m}m {s}s"
    return f"{s}s"


# ---------------------------------------------------------------------------
# RTCM3
# ---------------------------------------------------------------------------


def _crc24q_table():
    table = []
    for i in range(256):
        crc = i << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
        table.append(crc & 0xFFFFFF)
    return table


_CRC_TABLE = _crc24q_table()


def crc24q(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc = ((crc << 8) & 0xFFFFFF) ^ _CRC_TABLE[(crc >> 16) ^ byte]
    return crc


class RtcmFramer:
    """Splits a byte stream into CRC-checked RTCM3 frames.

    Only whole, valid frames are passed on, so a rover that connects mid-stream
    always starts on a frame boundary and never sees garbage.
    """

    def __init__(self):
        self._buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes) -> list:
        self._buf.extend(data)
        frames = []
        while True:
            start = self._buf.find(0xD3)
            if start < 0:
                self._buf.clear()
                break
            if start:
                del self._buf[:start]
            if len(self._buf) < 6:
                break
            length = ((self._buf[1] & 0x03) << 8) | self._buf[2]
            total = length + 6
            if len(self._buf) < total:
                break
            frame = bytes(self._buf[:total])
            if crc24q(frame[: length + 3]) == int.from_bytes(frame[length + 3:], "big"):
                frames.append(frame)
                del self._buf[:total]
            else:
                self.crc_errors += 1
                del self._buf[:1]           # false sync byte, resynchronise
        # A stream that is not RTCM must not grow this buffer forever.
        if len(self._buf) > 4096:
            del self._buf[:-1030]
        return frames


def rtcm_type(frame: bytes) -> int:
    return (frame[3] << 4) | (frame[4] >> 4) if len(frame) >= 6 else 0


def _bits(data: bytes, pos: int, length: int, signed: bool = False) -> int:
    value = int.from_bytes(data, "big")
    total = len(data) * 8
    v = (value >> (total - pos - length)) & ((1 << length) - 1)
    if signed and v & (1 << (length - 1)):
        v -= 1 << length
    return v


def parse_arp(frame: bytes):
    """Station id and ECEF antenna reference point from RTCM 1005/1006."""
    payload = frame[3:-3]
    if len(payload) < 19:
        return None
    station = _bits(payload, 12, 12)
    x = _bits(payload, 34, 38, True) * 1e-4
    y = _bits(payload, 74, 38, True) * 1e-4
    z = _bits(payload, 114, 38, True) * 1e-4
    if not (x or y or z):
        return None
    lat, lon, h = ecef_to_llh(x, y, z)
    return {"station_id": station, "lat": lat, "lon": lon, "height": h}


def constellations(types) -> list:
    names = []
    ranges = (
        ("GPS", 1071, 1077, (1001, 1002, 1003, 1004)),
        ("GLO", 1081, 1087, (1009, 1010, 1011, 1012)),
        ("GAL", 1091, 1097, ()),
        ("SBAS", 1101, 1107, ()),
        ("QZS", 1111, 1117, ()),
        ("BDS", 1121, 1127, ()),
        ("IRN", 1131, 1137, ()),
    )
    for name, lo, hi, legacy in ranges:
        if any(lo <= t <= hi or t in legacy for t in types):
            names.append(name)
    return names


# ---------------------------------------------------------------------------
# Sinks: anything that receives a mount point's stream
# ---------------------------------------------------------------------------


class Sink:
    """A connection the caster writes corrections to: a rover, or an uplink."""

    _next_id = 1

    def __init__(self, writer, kind: str, chunked: bool = False):
        self.id = Sink._next_id
        Sink._next_id += 1
        self.writer = writer
        self.kind = kind
        self.chunked = chunked
        self.bytes_out = 0
        self.since = time.time()
        self.closed = asyncio.Event()
        self.close_reason = ""

    def send(self, data: bytes) -> None:
        if self.closed.is_set():
            return
        transport = self.writer.transport
        if transport.is_closing():
            self.close("connection closed")
            return
        if transport.get_write_buffer_size() > MAX_CLIENT_BACKLOG:
            self.close("too slow, backlog exceeded")
            return
        if self.chunked:
            self.writer.write(b"%X\r\n" % len(data) + data + b"\r\n")
        else:
            self.writer.write(data)
        self.bytes_out += len(data)

    def close(self, reason: str = "") -> None:
        if self.closed.is_set():
            return
        self.close_reason = reason
        self.closed.set()
        try:
            self.writer.close()
        except Exception:                               # noqa: BLE001
            pass


class Client(Sink):
    def __init__(self, writer, peer: str, user: str, mount: "Mount",
                 chunked: bool, agent: str, version: int):
        super().__init__(writer, "client", chunked)
        self.peer = peer
        self.user = user
        self.mount = mount
        self.agent = agent
        self.version = version
        self.gga = None                 # last parsed GGA from the rover

    def status(self) -> dict:
        d = {
            "id": self.id,
            "peer": self.peer,
            "user": self.user,
            "mount": self.mount.name,
            "agent": self.agent,
            "ntrip": self.version,
            "connected_s": round(time.time() - self.since),
            "bytes_out": self.bytes_out,
        }
        if self.gga:
            d["gga"] = dict(self.gga)
            arp = self.mount.position()
            if arp:
                d["gga"]["distance_km"] = round(
                    haversine_km(arp[0], arp[1], self.gga["lat"], self.gga["lon"]), 3)
        return d


FIX_NAMES = {0: "no fix", 1: "GPS", 2: "DGPS", 3: "PPS", 4: "RTK fixed",
             5: "RTK float", 6: "dead reckoning", 7: "manual", 8: "simulation"}


def parse_gga(sentence: bytes):
    try:
        text = sentence.decode("ascii", "replace").split("*")[0]
        f = text.split(",")
        if len(f) < 10 or not f[2] or not f[4]:
            return None
        lat = int(f[2][:2]) + float(f[2][2:]) / 60
        if f[3] == "S":
            lat = -lat
        lon = int(f[4][:3]) + float(f[4][3:]) / 60
        if f[5] == "W":
            lon = -lon
        quality = int(f[6] or 0)
        return {
            "lat": round(lat, 8),
            "lon": round(lon, 8),
            "fix": quality,
            "fix_name": FIX_NAMES.get(quality, str(quality)),
            "sats": int(f[7] or 0),
            "hdop": float(f[8] or 0),
            "alt": float(f[9] or 0),
            "age": float(f[13]) if len(f) > 13 and f[13] else None,
            "time": time.time(),
        }
    except (ValueError, IndexError):
        return None


# ---------------------------------------------------------------------------
# Mount points
# ---------------------------------------------------------------------------


class Mount:
    def __init__(self, name: str, cfg: dict, dynamic: bool = False):
        self.name = name
        self.cfg = cfg
        self.dynamic = dynamic
        self.source = cfg.get("source", "push").lower()
        self.password = resolve_password(cfg)
        fmt = str(cfg.get("format", "RTCM 3.3"))
        self.format = fmt
        self.passthrough = not fmt.upper().startswith("RTCM 3")
        self.client_auth = cfg.get("client_auth")
        self.allowed_users = cfg.get("users")      # optional list of usernames

        self.framer = RtcmFramer()
        self.sinks = set()

        self.source_peer = None        # who is feeding it right now
        self.source_agent = ""
        self.source_since = 0.0
        self.source_connected = False  # push/relay: a live upstream connection

        self.bytes_in = 0
        self.frames = 0
        self.last_data = 0.0
        self.types = Counter()
        self._type_last = {}
        self.type_interval = {}
        self.arp = None
        self._rate = deque()
        self.mcu = {}                  # health counters reported by the sketch

    # -- state --------------------------------------------------------------

    def online(self) -> bool:
        if self.source in ("push", "relay"):
            return self.source_connected
        return bool(self.last_data) and time.monotonic() - self.last_data < ONLINE_GRACE_S

    def position(self):
        if self.cfg.get("lat") is not None and self.cfg.get("lon") is not None:
            return float(self.cfg["lat"]), float(self.cfg["lon"])
        if self.arp:
            return self.arp["lat"], self.arp["lon"]
        return None

    def bitrate(self) -> int:
        now = time.monotonic()
        while self._rate and now - self._rate[0][0] > BITRATE_WINDOW_S:
            self._rate.popleft()
        if not self._rate:
            return 0
        span = max(now - self._rate[0][0], 1.0)
        return int(sum(n for _, n in self._rate) * 8 / span)

    def clients(self) -> list:
        return [s for s in self.sinks if isinstance(s, Client)]

    # -- data path ----------------------------------------------------------

    def publish(self, data: bytes) -> None:
        """Runs on the event loop. Never blocks."""
        if not data:
            return
        now = time.monotonic()
        self.bytes_in += len(data)
        self.last_data = now
        self._rate.append((now, len(data)))

        if self.passthrough:
            chunks = [data]
        else:
            chunks = self.framer.feed(data)
            for frame in chunks:
                self._note_frame(frame, now)

        for chunk in chunks:
            for sink in list(self.sinks):
                sink.send(chunk)
                if sink.closed.is_set():
                    self.sinks.discard(sink)

    def _note_frame(self, frame: bytes, now: float) -> None:
        t = rtcm_type(frame)
        self.frames += 1
        self.types[t] += 1
        last = self._type_last.get(t)
        if last is not None:
            dt = now - last
            prev = self.type_interval.get(t)
            self.type_interval[t] = dt if prev is None else prev * 0.8 + dt * 0.2
        self._type_last[t] = now
        if t in (1005, 1006):
            arp = parse_arp(frame)
            if arp:
                self.arp = arp

    # -- source table -------------------------------------------------------

    def str_record(self, caster_cfg: dict, auth: str) -> str:
        pos = self.position() or (0.0, 0.0)
        details = []
        for t in sorted(self.types):
            iv = self.type_interval.get(t)
            details.append(f"{t}({max(1, round(iv))})" if iv else str(t))
        nav = "+".join(constellations(self.types)) or self.cfg.get("nav_system", "")
        carrier = self.cfg.get("carrier", 2 if any(t >= 1004 for t in self.types) else 0)
        fields = [
            "STR",
            self.name,
            self.cfg.get("identifier", self.name),
            self.format,
            ",".join(details) or self.cfg.get("format_details", ""),
            str(carrier),
            nav,
            self.cfg.get("network", "UNO-Q"),
            self.cfg.get("country", caster_cfg.get("country", "")),
            f"{pos[0]:.2f}",
            f"{pos[1]:.2f}",
            "0",                    # no NMEA needed: a single base, not a network
            "0",                    # single-base solution
            self.cfg.get("generator", self.source_agent or "simpleRTK2B ZED-F9P"),
            "none",
            auth,
            "N",
            str(self.bitrate()),
            self.cfg.get("misc", ""),
        ]
        return ";".join(f.replace(";", ",") for f in fields)

    def status(self) -> dict:
        pos = self.position()
        return {
            "name": self.name,
            "source": self.source,
            "online": self.online(),
            "source_peer": self.source_peer,
            "source_agent": self.source_agent,
            "source_since": self.source_since or None,
            "bytes_in": self.bytes_in,
            "frames": self.frames,
            "crc_errors": self.framer.crc_errors,
            "bitrate_bps": self.bitrate(),
            "idle_s": round(time.monotonic() - self.last_data, 1) if self.last_data else None,
            "types": {str(t): n for t, n in sorted(self.types.items())},
            "nav_system": constellations(self.types),
            "station": self.arp,
            "position": list(pos) if pos else None,
            "clients": len(self.clients()),
            "mcu": self.mcu or None,
        }


# ---------------------------------------------------------------------------
# The caster
# ---------------------------------------------------------------------------


class Caster:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.started = time.time()
        self.loop = None
        self.mounts = {}
        self.uplinks = []
        self.users = {str(k): str(v) for k, v in cfg.get("users", {}).items()}
        self.client_auth = cfg.get("client_auth", "email")
        self._attempts = {}
        self._bans = {}
        self.total_connections = 0

        for name, mcfg in cfg.get("mountpoints", {}).items():
            if not MOUNT_NAME_RE.match(name):
                log(f"skipping mount point {name!r}: use letters, digits, _ and - only")
                continue
            mount = Mount(name, mcfg or {})
            if mount.source == "push" and not mount.password:
                log(f"mount point /{name} is a push mount with no password; "
                    f"bases will be refused until you set one")
            self.mounts[name] = mount

        for ucfg in cfg.get("uplinks", []):
            if ucfg.get("enabled", True):
                self.uplinks.append(Uplink(self, ucfg))

    # -- authentication -----------------------------------------------------

    def client_authorised(self, mount: Mount, creds) -> bool:
        mode = mount.client_auth or self.client_auth
        if mode == "open":
            return True
        if creds is None:
            return False
        user, password = creds
        if mount.allowed_users is not None and user not in mount.allowed_users:
            return False
        if mode == "email":
            return bool(EMAIL_RE.match(user))
        if mode == "users":
            want = self.users.get(user)
            return want is not None and want == password
        return False

    def auth_flag(self, mount: Mount) -> str:
        return "N" if (mount.client_auth or self.client_auth) == "open" else "B"

    # -- rate limiting ------------------------------------------------------

    def admit(self, ip: str) -> bool:
        if ip in ("127.0.0.1", "::1"):
            return True
        now = time.monotonic()
        until = self._bans.get(ip)
        if until and now < until:
            return False
        self._bans.pop(ip, None)

        rl = self.cfg.get("rate_limit", {})
        limit = int(rl.get("connections_per_minute", 30))
        attempts = self._attempts.setdefault(ip, deque())
        attempts.append(now)
        while attempts and now - attempts[0] > 60:
            attempts.popleft()
        if limit and len(attempts) > limit:
            ban = float(rl.get("ban_minutes", 5)) * 60
            self._bans[ip] = now + ban
            attempts.clear()
            log(f"{ip} opened more than {limit} connections in a minute; "
                f"refusing it for {ban / 60:.0f} min")
            return False
        return True

    # -- source table -------------------------------------------------------

    def sourcetable(self) -> str:
        c = self.cfg.get("caster", {})
        lines = []
        host = c.get("host", "")
        if host:
            lines.append(";".join([
                "CAS", host, str(self.cfg.get("port", 2101)),
                c.get("identifier", "UNO Q Caster"), c.get("operator", ""), "0",
                c.get("country", ""), f"{float(c.get('lat') or 0):.2f}",
                f"{float(c.get('lon') or 0):.2f}", "0.0.0.0", "0", SERVER_NAME,
            ]))
        lines.append(";".join([
            "NET", "UNO-Q", c.get("operator", "") or "UNO-Q",
            "N" if self.client_auth == "open" else "B", "N", "", "", "", "none",
        ]))
        for mount in sorted(self.mounts.values(), key=lambda m: m.name.lower()):
            if mount.online():
                lines.append(mount.str_record(c, self.auth_flag(mount)))
        return "\r\n".join(lines) + "\r\n"

    # -- status -------------------------------------------------------------

    def status(self) -> dict:
        clients = []
        for m in self.mounts.values():
            clients.extend(c.status() for c in m.clients())
        return {
            "server": SERVER_NAME,
            "uptime_s": round(time.time() - self.started),
            "connections_total": self.total_connections,
            "mountpoints": [m.status() for m in sorted(self.mounts.values(),
                                                         key=lambda m: m.name.lower())],
            "clients": sorted(clients, key=lambda c: c["id"]),
            "uplinks": [u.status() for u in self.uplinks],
        }

    # -- connection handling ------------------------------------------------

    async def handle(self, reader, writer):
        peername = writer.get_extra_info("peername") or ("?", 0)
        ip = str(peername[0])
        peer = f"{ip}:{peername[1]}"
        self.total_connections += 1

        if not self.admit(ip):
            writer.close()
            return

        try:
            head = await asyncio.wait_for(read_head(reader), HEADER_TIMEOUT_S)
        except (asyncio.TimeoutError, asyncio.IncompleteReadError, ConnectionError,
                ValueError):
            writer.close()
            return
        if head is None:
            writer.close()
            return
        request, headers = head

        try:
            parts = request.split()
            if not parts:
                return
            method = parts[0].upper()
            if method == "SOURCE":
                await self.serve_source_v1(parts, headers, reader, writer, peer)
            elif method == "POST" and len(parts) >= 2:
                await self.serve_source_v2(parts[1], headers, reader, writer, peer)
            elif method in ("GET", "HEAD") and len(parts) >= 2:
                await self.serve_get(method, parts[1], parts[2] if len(parts) > 2 else "",
                                     headers, reader, writer, peer)
            else:
                writer.write(b"HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\n")
        except (ConnectionError, asyncio.IncompleteReadError):
            pass
        except Exception as exc:                        # noqa: BLE001
            log(f"{peer}: unexpected error: {exc!r}")
        finally:
            try:
                await writer.drain()
            except Exception:                           # noqa: BLE001
                pass
            writer.close()

    # GET: source table, status page, or a rover asking for a stream ---------

    async def serve_get(self, method, path, proto, headers, reader, writer, peer):
        v2 = "ntrip/2" in headers.get("ntrip-version", "").lower()
        agent = headers.get("user-agent", "")
        is_ntrip = v2 or "ntrip" in agent.lower()
        path = path.split("?", 1)[0]
        name = path.lstrip("/")

        if not is_ntrip and self.cfg.get("status_page", True):
            if name in ("", "status", "index.html"):
                body = render_status_html(self).encode("utf-8")
                return self.http_reply(writer, 200, "text/html; charset=utf-8", body, method)
            if name == "status.json":
                body = json.dumps(self.status(), indent=1).encode("utf-8")
                return self.http_reply(writer, 200, "application/json", body, method)
        if name in ("sourcetable", "sourcetable.txt"):
            body = (self.sourcetable() + "ENDSOURCETABLE\r\n").encode("utf-8")
            return self.http_reply(writer, 200, "text/plain; charset=utf-8", body, method)

        mount = self.mounts.get(name)
        if not name or mount is None:
            return self.send_sourcetable(writer, v2, method)

        creds = parse_basic_auth(headers.get("authorization", ""))
        if not self.client_authorised(mount, creds):
            log(f"{peer} refused /{name}: "
                f"{'no credentials' if creds is None else 'bad credentials'}")
            if v2:
                writer.write((
                    "HTTP/1.1 401 Unauthorized\r\n"
                    "Ntrip-Version: Ntrip/2.0\r\n"
                    f"Server: {SERVER_NAME}\r\n"
                    f'WWW-Authenticate: Basic realm="/{name}"\r\n'
                    "Content-Length: 0\r\nConnection: close\r\n\r\n").encode("ascii"))
            else:
                writer.write((
                    "HTTP/1.0 401 Unauthorized\r\n"
                    f"Server: {SERVER_NAME}\r\n"
                    f'WWW-Authenticate: Basic realm="/{name}"\r\n'
                    "\r\n").encode("ascii"))
            return

        if method == "HEAD":
            return

        user = creds[0] if creds else ""
        if v2:
            writer.write((
                "HTTP/1.1 200 OK\r\n"
                "Ntrip-Version: Ntrip/2.0\r\n"
                f"Server: {SERVER_NAME}\r\n"
                f"Date: {http_date()}\r\n"
                "Cache-Control: no-store, no-cache, max-age=0\r\n"
                "Pragma: no-cache\r\n"
                "Connection: close\r\n"
                "Content-Type: gnss/data\r\n"
                "Transfer-Encoding: chunked\r\n\r\n").encode("ascii"))
        else:
            writer.write(b"ICY 200 OK\r\n\r\n")

        client = Client(writer, peer, user, mount, chunked=v2, agent=agent,
                        version=2 if v2 else 1)
        mount.sinks.add(client)
        state = "" if mount.online() else " (mount point offline; waiting for its base)"
        log(f"rover {peer} user={user or '-'} connected to /{name} "
            f"via NTRIP v{client.version}{state}")

        reader_task = asyncio.ensure_future(self.read_rover(client, reader))
        closed_task = asyncio.ensure_future(client.closed.wait())
        await asyncio.wait({reader_task, closed_task}, return_when=asyncio.FIRST_COMPLETED)
        reader_task.cancel()
        closed_task.cancel()
        mount.sinks.discard(client)
        reason = client.close_reason or "disconnected"
        log(f"rover {peer} left /{name} after {fmt_duration(time.time() - client.since)}, "
            f"{fmt_bytes(client.bytes_out)} sent ({reason})")
        client.close(reason)

    async def read_rover(self, client: Client, reader) -> None:
        """Collects the NMEA GGA a rover reports back, for the status page."""
        buf = b""
        while True:
            data = await reader.read(1024)
            if not data:
                return
            buf = (buf + data)[-4096:]
            matches = list(GGA_RE.finditer(buf))
            for m in matches:
                gga = parse_gga(m.group(0))
                if gga:
                    client.gga = gga
            if matches:
                buf = buf[matches[-1].end():]

    def send_sourcetable(self, writer, v2: bool, method: str = "GET") -> None:
        body = (self.sourcetable() + "ENDSOURCETABLE\r\n").encode("utf-8")
        if v2:
            head = (
                "HTTP/1.1 200 OK\r\n"
                "Ntrip-Version: Ntrip/2.0\r\n"
                f"Server: {SERVER_NAME}\r\n"
                f"Date: {http_date()}\r\n"
                "Connection: close\r\n"
                "Content-Type: gnss/sourcetable\r\n"
                f"Content-Length: {len(body)}\r\n\r\n")
        else:
            head = (
                "SOURCETABLE 200 OK\r\n"
                f"Server: {SERVER_NAME}\r\n"
                f"Date: {http_date()}\r\n"
                "Connection: close\r\n"
                "Content-Type: text/plain\r\n"
                f"Content-Length: {len(body)}\r\n\r\n")
        writer.write(head.encode("ascii") + (b"" if method == "HEAD" else body))

    def http_reply(self, writer, code: int, ctype: str, body: bytes, method: str = "GET"):
        reason = {200: "OK", 404: "Not Found"}.get(code, "OK")
        writer.write((
            f"HTTP/1.1 {code} {reason}\r\n"
            f"Server: {SERVER_NAME}\r\n"
            f"Date: {http_date()}\r\n"
            f"Content-Type: {ctype}\r\n"
            "Cache-Control: no-store\r\n"
            f"Content-Length: {len(body)}\r\n"
            "Connection: close\r\n\r\n").encode("ascii")
            + (b"" if method == "HEAD" else body))

    # SOURCE / POST: a base station pushing corrections in -------------------

    def _source_mount(self, name: str, password: str):
        """Returns (mount, error) for a base trying to feed /name."""
        mount = self.mounts.get(name)
        if mount is None:
            dyn = self.cfg.get("dynamic_mounts", {})
            if not dyn.get("enabled") or not MOUNT_NAME_RE.match(name):
                return None, "bad mount"
            want = resolve_password(dyn)
            if not want or password != want:
                return None, "bad password"
            mount = Mount(name, {"source": "push", "password": want}, dynamic=True)
            self.mounts[name] = mount
            log(f"created dynamic mount point /{name}")
            return mount, None
        if mount.source != "push":
            return None, "bad mount"
        if not mount.password or password != mount.password:
            return None, "bad password"
        if mount.source_connected:
            return None, "taken"
        return mount, None

    async def serve_source_v1(self, parts, headers, reader, writer, peer):
        # SOURCE <password> /<mount>  -- some servers omit the leading slash.
        if len(parts) >= 3:
            password, name = parts[1], parts[2]
        elif len(parts) == 2:
            password, name = "", parts[1]
        else:
            writer.write(b"ERROR - Bad Mountpoint\r\n")
            return
        name = name.lstrip("/")
        mount, error = self._source_mount(name, password)
        if error:
            writer.write({
                "bad mount": b"ERROR - Bad Mountpoint\r\n",
                "bad password": b"ERROR - Bad Password\r\n",
                "taken": b"ERROR - Mount Point Taken or Invalid\r\n",
            }[error])
            log(f"base {peer} refused for /{name}: {error}")
            return
        writer.write(b"ICY 200 OK\r\n\r\n")
        await writer.drain()
        await self.pump_source(mount, reader, peer, headers.get("source-agent", ""),
                               chunked=False)

    async def serve_source_v2(self, path, headers, reader, writer, peer):
        name = path.split("?", 1)[0].lstrip("/")
        creds = parse_basic_auth(headers.get("authorization", ""))
        mount, error = self._source_mount(name, creds[1] if creds else "")
        if error:
            code = {"bad mount": "404 Not Found", "bad password": "401 Unauthorized",
                    "taken": "409 Conflict"}[error]
            writer.write((
                f"HTTP/1.1 {code}\r\n"
                "Ntrip-Version: Ntrip/2.0\r\n"
                f"Server: {SERVER_NAME}\r\n"
                "Content-Length: 0\r\nConnection: close\r\n\r\n").encode("ascii"))
            log(f"base {peer} refused for /{name}: {error}")
            return
        writer.write((
            "HTTP/1.1 200 OK\r\n"
            "Ntrip-Version: Ntrip/2.0\r\n"
            f"Server: {SERVER_NAME}\r\n"
            f"Date: {http_date()}\r\n"
            "Connection: close\r\n\r\n").encode("ascii"))
        await writer.drain()
        chunked = "chunked" in headers.get("transfer-encoding", "").lower()
        agent = headers.get("user-agent", "")
        await self.pump_source(mount, reader, peer, agent, chunked=chunked)

    async def pump_source(self, mount: Mount, reader, peer: str, agent: str,
                          chunked: bool) -> None:
        mount.source_connected = True
        mount.source_peer = peer
        mount.source_agent = agent.replace("NTRIP ", "").strip()
        mount.source_since = time.time()
        log(f"base {peer} is feeding /{mount.name}"
            f"{' (' + mount.source_agent + ')' if mount.source_agent else ''}")
        idle = float(mount.cfg.get("idle_timeout_s", 60))
        received = 0
        try:
            stream = read_chunked(reader, idle) if chunked else read_raw(reader, idle)
            async for data in stream:
                received += len(data)
                mount.publish(data)
            reason = "closed by the base"
        except asyncio.TimeoutError:
            reason = f"no data for {idle:.0f} s"
        except (ConnectionError, asyncio.IncompleteReadError, ValueError) as exc:
            reason = str(exc) or exc.__class__.__name__
        finally:
            mount.source_connected = False
            mount.source_peer = None
        log(f"base {peer} stopped feeding /{mount.name} after "
            f"{fmt_duration(time.time() - mount.source_since)}, "
            f"{fmt_bytes(received)} received ({reason})")
        if mount.dynamic and not mount.clients():
            self.mounts.pop(mount.name, None)

    # -- lifecycle ----------------------------------------------------------

    async def run(self, stop: asyncio.Event) -> None:
        self.loop = asyncio.get_running_loop()
        port = int(self.cfg.get("port", 2101))
        server = await asyncio.start_server(self.handle, host=None, port=port,
                                            reuse_address=True)
        log(f"caster listening on port {port}; mount points: "
            + (", ".join(f"/{m.name} ({m.source})" for m in self.mounts.values()) or "none"))

        tasks = [asyncio.ensure_future(u.run(stop)) for u in self.uplinks]
        for mount in self.mounts.values():
            if mount.source == "relay":
                tasks.append(asyncio.ensure_future(run_relay(mount, stop)))
            elif mount.source == "serial":
                start_serial_source(self.loop, mount, stop)
        tasks.append(asyncio.ensure_future(self.report_loop(stop)))

        try:
            await stop.wait()
        finally:
            server.close()
            for t in tasks:
                t.cancel()
            for m in self.mounts.values():
                for s in list(m.sinks):
                    s.close("caster shutting down")
            log("caster stopped")

    async def report_loop(self, stop: asyncio.Event) -> None:
        while not stop.is_set():
            try:
                await asyncio.wait_for(stop.wait(), STATS_INTERVAL_S)
                return
            except asyncio.TimeoutError:
                pass
            for m in self.mounts.values():
                state = "online" if m.online() else "offline"
                types = " ".join(f"{t}x{n}" for t, n in sorted(m.types.items())) or "none"
                log(f"/{m.name} {state} | {m.bitrate()} bit/s | in {fmt_bytes(m.bytes_in)} "
                    f"| frames {m.frames} crc_err {m.framer.crc_errors} "
                    f"| rovers {len(m.clients())} | types {types}")
                if m.mcu and m.mcu.get("bad_crc"):
                    log(f"/{m.name} mcu | accepted {m.mcu['frames']} "
                        f"rejected {m.mcu['bad_crc']} | ovf {m.mcu['overflows']} "
                        f"| forced {m.mcu['forced']}")
            for u in self.uplinks:
                log(f"uplink {u.label} {u.state}")


# ---------------------------------------------------------------------------
# Header and body readers
# ---------------------------------------------------------------------------


async def read_head(reader):
    """Reads a request line and headers. Accepts bare-LF line endings, which
    a number of embedded NTRIP servers still send."""
    request = None
    headers = {}
    total = 0
    for _ in range(MAX_HEADER_LINES):
        line = await reader.readline()
        if not line:
            return None
        total += len(line)
        if total > MAX_HEADER_BYTES:
            raise ValueError("header too large")
        text = line.decode("latin-1").rstrip("\r\n")
        if request is None:
            if not text:
                continue
            request = text
            continue
        if not text:
            return request, headers
        key, _, value = text.partition(":")
        headers[key.strip().lower()] = value.strip()
    raise ValueError("too many header lines")


async def read_raw(reader, idle: float):
    while True:
        data = await asyncio.wait_for(reader.read(4096), idle)
        if not data:
            return
        yield data


async def read_chunked(reader, idle: float):
    while True:
        size_line = await asyncio.wait_for(reader.readline(), idle)
        if not size_line:
            return
        size_text = size_line.split(b";", 1)[0].strip()
        if not size_text:
            continue
        size = int(size_text, 16)
        if size == 0:
            return
        data = await asyncio.wait_for(reader.readexactly(size), idle)
        await asyncio.wait_for(reader.readline(), idle)          # trailing CRLF
        yield data


# ---------------------------------------------------------------------------
# Uplinks: push a local mount point to another caster
# ---------------------------------------------------------------------------


class Uplink:
    def __init__(self, caster: Caster, cfg: dict):
        self.caster = caster
        self.cfg = cfg
        self.mount_name = cfg.get("mountpoint", "")
        self.host = cfg.get("host", "")
        self.port = int(cfg.get("port", 2101))
        self.remote_mount = cfg.get("remote_mountpoint", self.mount_name)
        self.version = int(cfg.get("ntrip_version", 1))
        self.label = f"/{self.mount_name} -> {self.host}:{self.port}/{self.remote_mount}"
        self.state = "starting"
        self.bytes_out = 0
        self.since = 0.0

    def status(self) -> dict:
        return {"mountpoint": self.mount_name, "host": self.host, "port": self.port,
                "remote_mountpoint": self.remote_mount, "state": self.state,
                "bytes_out": self.bytes_out,
                "connected_s": round(time.time() - self.since) if self.since else None}

    async def run(self, stop: asyncio.Event) -> None:
        mount = self.caster.mounts.get(self.mount_name)
        if mount is None:
            self.state = f"disabled: no local mount point /{self.mount_name}"
            log(f"uplink {self.label}: {self.state}")
            return
        if not self.host:
            self.state = 'disabled: no "host" set'
            log(f"uplink {self.label}: {self.state}")
            return
        backoff = RECONNECT_MIN_S
        while not stop.is_set():
            password = resolve_password(self.cfg)
            if not password:
                self.state = ("disabled: no password -- create "
                              f"{self.cfg.get('password_file', 'a password file')} "
                              "in the app folder")
                log(f"uplink {self.label}: {self.state}")
                return

            # Don't hold a remote mount point open with nothing to send: casters
            # treat an idle feed as a fault.
            if not mount.online():
                self.state = "waiting for local data"
                await asyncio.sleep(2)
                continue

            sink = None
            try:
                self.state = "connecting"
                reader, writer = await asyncio.wait_for(
                    asyncio.open_connection(self.host, self.port), 15)
                await self._handshake(reader, writer, password)
                backoff = RECONNECT_MIN_S
                self.state = "up"
                self.since = time.time()
                log(f"uplink {self.label}: accepted")
                sink = Sink(writer, "uplink", chunked=self.version == 2)
                mount.sinks.add(sink)

                async def watch_remote():
                    # Drain whatever the caster sends so its buffer cannot fill,
                    # and notice when it hangs up.
                    while await reader.read(256):
                        pass
                    sink.close("remote caster closed the connection")

                waiters = [asyncio.ensure_future(watch_remote()),
                           asyncio.ensure_future(stop.wait()),
                           asyncio.ensure_future(sink.closed.wait())]
                await asyncio.wait(waiters, return_when=asyncio.FIRST_COMPLETED)
                for w in waiters:
                    w.cancel()
                reason = sink.close_reason or "stopped"
                sink.close(reason)
                if not stop.is_set():
                    log(f"uplink {self.label}: down ({reason})")
            except Exception as exc:                    # noqa: BLE001
                log(f"uplink {self.label}: {exc}")
                self.state = f"down: {exc}"
            finally:
                if sink is not None:
                    self.bytes_out += sink.bytes_out
                    mount.sinks.discard(sink)
                    sink.close()
                self.since = 0.0

            if stop.is_set():
                break
            self.state = f"retrying in {backoff:.0f} s"
            try:
                await asyncio.wait_for(stop.wait(), backoff)
            except asyncio.TimeoutError:
                pass
            backoff = min(backoff * 2, RECONNECT_MAX_S)

    async def _handshake(self, reader, writer, password: str) -> None:
        if self.version == 2:
            user = self.cfg.get("username", self.remote_mount)
            writer.write((
                f"POST /{self.remote_mount} HTTP/1.1\r\n"
                f"Host: {self.host}:{self.port}\r\n"
                "Ntrip-Version: Ntrip/2.0\r\n"
                f"User-Agent: NTRIP {SERVER_NAME}\r\n"
                f"Authorization: {basic_auth_header(user, password)}\r\n"
                "Content-Type: gnss/data\r\n"
                "Transfer-Encoding: chunked\r\n"
                "Connection: close\r\n\r\n").encode("ascii"))
        else:
            writer.write((
                f"SOURCE {password} /{self.remote_mount}\r\n"
                f"Source-Agent: NTRIP {SERVER_NAME}\r\n"
                "STR: \r\n\r\n").encode("ascii"))
        await writer.drain()
        reply = await asyncio.wait_for(reader.readline(), 15)
        text = reply.decode("ascii", "replace").strip()
        if b" 200 " in reply or reply.startswith(b"ICY 200") or b"200 OK" in reply:
            if self.version == 2:
                # Consume the remaining response headers.
                while (await asyncio.wait_for(reader.readline(), 15)).strip():
                    pass
            return
        writer.close()
        hints = {
            "bad password": "the remote caster rejected the password",
            "taken": "another session already feeds that mount point; "
                     "the caster usually times it out within ~60 s",
            "bad mount": "the mount point is not registered on the remote caster",
        }
        lowered = text.lower()
        for needle, hint in hints.items():
            if needle in lowered:
                raise RuntimeError(f"{text} -- {hint}")
        raise RuntimeError(f"refused: {text!r}")


# ---------------------------------------------------------------------------
# Local sources
# ---------------------------------------------------------------------------


async def run_relay(mount: Mount, stop: asyncio.Event) -> None:
    """Pulls a stream from another caster, as a rover would, and re-serves it."""
    cfg = mount.cfg
    host = cfg.get("host", "")
    port = int(cfg.get("port", 2101))
    remote = cfg.get("remote_mountpoint", mount.name)
    user = cfg.get("username", "")
    password = cfg.get("remote_password", "") or (
        read_secret_file(cfg["remote_password_file"]) if cfg.get("remote_password_file") else "")
    gga = cfg.get("gga", "")
    label = f"relay {host}:{port}/{remote} -> /{mount.name}"
    if not host:
        log(f'relay -> /{mount.name}: disabled: no "host" set')
        return
    backoff = RECONNECT_MIN_S

    while not stop.is_set():
        writer = None
        try:
            reader, writer = await asyncio.wait_for(asyncio.open_connection(host, port), 15)
            auth = f"Authorization: {basic_auth_header(user, password)}\r\n" if user else ""
            writer.write((
                f"GET /{remote} HTTP/1.0\r\n"
                f"Host: {host}\r\n"
                f"User-Agent: NTRIP {SERVER_NAME}\r\n"
                f"{auth}"
                "Accept: */*\r\nConnection: close\r\n\r\n").encode("ascii"))
            await writer.drain()
            status = await asyncio.wait_for(reader.readline(), 15)
            if not status.startswith(b"ICY 200") and b" 200 " not in status:
                raise RuntimeError(f"refused: {status.decode('ascii', 'replace').strip()!r}")
            if status.startswith(b"SOURCETABLE"):
                raise RuntimeError("got the source table instead of a stream -- "
                                   "wrong mount point name or missing credentials")
            if not status.startswith(b"ICY"):
                # NTRIP v2 / HTTP: skip the rest of the response headers.
                # (After "ICY 200 OK" any blank line is not RTCM, and the
                # framer discards it.)
                while (await asyncio.wait_for(reader.readline(), 15)).strip():
                    pass

            mount.source_connected = True
            mount.source_peer = f"{host}:{port}/{remote}"
            mount.source_since = time.time()
            backoff = RECONNECT_MIN_S
            log(f"{label}: streaming")

            last_gga = 0.0
            while not stop.is_set():
                if gga and time.monotonic() - last_gga > 10:
                    writer.write(gga.strip().encode("ascii") + b"\r\n")
                    last_gga = time.monotonic()
                data = await asyncio.wait_for(reader.read(4096), 60)
                if not data:
                    raise ConnectionError("remote caster closed the stream")
                mount.publish(data)
        except Exception as exc:                        # noqa: BLE001
            if not stop.is_set():
                log(f"{label}: {exc or exc.__class__.__name__}")
        finally:
            mount.source_connected = False
            mount.source_peer = None
            if writer is not None:
                writer.close()
        if stop.is_set():
            break
        try:
            await asyncio.wait_for(stop.wait(), backoff)
        except asyncio.TimeoutError:
            pass
        backoff = min(backoff * 2, RECONNECT_MAX_S)


def start_serial_source(loop, mount: Mount, stop: asyncio.Event) -> None:
    """Reads a receiver attached to a serial port, on its own thread."""
    device = mount.cfg.get("device", "/dev/ttyACM0")
    baud = int(mount.cfg.get("baud", 38400))

    def reader():
        try:
            import serial                               # pyserial
        except ImportError:
            log(f"/{mount.name}: the serial source needs pyserial "
                f"(add 'pyserial' to python/requirements.txt)")
            return
        while not stop.is_set():
            try:
                with serial.Serial(device, baud, timeout=1) as port:
                    log(f"/{mount.name}: reading {device} at {baud} baud")
                    while not stop.is_set():
                        data = port.read(1024)
                        if data:
                            loop.call_soon_threadsafe(mount.publish, data)
            except Exception as exc:                    # noqa: BLE001
                log(f"/{mount.name}: serial error: {exc}; retrying in 5 s")
                time.sleep(5)

    threading.Thread(target=reader, name=f"serial-{mount.name}", daemon=True).start()


def start_bridge_source(loop, mount: Mount):
    """Receives RTCM from the sketch over the Router Bridge. Returns App."""
    try:
        from arduino.app_utils import App, Bridge
    except ImportError:
        from arduino.app_bridge import Bridge           # older App Lab layout
        from arduino.app_utils import App

    def on_rtcm_chunk(seq, payload):
        # The sketch sends a std::vector<uint8_t>, which msgpack encodes as a
        # bin and Python decodes straight to bytes.
        if isinstance(payload, str):
            payload = payload.encode("latin-1")
        loop.call_soon_threadsafe(mount.publish, bytes(payload))

    def on_rtcm_stat(frames, bad_crc, forwarded, overflows=0, max_send_ms=0, forced=0):
        mount.mcu = {"frames": int(frames), "bad_crc": int(bad_crc),
                     "forwarded": int(forwarded), "overflows": int(overflows),
                     "max_send_ms": int(max_send_ms), "forced": int(forced)}

    Bridge.provide("rtcm_chunk", on_rtcm_chunk)
    Bridge.provide("rtcm_stat", on_rtcm_stat)
    log(f"/{mount.name}: listening for RTCM on the Router Bridge")
    return App


# ---------------------------------------------------------------------------
# Status page
# ---------------------------------------------------------------------------

STATUS_CSS = """
:root{--bg:#f6f7f9;--card:#fff;--ink:#16181d;--muted:#5d6470;--line:#e2e5ea;
--ok:#1a7f4b;--okbg:#e3f4ea;--bad:#a8341f;--badbg:#fbe9e5;--warn:#8a5a00;--warnbg:#fdf1d8}
@media (prefers-color-scheme:dark){:root{--bg:#111317;--card:#1a1d23;--ink:#e8eaee;
--muted:#9aa1ad;--line:#2b3039;--ok:#5fd394;--okbg:#173527;--bad:#ff8f78;--badbg:#3d1d17;
--warn:#f2c060;--warnbg:#3a2d10}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);
font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:1100px;margin:0 auto;padding:20px 16px 48px}
h1{font-size:20px;margin:0 0 2px}h2{font-size:15px;margin:28px 0 8px}
.sub{color:var(--muted);margin:0 0 8px}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;overflow-x:auto}
table{border-collapse:collapse;width:100%;min-width:640px}
th,td{text-align:left;padding:8px 12px;border-bottom:1px solid var(--line);vertical-align:top}
th{font-weight:600;color:var(--muted);font-size:12px;text-transform:uppercase;letter-spacing:.03em}
tr:last-child td{border-bottom:0}td.num{font-variant-numeric:tabular-nums;white-space:nowrap}
.pill{display:inline-block;padding:1px 8px;border-radius:99px;font-size:12px;font-weight:600}
.ok{color:var(--ok);background:var(--okbg)}.bad{color:var(--bad);background:var(--badbg)}
.warn{color:var(--warn);background:var(--warnbg)}
.mono{font-family:ui-monospace,Consolas,monospace;font-size:12px}
.empty{color:var(--muted);padding:14px 12px}
a{color:inherit}
"""


def render_status_html(caster: Caster) -> str:
    st = caster.status()
    esc = html.escape
    c = caster.cfg.get("caster", {})
    rows = []
    for m in st["mountpoints"]:
        pill = ('<span class="pill ok">online</span>' if m["online"]
                else '<span class="pill bad">offline</span>')
        pos = m["position"]
        where = f"{pos[0]:.5f}, {pos[1]:.5f}" if pos else "&ndash;"
        if m["station"]:
            where += f'<br><span class="sub">h {m["station"]["height"]:.2f} m, ' \
                     f'station {m["station"]["station_id"]}</span>'
        types = " ".join(m["types"].keys()) or "&ndash;"
        feeder = esc(m["source_peer"] or "") or esc(m["source"])
        health = f'crc err {m["crc_errors"]}'
        if m["mcu"]:
            health += f' &middot; mcu rejected {m["mcu"]["bad_crc"]}/{m["mcu"]["frames"]}'
        rows.append(
            f'<tr><td><b>/{esc(m["name"])}</b><br><span class="sub">{feeder}</span></td>'
            f'<td>{pill}</td><td class="num">{m["bitrate_bps"]} bit/s<br>'
            f'<span class="sub">{fmt_bytes(m["bytes_in"])}</span></td>'
            f'<td>{"+".join(m["nav_system"]) or "&ndash;"}<br>'
            f'<span class="mono">{types}</span></td>'
            f'<td class="num">{where}</td><td class="num">{m["clients"]}</td>'
            f'<td class="num">{health}</td></tr>')
    mounts_html = ("<table><tr><th>Mount point</th><th>State</th><th>Rate</th>"
                   "<th>Signals</th><th>Position</th><th>Rovers</th><th>Health</th></tr>"
                   + "".join(rows) + "</table>") if rows else \
        '<div class="empty">No mount points configured.</div>'

    crow = []
    for cl in st["clients"]:
        g = cl.get("gga")
        if g:
            cls = "ok" if g["fix"] == 4 else "warn" if g["fix"] == 5 else "bad"
            fix = f'<span class="pill {cls}">{esc(g["fix_name"])}</span> ' \
                  f'<span class="sub">{g["sats"]} sats</span>'
            dist = f'{g["distance_km"]:.2f} km' if "distance_km" in g else "&ndash;"
        else:
            fix, dist = '<span class="sub">no GGA sent</span>', "&ndash;"
        crow.append(
            f'<tr><td class="mono">{esc(cl["peer"])}</td><td>{esc(cl["user"] or "-")}</td>'
            f'<td>/{esc(cl["mount"])}</td><td>v{cl["ntrip"]}</td><td>{fix}</td>'
            f'<td class="num">{dist}</td><td class="num">{fmt_duration(cl["connected_s"])}</td>'
            f'<td class="num">{fmt_bytes(cl["bytes_out"])}</td></tr>')
    clients_html = ("<table><tr><th>Address</th><th>User</th><th>Mount</th><th>NTRIP</th>"
                    "<th>Rover fix</th><th>Baseline</th><th>Connected</th><th>Sent</th></tr>"
                    + "".join(crow) + "</table>") if crow else \
        '<div class="empty">No rovers connected.</div>'

    urow = []
    for u in st["uplinks"]:
        cls = "ok" if u["state"] == "up" else "warn"
        urow.append(
            f'<tr><td>/{esc(u["mountpoint"])}</td>'
            f'<td class="mono">{esc(u["host"])}:{u["port"]}/{esc(u["remote_mountpoint"])}</td>'
            f'<td><span class="pill {cls}">{esc(u["state"])}</span></td>'
            f'<td class="num">{fmt_bytes(u["bytes_out"])}</td></tr>')
    uplinks_html = ("<h2>Uplinks</h2><div class=\"card\"><table><tr><th>Local</th>"
                    "<th>Remote</th><th>State</th><th>Sent</th></tr>"
                    + "".join(urow) + "</table></div>") if urow else ""

    title = esc(c.get("identifier", "UNO Q Caster"))
    return (
        "<!doctype html><html lang=en><head><meta charset=utf-8>"
        '<meta name=viewport content="width=device-width,initial-scale=1">'
        '<meta http-equiv=refresh content="5">'
        f"<title>{title}</title><style>{STATUS_CSS}</style></head><body><main>"
        f"<h1>{title}</h1>"
        f'<p class="sub">{SERVER_NAME} &middot; up {fmt_duration(st["uptime_s"])} '
        f'&middot; port {caster.cfg.get("port", 2101)} &middot; rover auth: '
        f'{esc(caster.client_auth)} &middot; <a href="/status.json">status.json</a> '
        f'&middot; <a href="/sourcetable">source table</a></p>'
        f'<h2>Mount points</h2><div class="card">{mounts_html}</div>'
        f'<h2>Rovers</h2><div class="card">{clients_html}</div>'
        f"{uplinks_html}</main></body></html>")


# ---------------------------------------------------------------------------
# Configuration and entry point
# ---------------------------------------------------------------------------


def load_config() -> dict:
    cfg = json.loads(json.dumps(DEFAULT_CONFIG))
    try:
        with open(CONFIG_PATH, "r", encoding="utf-8-sig") as fh:
            user = json.load(fh)
    except FileNotFoundError:
        log(f"no {CONFIG_PATH}; serving the sketch's stream as /UNOQ with open access")
        user = {"client_auth": "open", "mountpoints": {"UNOQ": {"source": "bridge"}}}
    except json.JSONDecodeError as exc:
        log(f"{CONFIG_PATH} is not valid JSON: {exc}")
        raise SystemExit(1)
    for key, value in user.items():
        if key.startswith("_"):
            continue                # "_comment" keys document the file
        if isinstance(value, dict) and isinstance(cfg.get(key), dict) and key != "mountpoints":
            cfg[key].update(value)
        else:
            cfg[key] = value
    if "PORT" in os.environ:
        cfg["port"] = int(os.environ["PORT"])
    return cfg


def main() -> int:
    cfg = load_config()
    caster = Caster(cfg)
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    stop = asyncio.Event()

    bridge_mounts = [m for m in caster.mounts.values() if m.source == "bridge"]
    if len(bridge_mounts) > 1:
        log("only one mount point can use the bridge source; using "
            f"/{bridge_mounts[0].name}")

    App = None
    if bridge_mounts:
        try:
            App = start_bridge_source(loop, bridge_mounts[0])
        except ImportError:
            log(f"/{bridge_mounts[0].name}: the bridge source needs Arduino App Lab; "
                "this mount point will stay offline")

    def request_stop(*_):
        loop.call_soon_threadsafe(stop.set)

    if App is None:
        # Standalone: the caster owns the main thread.
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                signal.signal(sig, request_stop)
            except (ValueError, OSError):
                pass
        try:
            loop.run_until_complete(caster.run(stop))
        except KeyboardInterrupt:
            pass
        return 0

    # Under App Lab, App.run() must own the main thread so the Bridge keeps
    # being serviced; the caster runs its event loop on a worker thread.
    worker = threading.Thread(target=loop.run_until_complete, args=(caster.run(stop),),
                              name="caster", daemon=True)
    worker.start()

    def user_loop():
        time.sleep(1.0)
        if not worker.is_alive():
            raise SystemExit("caster thread exited")

    try:
        App.run(user_loop=user_loop)
    finally:
        request_stop()
        worker.join(timeout=5)
    return 0


if __name__ == "__main__":
    sys.exit(main())
