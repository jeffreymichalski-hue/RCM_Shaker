"""Livox Mid-360 lidar: its Ethernet protocol, a client, a simulated lidar, and its built-in IMU as an A2 RCM Shaker IMU.

Written from Livox's published protocol (Livox wiki, "Livox LiDAR Communication Protocol - Mid360") with Livox-SDK2 1.5.2 (MIT) as the
reference for the command framing and the checksums. Nothing here needs Tk or any package beyond the standard library.

The lidar speaks UDP on five port pairs (lidar port / host port):
  56000            discovery (a search frame broadcast to 56000; the lidar answers with its type, serial number and address)
  56100 / 56101    commands: set parameters (0x0100), read parameters (0x0101), each a list of key / length / value
  56200 / 56201    the information push, once a second: the same key / value list (serial, firmware, work state, addresses, ...)
  56300 / 56301    point cloud: a 36-byte header, then 96 points of 14 bytes (x, y, z in mm, reflectivity, tag)
  56400 / 56401    IMU, 200 Hz: the same header, then six floats - gyro x, y, z in rad/s and acceleration x, y, z in g

Frames on the command and push ports: sof 0xAA, version, length, sequence, command id, command type (0 request, 1 answer), sender
(0 host, 1 lidar), six reserved bytes, CRC-16/CCITT-FALSE of those 18 bytes, CRC-32 of the data, the data.

The lidar's frame is X forward, Y left, Z up (out of the dome), and the IMU's axes are the point cloud's (Mid-360 user manual). A2 RCM Shaker's
IMU pages work in X forward, Y right, Z down, so LivoxImu turns each sample half a turn about X (y and z change sign) and converts g to
m/s2. The Mid-360 reports rates and accelerations only - no attitude - and keeps no IMU calibration, so LivoxImu estimates the attitude
(gyro integrated, pulled to gravity; the heading is relative, as a VN-100 with no magnet) and keeps the mount orientation and the gyro
calibration itself, per lidar serial number, in axddata/livox_imu_calibrations.json.

LivoxClient      the host's side: discovery, parameters, the three data streams, rates and loss
SimMid360        a lidar on the loopback that answers the same frames and streams a simulated room and IMU (--sim and the tests)
LivoxImu         the built-in IMU with the interface the Sensors page calibrates through (read, ref frame, gyro calibration, tare)
LivoxManager     what the pages share: the settings, the open lidars (a simulated one and a real one can be open together)
"""
import binascii
import json
import math
import os
import random
import selectors
import socket
import struct
import threading
import time
import zlib
from collections import deque
from typing import Dict, List, Optional, Tuple

from . import sensors as S

G = S.G
SOF = 0xAA
CMD_SEARCH, CMD_SET, CMD_GET, CMD_PUSH, CMD_REBOOT = 0x0000, 0x0100, 0x0101, 0x0102, 0x0200
DETECT_PORT = 56000
LIDAR_PORTS = {"cmd": 56100, "push": 56200, "point": 56300, "imu": 56400}
HOST_PORTS = {"cmd": 56101, "push": 56201, "point": 56301, "imu": 56401}
DEV_TYPES = {9: "Mid-360", 10: "HAP (industrial)", 15: "HAP", 35: "Mid-360S", 40: "Avia 2", 41: "Mid-360L"}
WORK_STATES = {1: "sampling", 2: "idle", 3: "sleep", 4: "error", 5: "self check", 6: "motor starting", 7: "motor stopping", 8: "upgrading"}
WORK_MODES = {"sampling": 1, "idle": 2, "sleep": 3}                 # what work_tgt_mode takes (SDK: normal, wake up, sleep)
PCL_TYPES = {1: "Cartesian, 1 mm (32-bit)", 2: "Cartesian, 10 mm (16-bit)", 3: "spherical"}
PATTERNS = {0: "non-repetitive", 1: "repetitive", 2: "repetitive, low frame rate"}
TIME_TYPES = {0: "no sync (time since power-on)", 1: "PTP (IEEE 1588)", 2: "GPS / PPS"}
DATA_IMU, DATA_XYZ32, DATA_XYZ16, DATA_SPHERICAL = 0, 1, 2, 3
HEADER = struct.Struct("<BHHHHBBB12sIQ")                             # version, length, time_interval (0.1 us), dot_num, udp_cnt, frame_cnt,
HEADER_LEN = HEADER.size                                             # data_type, time_type, reserved, crc32, timestamp (ns): 36 bytes
IMU_POINT = struct.Struct("<6f")
POINT_FMT = {DATA_XYZ32: struct.Struct("<iiiBB"), DATA_XYZ16: struct.Struct("<hhhBB"), DATA_SPHERICAL: struct.Struct("<IHHBB")}
POINTS_PER_PACKET = 96

# where the IMU chip sits in the point cloud frame, mm (the user manuals; the Mid-360's also is what FAST-LIO's mid360.yaml carries)
IMU_POSITION_MM = {"Mid-360": (11.0, 23.29, -44.12), "Mid-360L": (23.68, -22.05, -43.86)}
FOV_DEG = {"Mid-360": (-7.0, 52.0), "Mid-360L": (-10.0, 34.0)}       # vertical field of view, below / above the horizon

# ---------------------------------------------------------------------------------------------------------------- parameters (keys)
KEYS = {  # name: (key, kind)
    "pcl_data_type": (0x0000, "u8"), "pattern_mode": (0x0001, "u8"), "point_send_en": (0x0003, "u8"), "lidar_ipcfg": (0x0004, "ip3"),
    "state_info_host_ipcfg": (0x0005, "host"), "pointcloud_host_ipcfg": (0x0006, "host"), "imu_host_ipcfg": (0x0007, "host"),
    "install_attitude": (0x0012, "attitude"), "work_tgt_mode": (0x001A, "u8"), "imu_data_en": (0x001C, "u8"),
    "sn": (0x8000, "str"), "product_info": (0x8001, "str"), "version_app": (0x8002, "ver"), "version_loader": (0x8003, "ver"),
    "version_hardware": (0x8004, "ver"), "mac": (0x8005, "mac"), "cur_work_state": (0x8006, "u8"), "core_temp": (0x8007, "i32"),
    "powerup_cnt": (0x8008, "u32"), "local_time_now": (0x8009, "u64"), "last_sync_time": (0x800A, "u64"), "time_offset": (0x800B, "i64"),
    "time_sync_type": (0x800C, "u8"), "lidar_diag_status": (0x800E, "u16"), "fw_type": (0x8010, "u8"),
}
KEY_NAME = {k: (name, kind) for name, (k, kind) in KEYS.items()}
READ_KEYS = ["sn", "product_info", "version_app", "version_hardware", "mac", "cur_work_state", "core_temp", "powerup_cnt", "time_sync_type",
             "pcl_data_type", "pattern_mode", "lidar_ipcfg", "state_info_host_ipcfg", "pointcloud_host_ipcfg", "imu_host_ipcfg",
             "install_attitude", "work_tgt_mode", "imu_data_en"]
_INT = {"u8": "<B", "u16": "<H", "u32": "<I", "i32": "<i", "u64": "<Q", "i64": "<q"}


def _ip(b) -> str:
    return ".".join(str(v) for v in b[:4])


def _ipb(s: str) -> bytes:
    parts = [int(p) for p in str(s).strip().split(".")]
    if len(parts) != 4 or any(not 0 <= p <= 255 for p in parts):
        raise ValueError("not an IPv4 address: %r" % (s,))
    return bytes(parts)


def encode_value(name: str, value) -> bytes:
    """A parameter's value as the lidar takes it. host: (ip, host port, lidar port); ip3: (ip, mask, gateway); attitude:
    (roll, pitch, yaw in degrees, x, y, z in mm)."""
    kind = KEYS[name][1]
    if kind in _INT:
        return struct.pack(_INT[kind], int(value))
    if kind == "host":
        ip, hp, lp = value
        return _ipb(ip) + struct.pack("<HH", int(hp), int(lp))
    if kind == "ip3":
        ip, mask, gw = value
        return _ipb(ip) + _ipb(mask) + _ipb(gw)
    if kind == "attitude":
        r, p, y, x, yy, z = value
        return struct.pack("<fffiii", float(r), float(p), float(y), int(round(x)), int(round(yy)), int(round(z)))
    if kind == "str":
        return str(value).encode("ascii", "replace")
    raise ValueError("%s cannot be written" % name)


def decode_value(kind: str, raw: bytes):
    try:
        if kind in _INT:
            return struct.unpack_from(_INT[kind], raw)[0]
        if kind == "host":
            hp, lp = struct.unpack_from("<HH", raw, 4)
            return (_ip(raw), hp, lp)
        if kind == "ip3":
            return (_ip(raw[0:4]), _ip(raw[4:8]), _ip(raw[8:12]))
        if kind == "attitude":
            return tuple(struct.unpack_from("<fffiii", raw))
        if kind == "str":
            return raw.split(b"\0")[0].decode("ascii", "replace")
        if kind == "ver":
            return ".".join("%02d" % v for v in raw[:4])
        if kind == "mac":
            return ":".join("%02X" % v for v in raw[:6])
    except Exception:
        pass
    return raw.hex()


def kv_pack(pairs: Dict[str, object]) -> bytes:
    """The data of a set request: key count, reserved, then key / length / value for each."""
    out = struct.pack("<HH", len(pairs), 0)
    for name, value in pairs.items():
        raw = encode_value(name, value)
        out += struct.pack("<HH", KEYS[name][0], len(raw)) + raw
    return out


def kv_unpack(data: bytes, offset: int, count: int) -> Dict[str, object]:
    """The key / length / value list of an answer or a push, by name (an unknown key keeps its number, as hex)."""
    out = {}
    for _ in range(count):
        if offset + 4 > len(data):
            break
        key, n = struct.unpack_from("<HH", data, offset); offset += 4
        raw = data[offset:offset + n]; offset += n
        name, kind = KEY_NAME.get(key, ("0x%04X" % key, "raw"))
        out[name] = decode_value(kind, raw)
    return out


# ---------------------------------------------------------------------------------------------------------------- frames
def frame(cmd_id: int, data: bytes = b"", seq: int = 0, ack: bool = False, lidar: bool = False) -> bytes:
    head = struct.pack("<BBHIHBB6s", SOF, 0, 24 + len(data), seq & 0xFFFF, cmd_id, 1 if ack else 0, 1 if lidar else 0, b"")
    return head + struct.pack("<HI", binascii.crc_hqx(head, 0xFFFF), (zlib.crc32(data) & 0xFFFFFFFF) if data else 0) + data


def parse_frame(buf: bytes) -> Dict:
    """A command or push frame, checked (start byte, length, both checksums). Raises ValueError when it is not one."""
    if len(buf) < 24 or buf[0] != SOF:
        raise ValueError("not a Livox frame")
    _, ver, length, seq, cmd_id, cmd_type, sender, _ = struct.unpack_from("<BBHIHBB6s", buf)
    crc16, crc32 = struct.unpack_from("<HI", buf, 18)
    if length < 24 or length > len(buf):
        raise ValueError("frame length %d does not fit %d bytes" % (length, len(buf)))
    if binascii.crc_hqx(buf[:18], 0xFFFF) != crc16:
        raise ValueError("header checksum")
    data = bytes(buf[24:length])
    if ((zlib.crc32(data) & 0xFFFFFFFF) if data else 0) != crc32:
        raise ValueError("data checksum")
    return {"cmd": cmd_id, "ack": cmd_type == 1, "lidar": sender == 1, "seq": seq, "data": data}


def data_packet(data_type: int, payload: bytes, dot_num: int, udp_cnt: int, timestamp_ns: int, time_type: int = 0, frame_cnt: int = 0,
                time_interval: int = 0) -> bytes:
    """A point or IMU packet as the lidar sends it (the simulated lidar's side)."""
    return HEADER.pack(0, HEADER_LEN + len(payload), time_interval & 0xFFFF, dot_num, udp_cnt & 0xFFFF, frame_cnt & 0xFF, data_type, time_type, b"",
                       zlib.crc32(payload) & 0xFFFFFFFF, timestamp_ns) + payload


def parse_header(buf: bytes) -> Dict:
    if len(buf) < HEADER_LEN:
        raise ValueError("short data packet")
    ver, length, interval, dots, udp_cnt, frame_cnt, dtype, ttype, _, crc, ts = HEADER.unpack_from(buf)
    return {"length": length, "time_interval": interval, "dot_num": dots, "udp_cnt": udp_cnt, "frame_cnt": frame_cnt, "data_type": dtype,
            "time_type": ttype, "timestamp_ns": ts}


def parse_imu(buf: bytes) -> Tuple[int, Tuple[float, float, float], Tuple[float, float, float]]:
    """(timestamp ns, gyro rad/s, acceleration g) of an IMU packet, in the lidar's own axes."""
    h = parse_header(buf)
    if h["data_type"] != DATA_IMU or len(buf) < HEADER_LEN + IMU_POINT.size:
        raise ValueError("not an IMU packet")
    v = IMU_POINT.unpack_from(buf, HEADER_LEN)
    return h["timestamp_ns"], v[0:3], v[3:6]


def parse_points(buf: bytes, h: Optional[Dict] = None) -> List[Tuple[float, float, float, int]]:
    """The points of a packet as (x, y, z in metres, reflectivity), in the lidar's frame; points with no return (0, 0, 0) are left out."""
    h = h or parse_header(buf)
    st = POINT_FMT.get(h["data_type"])
    if st is None:
        raise ValueError("data type %d is not a point packet" % h["data_type"])
    end = HEADER_LEN + h["dot_num"] * st.size
    if end > len(buf):
        raise ValueError("point packet is short")
    out = []
    if h["data_type"] == DATA_SPHERICAL:
        for depth, theta, phi, refl, _tag in st.iter_unpack(buf[HEADER_LEN:end]):
            if depth:
                th, ph, d = math.radians(theta * 0.01), math.radians(phi * 0.01), depth * 0.001     # theta from +Z, phi about Z from +X
                out.append((d * math.sin(th) * math.cos(ph), d * math.sin(th) * math.sin(ph), d * math.cos(th), refl))
    else:
        k = 0.001 if h["data_type"] == DATA_XYZ32 else 0.01
        for x, y, z, refl, _tag in st.iter_unpack(buf[HEADER_LEN:end]):
            if x or y or z:
                out.append((x * k, y * k, z * k, refl))
    return out


# ---------------------------------------------------------------------------------------------------------------- the host's addresses
def local_ipv4() -> List[Tuple[str, str]]:
    """(interface, address) of this computer's IPv4 interfaces, loopback last. Linux; empty where it cannot be read."""
    out = []
    try:
        import fcntl
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            for name in sorted(os.listdir("/sys/class/net")):
                try:
                    a = fcntl.ioctl(s.fileno(), 0x8915, struct.pack("256s", name[:15].encode()))[20:24]     # SIOCGIFADDR
                    out.append((name, socket.inet_ntoa(a)))
                except OSError:
                    pass
        finally:
            s.close()
    except Exception:
        pass
    return sorted(out, key=lambda t: (t[0] == "lo", t[0]))


def host_for(lidar_ip: str, addrs: Optional[List[Tuple[str, str]]] = None) -> Optional[str]:
    """This computer's address on the lidar's /24 network, or None."""
    try:
        want = _ipb(lidar_ip)[:3]
    except Exception:
        return None
    for _name, ip in (addrs if addrs is not None else local_ipv4()):
        try:
            if _ipb(ip)[:3] == want and ip != lidar_ip:
                return ip
        except Exception:
            pass
    return None


def discover(host_ip: str = "", timeout: float = 1.5, port: int = DETECT_PORT, targets: Optional[List[str]] = None,
             push_port: Optional[int] = HOST_PORTS["push"]) -> List[Dict]:
    """Look for lidars: a search frame to the broadcast addresses (and any address named), and - since a lidar that has no host yet
    broadcasts its information once a second - a listen on the push port too. Returns one entry per lidar: serial, ip, type, how found."""
    found: Dict[str, Dict] = {}
    socks = []

    def _sock(addr, p):
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            s.bind((addr, p)); s.setblocking(False); socks.append(s)
            return s
        except OSError:
            return None
    tx = _sock(host_ip, port) or _sock(host_ip, 0)
    if host_ip:
        _sock("", port)                                              # a broadcast answer does not reach a socket bound to one address
    if push_port:
        _sock("", push_port)
    if targets is None:
        targets = ["255.255.255.255"]
        if host_ip and not host_ip.startswith("127."):
            targets.append(".".join(host_ip.split(".")[:3] + ["255"]))
    req = frame(CMD_SEARCH, b"", seq=1)
    t_end = time.monotonic() + timeout; t_send = 0.0
    try:
        while time.monotonic() < t_end:
            if tx is not None and time.monotonic() - t_send > 0.5:
                t_send = time.monotonic()
                for tgt in targets:
                    try:
                        tx.sendto(req, (tgt, port))
                    except OSError:
                        pass
            for s in socks:
                try:
                    buf, addr = s.recvfrom(2048)
                except OSError:
                    continue
                try:
                    f = parse_frame(buf)
                except ValueError:
                    continue
                if not f["lidar"]:
                    continue
                d = f["data"]
                if f["cmd"] == CMD_SEARCH and f["ack"] and len(d) >= 24:
                    sn = d[2:18].split(b"\0")[0].decode("ascii", "replace"); ip = _ip(d[18:22])
                    found[sn or ip] = {"serial": sn, "ip": ip, "type": DEV_TYPES.get(d[1], "type %d" % d[1]), "dev_type": d[1],
                                       "cmd_port": struct.unpack_from("<H", d, 22)[0], "how": "search", "from": addr[0]}
                elif f["cmd"] == CMD_PUSH and len(d) >= 4:
                    info = kv_unpack(d, 4, struct.unpack_from("<H", d)[0])
                    sn = str(info.get("sn", "")); key = sn or addr[0]
                    if key not in found:
                        found[key] = {"serial": sn, "ip": addr[0], "type": str(info.get("product_info", "")) or "Livox", "dev_type": None,
                                      "cmd_port": LIDAR_PORTS["cmd"], "how": "information push", "from": addr[0]}
            time.sleep(0.02)
    finally:
        for s in socks:
            s.close()
    return list(found.values())


# ---------------------------------------------------------------------------------------------------------------- the client
class LivoxError(RuntimeError):
    pass


class LivoxClient:
    """The host's side of one lidar. open() binds the sockets and starts the receive thread; request / get / set talk to the lidar on
    the command port; the push, the IMU and (while points_on) the point packets are counted and kept. Thread safe; no Tk."""

    def __init__(self, host_ip: str, lidar_ip: str, lidar_ports: Optional[Dict[str, int]] = None, host_ports: Optional[Dict[str, int]] = None, log=None):
        self.host_ip, self.lidar_ip = host_ip, lidar_ip
        self.lidar_ports = dict(LIDAR_PORTS, **(lidar_ports or {}))
        self.host_ports = dict(HOST_PORTS, **(host_ports or {}))
        self.log = log or (lambda m: None)
        self.info: Dict[str, object] = {}                            # the parameters as last read or pushed
        self.t_push = 0.0; self.t_imu = 0.0; self.t_point = 0.0      # monotonic time of the last packet of each kind
        self.n = {"push": 0, "imu": 0, "point": 0, "points": 0, "bad": 0, "lost": 0}
        self.time_type = None
        self.last_imu = None                                         # (timestamp ns, gyro, acceleration) in the lidar's axes
        self.imu_listeners = []                                      # fn(timestamp_ns, gyro, acc) on the receive thread
        self.points_on = False                                       # the point stream is read only while something shows it
        self.keep_every = 2                                          # of the point packets read, one in this many is decoded
        self.window_s = 3.5                                          # how long decoded points are kept
        self._chunks = deque()                                       # (monotonic time, [(x, y, z, reflectivity), ...])
        self._lock = threading.Lock()
        self._pending: Dict[int, list] = {}
        self._seq = random.randint(1, 30000)
        self._socks: Dict[str, socket.socket] = {}
        self._sel = None
        self._stop = threading.Event()
        self._thread = None
        self._udp_last = {}
        self._rate = {"t": time.monotonic(), "n": dict(self.n), "v": {"imu": 0.0, "point": 0.0, "points": 0.0, "push": 0.0}}
        self.opened = False

    # ---- sockets and the receive thread
    def open(self):
        if self.opened:
            return self
        try:
            for name in ("cmd", "push", "point", "imu"):
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                if name == "push":                                   # only the push port is shared; the others must be this program's alone, so that
                    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)     # a second program on the lidar (Livox Viewer) is an error here, not lost packets
                if name in ("point", "imu"):
                    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
                # the push goes to the broadcast address until the lidar has a host, and a socket bound to one address does not get it
                s.bind(("" if (name == "push" and not self.host_ip.startswith("127.")) else self.host_ip, self.host_ports[name]))
                s.setblocking(False)
                self.host_ports[name] = s.getsockname()[1]
                self._socks[name] = s
        except OSError as e:
            self.close()
            import errno
            if e.errno == errno.EADDRNOTAVAIL:
                raise LivoxError("this computer has no address %s: choose one of its own addresses on the lidar's network" % self.host_ip)
            if e.errno == errno.EADDRINUSE:
                raise LivoxError("the %s port %s on %s is in use: close Livox Viewer (or the other program using the lidar) and connect again"
                                 % (name, self.host_ports.get(name), self.host_ip or "this computer"))
            raise LivoxError("cannot open the %s port %s on %s: %s" % (name, self.host_ports.get(name), self.host_ip or "this computer", e))
        self._sel = selectors.DefaultSelector()
        for name in ("cmd", "push", "imu"):
            self._sel.register(self._socks[name], selectors.EVENT_READ, name)
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="livox-rx", daemon=True); self._thread.start()
        self.opened = True
        return self

    def close(self):
        self._stop.set()
        t = self._thread
        if t is not None and t is not threading.current_thread():
            t.join(1.0)
        self._thread = None
        try:
            if self._sel is not None:
                self._sel.close()
        except Exception:
            pass
        self._sel = None
        for s in self._socks.values():
            try:
                s.close()
            except Exception:
                pass
        self._socks = {}; self.opened = False; self.points_on = False

    def show_points(self, on: bool):
        """Start or stop reading the point stream. While it is off the packets are left to the socket's buffer and dropped by the
        kernel, which costs this program nothing."""
        on = bool(on)
        if on == self.points_on or self._sel is None:
            self.points_on = on and self._sel is not None
            return
        s = self._socks["point"]
        if on:
            try:
                while True:
                    s.recv(2048)                                     # what piled up while nobody was looking
            except OSError:
                pass
            with self._lock:
                self._chunks.clear()
            self._udp_last.pop("point", None)
            self._sel.register(s, selectors.EVENT_READ, "point")
        else:
            try:
                self._sel.unregister(s)
            except Exception:
                pass
        self.points_on = on

    def _loop(self):
        buf = bytearray(2048); view = memoryview(buf)
        skip = 0
        while not self._stop.is_set():
            try:
                events = self._sel.select(timeout=0.2)
            except Exception:
                break
            for key, _ in events:
                name = key.data
                for _burst in range(64):                             # take what is waiting on this socket, then let the others in
                    try:
                        n, addr = key.fileobj.recvfrom_into(buf)
                    except (BlockingIOError, InterruptedError):
                        break
                    except OSError:
                        break
                    if addr[0] != self.lidar_ip:
                        continue
                    now = time.monotonic()
                    try:
                        if name == "point":
                            self.n["point"] += 1; self.t_point = now
                            h = parse_header(view[:HEADER_LEN]); self._count_loss("point", h["udp_cnt"]); self.time_type = h["time_type"]
                            skip += 1
                            if skip >= self.keep_every:
                                skip = 0
                                pts = parse_points(view[:n], h)
                                self.n["points"] += len(pts)
                                with self._lock:
                                    self._chunks.append((now, pts))
                                    while self._chunks and now - self._chunks[0][0] > self.window_s:
                                        self._chunks.popleft()
                        elif name == "imu":
                            ts, gyro, acc = parse_imu(view[:n])
                            self.n["imu"] += 1; self.t_imu = now; self.last_imu = (ts, gyro, acc)
                            for fn in list(self.imu_listeners):
                                fn(ts, gyro, acc)
                        else:
                            self._on_frame(parse_frame(bytes(view[:n])), now)
                    except ValueError:
                        self.n["bad"] += 1
                    except Exception as e:
                        self.n["bad"] += 1; self.log("livox: %s packet: %s" % (name, e))

    def _count_loss(self, name, udp_cnt):
        last = self._udp_last.get(name)
        if last is not None:
            gap = (udp_cnt - last - 1) & 0xFFFF
            if 0 < gap < 0x8000:
                self.n["lost"] += gap
        self._udp_last[name] = udp_cnt

    def _on_frame(self, f, now):
        d = f["data"]
        if f["cmd"] == CMD_PUSH and len(d) >= 4:
            self.info.update(kv_unpack(d, 4, struct.unpack_from("<H", d)[0]))
            self.n["push"] += 1; self.t_push = now
        elif f["ack"]:
            slot = self._pending.get(f["seq"])
            if slot is not None:
                slot[1] = f; slot[0].set()

    # ---- commands
    def request(self, cmd_id: int, data: bytes = b"", timeout: float = 0.6, tries: int = 3) -> bytes:
        if not self.opened:
            raise LivoxError("not connected")
        with self._lock:
            self._seq = (self._seq + 1) & 0x7FFF or 1
            seq = self._seq
        slot = [threading.Event(), None]; self._pending[seq] = slot
        try:
            pkt = frame(cmd_id, data, seq=seq)
            for _ in range(max(1, tries)):
                try:
                    self._socks["cmd"].sendto(pkt, (self.lidar_ip, self.lidar_ports["cmd"]))
                except OSError as e:
                    raise LivoxError("send to %s: %s" % (self.lidar_ip, e))
                if slot[0].wait(timeout):
                    return slot[1]["data"]
            raise LivoxError("the lidar at %s did not answer command 0x%04X" % (self.lidar_ip, cmd_id))
        finally:
            self._pending.pop(seq, None)

    def get(self, names: Optional[List[str]] = None) -> Dict[str, object]:
        names = list(names or READ_KEYS)
        d = self.request(CMD_GET, struct.pack("<HH", len(names), 0) + b"".join(struct.pack("<H", KEYS[n][0]) for n in names))
        if len(d) < 3:
            raise LivoxError("short answer to a read")
        if d[0] != 0:
            raise LivoxError("the lidar refused the read (return code %d)" % d[0])
        out = kv_unpack(d, 3, struct.unpack_from("<H", d, 1)[0])
        self.info.update(out)
        return out

    def read_all(self) -> Dict[str, object]:
        """Every parameter A2 RCM Shaker shows. A lidar that refuses the list as a whole (a key its firmware does not have) is asked key by
        key, and what it refuses is left out."""
        try:
            return self.get()
        except LivoxError as e:
            if "did not answer" in str(e):
                raise
        out = {}
        for n in READ_KEYS:
            try:
                out.update(self.get([n]))
            except LivoxError as e:
                if "did not answer" in str(e):
                    raise
        if not out:
            raise LivoxError("the lidar at %s refused every read" % self.lidar_ip)
        return out

    def set(self, pairs: Dict[str, object]):
        """Write parameters. The lidar keeps them over a power cycle. Raises LivoxError naming the key it refused."""
        d = self.request(CMD_SET, kv_pack(pairs))
        if len(d) < 3:
            raise LivoxError("short answer to a write")
        if d[0] != 0:
            bad = struct.unpack_from("<H", d, 1)[0]
            raise LivoxError("the lidar refused %s (return code %d)" % (KEY_NAME.get(bad, ("key 0x%04X" % bad,))[0], d[0]))
        self.info.update(pairs)

    def point_host(self) -> Dict[str, Tuple[str, int, int]]:
        """Where the lidar is to send its three streams for this client to get them."""
        return {"state_info_host_ipcfg": (self.host_ip, self.host_ports["push"], self.lidar_ports["push"]),
                "pointcloud_host_ipcfg": (self.host_ip, self.host_ports["point"], self.lidar_ports["point"]),
                "imu_host_ipcfg": (self.host_ip, self.host_ports["imu"], self.lidar_ports["imu"])}

    def claim(self) -> List[str]:
        """Point the lidar's streams at this host if they go elsewhere. Returns what was changed, as text (empty: nothing)."""
        cur = self.get(["state_info_host_ipcfg", "pointcloud_host_ipcfg", "imu_host_ipcfg"])
        want = self.point_host()
        change = {k: v for k, v in want.items() if tuple(cur.get(k) or ()) != tuple(v)}
        if change:
            self.set(change)
        return ["%s %s:%s -> %s:%s" % (k.replace("_host_ipcfg", ""), (cur.get(k) or ("?", "?"))[0], (cur.get(k) or ("?", "?"))[1], v[0], v[1])
                for k, v in change.items()]

    # ---- what is arriving
    def rates(self) -> Dict[str, float]:
        """Packets per second of each stream (and decoded points per second), averaged since the last call at least 0.5 s ago."""
        now = time.monotonic(); r = self._rate; dt = now - r["t"]
        if dt >= 0.5:
            for k in r["v"]:
                r["v"][k] = (self.n[k] - r["n"].get(k, 0)) / dt
            r["t"] = now; r["n"] = dict(self.n)
        return dict(r["v"])

    def alive(self, within: float = 2.5) -> bool:
        now = time.monotonic()
        return self.opened and max(self.t_push, self.t_imu, self.t_point) > 0 and now - max(self.t_push, self.t_imu, self.t_point) < within

    def points(self, window_s: float = 0.1) -> List[List[Tuple[float, float, float, int]]]:
        """The decoded packets of the last window_s seconds (a list of lists; the lists are not copied - do not change them)."""
        now = time.monotonic()
        with self._lock:
            return [pts for t, pts in self._chunks if now - t <= window_s]

    def serial(self) -> str:
        return str(self.info.get("sn") or "")

    def firmware(self) -> str:
        return str(self.info.get("version_app") or "")

    def model(self) -> str:
        p = str(self.info.get("product_info") or "")
        return p.split()[0] if p else "Mid-360"


# ---------------------------------------------------------------------------------------------------------------- the IMU
def calibration_path() -> str:
    from . import motion as _motion
    return os.path.join(_motion.project_dir(), "axddata", "livox_imu_calibrations.json")


class CalStore:
    """What the Mid-360 cannot keep itself: the mount orientation (reference frame) and the gyro calibration of each lidar's IMU, by
    serial number, in one JSON file."""

    def __init__(self, path: Optional[str] = None):
        self.path = path or calibration_path()

    def load(self) -> Dict:
        try:
            with open(self.path) as fh:
                d = json.load(fh)
            return d if isinstance(d, dict) else {}
        except Exception:
            return {}

    def get(self, serial: str) -> Dict:
        return dict(self.load().get(str(serial), {}))

    def put(self, serial: str, entry: Dict):
        d = self.load(); d[str(serial)] = dict(d.get(str(serial), {}), **entry)
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        with open(self.path, "w") as fh:
            json.dump(d, fh, indent=1, sort_keys=True)


class MemStore(CalStore):
    """The same, kept in memory only: the simulated lidar's, so that every --sim session starts with a sensor that has nothing stored
    (as the simulated VN-100 does)."""

    def __init__(self):
        self.path = ""
        self._d: Dict[str, Dict] = {}

    def load(self) -> Dict:
        return {k: dict(v) for k, v in self._d.items()}

    def put(self, serial: str, entry: Dict):
        self._d[str(serial)] = dict(self._d.get(str(serial), {}), **entry)


_I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


class Attitude:
    """Roll, pitch and a relative yaw from rates and accelerations (a complementary filter on a quaternion): the gyro is integrated, and
    while the sensor is not turning (under `still` rad/s) and the acceleration is near 1 g the tilt is pulled toward the measured
    direction of gravity. While it turns the attitude is the gyro's alone, so the accelerations of a moving joint do not tilt it; a
    steady push in a straight line with no turn still would, as with any filter of this kind. Axes: x forward, y right, z down; the
    acceleration is the specific force (0, 0, -G at rest, level)."""

    def __init__(self, kp: float = 1.0, still: float = 0.08):
        self.kp = kp
        self.still = still
        self.q = None                                                # (w, x, y, z), world <- body

    def reset(self):
        self.q = None

    def update(self, gyro, acc, dt: float):
        n = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
        down = (-acc[0] / n, -acc[1] / n, -acc[2] / n) if n > 1e-6 else None      # where gravity pulls, in the body
        if self.q is None:
            if down is None:
                return
            roll = math.atan2(down[1], down[2]); pitch = math.atan2(-down[0], math.sqrt(down[1] ** 2 + down[2] ** 2))
            x, y, z, w = S.rpy_to_quat(math.degrees(roll), math.degrees(pitch), 0.0)
            self.q = (w, x, y, z)
            return
        w, x, y, z = self.q
        wx, wy, wz = gyro
        if down is not None and abs(n - G) < 0.15 * G and self.kp > 0 and (wx * wx + wy * wy + wz * wz) < self.still * self.still:
            v = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))      # the world's down axis seen from the body, as estimated
            wx += self.kp * (down[1] * v[2] - down[2] * v[1])
            wy += self.kp * (down[2] * v[0] - down[0] * v[2])
            wz += self.kp * (down[0] * v[1] - down[1] * v[0])
        h = 0.5 * dt
        w, x, y, z = (w - h * (x * wx + y * wy + z * wz), x + h * (w * wx + y * wz - z * wy),
                      y + h * (w * wy - x * wz + z * wx), z + h * (w * wz + x * wy - y * wx))
        m = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
        self.q = (w / m, x / m, y / m, z / m)

    def zero_yaw(self):
        """Keep the tilt, make the heading read 0."""
        if self.q is not None:
            w, x, y, z = self.q
            r, p, _ = S.quat_to_rpy(x, y, z, w)
            x, y, z, w = S.rpy_to_quat(r, p, 0.0)
            self.q = (w, x, y, z)

    def quat_xyzw(self):
        if self.q is None:
            return (0.0, 0.0, 0.0, 1.0)
        w, x, y, z = self.q
        return (x, y, z, w)


class LivoxImu:
    """The Mid-360's IMU as the Sensors page and the Monitor take an IMU: read() gives acceleration (m/s2), rate (rad/s), a quaternion
    and roll / pitch / yaw in the reported frame; the reference frame and the gyro calibration are applied here and kept by serial
    number (the lidar stores none). kind "livox_imu"; `sim` is the simulated lidar behind it, or None."""
    kind = "livox_imu"

    def __init__(self, client: LivoxClient, store: Optional[CalStore] = None, sim=None):                       # sim: a simulated lidar, unit tests only
        self.c = client
        self.store = store or CalStore()
        self.sim = sim
        self.imu = sim is not None                                   # as the simulator backend's flag (the page's placement buttons)
        self.host = "Mid-360 at %s" % client.lidar_ip
        self.serial_no = None; self.firmware_no = None
        self.ref_frame = [row[:] for row in _I3]
        self.gyro_gain = [row[:] for row in _I3]; self.gyro_bias = [0.0, 0.0, 0.0]
        self.att = Attitude()
        self.last: Dict = {}
        self.rate_hz = 0.0
        self._lock = threading.Lock()
        self._ts = None; self._out = None; self._t_out = 0.0
        self._rate_n = 0; self._rate_t = time.monotonic()
        self._loaded_for = None
        client.imu_listeners.append(self._on_sample)

    # the simulated body's pose and errors, as the page's simulator controls reach them on a SimImu
    @property
    def imu_pose(self):
        return self.sim.body.imu_pose if self.sim is not None else [0.0, 0.0, 0.0]

    @imu_pose.setter
    def imu_pose(self, pose):
        if self.sim is not None:
            self.sim.body.imu_pose = list(pose)

    @property
    def imu_true_mount(self):
        return self.sim.body.imu_true_mount if self.sim is not None else [row[:] for row in _I3]

    def close(self):
        try:
            self.c.imu_listeners.remove(self._on_sample)
        except ValueError:
            pass

    # ---- the receive thread: one sample in the lidar's axes -> the reported frame, the attitude
    def _on_sample(self, ts_ns, gyro, acc):
        raw_g = (gyro[0], -gyro[1], -gyro[2])                        # half a turn about X: y right, z down
        raw_a = (acc[0] * G, -acc[1] * G, -acc[2] * G)               # the specific force, m/s2
        with self._lock:
            cal = S.apply(self.gyro_gain, [raw_g[i] - self.gyro_bias[i] for i in range(3)])
            gy = S.apply(self.ref_frame, cal); ac = S.apply(self.ref_frame, raw_a)
            dt = (ts_ns - self._ts) * 1e-9 if self._ts is not None else 0.0
            self._ts = ts_ns
            if not 0.0 < dt < 0.1:                                   # the first sample, a gap, or the lidar's clock stepping (a PTP lock)
                if dt != 0.0:
                    self.att.reset()
                dt = 0.0
            self.att.update(gy, ac, dt)
            self._out = (ts_ns, gy, ac, self.att.quat_xyzw()); self._t_out = time.monotonic()
            self._rate_n += 1
            el = self._t_out - self._rate_t
            if el >= 1.0:
                self.rate_hz = self._rate_n / el; self._rate_n = 0; self._rate_t = self._t_out

    def read(self) -> Dict:
        with self._lock:
            o = self._out; fresh = o is not None and time.monotonic() - self._t_out < 0.5
        out = {"kind": self.kind, "host": self.host, "ok": bool(fresh), "faults": [], "config": "livox", "no_data": not fresh, "dropped": False,
               "rate_hz": self.rate_hz if fresh else 0.0, "packets": (self.c.n["imu"], self.c.n["bad"], 0)}
        if o is not None:
            ts, gy, ac, q = o
            out.update({"timestamp_ns": ts, "gyro": list(gy), "accel": list(ac), "quat": list(q), "rpy": S.quat_to_rpy(*q)})
        else:
            out.update({"gyro": [0.0, 0.0, 0.0], "accel": [0.0, 0.0, 0.0], "quat": [0.0, 0.0, 0.0, 1.0], "rpy": (0.0, 0.0, 0.0)})
        if self.sim is not None and getattr(self.sim.body, "state_fn", None) is not None and getattr(self.sim.body, "_ride", None) is not None:
            out["true_pos_mm"] = list(self.sim.body.ride_pos)
        self.last = out
        return out

    # ---- identity and what is kept for this lidar
    def identity(self) -> Dict:
        if not self.c.serial():
            self.c.get(["sn", "version_app", "product_info"])
        self.serial_no = self.c.serial() or None; self.firmware_no = self.c.firmware() or None
        if self.serial_no:
            self.host = "%s %s" % (self.c.model(), self.serial_no)
            self._load()
        return {"serial": self.serial_no, "firmware": self.firmware_no}

    def _load(self):
        if self.serial_no is None or self._loaded_for == self.serial_no:
            return
        self._loaded_for = self.serial_no
        e = self.store.get(self.serial_no)
        with self._lock:
            rf = e.get("ref_frame")
            if rf and S.is_rotation(rf):
                self.ref_frame = [[float(v) for v in row] for row in rf]
            gg, gb = e.get("gyro_gain"), e.get("gyro_bias")
            if gg and len(gg) == 3:
                self.gyro_gain = [[float(v) for v in row] for row in gg]
            if gb and len(gb) == 3:
                self.gyro_bias = [float(v) for v in gb]
            self.att.reset()

    def _save(self, entry):
        if self.serial_no is None:
            self.identity()
        if self.serial_no is None:
            raise LivoxError("the lidar's serial number is not known yet, so its calibration cannot be kept")
        self.store.put(self.serial_no, entry)

    def read_ref_frame(self):
        self._load()
        with self._lock:
            return [row[:] for row in self.ref_frame]

    def write_ref_frame(self, matrix) -> bool:
        if not S.is_rotation(matrix):
            raise ValueError("not a rotation matrix")
        m = [[float(v) for v in row] for row in matrix]
        self._save({"ref_frame": m, "when": time.strftime("%Y-%m-%d %H:%M")})
        with self._lock:
            self.ref_frame = m; self.att.reset()                     # the reported frame changed: the attitude starts over from gravity
        return True

    def verify_ref_frame(self) -> bool:
        if self.serial_no is None:
            return False
        kept = self.store.get(self.serial_no).get("ref_frame")
        with self._lock:
            cur = [row[:] for row in self.ref_frame]
        return kept is None and cur == _I3 or (kept is not None and all(abs(kept[i][j] - cur[i][j]) < 1e-9 for i in range(3) for j in range(3)))

    def read_gyro_cal(self):
        self._load()
        with self._lock:
            return [row[:] for row in self.gyro_gain], list(self.gyro_bias)

    def write_gyro_cal(self, gain, bias) -> bool:
        g = [[float(v) for v in row] for row in gain]; b = [float(v) for v in bias]
        self._save({"gyro_gain": g, "gyro_bias": b, "when": time.strftime("%Y-%m-%d %H:%M")})
        with self._lock:
            self.gyro_gain = g; self.gyro_bias = b
        return True

    def tare(self):
        """Zero attitude: the tilt read now is folded into the reference frame and the heading restarts at 0. (The heading itself is
        relative - gyro only - so it is not folded into the frame: the frame keeps the sensor's forward axis.)"""
        r = self.read()
        if not r.get("ok"):
            raise LivoxError("the IMU sends no data")
        roll, pitch, _yaw = r["rpy"]
        new = S.zero_attitude((roll, pitch, 0.0), self.read_ref_frame())
        if not S.is_rotation(new):
            new = S.nearest_rotation(new)
        self.write_ref_frame(new)
        return new


# ---------------------------------------------------------------------------------------------------------------- what the pages share
DEFAULTS = {"host_ip": "", "lidar_ip": "192.168.1.3", "claim": True, "keep_every": 2, "frame_ms": 200, "color": "distance", "max_points": 8000,
            "extrinsic": [135.0, 0.0, 180.0, 0.0, 1000.0, -100.0]}


class LivoxManager:
    """What the Lidars page and the Livox IMU page share: the settings (the system configuration's `lidars` entry when one is loaded,
    else A2 RCM Shaker's settings file) and the lidars that are open. There are two places, as the Sensors page has a simulated VN-100
    beside a real one: "sim", the simulated lidar on the loopback (opened by itself with --sim), and "real", the lidar on the network.
    Both can be open at once (0.8.102). `active` is the one the Lidars page shows; `client`, `imu` and `connected` are the active
    one's; imus() gives every open lidar's IMU, the simulated one first."""

    def __init__(self, app=None, simulate: bool = False, log=None):
        self.app = app
        self.simulate = bool(simulate)
        self.log = log or (getattr(app, "log", None)) or (lambda m: None)
        self.links: Dict[str, Dict] = {}                             # "sim" / "real" -> {"client", "imu", "label"}
        self.active: Optional[str] = None                            # the link the Lidars page shows
        self.sim = None                              # a simulated lidar: unit tests only (simulation/test_sim_lidar.py)
        self._sim_store = MemStore()                                 # the simulated lidar's calibration: kept for the session, never written to disk
        self.error = ""
        self.lock = threading.Lock()
        self.listeners = []                                          # fn() on connect / disconnect, called on the caller's thread

    # ---- settings
    def settings(self) -> Dict:
        out = dict(DEFAULTS)
        try:
            from . import motion as _motion
            out.update((_motion.load_settings().get("livox") or {}))
        except Exception:
            pass
        cfg = getattr(self.app, "syscfg", None)
        entry = (getattr(cfg, "lidars", None) or {}).get("livox") if cfg is not None else None
        if not isinstance(entry, dict):
            entry = self._shaker_entry()                 # 0.1.5: no configuration loaded yet - this build has only one, so read it
        if isinstance(entry, dict):
            out.update(entry)
        return out

    @staticmethod
    def _shaker_entry():
        """The lidar's entry in systems/a2_rcm_shaker_test_config.json, None when the file or the entry is not there. A test's
        lidar_connect step runs before its system step loads the configuration; without this it asked the built-in default address
        (192.168.1.3) and failed unless Connect had been pressed first."""
        try:
            import json
            from . import shaker as _SH
            from .syscfg import SYSCFG_DIR
            with open(os.path.join(SYSCFG_DIR, _SH.CONFIG_FILE)) as f:
                e = (json.load(f).get("lidars") or {}).get("livox")
            return dict(e) if isinstance(e, dict) else None
        except (OSError, ValueError, AttributeError):
            return None

    def save_settings(self, d: Dict) -> str:
        """Keep the settings: in A2 RCM Shaker's settings file always, and in the loaded system configuration (marked changed) when there
        is one. Returns where they went, as text."""
        cur = self.settings(); cur.update(d)
        keep = {k: cur[k] for k in DEFAULTS if k in cur}
        where = []
        try:
            from . import motion as _motion
            _motion.save_settings({"livox": keep}); where.append(os.path.basename(_motion.settings_path()))
        except Exception as e:
            self.log("livox: settings not saved: %s" % e)
        cfg = getattr(self.app, "syscfg", None)
        if cfg is not None and hasattr(cfg, "lidars") and getattr(cfg, "motors", None):
            if cfg.lidars.get("livox") != keep:
                cfg.lidars["livox"] = dict(keep)
                try:
                    self.app._set_cfg_dirty(True)
                except Exception:
                    pass
            where.append("the system configuration (Save System Config writes it)")
        return " and ".join(where)

    # ---- the connections
    ORDER = ("sim", "real")

    def _link(self, key=None) -> Optional[Dict]:
        return self.links.get(key if key is not None else self.active)

    @property
    def client(self) -> Optional[LivoxClient]:
        ln = self._link()
        return ln["client"] if ln else None

    @property
    def imu(self) -> Optional["LivoxImu"]:
        ln = self._link()
        return ln["imu"] if ln else None

    @property
    def connected(self) -> bool:
        return self.is_open()

    def is_open(self, key=None) -> bool:
        ln = self._link(key)
        return ln is not None and ln["client"].opened

    def labels(self) -> List[Tuple[str, str]]:
        """(key, name) of every open lidar, the simulated one first."""
        return [(k, self.links[k]["label"]) for k in self.ORDER if self.is_open(k)]

    def select(self, key: str) -> bool:
        """Make an open lidar the one the Lidars page shows."""
        if not self.is_open(key) or key == self.active:
            return False
        self.active = key
        self._notify()
        return True

    def connect(self, host_ip: str = "", lidar_ip: str = "", claim: bool = True, simulated: Optional[bool] = None, activate: bool = True,
                lidar_ports: Optional[Dict[str, int]] = None, host_ports: Optional[Dict[str, int]] = None) -> List[str]:
        """Open a lidar (blocking; call from a worker thread). simulated=True opens the simulated lidar on the loopback, simulated=False
        the lidar at lidar_ip; left out, it is the simulated one only with --sim and no address given. Opening one leaves the other
        open. It becomes the active one unless activate is False and another is already shown (the simulated lidar opening by itself
        does not take the page from a lidar on the network). Returns the lines of what happened, for the log. Raises LivoxError.
        (lidar_ports and host_ports are for the tests, which stand a second simulated lidar in the real one's place.)"""
        if simulated is None:
            simulated = self.simulate and not lidar_ip
        key = "sim" if simulated else "real"
        with self.lock:
            shown = self.active == key                               # reopening the lidar the page shows keeps the page on it
            self._drop(key)
            notes = []
            if simulated:
                if self.sim is None:
                    if "SimMid360" not in globals():
                        raise RuntimeError("this build has no simulated lidar (it is unit-test code, in simulation/)")
                    self.sim = globals()["SimMid360"]().start()      # the unit tests put the class here; the application has none
                self._ride()
                c = LivoxClient("127.0.0.1", "127.0.0.1", lidar_ports=self.sim.lidar_ports(), host_ports={k: 0 for k in HOST_PORTS}, log=self.log)
                notes.append("simulated Mid-360 on the loopback")
            else:
                if not lidar_ip:
                    raise LivoxError("no lidar address: press Find, or type the lidar's IP address")
                host_ip = host_ip or host_for(lidar_ip) or ""
                if not host_ip:
                    raise LivoxError("this computer has no address on %s.x: give the lidar's Ethernet interface one (for example %s.50)"
                                     % (".".join(lidar_ip.split(".")[:3]), ".".join(lidar_ip.split(".")[:3])))
                c = LivoxClient(host_ip, lidar_ip, lidar_ports=lidar_ports, host_ports=host_ports, log=self.log)
            c.open()
            try:
                info = c.read_all()
                notes.append("%s serial %s, firmware %s, %s" % (c.model(), c.serial() or "?", c.firmware() or "?",
                                                                WORK_STATES.get(info.get("cur_work_state"), "state %s" % info.get("cur_work_state"))))
                if claim or simulated:
                    changed = c.claim()
                    if changed:
                        notes.append("the lidar now sends to this host: " + "; ".join(changed))
                if not int(c.info.get("imu_data_en", 1) or 0):
                    notes.append("IMU data is switched off in the lidar (Configuration turns it on)")
            except Exception:
                c.close()
                raise
            imu = LivoxImu(c, store=self._sim_store if simulated else None, sim=self.sim if simulated else None)
            try:
                imu.identity()
            except Exception as e:
                notes.append("identity: %s" % e)
            label = "Simulated Mid-360" if simulated else "%s %s at %s" % (c.model(), c.serial() or "?", c.lidar_ip)
            self.links[key] = {"client": c, "imu": imu, "label": label}
            if activate or shown or not self.is_open(self.active):
                self.active = key
            self.error = ""
        self._notify()
        return notes

    def _ride(self):
        """The simulated lidar rides the robot (0.8.103): its body follows the kinematic chain at the Livox IMU's mount in the system
        configuration's robot model (robot_model.imus.livox), as the simulated VN-100 rides it at the robot's IMU mount - the hip
        turns it, the bow pitches it, and at home it reads the mount's own tilt. With no motors selected (no robot) it stays on the
        bench, level, so the Livox IMU page's calibrations have a plain sensor to work on."""
        if self.app is None or self.sim is None or getattr(self.sim.body, "state_fn", None) is not None:
            return
        try:
            from . import kinematics as K
            app = self.app
            def state():
                if not getattr(app, "motors", None):
                    raise LookupError("no robot selected")                    # SimImu then reads as on the bench
                return K.model_for(app, "livox"), K.positions_from_app(app)
            self.sim.body.ride_window_s = 0.05
            self.sim.body.state_fn = state
        except Exception as e:
            self.log("livox: the simulated lidar stays on the bench: %s" % e)

    def _drop(self, key):
        ln = self.links.pop(key, None)
        if ln is not None:
            ln["imu"].close(); ln["client"].close()
        if self.active == key:
            self.active = next((k for k in self.ORDER if self.is_open(k)), None)

    def disconnect(self, key: Optional[str] = None):
        """Close a lidar: the one named, else the active one. Another that is open becomes the active one."""
        with self.lock:
            self._drop(key if key is not None else self.active)
        self._notify()

    def shutdown(self):
        with self.lock:
            for k in list(self.links):
                self._drop(k)
        if self.sim is not None:
            self.sim.stop(); self.sim = None
        self._notify()

    def _notify(self):
        for fn in list(self.listeners):
            try:
                fn()
            except Exception:
                pass

    def imus(self) -> List[LivoxImu]:
        return [self.links[k]["imu"] for k in self.ORDER if self.is_open(k)]


def manager(app) -> LivoxManager:
    """The application's LivoxManager, made on first use."""
    m = getattr(app, "livox", None)
    if m is None:
        m = LivoxManager(app, simulate=bool(getattr(app, "simulate", False)))
        app.livox = m
    return m
