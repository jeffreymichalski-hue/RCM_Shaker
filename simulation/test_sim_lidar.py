"""The simulated Livox Mid-360 the unit tests use: a lidar on the loopback that answers the Livox protocol and streams points and IMU data. Test-only code: the A2_RCM_Shaker application has no simulation mode and does not import this file.
simulation/conftest.py puts the class back into src.livox for the unit tests.
"""
import math
import os
import random
import socket
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import src.livox as _src

globals().update({k: v for k, v in vars(_src).items() if not k.startswith("__")})   # the module's own names, private ones included


class SimMid360:
    """A Mid-360 on the loopback: it answers search, read and write frames, pushes its information once a second, and streams an IMU
    (200 Hz) and the points of a room it stands in. Its body is a sensors.SimImu, so the pages' tilt sliders, the six-side placement
    and the robot's kinematic chain move it as they move the simulated VN-100; the room turns in the point cloud as the body does."""

    ROOM = (3.5, -2.5, 2.0, -3.0, 1.6, -1.0)                         # walls ahead / behind (x), right / left (y), floor below / ceiling above (z down), m

    def __init__(self, serial: str = "47MCPSIM000001", ip: str = "127.0.0.1", point_rate: int = 19200, imu_hz: int = 200, body=None, fixed_ports: bool = False):
        self.ip = ip
        self.fixed_ports = bool(fixed_ports)                         # the lidar's real port numbers (56000, 56100, ...) instead of ones the system picks
        self.body = body or S.SimImu()
        self.point_rate = int(point_rate); self.imu_hz = int(imu_hz)
        self.kv: Dict[str, object] = {
            "sn": serial, "product_info": "Mid-360 simulated", "version_app": bytes((13, 18, 2, 44)), "version_loader": bytes((1, 0, 0, 0)),
            "version_hardware": bytes((0, 0, 0, 0)), "mac": bytes((0x02, 0, 0, 0x36, 0, 0x01)), "cur_work_state": 1, "core_temp": 4150, "powerup_cnt": 1,
            "time_sync_type": 0, "pcl_data_type": 1, "pattern_mode": 0, "point_send_en": 0, "lidar_ipcfg": (ip, "255.255.255.0", "127.0.0.1"),
            "state_info_host_ipcfg": ("0.0.0.0", 0, 0), "pointcloud_host_ipcfg": ("0.0.0.0", 0, 0), "imu_host_ipcfg": ("0.0.0.0", 0, 0),
            "install_attitude": (0.0, 0.0, 0.0, 0, 0, 0), "work_tgt_mode": 1, "imu_data_en": 1, "lidar_diag_status": 0, "fw_type": 1}
        self.ports: Dict[str, int] = {}
        self._socks: Dict[str, socket.socket] = {}
        self._stop = threading.Event(); self._thread = None
        self.writes = 0
        self.drop_points = 0                                         # tests: leave out this many point packets (the client must count them lost)
        self._rnd = random.Random(360)
        self._pc_key = None; self._pc = []

    def start(self):
        if self._thread is not None:
            return self
        for name in ("detect", "cmd", "push", "point", "imu"):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind((self.ip, (DETECT_PORT if name == "detect" else LIDAR_PORTS[name]) if self.fixed_ports else 0)); s.setblocking(False)
            self._socks[name] = s; self.ports[name] = s.getsockname()[1]
        self.kv["state_info_host_ipcfg"] = ("0.0.0.0", 0, self.ports["push"])
        self.kv["pointcloud_host_ipcfg"] = ("0.0.0.0", 0, self.ports["point"]); self.kv["imu_host_ipcfg"] = ("0.0.0.0", 0, self.ports["imu"])
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="livox-sim", daemon=True); self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)
        self._thread = None
        for s in self._socks.values():
            try:
                s.close()
            except Exception:
                pass
        self._socks = {}

    def lidar_ports(self) -> Dict[str, int]:
        return {k: self.ports[k] for k in ("cmd", "push", "point", "imu")}

    # ---- the frames it answers
    def _raw(self, name) -> bytes:
        v = self.kv[name]
        return bytes(v) if isinstance(v, (bytes, bytearray)) else encode_value(name, v)

    def _state(self, names) -> bytes:
        out = b""
        for n in names:
            raw = self._raw(n); out += struct.pack("<HH", KEYS[n][0], len(raw)) + raw
        return out

    def _answer(self, buf, addr, sock):
        try:
            f = parse_frame(buf)
        except ValueError:
            return
        if f["ack"] or f["lidar"]:
            return
        d = f["data"]
        if f["cmd"] == CMD_SEARCH:
            sn = str(self.kv["sn"]).encode()[:16].ljust(16, b"\0")
            out = bytes((0, 9)) + sn + _ipb(self.ip) + struct.pack("<H", self.ports["cmd"])
        elif f["cmd"] == CMD_GET and len(d) >= 4:
            n = struct.unpack_from("<H", d)[0]
            keys = [KEY_NAME[k][0] for k in struct.unpack_from("<%dH" % n, d, 4) if k in KEY_NAME and KEY_NAME[k][0] in self.kv]
            out = struct.pack("<BH", 0, len(keys)) + self._state(keys)
        elif f["cmd"] == CMD_SET and len(d) >= 4:
            n = struct.unpack_from("<H", d)[0]; off = 4; ret, bad = 0, 0
            for _ in range(n):
                key, ln = struct.unpack_from("<HH", d, off); raw = d[off + 4:off + 4 + ln]; off += 4 + ln
                name, kind = KEY_NAME.get(key, (None, None))
                if name is None or key >= 0x8000 or name not in self.kv:
                    ret, bad = 0x21, key; break                      # as the lidar: an invalid or read-only key
                self.kv[name] = decode_value(kind, raw); self.writes += 1
                if name == "work_tgt_mode":
                    self.kv["cur_work_state"] = int(self.kv[name])
            out = struct.pack("<BH", ret, bad)
        else:
            return
        try:
            sock.sendto(frame(f["cmd"], out, seq=f["seq"], ack=True, lidar=True), addr)
        except OSError:
            pass

    # ---- what it streams
    def _host(self, key):
        ip, hp, _lp = self.kv[key]
        return (ip, hp) if hp and ip != "0.0.0.0" else None

    def _imu_packet(self, cnt, ts):
        r = self.body.read()
        gx, gy, gz = r["accel"]; wx, wy, wz = r["gyro"]              # the body's: x forward, y right, z down; gravity (+G on z at rest), rad/s
        # the lidar's: x forward, y left, z up; the specific force in g (+1 on z at rest)
        return data_packet(DATA_IMU, IMU_POINT.pack(wx, -wy, -wz, -gx / G, gy / G, gz / G), 1, cnt, ts)

    def _ray(self, R):
        """One return: a direction inside the field of view, turned into the room by the body, met with the nearest wall; the point in
        the lidar's own frame (mm) and a reflectivity by surface."""
        az = self._rnd.uniform(-math.pi, math.pi); el = math.radians(self._rnd.uniform(*FOV_DEG["Mid-360"]))
        b = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))                  # lidar frame (z up)
        frd = (b[0], -b[1], -b[2])
        w = [R[i][0] * frd[0] + R[i][1] * frd[1] + R[i][2] * frd[2] for i in range(3)]               # room (z down), lidar at the origin
        best, refl = 1e9, 0
        for axis, (hi, lo), rf in ((0, self.ROOM[0:2], 120), (1, self.ROOM[2:4], 110), (2, self.ROOM[4:6], 0)):
            for lim in (hi, lo):
                if abs(w[axis]) > 1e-9:
                    t = lim / w[axis]
                    if 0.1 < t < best:
                        best = t; refl = rf if axis < 2 else (35 if lim > 0 else 85)
        if best > 100.0:
            return (0, 0, 0, 0, 0)
        d = best * (1.0 + self._rnd.gauss(0.0, 0.002))
        return (int(b[0] * d * 1000), int(b[1] * d * 1000), int(b[2] * d * 1000), max(0, min(255, int(refl + self._rnd.gauss(0, 4)))), 0)

    CACHE = 60                                                       # point packets kept per pose (the room does not change; the rays are costly)

    def _point_packet(self, cnt, ts, R, key=None):
        """A packet of 96 returns. The payloads are made once per pose (to 2 degrees) and sent round again: a new pose fills its cache
        one packet a turn, so the IMU stream keeps its pace while the body is being turned."""
        if key != self._pc_key:
            self._pc_key = key; self._pc = []
        if len(self._pc) < self.CACHE:
            st = POINT_FMT[DATA_XYZ32]
            payload = b"".join(st.pack(*self._ray(R)) for _ in range(POINTS_PER_PACKET))
            self._pc.append((payload, zlib.crc32(payload) & 0xFFFFFFFF))
        else:
            payload, _crc = self._pc[cnt % self.CACHE]
        return data_packet(DATA_XYZ32, payload, POINTS_PER_PACKET, cnt, ts, time_interval=int(1e7 / max(1, self.point_rate) * POINTS_PER_PACKET))

    def _loop(self):
        t0 = time.monotonic(); period = 1.0 / self.imu_hz
        n_imu = n_pt = 0; next_push = 0.0; due_pts = 0.0; tick = 0
        while not self._stop.is_set():
            t = time.monotonic(); ts = int((t - t0) * 1e9)
            for name in ("detect", "cmd"):
                for _ in range(8):
                    try:
                        buf, addr = self._socks[name].recvfrom(2048)
                    except OSError:
                        break
                    self._answer(buf, addr, self._socks[name])
            sampling = int(self.kv["work_tgt_mode"]) == 1
            try:
                if t >= next_push:
                    next_push = t + 1.0
                    dst = self._host("state_info_host_ipcfg")
                    if dst is not None:
                        self._socks["push"].sendto(frame(CMD_PUSH, struct.pack("<HH", len(READ_KEYS), 0) + self._state(READ_KEYS), seq=tick, lidar=True), dst)
                dst = self._host("imu_host_ipcfg")
                if dst is not None and int(self.kv["imu_data_en"]):
                    self._socks["imu"].sendto(self._imu_packet(n_imu, ts), dst); n_imu += 1
                dst = self._host("pointcloud_host_ipcfg")
                if dst is not None and sampling:
                    due_pts += self.point_rate * period / POINTS_PER_PACKET
                    if due_pts >= 1.0:
                        rpy = (getattr(self.body, "last", {}) or {}).get("rpy", (0.0, 0.0, 0.0))
                        R = S.rpy_to_matrix(*rpy); key = tuple(int(round(v / 2.0)) for v in rpy)
                        while due_pts >= 1.0:
                            due_pts -= 1.0
                            if self.drop_points > 0:
                                self.drop_points -= 1
                            else:
                                self._socks["point"].sendto(self._point_packet(n_pt, ts, R, key), dst)
                            n_pt += 1
            except OSError:
                pass
            tick += 1
            dt = t0 + tick * period - time.monotonic()
            if dt > 0:
                time.sleep(dt)
            elif dt < -0.5:
                t0 = time.monotonic() - tick * period                # fell behind (a busy machine): do not try to catch up
