"""A ULog (.ulg) writer - the PX4 flight-log format that QGroundControl downloads and Flight Review (logs.px4.io), PlotJuggler
and pyulog read - and the IMU log of a test run written in it. Standard library only.

The file: a 16-byte header (magic, version 1, the start time in microseconds), then messages, each a uint16 size, a uint8 type and the
payload. The definitions section: 'B' flag bits, 'F' format definitions ("name:type field;type field;"), 'I' information. The data
section: 'A' subscriptions (multi id, msg id, topic name), 'D' data (msg id, the fields packed with no padding), 'L' logged text lines
(level, time, text), 'S' sync markers. Every topic's first field is `uint64_t timestamp` (microseconds).

The IMU log of a test (write_imu_log) carries the PX4 topics Flight Review draws - vehicle_attitude (the quaternion), vehicle_angular
_velocity, sensor_combined (gyro rad/s, accelerometer m/s2), vehicle_local_position (the position and velocity estimates, x north
y east z down) - and A2 RCM Shaker's own topic axondrive_imu with every channel of imu_track as recorded (the three attitudes, the g
forces, the linear acceleration, the velocity and position estimates), plus the test's steps as logged lines on the timeline.
"""
import math
import os
import struct
import time
from typing import Dict, List, Optional, Sequence

MAGIC = b"ULog\x01\x12\x35"
TYPES = {"int8_t": "b", "uint8_t": "B", "int16_t": "h", "uint16_t": "H", "int32_t": "i", "uint32_t": "I", "int64_t": "q", "uint64_t": "Q",
         "float": "f", "double": "d", "bool": "?", "char": "c"}


def _struct_fmt(fields: Sequence[str]) -> str:
    """The struct format of a message's fields, each "type name" or "type[n] name", packed little-endian with no padding."""
    out = "<"
    for f in fields:
        typ = f.split(" ", 1)[0]
        n = 1
        if "[" in typ:
            typ, n = typ[:typ.index("[")], int(typ[typ.index("[") + 1:typ.index("]")])
        out += TYPES[typ] * n
    return out


class UlogWriter:
    """Open with the start time (microseconds since the epoch), add the formats and the info, subscribe the topics, write data and
    logged lines, close. Messages are written in the order the format requires (definitions first)."""

    def __init__(self, path: str, start_us: int):
        self.path = path; self.fh = open(path, "wb")
        self.fh.write(MAGIC + bytes([1]) + struct.pack("<Q", int(start_us)))
        self._msg(ord("B"), bytes(40))                                        # flag bits: nothing special
        self.formats: Dict[str, List[str]] = {}; self.packers: Dict[str, str] = {}
        self.subs: Dict[str, int] = {}; self._in_data = False; self.count = 0

    def _msg(self, mtype: int, payload: bytes):
        self.fh.write(struct.pack("<HB", len(payload), mtype) + payload)

    def add_format(self, name: str, fields: Sequence[str]):
        """fields: ["uint64_t timestamp", "float[4] q", ...]; the first must be the uint64_t timestamp."""
        assert not self._in_data, "formats go before the data"
        self.formats[name] = list(fields); self.packers[name] = _struct_fmt(fields)
        self._msg(ord("F"), ("%s:%s;" % (name, ";".join(fields))).encode())

    def add_info(self, key: str, value):
        """key: "char[9] sys_name" style (the type is part of the key, as ULog has it); a str value fits a char[n] key, an int a
        uint32_t / int32_t key, a float a float key."""
        assert not self._in_data
        typ = key.split(" ", 1)[0]
        if typ.startswith("char"):
            val = str(value).encode(); key = "char[%d] %s" % (len(val), key.split(" ", 1)[1])
        else:
            val = struct.pack("<" + TYPES[typ], value)
        kb = key.encode()
        self._msg(ord("I"), bytes([len(kb)]) + kb + val)

    def subscribe(self, name: str, multi_id: int = 0) -> int:
        """The topic's msg id for write(); this starts the data section."""
        self._in_data = True
        mid = len(self.subs); self.subs[name] = mid
        self._msg(ord("A"), struct.pack("<BH", multi_id, mid) + name.encode())
        return mid

    def write(self, name: str, *values):
        """One sample of a subscribed topic: the values flat, in the format's order, arrays spread."""
        self._in_data = True
        self._msg(ord("D"), struct.pack("<H", self.subs[name]) + struct.pack(self.packers[name], *values))
        self.count += 1

    def log_line(self, level: str, timestamp_us: int, text: str):
        """A logged text line on the timeline; level one of "EMERG ALERT CRIT ERR WARNING NOTICE INFO DEBUG" (ULog's '0'..'7')."""
        lv = "EMERG ALERT CRIT ERR WARNING NOTICE INFO DEBUG".split().index(level) if isinstance(level, str) else int(level)
        self._in_data = True
        self._msg(ord("L"), bytes([ord("0") + lv]) + struct.pack("<Q", int(timestamp_us)) + text.encode())

    def sync(self):
        self._msg(ord("S"), bytes([0x2F, 0x73, 0x13, 0x20, 0x25, 0x0C, 0xBB, 0x12]))

    def close(self):
        if self.fh:
            self.fh.close(); self.fh = None


def read_ulog(path: str) -> Dict:
    """A small reader for the files this module writes (and any ULog with these message kinds): {"start_us", "info": {key: value},
    "formats": {name: fields}, "topics": {name: [sample dicts]}, "lines": [(level, t_us, text)]}. pyulog does more; this one keeps
    the tests honest without it."""
    with open(path, "rb") as fh:
        data = fh.read()
    assert data[:7] == MAGIC, "not a ULog file"
    start_us = struct.unpack("<Q", data[8:16])[0]
    out = {"start_us": start_us, "info": {}, "formats": {}, "topics": {}, "lines": []}
    subs = {}; pos = 16
    while pos + 3 <= len(data):
        size, mtype = struct.unpack("<HB", data[pos:pos + 3]); payload = data[pos + 3:pos + 3 + size]; pos += 3 + size
        if mtype == ord("F"):
            name, rest = payload.decode().split(":", 1)
            out["formats"][name] = [f for f in rest.split(";") if f]
        elif mtype == ord("I"):
            kl = payload[0]; key = payload[1:1 + kl].decode(); val = payload[1 + kl:]
            typ = key.split(" ", 1)[0]
            out["info"][key.split(" ", 1)[1]] = val.decode() if typ.startswith("char") else struct.unpack("<" + TYPES[typ], val)[0]
        elif mtype == ord("A"):
            multi, mid = struct.unpack("<BH", payload[:3]); subs[mid] = payload[3:].decode(); out["topics"].setdefault(subs[mid], [])
        elif mtype == ord("D"):
            mid = struct.unpack("<H", payload[:2])[0]; name = subs[mid]; fields = out["formats"][name]
            vals = struct.unpack(_struct_fmt(fields), payload[2:])
            row = {}; k = 0
            for f in fields:
                typ, fname = f.split(" ", 1); n = 1
                if "[" in typ:
                    n = int(typ[typ.index("[") + 1:typ.index("]")])
                row[fname] = vals[k] if n == 1 else list(vals[k:k + n]); k += n
            out["topics"][name].append(row)
        elif mtype == ord("L"):
            out["lines"].append((payload[0] - ord("0"), struct.unpack("<Q", payload[1:9])[0], payload[9:].decode()))
    return out


# ------------------------------------------------------------------------------------------------------------ the IMU log of a test
IMU_FIELDS = ["uint64_t timestamp", "float att_pitch", "float att_roll", "float att_yaw", "float cal_pitch", "float cal_roll", "float cal_yaw",
              "float raw_pitch", "float raw_roll", "float raw_yaw", "float rate_x", "float rate_y", "float rate_z", "float aacc_x", "float aacc_y", "float aacc_z",
              "float drate_pitch", "float drate_roll", "float drate_yaw", "float dacc_pitch", "float dacc_roll", "float dacc_yaw",
              "float acc_x", "float acc_y", "float acc_z", "float g_x", "float g_y", "float g_z", "float g_vec", "float gl_x", "float gl_y", "float gl_z", "float gl_vec",
              "float lin_x", "float lin_y", "float lin_z", "float vel_x", "float vel_y", "float vel_z", "float pos_x", "float pos_y", "float pos_z",
              "float link_pitch", "float link_roll", "float link_yaw", "uint8_t still"]          # link_*: 0.8.104
IMU_NAMES = [f.split(" ", 1)[1] for f in IMU_FIELDS[1:-1]]


def _f(v):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return float("nan")
    return v if math.isfinite(v) else float("nan")


def write_imu_log(path: str, samples: Sequence[Dict], t0: float, wall_start: float, info: Optional[Dict] = None, steps: Optional[Sequence] = None,
                  still_flags: Optional[Sequence[int]] = None) -> int:
    """samples: [{"t": monotonic seconds, <channel>: value, ...}] as imu_track feeds them; t0: the test's monotonic start (log time 0);
    wall_start: time.time() at that start (the file's start time). info: {"test_id", "test_name", "imu", "mode", "serial", ...}; steps:
    [(label, status, t_start, t_end)] in monotonic seconds, written as logged lines. Returns the number of samples written."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    w = UlogWriter(path, int(wall_start * 1e6))
    w.add_format("vehicle_attitude", ["uint64_t timestamp", "uint64_t timestamp_sample", "float[4] q", "float[4] delta_q_reset", "uint8_t quat_reset_counter"])
    w.add_format("vehicle_angular_velocity", ["uint64_t timestamp", "uint64_t timestamp_sample", "float[3] xyz", "float[3] xyz_derivative"])
    w.add_format("sensor_combined", ["uint64_t timestamp", "float[3] gyro_rad", "uint32_t gyro_integral_dt", "int32_t accelerometer_timestamp_relative",
                                     "float[3] accelerometer_m_s2", "uint32_t accelerometer_integral_dt", "uint8_t accelerometer_clipping", "uint8_t gyro_clipping",
                                     "uint8_t accel_calibration_count", "uint8_t gyro_calibration_count"])
    w.add_format("vehicle_local_position", ["uint64_t timestamp", "uint64_t timestamp_sample", "float x", "float y", "float z", "float vx", "float vy", "float vz",
                                            "float ax", "float ay", "float az", "bool xy_valid", "bool z_valid", "bool v_xy_valid", "bool v_z_valid"])
    w.add_format("axondrive_imu", IMU_FIELDS)
    w.add_info("char[9] sys_name", "A2 RCM Shaker")
    for k, v in (info or {}).items():
        if isinstance(v, (int,)) and not isinstance(v, bool):
            w.add_info("int32_t %s" % k, int(v))
        elif isinstance(v, float):
            w.add_info("float %s" % k, v)
        else:
            w.add_info("char[1] %s" % k, str(v))
    for name in ("vehicle_attitude", "vehicle_angular_velocity", "sensor_combined", "vehicle_local_position", "axondrive_imu"):
        w.subscribe(name)
    n = 0
    from . import sensors as S
    for i, s in enumerate(samples):
        ts = int(round(max(0.0, s["t"] - t0) * 1e6))
        rpy = (_f(s.get("att_roll")), _f(s.get("att_pitch")), _f(s.get("att_yaw")))
        try:
            qx, qy, qz, qw = S.matrix_to_quat(S.rpy_to_matrix(*[0.0 if v != v else v for v in rpy]))
        except Exception:
            qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
        w.write("vehicle_attitude", ts, ts, qw, qx, qy, qz, 0.0, 0.0, 0.0, 0.0, 0)                                # PX4: q = (w, x, y, z)
        gx, gy, gz = (math.radians(_f(s.get("rate_" + a))) for a in "xyz")
        w.write("vehicle_angular_velocity", ts, ts, gx, gy, gz, 0.0, 0.0, 0.0)
        w.write("sensor_combined", ts, gx, gy, gz, 10000, 0, _f(s.get("acc_x")), _f(s.get("acc_y")), _f(s.get("acc_z")), 10000, 0, 0, 0, 0)
        w.write("vehicle_local_position", ts, ts, _f(s.get("pos_x")), _f(s.get("pos_y")), _f(s.get("pos_z")), _f(s.get("vel_x")), _f(s.get("vel_y")), _f(s.get("vel_z")),
                _f(s.get("lin_x")), _f(s.get("lin_y")), _f(s.get("lin_z")), True, True, True, True)
        still = int(still_flags[i]) if still_flags is not None and i < len(still_flags) else int(bool(s.get("still", 0)))
        w.write("axondrive_imu", ts, *([_f(s.get(k)) for k in IMU_NAMES] + [still]))
        n += 1
        if n % 1000 == 0:
            w.sync()
    for label, status, ta, tb in (steps or []):
        if ta:
            w.log_line("INFO", int(round(max(0.0, ta - t0) * 1e6)), "step start: %s" % label)
        if tb:
            w.log_line("INFO" if status == "pass" else "WARNING", int(round(max(0.0, tb - t0) * 1e6)), "step %s: %s" % (status, label))
    w.close()
    return n


def write_imu_csv(path: str, samples: Sequence[Dict], t0: float) -> int:
    """The same samples as a CSV (t_s then every channel), for a spreadsheet or a quick look."""
    import csv
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    from .analysis import epoch_of, CLOCK_COLS
    off = epoch_of(0.0)
    with open(path, "w", newline="") as fh:
        wr = csv.writer(fh); wr.writerow(["t_s"] + IMU_NAMES + ["still"] + list(CLOCK_COLS))      # 0.8.86: the clocks, as every recording
        for s in samples:
            wr.writerow(["%.4f" % (s["t"] - t0)] + [("%.6g" % _f(s.get(k))) if _f(s.get(k)) == _f(s.get(k)) else "" for k in IMU_NAMES] + [int(bool(s.get("still", 0)))]
                        + ["%.4f" % s["t"], "%.4f" % (s["t"] + off)])
    return len(samples)
