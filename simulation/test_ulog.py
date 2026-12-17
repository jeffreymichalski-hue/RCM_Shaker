"""ulog: the ULog writer and the IMU log of a test run - written, read back, the PX4 topics Flight Review draws present."""
import math
import os
import struct
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src import ulog as UL, sensors as S    # noqa: E402


def test_the_writer_round_trips_through_the_reader():
    tmp = tempfile.mkdtemp(); path = os.path.join(tmp, "a.ulg")
    w = UL.UlogWriter(path, 1700000000000000)
    w.add_format("thing", ["uint64_t timestamp", "float x", "float[3] v", "uint8_t flag", "int32_t n"])
    w.add_info("char[9] sys_name", "A2 RCM Shaker"); w.add_info("int32_t runs", 7); w.add_info("float gain", 1.5)
    w.subscribe("thing")
    w.write("thing", 1000, 1.25, 1.0, 2.0, 3.0, 1, -4); w.write("thing", 2000, 2.5, 0.0, 0.0, 0.0, 0, 5)
    w.log_line("INFO", 1500, "half way"); w.log_line("WARNING", 2500, "done"); w.sync(); w.close()
    with open(path, "rb") as fh:
        head = fh.read(16)
    assert head[:7] == UL.MAGIC and head[7] == 1 and struct.unpack("<Q", head[8:])[0] == 1700000000000000
    d = UL.read_ulog(path)
    assert d["start_us"] == 1700000000000000 and d["info"] == {"sys_name": "A2 RCM Shaker", "runs": 7, "gain": 1.5}
    assert d["formats"]["thing"] == ["uint64_t timestamp", "float x", "float[3] v", "uint8_t flag", "int32_t n"]
    rows = d["topics"]["thing"]; assert len(rows) == 2 and rows[0] == {"timestamp": 1000, "x": 1.25, "v": [1.0, 2.0, 3.0], "flag": 1, "n": -4} and rows[1]["n"] == 5
    assert d["lines"] == [(6, 1500, "half way"), (4, 2500, "done")]
    # the struct packing: no padding, little-endian (what every ULog reader assumes)
    assert UL._struct_fmt(["uint64_t timestamp", "float[4] q", "uint8_t c"]) == "<QffffB" and struct.calcsize(UL._struct_fmt(["uint64_t timestamp", "float[4] q", "uint8_t c"])) == 25


def _sample(t, pitch, acc_z=-S.G, pos_z=0.0, still=1):
    s = {"t": t, "att_pitch": pitch, "att_roll": 0.0, "att_yaw": 0.0, "cal_pitch": pitch, "cal_roll": 0.0, "cal_yaw": 0.0, "raw_pitch": pitch, "raw_roll": 0.0, "raw_yaw": 0.0,
         "rate_x": 0.0, "rate_y": 1.0, "rate_z": 0.0, "aacc_x": 0.0, "aacc_y": 0.0, "aacc_z": 0.0, "acc_x": 0.0, "acc_y": 0.0, "acc_z": acc_z,
         "g_x": 0.0, "g_y": 0.0, "g_z": acc_z / S.G, "g_vec": abs(acc_z) / S.G, "gl_x": 0.0, "gl_y": 0.0, "gl_z": 0.0, "gl_vec": 0.0,
         "lin_x": 0.0, "lin_y": 0.0, "lin_z": 0.0, "vel_x": 0.0, "vel_y": 0.0, "vel_z": 0.0, "pos_x": 0.0, "pos_y": 0.0, "pos_z": pos_z, "still": still}
    return s


def test_the_imu_log_of_a_test_run():
    tmp = tempfile.mkdtemp(); path = os.path.join(tmp, "imu_data", "20261120_080000-tS_R001-step.ulg")
    t0 = 1000.0; wall = 1763625600.0
    samples = [_sample(t0 + i * 0.01, 10.0 if i >= 100 else 0.0, pos_z=-0.001 * i) for i in range(300)]
    samples[5]["gl_x"] = float("nan"); samples[6]["acc_x"] = None                                      # gaps are written as NaN, not refused
    steps = [("imu_zero (node 3)", "pass", t0 + 0.1, t0 + 0.4), ("move mS_R001 (node 3)", "fail", t0 + 1.0, t0 + 2.9)]
    n = UL.write_imu_log(path, samples, t0, wall, info={"test_id": "tS_R001", "test_name": "step", "imu": "VN-100", "outcome": "FAIL", "ver_sw": "0.8.77", "lever_mm": 300}, steps=steps)
    assert n == 300 and os.path.exists(path)
    d = UL.read_ulog(path)
    assert d["start_us"] == int(wall * 1e6) and d["info"]["sys_name"] == "A2 RCM Shaker" and d["info"]["test_id"] == "tS_R001" and d["info"]["lever_mm"] == 300
    for topic in ("vehicle_attitude", "vehicle_angular_velocity", "sensor_combined", "vehicle_local_position", "axondrive_imu"):
        assert len(d["topics"][topic]) == 300, topic
        assert d["formats"][topic][0] == "uint64_t timestamp"                                              # every ULog topic starts with it
    att = d["topics"]["vehicle_attitude"]
    assert att[0]["timestamp"] == 0 and att[299]["timestamp"] == 2990000
    q = att[150]["q"]; w_, x, y, z = q                                                                  # PX4 order (w, x, y, z): a 10 deg pitch
    assert abs(2 * math.degrees(math.atan2(math.sqrt(x * x + y * y + z * z), w_)) - 10.0) < 1e-3 and abs(y) > abs(x) and abs(y) > abs(z)
    sc = d["topics"]["sensor_combined"][0]; assert abs(sc["accelerometer_m_s2"][2] + S.G) < 1e-5 and abs(sc["gyro_rad"][1] - math.radians(1.0)) < 1e-6
    lp = d["topics"]["vehicle_local_position"][299]; assert abs(lp["z"] + 0.299) < 1e-5 and lp["xy_valid"] is True
    ai = d["topics"]["axondrive_imu"]
    assert abs(ai[299]["att_pitch"] - 10.0) < 1e-5 and ai[299]["still"] == 1 and ai[5]["gl_x"] != ai[5]["gl_x"] and ai[6]["acc_x"] != ai[6]["acc_x"]
    assert [l[2] for l in d["lines"]] == ["step start: imu_zero (node 3)", "step pass: imu_zero (node 3)", "step start: move mS_R001 (node 3)", "step fail: move mS_R001 (node 3)"]
    assert d["lines"][3][0] == 4 and d["lines"][3][1] == 2900000                                          # WARNING for a failed step, at its end
    csv_path = path[:-4] + ".csv"; assert UL.write_imu_csv(csv_path, samples, t0) == 300
    from src import analysis as AN
    t, cols = AN.read_csv(csv_path); assert len(t) == 300 and abs(t[-1] - 2.99) < 1e-9 and abs(cols["att_pitch"][200] - 10.0) < 1e-9 and "still" in cols
    assert UL.write_imu_log(os.path.join(tmp, "empty.ulg"), [], t0, wall) == 0
