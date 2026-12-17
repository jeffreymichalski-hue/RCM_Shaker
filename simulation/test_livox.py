"""The Livox Mid-360 support (0.8.101): the protocol's frames and packets, the client against the simulated lidar on the loopback, the
lidar's IMU as an A2 RCM Shaker IMU (axes, attitude, the calibration kept per serial number), the data view's picture, and the settings.
No hardware and no Tk."""
import math, os, struct, sys, tempfile, time
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import livox as LX, sensors as S, motion as M
from src.syscfg import SystemConfig

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# a read request for keys 0x8000 and 0x001A, sequence 77, as Livox-SDK2 1.5.2's own SdkProtocol::Pack wrote it (its six reserved bytes
# are whatever was in its buffer): A2 RCM Shaker must read it, and build the same frame but for those bytes
SDK_FRAME = bytes.fromhex("aa0020004d000000010100000a7f00000000582c4f391f760200000000801a00")


def _wait(cond, timeout=3.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.02)
    return False


class _Pair:
    """A simulated lidar and a client connected to it over the loopback, on ports the system chose."""
    def __init__(self, tmp=None, **sim):
        self.sim = LX.SimMid360(**sim).start()
        self.c = LX.LivoxClient("127.0.0.1", "127.0.0.1", lidar_ports=self.sim.lidar_ports(), host_ports={k: 0 for k in LX.HOST_PORTS}).open()
        self.store = LX.CalStore(os.path.join(tmp or tempfile.mkdtemp(), "cal.json"))

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.c.close(); self.sim.stop()


# ------------------------------------------------------------------ frames and parameters
def test_checksums_and_frame_layout_are_the_sdks():
    import binascii, zlib
    assert binascii.crc_hqx(b"123456789", 0xFFFF) == 0x29B1 and zlib.crc32(b"123456789") == 0xCBF43926       # CRC-16/CCITT-FALSE and CRC-32: FastCRC's ccitt and crc32
    f = LX.parse_frame(SDK_FRAME)                                                                             # the SDK's frame passes both checks
    assert f == {"cmd": LX.CMD_GET, "ack": False, "lidar": False, "seq": 77, "data": bytes.fromhex("0200000000801a00")}
    mine = LX.frame(LX.CMD_GET, struct.pack("<HH", 2, 0) + struct.pack("<HH", 0x8000, 0x001A), seq=77)
    assert len(mine) == len(SDK_FRAME) == 32 and mine[:12] == SDK_FRAME[:12] and mine[24:] == SDK_FRAME[24:] and mine[20:24] == SDK_FRAME[20:24]   # all but the reserved bytes and their checksum
    assert mine[0] == 0xAA and struct.unpack_from("<H", mine, 2)[0] == 32 and mine[12:18] == bytes(6)
    empty = LX.frame(LX.CMD_SEARCH, b"", seq=1)
    assert len(empty) == 24 and empty[20:24] == bytes(4) and LX.parse_frame(empty)["data"] == b""             # no data: the data checksum is 0
    ack = LX.parse_frame(LX.frame(LX.CMD_SET, b"\x00\x00\x00", seq=9, ack=True, lidar=True))
    assert ack["ack"] and ack["lidar"] and ack["seq"] == 9
    for bad in (mine[:10], b"\x55" + mine[1:], mine[:5] + b"\x01" + mine[6:], mine[:-1] + bytes([mine[-1] ^ 1]), mine[:2] + struct.pack("<H", 99) + mine[4:]):
        try:
            LX.parse_frame(bad); assert False, bad
        except ValueError:
            pass


def test_parameters_pack_and_unpack():
    pairs = {"work_tgt_mode": 1, "imu_data_en": 1, "imu_host_ipcfg": ("192.168.1.50", 56401, 56400), "lidar_ipcfg": ("192.168.1.3", "255.255.255.0", "192.168.1.1"),
             "install_attitude": (1.5, -20.0, 90.0, 10, -20, 1200)}
    data = LX.kv_pack(pairs)
    assert struct.unpack_from("<HH", data) == (5, 0) and struct.unpack_from("<HH", data, 4) == (0x001A, 1)
    back = LX.kv_unpack(data, 4, 5)
    assert back["work_tgt_mode"] == 1 and back["imu_host_ipcfg"] == ("192.168.1.50", 56401, 56400) and back["lidar_ipcfg"] == ("192.168.1.3", "255.255.255.0", "192.168.1.1")
    assert back["install_attitude"] == (1.5, -20.0, 90.0, 10, -20, 1200)
    assert len(LX.encode_value("imu_host_ipcfg", ("1.2.3.4", 1, 2))) == 8 and len(LX.encode_value("lidar_ipcfg", ("1.2.3.4", "255.255.255.0", "1.2.3.1"))) == 12
    assert len(LX.encode_value("install_attitude", (0, 0, 0, 0, 0, 0))) == 24                                # three floats and three int32, as LivoxLidarInstallAttitude
    assert LX.decode_value("ver", bytes((13, 18, 2, 44))) == "13.18.02.44" and LX.decode_value("mac", bytes((0x8C, 0x58, 0x23, 0x42, 0x96, 0x74))) == "8C:58:23:42:96:74"
    assert LX.decode_value("str", b"47MCP370030100\0\0") == "47MCP370030100" and LX.decode_value("i32", struct.pack("<i", 4150)) == 4150
    unknown = LX.kv_unpack(struct.pack("<HH", 0x7777, 2) + b"\x01\x02", 0, 1)
    assert unknown == {"0x7777": "0102"}                                                                      # a key this code does not know is kept, not lost
    assert LX.KEYS["work_tgt_mode"][0] == 0x001A and LX.KEYS["imu_data_en"][0] == 0x001C and LX.KEYS["install_attitude"][0] == 0x0012 and LX.KEYS["sn"][0] == 0x8000
    for bad in ("1.2.3", "1.2.3.400", "a.b.c.d"):
        try:
            LX._ipb(bad); assert False, bad
        except ValueError:
            pass


def test_data_packets_have_the_lidars_sizes():
    assert LX.HEADER_LEN == 36 and LX.IMU_POINT.size == 24 and LX.POINT_FMT[LX.DATA_XYZ32].size == 14 and LX.POINT_FMT[LX.DATA_XYZ16].size == 8 and LX.POINT_FMT[LX.DATA_SPHERICAL].size == 10
    imu = LX.data_packet(LX.DATA_IMU, LX.IMU_POINT.pack(0.1, 0.2, 0.3, 0.0, 0.0, 1.0), 1, 7, 123456789)
    assert len(imu) == 60                                                                                     # what tcpdump shows on port 56401
    ts, gyro, acc = LX.parse_imu(imu)
    assert ts == 123456789 and [round(v, 6) for v in gyro] == [0.1, 0.2, 0.3] and acc == (0.0, 0.0, 1.0)
    st = LX.POINT_FMT[LX.DATA_XYZ32]
    pts = b"".join(st.pack(1000 * i, -500, 250, 80, 0) for i in range(95)) + st.pack(0, 0, 0, 0, 0)
    pk = LX.data_packet(LX.DATA_XYZ32, pts, 96, 3, 42)
    assert len(pk) == 1380                                                                                    # and on port 56301: 36 + 96 x 14
    h = LX.parse_header(pk)
    assert h["dot_num"] == 96 and h["udp_cnt"] == 3 and h["data_type"] == 1 and h["time_type"] == 0 and h["timestamp_ns"] == 42 and h["length"] == 1380
    out = LX.parse_points(pk)
    assert len(out) == 95 and out[1] == (1.0, -0.5, 0.25, 80)                                                 # metres; the (0, 0, 0) "no return" point is left out
    low = LX.data_packet(LX.DATA_XYZ16, LX.POINT_FMT[LX.DATA_XYZ16].pack(150, -20, 30, 9, 0), 1, 0, 0)
    assert LX.parse_points(low) == [(1.5, -0.2, 0.3, 9)]                                                      # the 16-bit format is in cm
    sph = LX.data_packet(LX.DATA_SPHERICAL, LX.POINT_FMT[LX.DATA_SPHERICAL].pack(2000, 9000, 0, 5, 0), 1, 0, 0)
    (x, y, z, r), = LX.parse_points(sph)
    assert abs(x - 2.0) < 1e-6 and abs(y) < 1e-6 and abs(z) < 1e-6 and r == 5                                 # theta 90 degrees from +Z, phi 0: straight ahead
    for bad in (pk[:20], imu):
        try:
            LX.parse_points(bad); assert False
        except ValueError:
            pass
    try:
        LX.parse_imu(pk); assert False
    except ValueError:
        pass


# ------------------------------------------------------------------ the client and the simulated lidar
def test_discover_read_and_claim():
    with _Pair() as p:
        found = LX.discover("127.0.0.1", 0.5, port=p.sim.ports["detect"], targets=["127.0.0.1"], push_port=None)
        assert len(found) == 1 and found[0]["serial"] == "47MCPSIM000001" and found[0]["type"] == "Mid-360" and found[0]["ip"] == "127.0.0.1" and found[0]["cmd_port"] == p.sim.ports["cmd"]
        info = p.c.read_all()
        assert info["sn"] == "47MCPSIM000001" and info["version_app"] == "13.18.02.44" and info["cur_work_state"] == 1 and info["imu_data_en"] == 1
        assert p.c.serial() == "47MCPSIM000001" and p.c.firmware() == "13.18.02.44" and p.c.model() == "Mid-360"
        assert p.c.n["imu"] == 0 and not p.c.alive()                                                          # the lidar has no host yet: nothing arrives
        changed = p.c.claim()
        assert len(changed) == 3 and all("-> 127.0.0.1:" in c for c in changed) and p.sim.writes == 3
        assert p.c.claim() == []                                                                              # already pointed here: nothing written
        assert _wait(lambda: p.c.n["imu"] > 20 and p.c.n["push"] >= 1) and p.c.alive()
        assert p.c.info["pointcloud_host_ipcfg"] == ("127.0.0.1", p.c.host_ports["point"], p.sim.ports["point"])
        assert p.c.n["point"] == 0                                                                            # the points are not read until something shows them
        time.sleep(0.6); p.c.rates(); time.sleep(0.7); r = p.c.rates()
        assert 150 < r["imu"] < 250, r                                                                        # 200 Hz


def test_points_are_read_only_while_shown_and_losses_are_counted():
    with _Pair() as p:
        p.c.claim(); p.c.keep_every = 1; p.c.show_points(True)
        assert _wait(lambda: p.c.n["point"] > 40)
        pts = [q for ch in p.c.points(1.0) for q in ch]
        assert len(pts) > 2000 and p.c.n["lost"] == 0 and p.c.time_type == 0
        xs = [q[0] for q in pts]; ys = [q[1] for q in pts]; zs = [q[2] for q in pts]
        assert 3.4 < max(xs) < 3.6 and -2.6 < min(xs) < -2.4 and 2.9 < max(ys) < 3.1 and -2.1 < min(ys) < -1.9      # the room: 3.5 ahead, 2.5 behind, 3.0 left, 2.0 right
        assert 0.95 < max(zs) < 1.05 and min(zs) > -0.7                                                       # the ceiling 1.0 above; the floor is below the field of view's -7 degrees
        el = [math.degrees(math.atan2(q[2], math.hypot(q[0], q[1]))) for q in pts]
        assert min(el) > -7.6 and max(el) < 52.6                                                              # the Mid-360's vertical field of view
        p.sim.drop_points = 5
        n0 = p.c.n["point"]
        assert _wait(lambda: p.c.n["lost"] == 5 and p.c.n["point"] > n0 + 10), p.c.n                          # a gap in the lidar's packet count is counted
        p.c.keep_every = 4; d0, k0 = p.c.n["points"], p.c.n["point"]
        assert _wait(lambda: p.c.n["point"] > k0 + 40)
        assert (p.c.n["points"] - d0) < (p.c.n["point"] - k0) * 96 * 0.4                                      # one packet in four decoded
        p.c.show_points(False); time.sleep(0.2); k1 = p.c.n["point"]; time.sleep(0.4)
        assert p.c.n["point"] == k1 and not p.c.points_on                                                     # not shown: not read
        p.c.show_points(True)
        assert _wait(lambda: p.c.n["point"] > k1 + 10) and p.c.n["lost"] == 5                                 # shown again: the stale packets are flushed, not counted lost


def test_writing_the_configuration():
    with _Pair() as p:
        p.c.claim(); p.c.show_points(True)
        assert _wait(lambda: p.c.n["point"] > 10)
        p.c.set({"work_tgt_mode": LX.WORK_MODES["idle"]})
        assert p.c.get(["cur_work_state", "work_tgt_mode"]) == {"cur_work_state": 2, "work_tgt_mode": 2}
        time.sleep(0.2); k = p.c.n["point"]; i0 = p.c.n["imu"]; time.sleep(0.4)
        assert p.c.n["point"] == k and p.c.n["imu"] > i0 + 40                                                 # idle: no points, the IMU keeps sending
        p.c.set({"imu_data_en": 0}); time.sleep(0.2); i1 = p.c.n["imu"]; time.sleep(0.3)
        assert p.c.n["imu"] == i1
        p.c.set({"imu_data_en": 1, "work_tgt_mode": 1})
        assert _wait(lambda: p.c.n["imu"] > i1 + 20 and p.c.n["point"] > k + 10)
        p.c.set({"install_attitude": (0.0, 20.0, 0.0, 0, 0, 1000)})
        assert p.c.get(["install_attitude"])["install_attitude"] == (0.0, 20.0, 0.0, 0, 0, 1000)
        p.c.set({"lidar_ipcfg": ("192.168.1.77", "255.255.255.0", "192.168.1.1")})
        assert p.sim.kv["lidar_ipcfg"] == ("192.168.1.77", "255.255.255.0", "192.168.1.1")
        try:
            p.c.set({"sn": "X"}); assert False
        except LX.LivoxError as e:
            assert "refused sn" in str(e)                                                                     # a read-only key: the lidar names it
    c = LX.LivoxClient("127.0.0.1", "127.0.0.1", lidar_ports={"cmd": 9}, host_ports={k: 0 for k in LX.HOST_PORTS}).open()
    try:
        c.request(LX.CMD_GET, b"\0\0\0\0", timeout=0.1, tries=2); assert False
    except LX.LivoxError as e:
        assert "did not answer" in str(e)                                                                     # nobody there: said plainly, after the retries
    finally:
        c.close()
    try:
        LX.LivoxClient("127.0.0.1", "127.0.0.1").request(LX.CMD_GET); assert False
    except LX.LivoxError as e:
        assert "not connected" in str(e)


# ------------------------------------------------------------------ the IMU
def test_axes_and_units_of_the_lidars_imu():
    """The lidar's frame is X forward, Y left, Z up, acceleration in g (+1 on Z at rest); A2 RCM Shaker's is X forward, Y right, Z down, m/s2."""
    c = LX.LivoxClient("127.0.0.1", "127.0.0.1")
    imu = LX.LivoxImu(c, store=LX.CalStore(os.path.join(tempfile.mkdtemp(), "c.json")))
    assert imu.kind == "livox_imu" and S.GRAVITY_SIGN["livox_imu"] == -1 and "livox_imu" in S.KINDS and not imu.read()["ok"]
    imu._on_sample(1_000_000_000, (0.1, 0.2, 0.3), (0.0, 0.0, 1.0))
    r = imu.read()
    assert r["ok"] and r["timestamp_ns"] == 1_000_000_000 and [round(v, 6) for v in r["gyro"]] == [0.1, -0.2, -0.3]
    assert [round(v, 4) for v in r["accel"]] == [0.0, 0.0, round(-S.G, 4)] and all(abs(v) < 1e-6 for v in r["rpy"])   # level: the specific force is -G on z-down
    for acc, want in (((0.0, 0.5, math.sqrt(0.75)), (30.0, 0.0)),         # rolled 30 degrees right side down: the lidar's left (+Y) comes up and feels +0.5 g
                      ((0.5, 0.0, math.sqrt(0.75)), (0.0, 30.0))):        # nose up 30 degrees: the lidar's +X feels +0.5 g
        imu2 = LX.LivoxImu(c, store=imu.store); imu2._on_sample(1, (0, 0, 0), acc)
        rpy = imu2.read()["rpy"]
        assert abs(rpy[0] - want[0]) < 1e-6 and abs(rpy[1] - want[1]) < 1e-6 and abs(rpy[2]) < 1e-9, (acc, rpy)
    assert LX.IMU_POSITION_MM["Mid-360"] == (11.0, 23.29, -44.12) and LX.FOV_DEG["Mid-360"] == (-7.0, 52.0)


def test_attitude_follows_the_gyro_and_holds_to_gravity():
    a = LX.Attitude()
    a.update((0, 0, 0), (0.0, 0.0, -S.G), 0.0)
    for _ in range(200):                                                 # one second at 0.5 rad/s about X, gravity turning with it
        r, p, y = S.quat_to_rpy(*a.quat_xyzw())
        R = S.rpy_to_matrix(r, p, y)
        acc = [-v for v in S.apply(S.transpose(R), (0.0, 0.0, S.G))]
        a.update((0.5, 0.0, 0.0), acc, 0.005)
    r, p, y = S.quat_to_rpy(*a.quat_xyzw())
    assert abs(r - math.degrees(0.5)) < 0.2 and abs(p) < 0.05 and abs(y) < 0.05, (r, p, y)
    b = LX.Attitude(); b.update((0, 0, 0), (0.0, 0.0, -S.G), 0.0)
    for _ in range(400):                                                 # two seconds of yaw at 0.3 rad/s, level
        b.update((0.0, 0.0, 0.3), (0.0, 0.0, -S.G), 0.005)
    assert abs(S.quat_to_rpy(*b.quat_xyzw())[2] - math.degrees(0.6)) < 0.2                                    # the heading is the gyro's integral
    b.zero_yaw(); r, p, y = S.quat_to_rpy(*b.quat_xyzw()); assert abs(y) < 1e-6 and abs(r) < 1e-6
    d = LX.Attitude(); d.update((0, 0, 0), (0.0, 0.0, -S.G), 0.0)
    for _ in range(2000):                                                # ten seconds of a 0.01 rad/s bias about X while really level:
        d.update((0.01, 0.0, 0.0), (0.0, 0.0, -S.G), 0.005)              # gravity holds the roll to under a degree (it would be 5.7 unheld)
    assert abs(S.quat_to_rpy(*d.quat_xyzw())[0]) < 1.0
    e = LX.Attitude(); e.update((0, 0, 0), (0.0, 0.0, -S.G), 0.0)
    for _ in range(200):                                                 # turning at 0.5 rad/s for a second while the accelerometer misleads (it reads
        e.update((0.5, 0.0, 0.0), (3.0, 0.0, -S.G), 0.005)               # level, with a 0.3 g push): a turning joint's attitude is the gyro's alone
    r, p, y = S.quat_to_rpy(*e.quat_xyzw())
    assert abs(r - math.degrees(0.5)) < 0.05 and abs(p) < 0.05, (r, p)


def test_the_imu_page_interface_and_the_calibration_kept_by_serial():
    tmp = tempfile.mkdtemp()
    with _Pair(tmp) as p:
        p.c.claim()
        imu = LX.LivoxImu(p.c, store=p.store, sim=p.sim)
        assert imu.identity() == {"serial": "47MCPSIM000001", "firmware": "13.18.02.44"} and imu.serial_no == "47MCPSIM000001" and imu.host == "Mid-360 47MCPSIM000001"
        assert _wait(lambda: imu.read()["ok"] and imu.rate_hz > 100)
        r = imu.read()
        assert all(abs(v) < 0.2 for v in r["rpy"]) and abs(r["accel"][2] + S.G) < 0.05 and r["packets"][0] > 0 and 150 < r["rate_hz"] < 250 and r["faults"] == []
        assert imu.read_ref_frame() == [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] and imu.read_gyro_cal()[1] == [0.0, 0.0, 0.0] and imu.verify_ref_frame()
        imu.imu_pose = [20.0, -10.0, 0.0]                                 # the page's sliders reach the simulated lidar's body through the IMU
        assert p.sim.body.imu_pose == [20.0, -10.0, 0.0]
        assert _wait(lambda: abs(imu.read()["rpy"][0] - 20.0) < 0.1 and abs(imu.read()["rpy"][1] + 10.0) < 0.1, 10.0), imu.read()["rpy"]     # settled on gravity
        new = imu.tare()                                                  # zero attitude: this pose reads 0, 0, 0
        assert S.is_rotation(new) and _wait(lambda: all(abs(v) < 0.3 for v in imu.read()["rpy"]), 4.0), imu.read()["rpy"]
        imu.imu_pose = [0.0, 0.0, 0.0]
        p.sim.body.set_errors((0, 0, 0), (0, 0, 0), (0.004, -0.002, 0.012), 0.0)                              # a gyro bias, in the body's axes
        assert _wait(lambda: abs(imu.read()["gyro"][2] - 0.012) < 0.004, 3.0)
        raw_bias = S.apply(S.transpose(imu.read_ref_frame()), imu.read()["gyro"])                             # as the page stores it: in the sensor's axes
        assert imu.write_gyro_cal([[1, 0, 0], [0, 1, 0], [0, 0, 1]], raw_bias)
        assert _wait(lambda: all(abs(v) < 0.002 for v in imu.read()["gyro"]), 3.0), imu.read()["gyro"]
        kept = p.store.get("47MCPSIM000001")
        assert S.is_rotation(kept["ref_frame"]) and len(kept["gyro_bias"]) == 3 and kept["when"] and imu.verify_ref_frame()
        again = LX.LivoxImu(p.c, store=p.store, sim=p.sim); again.identity()                                  # a new session: the calibration comes back by serial number
        assert again.read_ref_frame() == imu.read_ref_frame() and again.read_gyro_cal() == imu.read_gyro_cal()
        try:
            imu.write_ref_frame([[2, 0, 0], [0, 1, 0], [0, 0, 1]]); assert False
        except ValueError:
            pass
        other = LX.LivoxImu(p.c, store=LX.CalStore(os.path.join(tmp, "other.json"))); other.serial_no = "ANOTHER"
        assert other.read_ref_frame() == [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]                  # another lidar starts with nothing kept
        n = len(p.c.imu_listeners); again.close(); assert len(p.c.imu_listeners) == n - 1


def test_the_six_side_calibration_runs_on_the_lidars_imu():
    """The Sensors page's accelerometer calibration, fed by the Livox IMU: every side is detected with the sign the page finds."""
    with _Pair() as p:
        p.c.claim()
        imu = LX.LivoxImu(p.c, store=p.store, sim=p.sim); imu.identity()
        assert _wait(lambda: imu.read()["ok"])
        sides, _ = S.side_tables(True)
        machine = S.SixSideCalibration(sides=sides, sign=S.GRAVITY_SIGN["livox_imu"], correct=None)
        t0 = time.monotonic()
        for name, _, _ in S.SENSOR_SIDES:
            imu.imu_pose = list(S.SENSOR_POSES[name]); n0 = len(machine.captured); t1 = time.monotonic()
            while len(machine.captured) == n0 and time.monotonic() - t1 < 8.0:
                r = imu.read(); machine.feed(time.monotonic() - t0, r["accel"], r["gyro"]); time.sleep(0.02)
        assert machine.done and sorted(machine.captured) == sorted(n for n, _, _ in S.SENSOR_SIDES), machine.captured
        R, resid = machine.fit()
        assert S.is_rotation(R) and resid < 0.2 and abs(R[0][0] - 1.0) < 0.01 and abs(R[1][1] - 1.0) < 0.01           # a straight sensor: no correction


# ------------------------------------------------------------------ the data view
def test_the_picture_and_the_distances():
    from src import gui_lidar as GL                                      # the module imports tkinter; the drawing itself does not use it
    room = []
    for i in range(-30, 31):
        a = math.radians(i * 0.2)
        room += [(4.0 * math.cos(a), 4.0 * math.sin(a), 0.0, 100), (-2.0 * math.cos(a), 2.0 * math.sin(a), 0.0, 50),
                 (3.0 * math.sin(a), 3.0 * math.cos(a), 0.0, 10), (1.5 * math.sin(a), -1.5 * math.cos(a), 0.0, 200)]
    for i in range(40):
        a = math.radians(i * 9.0)
        room.append((1.0 * math.cos(a), 1.0 * math.sin(a), 1.2, 80))                                          # a ring of returns 50 degrees up: the ceiling at 1.2 m
    img, st = GL.render([room], (400, 300), 0.0, 90.0, 30.0)
    assert img.size == (400, 300) and img.mode == "RGB" and st["total"] == len(room) and st["drawn"] == len(room)
    assert abs(st["ahead"] - 4.0) < 0.01 and abs(st["behind"] - 2.0) < 0.01 and abs(st["left"] - 3.0) < 0.01 and abs(st["right"] - 1.5) < 0.01
    assert abs(st["ceiling"] - 1.2) < 0.01 and abs(st["nearest"] - 1.5) < 0.01
    assert img.getpixel((200, 150 - 120)) != GL.CANVAS_BG and img.getpixel((200 - 90, 150)) != GL.CANVAS_BG   # top view: 4 m ahead is up the picture, 3 m left is to the left
    _, thin = GL.render([room], (400, 300), 0.0, 90.0, 30.0, max_points=50)
    assert thin["total"] == len(room) and thin["drawn"] <= 60                                                 # a dense frame is thinned to what the picture needs
    _, ext = GL.render([[(2.0, 0.0, 0.0, 9)] * 5], (200, 200), 0.0, 90.0, 20.0, extrinsic=(0.0, 0.0, 90.0, 0.0, 0.0, 0.0))
    assert ext["left"] is not None and abs(ext["left"] - 2.0) < 1e-6 and ext["ahead"] is None                 # yaw 90: what the lidar sees ahead is to the robot's left
    _, sh = GL.render([[(2.0, 0.0, 0.0, 9)] * 5], (200, 200), 0.0, 90.0, 20.0, extrinsic=(0.0, 0.0, 0.0, 1000.0, 0.0, 0.0))
    assert abs(sh["ahead"] - 3.0) < 1e-6                                                                      # x 1000 mm: the lidar sits a metre forward on the robot
    _, none = GL.render([], (200, 200), 30.0, 20.0, 20.0)
    assert none["total"] == 0 and none["nearest"] is None and none["ahead"] is None
    assert GL.camera(0.0, 90.0) == ((0.0, -1.0, 0.0), (1.0, 0.0, 6.123233995736766e-17)) and GL.camera(0.0, 0.0)[1] == (0.0, 0.0, 1.0)
    R = GL.extrinsic_matrix(10.0, 20.0, 30.0)                            # Livox's order: Rz(yaw) Ry(pitch) Rx(roll), as livox_ros_driver2 writes the matrix out
    cr, sr, cp, sp, cy, sy = (f(math.radians(v)) for v in (10.0, 20.0, 30.0) for f in (math.cos, math.sin))
    want = [[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy], [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy], [-sp, sr * cp, cr * cp]]
    assert all(abs(R[i][j] - want[i][j]) < 1e-12 for i in range(3) for j in range(3))
    assert len(GL.PALETTES["distance"]) == GL.NCOL and GL.ramp(0.0) == (60, 220, 0) and GL.ramp(1.0) == (255, 30, 0) and GL.ramp(0.0, "reflectivity") == (0, 0, 160)


# ------------------------------------------------------------------ settings, the manager, the wiring
def test_settings_and_the_system_configuration():
    tmp = tempfile.mkdtemp(); old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "s.json")
    try:
        class App:
            simulate = False
            syscfg = None
            dirty = 0
            def log(self, m): pass
            def _set_cfg_dirty(self, d=True): self.dirty += 1
        app = App(); m = LX.manager(app)
        assert LX.manager(app) is m and app.livox is m and not m.connected and m.imus() == []
        assert m.settings() == LX.DEFAULTS and LX.DEFAULTS["lidar_ip"] == "192.168.1.3" and LX.DEFAULTS["claim"] is True
        where = m.save_settings({"host_ip": "192.168.1.50", "lidar_ip": "192.168.1.3", "frame_ms": 500})
        assert where == "s.json" and m.settings()["frame_ms"] == 500 and m.settings()["host_ip"] == "192.168.1.50"
        cfg = SystemConfig(); cfg.motors = [object()]; app.syscfg = cfg                                        # a configuration is loaded: the entry goes into it too
        where = m.save_settings({"lidar_ip": "192.168.1.7"})
        assert "system configuration" in where and cfg.lidars["livox"]["lidar_ip"] == "192.168.1.7" and app.dirty == 1
        m.save_settings({"lidar_ip": "192.168.1.7"}); assert app.dirty == 1                                    # nothing changed: not marked again
        cfg.lidars["livox"]["lidar_ip"] = "10.0.0.9"; assert m.settings()["lidar_ip"] == "10.0.0.9"            # the configuration's entry wins over the settings file
        try:
            m.connect("", ""); assert False
        except LX.LivoxError as e:
            assert "no lidar address" in str(e)
        try:
            m.connect("", "203.0.113.9"); assert False
        except LX.LivoxError as e:
            assert "no address on 203.0.113.x" in str(e)                                                      # said plainly: this computer is not on the lidar's network
    finally:
        M.settings_path = old
    cfg = SystemConfig(); cfg.lidars = {"livox": {"lidar_ip": "192.168.1.3", "host_ip": "192.168.1.50"}}
    assert cfg.to_dict()["lidars"] == cfg.lidars and "lidars" not in SystemConfig().to_dict()
    other = SystemConfig(); other.adopt(cfg); assert other.lidars == cfg.lidars and other.lidars is not cfg.lidars
    assert LX.host_for("192.168.1.3", [("lo", "127.0.0.1"), ("enx1", "192.168.1.50")]) == "192.168.1.50" and LX.host_for("10.1.1.1", [("e", "192.168.1.50")]) is None
    assert LX.host_for("192.168.1.3", [("e", "192.168.1.3")]) is None and LX.host_for("nonsense", []) is None


def test_the_manager_connects_the_simulated_lidar():
    class App:
        simulate = True
        syscfg = None
        def log(self, m): pass
    m = LX.LivoxManager(App(), simulate=True)
    seen = []; m.listeners.append(lambda: seen.append(m.connected))
    try:
        notes = m.connect()                                              # --sim and no address: the simulated lidar
        assert m.connected and m.active == "sim" and len(m.imus()) == 1 and m.imu.sim is m.sim and m.imu.serial_no == "47MCPSIM000001" and seen == [True]
        assert any("simulated" in n for n in notes) and any("serial 47MCPSIM000001" in n for n in notes) and any("now sends to this host" in n for n in notes)
        assert m.labels() == [("sim", "Simulated Mid-360")]
        assert isinstance(m.imu.store, LX.MemStore) and m.imu.write_gyro_cal([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.001, 0.0, 0.0])    # the simulated lidar's calibration is kept in memory,
        first = m.client
        m.connect(simulated=True); assert m.client is not first and not first.opened and m.connected          # connecting again replaces the connection
        assert m.imu.read_gyro_cal()[1] == [0.001, 0.0, 0.0] and m.imu.store.path == ""                       # for the session, and never written to a file
        m.disconnect(); assert not m.connected and m.imus() == [] and m.active is None and seen[-1] is False
    finally:
        m.shutdown()
    assert m.sim is None and m.links == {}


def test_a_real_lidar_beside_the_simulated_one():
    """0.8.102: with --sim the lidar on the network is opened beside the simulated one (as a VN-100 on USB beside the simulated VN-100).
    A second simulated lidar stands in the real one's place here."""
    class App:
        simulate = True
        syscfg = None
        def log(self, m): pass
    real = LX.SimMid360(serial="47MCP370030100").start()
    m = LX.LivoxManager(App(), simulate=True)
    old_path = LX.calibration_path
    LX.calibration_path = lambda: os.path.join(tempfile.mkdtemp(), "cal.json")
    try:
        m.connect(simulated=True)
        notes = m.connect("127.0.0.1", "127.0.0.1", simulated=False, lidar_ports=real.lidar_ports(), host_ports={k: 0 for k in LX.HOST_PORTS})
        assert any("serial 47MCP370030100" in n for n in notes) and not any("simulated" in n for n in notes)
        assert sorted(m.links) == ["real", "sim"] and m.is_open("sim") and m.is_open("real") and m.active == "real"     # both open; the one just connected is shown
        assert m.labels() == [("sim", "Simulated Mid-360"), ("real", "Mid-360 47MCP370030100 at 127.0.0.1")]
        sim_imu, real_imu = m.imus()                                     # the IMU page's tabs: the simulated one first
        assert sim_imu.sim is m.sim and real_imu.sim is None and real_imu.serial_no == "47MCP370030100" and m.imu is real_imu
        assert isinstance(sim_imu.store, LX.MemStore) and not isinstance(real_imu.store, LX.MemStore)              # a real lidar's calibration goes to its file
        assert _wait(lambda: sim_imu.read()["ok"] and real_imu.read()["ok"])                                       # both streams arrive, each on its own ports
        m.sim.body.imu_pose = [15.0, 0.0, 0.0]                           # tilting the simulated lidar does not move the other
        assert _wait(lambda: abs(sim_imu.read()["rpy"][0] - 15.0) < 1.0, 6.0) and abs(real_imu.read()["rpy"][0]) < 0.5
        assert m.select("sim") and m.active == "sim" and m.client is m.links["sim"]["client"] and not m.select("sim") and not m.select("nothing")
        m.connect(simulated=True, activate=False); assert m.active == "sim"                                        # reopening the one shown keeps the page on it
        assert m.select("real") and m.active == "real"                   # the simulated lidar opening by itself ...
        m.connect(simulated=True, activate=False); assert m.active == "real" and m.is_open("sim")                  # ... does not take the page from the real one
        m.disconnect("real"); assert m.active == "sim" and m.connected and [k for k, _ in m.labels()] == ["sim"]   # the real one closed: the simulated one is shown
        m.connect("127.0.0.1", "127.0.0.1", simulated=False, lidar_ports=real.lidar_ports(), host_ports={k: 0 for k in LX.HOST_PORTS})
        m.disconnect(); assert m.active == "sim"                         # Disconnect closes the one shown
        m.disconnect(); assert m.active is None and not m.connected
        try:
            m.connect("", "", simulated=False); assert False             # --sim does not make an address unnecessary for the lidar on the network
        except LX.LivoxError as e:
            assert "no lidar address" in str(e)
    finally:
        LX.calibration_path = old_path
        m.shutdown(); real.stop()
    fixed = LX.SimMid360(fixed_ports=True)                               # the stand-in can also take the lidar's real port numbers (a bench check with no lidar)
    assert fixed.fixed_ports and LX.SimMid360().fixed_ports is False


def test_the_pages_are_wired_and_keep_the_display_rules():
    gui = open(os.path.join(HERE, "src", "gui.py")).read()
    gl = open(os.path.join(HERE, "src", "gui_lidar.py")).read()
    gs = open(os.path.join(HERE, "src", "gui_sensors.py")).read()
    lx = open(os.path.join(HERE, "src", "livox.py")).read()
    assert "from .gui_lidar import LidarPage" in gui and 'SensorsPage(f, self, family="livox")' in gui and "lx.shutdown()" in gui
    for name in ("row_cfg_livox", "lbl_cfg_saved_livox", "btn_save_cfg_livox"):
        assert gui.count('"%s"' % name) >= 1, name                                                            # the Livox IMU page's Save System Config row follows the others
    assert 'def __init__(self, parent, app, family="vn100")' in gs and "def _build_livox_row" in gs and "def _refresh_livox" in gs
    assert 'CP.PAGE["imu_livox"]' in open(os.path.join(HERE, "src", "gui_monitor_panel.py")).read()            # the Monitor lists the lidar's IMU
    for src, name in ((gl, "gui_lidar.py"), (lx, "livox.py")):
        assert "update_idletasks" not in src.replace("never drains Tk's idle queue", "") and "Toplevel" not in src and ".update()" not in src, name   # 0.8.42 - 0.8.46: no window, no idle drain
    assert "import tkinter" not in lx and "from tkinter" not in lx                                            # the protocol and the client need no Tk
    body = gl.split("def _draw_loop(self):")[1].split("\n    _opt = None")[0]
    assert "self.app.ui_call(self._show_image" in body and ".configure(" not in body and ".get()" not in body  # the drawing thread touches no Tk object
    assert "self.lx.is_open(\"sim\")" in gl and "self._connect(simulated=True)" in gl and "def _link_chosen" in gl and "self.lx.select(key)" in gl     # 0.8.102: the simulated lidar
    assert "self._lx_connect(simulated=True)" in gs and 'self.lx.disconnect("real" if self.lx.is_open("real") else "sim")' in gs                       # opens by itself; Connect is the real one
    for part in (gl.split("    def _find(self")[1].split("\n    def ")[0], gs.split("    def _lx_find(self")[1].split("\n    def ")[0]):
        assert 'getattr(self.app, "simulate", False)' not in part and "LX.discover(host" in part              # Find looks on the network with --sim as without
    for fn in ("_find", "_connect", "_run"):
        part = gl.split("    def %s(self" % fn)[1].split("\n    def ")[0]
        assert "threading.Thread(target=work, daemon=True).start()" in part and "self.app.ui_call(" in part, fn     # the lidar is talked to off the display thread
    probe = open(os.path.join(HERE, "tools", "livox_probe.py")).read()
    assert "--find" in probe and "--no-claim" in probe and "from src import livox as LX" in probe


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
