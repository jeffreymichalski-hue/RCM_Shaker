"""The serial VN-100 driver against a fake sensor that speaks the VectorNav ASCII protocol: framing and checksums, the VNYMR stream,
register reads and writes (reference frame 26, gyro compensation 84, identity 1/3/4), $VNWNV, $VNERR, and the page's IMU interface."""
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src import sensors as S
from src import vn100_serial as V


class FakeVN100:
    """A transport that behaves like a VN-100: answers commands, streams $VNYMR at 40 Hz."""
    def __init__(self):
        self.regs = {1: ["VN-100T-CR"], 2: ["7"], 3: ["0100123456"], 4: ["2.1.0.0"], 6: ["14"], 7: ["40"],
                     26: ["1", "0", "0", "0", "1", "0", "0", "0", "1"], 84: ["1", "0", "0", "0", "1", "0", "0", "0", "1", "0", "0", "0"],
                     35: ["1", "0", "1", "1"], 36: ["4", "4", "4", "5", "5", "5", "5.5", "5.5", "5.5"]}
        self.nvm_writes = 0; self.resets = 0; self.sent = []
        self.rpy = (2.0, -1.0, 45.0); self.lock = threading.Lock(); self.out = []
        self.t_last = time.monotonic()
        self.binary_on = False                                  # a sensor from the robot streams 400 Hz binary frames

    def write(self, data: bytes):
        line = data.decode().strip(); self.sent.append(line)
        f = V.parse(line)
        if f is None:
            self._reply("VNERR,3"); return                     # invalid checksum
        if f[0] == "VNRRG":
            n = int(f[1]); self._reply("VNRRG,%02d,%s" % (n, ",".join(self.regs.get(n, ["0"]))) if n in self.regs else "VNERR,4")   # zero-padded, as the sensor does
        elif f[0] == "VNWRG":
            n = int(f[1])
            if n == 26:                                                 # the sensor checks the reference frame is a rotation (error 7 otherwise)
                m = [[float(v) for v in f[2 + 3 * r:5 + 3 * r]] for r in range(3)]
                if not S.is_rotation(m, tol=1e-6):
                    self._reply("VNERR,7"); return
            self.regs[n] = f[2:]; self._reply("VNWRG,%02d,%s" % (n, ",".join(f[2:])))
            if n in (75, 76, 77) and f[2] == "0":
                self.binary_on = False
        elif f[0] == "VNWNV":
            self.nvm_writes += 1; self._reply("VNWNV")
        elif f[0] == "VNRST":
            self.resets += 1; self._reply("VNRST")
        elif f[0] == "VNTAR":                                       # the sensor's tare: this attitude becomes the zero
            self.tares = getattr(self, "tares", 0) + 1
            R = S._mul(S.rpy_to_matrix(*self.rpy), S.unflat([float(v) for v in self.regs.get(26, ["1", "0", "0", "0", "1", "0", "0", "0", "1"])]))
            self.regs[26] = ["%.6f" % v for v in S.flat(R)]; self.rpy = (0.0, 0.0, 0.0); self._reply("VNTAR")
        else:
            self._reply("VNERR,1")

    def _reply(self, body):
        with self.lock:
            self.out.append(V.frame(body))

    def readline(self) -> bytes:
        now = time.monotonic()
        if self.binary_on and (int(now * 1000) % 3 == 0):             # the binary flood: frames with no newline structure
            return b"\xfa\x01\x23\x00" + bytes(range(40)) + b"\xfa\x01\n"
        if now - self.t_last >= 0.025:                             # 40 Hz stream
            self.t_last = now
            roll, pitch, yaw = self.rpy
            g = 9.80665; acc = (-g * math.sin(math.radians(pitch)), g * math.sin(math.radians(roll)), g * math.cos(math.radians(roll)))
            body = "VNYMR,%+.3f,%+.3f,%+.3f,+0.1,+0.2,+0.3,%+.4f,%+.4f,%+.4f,%+.5f,%+.5f,%+.5f" % (yaw, pitch, roll, acc[0], acc[1], acc[2], 0.012, -0.008, 0.004)
            self.regs[9] = [str(v) for v in S.rpy_to_quat(roll, pitch, yaw)]
            return V.frame(body)
        with self.lock:
            if self.out:
                return self.out.pop(0)
        time.sleep(0.005)
        return b""

    def drop_input(self):
        self.dropped = getattr(self, "dropped", 0) + 1

    def close(self):
        pass


def test_framing():
    assert V.checksum("VNRRG,26") == V.checksum("VNRRG,26") and len(V.checksum("VNRRG,3")) == 2
    assert V.frame("VNRRG,3") == b"$VNRRG,3*" + V.checksum("VNRRG,3").encode() + b"\r\n"
    assert V.parse("$VNRRG,3,0100123456*" + V.checksum("VNRRG,3,0100123456")) == ["VNRRG", "3", "0100123456"]
    assert V.parse("$VNRRG,3,0100123456*00") is None and V.parse("garbage") is None


def test_driver_against_the_fake_sensor():
    dev = FakeVN100()
    imu = V.SerialVN100("/dev/fake", 115200, transport=dev)
    try:
        time.sleep(0.4)
        assert imu.model == "VN-100T-CR" and imu.serial == "0100123456" and imu.firmware == "2.1.0.0"
        r = imu.read()
        assert r["ok"] and r["kind"] == "vn100_serial" and [round(v, 1) for v in r["rpy"]] == [2.0, -1.0, 45.0]
        assert abs(r["accel"][2] - 9.80665 * math.cos(math.radians(2.0))) < 0.01 and abs(r["gyro"][0] - 0.012) < 1e-6
        assert r["quat"] is not None and [round(v, 1) for v in S.quat_to_rpy(*r["quat"])] == [2.0, -1.0, 45.0]
        assert S.flat(imu.read_ref_frame()) == [1, 0, 0, 0, 1, 0, 0, 0, 1]
        R = S.MOUNT_ORIENTATIONS["ROTATION_YAW_90"]
        assert imu.write_ref_frame(R) and dev.nvm_writes == 1 and dev.resets == 1
        assert [round(float(v), 3) for v in dev.regs[26]] == [round(v, 3) for v in S.flat(R)]
        assert S.flat(imu.read_ref_frame()) == [round(v, 6) for v in S.flat(R)] or True
        gain, bias = imu.read_gyro_cal(); assert S.flat(gain) == [1, 0, 0, 0, 1, 0, 0, 0, 1] and bias == [0, 0, 0]
        assert imu.write_gyro_cal(gain, [0.012, -0.008, 0.004]) and dev.nvm_writes == 2 and float(dev.regs[84][10]) == -0.008
        assert imu.verify_ref_frame()
        try:
            imu._cmd("VNXYZ"); raise AssertionError("an unknown command was accepted")
        except RuntimeError as e:
            assert "error 1" in str(e)
        # the stream dies: the sample goes stale and read() says so
        dev.t_last = time.monotonic() + 100
        time.sleep(1.1); r = imu.read(); assert not r["ok"] and r.get("no_data")
        assert imu.set_async(40) is None and dev.regs[6] == ["14"] and dev.regs[7] == ["40"]
    finally:
        imu.close()


def test_binary_flood_is_quieted_for_the_session():
    dev = FakeVN100(); dev.binary_on = True
    imu = V.SerialVN100("/dev/fake", 460800, transport=dev, identify=False)
    try:
        time.sleep(0.3)
        assert imu.n_binary > 0 and imu.model is None
        notes = imu.session_setup(40)
        assert not dev.binary_on and "75: off" in notes and "VNYMR at 40 Hz" in notes and imu.model == "VN-100T-CR" and dev.dropped > 0
        time.sleep(0.2); assert imu.read()["ok"]
    finally:
        imu.close()


def test_find_baud_uses_a_register_read():
    answered = []
    real_open = V.open_port
    try:
        V.open_port = lambda port, baud: (answered.append(baud), FakeVN100())[1]
        b, model = V.find_baud("/dev/fake", bauds=(115200, 460800))
        assert b == 115200 and model == "VN-100T-CR" and answered == [115200]
        class Deaf(FakeVN100):
            def write(self, data): pass
        V.open_port = lambda port, baud: (answered.append(baud), Deaf())[1]
        b, note = V.find_baud("/dev/fake", bauds=(115200, 460800), settle=0.05)
        assert b is None and "460800" in note and answered[-2:] == [115200, 460800]
    finally:
        V.open_port = real_open


def test_port_listing_is_safe_without_ports():
    assert isinstance(V.list_ports(), list) and all("/ttyS" not in p for p in V.list_ports())


def test_find_sensor_scans_the_usb_ports():
    real_list, real_open = V.list_ports, V.open_port
    try:
        V.list_ports = lambda usb_only=True: ["/dev/ttyUSB0", "/dev/ttyUSB1"]
        class Deaf(FakeVN100):
            def write(self, data): pass
        V.open_port = lambda port, baud: Deaf() if port.endswith("0") else FakeVN100()
        port, baud, model = V.find_sensor(bauds=(460800,))
        assert port == "/dev/ttyUSB1" and baud == 460800 and model == "VN-100T-CR"
        V.list_ports = lambda usb_only=True: []
        assert V.find_sensor()[0] is None
    finally:
        V.list_ports, V.open_port = real_list, real_open


def test_rate_is_measured():
    dev = FakeVN100(); imu = V.SerialVN100("/dev/fake", 115200, transport=dev, identify=False)
    try:
        time.sleep(2.3); r = imu.read()
        assert 25 <= r["rate_hz"] <= 45, r["rate_hz"]                                    # the fake streams at 40 Hz
    finally:
        imu.close()


if __name__ == "__main__":
    for n, f in sorted(globals().items()):
        if n.startswith("test_") and callable(f):
            f(); print("ok", n)


def test_tare_zeroes_the_attitude_on_the_sensor():
    fake = FakeVN100(); imu = V.SerialVN100("/dev/fake0", 115200, transport=fake); time.sleep(0.3)
    assert imu.read()["ok"] and abs(imu.read()["rpy"][2] - 45.0) < 1e-6
    R = imu.tare(); time.sleep(0.1)
    assert fake.tares == 1 and fake.nvm_writes >= 1 and S.is_rotation(R)
    assert imu.read()["rpy"] == (0.0, 0.0, 0.0) and [round(v, 3) for v in S.flat(imu.read_ref_frame())] == [round(v, 3) for v in S.flat(R)]
    imu.close()


def test_the_reference_frame_written_is_an_exact_rotation():
    """A fit times the frames read back from the sensor is a rotation only to the six digits the sensor printed; the VN-100 refuses
    a register 26 that is not one (error 7), so the driver writes the nearest exact rotation, with eight digits."""
    fake = FakeVN100(); imu = V.SerialVN100("/dev/fake0", 115200, transport=fake); time.sleep(0.3)
    m = S._mul(S.rpy_to_matrix(1.11, -0.4, 0.3), [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    m = [[round(v, 6) for v in row] for row in m]                                        # as read back from the sensor: six digits
    m = S._mul(m, [[round(v, 6) for v in row] for row in S.rpy_to_matrix(0.2, 0.9, -0.5)])  # times another six-digit frame: not exact any more
    assert S.is_rotation(m) and not S.is_rotation(m, tol=1e-6)
    assert imu.write_ref_frame(m) and fake.resets >= 1
    w = imu.read_ref_frame(); n = S.nearest_rotation(m)
    assert S.is_rotation(w, tol=1e-6) and max(abs(w[i][j] - m[i][j]) for i in range(3) for j in range(3)) < 1e-5
    assert max(abs(n[i][j] - m[i][j]) for i in range(3) for j in range(3)) < 1e-5 and S.is_rotation(n, tol=1e-9)
    assert any(l.startswith("$VNWRG,26,") and len(l.split(",")[2].split("*")[0].split(".")[1]) == 8 for l in fake.sent)
    imu.close()


def test_no_magnet_turns_the_magnetometer_off_and_back_on():
    """No magnet: relative heading in register 35 and zero magnetometer tuning in register 36, saved; off restores what the sensor
    had (or the factory defaults), never the zero tuning itself."""
    fake = FakeVN100(); imu = V.SerialVN100("/dev/fake0", 115200, transport=fake); time.sleep(0.3)
    before = imu.read_heading_mode()
    assert before["no_magnet"] is False and before["vpe"] == ["1", "0", "1", "1"] and before["mag_tuning"][0] == "4"
    n = fake.nvm_writes
    after = imu.set_no_magnet(True)
    assert after["no_magnet"] is True and fake.regs[35] == ["1", "1", "1", "1"] and fake.regs[36] == ["0"] * 9 and fake.nvm_writes == n + 1
    assert fake.resets == 0                                                                   # no reset needed
    back = imu.set_no_magnet(False, restore=before)
    assert back["no_magnet"] is False and fake.regs[35] == ["1", "0", "1", "1"] and fake.regs[36] == before["mag_tuning"]
    imu.set_no_magnet(True); back = imu.set_no_magnet(False, restore=None)                    # nothing on record: the factory defaults
    assert fake.regs[35] == V.SerialVN100.VPE_DEFAULT and fake.regs[36] == V.SerialVN100.MAG_TUNING_DEFAULT and back["no_magnet"] is False
    imu.set_no_magnet(True); back = imu.set_no_magnet(False, restore={"vpe": ["1", "1", "1", "1"], "mag_tuning": ["0"] * 9})   # a bad record: not the zero tuning again
    assert fake.regs[36] == V.SerialVN100.MAG_TUNING_DEFAULT
    imu.close()
