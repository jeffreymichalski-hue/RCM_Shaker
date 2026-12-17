"""Unit tests for the codec and a headless end-to-end run against the simulator."""
import struct, time, sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import axon_defs as D
from src.codec import PdoLayout, FxpScale, decode_pdo, encode_pdo, parse_pdo_mapping, fxp_group_for
from src.master import AxonMaster
from test_sim_backend import SimBackend


def test_fxp_groups():
    assert fxp_group_for("actuator__position__fxp_rad") == "fxp_rad"
    assert fxp_group_for("motor__effort__a__fxp") == "motor__effort__a__fxp"
    assert fxp_group_for("gain__actuator_impedance_kp__fxp_nmprad") == "fxp_nmprad"
    assert fxp_group_for("control_word") is None


def test_roundtrip():
    sc = FxpScale(shift=0.0, step=7.85 / 65536)
    raw = sc.encode(1.2345)
    assert abs(sc.decode(raw) - 1.2345) < sc.step
    assert sc.encode(1e9) == 32767 and sc.encode(-1e9) == -32768


def test_layout_sizes():
    assert PdoLayout.from_entries(D.MISO_LAYOUT_DEBUG).size == 120
    assert PdoLayout.from_entries(D.MOSI_LAYOUT_DEBUG).size == 22
    assert PdoLayout.from_entries(D.MISO_LAYOUT_PROD).size == 18
    assert PdoLayout.from_entries(D.MOSI_LAYOUT_PROD).size == 16


def test_pdo_mapping_parse():
    od = {(0x7000, 1): ("cmd__actuator__position__rad", 0x0008), (0x7000, 7): ("control_mode", 0x0006)}
    ents = [(0x7000 << 16) | (1 << 8) | 32, (0x7000 << 16) | (7 << 8) | 16]
    lay = parse_pdo_mapping(ents, od)
    assert lay == [("cmd__actuator__position__rad", 32, "f"), ("control_mode", 16, "u")]


def test_encode_decode_mosi():
    lay = PdoLayout.from_entries(D.MOSI_LAYOUT_DEBUG)
    sc = {"fxp_rad": FxpScale(0, 1e-4), "fxp_radps": FxpScale(0, 1e-3), "fxp_nm": FxpScale(0, 1e-2),
          "fxp_nmprad": FxpScale(8192, 0.3125), "fxp_nmsprad": FxpScale(256, 0.01)}
    b = encode_pdo(lay, {"cmd__actuator__position__rad": 0.5, "control_word": 0x0F, "control_mode": 5,
                         "gain__actuator_impedance_kp__fxp_nmprad": 20.0}, sc)
    assert len(b) == 22 and struct.unpack_from("<f", b, 0)[0] == 0.5
    d = decode_pdo(lay, b, sc)
    assert d["control_word"] == 0x0F and abs(d["gain__actuator_impedance_kp__fxp_nmprad"] - 20.0) < 0.4


def test_sim_enable_and_move():
    logs = []
    m = AxonMaster(SimBackend(), log=logs.append)
    m.open_and_scan(); m.select(0); assert m.start()
    m.limits.position_window_rad = 0.5
    try:
        m.enable()
        for _ in range(200):
            m.kick(); time.sleep(0.01)
            if m.enable_phase == "enabled":
                break
        assert m.enable_phase == "enabled", logs
        p0 = m.telemetry["actuator__position__fxp_rad"]
        m.set_mode(D.MODES["ACTUATOR_IMPEDANCE"]); m.set_targets(kp=40.0, kd=1.0, position_rad=p0 + 0.2)
        for _ in range(150):
            m.kick(); time.sleep(0.01)
        p1 = m.telemetry["actuator__position__fxp_rad"]
        assert abs(p1 - (p0 + 0.2)) < 0.05, (p0, p1)
        # position window clamp: ask for 3 rad away, must be clamped to the 0.5 rad window
        m.set_targets(position_rad=p0 + 3.0)
        for _ in range(200):
            m.kick(); time.sleep(0.01)
        assert m.telemetry["actuator__position__fxp_rad"] < p0 + 0.6
        m.estop()
        time.sleep(0.05)
        assert m.targets.mode == 0 and m.cw == D.CW_QUICK_STOP
    finally:
        m.stop()


def test_gui_imports():
    """Everything gui.py imports from master must exist, even without Tk or pysoem."""
    from src.master import AxonMaster, PysoemBackend, Limits  # noqa: F401
    from test_sim_backend import SimBackend
    assert hasattr(PysoemBackend, "go_op") and hasattr(PysoemBackend, "scan") and hasattr(PysoemBackend, "od_names")


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("ok", name)

# every method the GUI calls on itself must exist (a half-applied patch once left _soft_disable undefined);
# read the source files, no Tk needed
import os as _os, re as _re
_here = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))
_src = "".join(open(_os.path.join(_here, "src", f)).read() for f in ("gui.py", "gui_test.py"))
_called = set(_re.findall(r"self\.(_[a-zA-Z0-9_]+)\(", _src))
_defined = set(_re.findall(r"def (_[a-zA-Z0-9_]+)\(", _src))
_tk_attrs = {"_w", "_root", "_register", "_bind", "_configure", "_options", "_nametowidget", "_report_exception", "_getints", "_getdoubles",
             "_getboolean", "_displayof", "_grid_configure", "_gridconvvalue", "_substitute", "_do", "_windowingsystem", "_loadtk", "_setup",
             "_create", "_getconfigure", "_getconfigure1", "_subst_format", "_subst_format_str", "_tclCommands"}
_missing = sorted(c for c in _called if c not in _defined and c not in _tk_attrs)
assert not _missing, "GUI calls undefined methods: %s" % _missing
print("ok gui methods defined")
