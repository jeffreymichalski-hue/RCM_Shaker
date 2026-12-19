"""What this build ships and how it is brought over from AxonDrive: the one configuration, the one test, and only that test's moves."""
import json
import os

from src import shaker as SH
from src import ports as PT
from src import launcher as L
from src import config_pages as CP

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PRODUCTION_FILE, PRODUCTION_ID = "a2_rcm_production.json", "a2_rcm_production"
DATA = os.path.join(ROOT, "simulation", "test_data")              # AxonDrive's moves, tests and systems, as the unit tests use them


def _json(*parts):
    with open(os.path.join(*parts)) as f:
        return json.load(f)


def test_the_project_ships_one_configuration_one_test_and_only_its_moves():
    assert os.listdir(os.path.join(ROOT, "systems")) == [SH.CONFIG_FILE]
    assert sorted(os.listdir(os.path.join(ROOT, "tests"))) == sorted([SH.TEST_FILE, PRODUCTION_FILE])      # the test brought over, and the production test built on it
    test, prod = _json(ROOT, "tests", SH.TEST_FILE), _json(ROOT, "tests", PRODUCTION_FILE)
    assert sorted(os.listdir(os.path.join(ROOT, "moves"))) == sorted(m + ".json" for m in set(SH.moves_of(test)) | set(SH.moves_of(prod)))
    assert SH.moves_of(test) == ["mL_R002", "mL_R003", "mR_R002"]
    assert sorted(SH.moves_of(prod)) == ["mL_R003", "mL_R005", "mL_R006", "mR_R005", "mR_R006"]


def test_the_test_is_axondrives_with_its_new_name_and_configuration():
    src, test = _json(DATA, "tests", SH.SOURCE_TEST), _json(ROOT, "tests", SH.TEST_FILE)
    assert test["test_id"] == SH.TEST_ID
    system = [s for s in test["steps"] if s.get("op") == "system"]
    assert len(system) == 1 and system[0]["params"] == {"config": SH.CONFIG_FILE}
    assert test["monitor"] == src["monitor"] and test["dut"] == src["dut"]
    assert len(test["criteria"]) == len(src["criteria"])
    for mine, theirs in zip(test["criteria"], src["criteria"]):                                     # the same checks, each limit relaxed 20%
        assert {k: v for k, v in mine.items() if k != "min"} == {k: v for k, v in theirs.items() if k != "min"}
        assert abs(mine["min"] - 0.8 * theirs["min"]) < 1e-9
    mine = [(s["op"], s["node"], s["move_id"], s["duration_s"]) for s in test["steps"]]
    assert [m for m in mine if m[0] != "dwell"] == [(s["op"], s["node"], s["move_id"], s["duration_s"]) for s in src["steps"]]      # AxonDrive's steps ...
    assert [m for m in mine if m[0] == "dwell"] == [("dwell", 2, "", 3.0), ("dwell", 1, "", 3.0)]                                  # ... plus the 3 s settle before each enable
    assert SH.SOURCE_CONFIG not in json.dumps(test)


def test_the_configuration_is_axondrives_plus_the_ports_section():
    src, cfg = _json(DATA, "systems", SH.SOURCE_CONFIG), _json(ROOT, "systems", SH.CONFIG_FILE)
    ports = cfg.pop("ports")
    assert cfg["lidars"]["livox"].pop("host_ip") == "192.168.1.50" and src["lidars"]["livox"].pop("host_ip") == ""        # the Livox is on its own USB NIC on this rig
    assert cfg == src
    assert ports == {"mode": "auto", "motors": {"MR_003": "", "ML_001": "", "ML_002": ""}}                             # shipped on detection: no computer's port names
    section, motors = PT.read(os.path.join(ROOT, "systems", SH.CONFIG_FILE))
    assert motors == [("MR_003", "rotary"), ("ML_001", "linear"), ("ML_002", "linear")]


def test_the_shipped_test_loads_with_the_shipped_moves_and_configuration(monkeypatch):
    from src import motion, testplan
    from src.syscfg import SystemConfig
    monkeypatch.setattr(motion, "project_dir", lambda: ROOT); monkeypatch.setattr(testplan, "project_dir", lambda: ROOT)
    monkeypatch.chdir(ROOT)
    tests, moves = testplan.Test.load_all(), motion.Move.load_all()
    assert sorted(tests) == sorted([SH.TEST_ID, PRODUCTION_ID])                           # the Test page lists exactly these two
    assert sorted(moves) == ["mL_R002", "mL_R003", "mL_R005", "mL_R006", "mR_R002", "mR_R005", "mR_R006"]
    assert all(s.move_id in moves for t in tests.values() for s in t.steps if s.move_id)
    prod = tests[PRODUCTION_ID]
    assert not any("lidar" in s.op for s in prod.steps)                                   # the production test leaves the Livox out
    lin = [s for s in prod.steps if s.move_id in ("mL_R005", "mL_R006")]; rot = [s for s in prod.steps if s.move_id in ("mR_R005", "mR_R006")]
    assert [s.move_id for s in lin[:2]] == ["mL_R005", "mL_R006"] and [s.move_id for s in rot[:2]] == ["mR_R005", "mR_R006"]      # square waves from step moves, + then -
    assert all(s.op == "coupled_move" for s in lin) and all(s.op == "move" for s in rot)
    assert len(lin) % 2 == 0 and len(rot) % 2 == 0                                         # each list ends back on the - side, a whole number of cycles
    cfg = SystemConfig.load(os.path.join("systems", SH.CONFIG_FILE))
    assert [m.id for m in cfg.motors] == ["MR_003", "ML_001", "ML_002"] and cfg.ports["mode"] == "auto"
    assert motion.context_of_config(cfg.path) == SH.CONTEXT


def test_an_import_copies_renames_and_keeps_this_computers_ports(tmp_path):
    here = str(tmp_path)
    lines = []
    done = SH.import_from(DATA, here, log=lines.append)
    assert sorted(os.path.relpath(p, here) for p in done) == ["moves/mL_R002.json", "moves/mL_R003.json", "moves/mR_R002.json",
                                                              "systems/" + SH.CONFIG_FILE, "tests/" + SH.TEST_FILE]
    path = os.path.join(here, "systems", SH.CONFIG_FILE)
    PT.write(path, {"mode": "manual", "motors": {"MR_003": "eth0", "ML_001": "eth1", "ML_002": "eth2"}})
    open(os.path.join(here, "moves", "mL_R999.json"), "w").write("{}")
    SH.import_from(DATA, here, log=lines.append)                                         # again, after AxonDrive changed
    assert _json(path)["ports"]["motors"] == {"MR_003": "eth0", "ML_001": "eth1", "ML_002": "eth2"}
    assert not os.path.exists(os.path.join(here, "moves", "mL_R999.json")) and any("mL_R999" in l for l in lines)


def test_an_import_from_the_wrong_folder_changes_nothing(tmp_path):
    here = tmp_path / "here"; here.mkdir()
    try:
        SH.import_from(str(tmp_path / "nowhere"), str(here), log=lambda *_: None)
        assert False, "should have refused"
    except FileNotFoundError as e:
        assert "AxonDrive checkout" in str(e)
    assert os.listdir(str(here)) == []


def test_the_menu_is_test_monitor_settings_help_close():
    assert [k for k, _ in L.MENU_ITEMS] == ["test", "monitor", "settings", "help", "close"]
    shown = [i.id for i in CP.visible(False)]
    assert "test" in shown and "monitor" in shown and "sensors" in shown
    for gone in ("connect", "robots", "motors", "moves", "parameters", "firmware", "failsafes"):
        assert gone not in shown
    assert not CP.allowed(CP.PAGE["connect"], False) and CP.allowed(CP.PAGE["lidars"], False)


def test_the_application_has_no_simulation_mode():
    from src import master
    import src
    master_file = open(os.path.join(ROOT, "src", "master.py")).read()
    assert "class SimBackend" not in master_file
    for name in ("sensors.py", "livox.py"):
        text = open(os.path.join(ROOT, "src", name)).read()
        assert "class SimImu" not in text and "class SimMid360" not in text
    gui = open(os.path.join(ROOT, "src", "gui.py")).read()
    assert '"--sim"' not in gui and "simulate=False" in gui
    assert src.__version__ == master.__version__ and src.BASED_ON.startswith("AxonDrive ")


def test_the_lidars_address_is_known_before_any_configuration_is_loaded(monkeypatch, tmp_path):
    """0.1.5: the test's lidar_connect step runs before its system step. Run without pressing Connect first, no configuration was
    loaded yet and the step asked the built-in default address, 192.168.1.3: "the lidar did not answer"."""
    import types
    from src import livox as LX, motion
    from src.syscfg import SystemConfig
    monkeypatch.setattr(motion, "settings_path", lambda: str(tmp_path / "s.json"))
    blank = SystemConfig.from_discovery([])
    monkeypatch.chdir(tmp_path)                                                   # no systems/ here: the built-in default stands
    assert LX.LivoxManager(types.SimpleNamespace(syscfg=blank, log=lambda m: None)).settings()["lidar_ip"] == LX.DEFAULTS["lidar_ip"] == "192.168.1.3"
    monkeypatch.chdir(ROOT)                                                       # the program's folder: its one configuration is read
    st = LX.LivoxManager(types.SimpleNamespace(syscfg=blank, log=lambda m: None)).settings()
    assert st["lidar_ip"] == "192.168.1.175" and st["extrinsic"] == [135.0, 0.0, 180.0, 0.0, 1000.0, -100.0]
    loaded = SystemConfig.load(os.path.join("systems", SH.CONFIG_FILE)); loaded.lidars["livox"]["lidar_ip"] = "192.168.1.180"
    assert LX.LivoxManager(types.SimpleNamespace(syscfg=loaded, log=lambda m: None)).settings()["lidar_ip"] == "192.168.1.180"   # a loaded configuration still decides
