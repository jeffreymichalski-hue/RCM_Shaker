"""Parameter manager: the registry, the rules and the persistence, checked headless (no Tk)."""
import ast, contextlib, dataclasses, json, math, os, re, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import params as P, syscfg as S, motion as M, master as MA

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@contextlib.contextmanager
def system():
    """Two motors (a linear and a rotary), a system file name in a temp directory, settings kept in the temp directory too."""
    tmp = tempfile.mkdtemp()
    old = M.settings_path
    M.settings_path = lambda: os.path.join(tmp, "a2_rcm_shaker_settings.json")
    try:
        cfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")])
        cfg.path = os.path.join(tmp, "bench.json")
        yield cfg, P.ParamManager(lambda: cfg), tmp
    finally:
        M.settings_path = old


def close(a, b, tol=1e-9):
    return abs(a - b) <= tol * max(1.0, abs(a), abs(b))


def test_registry_is_sound():
    assert P.check_registry() == []
    assert len(P.PARAMS) >= 25 and len({d.name for d in P.PARAMS}) == len(P.PARAMS)
    m = P.ParamManager(lambda: S.SystemConfig())
    assert m.groups() == [g for g in P.GROUP_ORDER if g in {d.group for d in P.PARAMS}]
    for g in m.groups():
        assert m.defs(group=g), g


def test_registry_matches_the_code_it_describes():
    limits = {d.key for d in P.PARAMS if d.store == "limits"}
    assert limits == {f.name for f in dataclasses.fields(MA.Limits)}                          # every Limits field is a parameter
    assert {d.key for d in P.PARAMS if d.store == "home"} == set(S.HOME_DEFAULTS["rotary"]) == set(S.HOME_DEFAULTS["linear"])
    assert {d.key for d in P.PARAMS if d.store == "manual"} == set(S.MANUAL_DEFAULTS["rotary"])
    for d in P.PARAMS:
        if d.store == "home":
            for t in ("rotary", "linear"):
                assert close(d.default_for(t), S.HOME_DEFAULTS[t][d.key]), (d.name, t)
        if d.store == "manual":
            for t in ("rotary", "linear"):
                assert close(d.default_for(t), S.MANUAL_DEFAULTS[t][d.key]), (d.name, t)
        if d.store == "gains":
            for t in ("rotary", "linear"):
                assert close(d.default_for(t), S.GAIN_DEFAULTS[t][d.key]), (d.name, t)
        if d.store == "constant":
            assert close(d.default, getattr(MA, d.key)), d.name


def test_limit_defaults_equal_the_limits_page():
    """The Limits page has its defaults written in gui.py (LIMIT_ROWS); the registry must say the same."""
    tree = ast.parse(open(os.path.join(HERE, "src", "gui.py")).read())
    rows = None
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Attribute) and t.attr == "LIMIT_ROWS" for t in node.targets):
            rows = eval(compile(ast.Expression(node.value), "<LIMIT_ROWS>", "eval"), {"math": math})
    assert rows and len(rows) == 8
    by_key = {d.key: d for d in P.PARAMS if d.store == "limits"}
    for key, _lr, _ll, d_r, d_l, _conv in rows:
        assert close(by_key[key].default_for("rotary"), d_r), key
        assert close(by_key[key].default_for("linear"), d_l), key


def test_values_default_and_display_units():
    with system() as (cfg, m, _):
        assert close(m.value("LIM_MAX_VEL", 1), 60.0) and close(m.value("LIM_MAX_VEL", 0), 60.0)       # deg/s and mm/s
        assert close(m.value("LIM_POS_WINDOW", 1), math.degrees(6.5)) and close(m.value("LIM_POS_WINDOW", 0), 200.0)
        assert m.value("LIM_MAX_KP", 0) == 50000.0 and m.value("LIM_MAX_KP", 1) == 200.0              # per motor type
        assert m.value("HOME_FAST", 0) == 40.0 and m.value("HOME_FAST", 1) == 30.0
        assert "APP_THEME" not in P.DEFS and "Application" not in P.GROUP_ORDER and "Application" not in P.CATEGORIES     # units, mode and theme are settings, not parameters
        assert m.value("SAF_WKC_MISS") == 40 and m.value("SAF_DEADMAN_S") == 0.5


def test_set_converts_to_storage_and_fills_the_whole_limits_dictionary():
    with system() as (cfg, m, _):
        assert not cfg.motors[0].limits
        ok, msg = m.set("LIM_MAX_VEL", "30", 0)                          # linear: mm/s in, m/s stored
        assert ok and close(cfg.motors[0].limits["max_velocity_radps"], 0.030), msg
        lim = cfg.motors[0].limits
        assert set(lim) == {f.name for f in dataclasses.fields(MA.Limits)}                        # all eight keys, not just the one
        assert lim["max_kp"] == 50000.0 and lim["max_spring_nm"] == 200.0                          # the LINEAR defaults for the others
        built = MA.Limits(**lim)
        assert built.max_kp == 50000.0 and close(built.max_velocity_radps, 0.030)
        ok, _ = m.set("LIM_MAX_VEL", "90", 1)                            # rotary: deg/s in, rad/s stored
        assert ok and close(cfg.motors[1].limits["max_velocity_radps"], math.radians(90.0))
        assert cfg.dirty


def test_validation():
    with system() as (cfg, m, _):
        assert m.validate("LIM_MAX_VEL", "abc", 1) == (False, "LIM_MAX_VEL needs a number")
        assert not m.validate("LIM_MAX_VEL", "nan", 1)[0] and not m.validate("LIM_MAX_VEL", "inf", 1)[0]
        ok, msg = m.validate("LIM_MAX_VEL", "99999", 1)
        assert not ok and "at most 720 deg/s" in msg
        ok, msg = m.validate("LIM_MAX_VEL", "-1", 0)
        assert not ok and "at least 0 mm/s" in msg
        assert m.validate("LIM_MAX_VEL", "720", 1) == (True, 720.0)
        assert m.validate("HOLD_ON_ENABLE", "No", 0) == (True, False) and m.validate("HOLD_ON_ENABLE", "on", 0) == (True, True)
        assert not m.validate("HOLD_ON_ENABLE", "maybe", 0)[0]
        assert not m.validate("SAF_WKC_MISS", "10")[0]                                           # fixed in the code
        assert m.set("LIM_MAX_VEL", "abc", 1)[0] is False and not cfg.motors[1].limits           # a refused value changes nothing


def test_every_motor_parameter_round_trips():
    with system() as (cfg, m, _):
        for i in (0, 1):
            for d in m.defs(scope=P.SCOPE_MOTOR):
                before = m.value(d.name, i)
                assert m.set(d.name, before if d.ptype != "bool" else ("on" if before else "off"), i)[0], d.name
                assert (close(m.value(d.name, i), before) if isinstance(before, float) else m.value(d.name, i) == before), d.name


def test_travel_gains_and_hold():
    with system() as (cfg, m, _):
        assert m.value("TRV_WORKING", 0) == 0.0 and not m.is_set("TRV_WORKING", 0)
        assert m.set("TRV_WORKING", "74", 0)[0]
        assert cfg.motors[0].travel["working"] == 74.0 and m.value("TRV_WORKING", 0) == 74.0               # travel is stored in mm, as the Limits page keeps it
        assert m.set("TRV_WORKING", "0", 0)[0] and "working" not in cfg.motors[0].travel                    # 0 = no override
        kd = cfg.motors[1].mode_gains["5"]["kd"]
        assert m.set("GAIN_KP", "180", 1)[0] and cfg.motors[1].mode_gains["5"] == {"kp": 180.0, "kd": kd}
        assert m.set("HOLD_ON_ENABLE", "off", 1)[0] and cfg.motors[1].hold_on_enable is False


def test_state_default_changed_unsaved():
    with system() as (cfg, m, tmp):
        assert m.state("LIM_MAX_VEL", 1) == "default"
        m.set("LIM_MAX_VEL", "90", 1)
        assert m.state("LIM_MAX_VEL", 1) == "unsaved" and close(m.saved("LIM_MAX_VEL", 1), 60.0)     # no file yet: saved = default
        cfg.save()
        assert m.state("LIM_MAX_VEL", 1) == "changed" and close(m.saved("LIM_MAX_VEL", 1), 90.0)
        m.reset("LIM_MAX_VEL", 1)
        assert close(m.value("LIM_MAX_VEL", 1), 60.0) and m.state("LIM_MAX_VEL", 1) == "unsaved"     # differs from the file until it is saved
        cfg.save()
        assert m.state("LIM_MAX_VEL", 1) == "default"
        assert m.state("SAF_WKC_MISS") == "fixed"


def test_fixed_master_parameters_cannot_be_changed():
    with system() as (cfg, m, tmp):
        assert not m.reset("SAF_DEADMAN_S")[0] and not m.set("SAF_DEADMAN_S", "1")[0]
        assert m.state("SAF_DEADMAN_S") == "fixed" and [r.name for r in m.rows(None)] == [d.name for d in P.PARAMS if d.scope == P.SCOPE_APP]
        assert not os.path.exists(os.path.join(tmp, "a2_rcm_shaker_settings.json"))                          # nothing was written as a "setting"

        text = m.describe("HOME_FF", 0)
        assert text.startswith("HOME_FF") and "Range: -4500 to 4500 N" in text and "Default: 0 N" in text and "Applies:" in text


def test_export_and_import_round_trip():
    with system() as (cfg, m, tmp):
        m.set("LIM_MAX_VEL", "45", 1); m.set("HOME_FF", "135", 0)
        path = os.path.join(tmp, "out", "p.json")
        n = m.export_json(path)
        data = json.load(open(path))
        assert n == len([d for d in P.PARAMS if d.scope == P.SCOPE_APP]) + 25 + 25 and data["axondrive_params"] == 1 and set(data["motors"]) == {"ML_001", "MR_002"}
        assert data["motors"]["MR_002"]["params"]["LIM_MAX_VEL"] == {"value": 45.0, "units": "deg/s", "default": data["motors"]["MR_002"]["params"]["LIM_MAX_VEL"]["default"]}
        m.reset_all(0); m.reset_all(1); m.reset_all(None)
        assert close(m.value("LIM_MAX_VEL", 1), 60.0)
        applied, problems = m.import_json(path)
        assert problems == [] and applied >= 2
        assert close(m.value("LIM_MAX_VEL", 1), 45.0) and m.value("HOME_FF", 0) == 135.0
        data["motors"]["MR_002"]["params"]["LIM_MAX_VEL"] = {"value": 30.0, "units": "rad/s"}           # wrong units
        data["motors"]["ML_999"] = {"params": {}}
        data["motors"]["ML_001"]["params"]["NOT_A_PARAM"] = {"value": 1}
        json.dump(data, open(path, "w"))
        applied, problems = m.import_json(path)
        assert applied == 0 and len(problems) == 3 and any("rad/s" in p for p in problems) and any("ML_999" in p for p in problems)
        open(path, "w").write('{"hello": 1}')
        try:
            m.import_json(path)
            assert False, "a foreign file must be refused"
        except ValueError:
            pass


def test_save_and_revert():
    with system() as (cfg, m, tmp):
        keep, cfg.path = cfg.path, ""
        try:
            m.save()
            assert False
        except ValueError:
            pass                                                                              # no file yet: the application asks for a name
        cfg.path = keep
        m.set("HOME_SLOW", "6", 0)
        assert m.save() == cfg.path and os.path.exists(cfg.path) and not cfg.dirty
        m.set("HOME_SLOW", "7", 0)
        seen = []
        m.add_listener(lambda n, mo: seen.append(n))
        assert m.revert() == 2 and m.value("HOME_SLOW", 0) == 6.0 and seen == ["*"]
        assert S.SystemConfig.load(cfg.path).motors[0].home["slow"] == 6.0


def test_the_parameters_page_is_wired_in_source():
    gui = open(os.path.join(HERE, "src", "gui.py")).read()
    gt = open(os.path.join(HERE, "src", "gui_test.py")).read()
    gp = open(os.path.join(HERE, "src", "gui_params.py")).read()
    assert '"8  Parameters"' in gui and "self._p_parameters(), self._p_robots()]" in gui and "def param_changed(self, motor=None):" in gui
    assert "self._activate_motor(mo)" in gui                                                    # a change reloads the active motor's pages
    assert "self.sidebar.set_mode(dev)" in gt and "self.step not in (5, 6)" in gt                   # user mode: the sidebar lists Test and Monitor only
    called = set(re.findall(r"self\.(_[a-zA-Z0-9_]+)\(", gp))
    defined = set(re.findall(r"def (_[a-zA-Z0-9_]+)\(", gp))
    tk_attrs = {"_w", "_root", "_register", "_bind", "_configure", "_options", "_nametowidget", "_report_exception"}
    assert not (called - defined - tk_attrs), sorted(called - defined - tk_attrs)
    for need in ("self.app._save_syscfg()", "self.app.param_changed(motor)", "self.mgr.import_json(p)", "self.mgr.export_json(p)"):
        assert need in gp, need


def test_change_journal_records_who_what_old_new():
    with system() as (cfg, m, tmp):
        jp = os.path.join(tmp, "changelog", "j.jsonl"); m.journal_path = jp
        cfg.robot = "torso_arm"
        assert m.set("LIM_MAX_VEL", "45", 1)[0] and m.set("LIM_MAX_VEL", "45", 1)[0]                       # the same value twice: one entry
        assert len(m.journal) == 1
        c = m.journal[0]
        assert (c.name, c.motor, c.new, c.source, c.robot, c.units) == ("LIM_MAX_VEL", cfg.motors[1].id, 45.0, "ui", "torso_arm", "deg/s") and close(c.old, 60.0)
        assert c.ts and c.who and "LIM_MAX_VEL" in c.line()
        m.reset("LIM_MAX_VEL", 1)
        assert m.journal[-1].source == "reset" and close(m.journal[-1].new, 60.0)
        rows = [json.loads(l) for l in open(jp)]
        assert [r["source"] for r in rows] == ["ui", "reset"] and rows[0]["name"] == "LIM_MAX_VEL"          # on disk too: survives a restart
        assert not m.set("LIM_MAX_VEL", "abc", 1)[0] and len(m.journal) == 2                                # a refused value is not a change
        cfg.path = os.path.join(tmp, "bench.json"); m.set("HOME_FF", "135", 0); m.save(); m.set("HOME_FF", "10", 0)
        n = len(m.journal); m.revert()
        assert m.journal[-1].source == "revert" and m.journal[-1].name == "HOME_FF" and m.journal[-1].new == 135.0 and len(m.journal) == n + 1
        m.journal_path = os.path.join(tmp, "no_such_dir_x", "\0bad")                                       # an unwritable journal never blocks a change
        assert m.set("HOME_FF", "20", 0)[0]


def test_summary_counts_unsaved_and_changed():
    with system() as (cfg, m, tmp):
        assert m.summary() == {"unsaved": 0, "changed": 0}
        m.set("LIM_MAX_VEL", "45", 1); m.set("HOME_FF", "135", 0)
        assert m.summary() == {"unsaved": 2, "changed": 0}
        m.save()
        assert m.summary() == {"unsaved": 0, "changed": 2}                                                  # saved, still different from the default
        m.reset_all(0); m.reset_all(1)
        assert m.summary()["changed"] == 0 and m.summary()["unsaved"] == 2                                  # back to default but not yet saved over the file


def test_diff_configs_lists_what_a_load_would_change():
    with system() as (cfg, m, tmp):
        other = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")])
        other.path = os.path.join(tmp, "other.json")
        po = P.ParamManager(lambda: other)
        po.set("LIM_MAX_VEL", "30", 1); po.set("HOME_FF", "99", 0)
        diffs, same, here, there = P.diff_configs(cfg, other)
        assert {(d.motor, d.name) for d in diffs} == {(cfg.motors[1].id, "LIM_MAX_VEL"), (cfg.motors[0].id, "HOME_FF")} and same > 40 and not here and not there
        d = [x for x in diffs if x.name == "LIM_MAX_VEL"][0]
        assert close(d.mine, 60.0) and close(d.theirs, 30.0) and d.units == "deg/s"
        third = S.SystemConfig.from_discovery([("linear", "PB320")])
        diffs, same, here, there = P.diff_configs(cfg, third)
        assert here == [cfg.motors[1].id] and there == []                                                    # a motor the file lacks: said, not guessed
        assert P.diff_configs(cfg, cfg)[0] == []


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
