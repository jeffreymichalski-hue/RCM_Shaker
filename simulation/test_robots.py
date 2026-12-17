"""Robot types, their pictures, and the system configurations that go with them: checked headless (no Tk)."""
import json, os, re, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from PIL import Image, ImageChops
from src import robot_icons as RI, robots as R, syscfg as S


def _systems(tmp):
    """A systems folder with a file for each situation; returns the directory."""
    d = os.path.join(tmp, "systems")
    os.makedirs(d)
    cfg = S.SystemConfig.from_discovery([("linear", "PB320"), ("rotary", "RB430")])
    cfg.robot = "torso_arm"; cfg.save(os.path.join(d, "arm_a.json"))
    cfg.robot = "";          cfg.save(os.path.join(d, "Bench_B.json"))
    cfg.robot = "a2_biped";  cfg.save(os.path.join(d, "biped.json"))
    cfg.robot = "from_the_future"; cfg.save(os.path.join(d, "future.json"))
    open(os.path.join(d, "broken.json"), "w").write("{not json")
    open(os.path.join(d, "notes.txt"), "w").write("not a configuration")
    return d


def test_the_five_robot_types():
    assert [(r.id, r.name, r.category) for r in R.ROBOTS] == [
        ("torso_arm", "Torso Arm", "Arm"), ("a2_biped", "A2 Biped", "Walking"), ("a2_5_wheelbase", "A2.5 Wheelbase", "Wheelbase"),
        ("a3", "A3", "Walking"), ("a3_wheelbase", "A3 Wheelbase", "Wheelbase")]
    assert len({r.id for r in R.ROBOTS}) == 5 and all(re.match(r"^[a-z][a-z0-9_]*$", r.id) for r in R.ROBOTS)   # ids go into files: plain and stable
    assert {r.category for r in R.ROBOTS} == set(R.CATEGORIES) and all(r.summary for r in R.ROBOTS)
    assert R.robot("a3").name == "A3" and R.robot("nope") is None and R.robot("") is None
    assert R.robot_name("a2_biped") == "A2 Biped" and R.robot_name("nope") == "nope" and R.robot_name("") == ""


def test_the_photos():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ims = {}
    for r in R.ROBOTS:
        path = os.path.join(here, "images", "robots", r.id + ".png")
        assert os.path.exists(path), path                                    # a photo of every robot type
        im = Image.open(path)
        assert im.mode in ("RGB", "RGBA") and im.size == (RI.PHOTO_W, RI.PHOTO_H), (r.id, im.size)
        rgb = im.convert("RGB"); px = rgb.load()
        assert all(px[x, y] == (255, 255, 255) for x, y in ((0, 0), (299, 0), (0, 419), (299, 419))), r.id   # on a white background
        g = rgb.convert("L")
        assert sum(g.histogram()[:200]) > 8000, r.id                         # a robot in it, not an empty picture
        ims[r.id] = rgb
        assert "label" not in r.id and not Image.open(path).getbbox() is None
    ids = list(ims)
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            assert ImageChops.difference(ims[a], ims[b]).getbbox() is not None, (a, b)      # five different pictures


def test_pictures_carry_the_type_label():
    # the labels (A2, A2.5, A3) are drawn on the picture, not in the file: the robots look alike
    for r in R.ROBOTS:
        im = RI.render(r.id, 150, 210)
        assert im.mode == "RGB" and im.size == (150, 210), r.id
        corner = im.crop((0, 0, 60, 30)).convert("L").getextrema()
        raw = RI._custom(r.id, 150, 210, (255, 255, 255)).crop((0, 0, 60, 30)).convert("L").getextrema()
        if r.tag:
            assert corner[0] < 80 and raw[0] > 200, r.id                     # ink in the corner that is empty in the photo itself
        else:
            assert corner == raw and corner[0] > 200, r.id                    # the torso arm has no label
    assert RI.render("nope", 150, 210).size == (150, 210)
    for rid, tag in (("a2_biped", "A2"), ("a2_5_wheelbase", "A2.5"), ("a3", "A3"), ("a3_wheelbase", "A3")):
        assert R.robot(rid).tag == tag
    big, small = RI.render("a3", 300, 420), RI.render("a3", 75, 105)
    assert big.size == (300, 420) and small.size == (75, 105)


def test_line_art_fallback():
    ims = {r.id: RI.render(r.id, photos=False) for r in R.ROBOTS}
    for rid, im in ims.items():
        assert im.mode == "RGB" and im.size == (RI.W, RI.H), rid
        lo, hi = im.convert("L").getextrema()
        assert lo < 60 and hi == 255, rid                                    # black line art on white
        dark = sum(im.convert("L").histogram()[:128])
        assert 500 < dark < 12000, (rid, dark)
    ids = list(ims)
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            assert ImageChops.difference(ims[a], ims[b]).getbbox() is not None, (a, b)
    tall = RI.render("a2_biped", 150, 210, photos=False)                      # in a portrait box the drawing keeps its proportions and is centered
    ys = [y for y in range(210) if min(tall.getpixel((x, y))[0] for x in range(150)) < 128]
    assert abs(ys[0] - (210 - 1 - ys[-1])) < 30, (ys[0], ys[-1])
    assert RI.render("a3", 110, 88, photos=False).size == (110, 88) and RI.render("unknown", photos=False).size == (RI.W, RI.H)
    assert ImageChops.difference(RI.render("a3", bg=(0, 0, 0), ink=(255, 255, 255), photos=False), RI.render("a3", photos=False)).getbbox() is not None
    tmp = tempfile.mkdtemp()                                                   # a photo file is used when there is one, and only then
    os.makedirs(os.path.join(tmp, "images", "robots"))
    Image.new("RGBA", (40, 20), (200, 30, 30, 255)).save(os.path.join(tmp, "images", "robots", "a3.png"))
    pic = RI._custom("a3", 100, 80, (255, 255, 255), root=tmp)
    assert pic.size == (100, 80) and pic.getpixel((50, 40)) == (200, 30, 30) and pic.getpixel((2, 2)) == (255, 255, 255)
    assert RI._custom("a2_biped", 100, 80, (255, 255, 255), root=tmp) is None


def test_listing_the_systems_folder():
    tmp = tempfile.mkdtemp()
    d = _systems(tmp)
    cs = R.list_configs(d)
    assert [c.file for c in cs] == ["arm_a.json", "Bench_B.json", "biped.json", "broken.json", "future.json"]    # by name, ignoring case; .txt ignored
    by = {c.name: c for c in cs}
    assert by["arm_a"].robot == "torso_arm" and by["arm_a"].motors == 2 and by["arm_a"].valid
    assert by["Bench_B"].robot == "" and not by["broken"].valid and by["broken"].error and by["broken"].motors == 0
    assert [c.name for c in R.configs_for("torso_arm", d)] == ["arm_a"] and R.configs_for("a3", d) == []
    assert [c.name for c in R.unassigned(d)] == ["Bench_B", "future"]                                          # no robot, or one this version does not know
    assert R.counts(d) == {"torso_arm": 1, "a2_biped": 1, "a2_5_wheelbase": 0, "a3": 0, "a3_wheelbase": 0, "": 2}
    assert R.list_configs(os.path.join(tmp, "missing")) == []


def test_the_robot_is_identified_from_the_motors_found():
    tmp = tempfile.mkdtemp()
    d = os.path.join(tmp, "systems"); os.makedirs(d)
    arm = [("linear", "PB320"), ("linear", "PB320"), ("rotary", "RB430")]
    def save(name, found, robot=""):
        cfg = S.SystemConfig.from_discovery(found); cfg.robot = robot; cfg.save(os.path.join(d, name))
    save("arm_v1.json", arm, "torso_arm")
    save("arm_v2.json", arm, "torso_arm")                                         # another version of the same robot
    save("arm_other_make.json", arm)                                              # a file for it that no robot type owns
    save("bench_rotary.json", [("rotary", "RB430")], "a2_biped")
    save("two_linear.json", [("linear", "PB320"), ("linear", "PB320")])
    save("rb150.json", [("rotary", "RB150")])
    open(os.path.join(d, "broken.json"), "w").write("{")
    names = lambda found: sorted(c.name for c in R.matching_configs(found, d))
    assert names(arm) == ["arm_other_make", "arm_v1", "arm_v2"]                    # several versions or makes fit: the page asks which
    assert names([("rotary", "RB430")]) == ["bench_rotary"]                        # exactly one: the robot is identified
    assert names([("linear", "PB320"), ("linear", "PB320")]) == ["two_linear"]
    assert names([("rotary", "RB150")]) == ["rb150"] and names([("rotary", "RB999")]) == []     # none fits: nothing is guessed
    assert names([("rotary", "RB430"), ("linear", "PB320"), ("linear", "PB320")]) == []        # the same motors in another order do not fit (the order is the numbering)
    assert names([]) == [] and R.matching_configs(arm, os.path.join(tmp, "missing")) == []
    assert all(c.robot == "torso_arm" for c in R.matching_configs(arm, d) if c.name != "arm_other_make")


def test_tagging_a_file():
    tmp = tempfile.mkdtemp()
    d = _systems(tmp)
    path = os.path.join(d, "Bench_B.json")
    before = json.load(open(path))
    R.tag_file(path, "a3_wheelbase")
    after = json.load(open(path))
    assert after["robot"] == "a3_wheelbase" and list(after)[:2] == ["version", "robot"]            # right after the version
    assert {k: v for k, v in after.items() if k != "robot"} == before                               # nothing else touched
    assert S.SystemConfig.load(path).robot == "a3_wheelbase"
    R.tag_file(path, "a3")
    assert json.load(open(path))["robot"] == "a3"
    R.tag_file(path, "")
    assert "robot" not in json.load(open(path)) and json.load(open(path)) == before
    assert not [f for f in os.listdir(d) if f.endswith(".tmp")]
    for bad in ("nope",):
        try:
            R.tag_file(path, bad)
            assert False
        except ValueError:
            pass
    open(os.path.join(d, "list.json"), "w").write("[1, 2]")
    try:
        R.tag_file(os.path.join(d, "list.json"), "a3")
        assert False
    except ValueError:
        pass
    old = open(os.path.join(d, "broken.json")).read()
    try:
        R.tag_file(os.path.join(d, "broken.json"), "a3")
        assert False
    except ValueError:
        pass                                                                                         # an unreadable file is left as it was
    assert open(os.path.join(d, "broken.json")).read() == old


def test_the_robot_travels_with_the_system_configuration():
    tmp = tempfile.mkdtemp()
    cfg = S.SystemConfig.from_discovery([("linear", "PB320")])
    p = os.path.join(tmp, "x.json")
    cfg.save(p)
    assert "robot" not in json.load(open(p))                                   # an unassigned configuration is written as it always was
    cfg.robot = "a2_5_wheelbase"; cfg.save(p)
    assert json.load(open(p))["robot"] == "a2_5_wheelbase"
    other = S.SystemConfig.load(p)
    assert other.robot == "a2_5_wheelbase"
    mine = S.SystemConfig.from_discovery([("linear", "PB320")])
    assert mine.robot == ""
    mine.adopt(other)
    assert mine.robot == "a2_5_wheelbase"                                      # loading a configuration makes its robot the current one
    # the shipped bench file may or may not be assigned to a robot (Assign file does that on the bench); when it is, the tag names a known robot
    path = os.path.join(os.path.dirname(__file__), "..", "systems", "arm_rcm.json")
    if os.path.exists(path):
        old = json.loads(open(path).read())
        assert old.get("robot", "") in ("",) + tuple(r.id for r in R.ROBOTS), old.get("robot")


def test_the_robots_page_is_wired_in_source():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    gui = open(os.path.join(here, "src", "gui.py")).read()
    gp = open(os.path.join(here, "src", "gui_robots.py")).read()
    assert '"9  Robots"' in gui and "self._p_robots()]" in gui and "def _p_robots(self):" in gui
    assert 'self.page_widgets[CP.PAGE["robots"]] = self.robots_frame' in gui and "robot: %s" in gui
    assert 'outer, f = self._scroll_panel("9  Robots")' in gui and "def auto_select_motors(self):" in gui                 # the page scrolls; the app can select the motors
    for need in ("def _build_names_box(self, parent):", "self._build_names_box(self.robots_frame.names_host)", "self._build_select_content(self.robots_frame.select_host)", "def _after_connect(self):", "lambda: self._open(auto=False)",
                 "self._auto_after_connect = auto", "rf.auto_setup()", "self._apply_motor_names()                        # the name boxes are taken at save time"):
        assert need in gui, need
    assert gui.index("def _build_names_box") > gui.index("def _p_interface") and "self.names_box = ttk.LabelFrame(f," not in gui         # no longer built on the Connection page
    for need in ("def auto_setup(self):", "def _load_file(self):", "def _apply_config(self, c, r, confirm=True):", "R.matching_configs(found)", "self.names_host = tk.Frame(self.detail, bg=T.FIELD)", "self.select_host = ttk.Frame(self)",
                 "Assign file ...", "Unassign selected", "self.app.auto_select_motors()", "def _toggle_auto(self):", "2   CHOOSE ITS SYSTEM CONFIGURATION", "1   CHOOSE THE ROBOT",
                 "self.app._try_load_syscfg(c.path)", "self.app._save_syscfg_as()", "R.tag_file(c.path, r.id)", "R.list_configs()"):
        assert need in gp, need
    called = set(re.findall(r"self\.(_[a-zA-Z0-9_]+)\(", gp))
    defined = set(re.findall(r"def (_[a-zA-Z0-9_]+)\(", gp))
    tk_attrs = {"_w", "_root", "_register", "_bind", "_configure", "_options", "_nametowidget", "_report_exception"}
    assert not (called - defined - tk_attrs), sorted(called - defined - tk_attrs)


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
