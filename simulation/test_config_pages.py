"""The Configure sidebar: its items, pages, sections, search and icons, checked headless (no Tk)."""
import os, re, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from PIL import ImageChops
from src import config_icons as CI, config_pages as CP, helpsys, params as P

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ORDER = ["Overview", "Connection", "Robots", "Motors", "Moves", "FRU-Joints", "Sensors", "Lidars", "IMUs", "VN-100", "Livox Mid-360 IMU", "Battery", "Collision", "Failsafes",
         "Failure Injection", "Drive Modes", "Joystick", "Radio", "Return & Dock", "Parameters", "Firmware", "Test", "Monitor"]
TOP = [n for n in ORDER if n not in ("Lidars", "IMUs", "VN-100", "Livox Mid-360 IMU")]       # the items that are not listed under another


def test_the_sidebar_is_the_requested_list_in_order():
    assert [i.label for i in CP.ITEMS] == ORDER
    assert [i.label for i in CP.ITEMS if not i.below] == ORDER[:19]                    # QGroundControl's list, with Connect and Select under Robots ...
    assert [i.label for i in CP.ITEMS if not i.parent] == TOP and [i.label for i in CP.ITEMS if not i.parent and not i.below] == TOP[:15]
    assert [i.label for i in CP.ITEMS if i.below] == ["Parameters", "Firmware", "Test", "Monitor"]    # ... a divider, then these
    assert ORDER.index("Connection") == ORDER.index("Robots") - 1                      # Connection is directly above Robots
    assert ORDER.index("Motors") > ORDER.index("Robots") and ORDER.index("Moves") == ORDER.index("Motors") + 1 and ORDER.index("FRU-Joints") == ORDER.index("Moves") + 1      # Motors, Moves, Joint below Robots
    labels = {i.label for i in CP.ITEMS}
    assert not labels & {"Flight Modes", "ESC", "Airframe", "Ports", "Connect"}        # Drive Modes and Robots replace two; Connection replaces Ports; ESC is not used
    assert [i.label for i in CP.visible(False)] == ["Sensors", "Lidars", "IMUs", "VN-100", "Livox Mid-360 IMU", "Test", "Monitor"]      # A2_RCM_Shaker: all it shows
    assert len(CP.visible(True)) == 23


def test_pages_are_numbered_and_every_item_opens_one():
    assert sorted(CP.PAGE.values()) == list(range(CP.PAGE_COUNT)) == list(range(22))
    assert [CP.PAGE[k] for k in ("connect", "select", "limits", "enable", "move", "test", "monitor", "parameters", "robots")] == list(range(9))   # the old pages keep their numbers
    ids = [i.id for i in CP.ITEMS]
    assert len(set(ids)) == len(ids) and all(i.page in CP.PAGE.values() for i in CP.ITEMS) and all(i.subtitle for i in CP.ITEMS)
    for page in range(CP.PAGE_COUNT):
        assert CP.item_for_page(page) is not None, page                                  # every page belongs to an item
    assert CP.MOTOR_TABS == []                                                                       # Motors and Moves are separate items
    assert [CP.item_for_page(p).id for p in range(9)] == ["connect", "robots", "failsafes", "motors", "moves", "test", "monitor", "parameters", "robots"]
    assert CP.BY_ID["failsafes"].page == CP.PAGE["limits"] and CP.BY_ID["motors"].page == CP.PAGE["enable"]      # Failsafes IS the Limits page
    assert CP.subtitle(2) == CP.BY_ID["failsafes"].subtitle and CP.subtitle(3) == CP.BY_ID["motors"].subtitle and CP.subtitle(99) == ""
    assert CP.allowed(5, False) and CP.allowed(6, False) and not CP.allowed(2, False) and CP.allowed(2, True) and not CP.allowed(22, True)
    assert not [i for i in CP.ITEMS if not i.dev_only and i.page not in CP.USER_PAGES]


def test_sections_are_built_from_real_parameters():
    new_items = {i.id for i in CP.ITEMS if i.page >= 9}
    assert set(CP.SECTIONS) <= new_items and new_items - set(CP.SECTIONS) == {"overview", "lidars", "imus", "imu_vn100", "imu_livox"}      # every new page is a section but the Overview and the sensor pages under Sensors (0.8.101)
    assert "failsafes" not in CP.SECTIONS                                                      # it is the Limits page, not a section
    for iid, sec in CP.SECTIONS.items():
        assert sec.intro and all(n in P.DEFS for n in sec.params), iid
        if sec.coming_soon:
            assert not sec.params and sec.planned, iid                                         # a coming-soon page holds no parameters
    assert CP.SECTIONS["return_dock"].params == tuple(n for n in (d.name for d in P.PARAMS) if n.startswith("HOME_"))
    assert CP.SECTIONS["battery"].params == ("LIM_MIN_BUS_V",) and CP.SECTIONS["drive_modes"].params == ("GAIN_KP", "GAIN_KD")
    for name in ("joystick", "radio", "failure_injection", "firmware"):
        assert CP.SECTIONS[name].coming_soon and CP.BY_ID[name].page >= 9


def test_every_parameter_can_be_found_from_the_sidebar():
    for d in P.PARAMS:
        iid = CP.item_for_param(d.name)
        assert iid in CP.BY_ID, d.name
        assert iid in [i.id for i in CP.search(d.name.lower())], d.name                       # typing its name finds the item that holds it
    assert CP.item_for_param("LIM_MAX_VEL") == "failsafes" and CP.item_for_param("SAF_DEADMAN_S") == "failsafes"          # the limits are on the Failsafes (Limits) page
    assert CP.item_for_param("TRV_WORKING") == "failsafes" and CP.item_for_param("MAN_JOG") == "motors"
    assert CP.item_for_param("SAF_WKC_MISS") == "failsafes" and CP.item_for_param("GAIN_KP") == "drive_modes" and CP.item_for_param("LIM_MIN_BUS_V") == "battery"
    assert CP.item_for_param("NOT_A_PARAM") is None


def test_sensors_has_its_sub_items():
    """0.8.101: Sensors > Lidars, IMUs > VN-100, Livox Mid-360 IMU - listed under their parent, set in by depth, each opening a page."""
    by = CP.BY_ID
    assert [i.id for i in CP.ITEMS if i.parent == "sensors"] == ["lidars", "imus"] and [i.id for i in CP.ITEMS if i.parent == "imus"] == ["imu_vn100", "imu_livox"]
    assert [CP.depth(i) for i in ("sensors", "lidars", "imus", "imu_vn100", "imu_livox", "battery")] == [0, 1, 1, 2, 2, 0]
    assert CP.ancestors("imu_livox") == ["imus", "sensors"] and CP.ancestors("lidars") == ["sensors"] and CP.ancestors("sensors") == []
    ids = [i.id for i in CP.ITEMS]
    assert ids.index("sensors") < ids.index("lidars") < ids.index("imus") < ids.index("imu_vn100") < ids.index("imu_livox") < ids.index("battery")   # a parent, then its items
    assert by["sensors"].page == by["imus"].page == by["imu_vn100"].page == CP.PAGE["sensors"] == 17            # the VN-100 page is the Sensors page it always was
    assert by["lidars"].page == CP.PAGE["lidars"] == 20 and by["imu_livox"].page == CP.PAGE["imu_livox"] == 21
    assert CP.item_for_page(17).id == "sensors" and CP.leaf_for_page(17).id == "imu_vn100"                      # the page's item, and the one the sidebar marks
    assert CP.leaf_for_page(20).id == "lidars" and CP.leaf_for_page(21).id == "imu_livox" and CP.leaf_for_page(3).id == "motors" and CP.leaf_for_page(99) is None
    assert not any(i.dev_only for i in CP.ITEMS if i.parent) and {by[i].icon for i in ("lidars", "imu_livox")} == {"lidar", "imu"}
    found = [i.id for i in CP.search("livox")]
    assert "lidars" in found and "imu_livox" in found and "battery" not in found and [i.id for i in CP.search("vectornav")] == ["imu_vn100"]
    gc = open(os.path.join(HERE, "src", "gui_config.py")).read()
    assert "CP.depth(it.id)" in gc and "CP.ancestors(iid)" in gc and "CP.leaf_for_page(page)" in gc         # the sidebar sets them in, keeps a found item's parents, marks the leaf


def test_search():
    ids = lambda q, dev=True: [i.id for i in CP.search(q, dev)]
    assert ids("") == [i.id for i in CP.ITEMS] and ids("   ") == ids("")
    assert ids("deadman") == ["failsafes"]
    assert "return_dock" in ids("home") and "return_dock" in ids("find home") and ids("zzzz") == []
    assert "drive_modes" in ids("kp") and "connect" in ids("ethernet") and "sensors" in ids("bmi270") and "battery" in ids("voltage")
    assert ids("DEADMAN") == ["failsafes"]                                                     # case does not matter
    assert ids("deadman link") == ["failsafes"] and ids("deadman ethernet") == []              # every word must match
    assert ids("plot", False) == ["monitor"] and ids("battery", False) == []                    # user mode searches only what it shows
    assert "failsafes" in ids("limits") and "failsafes" in ids("ceiling") and "motors" in ids("coupled")
    assert [i for i in ids("mode")][:1] == ["drive_modes"] or "drive_modes" in ids("mode")


def test_icons():
    assert {i.icon for i in CP.ITEMS} <= set(CI.KINDS) and set(CI.KINDS) >= {i.icon for i in CP.ITEMS}
    ims = {k: CI.icon(k, 22) for k in CI.KINDS}
    for k, im in ims.items():
        assert im.mode == "RGBA" and im.size == (22, 22) and im.getchannel("A").getbbox(), k
    ks = list(ims)
    for i, a in enumerate(ks):
        for b in ks[i + 1:]:
            assert ImageChops.difference(ims[a], ims[b]).getbbox() is not None, (a, b)         # no two icons alike
    assert CI.icon("no_such_icon", 22).getchannel("A").getbbox()                               # an unknown kind draws an empty square


def test_sidebar_is_wired_in_source():
    gui = open(os.path.join(HERE, "src", "gui.py")).read()
    gc = open(os.path.join(HERE, "src", "gui_config.py")).read()
    assert 'outer, f = self._scroll_panel("1  Connection")' in gui and "self._refresh_adapters()\n        return outer" in gui         # the Connect page scrolls
    assert "Failsafe timing (fixed in the code" in gui                                          # and the Limits page carries the failsafe timing
    for need in ("self.sidebar.select_page(i)", "self.header.show(i)", "def open_monitor(self):", "def _p_new(self, name):", "self.page_widgets.get(i)",
                 "[self._p_new(n) for n in self._NEW_PAGES]", 'self.page_widgets[CP.PAGE["parameters"]] = self.param_frame',
                 'self.page_widgets[CP.PAGE["robots"]] = self.robots_frame', "ConfigSidebar(body, self)"):
        assert need in gui, need
    assert "step_labels" not in gui and "btn_back" not in gui and "btn_next" not in gui          # the numbered list and Back / Next are gone
    called = set(re.findall(r"self\.(_[a-zA-Z0-9_]+)\(", gc))
    defined = set(re.findall(r"def (_[a-zA-Z0-9_]+)\(", gc))
    tk_attrs = {"_w", "_root", "_register", "_bind", "_configure", "_options", "_nametowidget", "_report_exception"}
    assert not (called - defined - tk_attrs), sorted(called - defined - tk_attrs)


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
