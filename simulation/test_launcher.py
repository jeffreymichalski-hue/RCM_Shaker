"""Launch screen: layout, hit testing and drawing, checked headless (Pillow only, no Tk)."""
import os, re, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from PIL import ImageChops
from src import launcher as L

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_menu_items_and_order():
    assert [k for k, _ in L.MENU_ITEMS] == ["test", "monitor", "settings", "help", "close"]            # A2_RCM_Shaker: no Work, Analyze or Configure
    assert [n for _, n in L.MENU_ITEMS] == ["Test", "Monitor", "Settings", "Help", "Close"]


def test_layout_tiles_inside_panel_and_apart():
    lay = L.layout()
    px0, py0, px1, py1 = lay["panel"]
    rects = list(lay["tiles"].values())
    assert len(rects) == 5
    for r in rects:
        assert px0 <= r[0] and r[2] <= px1 and py0 <= r[1] and r[3] <= py1
    for i, a in enumerate(rects):
        for b in rects[i + 1:]:
            assert a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1], "tiles overlap"
    assert lay["panel"][1] >= L.BAR_H                     # the panel sits under the top bar


def test_hit_testing():
    lay = L.layout()
    lx0, ly0, lx1, ly1 = lay["logo"]
    assert L.hit_test((lx0 + lx1) // 2, (ly0 + ly1) // 2, False) == "logo"
    assert L.hit_test((lx0 + lx1) // 2, (ly0 + ly1) // 2, True) == "logo"
    for key, r in lay["tiles"].items():
        cx, cy = (r[0] + r[2]) // 2, (r[1] + r[3]) // 2
        assert L.hit_test(cx, cy, True) == "tile:" + key
        assert L.hit_test(cx, cy, False) is None           # menu closed: nothing there
    gap_x = lay["tiles"]["test"][2] + L.GAP // 2
    assert L.hit_test(gap_x, lay["tiles"]["test"][1] + 5, True) == "panel"
    assert L.hit_test(900, 500, True) is None and L.hit_test(900, 500, False) is None


def test_every_page_renders_at_several_sizes():
    for size in ((1280, 800), (820, 560), (1900, 800), (700, 1000), (50, 50)):
        for page in ("home", "work", "configure", "test", "monitor", "analyze", "settings", "help"):
            for menu in (False, True):
                for hover in (None, "logo", "tile:configure"):
                    im = L.render(size[0], size[1], page, menu, hover, simulate=True)
                    assert im.mode == "RGB" and im.size == (max(size[0], 320), max(size[1], 240))


def test_menu_and_hover_change_the_picture():
    closed = L.render(1280, 800, "home", False)
    opened = L.render(1280, 800, "home", True)
    assert ImageChops.difference(closed, opened).getbbox() is not None
    hov = L.render(1280, 800, "home", True, "tile:test")
    assert ImageChops.difference(opened, hov).getbbox() is not None
    x0, y0, x1, y1 = L.layout()["tiles"]["test"]
    assert ImageChops.difference(opened.crop((x0, y0, x1, y1)), hov.crop((x0, y0, x1, y1))).getbbox() is not None
    assert ImageChops.difference(opened.crop((900, 300, 1200, 700)), hov.crop((900, 300, 1200, 700))).getbbox() is None


def test_the_torso_arm_picture_is_used_on_home_and_work_only():
    assert os.path.exists(os.path.join(HERE, "images", "a2_rcm_shaker.png"))
    home = L.render(1280, 800, "home", False)
    plain = L.render(1280, 800, "nowhere", False)                       # a page with no picture: the dark gradient
    assert home.getpixel((640, 400)) != plain.getpixel((640, 400))      # robots versus the dark gradient
    assert sum(home.getpixel((640, 700))) > 450                          # the light studio floor
    assert sum(plain.getpixel((640, 700))) < 150                         # the dark page


def test_coming_soon_pages():
    assert set(L.COMING_SOON_PAGES) == set()                                           # Help, Monitor and Analyze open windows (Analyze live since 0.8.81)


def test_status_panel_layout_and_hit_testing():
    w, h = 1400, 900
    sl = L.status_layout(w, h)
    px0, py0, px1, py1 = sl["panel"]
    ex0, ey0, ex1, ey1 = sl["estop"]
    assert px1 == w - L.STATUS_MARGIN and py1 == h - L.STATUS_MARGIN                 # bottom right, where QGC has the compass
    assert px0 <= ex0 and ex1 <= px1 and py0 <= ey0 and ey1 <= py1
    assert L.hit_test((ex0 + ex1) // 2, (ey0 + ey1) // 2, False, w, h) == "estop"
    assert L.hit_test(px0 + 20, py0 + 20, False, w, h) == "status"
    assert L.hit_test(px0 - 5, py0 + 20, False, w, h) is None
    assert L.hit_test((ex0 + ex1) // 2, (ey0 + ey1) // 2, False) is None            # no size given: no status panel


def test_status_panel_is_small_and_sits_in_its_own_strip():
    assert (L.STATUS_W, L.STATUS_H) == (400, 92) and L.STATUS_W * L.STATUS_H < 470 * 164 / 2            # much smaller than it was
    for w, h in ((1366, 700), (1830, 980), (1000, 700), (2400, 1300)):
        px0, py0, px1, py1 = L.status_layout(w, h)["panel"]
        assert py0 >= h - L.BOTTOM_H and (px1, py1) == (w - L.STATUS_MARGIN, h - L.STATUS_MARGIN)       # inside the strip at the bottom
        ex0, ey0, ex1, ey1 = L.status_layout(w, h)["estop"]
        assert px0 <= ex0 and ex1 <= px1 and py0 <= ey0 and ey1 <= py1 and ey1 - ey0 == L.ESTOP_H
        im = L.render(w, h, "home", False)
        lum = im.crop((0, h - L.BOTTOM_H + 30, w, h)).convert("L")
        assert lum.getextrema()[0] > 150, (w, h)                                                          # no robot, and no dark shape, in the strip
        row = [lum.getpixel((x, lum.height - 4)) for x in range(0, w, 25)]
        assert max(row) - min(row) < 60, (w, h)                                                          # a smooth floor, not streaks
        pic_rows = im.crop((0, L.BAR_H, w, h - L.BOTTOM_H)).convert("L").getextrema()
        assert pic_rows[0] < 100                                                                          # the robots are in the picture above
    for page in L.STATUS_PAGES:                                                                          # every page keeps the strip, so the panel is
        pim = L.render(1366, 700, page, False)                                                           # in view with a window open as well
        assert pim.crop((683, 700 - L.BOTTOM_H + 30, 1366, 700)).convert("L").getextrema()[0] > 150 or page == "settings", page    # the right half, where the panel is
    assert set(L.STATUS_PAGES) >= {"home", "work", "configure", "test", "monitor", "analyze", "help"}


def test_status_panel_renders_and_follows_the_snapshot():
    w, h = 1400, 900
    base = L.render(w, h, "home", False)
    idle, pos = L.render_status(base, w, h, None, None)
    assert pos == L.status_layout(w, h)["panel"][:2]
    assert idle.size == (L.STATUS_W, L.STATUS_H)
    live = {"state": ("3 buses, 3 slave(s), 3 Axon", "#2b8a3e"), "cycle": ("cycles 123456  wkc miss 0  cycle 205 us", "black"),
            "pos": "abs   +12.34 deg   rel   +0.50 deg   delta  +11.84 deg", "estop": ("ESTOP OFF", "#2b8a3e")}
    shown, _ = L.render_status(base, w, h, live, None)
    assert ImageChops.difference(idle, shown).getbbox() is not None
    lost = dict(live, state=("link lost", "#c92a2a"), estop=("ESTOP ON", "#c92a2a"))
    assert ImageChops.difference(shown, L.render_status(base, w, h, lost, None)[0]).getbbox() is not None
    hov, _ = L.render_status(base, w, h, live, "estop")                              # the E-STOP button darkens under the mouse
    assert ImageChops.difference(shown, hov).getbbox() is not None
    long = dict(live, state=("x" * 400, None), pos="y" * 400)                       # long texts are shortened, never overflow
    assert L.render_status(base, w, h, long, None)[0].size == (L.STATUS_W, L.STATUS_H)


def test_status_colours_suit_the_dark_panel():
    was_light = L._light
    L.use_palette("dark")                                                            # the machine's Settings may have chosen the light theme
    try:
        assert L._rgb("black") == L.TEXT and L._rgb("") == L.TEXT and L._rgb("#666") == L.TEXT
        r, g, b, a = L._rgb("#c92a2a")
        assert r > 201 and a == 255                                                  # lightened, still red
        L.use_palette("light")
        assert L._rgb("#c92a2a")[:3] == (0xc9, 0x2a, 0x2a)                           # on the light panel the colour is used as it is
    finally:
        L.use_palette("light" if was_light else "dark")


def test_version_is_one_number_everywhere():
    import re as _re
    import src
    from src import master
    init = _re.search(r'__version__ = "([^"]+)"', open(os.path.join(HERE, "src", "__init__.py")).read()).group(1)
    assert init == src.__version__ == master.__version__                             # master takes it from src/__init__.py
    assert _re.match(r"^\d+\.\d+\.\d+$", init), init                                 # the menu footer shows v<this>
    assert src.BASED_ON.startswith("AxonDrive 0.8.")


def test_menu_patch_matches_the_full_render():
    base = L.render(1280, 800, "home", False)
    full = L.render(1280, 800, "home", True, "tile:test")
    patch, pos = L.render_menu(base, "tile:test")
    x, y = pos
    assert pos == L.layout()["panel"][:2]
    assert ImageChops.difference(full.crop((x, y, x + patch.width, y + patch.height)), patch).getbbox() is None
    solid, _ = L.render_menu(base, None, panel_alpha=246)
    assert ImageChops.difference(solid, L.render_menu(base, None)[0]).getbbox() is not None      # the window version is more opaque


def test_window_geometry_helpers():
    from src import winframe as W
    b = (0, 66, 1400, 1060)
    assert W.fit_rect(b, 12) == (12, 78, 1376, 970)
    assert W.clamp_rect((-50, 0, 3000, 3000), b, 960, 680) == (0, 66, 1400, 994)             # inside the bounds, size limited to them
    assert W.clamp_rect((100, 100, 200, 200), b, 960, 680)[2:] == (960, 680)                  # never below the minimum
    assert W.clamp_rect((5, 5, 960, 680), (0, 0, 500, 400), 960, 680) == (0, 0, 960, 680)      # bounds smaller than the minimum: overflow, no shrink
    assert W.move_rect((100, 200, 960, 700), 5000, 5000, b, 960, 680) == (440, 360, 960, 700)  # pushed against the bottom right
    assert W.move_rect((100, 200, 960, 700), -5000, -5000, b, 960, 680) == (0, 66, 960, 700)


def test_resize_keeps_the_opposite_edge_and_the_limits():
    import random
    from src import winframe as W
    b, mn = (0, 66, 1400, 1060), (960, 680)
    r0 = (200, 150, 1000, 720)
    assert W.resize_rect(r0, "e", 100, 0, b, *mn) == (200, 150, 1100, 720)
    assert W.resize_rect(r0, "s", 0, 100, b, *mn) == (200, 150, 1000, 820)
    assert W.resize_rect(r0, "w", -100, 0, b, *mn) == (100, 150, 1100, 720)                   # the right edge stays at 1200
    assert W.resize_rect(r0, "n", 0, -50, b, *mn)[1] == 100 and W.resize_rect(r0, "n", 0, -50, b, *mn)[1] + W.resize_rect(r0, "n", 0, -50, b, *mn)[3] == 870
    assert W.resize_rect(r0, "e", -900, 0, b, *mn)[2] == 960                                  # minimum width
    assert W.resize_rect(r0, "se", 5000, 5000, b, *mn) == (200, 150, 1200, 910)               # stops at the bounds
    rnd = random.Random(7)
    for _ in range(2000):
        edge = rnd.choice(sorted(W.CURSORS))
        x, y = rnd.randint(0, 400), rnd.randint(66, 300)
        r = (x, y, rnd.randint(960, 1400 - x), rnd.randint(680, 1060 - y))
        out = W.resize_rect(r, edge, rnd.randint(-900, 900), rnd.randint(-900, 900), b, *mn)
        assert out[2] >= mn[0] and out[3] >= mn[1]
        assert out[0] >= b[0] and out[1] >= b[1] and out[0] + out[2] <= b[2] and out[1] + out[3] <= b[3], (edge, r, out)
        if "e" not in edge and "w" not in edge:
            assert out[0] == r[0] and out[2] == r[2]
        if "w" not in edge and "e" in edge or edge in ("n", "s"):
            assert out[0] == r[0]                                                              # the left edge did not move
        if "n" not in edge and "s" in edge:
            assert out[1] == r[1]


def test_theme_palettes():
    from src import theme as T
    assert set(T.DARK) == set(T.LIGHT)                                                         # every role exists in both
    d = T.DARK
    for fg, bg, need in (("TEXT", "BG", 7), ("TEXT", "FIELD", 7), ("MUTED", "BG", 4.5), ("MUTED", "FIELD", 4.5), ("OK", "BG", 4.5),
                         ("BAD", "BG", 4.5), ("WARN", "BG", 4.5), ("ACCENT", "BG", 4.5), ("PLOT_TEXT", "PLOT_BG", 4.5),
                         ("CHIP_OFF_FG", "CHIP_OFF_BG", 4.5), ("TEXT", "ROW_ACTIVE", 4.5), ("ACT_TEXT", "ACTUATOR_BG", 4.5)):
        assert T.contrast(d[fg], d[bg]) >= need, (fg, bg, T.contrast(d[fg], d[bg]))
    for bg in ("BTN", "RED_BTN", "WARN_BTN", "SELECT_BG"):
        assert T.contrast("#ffffff", d[bg]) >= 4.5, bg                                         # white button text
    for c in d["PALETTE"]:
        assert T.contrast(c, d["PLOT_BG"]) >= 4.5, c                                           # chart traces on the dark plot
    assert d["BG"] == "#1b1f23"                                                                # the launch screen's background


def test_theme_switch_and_dark_banner():
    import importlib
    from src import theme as T
    old = os.environ.get("AXONDRIVE_THEME")
    try:
        os.environ["AXONDRIVE_THEME"] = "light"
        assert importlib.reload(T).NAME == "light" and T.BG == T.LIGHT["BG"] and not T.is_dark()
        os.environ["AXONDRIVE_THEME"] = "dark"
        assert importlib.reload(T).NAME == "dark" and T.is_dark()
    finally:
        if old is None:
            os.environ.pop("AXONDRIVE_THEME", None)
        else:
            os.environ["AXONDRIVE_THEME"] = old
        importlib.reload(T)
    from PIL import Image
    assert Image.open(os.path.join(HERE, "images", T.DARK["BANNER_FILE"])).size == (1400, 105)


def test_default_window_is_three_quarters_and_centered():
    from src import winframe as W
    b = (0, 66, 1400, 1060)
    x, y, w, h = W.centered_rect(b, 0.75)
    assert (w, h) == (1050, 746) and x - b[0] == b[2] - (x + w) and abs((y - b[1]) - (b[3] - (y + h))) <= 1
    assert W.clamp_rect(W.centered_rect(b), b, 960, 680) == (x, y, w, h)                   # already above the minimum: unchanged
    small = (0, 66, 1000, 700)                                                              # a small frame: the minimum wins
    assert W.clamp_rect(W.centered_rect(small), small, 960, 680)[2:] == (960, 680)


def test_connection_status_and_button():
    w, h = 1280, 300
    cr, sr = L.conn_rects(w)                                      # the button, and the Simulator tag
    st = L.conn_status_rect(w)                                    # the status text, just left of the button
    assert cr[2] == w - 16 and cr[3] - cr[1] == L.CONNBTN_H and cr[1] >= 8 and cr[3] <= L.BAR_H - 8 and cr[2] - cr[0] == L.CONNBTN_W
    assert sr[2] < st[0] and st[2] < cr[0] and st[3] - st[1] == 32                              # Simulator tag, status, button: left to right, no overlap
    base = L.render(w, h, "home", False)
    off = L.render(w, h, "home", False, None, False, conn=("Disconnected", False))
    on = L.render(w, h, "home", False, None, False, conn=("Connected - 3 motors", True))
    assert ImageChops.difference(base.crop(cr), off.crop(cr)).getbbox() is not None            # a button is drawn ...
    assert ImageChops.difference(base.crop(st), off.crop(st)).getbbox() is not None            # ... and a status beside it
    assert ImageChops.difference(off.crop(cr), on.crop(cr)).getbbox() is not None              # Connect (green) becomes Disconnect (slate)
    assert ImageChops.difference(off.crop(st), on.crop(st)).getbbox() is not None              # red or green, and different words
    assert ImageChops.difference(base.crop((0, 0, 700, 66)), on.crop((0, 0, 700, 66))).getbbox() is None   # nothing else on the bar moves
    # the state and the button look different: the button is a solid fill, the status is text on the bar with no fill or border
    bar = base.getpixel((st[0] - 3, 30))
    assert off.getpixel((cr[0] + 14, cr[1] + 18)) != bar and off.getpixel((cr[0] + 14, cr[1] + 18))[1] > off.getpixel((cr[0] + 14, cr[1] + 18))[0]    # a green button
    assert on.getpixel((cr[0] + 14, cr[1] + 18)) != off.getpixel((cr[0] + 14, cr[1] + 18))
    assert all(off.getpixel((x, y)) == base.getpixel((x, y)) for x in (st[0] + 2, st[0] + 30) for y in (st[1] + 2, st[3] - 2))   # empty bar around the words
    assert L.conn_state_of(("x", True)) == "connected" and L.conn_state_of(("x", False)) == "disconnected" and L.conn_state_of(("x", False, "lost")) == "lost"
    lost = L.render(w, h, "home", False, None, False, conn=("Link lost", False, "lost"))
    busy = L.render(w, h, "home", False, None, False, conn=("Connecting ...", False, "connecting"))
    assert ImageChops.difference(lost.crop(st), off.crop(st)).getbbox() is not None            # amber, not red
    assert ImageChops.difference(lost.crop(cr), off.crop(cr)).getbbox() is None                # a lost link offers Connect, like a disconnect
    assert ImageChops.difference(busy.crop(cr), off.crop(cr)).getbbox() is not None            # greyed while it connects
    sim = L.render(w, h, "home", False, None, True, conn=("Connected - 3 motors", True))
    assert ImageChops.difference(on.crop(sr), sim.crop(sr)).getbbox() is not None              # the Simulator tag sits left of the status
    cx, cy = (cr[0] + cr[2]) // 2, (cr[1] + cr[3]) // 2
    assert L.hit_test(cx, cy, False, w, h) == "conn" and L.hit_test(cx, cy, False) is None
    assert L.hit_test((st[0] + st[2]) // 2, (st[1] + st[3]) // 2, False, w, h) is None        # the words are not a button
    hov = L.render(w, h, "home", False, "conn", False, conn=("Connected - 3 motors", True))
    assert ImageChops.difference(on.crop(cr), hov.crop(cr)).getbbox() is not None              # the button lightens under the mouse
    assert L.render(w, h, "home", False, None, True, conn=("x", True)) is not None


def test_title_bar_icons():
    white = (255, 255, 255, 255)
    home, fit = L._icon("home", 18, white, 9), L._icon("fit", 18, white, 9)
    assert home.size == fit.size == (18, 18)
    assert home.getchannel("A").getbbox() and fit.getchannel("A").getbbox()
    assert ImageChops.difference(home, fit).getbbox() is not None


# the launch frame and the application must be wired together correctly (source check, no Tk needed)
def _src(name):
    return open(os.path.join(HERE, "src", name)).read()


def test_wiring_in_source():
    ls, gui, gt = _src("launch_screen.py"), _src("gui.py"), _src("gui_test.py")
    assert 'COMING_SOON = ("work",)' in ls and "self.app.open_help()" in ls and "self.app.open_monitor()" in ls
    assert "self.app.open_analyze()" not in ls and 'self.app.open_app("developer"' not in ls and 'self.app.open_app("user")' in ls   # A2_RCM_Shaker: no Analyze, no Configure
    assert "self.app._on_close()" in ls and "self.app.estop()" in ls                          # Close and the launch screen's E-STOP
    # Canvas.lift raises canvas items; the widget's own raise is Misc.lift - every lift in the file must be that one
    assert not re.search(r"(?<!Misc)\.lift\(", ls), "use tk.Misc.lift(widget)"
    assert "tk.Misc.lift(self.backdrop)" in ls and "tk.Misc.lift(w)" in ls
    for name in ("def open_app(self, mode, page=None):", "def status_snapshot(self):", "self.launch = LaunchOverlay(self)", "self.host = self.launch.body",
                 'self.launch.show_window("configure" if mode == "developer" else "test")', 'self.host.bind("<Configure>", self._on_resize)'):
        assert name in gui, name
    assert "except ImportError as e:" in gui and "traceback.print_exc()" in gui                 # a failed launch screen says why
    assert "self.launch.mode_changed(self.app_mode)" in gt
    for need in ("def show_help(self, topic=None, query=None):", "win = FloatingWindow(self.app, self._bounds, self.go_home, self._fit_bounds, on_minimize=lambda: self.minimize(\"help\"))", "HelpFrame(win.body"):
        assert need in ls, need
    for need in ("def open_help(self, topic=None, query=None):", 'self.bind("<F1>", self._on_f1)', "def _on_f1(self, _e=None):"):
        assert need in gui, need
    for need in ('self.mode = "default"', "def toggle_fit(self):", "W.centered_rect(b, 0.75)", 'hit == "conn"', "self.app.toggle_connection()", "_conn_state"):
        assert need in ls, need
    for need in ("def _connection_summary(self):", "def show_connect(self):", "self.banner_info = tk.Frame(self.lbl_banner", "self._sync_banner_info()"):
        assert need in gui, need
    assert "cyc.pack(" not in gui                                                             # the readouts moved onto the banner                                    # the Mode button updates the frame
    # the three top-level pieces of the application are built in the host, not on the root window
    for bad in ("ttk.Frame(self, padding=6)", "tk.PanedWindow(self, orient", "tk.Label(self, image=self.banner_img"):
        assert bad not in gui, bad
    assert gui.count("h = self.host.winfo_height()") == 2
    called = set(re.findall(r"self\.(_[a-zA-Z0-9_]+)\(", ls))
    defined = set(re.findall(r"def (_[a-zA-Z0-9_]+)\(", ls))
    tk_attrs = {"_w", "_root", "_register", "_bind", "_configure", "_options", "_nametowidget", "_report_exception"}
    assert not (called - defined - tk_attrs), sorted(called - defined - tk_attrs)


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
