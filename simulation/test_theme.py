"""The two color themes: complete, readable, and the light launch screen and banner in step with them (no Tk)."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from src import theme as T, launcher as L, banner as B

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_both_palettes_are_complete():
    assert set(T.DARK) == set(T.LIGHT) and T.DARK["NAME"] == "dark" and T.LIGHT["NAME"] == "light"
    assert len(T.DARK["PALETTE"]) == len(T.LIGHT["PALETTE"]) == 8
    assert set(L._PALETTES["dark"]) == set(L._PALETTES["light"])


def test_text_is_readable_in_both_themes():
    for P in (T.DARK, T.LIGHT):
        n = P["NAME"]
        for fg, bg, need in (("TEXT", "BG", 7.0), ("TEXT", "FIELD", 7.0), ("TEXT", "PANEL2", 5.0), ("MUTED", "BG", 4.5), ("MUTED", "FIELD", 4.5),
                             ("ACCENT", "BG", 3.5), ("OK", "BG", 3.5), ("BAD", "BG", 3.5), ("WARN", "BG", 3.5), ("ACT_TEXT", "ACTUATOR_BG", 7.0),
                             ("PLOT_TEXT", "PLOT_BG", 3.0), ("CHIP_OFF_FG", "CHIP_OFF_BG", 4.5), ("TEXT", "ROW_ACTIVE", 7.0)):
            c = T.contrast(P[fg], P[bg])
            assert c >= need, "%s: %s on %s is %.2f, needs %.1f" % (n, fg, bg, c, need)
        for bg in ("BTN", "SELECT_BG", "RED_BTN"):                                   # white text on buttons and selected rows
            assert T.contrast("#ffffff", P[bg]) >= 4.5, "%s: white on %s" % (n, bg)
        assert T.contrast(P["BTN_DISABLED_FG"], P["BTN_DISABLED"]) >= 1.8


def test_choose_follows_the_environment():
    old = os.environ.get("AXONDRIVE_THEME")
    try:
        os.environ["AXONDRIVE_THEME"] = "light"; assert T.choose() is T.LIGHT
        os.environ["AXONDRIVE_THEME"] = "DARK"; assert T.choose() is T.DARK
    finally:
        if old is None:
            os.environ.pop("AXONDRIVE_THEME", None)
        else:
            os.environ["AXONDRIVE_THEME"] = old


def test_light_banner_has_the_current_logo_and_dark_banner_is_unchanged():
    assert T.LIGHT["BANNER_FILE"] == "a2_rcm_shaker_banner_light.png" and os.path.exists(os.path.join(HERE, "images", "a2_rcm_shaker_banner_light.png"))
    light, dark = B.render("Configure", dark=False), B.render("Configure", dark=True)
    assert light.size == dark.size == (1400, 105)
    assert light.getpixel((1300, 2)) == (255, 255, 255) and sum(dark.getpixel((1300, 2))) < 200
    green = [light.getpixel((x, y)) for x in range(8, 100) for y in range(4, 100)]
    assert any(g > r + 40 and g > b + 20 and g < 150 for r, g, b in green)              # the green v0.8 icon, not the orange v0.1 one


def test_launch_screen_follows_the_palette():
    try:
        L.use_palette("light")
        lt = L.render(1280, 800, "home", True)
        assert lt.getpixel((300, 20))[0] > 200                                           # a light top bar
        assert L.TEXT[0] < 80 and L.BAR_TEXT[0] < 80                                     # dark text on it
        patch, _pos = L.render_status(lt, 1280, 800, {"cycle": ("cycles 1", ""), "state": ("x", ""), "estop": ("ESTOP OFF", ""), "pos": ""})
        assert patch.getpixel((200, 4))[0] > 200                                         # a light panel
        L.use_palette("dark")
        dk = L.render(1280, 800, "home", True)
        assert dk.getpixel((300, 20))[0] < 60 and L.TEXT[0] > 200
    finally:
        L.use_palette(T.NAME)


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)
