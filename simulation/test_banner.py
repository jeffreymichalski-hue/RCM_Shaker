"""The window banner (logo, "A2 RCM Shaker <window>", running figure) drawn by banner.py, checked headless (no Tk)."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from PIL import Image, ImageChops
from src import banner as BN

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TITLES = ("Configure", "Test", "Analyze", "Help", "Simulator")


def _crop(im, x0, x1):
    return im.crop((x0, 0, x1, im.height))


def test_every_window_has_the_same_logo_and_figure_and_its_own_title():
    for dark, name in ((True, "a2_rcm_shaker_banner_dark.png"), (False, "a2_rcm_shaker_banner_light.png")):
        src = Image.open(os.path.join(HERE, "images", name)).convert("RGB")
        ims = {t: BN.render(t, dark) for t in TITLES}
        for t, im in ims.items():
            assert im.mode == "RGB" and im.size == src.size == (1400, 105), (t, dark)
            assert ImageChops.difference(_crop(im, 0, BN.LOGO_X1), _crop(src, 0, BN.LOGO_X1)).getbbox() is None, (t, "logo")          # the logo is the original
            assert ImageChops.difference(_crop(im, BN.RUNNER_X0, 1400), _crop(src, BN.RUNNER_X0, 1400)).getbbox() is None, (t, "figure")   # so is the running figure
            text = _crop(im, BN.TEXT_X - 5, BN.RUNNER_X0)
            assert text.getbbox() is not None and ImageChops.difference(text, _crop(src, BN.TEXT_X - 5, BN.RUNNER_X0)).getbbox() is not None   # a title, not the old one
            bg = im.getpixel((1399, 50))
            cols = {c for _, c in text.getcolors(1 << 20) if sum(abs(a - b) for a, b in zip(c, bg)) > 150}
            assert BN.TEXT_RGB[dark] in cols, (t, dark)                                                                                  # in the banner's blue
        names = list(ims)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                assert ImageChops.difference(ims[a], ims[b]).getbbox() is not None, (a, b)                                              # each title is different


def test_the_old_title_is_gone_and_the_text_keeps_clear_of_the_figure():
    src = Image.open(os.path.join(HERE, "images", "a2_rcm_shaker_banner_dark.png")).convert("RGB")
    cfg = BN.render("Configure", True)
    gap = _crop(cfg, BN.RUNNER_X0 - 30, BN.RUNNER_X0).convert("L").getextrema()
    assert gap[1] < 60                                                              # nothing drawn in the 30 px before the figure
    long = BN.render("A very long window title that would run into the running figure", True)
    assert _crop(long, BN.RUNNER_X0 - 20, BN.RUNNER_X0).convert("L").getextrema()[1] < 60       # a long title shrinks instead
    assert ImageChops.difference(cfg, src).getbbox() is not None                    # "Configure" is not the old "Test Suite"
    old_end = _crop(src, 450, 780).convert("L").getextrema()[1]                     # the original had text out to x = 780
    assert old_end > 100
    suite = Image.new("RGB", src.size)
    assert BN.render("Test Suite", True).size == suite.size                         # the old words can still be asked for, but nothing uses them


def test_is_cached_and_follows_the_theme():
    assert BN.render("Help", True) is BN.render("Help", True) and BN.render("Help", True) is not BN.render("Help", False)
    assert BN.render("Help", True).getpixel((1399, 50)) == (27, 31, 35) and BN.render("Help", False).getpixel((1399, 50)) == (255, 255, 255)


def test_the_windows_use_it_in_source():
    gui = open(os.path.join(HERE, "src", "gui.py"), encoding="utf-8").read()
    ls = open(os.path.join(HERE, "src", "launch_screen.py"), encoding="utf-8").read()
    gt = open(os.path.join(HERE, "src", "gui_test.py"), encoding="utf-8").read()
    gb = open(os.path.join(HERE, "src", "gui_banner.py"), encoding="utf-8").read()
    for need in ("self.banner_src = _bn.render(self.banner_title)", "def set_banner_title(self, title):", "def _apply_banner(self, w):",
                 'self.sim_header = BannerHeader(w, self, "Simulator")'):
        assert need in gui, need
    assert "self.app.set_banner_title(TITLES[page])" in ls and "self.app.set_banner_title(TITLES[self.page])" in ls and 'BannerHeader(win.body, self.app, "Help")' in ls
    assert 'self.set_banner_title("Configure" if dev else "Test")' in gt
    assert "self.app.estop()" in gb and "status_snapshot().get(\"estop\"" in gb and "Test Suite" not in gui.split("def _build")[1].split("def _banner_file")[0].replace('"A2 RCM Shaker Test Suite"', "")


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn(); print("ok", name)


def test_the_compact_banner_is_half_the_height_with_the_logo_and_figure_in_proportion():
    """0.8.63: every window's banner is half the height the full-width one had; the logo and the running figure are scaled to that
    height, the title sits between them, and the figure keeps to the right edge whatever the width."""
    for w in (1470, 1000, 700):
        h = BN.compact_height(w)
        assert h == max(36, int(105 * w / 1400 * 0.5))
        im = BN.render_sized("Configure", w, h, False)
        assert im.size == (w, h)
        full = BN.render("Configure", False)
        s = h / 105.0
        logo = full.crop((0, 0, BN.LOGO_X1, 105)).resize((round(BN.LOGO_X1 * s), h), Image.LANCZOS)
        assert ImageChops.difference(im.crop((0, 0, logo.width, h)), logo).getbbox() is None                     # the logo, scaled
        runner_w = round((1400 - BN.RUNNER_X0) * s)
        assert im.crop((w - runner_w, 0, w, h)).convert("L").getextrema()[0] < 200                                # the figure at the right edge
        text = im.crop((logo.width, 0, w - runner_w - 10, h))
        assert BN.TEXT_RGB[False] in {c for _, c in text.getcolors(1 << 20)}                                       # the title between them
    assert BN.render_sized("Configure", 1470, 55, False) is BN.render_sized("Configure", 1470, 55, False)       # cached
