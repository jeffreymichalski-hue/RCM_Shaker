"""The banner at the top of every A2 RCM Shaker window: the logo, "A2 RCM Shaker <window>" and the running figure.

The two pictures (the logo with its version badge on the left, the running figure on the right) are cut out of images/a2_rcm_shaker_banner.png
(and its dark twin); the title between them is drawn here, in the same typeface, size and colour as the original "A2 RCM Shaker Test Suite",
so each window can name itself: Configure, Test, Analyze, Help, Simulator. Pillow only, no Tk, so it is tested headless
(simulation/test_banner.py).
"""
import os

from PIL import Image, ImageDraw

from . import launcher as L
from . import theme as T

PRODUCT = "A2 RCM Shaker"
BASE_W = 1400                         # the layout below is measured on the 1400 x 105 original
LOGO_X1, RUNNER_X0, TEXT_X, BASELINE, FONT_PX = 112, 1090, 125, 72, 56
TEXT_RGB = {True: (88, 182, 234), False: (5, 113, 174)}          # the title colour of the dark and of the standard banner
_cache = {}


def _root():
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _source(dark):
    """The original banner for the theme (the standard one when the dark file is missing); None when no file is found."""
    for name in (("a2_rcm_shaker_banner_dark.png", "a2_rcm_shaker_banner.png") if dark else ("a2_rcm_shaker_banner_light.png", "a2_rcm_shaker_banner.png")):
        path = os.path.join(_root(), "images", name)
        if os.path.exists(path):
            try:
                return Image.open(path).convert("RGB"), name.endswith("_dark.png")
            except OSError:
                continue
    return None, dark


def render(title="Configure", dark=None):
    """The banner for a window: an RGB image 1400 px wide (the original's size), cached."""
    dark = T.is_dark() if dark is None else bool(dark)
    key = (title, dark)
    if key in _cache:
        return _cache[key]
    src, src_dark = _source(dark)
    if src is None:                                              # no picture files: a plain banner with the title only
        src, src_dark = Image.new("RGB", (BASE_W, 105), (27, 31, 35) if dark else (255, 255, 255)), dark
    k = src.width / float(BASE_W)
    bg = src.getpixel((src.width - 2, src.height // 2))
    im = Image.new("RGB", src.size, bg)
    im.paste(src.crop((0, 0, round(LOGO_X1 * k), src.height)), (0, 0))                                   # the logo and its badge
    im.paste(src.crop((round(RUNNER_X0 * k), 0, src.width, src.height)), (round(RUNNER_X0 * k), 0))      # the running figure
    text = "%s %s" % (PRODUCT, title)
    size = round(FONT_PX * k)
    font = L._font(size, True)
    room = (RUNNER_X0 - 20 - TEXT_X) * k
    while font.getlength(text) > room and size > 20:             # a long title shrinks rather than running into the figure
        size -= 2
        font = L._font(size, True)
    ImageDraw.Draw(im).text((round(TEXT_X * k), round(BASELINE * k)), text, font=font, fill=TEXT_RGB[dark], anchor="ls")
    _cache[key] = im
    return im


COMPACT = 0.5                         # the compact banner (0.8.63): half the height the full-width banner would have


def render_sized(title, width, height, dark=None):
    """The banner laid out for a window of the given width at a chosen height (the compact banner of 0.8.63: half the height the
    original's aspect would give): the logo scaled to the height at the left, the running figure scaled to it at the right edge, the
    title between them in proportion. Cached per size."""
    dark = T.is_dark() if dark is None else bool(dark)
    width, height = max(100, int(width)), max(24, int(height))
    key = (title, dark, width, height)
    if key in _cache:
        return _cache[key]
    full = render(title, dark)
    s = height / float(full.height)
    bg = full.getpixel((full.width - 2, full.height // 2))
    im = Image.new("RGB", (width, height), bg)
    k = full.width / float(BASE_W)
    logo = full.crop((0, 0, round(LOGO_X1 * k), full.height)); logo = logo.resize((max(1, round(logo.width * s)), height), Image.LANCZOS)
    im.paste(logo, (0, 0))
    runner = full.crop((round(RUNNER_X0 * k), 0, full.width, full.height)); runner = runner.resize((max(1, round(runner.width * s)), height), Image.LANCZOS)
    if runner.width + logo.width + 40 < width:
        im.paste(runner, (width - runner.width, 0))
        room = width - runner.width - 20 - round(TEXT_X * k * s)
    else:
        room = width - 20 - round(TEXT_X * k * s)
    text = "%s %s" % (PRODUCT, title)
    size = max(12, round(height * 0.42))                      # the title sits in the upper part: the cycle readouts take the bottom 14 px
    font = L._font(size, True)
    while font.getlength(text) > room and size > 12:
        size -= 1
        font = L._font(size, True)
    ImageDraw.Draw(im).text((round(TEXT_X * k * s), round(height * 0.56)), text, font=font, fill=TEXT_RGB[dark], anchor="ls")
    _cache[key] = im
    return im


def compact_height(width, full=None):
    """The compact banner's height for a window width: half of what the full banner's aspect would give, at least 36 px."""
    h_full = 105 * width / float(BASE_W)
    return max(36, int(h_full * COMPACT))
