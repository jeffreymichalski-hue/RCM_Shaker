"""A2 RCM Shaker launch screen - the picture and the layout, drawn with Pillow only (no Tk).

The window in launch_screen.py shows one image and asks this module two questions: what does the
screen look like for (size, page, menu open, hover), and what is under the mouse. Keeping the drawing
here means the whole screen can be rendered and checked without a display.

Look and feel follows QGroundControl: a dark translucent top bar with the logo button at the left,
a dark translucent menu panel with two columns of icon tiles, and the version under the tiles.
"""
import math
import os
import subprocess

from PIL import Image, ImageColor, ImageDraw, ImageFont

BAR_H = 66
STATUS_PAGES = ("home", "work", "configure", "test", "monitor", "analyze", "help", "settings")     # every launch page keeps the status panel at the bottom right
# A2_RCM_Shaker: the shaker's own menu - no Work, Configure or Analyze (those stay in A2 RCM Shaker)
MENU_ITEMS = [("test", "Test"), ("monitor", "Monitor"), ("settings", "Settings"), ("help", "Help"), ("close", "Close")]
COMING_SOON_PAGES = ()                                        # plain "Coming soon" pages: none now; "work" has the Apollo picture, "help", "settings", "monitor" and "analyze" open windows (Analyze: the step-response analysis, 0.8.81)

_PALETTES = {
    "dark": dict(PANEL=(22, 24, 28, 214), PANEL_EDGE=(255, 255, 255, 46), BAR=(16, 18, 21, 208), TILE=(255, 255, 255, 16),
                 TILE_HOVER=(255, 255, 255, 46), TILE_EDGE=(255, 255, 255, 54), TEXT=(236, 238, 240, 255), MUTED=(186, 192, 198, 255),
                 ACCENT=(52, 168, 98, 255), AMBER=(240, 160, 60, 255), RED=(255, 123, 114, 255), BAR_TEXT=(206, 210, 214, 255)),
    "light": dict(PANEL=(246, 248, 250, 228), PANEL_EDGE=(0, 0, 0, 50), BAR=(246, 248, 250, 228), TILE=(0, 0, 0, 12),
                  TILE_HOVER=(0, 0, 0, 36), TILE_EDGE=(0, 0, 0, 48), TEXT=(26, 31, 36, 255), MUTED=(88, 99, 109, 255),
                  ACCENT=(22, 121, 74, 255), AMBER=(168, 90, 8, 255), RED=(196, 38, 29, 255), BAR_TEXT=(52, 60, 68, 255)),
}


_light = False


def use_palette(name):
    """Dark or light colors for the bar, the menu and the panels (the module's constants are rebound; call before drawing)."""
    global _light
    _light = name == "light"
    globals().update(_PALETTES["light" if _light else "dark"])
    _bg_cache.clear() if "_bg_cache" in globals() else None


try:
    from . import theme as _theme
    use_palette(_theme.NAME)
except Exception:                                      # the picture module also runs without the rest of the program
    use_palette("dark")

TILE_W, TILE_H, GAP, PAD = 144, 64, 8, 10
FOOTER_H = 70


def _root():
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def asset(name):
    return os.path.join(_root(), "images", name)


# ------------------------------------------------------------------ fonts
_FONT_FILES = {False: ("OpenSans-Regular.ttf", "Ubuntu-R.ttf", "NotoSans-Regular.ttf", "DejaVuSans.ttf", "LiberationSans-Regular.ttf"),
               True: ("OpenSans-Bold.ttf", "Ubuntu-B.ttf", "NotoSans-Bold.ttf", "DejaVuSans-Bold.ttf", "LiberationSans-Bold.ttf")}
_MONO_FILES = ("DejaVuSansMono.ttf", "UbuntuMono-R.ttf", "LiberationMono-Regular.ttf", "NotoSansMono-Regular.ttf")
_fonts = {}


def _mono(size):
    key = ("mono", int(size))
    if key not in _fonts:
        f = None
        for name in _MONO_FILES:
            try:
                f = ImageFont.truetype(name, int(size))
                break
            except OSError:
                continue
        _fonts[key] = f if f is not None else _font(size)
    return _fonts[key]


def _font(size, bold=False):
    key = (int(size), bool(bold))
    if key not in _fonts:
        f = None
        for name in _FONT_FILES[bool(bold)]:
            try:
                f = ImageFont.truetype(name, int(size))
                break
            except OSError:
                continue
        if f is None:
            try:
                f = ImageFont.load_default(size=int(size))
            except TypeError:                                  # Pillow older than 10.1
                f = ImageFont.load_default()
        _fonts[key] = f
    return _fonts[key]


def _text(img, xy, s, size, fill, bold=False, anchor="la"):
    d = ImageDraw.Draw(img, "RGBA")
    try:
        d.text(xy, s, font=_font(size, bold), fill=fill, anchor=anchor)
    except ValueError:                                         # a bitmap fallback font has no anchors
        d.text(xy, s, font=_font(size, bold), fill=fill)


def _text_width(s, size, bold=False):
    try:
        return int(_font(size, bold).getlength(s))
    except Exception:
        return len(s) * int(size * 0.6)


# ------------------------------------------------------------------ shapes
def _shape(img, rect, radius, fill=None, outline=None, width=1, ss=4):
    """Antialiased rounded rectangle composited onto img (RGBA)."""
    x0, y0, x1, y1 = [int(round(v)) for v in rect]
    x0, y0 = max(0, x0), max(0, y0)
    cw, ch = x1 - x0, y1 - y0
    if cw <= 0 or ch <= 0:
        return
    base = (fill or outline)[:3]
    tile = Image.new("RGBA", (cw * ss, ch * ss), base + (0,))     # same colour, zero alpha: no dark fringe when shrunk
    ImageDraw.Draw(tile).rounded_rectangle([0, 0, cw * ss - 1, ch * ss - 1], radius=radius * ss, fill=fill,
                                           outline=outline, width=width * ss if outline else 0)
    img.alpha_composite(tile.resize((cw, ch), Image.LANCZOS), (x0, y0))


_icons = {}


def _icon(kind, size=34, color=None, weight=7):
    """Line icon on a 100 x 100 grid, drawn at 4x and shrunk. weight: stroke width on that grid."""
    color = TEXT if color is None else color
    key = (kind, size, color, weight)
    if key in _icons:
        return _icons[key]
    S = 4
    n = size * S
    k = n / 100.0
    im = Image.new("RGBA", (n, n), color[:3] + (0,))
    d = ImageDraw.Draw(im)
    lw = max(2, int(round(weight * k)))

    def pt(x, y):
        return (x * k, y * k)

    def dot(x, y, r):
        d.ellipse([(x - r) * k, (y - r) * k, (x + r) * k, (y + r) * k], fill=color)

    def poly(*pts, closed=False):
        seq = [pt(pts[i], pts[i + 1]) for i in range(0, len(pts), 2)]
        if closed:
            seq.append(seq[0])
        d.line(seq, fill=color, width=lw, joint="curve")
        for p in seq:
            d.ellipse([p[0] - lw / 2, p[1] - lw / 2, p[0] + lw / 2, p[1] + lw / 2], fill=color)

    def rr(x0, y0, x1, y1, r):
        d.rounded_rectangle([x0 * k, y0 * k, x1 * k, y1 * k], radius=r * k, outline=color, width=lw)

    def ring(cx, cy, r):
        d.ellipse([(cx - r) * k, (cy - r) * k, (cx + r) * k, (cy + r) * k], outline=color, width=lw)

    if kind == "work":                                  # a robot head on its shoulders
        rr(27, 10, 73, 54, 11)
        dot(41, 32, 4.5); dot(59, 32, 4.5)
        poly(50, 54, 50, 63)
        rr(12, 63, 88, 92, 13)
    elif kind == "test":                                # clipboard with a check
        rr(20, 18, 80, 92, 9)
        rr(36, 8, 64, 26, 6)
        poly(35, 58, 46, 70, 66, 45)
    elif kind == "analyze":                             # bar chart
        poly(15, 12, 15, 86, 90, 86)
        for x0, top in ((28, 56), (48, 38), (68, 22)):
            d.rectangle([x0 * k, top * k, (x0 + 13) * k, 78 * k], fill=color)
    elif kind == "monitor":                             # a scope: a screen with a trace
        rr(10, 16, 90, 76, 9)
        poly(20, 50, 32, 50, 40, 28, 52, 70, 60, 42, 68, 50, 80, 50)
        poly(36, 88, 64, 88)
    elif kind == "configure":                           # gear
        for a in range(8):
            r0, r1, ang = 28, 41, math.radians(a * 45)
            p0 = pt(50 + r0 * math.cos(ang), 50 + r0 * math.sin(ang))
            p1 = pt(50 + r1 * math.cos(ang), 50 + r1 * math.sin(ang))
            d.line([p0, p1], fill=color, width=int(12 * k))
            dot(50 + r1 * math.cos(ang), 50 + r1 * math.sin(ang), 6)
        ring(50, 50, 28)
        ring(50, 50, 11)
    elif kind == "settings":                            # three sliders
        for y, kx in ((24, 36), (50, 66), (76, 46)):
            poly(14, y, kx - 12, y)
            poly(kx + 12, y, 86, y)
            ring(kx, y, 8)
    elif kind == "help":                                # circled question mark
        ring(50, 50, 40)
        try:
            d.text(pt(50, 53), "?", font=_font(int(62 * k), True), fill=color, anchor="mm")
        except ValueError:
            d.text(pt(40, 28), "?", font=_font(int(62 * k), True), fill=color)
    elif kind == "home":                                # a house
        poly(10, 50, 50, 14, 90, 50)
        poly(22, 42, 22, 88, 78, 88, 78, 42)
        poly(42, 88, 42, 62, 58, 62, 58, 88)
    elif kind == "fit":                                 # a square: fill the frame
        rr(16, 16, 84, 84, 5)
    elif kind == "minimize":                            # a bar along the bottom: down to an icon on the desktop
        poly(18, 78, 82, 78)
    elif kind == "close":                               # an open door
        poly(22, 12, 60, 12, 60, 88, 22, 88, closed=True)
        poly(60, 12, 82, 22, 82, 78, 60, 88)
        dot(72, 50, 4)
    im = im.resize((size, size), Image.LANCZOS)
    _icons[key] = im
    return im


_logo = {}


def _logo_img(size):
    """The AxD icon trimmed to its drawing and fitted into size x size; None when the file is missing."""
    if size not in _logo:
        try:
            src = Image.open(asset("a2_rcm_shaker_icon_256.png")).convert("RGBA")
            box = src.split()[3].point(lambda v: 255 if v > 8 else 0).getbbox()
            src = src.crop(box) if box else src
            s = min(size / src.width, size / src.height)
            _logo[size] = src.resize((max(1, round(src.width * s)), max(1, round(src.height * s))), Image.LANCZOS)
        except Exception:
            _logo[size] = None
    return _logo[size]


# ------------------------------------------------------------------ backgrounds
_picture = []
_bg_cache = {}


def _picture_src():
    if not _picture:
        try:
            _picture.append(Image.open(asset("a2_rcm_shaker.png")).convert("RGB"))
        except Exception:
            _picture.append(None)
    return _picture[0]


def _gradient(w, h, top=(34, 39, 46), bottom=(18, 20, 24)):
    g = Image.linear_gradient("L").resize((w, h))
    return Image.composite(Image.new("RGB", (w, h), bottom), Image.new("RGB", (w, h), top), g)


def _background(w, h, page):
    pic = page in ("home", "work", "configure", "test", "monitor", "analyze", "help", "settings") and _picture_src() is not None
    reserve = BOTTOM_H if page in STATUS_PAGES else 0                  # the pages that show the status panel keep a strip for it under the picture
    key = (w, h, pic, reserve)
    if key not in _bg_cache:
        if len(_bg_cache) > 4:
            _bg_cache.clear()
        if pic:
            src = _picture_src()
            ah = max(100, h - BAR_H - reserve)                   # the picture fills the window between the top bar and the status strip
            s = ah / src.height                                  # fit the height so both robots are always whole
            nw, nh = max(1, round(src.width * s)), ah
            pic_im = src.resize((nw, nh), Image.LANCZOS)
            if nw >= w:                                          # narrow window: crop the sides evenly
                left = (nw - w) // 2
                pic_im = pic_im.crop((left, 0, left + w, nh))
            else:                                                # wide window: stretch the picture's edge columns outwards
                full = Image.new("RGB", (w, nh))
                pl = (w - nw) // 2
                full.paste(pic_im, (pl, 0))
                if pl > 0:
                    full.paste(pic_im.crop((0, 0, 1, nh)).resize((pl, nh)), (0, 0))
                if w - nw - pl > 0:
                    full.paste(pic_im.crop((nw - 1, 0, nw, nh)).resize((w - nw - pl, nh)), (pl + nw, 0))
                pic_im = full
            im = Image.new("RGB", (w, h), pic_im.getpixel((w // 2, 0)))     # the strip under the bar takes the picture's top colour
            im.paste(pic_im, (0, BAR_H))
            if reserve:                                                      # the status strip continues the floor: the picture's bottom row, smoothed
                fade = min(28, ah // 4)                                       # across and stretched down, with the picture fading into it
                row = pic_im.crop((0, ah - 1, w, ah)).resize((16, 1), Image.BOX).resize((w, 1), Image.BICUBIC)
                strip = row.resize((w, h - BAR_H - ah + fade))
                mask = Image.new("L", (w, h - BAR_H - ah + fade), 255)
                mask.paste(Image.linear_gradient("L").resize((w, fade)), (0, 0))
                im.paste(strip, (0, BAR_H + ah - fade), mask)
        else:
            im = _gradient(w, h)
        _bg_cache[key] = im.convert("RGBA")
    return _bg_cache[key]


# ------------------------------------------------------------------ layout and hit testing
def layout():
    """Rectangles in window pixels: the logo button, the menu panel and each menu tile."""
    rows = (len(MENU_ITEMS) + 1) // 2
    tiles = {}
    px, py = 10, BAR_H + 10
    for i, (key, _) in enumerate(MENU_ITEMS):
        c, r = i % 2, i // 2
        x0 = px + PAD + c * (TILE_W + GAP)
        y0 = py + PAD + r * (TILE_H + GAP)
        tiles[key] = (x0, y0, x0 + TILE_W, y0 + TILE_H)
    pw = PAD * 2 + TILE_W * 2 + GAP
    ph = PAD + rows * TILE_H + (rows - 1) * GAP + 8 + FOOTER_H
    return {"logo": (12, 11, 56, 55), "panel": (px, py, px + pw, py + ph), "tiles": tiles}


CONNBTN_W, CONNBTN_H, TOPSTAT_W, SIM_W = 128, 36, 250, 104
BTN_GREEN, BTN_GREEN_HOVER = (30, 107, 58, 255), (40, 139, 76, 255)           # Connect: the application's green button
BTN_SLATE, BTN_SLATE_HOVER = (74, 82, 92, 255), (96, 106, 118, 255)           # Disconnect: a quieter, neutral button (red belongs to E-STOP)


def conn_rects(w):
    """The Connect / Disconnect button at the top right of the bar, and the Simulator tag to the left of the connection status."""
    b = (w - 16 - CONNBTN_W, (BAR_H - CONNBTN_H) // 2, w - 16, (BAR_H - CONNBTN_H) // 2 + CONNBTN_H)
    st = conn_status_rect(w)
    s = (st[0] - 8 - SIM_W, 17, st[0] - 8, 49)
    return b, s


def conn_status_rect(w):
    """Where the connection status text (a coloured dot and words, no border: it is not a button) sits, just left of the button."""
    x1 = w - 16 - CONNBTN_W - 16
    return (x1 - TOPSTAT_W, 17, x1, 49)


def _inside(x, y, r):
    return r[0] <= x < r[2] and r[1] <= y < r[3]


def hit_test(x, y, menu_open, w=0, h=0):
    """'logo', 'tile:<key>', 'panel' (the menu's padding and footer), and when the window size is given
    'estop' or 'status' (the bottom-right panel); None elsewhere."""
    lay = layout()
    if _inside(x, y, lay["logo"]):
        return "logo"
    if menu_open:
        for key, r in lay["tiles"].items():
            if _inside(x, y, r):
                return "tile:" + key
        if _inside(x, y, lay["panel"]):
            return "panel"
    if w and h:
        if _inside(x, y, conn_rects(w)[0]):                     # the button only: the status text beside it is not clickable
            return "conn"
        sl = status_layout(w, h)
        if _inside(x, y, sl["estop"]):
            return "estop"
        if _inside(x, y, sl["panel"]):
            return "status"
    return None


# ------------------------------------------------------------------ version line
_describe_cache = []


def build_description():
    """git describe of the project directory when it is a git checkout, else ''."""
    if not _describe_cache:
        out = ""
        try:
            r = subprocess.run(["git", "-C", _root(), "describe", "--tags", "--always", "--dirty"],
                               capture_output=True, text=True, timeout=1.5)
            if r.returncode == 0:
                out = r.stdout.strip()
        except Exception:
            pass
        _describe_cache.append(out)
    return _describe_cache[0]


def status_text(page):
    return {"home": "A2 RCM Shaker  -  click the logo to open the menu"}.get(page, dict(MENU_ITEMS).get(page, "A2 RCM Shaker"))


# ------------------------------------------------------------------ the picture
def _card(img, rect, title, title_size, sub_size, radius=12):
    _shape(img, rect, radius, fill=PANEL, outline=PANEL_EDGE)
    x0, y0, x1, y1 = rect
    cx = (x0 + x1) // 2
    cy = (y0 + y1) // 2
    _text(img, (cx, cy - sub_size * 0.55), title, title_size, TEXT, bold=True, anchor="mm")
    _text(img, (cx, cy + title_size * 0.62), "Coming soon", sub_size, MUTED, anchor="mm")


def conn_state_of(conn):
    """'connected' / 'disconnected' / 'lost' / 'connecting' for a conn tuple (text, ok) or (text, ok, state)."""
    if len(conn) > 2 and conn[2]:
        return conn[2]
    return "connected" if conn[1] else "disconnected"


def _draw_connection(img, w, conn, hot):
    """The connection state and the button that changes it, side by side, drawn to look different: the state is plain coloured
    text with a dot (nothing to press), the button is a solid raised rectangle with a verb on it - Connect (green) or Disconnect
    (slate), greyed while it is connecting."""
    text, _ok = conn[0], conn[1]
    state = conn_state_of(conn)
    col = {"connected": ACCENT, "disconnected": RED, "lost": AMBER, "connecting": AMBER}.get(state, RED)
    sx0, sy0, sx1, sy1 = conn_status_rect(w)
    f = _font(14, True)
    shown = _fit(text, 14, TOPSTAT_W - 24, bold=True)
    try:
        tw = f.getlength(shown)
    except Exception:
        tw = 8 * len(shown)
    tx = sx1 - tw                                                        # right-aligned, the dot just before the words
    cy = (sy0 + sy1) // 2
    d = ImageDraw.Draw(img, "RGBA")
    d.ellipse([tx - 22, cy - 6, tx - 10, cy + 6], fill=col)
    _text(img, (tx, cy), shown, 14, col, bold=True, anchor="lm")
    bx0, by0, bx1, by1 = conn_rects(w)[0]
    label = {"connected": "Disconnect", "connecting": "Connecting ..."}.get(state, "Connect")
    if state == "connecting":
        fill, edge, fg = (58, 62, 68, 255), (255, 255, 255, 40), (150, 156, 162, 255)
    elif state == "connected":
        fill, edge, fg = (BTN_SLATE_HOVER if hot else BTN_SLATE), (255, 255, 255, 120 if hot else 70), (255, 255, 255, 255)
    else:
        fill, edge, fg = (BTN_GREEN_HOVER if hot else BTN_GREEN), (255, 255, 255, 140 if hot else 80), (255, 255, 255, 255)
    d.rounded_rectangle([bx0, by0 + 2, bx1, by1 + 2], radius=9, fill=(0, 0, 0, 120))      # a shadow under it: it stands off the bar
    _shape(img, (bx0, by0, bx1, by1), 9, fill=fill, outline=edge, width=1)
    if state != "connecting":
        d.line([(bx0 + 9, by0 + 2), (bx1 - 9, by0 + 2)], fill=(255, 255, 255, 70), width=1)  # the light edge along the top
    _text(img, ((bx0 + bx1) // 2, (by0 + by1) // 2), label, 15, fg, bold=True, anchor="mm")


def render(w, h, page="home", menu_open=False, hover=None, simulate=False, version=None, conn=None):
    """The whole screen as an RGB image of size (w, h). conn: (text, ok) or (text, ok, state) for the connection status and its
    Connect / Disconnect button at the top right (state: connected, disconnected, lost, connecting), or None to draw neither."""
    from . import __version__
    version = version or __version__
    w, h = max(int(w), 320), max(int(h), 240)
    img = _background(w, h, page).copy()

    # page content under the bar and the menu
    if page == "work":
        _card(img, (28, h - 28 - 120, 28 + 330, h - 28), "Work", 32, 20)
    elif page in COMING_SOON_PAGES:
        cw, ch = 460, 190
        _card(img, ((w - cw) // 2, (h - ch) // 2, (w + cw) // 2, (h + ch) // 2), dict(MENU_ITEMS)[page], 44, 24)

    # top bar with the logo button
    bar = Image.new("RGBA", (w, BAR_H), BAR)
    img.alpha_composite(bar, (0, 0))
    lay = layout()
    lx0, ly0, lx1, ly1 = lay["logo"]
    lit = menu_open or hover == "logo"
    _shape(img, lay["logo"], 9, fill=(36, 40, 45, 255), outline=ACCENT if lit else PANEL_EDGE, width=2 if lit else 1)
    lg = _logo_img(36)
    if lg is not None:
        img.alpha_composite(lg, (lx0 + (lx1 - lx0 - lg.width) // 2, ly0 + (ly1 - ly0 - lg.height) // 2))
    else:
        _text(img, ((lx0 + lx1) // 2, (ly0 + ly1) // 2), "AxD", 15, TEXT, bold=True, anchor="mm")
    _text(img, (72, BAR_H // 2), status_text(page), 19, BAR_TEXT, anchor="lm")
    cr, sr = conn_rects(w)
    if simulate:
        _shape(img, sr, 12, outline=AMBER, width=1, fill=(240, 160, 60, 30))
        _text(img, ((sr[0] + sr[2]) // 2, (sr[1] + sr[3]) // 2), "Simulator", 14, AMBER, bold=True, anchor="mm")
    if conn is not None:
        _draw_connection(img, w, conn, hover == "conn")

    # menu panel
    if menu_open:
        patch, pos = render_menu(img, hover, version)
        img.paste(patch.convert("RGBA"), pos)
    return img.convert("RGB")


def render_menu(base, hover=None, version=None, panel_alpha=None):
    """The menu panel drawn over the matching piece of base. Returns (patch RGB image, (x, y)) to place on the screen.
    panel_alpha: 0-255 opacity of the dark panel (default translucent; the launch window uses a nearly solid one so the
    panel looks the same over the picture and over an application window)."""
    from . import __version__
    version = version or __version__
    lay = layout()
    px0, py0, px1, py1 = lay["panel"]
    pw, ph = px1 - px0, py1 - py0
    fill = PANEL if panel_alpha is None else PANEL[:3] + (int(panel_alpha),)
    patch = base.crop((px0, py0, px1, py1)).convert("RGBA")
    _shape(patch, (0, 0, pw, ph), 9, fill=fill, outline=PANEL_EDGE)
    for key, label in MENU_ITEMS:
        r = tuple(v - o for v, o in zip(lay["tiles"][key], (px0, py0, px0, py0)))
        on = hover == "tile:" + key
        _shape(patch, r, 7, fill=TILE_HOVER if on else TILE, outline=ACCENT if on else TILE_EDGE, width=1)
        ic = _icon(key)
        patch.alpha_composite(ic, (r[0] + 14, r[1] + (TILE_H - ic.height) // 2))
        _text(patch, (r[0] + 14 + ic.width + 12, (r[1] + r[3]) // 2), label, 15, TEXT, anchor="lm")
    cx = pw // 2
    fy = ph - FOOTER_H + 6
    _text(patch, (cx, fy + 8), "A2 RCM Shaker Version", 12, MUTED, anchor="mm")
    _text(patch, (cx, fy + 26), "v%s" % version, 12, MUTED, anchor="mm")
    _text(patch, (cx, fy + 44), build_description() or "Apptronik Axon EtherCAT master", 12, MUTED, anchor="mm")
    return patch.convert("RGB"), (px0, py0)


# ------------------------------------------------------------------ bottom-right status panel (where QGroundControl has its compass)
STATUS_W, STATUS_H, STATUS_MARGIN = 400, 92, 12
BOTTOM_H = STATUS_H + 2 * STATUS_MARGIN                              # the strip under the picture that the panel sits in: it never covers the robots
ESTOP_W, ESTOP_H, ESTOP_PAD = 100, 38, 14
ESTOP_RED, ESTOP_RED_HOVER = (201, 42, 42, 255), (160, 30, 30, 255)


def status_layout(w, h):
    x1, y1 = w - STATUS_MARGIN, h - STATUS_MARGIN
    x0, y0 = max(0, x1 - STATUS_W), max(BAR_H, y1 - STATUS_H)
    return {"panel": (x0, y0, x1, y1), "estop": (x1 - ESTOP_PAD - ESTOP_W, y0 + ESTOP_PAD, x1 - ESTOP_PAD, y0 + ESTOP_PAD + ESTOP_H)}


def default_status():
    """What the panel shows when there is no application behind it: no bus yet."""
    return {"state": ("no bus", None), "cycle": ("", None), "pos": "", "estop": ("ESTOP ?", None)}


def _rgb(c, default=None):
    """A Tk label colour as an RGBA tuple for the dark panel: unset, black and dark grey (made for a light
    background) become the panel's text colour; the rest is lightened a little."""
    default = TEXT if default is None else default
    if not c:
        return default
    try:
        r, g, b = ImageColor.getrgb(str(c))[:3]
    except ValueError:
        return default
    if max(r, g, b) < 120 and max(r, g, b) - min(r, g, b) < 24:
        return default
    if _light:                                         # the light panel: the application's own colors read on it as they are
        return (r, g, b, 255)
    return tuple(int(v * 0.75 + 255 * 0.25) for v in (r, g, b)) + (255,)


def _fit(s, size, max_w, bold=False, mono=False):
    """s shortened with '...' until it fits max_w pixels."""
    f = _mono(size) if mono else _font(size, bold)
    try:
        if f.getlength(s) <= max_w:
            return s
        while len(s) > 4 and f.getlength(s + "...") > max_w:
            s = s[:-1]
    except Exception:
        pass
    return s + "..."


def _tight(s):
    """Runs of spaces collapsed to one, so a long readout fits the small panel."""
    return " ".join(str(s).split())


def render_status(base, w, h, snap=None, hover=None, panel_alpha=None):
    """The small bottom-right panel drawn over the matching piece of base (the full screen image, RGB): three lines on the left
    (bus state, cycles and wkc, position) and on the right the E-STOP button with the ESTOP state under it.
    Returns (patch RGB image, (x, y)) to place on the screen."""
    snap = snap or default_status()
    lay = status_layout(w, h)
    x0, y0, x1, y1 = lay["panel"]
    pw, ph = x1 - x0, y1 - y0
    patch = base.crop((x0, y0, x1, y1)).convert("RGBA")
    _shape(patch, (0, 0, pw, ph), 10, fill=PANEL if panel_alpha is None else PANEL[:3] + (int(panel_alpha),), outline=PANEL_EDGE)
    state_t, state_c = snap.get("state", ("", None))
    cycle_t, cycle_c = snap.get("cycle", ("", None))
    pos_t = snap.get("pos") or ""
    est_t, est_c = snap.get("estop", ("ESTOP ?", None))
    inner = pw - 14 - (ESTOP_W + 2 * ESTOP_PAD)                         # the left column ends where the E-STOP button's column begins
    _text(patch, (14, 20), _fit(_tight(state_t) or "no bus", 12, inner, bold=True), 12, _rgb(state_c, MUTED), bold=True, anchor="lm")
    _text(patch, (14, 44), _fit(_tight(cycle_t) or "cycles --- wkc miss --- cycle --- us", 11, inner), 11, _rgb(cycle_c), anchor="lm")
    _text(patch, (14, 68), _fit(_tight(pos_t) or "abs --- rel --- delta ---", 9, inner, mono=True), 9, MUTED, anchor="lm")
    ex0, ey0, ex1, ey1 = (v - o for v, o in zip(lay["estop"], (x0, y0, x0, y0)))
    _shape(patch, (ex0, ey0, ex1, ey1), 8, fill=ESTOP_RED_HOVER if hover == "estop" else ESTOP_RED)
    _text(patch, ((ex0 + ex1) // 2, (ey0 + ey1) // 2), "E-STOP", 14, (255, 255, 255, 255), bold=True, anchor="mm")
    _text(patch, ((ex0 + ex1) // 2, ey1 + 16), _fit(est_t, 12, ESTOP_W + 2 * ESTOP_PAD - 8, bold=True), 12, _rgb(est_c, MUTED), bold=True, anchor="mm")
    return patch.convert("RGB"), (x0, y0)
