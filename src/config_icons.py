"""The icons on the Configure sidebar: white line icons like QGroundControl's, drawn with Pillow (no files, no Tk).

Icons that already exist for the launch menu are reused (robots, home, test, monitor, parameters); the rest are drawn here on the same
100 x 100 grid, at 4x and shrunk, so they look the same.
"""
import math

from PIL import Image, ImageDraw

from . import launcher as L

_REUSE = {"robots": "work", "home": "home", "test": "test", "monitor": "monitor", "parameters": "configure"}
KINDS = ("overview", "robots", "ports", "select", "battery", "collision", "failsafes", "failure", "drive_modes", "joystick", "motors", "move", "joint", "radio",
         "home", "sensors", "lidar", "imu", "parameters", "firmware", "test", "monitor")
_cache = {}


def icon(kind: str, size: int = 22, color=(236, 238, 240, 255), weight: int = 7) -> Image.Image:
    """An RGBA icon of the given kind (see KINDS) at size x size."""
    if kind in _REUSE:
        return L._icon(_REUSE[kind], size, color, weight)
    key = (kind, size, color, weight)
    if key in _cache:
        return _cache[key]
    S = 4
    n = size * S
    k = n / 100.0
    im = Image.new("RGBA", (n, n), color[:3] + (0,))
    d = ImageDraw.Draw(im)
    lw = max(2, int(round(weight * k)))

    def pt(x, y):
        return (x * k, y * k)

    def line(*pts, closed=False):
        seq = [pt(pts[i], pts[i + 1]) for i in range(0, len(pts), 2)]
        if closed:
            seq.append(seq[0])
        d.line(seq, fill=color, width=lw, joint="curve")
        for p in seq:
            d.ellipse([p[0] - lw / 2, p[1] - lw / 2, p[0] + lw / 2, p[1] + lw / 2], fill=color)

    def rr(x0, y0, x1, y1, r, fill=False):
        d.rounded_rectangle([x0 * k, y0 * k, x1 * k, y1 * k], radius=r * k, outline=color, width=lw, fill=color if fill else None)

    def ring(cx, cy, r, fill=False):
        d.ellipse([(cx - r) * k, (cy - r) * k, (cx + r) * k, (cy + r) * k], outline=color, width=lw, fill=color if fill else None)

    def arc(cx, cy, r, a0, a1):
        d.arc([(cx - r) * k, (cy - r) * k, (cx + r) * k, (cy + r) * k], a0, a1, fill=color, width=lw)

    if kind == "overview":                                   # a page of lines
        rr(22, 8, 78, 92, 8)
        for y in (34, 52, 70):
            line(34, y, 66, y)
    elif kind == "select":                                   # a checked box and a list
        rr(8, 14, 38, 44, 5)
        line(15, 29, 22, 37, 33, 21)
        line(50, 29, 92, 29)
        rr(8, 56, 38, 86, 5)
        line(50, 71, 92, 71)
    elif kind == "move":                                     # a double-headed arrow with a ring above: a motor moving both ways
        line(14, 62, 86, 62)
        line(28, 48, 14, 62, 28, 76)
        line(72, 48, 86, 62, 72, 76)
        ring(50, 30, 12)
    elif kind == "joint":                                    # two links around a pivot
        ring(50, 50, 11)
        line(42, 58, 16, 84); line(58, 42, 84, 16)
        ring(14, 86, 7, fill=True); ring(86, 14, 7, fill=True)
    elif kind == "joint":                                    # two links around a pivot
        d.ellipse([40, 40, 60, 60], outline=color, width=w)
        d.line([(50, 50), (18, 82)], fill=color, width=w); d.line([(50, 50), (82, 20)], fill=color, width=w)
        d.ellipse([10, 74, 26, 90], fill=color); d.ellipse([74, 12, 90, 28], fill=color)
    elif kind == "battery":
        rr(10, 30, 78, 70, 7)
        d.rectangle([78 * k, 42 * k, 90 * k, 58 * k], fill=color)
        for x in (20, 38, 56):
            d.rectangle([x * k, 40 * k, (x + 10) * k, 60 * k], fill=color)
    elif kind == "collision":                                # a target
        ring(50, 50, 40)
        ring(50, 50, 22)
        ring(50, 50, 5, True)
    elif kind == "failsafes":                                # a circled exclamation mark
        ring(50, 50, 40)
        line(50, 26, 50, 54)
        ring(50, 70, 3, True)
    elif kind == "failure":                                  # a warning triangle
        line(50, 12, 92, 84, 8, 84, closed=True)
        line(50, 38, 50, 60)
        ring(50, 72, 3, True)
    elif kind == "drive_modes":                              # a waveform
        line(6, 50, 20, 50, 30, 22, 42, 78, 54, 22, 66, 78, 76, 50, 94, 50)
    elif kind == "joystick":                                 # a gamepad
        rr(8, 32, 92, 72, 18)
        line(30, 42, 30, 62)
        line(20, 52, 40, 52)
        ring(66, 47, 4, True)
        ring(77, 58, 4, True)
    elif kind == "motors":                                   # a motor with its shaft
        rr(22, 26, 66, 74, 8)
        line(66, 50, 92, 50)
        line(10, 38, 10, 62)
        line(10, 50, 22, 50)
    elif kind == "ports":                                    # two linked loops
        rr(8, 36, 56, 66, 15)
        rr(44, 36, 92, 66, 15)
    elif kind == "radio":                                    # an antenna and its waves
        line(50, 58, 50, 92)
        ring(50, 52, 5, True)
        arc(50, 52, 20, 205, 335)
        arc(50, 52, 36, 205, 335)
    elif kind == "sensors":                                  # a sensor with signal arcs
        ring(50, 50, 10, True)
        arc(50, 50, 26, 150, 210)
        arc(50, 50, 26, -30, 30)
        arc(50, 50, 42, 150, 210)
        arc(50, 50, 42, -30, 30)
    elif kind == "lidar":                                    # a scanner on its base with a fan of rays
        rr(34, 62, 66, 88, 6)
        arc(50, 62, 14, 180, 360)
        line(50, 44, 50, 12)
        line(38, 48, 14, 24)
        line(62, 48, 86, 24)
    elif kind == "imu":                                      # a chip with its three axes
        rr(12, 44, 52, 84, 6)
        line(32, 64, 32, 14)
        line(32, 64, 88, 64)
        line(32, 64, 66, 34)
    elif kind == "firmware":                                 # an arrow into a tray
        line(50, 10, 50, 56)
        line(30, 38, 50, 58, 70, 38)
        line(14, 62, 14, 88, 86, 88, 86, 62)
    else:                                                    # an unknown kind: an empty square
        rr(16, 16, 84, 84, 6)
    im = im.resize((size, size), Image.LANCZOS)
    _cache[key] = im
    return im
