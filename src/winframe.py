"""Geometry for the movable, resizable windows inside the launch frame. No Tk here, so it can be tested headless.

A rect is (x, y, w, h) in the parent's pixels; bounds is (x0, y0, x1, y1), the part of the parent a window may use.
"""

CURSORS = {"n": "top_side", "s": "bottom_side", "e": "right_side", "w": "left_side",
           "ne": "top_right_corner", "nw": "top_left_corner", "se": "bottom_right_corner", "sw": "bottom_left_corner"}


def fit_rect(bounds, margin=12):
    """The window that fills the bounds, leaving a margin all round."""
    x0, y0, x1, y1 = bounds
    return (x0 + margin, y0 + margin, max(1, x1 - x0 - 2 * margin), max(1, y1 - y0 - 2 * margin))


def centered_rect(bounds, fraction=0.75):
    """A window `fraction` of the bounds in each direction, centered in them (the default size of an application window)."""
    x0, y0, x1, y1 = bounds
    bw, bh = x1 - x0, y1 - y0
    w, h = max(1, round(bw * fraction)), max(1, round(bh * fraction))
    return (x0 + (bw - w) // 2, y0 + (bh - h) // 2, w, h)


def clamp_rect(rect, bounds, min_w, min_h):
    """Keep a window inside the bounds and no smaller than its minimum. When the bounds are smaller than the
    minimum the window keeps its minimum and sits at the bounds' top left (it overflows rather than shrinks)."""
    x, y, w, h = rect
    bx0, by0, bx1, by1 = bounds
    w = max(min_w, min(w, bx1 - bx0))
    h = max(min_h, min(h, by1 - by0))
    x = max(bx0, min(x, bx1 - w))
    y = max(by0, min(y, by1 - h))
    return (x, y, w, h)


def move_rect(rect, dx, dy, bounds, min_w, min_h):
    x, y, w, h = rect
    return clamp_rect((x + dx, y + dy, w, h), bounds, min_w, min_h)


def resize_rect(rect, edge, dx, dy, bounds, min_w, min_h):
    """Drag an edge or corner ('n', 's', 'e', 'w', 'ne', 'nw', 'se', 'sw') by (dx, dy) from the rect it started at.
    The opposite edges stay put; the window stays inside the bounds and above its minimum size."""
    x, y, w, h = rect
    bx0, by0, bx1, by1 = bounds
    l, t, r, b = x, y, x + w, y + h
    if "w" in edge:
        l = max(bx0, l + dx)
    if "e" in edge:
        r = min(bx1, r + dx)
    if "n" in edge:
        t = max(by0, t + dy)
    if "s" in edge:
        b = min(by1, b + dy)
    if r - l < min_w:
        if "w" in edge and "e" not in edge:
            l = r - min_w
        else:
            r = l + min_w
    if b - t < min_h:
        if "n" in edge and "s" not in edge:
            t = b - min_h
        else:
            b = t + min_h
    return (l, t, r - l, b - t)
