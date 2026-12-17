"""The pictures on the Robots page.

Each robot type has a photo in images/robots/<id>.png (torso_arm.png, a2_biped.png, a2_5_wheelbase.png, a3.png, a3_wheelbase.png): the robot on a
white background, 300 x 420. The robots look alike, so the label of the type (A2, A2.5, A3) is drawn on the picture here, not baked into the file;
replacing a photo keeps the label. When a photo is missing a line drawing of the robot is used instead (black line art on white, like the airframe
pictures in QGroundControl). Pillow only, no Tk.
"""
import os

from PIL import Image, ImageDraw, ImageFont

from . import launcher as L
from . import robots as R

W, H = 220, 176                                  # the design grid the line drawings are laid out on
INK, PAPER = (24, 28, 33), (255, 255, 255)
PHOTO_W, PHOTO_H = 300, 420                      # the size of the photo files


def _root():
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _custom(rid, w, h, bg, root=None):
    """The photo of the robot, images/robots/<id>.png under the project (or under `root`), fitted into w x h on bg; None when there is none."""
    path = os.path.join(root or _root(), "images", "robots", rid + ".png")
    if not os.path.exists(path):
        return None
    try:
        im = Image.open(path).convert("RGBA")
        s = min(w / im.width, h / im.height)
        im = im.resize((max(1, int(im.width * s)), max(1, int(im.height * s))), Image.LANCZOS)
        out = Image.new("RGB", (w, h), bg)
        out.paste(im, ((w - im.width) // 2, (h - im.height) // 2), im)
        return out
    except Exception:
        return None


def _font(px):
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf", px)
    except OSError:
        return L._font(px, True)


def _tag(im, label, ink):
    """The label of the robot type in the top left corner of the picture."""
    if label:
        w, h = im.size
        ImageDraw.Draw(im).text((max(3, round(w * 0.045)), max(2, round(h * 0.03))), label, font=_font(max(9, round(h * 0.085))), fill=ink)
    return im


def render(rid: str, w: int = W, h: int = H, ink=INK, bg=PAPER, photos: bool = True) -> Image.Image:
    """The picture of a robot type at w x h (RGB), with its label. An unknown id draws an empty frame with a question mark.
    photos=False draws the line art even where a photo exists."""
    r = R.robot(rid)
    label = r.tag if r else "?"
    if photos:
        custom = _custom(rid, w, h, bg)
        if custom is not None:
            return _tag(custom, label if r else "", ink)
    ss = 4
    sc = min(w / float(W), h / float(H))                       # the drawing keeps its proportions and is centered in w x h
    k = ss * sc
    ox, oy = (w - W * sc) / 2.0 * ss, (h - H * sc) / 2.0 * ss
    im = Image.new("RGB", (w * ss, h * ss), bg)
    d = ImageDraw.Draw(im)
    lw = max(2, int(round(4.5 * k)))

    def P(x, y):
        return (ox + x * k, oy + y * k)

    def line(*pts):
        seq = [P(pts[i], pts[i + 1]) for i in range(0, len(pts), 2)]
        d.line(seq, fill=ink, width=lw, joint="curve")
        for p in seq:
            d.ellipse([p[0] - lw / 2, p[1] - lw / 2, p[0] + lw / 2, p[1] + lw / 2], fill=ink)

    def circle(cx, cy, rad, fill=False):
        d.ellipse([P(cx - rad, cy - rad), P(cx + rad, cy + rad)], outline=ink, width=lw, fill=ink if fill else None)

    def box(x0, y0, x1, y1, rad=6):
        d.rounded_rectangle([P(x0, y0), P(x1, y1)], radius=rad * k, outline=ink, width=lw)

    def head(cx=110, cy=34, rad=14):
        circle(cx, cy, rad)
        line(cx - 7, cy, cx + 7, cy)                         # the visor

    def torso(x0=82, y0=54, x1=138, y1=112):
        box(x0, y0, x1, y1, 10)
        circle(x0, y0 + 10, 5)
        circle(x1, y0 + 10, 5)

    def arm_down(side=-1, sx=82, sy=64):
        x = sx if side < 0 else 220 - sx
        line(x, sy, x + side * 12, sy + 28, x + side * 14, sy + 54)
        circle(x + side * 12, sy + 28, 4, True)

    def arm_out(sx=138, sy=64):                              # the working arm: up and out, to a hand
        line(sx, sy, sx + 34, sy + 8, sx + 62, sy + 30)
        circle(sx + 34, sy + 8, 4, True)
        line(sx + 62, sy + 30, sx + 68, sy + 22)
        line(sx + 62, sy + 30, sx + 70, sy + 36)

    def legs(top=112, bottom=160, hip=14):
        for side in (-1, 1):
            x = 110 + side * hip
            line(x, top, x - side * 3, (top + bottom) / 2 + 4, x - side * 2, bottom)
            circle(x - side * 3, (top + bottom) / 2 + 4, 4, True)
            line(x - side * 2, bottom, x - side * 2 + side * 14, bottom)

    def base():
        box(48, 126, 172, 152, 8)
        circle(72, 160, 9)
        circle(148, 160, 9)
        line(100, 112, 100, 126)
        line(120, 112, 120, 126)

    if rid not in ("a2_5_wheelbase", "a3_wheelbase"):
        line(10, 162, 210, 162)                              # the floor
    if rid == "torso_arm":
        box(78, 134, 142, 152, 4)                            # the mount
        line(100, 112, 100, 134)
        line(120, 112, 120, 134)
        head(); torso(); arm_down(-1); arm_out()
    elif rid in ("a2_biped", "a3"):
        tall = rid == "a3"
        if tall:
            line(110, 48, 110, 54)                           # a neck
        head(110, 30 if tall else 34); torso(80 if tall else 82, 54, 140 if tall else 138, 112)
        arm_down(-1, 80 if tall else 82); arm_down(1, 80 if tall else 82)
        legs(112, 160, 16 if tall else 14)
    elif rid in ("a2_5_wheelbase", "a3_wheelbase"):
        line(10, 169, 210, 169)
        base(); head(); torso(); arm_down(-1); arm_out()
    else:
        box(40, 20, 180, 150, 12)
    if label:
        d.text(P(10, 8), label, font=_font(int(22 * k)), fill=ink)
    return im.resize((w, h), Image.LANCZOS)
