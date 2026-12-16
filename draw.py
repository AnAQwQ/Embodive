"""Procedural illustrations of the sorting table. All dimensions are illustrative."""

import base64
import io
import math

from PIL import Image, ImageDraw


class _Pen:
    """A local origin and scale on a supersampled canvas."""

    def __init__(self, draw, x, y, scale):
        self.draw, self.x, self.y, self.scale = draw, x, y, scale

    def at(self, x, y, zoom=1):
        return _Pen(self.draw, self.x + x * self.scale, self.y + y * self.scale,
                    self.scale * zoom)

    def xy(self, x, y):
        return round(self.x + x * self.scale), round(self.y + y * self.scale)

    def box(self, x1, y1, x2, y2, r, fill, edge=None, width=1):
        self.draw.rounded_rectangle(
            (self.xy(x1, y1), self.xy(x2, y2)), round(r * self.scale), fill,
            outline=edge, width=max(1, round(width * self.scale)))

    def oval(self, x, y, rx, ry, fill, edge=None, width=1):
        self.draw.ellipse((self.xy(x - rx, y - ry), self.xy(x + rx, y + ry)),
                          fill, edge, max(1, round(width * self.scale)))

    def dot(self, x, y, r, fill, edge=None, width=1):
        self.oval(x, y, r, r, fill, edge, width)

    def line(self, points, color, width=1):
        self.draw.line([self.xy(x, y) for x, y in points], color,
                       max(1, round(width * self.scale)), joint="curve")

    def poly(self, points, color):
        self.draw.polygon([self.xy(x, y) for x, y in points], color)


def _glyph(p, char, color):
    # A tiny single-stroke alphabet keeps the labels portable without font files.
    alphabet = {
        "1": [[(-3.8, -3.5), (0.5, -6.5), (0.5, 6)], [(-3.5, 6), (4.5, 6)]],
        "2": [[(-4, -3.5), (-2.5, -6), (1, -6.5), (3.8, -5), (4.2, -2.5),
               (3, 0), (-4, 6), (4.5, 6)]],
        "3": [[(-4, -5.5), (-1, -6.5), (2, -6), (4, -4.5), (3.5, -2),
               (1.2, -.4), (-1.2, -.4), (1.5, -.4), (4, 1.3), (4, 4.3),
               (1.8, 6.2), (-1.5, 6.5), (-4.5, 5)]],
        "4": [[(2.2, 7), (2.2, -6), (1, -6), (-5, 2.7), (5.3, 2.7)]],
        "L": [[(-3.8, -6.5), (-3.8, 6), (5, 6)]],
        "M": [[(-5.5, 6.5), (-5.5, -6), (-4.8, -6), (0, 1.8),
               (4.8, -6), (5.5, -6), (5.5, 6.5)]],
        "R": [[(-4, 6.5), (-4, -6), (1.5, -6), (4, -4.3), (4, -1.3),
               (1.7, .6), (-4, .6)], [(.5, .6), (5, 6.5)]],
    }
    for path in alphabet[char]:
        p.line(path, color, 2.45)


def _table(p):
    p.box(-311, -187, 311, 196, 19, "#6d8289", "#536d77", 2)
    p.box(-311, -191, 311, 189, 19, "#b7c6c8", "#8ca5aa", 1.5)
    p.box(-304, -184, 304, 182, 14, "#f4f2eb", "#fcfcf9", 2)
    p.box(-297, -177, 297, 175, 10, "#efeee7", "#dfdfd8")
    for j in range(-5, 6):
        for i in range(-9, 10):
            x, y = i * 30, j * 28.5
            if -4 <= j <= -2 and abs(i) <= 8:
                continue
            if i % 5 == j % 5 == 0:
                p.line([(x - 3, y), (x + 3, y)], "#c6ceca", 0.85)
                p.line([(x, y - 3), (x, y + 3)], "#c6ceca", 0.85)
            else:
                p.dot(x, y, 0.65, "#c7ceca")
    for side in (-1, 1):
        for i in range(-9, 10):
            p.line([(i * 30, side * 171), (i * 30, side * (164 if i % 5 == 0 else 168))],
                   "#aebcba", 1)
        for end in (-1, 1):
            p.dot(287 * side, 165 * end, 4, "#ccd5d2", "#a5b7b6")
            p.line([(287 * side - 1, 165 * end + 1), (287 * side + 1, 165 * end - 1)],
                   "#7e969a", 1.2)


def _basket(p, name):
    # Stacked profiles show the open interior, the lip, and the near wall.
    p.box(-76, -50, 82, 68, 18, "#dcded6")
    p.box(-75, -52, 79, 65, 17, "#c3cfc8")
    p.box(-75, -57, 75, 61, 15, "#3b8781", "#326b6a", 1.2)
    p.box(-75, -58, 75, 57, 15, "#68b6aa")
    p.box(-77, -65, 77, 52, 16, "#9ed7c8", "#468f88", 1)
    p.box(-76, -65, 76, 49, 15, "#b9e6d8", "#dbf5ec", 1.5)
    p.box(-70, -59, 70, 42, 10, "#659f97", "#4b928a", 1)
    p.box(-67, -54, 67, 42, 9, "#93c1b7")
    p.box(-66, -49, 66, 42, 9, "#bbdcd0")
    p.box(-65, -46, 65, 42, 9, "#d5eae0")
    p.box(-60, -41, 60, 37, 8, "#d9eee5", "#cae3d8")
    for side in (-1, 1):
        for a in range(4):
            x = (28 + 10 * a) * side
            p.box(x - 2, -57, x + 2, -51, 1.7, "#538f88")
            p.box(x - 2, 46, x + 2, 55, 2, "#38887e")
        for y in range(-35, 34, 14):
            p.box(73 * side - 1.4, y, 73 * side + 1.4, y + 8, 1, "#79b4a8")
    p.box(-18, -60, 18, -54, 3, "#548f89")
    p.box(-16, -57, 16, -54, 2, "#8fbbb2")
    p.box(-18, 35, 18, 61, 7, "#164f51")
    p.box(-18, 33, 18, 59, 7, "#00675e", "#e6f9f3", 1)
    _glyph(p.at(0, 46, 1.12), name, "#ffffff")


def _car(p, warm):
    body, bright, dark = (("#efa42d", "#ffd36e", "#ae5420") if warm else
                          ("#e55b48", "#ff9980", "#922d35"))
    p.box(-29, -7, 29, 12, 6, "#402e2c")
    p.poly([(-27, -5), (-23, -12), (-15, -19), (6, -19), (17, -9), (27, -6),
            (28, 8), (-28, 8)], dark)
    p.poly([(-26, -6), (-16, -18), (6, -18), (19, -6)], bright)
    p.poly([(-22, -6), (-15, -15), (-7, -15), (-7, -6)], "#214054")
    p.poly([(-4, -15), (5, -15), (15, -6), (-4, -6)], "#214054")
    p.poly([(-4, -15), (5, -15), (10, -10), (-4, -12)], "#6b96a2")
    p.line([(-19, -9), (-15, -14), (-9, -14)], "#9ac6ca", 1.4)
    p.box(-29, -7, 29, 11, 5, dark)
    p.box(-29, -7, 29, 7, 5, body)
    p.line([(-26, -6), (23, -6), (27, -4)], bright, 2.1)
    p.box(22, -4, 29, .5, 1.5, "#fff3c1")
    p.box(-29, -3, -25, 1, 1, "#9d2924")
    p.line([(-6, -2), (-2, -2)], dark, 1.6)
    p.line([(-8, 6), (8, 6)], bright, 1.3)
    for x in (-17, 17):
        p.dot(x, 10, 8.4, "#192e39")
        p.dot(x, 10, 5.2, "#a2b1b8", "#e5ede9", 1.3)
        p.dot(x, 10, 2.3, "#435663")


def _camera(p):
    p.box(-22, -19, -10, -12, 2, "#475e6e")
    p.box(-8, -21, 9, -10, 3, "#253b48")
    p.box(-4, -19, 5, -15, 1, "#91a9b5")
    p.box(-27, -15, 27, 18, 5, "#1c303e", "#142933")
    p.box(-26, -15, 26, -5, 3, "#b6cacf")
    p.line([(-23, -14), (23, -14)], "#f7ffff", 1.5)
    p.box(-24, -9, -16, 14, 2, "#405663")
    p.dot(-20, -6, 2.1, "#ea6239")
    p.box(15, -12, 23, -8, 1, "#f8ffe4", "#78919b", .7)
    for size, color in [(16, "#102430"), (14.2, "#e4eceb"), (12.6, "#617b87"),
                        (11.1, "#172d41"), (8.5, "#316587"), (5.5, "#0e2336")]:
        p.dot(3, 3, size, color)
    p.dot(.5, -.5, 3.2, "#84dce4")
    p.dot(7.2, 7, 1.4, "#c6f5ff")


def _watch(p):
    p.box(-8, -29, 8, 29, 4, "#874825")
    p.box(-6, -29, 6, 28, 2, "#c68342")
    p.box(-7, -29, 7, -23, 2, "#6c4e35", "#cbad86", 2)
    p.box(-9, -21, 9, -17, 1.5, "#925526")
    p.dot(0, 21, 1.2, "#693819")
    p.dot(0, 25, 1.2, "#693819")
    p.box(15, -3, 20, 3, 1.5, "#946a39")
    p.dot(0, 1, 17.5, "#805132")
    p.dot(0, 0, 17, "#e3b770", "#fff4d8", 1.2)
    p.dot(0, 0, 14.5, "#19374a")
    for i in range(12):
        a = math.pi * i / 6
        c, s = math.cos(a), math.sin(a)
        p.line([(11 * c, 11 * s), (13 * c, 13 * s)], "#ffefc4", 1.3 if i % 3 == 0 else .8)
    p.line([(-6, -5), (0, 0), (7, -8)], "#f9f7eb", 1.9)
    p.line([(0, 0), (2, 10)], "#ff8261", 1.2)
    p.dot(0, 0, 1.8, "#f2c977")


def _hand(p, side, openness, carrying, wrist_view):
    # Parallel jaw profile. Keep the centre clear for the held object.
    gap = 29 + 12 * openness
    accent = "#008577" if side == "left" else "#3476bc"
    end = 145 if wrist_view else 85
    p.box(-15, 48, 15, end, 5, "#667b85", "#364f5b")
    p.box(-11, 49, 8, end - 1, 2, "#b2c4c8")
    p.box(-26, 43, 26, 65, 8, "#96a9b1", "#405c68", 1.5)
    p.box(-25, 44, 25, 60, 6, "#e1eaed")
    p.box(-40, 32, 40, 53, 6, "#3e5762", "#213e4a")
    p.box(-38, 34, 38, 49, 4, "#8299a3")
    p.box(-35, 37, 35, 46, 3, "#263f4c")
    for sign in (-1, 1):
        x = sign * (gap + 5)
        p.line([(x, 0), (x, 33), (sign * 31, 42), (sign * 16, 42)], "#243f4e", 12)
        p.box(x - 4, -10, x + 4, 34, 3, "#8ca2ac", "#243f4e")
        p.box(x - 3, -9, x + 2, 30, 2, "#ecf1f2")
        p.box(x - 5, -12, x + 5, 9, 2, "#223a48")
        p.box(x - 3, -10, x + 3, 6, 1, accent)
        p.dot(x, 25, 2.2, "#526976")
    p.box(-17, 30, 17, 53, 4, "#f6fbfb", "#435f6e", 1.5)
    p.box(-11, 36, 11, 40, 2, accent)
    p.dot(0, 46, 2.7, "#ecae2e" if carrying else "#627985")


def _view(name, objects, hands, holding):
    image = Image.new("RGB", (1280, 800), "#91a5aa")
    draw = ImageDraw.Draw(image)
    head = name == "head"
    cx, cy, height = (0, 0, 0) if head else hands[name][:3]
    scale = 2 if head else 2 * (2.46 - 4.9 * height)
    table = _Pen(draw, 640 - 600 * cx * scale, 400 + 570 * cy * scale, scale)
    _table(table)
    for label, x in (("L", -.29), ("M", 0), ("R", .29)):
        _basket(table.at(600 * x, -570 * .155), label)

    def project(x, y, z):
        return table.at(x * 600, -y * 570 - (135 * z if head else 0))

    marks = []
    grabbed = None
    cars = [o["id"] for o in objects if o["kind"] == "car"]
    for obj in sorted(objects, key=lambda o: (o["z"], o["id"] == holding)):
        uid, kind = obj["id"], obj["kind"]
        x, y, z = obj["x"], obj["y"], obj["z"]
        p, base = project(x, y, z), project(x, y, 0)
        in_bin = y > .06
        if uid == holding:
            grabbed = min(hands, key=lambda side: math.dist(hands[side][:3], (x, y, z)))
        width = 19 if kind == "watch" else 30
        base.oval(2, 12, width, 10, "#abcabf" if in_bin else "#d5d6cd")
        base.oval(2, 13, width - 3, 6, "#9db8b0" if in_bin else "#c1c5be")
        if kind == "car":
            _car(p, uid == min(cars))
        elif kind == "camera":
            _camera(p)
        elif kind == "watch":
            _watch(p)
        marks.append((p, uid))
    for side, (x, y, z, openness) in hands.items():
        if head or name == side:
            _hand(project(x, y, z), side, openness, grabbed == side, not head)
    for p, uid in marks:
        # A wrist view may cut through a neighbouring item. Place its badge
        # on the visible side only when its centre is still inside the image.
        if not (0 <= p.x < image.width and 0 <= p.y < image.height):
            continue
        offset_x = 20 if p.x < 35 * scale else -20
        offset_y = 32 if p.y < 45 * scale else -30
        tag = p.at(offset_x, offset_y)
        tag.dot(0, 1, 13, "#6d807d")
        tag.dot(0, 0, 13, "#00776a" if uid == holding else "#183541", "#ffffff", 1.5)
        _glyph(tag, uid, "#ffffff")

    output = io.BytesIO()
    image.resize((640, 400), Image.Resampling.LANCZOS).save(output, "PNG", compress_level=2)
    return "data:image/png;base64," + base64.b64encode(output.getvalue()).decode("ascii")


def render(objects, hands, holding) -> dict[str, str]:
    """Return three PNG data URLs for one snapshot, with no retained state."""
    return {name: _view(name, objects, hands, holding) for name in ("head", "left", "right")}
