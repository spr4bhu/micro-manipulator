"""Ball plates, cord collets and the clamp for straightening the rod tubes. All sizes in mm."""

import os
import re

import numpy as np
import trimesh
from geometry import REFERENCE, box, cut, cylinder, union
from shapely.affinity import translate
from shapely.geometry import LineString, Point
from shapely.geometry import box as rectangle
from shapely.ops import polygonize, unary_union

BALL_SEAT = 2.1
ROD_HOLE = 2.76
TUBE_GROOVE = 2.8  # 2 mm balls, tube of about 2.5 mm outside


def outline():
    """outer shape of the original ball plate PCB, read from its Edge.Cuts"""
    t = open(os.path.join(REFERENCE, "ball_plate_outline.kicad_pcb")).read()
    segs = []
    for m in re.finditer(
        r'\(gr_line\s*\(start ([\d.\-]+) ([\d.\-]+)\)\s*\(end ([\d.\-]+) ([\d.\-]+)\)(?:(?!\(gr_).)*?"Edge\.Cuts"',
        t,
        re.S,
    ):
        a, b, c_, d = map(float, m.groups())
        segs.append(LineString([(a, b), (c_, d)]))
    for m in re.finditer(
        r'\(gr_arc\s*\(start ([\d.\-]+) ([\d.\-]+)\)\s*\(mid ([\d.\-]+) ([\d.\-]+)\)\s*\(end ([\d.\-]+) ([\d.\-]+)\)(?:(?!\(gr_).)*?"Edge\.Cuts"',
        t,
        re.S,
    ):
        x1, y1, xm, ym, x2, y2 = map(float, m.groups())
        # circle through 3 points
        A = np.array([[x1 - xm, y1 - ym], [x2 - xm, y2 - ym]]) * 2
        b = np.array([x1**2 - xm**2 + y1**2 - ym**2, x2**2 - xm**2 + y2**2 - ym**2])
        cx, cy = np.linalg.solve(A, b)
        r = np.hypot(x1 - cx, y1 - cy)
        a1, am, a2 = [np.arctan2(y - cy, x - cx) for x, y in ((x1, y1), (xm, ym), (x2, y2))]
        d = (a2 - a1 + np.pi) % (2 * np.pi) - np.pi
        dm = (am - a1 + np.pi) % (2 * np.pi) - np.pi
        if abs(dm) > abs(d) or np.sign(dm) != np.sign(d):
            d = d - np.sign(d) * 2 * np.pi
        ang = a1 + np.linspace(0, d, 16)
        pts = np.c_[cx + r * np.cos(ang), cy + r * np.sin(ang)]
        pts[0] = (x1, y1)
        pts[-1] = (x2, y2)
        segs.append(LineString(pts))
    segs = [LineString([(round(x, 4), round(y, 4)) for x, y in s.coords]) for s in segs]
    return translate(max(polygonize(unary_union(segs)), key=lambda p: p.area), -150, -80)


def ball_plate():
    thickness = 1.6
    depth = 0.4
    well = 1.0
    wdepth = 0.5
    cord = 2.25  # the well under each ball takes the glue
    o = outline()
    for x in (-8.5, 8.5):
        o = o.union(Point(x, -cord).buffer(1.25, 64))
    c = []
    for x in (-8.5, 8.5):
        c += [
            cylinder((x, 0, thickness - depth), (x, 0, thickness + 1), BALL_SEAT / 2, 96),
            cylinder((x, 0, thickness - depth - wdepth), (x, 0, thickness - depth + 0.01), well / 2, 96),
        ]
        c += [cylinder((x, y, -1), (x, y, thickness + 1), 0.7, 96) for y in (-cord, cord)]
    c += [cylinder((x, y, -1), (x, y, thickness + 1), 1.2, 96) for x in (-4.75, 4.75) for y in (0, 3)]
    return cut(trimesh.creation.extrude_polygon(o, height=thickness), *c)


def cord_collet():
    w, zk = 5.0, 2.45
    b = (
        Point(0, 1)
        .buffer(w / 2, 64)
        .union(Point(0, -1).buffer(w / 2, 64))
        .union(rectangle(-w / 2, -1, w / 2, 1))
        .difference(Point(0, 0).buffer(ROD_HOLE / 2, 64))
    )
    for s in (1, -1):
        b = b.difference(Point(0, s * zk).buffer(0.5, 48)).difference(
            rectangle(-0.4, zk if s > 0 else -4, 0.4, 4 if s > 0 else -zk)
        )
    return trimesh.creation.extrude_polygon(b, 3.0)


def clamp_bar(top):
    """two bars with a half-round groove; the bottom bars join end to end with a half-lap"""
    L, W, H, LAP = 96, 18, 10, 14

    def cone(x, y, z, flip=False):
        k = trimesh.creation.cone(radius=3.3, height=3.3, sections=48)
        if flip:
            k.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
        k.apply_translation([x, y, z])
        return k

    m = cut(box(-L / 2, L / 2, -W / 2, W / 2, 0, H), cylinder((-L, 0, H + 0.1), (L, 0, H + 0.1), TUBE_GROOVE / 2, 96))
    for x in (-28, 28):
        for y in (-5.5, 5.5):
            m = cut(m, cylinder((x, y, -1), (x, y, H + 1), 1.7 if top else 1.4, 96))
            if top:
                m = cut(m, cone(x, y, 0))
    if not top:
        m = union([m, box(L / 2 - 0.01, L / 2 + LAP, -W / 2, W / 2, 0, 4.9)])
        m = cut(m, box(-L / 2 - 0.1, -L / 2 + LAP + 0.1, -W / 2 - 1, W / 2 + 1, -1, 5.1))
        for y in (-5.5, 5.5):
            m = cut(
                m,
                cylinder((L / 2 + LAP / 2, y, -1), (L / 2 + LAP / 2, y, 6), 1.4, 96),
                cylinder((-L / 2 + LAP / 2, y, 3), (-L / 2 + LAP / 2, y, H + 1), 1.7, 96),
                cone(-L / 2 + LAP / 2, y, H, True),
            )
    return m
