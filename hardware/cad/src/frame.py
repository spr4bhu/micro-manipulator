"""Motor mount x3, middle block, base, board brackets. All sizes in mm.
Mount frame: motor shaft = z axis, horn side = +z, plate z -17.5..-10.5. World frame: middle block = cube 0..34.5, gravity -z."""

import os

import numpy as np
import trimesh
from geometry import ACTUATORS, REFERENCE, box, cut, cylinder, moved, placement, union, vertical_cylinder
from shapely.geometry import LineString, Point, Polygon
from shapely.geometry import box as rectangle
from shapely.ops import unary_union

rotation = trimesh.transformations.rotation_matrix


def extrude(p, z0, z1):
    ps = [p] if p.geom_type == "Polygon" else [g for g in p.geoms]
    o = []
    for q in ps:
        m = trimesh.creation.extrude_polygon(q, z1 - z0, engine="earcut")
        m.apply_translation([0, 0, z0])
        o.append(m)
    return union(o) if len(o) > 1 else o[0]


def round_corners(p, r):
    return p.buffer(-r).buffer(2 * r).buffer(-r)


def rod(a, b, r, s=48):
    return cylinder(a, b, r, s)


def cone(p, ax, r0, r1, h):
    """cone frustum from p (radius r0) along ax (radius r1 at h)"""
    a = np.array(ax, float)
    a /= np.linalg.norm(a)
    c = np.r_[
        [[r * np.cos(t), r * np.sin(t), z] for r, z in ((r0, 0), (r1, h)) for t in np.linspace(0, 2 * np.pi, 49)[:-1]]
    ]
    m = trimesh.convex.convex_hull(c)
    M = trimesh.geometry.align_vectors([0, 0, 1], a)
    m.apply_transform(M)
    m.apply_translation(p)
    return m


def countersink(p, ax, L=30, up=60, d=3.5, head=6.6):
    """M3 countersunk hole: p = centre of the head's flat top, ax = driving direction. Head sits 0.2 below flush."""
    p, a = np.array(p, float), np.array(ax, float)
    q = p + a * 0.2
    return union(
        [
            rod(p - a * 0.01, p + a * L, d / 2),
            cone(q, a, head / 2, d / 2, (head - d) / 2),
            rod(p - a * up, q + a * 0.001, head / 2),
        ]
    )


def insert_hole(p, ax, depth=14, d=3.5, l=5.5, pilot=3.3):
    """M3 brass insert_hole hole, tight, melted in with a soldering iron: 3.5 x 5.5 (inserts M3x4 to x5), then free room for the screw tip"""
    p, a = np.array(p, float), np.array(ax, float)
    return union(
        [rod(p - a, p + a * l, d / 2), rod(p, p + a * depth, pilot / 2), cone(p - a * 0.01, a, d / 2 + 0.4, d / 2, 0.4)]
    )


# ================================================================ mount
PLATE_BOTTOM, PLATE_TOP = -17.5, -10.5
FOOT_X, FOOT_Y = 30.0, 25.5  # plate; foot holes at (+-FOOT_X,FOOT_Y)
CHIP_Z = -4.65
MAGNET_GAP = 0.9
CHIP_HEIGHT = 1.6
BOARD_FRONT_X = -(31.5 + MAGNET_GAP + CHIP_HEIGHT)  # chip centre height; board front face
BT, BWID, BOARD_HEIGHT = 1.5, 23.3, 22.9
TAB_IN = [(-17, -25.5), (0, -25.5)]
TAB_OUT = [(-17, -42.5), (-3, -42.5)]
DOWELS = [(-8.5, -25.5), (-8.5, -42.5)]
TAB_RAISE = 2.0
TAB_IN_DEPTH, TAB_OUT_DEPTH = (
    9.6,
    7.6,
)  # M3x16 in the block: 5.5 insert_hole + free room. Deeper holes run into each other and the block cracks
GROOVE = (2.5, 42.25)  # depth (was 2.0: the pin rubbed), pin travel each way (stop to stop 84.5 deg, as the original)


def mount():
    body = rectangle(-23.5, -23.5, 23.5, 21.5)
    tab = Polygon(
        [
            (-21, -46.5),
            (1.5, -46.5),
            (6, -36),
            (12, -28),
            (23.5, -20),
            (23.5, 0),
            (-23.5, 0),
            (-23.5, -21),
            (-21, -21.6),
        ]
    )
    foot = rectangle(-FOOT_X - 6, 18.5, FOOT_X + 6, 31)
    arms = unary_union([rectangle(-39, 12.4, -20, 19), rectangle(-39, -19, -20, -12.4)])
    gus = unary_union(
        [
            Polygon([(-38, 19), (-36, 31), (-20, 31), (-20, 15)]),
            Polygon([(FOOT_X + 6, 19), (23.5, 4), (20, 25)]),
            Polygon([(-37, -19), (-23.5, -21), (-20, -15)]),
        ]
    )
    plan = (
        round_corners(unary_union([body, tab, foot, arms, gus]), 1.5)
        .difference(rectangle(-60, -12.3, -30.6, 12.3))
        .difference(rectangle(-60, -60, -21.1, -19.3))
    )  # slot for the encoder board
    m = [extrude(plan, PLATE_BOTTOM, PLATE_TOP)]
    keepr = Point(0, 0).buffer(33.2, 64)
    # raised rims, everywhere outside the magnets' path: stiffer foot, 9 mm thick tab end (keeps screw tips apart inside the block)
    m.append(
        extrude(
            rectangle(-FOOT_X - 6, 22, FOOT_X + 6, 31).difference(keepr).buffer(-1.2).buffer(1.2),
            PLATE_TOP - 0.5,
            PLATE_TOP + 3,
        )
    )
    m.append(extrude(tab.intersection(rectangle(-30, -60, 30, -34.6)), PLATE_TOP - 0.5, PLATE_TOP + TAB_RAISE))
    # encoder posts: two solid columns beside the board, with 4 landings in front of it. The board is screwed on from BEHIND.
    for s in (1, -1):
        yy = lambda a, b: (min(s * a, s * b), max(s * a, s * b))
        col = rectangle(-39, yy(12.3, 19)[0], -29, yy(12.3, 19)[1]).difference(Point(0, 0).buffer(32.6, 64))
        m.append(extrude(col, PLATE_BOTTOM, PLATE_TOP + 0.01))
        m.append(extrude(col, PLATE_TOP - 0.1, CHIP_Z + BOARD_HEIGHT / 2 + 0.6))
        up = rectangle(-39, yy(12.3, 19)[0], -24.5, yy(12.3, 19)[1])
        m.append(extrude(up, -1.6, CHIP_Z + BOARD_HEIGHT / 2 + 0.6))  # above the magnets the column gets deeper
        m.append(
            extrude(
                rectangle(BOARD_FRONT_X, yy(4.4, 13)[0], -24.5, yy(4.4, 13)[1]),
                CHIP_Z + 4.6,
                CHIP_Z + BOARD_HEIGHT / 2 + 0.6,
            )
        )  # upper landing
        web = rectangle(BOARD_FRONT_X + 2.4, yy(10.2, 13)[0], -29, yy(10.2, 13)[1]).difference(
            Point(0, 0).buffer(32.6, 64)
        )
        m.append(extrude(web, PLATE_BOTTOM, CHIP_Z + 8))  # joins landings, 1.4 mm behind the board: parts stay free
        m.append(
            extrude(rectangle(BOARD_FRONT_X, yy(4.4, 13)[0], -26, yy(4.4, 13)[1]), PLATE_BOTTOM, PLATE_TOP)
        )  # lower landing
        m.append(
            extrude(
                rectangle(BOARD_FRONT_X, yy(4.4, 13)[0], -29, yy(4.4, 13)[1]).difference(Point(0, 0).buffer(32.6, 64)),
                PLATE_TOP - 0.1,
                PLATE_TOP + 0.9,
            )
        )
    b = union(m)
    c = []
    ga = np.radians(np.linspace(180 - GROOVE[1], 180 + GROOVE[1], 90))
    arc = lambda r: np.c_[r * np.cos(ga), r * np.sin(ga)]
    g = unary_union([LineString(arc(13)).buffer(1.03, 32), Polygon(np.r_[arc(15.5), arc(9)[::-1]])])
    c.append(
        extrude(g, PLATE_TOP - GROOVE[0], PLATE_TOP + 5)
    )  # limit-pin groove, same ends as the original (sets the 84.5 deg travel)
    c.append(rod([0, 0, PLATE_BOTTOM - 1], [0, 0, PLATE_TOP + 1], 11.2, 160))
    c.append(cone([0, 0, PLATE_BOTTOM - 0.01], [0, 0, 1], 11.7, 11.2, 0.5))  # 22.4 bore for the 22 mm motor boss
    for x, y in ((-15.5, 15.5), (-15.5, -15.5), (15.5, 15.5)):
        c.append(countersink([x, y, PLATE_TOP], [0, 0, -1], up=30))
    c += [
        rod([15.5, -15.5, PLATE_BOTTOM - 1], [15.5, -15.5, PLATE_TOP + 1], 1.75),
        rod([15.5, -15.5, PLATE_BOTTOM + 2.4], [15.5, -15.5, PLATE_TOP + 5], 4),
    ]  # M3x6 in the deep pocket, as before
    for x, y in TAB_IN:
        c.append(countersink([x, y, PLATE_TOP], [0, 0, -1], up=8))
    for x, y in TAB_OUT:
        c.append(countersink([x, y, PLATE_TOP + TAB_RAISE], [0, 0, -1], up=8))
    for x, y in DOWELS:
        c += [
            rod([x, y, PLATE_BOTTOM - 1], [x, y, PLATE_BOTTOM + 2.9], 1.075, 40),
            cone([x, y, PLATE_BOTTOM - 0.01], [0, 0, 1], 1.5, 1.075, 0.45),
        ]
    for s in (1, -1):
        c.append(countersink([s * FOOT_X, FOOT_Y, PLATE_TOP], [0, 0, -1], up=30))
    for s in (1, -1):
        for z in (CHIP_Z + 8, CHIP_Z - 8):
            c += [
                rod([BOARD_FRONT_X - 1, s * 8, z], [BOARD_FRONT_X + 9.5, s * 8, z], 1.35),
                rod([BOARD_FRONT_X - 1, s * 8, z], [BOARD_FRONT_X + 2.4, s * 8, z], 1.6),
                cone([BOARD_FRONT_X + 2.39, s * 8, z], [1, 0, 0], 1.6, 1.35, 0.3),
            ]
        c.append(
            box(BOARD_FRONT_X - 0.1, BOARD_FRONT_X + 2.4, *sorted((s * 3, s * 12.2)), CHIP_Z - 6.2, CHIP_Z + 6.4)
        )  # small parts on the board's front
    c.append(
        box(BOARD_FRONT_X - 0.1, BOARD_FRONT_X + 2.4, -5.6, 5.6, -18, CHIP_Z + BOARD_HEIGHT / 2 + 2)
    )  # free strip for both pin rows
    old = trimesh.load(os.path.join(REFERENCE, "motor_mount_original.stl"))
    c.append(
        cut(box(0.6, 40, -50, 0, PLATE_BOTTOM - 1, 10), old)
    )  # rod side: exactly the original outline, the rods need it
    return cut(b, *c)


# ================================================================ middle block
def block():
    b = trimesh.load(os.path.join(REFERENCE, "base_block_original.stl"))
    F = 34.5
    fill = []
    c = []
    for i in range(3):
        A = placement(*ACTUATORS[i])
        L = lambda x, y, z: (A @ np.array([x, y, z, 1.0]))[:3]
        for x, y in TAB_IN + TAB_OUT + DOWELS + [(-8.5, -37)]:
            fill.append(rod(L(x, y, PLATE_BOTTOM), L(x, y, PLATE_BOTTOM - 14.5), 2.3, 24))
    b = union(
        [b]
        + [
            cut(
                f,
            )
            for f in fill
        ]
    )
    b = trimesh.boolean.intersection([b, box(0, F, 0, F, 0, F)], engine="manifold")
    for i in range(3):
        A = placement(*ACTUATORS[i])
        L = lambda x, y, z: (A @ np.array([x, y, z, 1.0]))[:3]
        n = -A[:3, 2]
        for x, y in TAB_IN:
            c.append(insert_hole(L(x, y, PLATE_BOTTOM), n, TAB_IN_DEPTH))
        for x, y in TAB_OUT:
            c.append(insert_hole(L(x, y, PLATE_BOTTOM), n, TAB_OUT_DEPTH))
        for x, y in DOWELS:
            c += [
                rod(L(x, y, PLATE_BOTTOM + 1), L(x, y, PLATE_BOTTOM - 5.5), 1.05, 40),
                cone(L(x, y, PLATE_BOTTOM + 0.01), n, 1.45, 1.05, 0.4),
            ]
    return cut(b, *c)


# ================================================================ base
FLOOR_TOP, FLOOR_THICKNESS = -64.0, 7.0  # floor top, floor thickness
diagonal = lambda u, v: np.array([-u + v, -u - v]) / np.sqrt(2)  # u = away from the stage, v = sideways
FEET = [(-47, 64), (52, 26), (-51, -13), (20, -54)]  # carry the machine: right under the towers (stiffness)
BRACKET_U = 66.0
BRACKET_V = 66.0
BRACKET_FOOT = 32.0  # panel: back face at u=BRACKET_U, feet at v=+-BRACKET_V reaching BRACKET_FOOT towards the motors
SUPPORT_FEET = [
    tuple(diagonal(BRACKET_U - 6, -BRACKET_V)),
    tuple(diagonal(BRACKET_U - 6, BRACKET_V)),
]  # far feet: 0.6 mm off the table, only stop it tipping backwards
strip = lambda a, b, w: LineString([a, b]).buffer(w / 2)


def foot_point(i, s):
    return (placement(*ACTUATORS[i]) @ np.array([s * FOOT_X, FOOT_Y, PLATE_BOTTOM, 1.0]))[:3]


def base():
    zb = FLOOR_TOP - FLOOR_THICKNESS
    p1 = rectangle(-52, -16, -41 - 1.8, 69)
    p2 = rectangle(5, -53, 34.4, -42.9)
    p3 = rectangle(-16, 14, 58, 34.4)
    pad = [
        Polygon(
            [
                diagonal(BRACKET_U - BRACKET_FOOT - 1, s * (BRACKET_V - 17)),
                diagonal(BRACKET_U - BRACKET_FOOT - 1, s * (BRACKET_V + 17)),
                diagonal(BRACKET_U + 5, s * (BRACKET_V + 17)),
                diagonal(BRACKET_U + 5, s * (BRACKET_V - 17)),
            ]
        )
        for s in (1, -1)
    ]
    net = [
        strip((-47, -10), diagonal(BRACKET_U - 10, -BRACKET_V), 17),
        strip((18, -49), diagonal(BRACKET_U - 14, BRACKET_V), 17),
        strip(diagonal(BRACKET_U - 4, -BRACKET_V), diagonal(BRACKET_U - 4, BRACKET_V), 12),
        strip((-47, -10), (18, -49), 15),
        strip((-47, 63), (52, 28), 15),
        strip((-47, -10), (-47, 63), 16),
        strip((30, -48), (58, 0), 14),
        strip((58, 0), (52, 26), 14),
        strip((30, -48), (45, 26), 12),
        strip((-47, -10), (-8, 26), 12),
    ] + pad
    plan = (
        unary_union(
            net + [p1.buffer(4), p2.buffer(4), p3.buffer(3)] + [Point(p).buffer(10) for p in FEET + SUPPORT_FEET]
        )
        .buffer(6)
        .buffer(-6)
    )
    plan = unary_union([plan, round_corners(rectangle(32, -37, 63, -6), 4)])
    m = [extrude(plan, zb, FLOOR_TOP)]
    f = FLOOR_TOP - 1
    hull = trimesh.convex.convex_hull
    # tower 1: under mount 1's foot, a wall with a big window for motor 1's wires
    w1 = hull(np.array([[x, y, z] for y in (-16, 69) for x, z in ((-42.9, f), (-60, f), (-53, 34.5), (-42.9, 34.5))]))
    win = hull(
        np.array(
            [
                [x, y, z]
                for x in (-70, -30)
                for y, z in ((-4, FLOOR_TOP + 9), (59, FLOOR_TOP + 9), (59, -8), (36, 15), (19, 15), (-4, -8))
            ]
        )
    )
    m.append(cut(w1, win))
    # tower 2: behind mount 2's foot
    w2 = hull(
        np.array(
            [
                [x, y, z]
                for x, y, z in [
                    (34.5, -43.2, f),
                    (34.5, -60, f),
                    (2, -43.2, f),
                    (2, -60, f),
                    (34.5, -43.2, 57),
                    (34.5, -52.5, 57),
                    (20, -43.2, 57),
                    (20, -52.5, 57),
                ]
            ]
        )
    )
    m.append(w2)
    # low wall 3: behind mount 3's foot, with two lugs beside the motor
    m.append(box(-15.5, 57.5, 13, 34.5, f, -52.6))
    for x0, x1 in ((-15.5, -2.6), (44.6, 57.5)):
        m.append(hull(np.array([[x, y, z] for x in (x0, x1) for y, z in ((8, f), (34.5, f), (34.5, -40), (20, -40))])))
    b = union(m)
    c = []
    for i in range(3):
        n = -placement(*ACTUATORS[i])[:3, 2]
        for s in (1, -1):
            c.append(insert_hole(foot_point(i, s), n, 14.5))
    # windows / lightening
    c.append(
        hull(
            np.array(
                [
                    [x, y, z]
                    for y in (-80, -30)
                    for x, z in ((12.5, FLOOR_TOP + 10), (24.5, FLOOR_TOP + 10), (24.5, -22), (19.5, -14), (15.5, -22))
                ]
            )
        )
    )
    c.append(
        hull(
            np.array(
                [
                    [x, y, z]
                    for y in (5, 45)
                    for x, z in ((3, FLOOR_TOP + 4), (39, FLOOR_TOP + 4), (39, -56), (36, -54.4), (6, -54.4), (3, -56))
                ]
            )
        )
    )
    for x in (39.35, 55.35):
        for y in (-29.5, -13.5):
            c.append(vertical_cylinder(x, y, zb - 1, FLOOR_TOP + 1, 4.2))  # screwdriver holes for encoder 2
    c.append(vertical_cylinder(47.35, -21.5, zb - 1, FLOOR_TOP + 1, 3))
    for p in FEET:
        c.append(vertical_cylinder(p[0], p[1], zb - 1, zb + 1.2, 6.25))  # 12 mm stick-on rubber feet
    for p in SUPPORT_FEET:
        c.append(vertical_cylinder(p[0], p[1], zb - 1, zb + 1.8, 6.25))
    for u, v in BRACKET_SCREWS:
        q = diagonal(u, v)
        c.append(insert_hole([q[0], q[1], FLOOR_TOP], [0, 0, -1], 6.2, l=5.5))
    for u, v in ((BRACKET_U - 5, -30), (BRACKET_U - 5, 30)):  # zip-tie tunnels
        q = diagonal(u, v)
        t = box(-20, 20, -1.6, 1.6, FLOOR_TOP - 4, FLOOR_TOP - 1.8)
        t.apply_transform(rotation(np.pi / 4, [0, 0, 1]))
        t.apply_translation([q[0], q[1], 0])
        c.append(t)
    b = cut(b, *c)
    return max(b.split(only_watertight=False), key=lambda x: x.volume)


# ================================================================ two board brackets. Outer frame: X = v, Y = up from the base floor, Z = outward (u-BRACKET_U)
# Board frame: x = to the right seen from the manipulator, a = up the slope, h = out of the board's face
BRACKET_SCREWS = [
    (BRACKET_U - 15, -BRACKET_V),
    (BRACKET_U - 15, BRACKET_V),
    (BRACKET_U - 27, -BRACKET_V),
    (BRACKET_U - 27, BRACKET_V),
]
TILT = 35.0  # board above the horizontal
BOARD_END = 115.0  # length of the slope: PCB 114.3, perfboard 100. Both just lie on it
YL, ZL = 13.4, 14.0
FTH = 6.0
PADH = 6.0
CHEEK = 76.2
BX0 = 60.0
_s, _c = np.sin(np.radians(TILT)), np.cos(np.radians(TILT))


def yz(q, x0, x1):
    m = extrude(Polygon(q) if not hasattr(q, "geom_type") else q, 0, x1 - x0)
    A = np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
    return moved(m, A)


def bracket(s=1):
    """one flat outline, pulled sideways: prints lying on its outer side, no supports. s=1 / -1 = the mirrored pair"""
    P_ = lambda a, h: (YL + a * _s + h * _c, ZL + a * _c - h * _s)
    H_ = PADH
    back = [P_(BOARD_END, -5), P_(0, -12), (0, 5), (0, -BRACKET_FOOT)]
    out = Polygon(
        [
            (FTH, -BRACKET_FOOT),
            (FTH, -6),
            P_(-5, H_ + 5),
            P_(0, H_ + 5),
            P_(0, H_),
            P_(13, H_),
            P_(17, H_ - 4.5),
            P_(83, H_ - 4.5),
            P_(87, H_),
            P_(BOARD_END, H_),
        ]
        + back
    )  # rests only at the two pin-free corners
    side = Polygon([(FTH, -BRACKET_FOOT), (FTH, -6), P_(-5, H_ + 5), P_(BOARD_END, H_ + 5)] + back)
    m = [yz(out, BX0, CHEEK + 0.5), yz(side, CHEEK, CHEEK + 3)]
    b = union(m)
    c = [countersink([BRACKET_V, FTH, u - BRACKET_U], [0, -1, 0], up=5) for u in (BRACKET_U - 15, BRACKET_U - 27)]
    b = cut(b, *c)
    if s < 0:
        b = b.copy()
        b.apply_transform(np.diag([-1, 1, 1, 1.0]))
        b.fix_normals()
    return b


# ================================================================ small tools
def height_gauge():
    """slides under the horn beside the shaft hub: horn is pushed down on it, screws tightened, gauge pulled out"""
    return extrude(
        rectangle(-14, -30, 14, 30)
        .difference(rectangle(-9.5, -40, 9.5, 12))
        .difference(rectangle(-9.5, -9.5, 9.5, 9.5)),
        0,
        0.6,
    )
