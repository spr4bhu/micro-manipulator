"""Shared helpers and the positions of the three actuators. All sizes in mm."""

import os

import numpy as np
import trimesh
from trimesh.transformations import quaternion_matrix

HERE = os.path.dirname(os.path.abspath(__file__))
REFERENCE = os.path.join(HERE, "..", "reference")
STL = os.path.join(HERE, "..", "..", "stl")


def placement(p, q):
    m = quaternion_matrix([q[3], q[0], q[1], q[2]])
    m[:3, 3] = p
    return m


S = 0.70710678
ACTUATORS = [
    ((-21.5, 21, 52), (0, 0, S, S)),
    ((52, -21.5, 21), (S, 0, S, 0)),
    ((21, 52, -21.5), (-S, 0, 0, S)),
]  # from the original FreeCAD assembly


def box(x0, x1, y0, y1, z0, z1):
    b = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0])
    b.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    return b


def moved(m, A):
    m = m.copy()
    m.apply_transform(A)
    return m


def vertical_cylinder(x, y, z0, z1, r):
    c = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=32)
    c.apply_translation([x, y, (z0 + z1) / 2])
    return c


def cylinder(a, b, r, s=14):
    a, b = np.array(a, float), np.array(b, float)
    return trimesh.creation.cylinder(radius=r, segment=[a, b], sections=s)


def union(ms):
    r = ms[0]
    for m in ms[1:]:
        r = trimesh.boolean.union([r, m], engine="manifold")
    return r


def cut(a, *bs):
    for b in bs:
        a = trimesh.boolean.difference([a, b], engine="manifold")
    return a
