"""Rebuilds the STLs that have a source here. Usage: python export.py [OUTPUT_DIR]   (default: hardware/stl)"""

import os
import sys
from concurrent.futures import ProcessPoolExecutor

import frame
import numpy as np
import rod_joint
from geometry import STL, moved


def flat(m):
    m = m.copy()
    m.apply_translation(-m.bounds[0])
    return m


def side(s):
    return flat(moved(frame.bracket(s), frame.rotation(np.pi / 2 * s, [0, 1, 0])))


PARTS = {
    "frame/motor_mount": lambda: flat(frame.mount()),
    "frame/middle_block": lambda: flat(frame.block()),
    "frame/base": lambda: flat(frame.base()),
    "frame/board_bracket_left": lambda: side(-1),
    "frame/board_bracket_right": lambda: side(1),
    "motion/ball_plate": rod_joint.ball_plate,
    "motion/cord_collet": rod_joint.cord_collet,
    "tools/horn_height_gauge_0.6mm": lambda: flat(frame.height_gauge()),
    "tools/tube_clamp_bottom": lambda: rod_joint.clamp_bar(False),
    "tools/tube_clamp_top": lambda: rod_joint.clamp_bar(True),
}


def build(job):
    name, out = job
    m = PARTS[name]()
    assert m.is_watertight, name
    f = os.path.join(out, name + ".stl")
    os.makedirs(os.path.dirname(f), exist_ok=True)
    m.export(f)
    return f"{name:32} {np.round(m.extents, 1)}"


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else STL
    with ProcessPoolExecutor(4) as ex:
        for r in ex.map(build, [(n, out) for n in PARTS]):
            print(r)
