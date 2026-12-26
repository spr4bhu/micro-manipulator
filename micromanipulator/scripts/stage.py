"""
Moves the stage in x, y and z, with the rods on.

Example:

```shell
scripts/stage.sh grow
```
"""

import argparse
import csv
import itertools
import json
import time

from micromanipulator.board import MOTORS, BoardError, RefusedError, missing_encoders
from micromanipulator.console import (
    Keyboard,
    ask,
    check,
    check_loop,
    finish,
    log_path,
    progress,
    report_encoders,
    require_encoders,
    run,
)
from micromanipulator.manipulator import LOG_COLUMNS, Manipulator

SIZES = (0.5, 1, 2, 3, 4, 5)  # mm each way
SLOW = 0.5  # mm/s
FAST = 2.0  # from SIZES of 3 mm
CLEARLY_OFF = 5.5  # deg; from here on the owner has to confirm what the encoders say
ARRIVES_LIMIT = 0.02  # mm
FULL_PUSH = 1.8  # deg, all the force a motor has


class Stopped(Exception):
    pass


def side(degrees):
    return f"{abs(degrees):.1f} deg {'right' if degrees > 0 else 'left'} of the middle"


def point(place):
    return " ".join(f"{value:+.3f}" for value in place)


def stop_on_key(keyboard):
    """For move_to: shows where the stage is and ends everything as soon as a key is pressed."""

    def on_place(place):
        if keyboard.key():
            raise Stopped
        if place.ms % 100 < 10:
            progress(f"x y z {point(place.measured)} mm")

    return on_place


def wait_for_key(stage, keyboard, text, allowed):
    """Asks while the motors hold; returns the key."""
    while keyboard.key():
        pass
    print(f"\r{text} ", end="", flush=True)
    while True:
        stage.read()
        key = keyboard.key()
        if key and key in allowed:
            print()
            return key


def look(stage):
    horns = stage.read_resting_horns()
    encoders_ok = report_encoders(stage.status.encoder_mask)
    for motor, horn in zip(MOTORS, horns):
        if missing_encoders(stage.calibrated_mask, [motor]):
            print(f"   motor {motor}: not calibrated")
        elif not missing_encoders(stage.status.encoder_mask, [motor]):
            print(f"   horn {motor}: {side(horn)}")
    if encoders_ok:
        print("   Each horn can also be 11.6 or 23 deg further left or right: that looks the same to the encoder.")
        print("   Look at them. All three must be within 28 deg of the middle; the start then finds the right place.")
    return encoders_ok and stage.calibrated_mask == 7


def start_centred(stage, keyboard):
    """Finds the horns, asks if a horn is far off, then takes the stage to 0, 0, 0."""
    print("\nFinding the horns. Each one moves about 1 deg.")
    horns, slips, frictions = stage.start()
    for motor, horn, slip, friction in zip(MOTORS, horns, slips, frictions):
        print(f"   horn {motor}: {side(horn)}   (slipped {slip:+.2f} deg since calibration, friction {friction:.2f} deg)")
    for _ in range(20):
        stage.read()  # raises here if a horn was not found
    far = [motor for motor, horn in zip(MOTORS, horns) if abs(horn) > CLEARLY_OFF]
    if far:
        names = " and ".join(str(motor) for motor in far)
        if wait_for_key(stage, keyboard, f"\nLook at horn {names}. Is that where it is? y / n", "yn") == "n":
            raise BoardError("take the rods off and calibrate again: a horn has slipped on its shaft")
    print("\nGoing to the middle.")
    stage.move_to(0, 0, 0, SLOW, on_place=stop_on_key(keyboard))
    print(f"\r   the stage is in the middle{'':20}")


def hold(stage, keyboard, seconds=10):
    start = time.time()
    behind = 0
    on_place = stop_on_key(keyboard)
    while time.time() - start < seconds:
        place = stage.read()
        if place:
            on_place(place)
            behind = max(behind, *map(abs, place.behind))
    print(f"\r{'':50}")
    ok = check(behind <= 0.05, "Holds still", f"no horn moved more than {behind:.3f} deg in {seconds} s (limit 0.05)")
    return ok, dict(hold=behind)


def box_points(size):
    """Along each axis and back, then the eight corners."""
    for axis in range(3):
        for sign in (1, -1):
            yield tuple(sign * size if k == axis else 0 for k in range(3))
        yield 0, 0, 0
    # neighbours differ in one axis only
    for x, y, z in itertools.product((-1, 1), repeat=3):
        y, z = y * x, z * y
        yield x * size, y * size, z * size
    yield 0, 0, 0


def visit_box(stage, keyboard, size):
    """Goes to every point of the box; returns what the encoders saw."""
    speed = FAST if size >= 3 else SLOW * 2 if size > SIZES[0] else SLOW
    seen = dict(size=size, corners=True, horn=0, tilt=0, behind=0, push=0, off=0)
    stage.set_box(size)
    for target in box_points(size):
        try:
            places = stage.move_to(*target, speed, on_place=stop_on_key(keyboard))
        except RefusedError:
            seen["corners"] = False  # the rods would lean too much
            continue
        for place in places:
            for name in ("behind", "push"):
                seen[name] = max(seen[name], *map(abs, getattr(place, name)))
            seen["horn"] = max(seen["horn"], *map(abs, place.horns))
            seen["tilt"] = max(seen["tilt"], place.tilt)
        seen["off"] = max(seen["off"], *(abs(a - b) for a, b in zip(places[-1].measured, target)))
    return seen


def grow(stage, keyboard, largest):
    """A bigger box each time, until a ball lifts or `largest` is reached."""
    print("\nThe stage goes along each axis, then to the corners of a box. The box grows each time you press ENTER.")
    print("Watch the balls. ANY KEY during a move switches the motors off.\n")
    print("   box (mm)              horns    rods lean   motor force   arrives within")
    good = []
    stopped_at = None
    try:
        for size in [size for size in SIZES if size <= largest]:
            if good and wait_for_key(stage, keyboard, f"   All balls in? ENTER = +-{size} mm, q = stop here", ["enter", "q"]) == "q":
                break
            stopped_at = size
            seen = visit_box(stage, keyboard, size)
            stopped_at = None
            good.append(seen)
            print(f"\r   +-{size:<4} {'█' * round(size * 2):16} {seen['horn']:4.1f} deg  {seen['tilt']:5.1f} deg   "
                  f"{min(100, seen['push'] / FULL_PUSH * 100):6.0f} %     {seen['off'] * 1000:5.1f} um"
                  f"{'' if seen['corners'] else '   (no corners)'}")
    except (Stopped, BoardError) as error:
        print(f"\n\n   Stopped at +-{stopped_at} mm: {str(error) or 'you pressed a key, all motors off'}")
    if good and stopped_at is None:
        last_ok = wait_for_key(stage, keyboard, "   All balls still in after the last box? y / n", "yn") == "y"
        good = good if last_ok else good[:-1]
    largest_good = good[-1]["size"] if good else 0
    print()
    ok = check(bool(good) and all(seen["off"] <= ARRIVES_LIMIT for seen in good), "Largest good box",
               f"+-{largest_good} mm")
    return ok, dict(largest=largest_good, stopped_at=stopped_at, boxes=good)


def move(stage, keyboard, target):
    places = stage.move_to(*target, SLOW, hold=1, on_place=stop_on_key(keyboard))
    off = max(abs(a - b) for a, b in zip(places[-1].measured, target))
    print(f"\r{'':50}")
    ok = check(off <= ARRIVES_LIMIT, "Arrives", f"x y z {point(places[-1].measured)} mm, by the encoders")
    wait_for_key(stage, keyboard, "Holding there. ENTER switches the motors off", ["enter"])
    return ok, dict(target=target, off=off)


def parse_args():
    parser = argparse.ArgumentParser(prog="scripts/stage.sh")
    parser.add_argument("action", choices=["look", "centre", "grow", "move"])
    parser.add_argument("target", nargs="*", type=float, help="x y z in mm, for move")
    parser.add_argument("--box", type=float, help="largest distance from the middle in mm")
    args = parser.parse_args()
    if len(args.target) != (3 if args.action == "move" else 0):
        parser.error("move needs x y z, for example: move 0.2 0 0")
    args.box = args.box or (SIZES[-1] if args.action == "grow" else SIZES[0])
    if not 0 < args.box <= SIZES[-1]:
        parser.error(f"--box goes up to {SIZES[-1]}")
    if any(abs(value) > args.box for value in args.target):
        parser.error(f"that is outside the box of +-{args.box} mm; --box makes it bigger")
    return args


def main():
    args = parse_args()
    stage = Manipulator()
    try:
        stage.connect()
        if args.action == "look":
            return look(stage)
        if not look(stage):
            require_encoders(stage.status.encoder_mask, MOTORS)
            raise BoardError("Calibrate first, with the rods off: scripts/calibrate.sh")
        print("\nThe stage moves. Rods on, nothing in the way, cord ends clear of the horns.")
        ask("Press ENTER to start (any key, Ctrl-C or the BOOT button stops) ")

        path = log_path(f"stage_{args.action}")
        with open(path + ".csv", "w", newline="") as log_file, Keyboard() as keyboard:
            stage.log = csv.writer(log_file)
            stage.log.writerow(LOG_COLUMNS)
            try:
                start_centred(stage, keyboard)
                if args.action != "grow":
                    stage.set_box(args.box)
                if args.action == "centre":
                    ok, results = hold(stage, keyboard)
                elif args.action == "grow":
                    ok, results = grow(stage, keyboard, args.box)
                else:
                    ok, results = move(stage, keyboard, args.target)
            except Stopped:
                raise BoardError("you pressed a key. The motors are off.") from None
            finally:
                stage.board.send("x")
        if not results.get("stopped_at"):
            stage.board.drain()
            status = stage.read_status()
            ok = check_loop(status.missed, status.late_us, status.longest_us) and ok
        with open(path + ".json", "w") as results_file:
            json.dump(dict(results, ok=ok), results_file)
        finish(ok, path)
        return ok
    finally:
        stage.disconnect()


if __name__ == "__main__":
    run(main)
