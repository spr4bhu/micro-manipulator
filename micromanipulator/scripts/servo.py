"""
Does the closed loop reach the wanted angle and hold it?

Example:

```shell
scripts/servo.sh sweep
```
"""

import argparse
import csv
import json
import math
import time

from micromanipulator.board import MOTORS
from micromanipulator.console import (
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
from micromanipulator.stage import HIGHEST, LOG_COLUMNS, LOWEST, Stage

ARM_UM = 15000  # length of the horn's arm
LIMIT = 0.02  # deg, 5 um at the arm
SMALL_STEP = 0.02
SMALL_STEP_LIMIT = 0.01
SETTLE_LIMIT = 0.5  # s
PUSH_LIMIT = 0.05  # deg, while another motor moves
BEHIND_LIMIT = 0.6  # deg, while moving
MIDDLE = 42.0
TEST_ANGLES = (20.3, 63.1, 35.7, 50.2, 71.6, 28.9)
TEST_POSITIONS = [(20.3, 63.1, 35.7), (70.4, 24.6, 58.8), (33.9, 47.2, 73.0), (55.5, 38.8, 26.1), (26.7, 71.3, 49.9)]


def fmt(degrees):
    return f"{degrees:.4f} deg = {degrees * math.pi / 180 * ARM_UM:.1f} um"


def settle(samples, target):
    """Returns the s until the motor stays within LIMIT, and its mean and largest error in the last 0.3 s."""
    first = next((i for i, sample in enumerate(samples) if sample.arrived(target)), None)
    if first is None:
        raise RuntimeError("the move did not finish")
    resting = samples[first:]
    outside = [sample.ms for sample in resting if abs(sample.measured - target) > LIMIT]
    errors = [sample.measured - target for sample in resting if sample.ms > resting[-1].ms - 300]
    seconds = (outside[-1] - resting[0].ms) / 1000 if outside else 0
    return seconds, sum(errors) / len(errors), max(abs(error) for error in errors)


def spread(angles):
    """The range of the readings, without the outermost 0.1 % on each side."""
    angles = sorted(angles)
    return angles[int(len(angles) * 0.999)] - angles[int(len(angles) * 0.001)]


def hold_still(stage, motors, seconds):
    """Returns {motor: spread of its readings} while all motors hold."""
    angles = {motor: [] for motor in motors}
    start = time.time()
    while time.time() - start < seconds:
        sample = stage.read()
        if sample and sample.motor in angles:
            angles[sample.motor].append(sample.measured)
        progress(f"holding still {time.time() - start:3.0f}/{seconds:.0f} s")
    return {motor: spread(readings) for motor, readings in angles.items()}


def measure_both_sides(stage, positions):
    """Goes to each position {motor: deg} from both sides; returns the worst error, side difference and settle time."""
    motors = list(positions[0])
    worst, sides, slowest = (dict.fromkeys(motors, 0) for _ in range(3))
    for number, position in enumerate(positions, 1):
        progress(f"from both sides {number}/{len(positions)}")
        means = []
        for offset in (-3, 3):
            # Neighbours start on opposite sides, so they move against each other.
            stage.move({motor: angle + offset * (-1) ** motor for motor, angle in position.items()}, hold=0.2)
            samples = stage.move(position)
            mean = {}
            for motor, angle in position.items():
                seconds, mean[motor], error = settle(samples[motor], angle)
                slowest[motor] = max(slowest[motor], seconds)
                worst[motor] = max(worst[motor], error)
            means.append(mean)
        for motor in motors:
            sides[motor] = max(sides[motor], abs(means[0][motor] - means[1][motor]))
    return worst, sides, slowest


def measure_push(stage):
    """Moves one motor at a time; returns how far that pushes each of the others."""
    push = dict.fromkeys(MOTORS, 0)
    for moving in MOTORS:
        progress(f"motor {moving} moving, others holding")
        stage.move(dict.fromkeys(MOTORS, MIDDLE), hold=0.5)
        for angle in (MIDDLE + 10, MIDDLE - 10, MIDDLE):
            stage.start_move(moving, angle, speed=60)
            deadline = time.time() + 1
            while time.time() < deadline:
                sample = stage.read()
                if sample and sample.motor != moving:
                    push[sample.motor] = max(push[sample.motor], abs(sample.measured - MIDDLE))
    stage.move(dict.fromkeys(MOTORS, MIDDLE), hold=0.5)
    return push


def measure_small_steps(stage, motor):
    """Ten steps of SMALL_STEP up and ten back down; returns the worst error."""
    stage.move({motor: MIDDLE}, hold=0.5)
    worst = 0
    for number in range(1, 21):
        progress(f"small steps {number}/20")
        angle = MIDDLE + SMALL_STEP * (number if number <= 10 else 20 - number)
        _, mean, _ = settle(stage.move({motor: angle}, hold=0.5)[motor], angle)
        worst = max(worst, abs(mean))
    return worst


def check_target(worst, sides, slowest):
    return [check(worst <= LIMIT, "Reaches the target", f"worst {fmt(worst)} (limit {LIMIT})"),
            check(sides <= LIMIT, "Both sides agree", f"within {fmt(sides)}"),
            check(slowest <= SETTLE_LIMIT, "Settles", f"in {slowest:.2f} s at most (limit {SETTLE_LIMIT})")]


def check_still(still, seconds):
    return check(still <= LIMIT, "Holds still", f"reading moves {fmt(still)} in {seconds:.0f} s (limit {LIMIT})")


def test_one(stage, motor, hold):
    worst, sides, slowest = measure_both_sides(stage, [{motor: angle} for angle in TEST_ANGLES])
    small = measure_small_steps(stage, motor)
    still = hold_still(stage, [motor], hold)[motor]
    print(f"\r{'':45}\nMOTOR {motor}")
    checks = check_target(worst[motor], sides[motor], slowest[motor])
    checks.append(check(small <= SMALL_STEP_LIMIT, f"Steps of {SMALL_STEP} deg",
                        f"worst {fmt(small)} (limit {SMALL_STEP_LIMIT})"))
    checks.append(check_still(still, hold))
    return all(checks), dict(worst=worst[motor], sides=sides[motor], settle=slowest[motor], small=small, hold=still)


def test_all(stage, hold):
    worst, sides, slowest = measure_both_sides(stage, [dict(zip(MOTORS, angles)) for angles in TEST_POSITIONS])
    push = measure_push(stage)
    still = hold_still(stage, MOTORS, hold)
    ok, results = True, {}
    for motor in MOTORS:
        print(f"\r{'':45}\nMOTOR {motor}")
        checks = check_target(worst[motor], sides[motor], slowest[motor])
        checks.append(check(push[motor] <= PUSH_LIMIT, "Others moving",
                            f"pushes it {fmt(push[motor])} (limit {PUSH_LIMIT})"))
        checks.append(check_still(still[motor], hold))
        ok = ok and all(checks)
        results[motor] = dict(worst=worst[motor], sides=sides[motor], settle=slowest[motor], push=push[motor],
                              hold=still[motor])
    return ok, results


def sweep(stage, motors, rounds=5):
    """Nearly stop to stop and back: does every horn arrive, each time, and keep up on the way?"""
    worst, slowest, behind = (dict.fromkeys(motors, 0) for _ in range(3))
    ends = {motor: {LOWEST: [], HIGHEST: []} for motor in motors}
    stage.move(dict.fromkeys(motors, LOWEST))
    for number in range(1, rounds + 1):
        for target in (HIGHEST, LOWEST):
            progress(f"sweep {number}/{rounds} to the {'right' if target == HIGHEST else 'left'}")
            for motor, samples in stage.move(dict.fromkeys(motors, target)).items():
                seconds, mean, error = settle(samples, target)
                worst[motor] = max(worst[motor], error)
                slowest[motor] = max(slowest[motor], seconds)
                # The first two samples can still be from before the move.
                behind[motor] = max(behind[motor], *(abs(sample.measured - sample.goal) for sample in samples[2:]))
                ends[motor][target].append(mean)
    ok, results = True, {}
    for motor in motors:
        again = max(max(means) - min(means) for means in ends[motor].values())
        print(f"\r{'':45}\nMOTOR {motor}")
        ok = all([
            ok,
            check(worst[motor] <= LIMIT, "Reaches both ends", f"worst {fmt(worst[motor])} off (limit {LIMIT})"),
            check(again <= LIMIT, "Same place each time", f"within {fmt(again)}, {rounds} sweeps"),
            check(behind[motor] <= BEHIND_LIMIT, "Keeps up",
                  f"at most {behind[motor]:.2f} deg behind while moving (limit {BEHIND_LIMIT})"),
            check(slowest[motor] <= SETTLE_LIMIT, "Settles",
                  f"in {slowest[motor]:.2f} s at most (limit {SETTLE_LIMIT})"),
        ])
        results[motor] = dict(worst=worst[motor], again=again, behind=behind[motor], settle=slowest[motor])
    return ok, results


def parse_args():
    parser = argparse.ArgumentParser(prog="scripts/servo.sh")
    parser.add_argument("test", choices=["look", "test", "all", "sweep"])
    parser.add_argument("motor", nargs="?", type=int, choices=MOTORS)
    parser.add_argument("--hold", type=float, default=60, help="seconds to hold still")
    args = parser.parse_args()
    if args.test == "test" and not args.motor:
        parser.error("which motor? for example: test 3")
    if args.test == "all":
        args.motor = None
    return args


def main():
    args = parse_args()
    motors = [args.motor] if args.motor else list(MOTORS)
    stage = Stage()
    try:
        stage.connect()
        encoders_ok = report_encoders(stage.status.encoder_mask)
        if args.test == "look":
            return encoders_ok
        require_encoders(stage.status.encoder_mask, motors)

        seconds = 50 if args.test == "sweep" else 65 + args.hold
        print(f"\n{f'Motor {args.motor} moves' if args.motor else 'All three horns move'}, about {seconds:.0f} s.")
        print("Rods off, nothing in the way, do not touch the horns.")
        ask("Press ENTER to start (Ctrl-C or the BOOT button stops) ")

        which = args.motor or "all"
        path = log_path(f"servo_sweep_{which}" if args.test == "sweep" else f"servo_{which}")
        with open(path + ".csv", "w", newline="") as log_file:
            stage.log = csv.writer(log_file)
            stage.log.writerow(LOG_COLUMNS)
            progress("finding the left stop")
            stage.home(motors)
            if args.test == "sweep":
                ok, results = sweep(stage, motors)
            elif args.test == "all":
                ok, results = test_all(stage, args.hold)
            else:
                ok, results = test_one(stage, args.motor, args.hold)
            status = stage.read_status()
        print()
        ok = check_loop(status.missed, status.late_us, status.longest_us) and ok
        results.update(ok=ok, missed=status.missed, late=status.late_us, longest=status.longest_us)
        with open(path + ".json", "w") as results_file:
            json.dump(results, results_file)
        finish(ok, path)
        return ok
    finally:
        stage.disconnect()


if __name__ == "__main__":
    run(main)
