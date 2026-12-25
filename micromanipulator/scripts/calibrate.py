"""
Calibrates the motors on the chip, or checks the saved calibration.

Example:

```shell
scripts/calibrate.sh run
```
"""

import argparse
import csv
import json
import time

from micromanipulator.board import MOTORS, Board, BoardError, motor_mask
from micromanipulator.calibration import END_REASONS, STATE_COLUMNS, TABLE_REASONS, CalibrationRun, horn_slip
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

RMS_LIMIT = 0.10  # deg
TRAVEL_SPREAD_LIMIT = 0.05  # deg
SLIP_LIMIT = 0.20  # deg; good runs of all motors stay below 0.12
SHIFT_LIMIT = 1.0  # deg
REPEATS = 5
TIMEOUT = 180  # s


def check_motor(result, saved_only=False):
    """Prints one motor's checks; returns True if all pass. `saved_only`: the run only checked the saved calibration."""
    print(f"\nMOTOR {result['motor']}")
    if result["end"]:
        reason = END_REASONS[result["end"]]
        if result["table"]:
            reason += f": {TABLE_REASONS[result['table']]} at {result['bad_at']:.0f} deg"
        return check(False, "Finished", f"NO, {reason}")
    checks = [check(result["rms"] <= RMS_LIMIT, "Check pass",
                    f"{result['rms']:.3f} deg rms, worst {result['max']:.3f} (limit {RMS_LIMIT} rms)")]
    if saved_only:
        checks.append(check(abs(result["shift"]) < SHIFT_LIMIT, "Left stop",
                            f"{result['shift']:+.3f} deg from the saved place"))
        return all(checks)
    travels = [right - left for left, right in zip(result["left"], result["right"])]
    spread = max(travels) - min(travels)
    checks.append(check(len(travels) == REPEATS and spread <= TRAVEL_SPREAD_LIMIT, f"Travel, {REPEATS} times",
                        f"{min(travels):.3f} to {max(travels):.3f} deg, spread {spread:.3f} "
                        f"(limit {TRAVEL_SPREAD_LIMIT})"))
    checks.append(check(bool(result["saved"]), "Saved on the chip", "yes" if result["saved"] else "NO"))
    slip = result.get("slip")
    if slip is not None:
        advice = "" if slip <= SLIP_LIMIT else ": tighten horn and motor screws"
        checks.append(check(slip <= SLIP_LIMIT, "Horn grips the shaft",
                            f"moved {slip:.2f} deg (limit {SLIP_LIMIT}){advice}"))
    print(f"         scale {result['cycles']:.2f} cycles per turn, ripple {result['ripple']:.2f} deg removed, "
          f"friction {result['lag']:.2f} deg")
    return all(checks)


def read_encoder_mask(board, timeout=3):
    deadline = time.time() + timeout
    while time.time() < deadline:
        status = (board.read_line() or "").split(";")[0].split(",")
        if status[0] == "I" and len(status) == 3:
            return int(status[2])
    raise BoardError("No answer. Flash it first: scripts/calibrate.sh flash")


def record(board, log):
    """Follows a run until it has finished: the motors' states go to `log`, the results are returned."""
    calibration = CalibrationRun()
    start = time.time()
    while not calibration.finished:
        if time.time() - start > TIMEOUT:
            raise BoardError(f"no result after {TIMEOUT} s")
        board.keep_alive()
        line = board.read_line()
        if not line:
            continue
        if line.startswith("I,"):
            states = [value for motor in line.split(";")[1:] for value in motor.split(",")]
            log.writerow([round(time.time() - start, 2)] + states)
            progress(f"{time.time() - start:3.0f} s")
        else:
            calibration.add_line(line)
    print()
    return calibration


def parse_args():
    parser = argparse.ArgumentParser(prog="scripts/calibrate.sh")
    parser.add_argument("action", choices=["look", "run", "check"])
    parser.add_argument("motor", nargs="?", type=int, choices=MOTORS)
    return parser.parse_args()


def main():
    args = parse_args()
    motors = [args.motor] if args.motor else list(MOTORS)
    saved_only = args.action == "check"
    board = Board(timeout=0.1)
    try:
        board.connect()
        board.stop()
        encoder_mask = read_encoder_mask(board)
        encoders_ok = report_encoders(encoder_mask)
        if args.action == "look":
            return encoders_ok
        require_encoders(encoder_mask, motors)

        print(f"\n{f'Motor {args.motor} moves' if args.motor else 'All three horns move'} from stop to stop, "
              f"about {20 if saved_only else 95} s. Rods off, nothing in the way.")
        ask("Press ENTER to start (Ctrl-C or the BOOT button stops) ")

        path = log_path(f"calibrate_{args.action}")
        with open(path + ".csv", "w", newline="") as log_file:
            log = csv.writer(log_file)
            log.writerow(["t"] + [f"{name}{motor}" for motor in MOTORS for name in STATE_COLUMNS])
            board.drain()
            board.send(f"{'h' if saved_only else 'c'},{motor_mask(motors)}")
            calibration = record(board, log)
        with open(path + ".csv") as log_file:
            rows = list(csv.DictReader(log_file))
        for motor, result in calibration.results.items():
            result["slip"] = horn_slip(rows, motor, result)
        with open(path + ".json", "w") as results_file:
            json.dump({"motors": calibration.results, "missed, latest us, longest us": calibration.timing}, results_file)

        checks = [check_motor(result, saved_only) for _, result in sorted(calibration.results.items())]
        print()
        checks.append(check_loop(*calibration.timing))
        finish(all(checks), path)
        return all(checks)
    finally:
        if board.serial:
            board.send("x")
        board.disconnect()


if __name__ == "__main__":
    run(main)
