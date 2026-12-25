"""
Tests the three encoders. The motors stay off.

Example:

```shell
scripts/encoders.sh watch
```
"""

import argparse
import csv

from micromanipulator.board import MOTORS, BoardError
from micromanipulator.console import ask, check, finish, log_path, progress, run
from micromanipulator.encoders import COUNTS_PER_DEGREE, FAULTS, LOG_COLUMNS, EncoderStream

WILD = "wild reading"
MAGNET_LIMIT = 150  # encoder 1 works at 196; encoder 3 gave wrong counts at 80-110
FAST = 60  # deg/s; by hand the horn snaps from step to step, much faster for a moment
FULL_TURN = 60  # deg; further than this counts as having reached the right end
TRAVEL_RANGE = (75, 92)  # deg
BACK_LIMIT = 3  # deg


def list_faults(faults):
    return ", ".join(f"{name} {count}" for name, count in faults.items())


def check_timing(stream, missed_before):
    missed = stream.missed - missed_before
    return [check(missed == 0, "Loop", f"{missed} ticks missed"),
            check(stream.late_us <= 100, "Start on time", f"latest {stream.late_us} us (limit 100)"),
            check(stream.longest_us < 500, "Normal tick", f"longest {stream.longest_us} us (limit 500)"),
            check(stream.recovery_us < 900, "Recovery tick", f"longest {stream.recovery_us} us (limit 900)")]


def require_online(stream, motor):
    if not stream.wait_online(motor, timeout=2):
        raise BoardError(f"Encoder {motor} is not connected.")


def watch(stream):
    try:
        while True:
            angles = [f"{encoder.abs / COUNTS_PER_DEGREE:8.2f} deg" if encoder.online else "NO ENCODER  "
                      for encoder in stream.read()]
            print("\r" + "   ".join(f"{motor}: {angle}" for motor, angle in zip(MOTORS, angles)), end="   ", flush=True)
    except KeyboardInterrupt:
        print()
    for motor, encoder in zip(MOTORS, stream.encoders):
        faults = {name: count for name, count in zip(FAULTS, encoder.fault_counts) if count}
        print(f"   {motor}: strength {encoder.mag}, wires rise in {encoder.sda_ns}/{encoder.scl_ns} ns, "
              f"faults: {list_faults(faults) or 'none'}")
    return True


def soak(stream, minutes):
    """Nobody touches anything: no reading may get lost."""
    first = stream.read()
    offline = [str(motor) for motor, encoder in zip(MOTORS, first) if not encoder.online]
    if offline:
        raise BoardError("Not all encoders are connected: " + ", ".join(offline))
    missed_before, ticks_before = stream.missed, stream.ticks
    end_ms = stream.ms + minutes * 60000
    counts = [[encoder.abs] for encoder in first]
    print(f"Do not touch anything for {minutes:g} min.")
    while stream.ms < end_ms:
        for seen, encoder in zip(counts, stream.read()):
            seen.append(encoder.abs)
        progress(f"{(end_ms - stream.ms) / 1000:5.0f} s left")
    print("\n\nRESULT")
    checks = check_timing(stream, missed_before)
    ticks = stream.ticks - ticks_before
    for motor, before, after, seen in zip(MOTORS, first, stream.encoders, counts):
        lost = ticks - (after.reads - before.reads)
        faults = list_faults(after.new_faults(before))
        checks.append(check(lost == 0 and after.epoch == before.epoch and not faults, f"Encoder {motor}",
                            f"{lost} of {ticks} readings lost" + (f" ({faults})" if faults else "")))
        mean = sum(seen) / len(seen)
        noise = (sum((count - mean) ** 2 for count in seen) / len(seen)) ** 0.5
        print(f"            at rest: noise {noise:.2f} counts = {noise / COUNTS_PER_DEGREE:.4f} deg, "
              f"spread {max(seen) - min(seen)} counts")
    return all(checks)


def turn(stream, motor):
    """The user turns one horn from the left to the right stop. Wild readings only count while it turns slowly."""
    require_online(stream, motor)
    ask(f"\nMOTOR {motor}: horn fully LEFT, then press ENTER ")
    stream.drain()
    first = last = stream.read()[motor - 1]
    print("   now slowly to the RIGHT end, then hold still", flush=True)
    farthest = went_back = direction = wild_fast = wild_slow = 0
    weakest = first.mag
    last_ms = moved_ms = hint_ms = stream.ms
    moved_to = 0
    speeds = [0, 0, 0]
    pending = 0  # wild readings waiting for the speed just after them
    while True:
        encoder = stream.read()[motor - 1]
        speed = abs(encoder.abs - last.abs) / COUNTS_PER_DEGREE * 1000 / max(stream.ms - last_ms, 1)
        speeds = speeds[1:] + [speed]
        if max(speeds) > FAST:
            wild_fast += pending
        else:
            wild_slow += pending
        pending = encoder.new_faults(last).get(WILD, 0)
        last, last_ms = encoder, stream.ms

        turned = (encoder.abs - first.abs) / COUNTS_PER_DEGREE
        if not direction and abs(turned) > BACK_LIMIT:
            direction = 1 if turned > 0 else -1
        farthest = max(farthest, turned * direction)
        went_back = max(went_back, farthest - turned * direction)
        weakest = min(weakest, encoder.mag)
        if abs(turned - moved_to) > 0.3:
            moved_to, moved_ms = turned, stream.ms
        progress(f"{abs(turned):5.1f} deg")
        if farthest > FULL_TURN and stream.ms - moved_ms > 1500 and not pending:
            break
        if farthest <= FULL_TURN and stream.ms - max(moved_ms, hint_ms) > 15000:
            hint_ms = stream.ms
            print(f"\n   waiting: turn MOTOR {motor} to the right end (Ctrl-C stops)", flush=True)
    print()
    faults = encoder.new_faults(first)
    faults.pop(WILD, None)
    if wild_slow:
        faults["wild reading while turning slowly"] = wild_slow
    back_text = "yes" if went_back < BACK_LIMIT else f"NO, went back {went_back:.0f} deg: horn height"
    ok = all([check(encoder.epoch == first.epoch and not faults, "No faults", list_faults(faults) or "none"),
              check(went_back < BACK_LIMIT, "Counts one way", back_text),
              check(TRAVEL_RANGE[0] < farthest < TRAVEL_RANGE[1], "Full travel",
                    f"{farthest:.1f} deg (want about 81-87)"),
              check(weakest >= MAGNET_LIMIT, "Magnet strength", f"weakest {weakest} (limit {MAGNET_LIMIT})")])
    if wild_fast:
        print(f"   note   {wild_fast} wild readings while the horn snapped forward: normal by hand")
    return ok


def replug(stream, motor, number, times):
    """The user pulls one encoder plug and puts it back; returns True if the encoder came back."""
    print(f"\n[{number}/{times}]  PULL encoder {motor}", flush=True)
    if not stream.wait_online(motor, online=False):
        print("   nothing happened for 60 s")
        return False
    print("        PUT IT BACK", flush=True)
    if not stream.wait_online(motor):
        print(f"   NOT BACK after 60 s: {FAULTS[stream.encoders[motor - 1].last - 1]}")
        return False
    bouncing_until = stream.ms + 1000  # a plug bounces while it goes in
    while stream.ms < bouncing_until:
        stream.read()
    if not stream.wait_online(motor, timeout=2):
        return False
    print("        OK")
    return True


def plug(stream, motors, times):
    print("ADAPTER OFF. Only USB stays in. Pull only encoder plugs, never motor plugs.")
    stream.read()
    missed_before, checks = stream.missed, []
    for motor in motors:
        require_online(stream, motor)
        others = {other: stream.encoders[other - 1].epoch for other in MOTORS
                  if other != motor and stream.encoders[other - 1].online}
        done = 0
        while done < times and replug(stream, motor, done + 1, times):
            done += 1
        checks.append(check(done == times, f"Encoder {motor}", f"came back {done} of {times} times"))
        disturbed = [str(other) for other, epoch in others.items() if stream.encoders[other - 1].epoch != epoch]
        checks.append(check(not disturbed, "Others undisturbed",
                            "NO: encoder " + ", ".join(disturbed) if disturbed else "yes"))
    print("\nRESULT (no restart needed)")
    checks += check_timing(stream, missed_before)
    return all(checks)


def parse_args():
    parser = argparse.ArgumentParser(prog="scripts/encoders.sh")
    parser.add_argument("test", choices=["watch", "soak", "turn", "plug"])
    parser.add_argument("motor", nargs="?", type=int, choices=MOTORS)
    parser.add_argument("--minutes", type=float, default=10, help="length of soak")
    parser.add_argument("--times", type=int, default=10, help="how often to pull each plug")
    return parser.parse_args()


def main():
    args = parse_args()
    motors = [args.motor] if args.motor else list(MOTORS)
    stream = EncoderStream()
    try:
        stream.connect()
        path = log_path(f"encoders_{args.test}")
        with open(path + ".csv", "w", newline="") as log_file:
            stream.log = csv.writer(log_file)
            stream.log.writerow(LOG_COLUMNS)
            if args.test == "watch":
                return watch(stream)
            if args.test == "soak":
                ok = soak(stream, args.minutes)
            elif args.test == "plug":
                ok = plug(stream, motors, args.times)
            else:
                print("Motors are off. Turn by hand, slowly: about 8 seconds for the whole way.")
                stream.read()
                ok = all([turn(stream, motor) for motor in motors])
        finish(ok, path)
        return ok
    finally:
        stream.disconnect()


if __name__ == "__main__":
    run(main)
