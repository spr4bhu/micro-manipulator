# Results of a calibration run, as printed by firmware 2_calibrate.
import math

END_REASONS = ["ok", "encoder lost", "horn did not follow the motor", "stop not found", "wrong travel", "bad table",
               "check pass too far off", "left stop moved", "no saved calibration", "stopped", "computer not heard"]
TABLE_REASONS = ["ok", "gap without readings", "too little travel", "encoder turns back", "motor lags too far behind"]
RESULT_FIELDS = ["motor", "end", "table", "bad_at", "cycles", "ripple", "lag", "lag_max", "travel", "rms", "max",
                 "shift", "phase", "saved"]
WHOLE_NUMBERS = {"motor", "end", "table", "saved"}
STATE_COLUMNS = ["state", "step", "p", "counts"]
SWEEPING = 1  # state of a motor that moves between its stops
COUNTS_PER_TURN = 4096


class CalibrationRun:
    """Collects the result lines of one run: `results` {motor: values}, then `timing` when it has finished."""

    def __init__(self):
        self.results = {}
        self.timing = None  # ticks missed, latest us, longest us

    @property
    def finished(self):
        return self.timing is not None

    def add_line(self, line):
        kind, *fields = line.strip().split(",")
        if kind == "R" and len(fields) == len(RESULT_FIELDS):
            result = {name: int(field) if name in WHOLE_NUMBERS else float(field)
                      for name, field in zip(RESULT_FIELDS, fields)}
            self.results[result["motor"]] = result
        elif kind == "V":
            stops = [float(field) for field in fields[1:]]
            half = len(stops) // 2
            self.results[int(fields[0])].update(left=stops[:half], right=stops[half:])
        elif kind == "T":
            self.results[int(fields[0])].update(first=int(fields[1]), step=float(fields[2]),
                                                pos=[float(field) for field in fields[3:]])
        elif kind == "Z":
            self.timing = [int(field) for field in fields]


def horn_slip(rows, motor, result):
    """How far the shaft moved against the horn during the run, in deg; None if it cannot be told.

    `rows` are the log's rows as dicts. Compares the coil angle with the horn on every pass between the stops.
    """
    table = result.get("pos", [])
    if len(table) < 2:
        return None
    samples = [(int(row[f"state{motor}"]), int(row[f"step{motor}"]), float(row[f"p{motor}"]), int(row[f"counts{motor}"]))
               for row in rows]
    if not samples:
        return None
    turns = round((result["first"] - max(counts for *_, counts in samples)) / COUNTS_PER_TURN)
    passes = {}
    for (_, last_step, last_field, _), (state, step, field, counts) in zip(samples, samples[1:]):
        place = (counts + COUNTS_PER_TURN * turns - result["first"]) / result["step"]
        index = math.floor(place)
        moving = state == SWEEPING and step == last_step and abs(field - last_field) >= 0.3
        if not moving or not 0 <= index < len(table) - 1:
            continue
        horn = table[index] + (place - index) * (table[index + 1] - table[index])
        if 5 < horn < 80:
            passes.setdefault(step, []).append(field - math.copysign(result["lag"], field - last_field) - horn)
    means = [sum(offsets) / len(offsets) for offsets in passes.values() if len(offsets) > 4]
    return max(means) - min(means) if len(means) > 1 else None
