import time

from micromanipulator.board import MOTORS, BoardError
from micromanipulator.stage import UNITS_PER_DEGREE, Stage

UNITS = UNITS_PER_DEGREE  # the same for mm
AXES = ("x", "y", "z")
LOG_COLUMNS = (["ms", "moving"] + [f"goal_{axis}" for axis in AXES] + [f"measured_{axis}" for axis in AXES]
               + [f"{name}_{motor}" for name in ("horn", "behind", "push") for motor in MOTORS] + ["tilt"])


class Place:
    """Where the stage is. mm and degrees, counted from the middle; the measured values come from the encoders."""

    def __init__(self, ms, moving, values):
        self.ms = ms
        self.moving = moving
        self.goal = values[0:3]
        self.measured = values[3:6]
        self.horns = values[6:9]
        self.behind = values[9:12]  # how far each horn is from where it should be
        self.push = values[12:15]  # how far each motor pulls ahead of its horn; 1.8 is all it has
        self.tilt = values[15]  # the rod that leans most

    @classmethod
    def parse(cls, fields):
        ms, moving, *values = [int(field) for field in fields]
        return cls(ms, bool(moving), [value / UNITS for value in values])

    def values(self):
        return [self.ms, int(self.moving), *self.goal, *self.measured, *self.horns, *self.behind, *self.push, self.tilt]


class Manipulator(Stage):
    """The stage in x, y and z, with the rods on. Needs firmware 4_stage and a saved calibration.

    0, 0, 0 is where all three horns are in the middle of their travel. Motor 1 moves x, 2 moves y, 3 moves z.
    """

    FLASH = "scripts/stage.sh flash"

    def __init__(self, board=None, log=None):
        super().__init__(board, log)
        self.resting_horns = None  # while the motors are off: deg from the middle
        self.calibrated_mask = None
        self.started = None

    def read_resting_horns(self, timeout=3):
        """Returns the horn angles while the motors are off. Only right for a horn within 5.8 deg of the middle."""
        self.resting_horns = None
        deadline = time.time() + timeout
        while self.resting_horns is None:
            if time.time() > deadline:
                raise BoardError(f"Wrong firmware. Flash it first: {self.FLASH}")
            self.read()
        return self.resting_horns

    def start(self, timeout=10):
        """Finds the horns with small movements and holds there.

        Returns (horns, slips, frictions) in degrees, one per motor. If a horn was not found, the next read() raises why.
        """
        self.board.drain()  # what piled up while the user was reading
        self.started = None
        self.board.send("s")
        deadline = time.time() + timeout
        while self.started is None:
            if time.time() > deadline:
                raise BoardError("the start did not finish")
            self.read()
        return self.started

    def set_box(self, size):
        """Allows moves up to +- `size` mm on every axis."""
        self.board.send(f"b,{size:.3f}")

    def move_to(self, x, y, z, speed=0.5, hold=0.4, on_place=None):
        """Goes there in a straight line and returns every Place on the way. `on_place` is called with each of them."""
        self.board.send(f"g,{x:.4f},{y:.4f},{z:.4f},{speed}")
        target = (x, y, z)
        places, arrived_ms = [], None
        deadline = time.time() + 60
        while time.time() < deadline:
            place = self.read()
            if place is None:
                continue
            places.append(place)
            if on_place:
                on_place(place)
            there = not place.moving and all(abs(a - b) < 1e-3 for a, b in zip(place.goal, target))
            arrived_ms = (arrived_ms or place.ms) if there else None
            if there and place.ms - arrived_ms >= hold * 1000:
                return places
        raise BoardError("the move did not finish")

    def read(self):
        """Handles one line from the board; returns its Place, or None if it was something else."""
        self.board.keep_alive()
        line = self.board.read_line()
        if not line:
            return None
        kind, *fields = line.split(",")
        try:
            if kind == "P" and len(fields) == len(LOG_COLUMNS):
                place = Place.parse(fields)
                if self.log:
                    self.log.writerow(place.values())
                return place
            if kind == "A" and len(fields) == 4:
                self.calibrated_mask, *horns = [int(field) for field in fields]
                self.resting_horns = [horn / UNITS for horn in horns]
            elif kind == "Z" and len(fields) == 9:
                values = [int(field) / UNITS for field in fields]
                self.started = values[:3], values[3:6], values[6:]
            else:
                self.handle(kind, fields)
        except ValueError:
            pass  # a damaged line; the next one comes 10 ms later
        return None
