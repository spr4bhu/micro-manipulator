import time

from micromanipulator.board import MOTORS, Board, BoardError, RefusedError, motor_mask

LOWEST = 5.0  # deg from the left stop; the firmware refuses the last 4 deg before a stop
HIGHEST = 79.0
UNITS_PER_DEGREE = 10000
LOG_COLUMNS = ["motor", "ms", "target", "goal", "measured", "field", "rest"]


class Sample:
    """Where one motor is. Angles in degrees from the left stop."""

    def __init__(self, motor, ms, target, goal, measured, field, rest):
        self.motor = motor
        self.ms = ms
        self.target = target  # where the move ends
        self.goal = goal  # where the motor should be right now
        self.measured = measured
        self.field = field
        self.rest = rest

    @classmethod
    def parse(cls, fields):
        motor, ms, *angles, rest = [int(field) for field in fields]
        return cls(motor, ms, *[angle / UNITS_PER_DEGREE for angle in angles], rest)

    def values(self):
        return [getattr(self, column) for column in LOG_COLUMNS]

    def arrived(self, target):
        return abs(self.target - target) < 1e-3 and abs(self.goal - target) < 1e-3


class Status:
    def __init__(self, phase, encoder_mask, missed, late_us, longest_us):
        self.phase = phase
        self.encoder_mask = encoder_mask
        self.missed = missed
        self.late_us = late_us
        self.longest_us = longest_us


class Stage:
    """The three motors in closed loop. Needs firmware 3_servo and a saved calibration."""

    FLASH = "scripts/servo.sh flash"

    def __init__(self, board=None, log=None):
        self.board = board or Board()
        self.log = log  # csv writer: gets every sample
        self.status = None

    def connect(self):
        self.board.connect()
        self.board.stop()
        self.read_status()

    def disconnect(self):
        if self.board.serial:
            try:
                self.board.send("x")
            finally:
                self.board.disconnect()

    def read_status(self, timeout=3):
        self.status = None
        deadline = time.time() + timeout
        while self.status is None:
            if time.time() > deadline:
                raise BoardError(f"No answer. Flash it first: {self.FLASH}")
            self.read()
        return self.status

    def home(self, motors=MOTORS, timeout=40):
        """Finds the left stop of each motor, then goes to the middle and holds."""
        self.board.drain()  # what piled up while the user was reading
        self.board.send(f"h,{motor_mask(motors)}")
        deadline = time.time() + timeout
        while self.read() is None:
            if time.time() > deadline:
                raise BoardError("left stop not found")

    def start_move(self, motor, target, speed=30):
        self.board.send(f"m,{motor},{target:.4f},{speed}")

    def move(self, targets, speed=30, hold=0.8, timeout=25):
        """Moves the motors in `targets` {motor: deg} together; returns their samples until all held for `hold` s."""
        for motor, target in targets.items():
            self.start_move(motor, target, speed)
        samples = {motor: [] for motor in targets}
        arrived_ms = {}
        deadline = time.time() + timeout
        while time.time() < deadline:
            sample = self.read()
            if sample is None or sample.motor not in targets:
                continue
            samples[sample.motor].append(sample)
            if sample.motor not in arrived_ms and sample.arrived(targets[sample.motor]):
                arrived_ms[sample.motor] = sample.ms
            if len(arrived_ms) == len(targets) and sample.ms - max(arrived_ms.values()) >= hold * 1000:
                return samples
        raise BoardError("the move did not finish")

    def read(self):
        """Handles one line from the board; returns its Sample, or None if it was something else."""
        self.board.keep_alive()
        line = self.board.read_line()
        if not line:
            return None
        kind, *fields = line.split(",")
        try:
            if kind == "E" and len(fields) == 7:
                sample = Sample.parse(fields)
                if self.log:
                    self.log.writerow(sample.values())
                return sample
            self.handle(kind, fields)
        except ValueError:
            pass  # a damaged line; the next one comes 10 ms later
        return None

    def handle(self, kind, fields):
        """The lines every firmware sends: status, refused, switched off."""
        if kind == "O":
            motor, reason = fields[0], fields[1]
            raise BoardError(f"all motors off: {reason}" + (f" (motor {motor})" if motor != "0" else ""))
        if kind == "?":
            raise RefusedError("the board refused the command")
        if kind == "I" and len(fields) == 5:
            self.status = Status(*[int(field) for field in fields])
