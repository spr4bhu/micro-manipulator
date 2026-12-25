import time

from micromanipulator.board import MOTORS, Board, BoardError

FAULTS = ["no answer", "SDA stuck low", "SCL stuck low", "bad data", "wild reading", "direction flipped (DIR pin)",
          "chip lost power"]
LOOP_FIELDS = ["ms", "ticks", "missed", "late_us", "longest_us", "recovery_us"]
ENCODER_FIELDS = ["state", "raw", "abs", "epoch", "reads", "recoveries", "last", "status", "agc", "mag", "sda_ns",
                  "scl_ns"]
LOG_COLUMNS = LOOP_FIELDS + [f"{name}{motor}" for motor in MOTORS for name in ENCODER_FIELDS + FAULTS]
COUNTS_PER_DEGREE = 354


class Encoder:
    """One encoder's line: ENCODER_FIELDS as attributes, and how often each of FAULTS has happened."""

    def __init__(self, text):
        values = [int(value) for value in text.split(",")]
        if len(values) != len(ENCODER_FIELDS) + len(FAULTS):
            raise ValueError(f"{len(values)} values for one encoder")
        for name, value in zip(ENCODER_FIELDS, values):
            setattr(self, name, value)
        self.fault_counts = values[len(ENCODER_FIELDS):]

    @property
    def online(self):
        return bool(self.state)

    def new_faults(self, earlier):
        """{fault: count} since the `earlier` reading of the same encoder."""
        pairs = zip(FAULTS, earlier.fault_counts, self.fault_counts)
        return {name: after - before for name, before, after in pairs if after > before}

    def values(self):
        return [getattr(self, name) for name in ENCODER_FIELDS] + self.fault_counts


class EncoderStream:
    """The readings of firmware 1_encoders, one set every 20 ms."""

    def __init__(self, board=None, log=None):
        self.board = board or Board()
        self.log = log  # csv writer: gets every reading
        self.ms = None
        self.encoders = []

    def connect(self):
        self.board.connect()

    def disconnect(self):
        self.board.disconnect()

    def drain(self):
        self.board.drain()

    def read(self, timeout=3):
        """Waits for the next reading; returns the three encoders."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            line = self.board.read_line()
            if not line or not line.startswith("E,"):
                continue
            last_ms = self.ms
            try:
                self.parse(line[2:])
            except ValueError:
                continue
            if last_ms is not None and self.ms < last_ms:
                raise BoardError("The ESP32 restarted.")
            if self.log:
                self.log.writerow([getattr(self, name) for name in LOOP_FIELDS] +
                                  [value for encoder in self.encoders for value in encoder.values()])
            return self.encoders
        raise BoardError("No data. Flash it first: scripts/encoders.sh flash")

    def parse(self, text):
        loop, *encoders = text.split(";")
        loop = [int(value) for value in loop.split(",")]
        encoders = [Encoder(encoder) for encoder in encoders]
        if len(loop) != len(LOOP_FIELDS) or len(encoders) != len(MOTORS):
            raise ValueError("incomplete line")
        for name, value in zip(LOOP_FIELDS, loop):
            setattr(self, name, value)
        self.encoders = encoders

    def wait_online(self, motor, online=True, timeout=60):
        """Reads until the encoder is online (or offline); returns False if that takes longer than `timeout` s."""
        deadline_ms = self.ms + timeout * 1000
        while self.encoders[motor - 1].online != online:
            if self.ms > deadline_ms:
                return False
            self.read()
        return True
