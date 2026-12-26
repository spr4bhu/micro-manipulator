import glob
import os
import time

MOTORS = (1, 2, 3)
BAUDRATE = 115200
KEEP_ALIVE_INTERVAL = 0.3  # seconds; the firmware switches the motors off after 1 s of silence


class BoardError(RuntimeError):
    pass


class RefusedError(BoardError):
    """The board did not take the command. The motors hold on."""


class Board:
    """The ESP32 over USB. Commands and replies are lines of text."""

    def __init__(self, port=None, timeout=0.2):
        self.port = port
        self.timeout = timeout
        self.serial = None
        self.partial = b""
        self.last_keep_alive = 0

    def connect(self):
        import serial

        self.serial = serial.Serial(self.port or find_port(), BAUDRATE, timeout=self.timeout, exclusive=True)
        self.drain()

    def disconnect(self):
        if self.serial:
            self.serial.close()
            self.serial = None

    def send(self, command):
        self.serial.write((command + "\n").encode())

    def stop(self):
        """Switches the motors off and drops the replies still on their way."""
        self.send("\nx")
        time.sleep(0.3)
        self.drain()

    def keep_alive(self):
        if time.time() - self.last_keep_alive > KEEP_ALIVE_INTERVAL:
            self.last_keep_alive = time.time()
            self.send("k")

    def drain(self):
        self.serial.reset_input_buffer()
        self.partial = b""
        self.serial.readline()  # the rest of a line that was cut in half

    def read_line(self):
        """Returns one complete line, or None if it has not arrived yet: long lines come in pieces."""
        self.partial += self.serial.readline()
        if not self.partial.endswith(b"\n"):
            return None
        line, self.partial = self.partial.decode(errors="replace").strip(), b""
        return line


def find_port():
    port = os.environ.get("MICROMANIPULATOR_PORT")
    ports = [port] if port else sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        raise BoardError("No ESP32 found. Plug in the USB cable.")
    return ports[0]


def motor_mask(motors):
    return sum(1 << (motor - 1) for motor in motors)


def missing_encoders(encoder_mask, motors=MOTORS):
    return [motor for motor in motors if not encoder_mask & motor_mask([motor])]
