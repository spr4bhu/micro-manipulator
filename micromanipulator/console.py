# What the scripts print and ask, and where they save their logs.
import os
import sys
import time

from micromanipulator.board import MOTORS, BoardError, missing_encoders

LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs")


def check(ok, name, text):
    print(f"\r   {'PASS' if ok else 'FAIL'}  {name:24} {text}")
    return ok


def progress(text):
    print(f"\r   {text:42}", end="", flush=True)


def ask(text):
    """Waits for ENTER. One pressed before the question was on the screen does not count."""
    if sys.stdin.isatty():
        import termios

        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    input(text)


def log_path(name):
    """A new path in logs/, without the extension."""
    os.makedirs(LOG_DIR, exist_ok=True)
    return os.path.join(LOG_DIR, time.strftime(f"{name}_%Y%m%d_%H%M%S"))


def report_encoders(encoder_mask):
    missing = missing_encoders(encoder_mask)
    for motor in MOTORS:
        print(f"   encoder {motor}: {'NOT FOUND' if motor in missing else 'ok'}")
    return not missing


def require_encoders(encoder_mask, motors):
    if missing_encoders(encoder_mask, motors):
        raise BoardError("Unplug the adapter, then the USB. Adapter in first, USB last, and try again.")


def check_loop(missed, late_us, longest_us):
    return check(missed == 0 and late_us <= 100, "Loop",
                 f"{missed} ticks missed, latest {late_us} us, longest {longest_us} us")


def finish(ok, path):
    print(f"\n{'PASS' if ok else 'FAIL'}   saved in logs/{os.path.basename(path)}")


def run(main):
    """Runs a script's main() and turns its result or error into an exit code."""
    try:
        sys.exit(0 if main() else 1)
    except KeyboardInterrupt:
        print("\nStopped. The motors switch off within 1 s.")
    except OSError as error:
        print(f"\nSTOPPED: USB connection lost ({error})")
    except (RuntimeError, ValueError, KeyError) as error:
        print(f"\nSTOPPED: {error}")
    sys.exit(1)
