# Scripts

Run them from the repo folder.

| Script | What it does | Motors |
|---|---|---|
| [`setup.sh`](#setupsh) | Installs everything | |
| [`flash.sh`](#flashsh) | Builds a firmware app and loads it onto the ESP32 | off |
| [`encoders.sh`](#encoderssh) | Tests the encoders | off |
| [`calibrate.sh`](#calibratesh) | Calibrates the motors | move |
| [`servo.sh`](#servosh) | Tests the closed loop | move |
| [`stage.sh`](#stagesh) | Moves the stage in x, y and z | move |

`encoders.sh`, `calibrate.sh`, `servo.sh` and `stage.sh` each need their own firmware. Load it once with `flash` before you use that script.

Anything that moves a motor says so first and waits for ENTER. **Ctrl-C or the BOOT button stops the motors.** Take the rods off
for `calibrate.sh` and `servo.sh`; `stage.sh` is for when they are on.

Each check prints PASS or FAIL with the measured value and its limit. The data is saved in `logs/`.

## setup.sh

```sh
scripts/setup.sh           # ESP-IDF 5.5 in ~/esp and the Python package in .venv
scripts/setup.sh --cad     # also what the CAD source needs (Python 3.12)
```

Safe to run again: it skips what is already there.

## flash.sh

```sh
scripts/flash.sh 1_encoders
scripts/flash.sh 2_calibrate
scripts/flash.sh 3_servo
scripts/flash.sh 4_stage
```

`scripts/encoders.sh flash` is short for the first one, and so on. The calibration stays on the ESP32 when you load another app.

The USB port is found by itself. To choose one:

```sh
MICROMANIPULATOR_PORT=/dev/ttyACM1 scripts/flash.sh 3_servo
```

## encoders.sh

| Command | What it does |
|---|---|
| `flash` | Loads `1_encoders` |
| `watch` | Shows the three angles live, until Ctrl-C |
| `turn` | You turn each horn from its left stop to its right stop |
| `turn n` | The same, only motor n (1, 2 or 3) |
| `soak` | Nobody touches anything for 10 minutes; counts lost readings. `--minutes n` changes the time |
| `plug` | You pull each encoder plug and put it back, 10 times. Adapter unplugged, USB in. `--times n` changes how often |

`turn` checks:

| Check | Passes when |
|---|---|
| No faults | No reading was lost or wild |
| Counts one way | The angle never goes back by 3° or more. If it does, the horn is at the wrong height |
| Full travel | The horn turned 75 to 92° |
| Magnet strength | The weakest reading is at least 150 |

## calibrate.sh

| Command | What it does | Time |
|---|---|---|
| `flash` | Loads `2_calibrate` | |
| `look` | Shows which encoders are found, motors off | |
| `run` | Calibrates all three motors and saves the result | 95 s |
| `run n` | The same, only motor n | 95 s |
| `check` | Finds the left stop again and compares it with the saved calibration | 20 s |

Calibrate again whenever you move a horn, a magnet or an encoder. `check` is the quick test after the power was off.

`run` checks:

| Check | Passes when |
|---|---|
| Check pass | The new calibration is right within 0.10° on a second pass |
| Travel, 5 times | The distance between the stops is the same within 0.05° |
| Saved on the chip | The calibration is stored |
| Horn grips the shaft | It moved 0.20° at most. If more, tighten the horn and motor screws |

`check` passes when the saved calibration is still right within 0.10° and the left stop within 1°.

## servo.sh

| Command | What it does | Time |
|---|---|---|
| `flash` | Loads `3_servo` | |
| `look` | Shows which encoders are found, motors off | |
| `sweep` | All horns from 5° to 79° and back, 5 times. `sweep n` for one motor | 50 s |
| `all` | All three to 5 positions, from both sides, then holding still | 2 min |
| `test n` | Motor n: 6 angles from both sides, small steps, then holding still | 2 min |

`--hold n` makes `all` and `test` hold still for n seconds instead of 60. Angles count from the left stop.

| Check | Passes when |
|---|---|
| Reaches the target, reaches both ends | Within 0.02°, 5 µm at the horn's arm |
| Both sides agree, same place each time | Within 0.02° |
| Settles | In 0.5 s or less |
| Keeps up | Never more than 0.6° behind while moving |
| Steps of 0.02° | Each within 0.01° |
| Others moving | A moving motor pushes the others by 0.05° at most |
| Holds still | The reading moves 0.02° at most |
| Loop | The ESP32 did not miss a single one of its 1000 corrections a second |

## stage.sh

Turn the horns roughly to the middle by hand before you switch on: each within 28°. If one reads far off, the script asks you to look.

| Command | What it does |
|---|---|
| `flash` | Loads `4_stage` |
| `look` | Shows the encoders and the horn angles, motors off |
| `centre` | Finds the horns, takes the stage to the middle and holds for 10 s |
| `grow` | Goes round a box of ±0.5 mm, then 1, 2, 3, 4 and 5 mm, and asks before each bigger one |
| `move x y z` | Goes to one place, in mm from the middle, and holds there |

Every command except `look` starts like `centre`. **Any key during a move switches the motors off.** Moves stay within ±0.5 mm;
`--box n` allows more, up to ±5 mm.

Motor 1 moves x, motor 2 y, motor 3 z. All three horns in the middle is 0, 0, 0. The positions come from the encoders on the horns: a rod
that has come off its ball does not show, so watch the balls.

The size of the machine is in `firmware/components/core/geometry.h`. Put the length of your own rods there.

| Check | Passes when |
|---|---|
| Holds still | No horn moves more than 0.05° |
| Arrives, largest good box | Within 0.02 mm |

## Your own moves

With `4_stage` loaded and the motors calibrated, save this as `move.py`:

```python
from micromanipulator.manipulator import Manipulator

stage = Manipulator()
stage.connect()
try:
    stage.start()                         # finds the horns
    stage.move_to(0, 0, 0)                # mm from the middle
    stage.set_box(2)                      # allows moves up to 2 mm each way
    stage.move_to(1.5, 0, -0.5, speed=1)  # mm per second
finally:
    stage.disconnect()                    # motors off
```

```sh
.venv/bin/python move.py
```
