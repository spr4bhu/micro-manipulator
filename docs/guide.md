# Guide

The complete guide to assembling and setting up the micro-manipulator.

## 1. Print the parts

Print one of each file in [hardware/stl](../hardware/stl), except:

| File | Print |
|---|---|
| `motor_mount`, `motor_horn` | 3 |
| `ball_plate` | 6 |
| `cord_collet` | 12 |
| `tube_clamp_bottom`, `tube_clamp_top` | 2 each |

The screws, motors and electronics are in [components.csv](../hardware/components.csv).

## 2. Build the frame

Follow the **[3D assembly guide](https://spr4bhu.github.io/projects/micro-manipulator/assembly/)**, steps 1 to 12. The rods go on after calibration.

![The finished frame](images/frame.png)

## 3. Wire it

First set the buck converter, with the ESP32 and the jumper JP1 still off the board: connect the 9 V adapter, turn the small
screw on the converter until a meter reads 5.0 V between OUT+ and GND, then unplug the adapter.

Then follow the **[3D wiring guide](https://spr4bhu.github.io/projects/micro-manipulator/wiring/)**.

![Everything plugged in](images/wiring.png)

## 4. Install the software

```sh
scripts/setup.sh
```

This installs ESP-IDF, which builds the firmware, and the Python package that talks to the board.

## 5. Test and calibrate

Run these three in order, with the rods off and the horns free to turn. Each has its own firmware, loaded with `flash`, and
prints PASS or what went wrong. [scripts.md](scripts.md) explains every command.

**Ctrl-C or the BOOT button stops the motors.**

### Encoders: can the board see each horn turn?

```sh
scripts/encoders.sh flash
scripts/encoders.sh turn
```

Turn each horn by hand, slowly, from its left stop to its right stop when told. The motors stay off.

### Calibration: where exactly is each horn?

```sh
scripts/calibrate.sh flash
scripts/calibrate.sh run
```

Keep your hands away for about 95 seconds. All three horns move from stop to stop, five times. The result is saved on the
ESP32. Calibrate again whenever you move a horn, a magnet or an encoder.

### Closed loop: does each motor go where it is told?

```sh
scripts/servo.sh flash
scripts/servo.sh sweep
scripts/servo.sh all
```

`sweep` moves the horns from end to end, five times. `all` sends the motors to several
positions from both sides, then checks that they hold still.

## 6. Add the rods and the stage

When all three tests pass, unplug the power and finish the **[3D assembly guide](https://spr4bhu.github.io/projects/micro-manipulator/assembly/#step-13)**, steps 13 to 20.

## 7. Move the stage

Measure your rods without the balls and put the length in `firmware/components/core/geometry.h`. Turn the horns roughly to the middle
by hand, then:

```sh
scripts/stage.sh flash
scripts/stage.sh centre
scripts/stage.sh grow
```

`centre` takes the stage to the middle. `grow` makes the moves bigger step by step, so you find out how far your build goes before a
ball lifts. After that, `scripts/stage.sh move 0.2 0 0` goes to any place in mm.

Take the rods off again before you repeat a calibration or a sweep: the horns swing from one end to the other.
