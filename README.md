# Micro-manipulator

A 3-axis micro-manipulator: three stepper motors hold a small stage on pairs of rods, each in closed loop with its own magnetic
encoder on an ESP32-S3.

![The micro-manipulator](docs/images/micromanipulator.png)

## Hardware

| Item | Used here |
|---|---|
| Controller | ESP32-S3-DevKitC-1 on a [custom PCB](hardware/pcb/controller) |
| Motors | 3× NEMA 17, JK42HS34-0316 |
| Drivers | 3× TB6612FNG |
| Encoders | 3× AS5600, 17 magnets on each horn |
| Supply | 9 V, 1 A |
| Frame | 3D printed |

Everything else is in [components.csv](hardware/components.csv).

## Build one

Follow the **[guide](docs/guide.md)**. It takes you through printing, the [3D assembly guide](https://spr4bhu.github.io/projects/micro-manipulator/assembly/), the
[3D wiring guide](https://spr4bhu.github.io/projects/micro-manipulator/wiring/) and calibration.

## Installation

Tested on macOS, should work on Linux. Needs git, cmake, ninja and Python 3.

```sh
scripts/setup.sh         # installs ESP-IDF 5.5 and the Python package; safe to run again
```

## Run

```sh
scripts/encoders.sh flash  && scripts/encoders.sh turn     # test the encoders by hand
scripts/calibrate.sh flash && scripts/calibrate.sh run     # calibrate, saved on the ESP32
scripts/servo.sh flash     && scripts/servo.sh sweep       # move in closed loop
scripts/stage.sh flash     && scripts/stage.sh grow        # rods on: move the stage in x, y and z
```

See [docs/scripts.md](docs/scripts.md) for every command.

## Folders

| Folder | What it is |
|---|---|
| [docs](docs) | The [guide](docs/guide.md) and [every command](docs/scripts.md) |
| [firmware](firmware) | Four ESP-IDF apps and their shared components |
| [hardware](hardware) | STL files, CAD source, PCB and component list |
| [micromanipulator](micromanipulator) | Python package that talks to the board |
| [scripts](scripts) | Setup, flashing, calibration, motor tests and moving the stage |

## Contributors

- [Shashvat](https://github.com/spr4bhu)
- [Atharva](https://github.com/athralk)
- [Shwet](https://github.com/shwetk0209)

## Acknowledgements

Inspired by the [Diffraction Limited Micro-Manipulator](https://www.youtube.com/watch?v=MgQbPdiuUTw&t=149s). The horn, the stage and
the actuator layout come from its [repo](https://github.com/0x23/MicroManipulatorStepper), under its
[MIT license](hardware/LICENSE-MicroManipulatorStepper).
