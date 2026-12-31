# AuraPilot Mk0

Bare-bones fixed-wing autopilot firmware for an **STM32F405 Wing V2 clone** flight controller (STM32F405RGT6), written from scratch in C++ with PlatformIO in the summer of 2025.

Mk0 is the foundation layer rather than a finished autopilot: a 1 kHz sensor loop, attitude estimation, barometric altitude and high-rate logging to the on-board flash. It does not drive servos yet, so it cannot fly an aircraft.

## What it does

- **1 kHz scheduler.** A fixed-rate loop timed from `micros()` reads the IMU every tick and hands out the slower tasks from it (one per tick, highest rate first).
- **Attitude estimation.** ICM-42688-P gyro and accelerometer data go through a Madgwick filter at 1 kHz to give roll, pitch and yaw.
- **Barometric altitude.** A DPS310 driver written against the datasheet: reads the factory calibration coefficients, applies the compensation polynomial, and converts pressure to height.
- **Flash logging.** Packets are buffered into 256-byte pages and written to the 16 MB SPI NOR flash using DMA, so page writes don't stall the 1 kHz loop. On boot, a binary search finds the first empty page so logging resumes where it stopped.
- **PC link.** A small binary protocol over USB serial to check flash usage, dump the log, erase the chip and start a 30-second logging run.

| Task | Rate | Logged during a test run |
| --- | --- | --- |
| IMU read + Madgwick update | 1 kHz | - |
| Raw acceleration | 500 Hz | yes |
| Orientation and body rates | 100 Hz | yes |
| Barometer | 50 Hz | yes |
| GPS slot (placeholder) | 10 Hz | no |

## Hardware

| Device | Bus | Pins |
| --- | --- | --- |
| ICM-42688-P IMU | SPI1 (core default pins) | CS `PA4` |
| DPS310 barometer | SPI2 | SCK `PB13`, MISO `PB14`, MOSI `PB15`, CS `PC13` |
| 16 MB SPI NOR flash | SPI3, TX on DMA1 Stream 5 | SCK `PC10`, MISO `PC11`, MOSI `PB5`, CS `PA15` |
| Status LED | GPIO | `PC14` |
| PC link | USB CDC | - |

These pins were mapped for one specific clone board. Check them against your own board before flashing.

## Project layout

```
src/main.cpp          Setup, 1 kHz scheduler, task dispatch
lib/PlaneState/       Shared state structs, which double as the log packet formats
lib/IMU/              ICM-42688 + Madgwick wrapper
lib/BARO/             DPS310 driver (SPI)
lib/Flash/            Flash driver, DMA page writes, serial protocol
lib/ICM42688/         Third-party IMU driver
lib/Madgwick/         Third-party AHRS filter, lightly modified
```

## Build and flash

1. Install [PlatformIO](https://platformio.org/) (the VS Code extension or the CLI).
2. Put the board into DFU mode and connect it over USB.
3. Build and upload:

```
pio run -t upload
```

The LED blinks five times once the sensors and flash are initialised.

## Serial protocol

All commands are single bytes at 115200 baud. Send a ping first; the board then listens for further commands until 10 seconds pass without one. Set `serialDebug = true` in `main.cpp` to get human-readable debug text instead (this disables the protocol).

| Command | Byte | Reply |
| --- | --- | --- |
| Ping | `0xAA` | `0xFF` |
| Flash status | `0xB0` | `0xB1`, then used page count (`uint32`, little-endian) |
| Dump flash | `0xC0` | `0xC1`, then every used page as raw bytes |
| Erase flash | `0xE0` | `0xE1` every 500 ms while erasing, then `0xE2` |
| Run logging test | `0xF0` | `0xF1`, then logs for 30 s |

## Log format

The log is a stream of packets that runs across page boundaries. Each packet is one of the packed structs in `PlaneState.h` followed by a one-byte checksum:

```
[id: uint8][timestamp ms: uint32][payload: little-endian floats][checksum: uint8]
```

| ID | Packet | Payload |
| --- | --- | --- |
| `0x02` | Orientation | roll, pitch, yaw (deg), roll/pitch/yaw rate (deg/s) |
| `0x03` | Raw acceleration | x, y, z (g) |
| `0x04` | Barometer | height (m), pressure (Pa), temperature (°C) |

The checksum starts at `0xAA`; for each byte it XORs the byte in, rotates left by one bit and adds the byte index (see `Flash16MB::checkSum`). The last page of a run is padded with `0xFF`. A test run writes about 13 kB/s, so the chip holds roughly 20 minutes of data.

## Status and known limitations

- GPS, RC input, servo output, stabilisation and battery monitoring have packet definitions or scheduler slots but no implementation.
- No magnetometer, so yaw drifts.
- The IMU SPI clock is requested at 80 MHz and ends up above the ICM-42688-P's 24 MHz limit. It should be lowered.
- Page writes assume the flash has finished programming the previous page; there is no busy check between pages.
- No PC-side dump/decoder tool is included in this repository.
- No unit tests. CI only checks that the firmware builds.

## Third-party code

- [`ICM42688`](https://github.com/finani/ICM42688) by Inhwan Wee, MIT licence.
- [`MadgwickAHRS`](https://github.com/arduino-libraries/MadgwickAHRS) (Arduino wrapper around Sebastian Madgwick's algorithm), GNU GPL as stated in its source headers. Modified here to add `setBeta()` and to tune the gain for a 1 kHz update rate.
