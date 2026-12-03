# TWSBR-Identification

Data-acquisition firmware for identifying the discrete-time model of a **two-wheeled self-balancing robot (TWSBR)**, built with ESP-IDF on an ESP32. It is part of an undergraduate thesis project.

The firmware only collects data. It is not a controller research project, and the identification itself is done offline in MATLAB.

> **Status: work in progress (version 0.1.0).** This README is temporary and will be updated as the project develops.

## Project status

| Application / recording | Purpose | Status |
|---|---|---|
| `rectest` | Foundation test: record IMU and encoders, motors never driven | Implemented |
| `B2` | Actuator characterization (locked rotor, no load, dead zone, reversal) | Implemented; actuator constants not final |
| `B0`, `B1` | Static noise and fall test | Planned, see [docs/prompt_b0_b1.md](docs/prompt_b0_b1.md) |
| `E1`, `E5`, `E6`, `S1_PD0`, `Y0` | Remaining identification recordings | Not implemented yet |

## Hardware

| Part | Description |
|---|---|
| MCU | ESP32 DevKit V1 |
| IMU | MPU6050 (I2C, 400 kHz) |
| Motor driver | Yahboom AT8236 (PWM 20 kHz, 11-bit, slow decay) |
| Motors | JGB37-520 with quadrature encoders, 827.2 counts per wheel revolution |
| Storage | microSD card over SPI, FAT32 |
| Motor supply | Battery, auto buck-boost 12 V, driver VM |

### Pin assignment

| Function | GPIO |
|---|---|
| Left motor IN1 / IN2 | 25 / 26 |
| Right motor IN1 / IN2 | 27 / 14 |
| Left encoder A / B | 34 / 35 |
| Right encoder A / B | 36 / 39 |
| I2C SDA / SCL | 21 / 22 |
| MPU6050 INT | 13 |
| microSD SCK / MISO / MOSI / CS | 18 / 19 / 23 / 4 |
| Supply-voltage ADC | 32 |
| On-board LED | 2 |

Pins, sign factors and platform constants are defined only in [twsbr_config.h](components/twsbr_platform/include/twsbr_config.h).

### Sign conventions

- Position `x`, voltage and duty: positive = forward.
- Body angle: positive = leaning forward.
- Yaw: positive = counter-clockwise seen from above.

### Provisional values

| Quantity | Value | Note |
|---|---|---|
| Wheel radius | 0.03375 m | Half of the wheel diameter, until the rolling test is done |
| Supply-voltage ADC scale | 11.51 | Single-point calibration |
| Supply voltage used for `V_a = D * V` | 12.00 V (nominal) | The ADC reading is still recorded and drives the supply limits |
| Complementary filter time constant | 0.5 s | |
| Balance angle offset | 0 rad | Not measured yet |

## Safety

**Read this before flashing or powering the motors.**

- GPIO14 (right motor IN2) may move the motor during reset or boot. Keep the motor supply **off** while flashing and resetting.
- Run B2 only with the wheels lifted and touching nothing.
- **Space** or **x** (no Enter needed) stops the motors. Keep a motor supply switch within reach as well.
- The supply-voltage ADC measures the buck-boost output, so the 10.5 V limit **does not protect the LiPo battery**. Use a LiPo alarm on the balance connector.
- A buck-boost converter generally cannot absorb regenerated current. Check the VM rise with an oscilloscope before running reversal tests.
- The limit for closed-loop recordings (not implemented yet) is |body angle| > 15 deg or |x| > 0.5 m.

## Repository layout

```text
TWSBR-Identification/
├── components/
│   ├── twsbr_platform/   configuration, MPU6050, encoders, motors, supply voltage,
│   │                     angle filter, LED, safe outputs
│   └── twsbr_logger/     80-byte record, file header, queue, SD writer task
├── main/
│   ├── main.c            runs the application selected by TWSBR_APP
│   ├── ctrl_cycle.c      5 ms control cycle shared by all applications
│   ├── console.c         serial commands and stop key
│   ├── app_common.c      shared header fields and helpers
│   ├── app_rectest.c     foundation test
│   ├── app_b2.c          B2 commands and files
│   ├── b2_engine.c       B2 motor sequences and safety limits
│   └── b2_config.h       B2 test parameters
├── docs/                 design notes and test procedures (in Indonesian)
├── CMakeLists.txt
└── sdkconfig.defaults
```

## Getting started

### Requirements

- ESP-IDF 6.0.2
- An ESP32 DevKit V1 connected over USB
- A FAT32-formatted microSD card (the firmware never formats the card and never overwrites files)

### Select the application

Edit `TWSBR_APP` in [twsbr_config.h](components/twsbr_platform/include/twsbr_config.h):

```c
#define TWSBR_APP               TWSBR_APP_B2    /* or TWSBR_APP_RECTEST */
```

### Build, flash and monitor

Run these from the project folder in an activated ESP-IDF terminal. Replace `COMx` with the serial port of your board.

```powershell
idf.py build
```

```powershell
idf.py -p COMx flash monitor
```

Exit the monitor with `Ctrl+]`. Required `sdkconfig` settings (1000 Hz FreeRTOS tick, FATFS long file names, 4 MB flash, 160 MHz CPU) are stored in [sdkconfig.defaults](sdkconfig.defaults).

## Usage

### rectest

Recording starts automatically after the gyro calibration (keep the robot still) and lasts 60 s. Files are named `TEST_OFF_T05_rNN`.

### B2 serial commands

Commands are sent over the serial monitor and end with Enter, except the stop key.

| Command | Function |
|---|---|
| Space or `x` | Stop immediately |
| `sel:L,FWD,DZ` | Select wheel (`L`, `R`), direction (`FWD`, `BWD`) and test (`LR`, `NL`, `DZ`, `REV`) |
| `supply:lab` / `supply:bb` | Declare the supply: lab supply, or battery with buck-boost (`REV` requires `bb`) |
| `open` | Check the supply voltage, create a file and start recording |
| `go` / `go:0.12` | Run the next step of the level list, or a given duty (`DZ` accepts `go` only) |
| `hold:3` | Hold time in seconds (`LR` 1 to 3, `NL` 1 to 30) |
| `i:0.152` | Store a multimeter current reading in A |
| `v:12.01` | Store an external supply voltage reading in V |
| `ilim:1.0` | Operator current limit in A, set before `open` |
| `close` / `st` / `h` | Close the file / show status / show help |

The full test procedure is in [docs/uji_b2.md](docs/uji_b2.md).

### LED (GPIO2)

| LED | Meaning |
|---|---|
| Off | Not recording |
| On | Recording |
| Slow blink | File closed correctly |
| Fast blink | SD error or failed start |

## Timing

- Sampling period `Ts` = 5 ms. The control task runs on core 1 and the SD writer on core 0.
- The duty computed in cycle `k-1` is applied at the start of cycle `k`, giving a deterministic one-sample delay.
- The control task never waits for the SD card. A dropped record shows up as a gap in the `k` counter.

## Data format

Each recording produces two files with the same name:

- `.BIN`: a 4096-byte ASCII header with the full configuration, followed by fixed 80-byte little-endian records (`rec80_v1`), one per cycle. The layout is defined in [twsbr_record.h](components/twsbr_logger/include/twsbr_record.h).
- `.EVT`: a CSV event log (`event,step,k,duty_cmd,vs_v,va_v,current_a,value,n,note`).

File names follow `scenario_config_parameter_replicate`, for example `B2_L_FWD_DZ_r01.BIN`.

Recordings that stopped on a safety limit or contain gaps in `k` are not used for estimation.

## Offline processing

MATLAB scripts are kept outside this project. The reader `read_twsbr_bin.m` loads a recording and creates the JSON sidecar next to the `.BIN` file.
