# TWSBR identification firmware (thesis T0)

> Place as `CLAUDE.md` in the root of the `TWSBR-Identification` project. It holds standing rules only.
> Task-specific instructions go in the prompt, not here.

## Scope
- Data-acquisition firmware for identifying the discrete model of the TWSBR (two-wheeled self-balancing robot). Recordings: B0, B1, B2, E1, E5, E6, S1_PD0, Y0.
- This is NOT controller research. The stabilizing controller is only a means of collecting data (static output feedback, Eq. 3.20 of the proposal).
- Do only what is asked. Do not add features. Suggestions are welcome, but keep them separate from the work itself.
- Identification is done offline in MATLAB. MATLAB scripts do NOT belong in this project; they go in
  `D:\Kuliah\SKRIPSI RAHMAT\TWSBR\MATLAB\`.
- `Testing-TWSBR` (sibling folder) is the reference code. READ-ONLY. Do not modify it.

## Reference documents (priority order)
1. Proposal: `D:\Kuliah\SKRIPSI RAHMAT\PROPOSAL SKRIPSI RACHMAT GIFARI (235060300111004).pdf`
   Sections 3.1 (timing and one-sample delay), 3.3 (firmware, logger, Tables 3.5 and 3.6),
   3.4 (sign conventions Table 3.7, physical measurements, actuator characterization B2), 3.5 (excitation, Table 3.9, file naming), 3.8 and 3.9.
2. Advisor's notes: `D:\Kuliah\SKRIPSI RAHMAT\Catatan_Pembimbing_Rachmat_v1_Asesmen_Proposal_dan_Sinkronisasi_Dataset.pdf`
   Section 3 (shared dataset format, example JSON).
3. Verified hardware reference code: `..\Testing-TWSBR\main\` (especially `twsbr_config.h`).
4. `SOP_Identifikasi_Perancangan_TWSBR_v1.1.pdf` and `PANDUAN_TWSBR_Robot2.pdf` are for information only.
   Do NOT copy pins, encoder counts or any other number from them: they describe a different platform/configuration.
- Distinguish: facts from documents, standard theory, and your own guesses. Never invent parameter values; if unknown, write "not measured yet" and ask.

## Platform (actual PCB; DIFFERS from proposal Table 3.3 and from PANDUAN)
- ESP32 DevKit V1, ESP-IDF 6.0.2, FreeRTOS tick 1000 Hz, CPU 160 MHz.
- MPU6050 (I2C 400 kHz), Yahboom AT8236 driver (PWM 20 kHz, 11-bit, slow decay), JGB37-520 motors, microSD (SPI), on-board LED GPIO2.
- Pins: left motor IN1/IN2 = 25/26; right motor IN1/IN2 = 27/14; left encoder (E1) = 34/35; right encoder (E2) = 36/39;
  I2C SDA/SCL = 21/22; MPU6050 INT = 13; SD SCK/MISO/MOSI/CS = 18/19/23/4; supply-voltage ADC = 32.
- Motor and encoder signs (verified 2026-11-28, see `Testing-TWSBR/main/twsbr_config.h`): SIGN_MOTOR_L = -1, SIGN_MOTOR_R = +1, SIGN_ENC_L = +1, SIGN_ENC_R = -1.
- Counts per wheel revolution = 11 x 18.8 x 4 = 827.2 (calibrated, not 836).
- Effective wheel radius r is NOT yet measured (rolling test, Eq. 3.13). PROVISIONAL (2026-12-03): 0.03375 m, half of the wheel diameter, until the rolling test is done. Keep the TODO and `r_source` in the header; do not use 65 mm as a final value.
- Motor supply (DIFFERS from proposal 3.2): battery -> auto buck-boost 12 V -> driver VM (decided 2026-12-03). The supply-voltage ADC sees the converter output, so the 10.5 V limit does NOT protect the LiPo (balance-connector alarm needed). Regenerative VM rise must be checked with an oscilloscope. Module model/rating: not recorded yet.
- Supply voltage effective scale (V_supply / ESP32 ADC reading): 11.51, PROVISIONAL single-point calibration 2026-12-03, multimeter 12.00 V on VM (earlier: 10.92 on 2026-11-28, 11.75 on 2026-12-03; nominal divider 11). Needs a multi-voltage check.
- V_a = D x 12.00 V nominal, not the ADC reading (decided 2026-12-03, DIFFERS from proposal 3.3; the ADC is too noisy). The record field `vs` and the supply limits still use the ADC. Header keys `va_source`, `vs_nominal_v`. Check VM with a multimeter before and after each session.
- Do not use any other pin without asking. GPIO14 (BIN2) may move the motor during reset/boot and its handling is still UNDECIDED.

## Sign conventions (shared platform rules)
- x, voltage, duty: positive = forward. Body angle: positive = leaning forward. Yaw: positive = counter-clockwise seen from above.
- MPU6050: +X axis points to the rear of the robot. Sign factors: SX = +1, SY = -1, SZ = +1, SYAW = +1.
- Pins and sign factors are defined in ONE header only.

## Code rules
- Single-precision float, compile with `-Wdouble-promotion`. No float in ISRs (ISR only timestamps).
- Static allocation. No printf or SD access in the control task. Use `xTaskDelayUntil` for the period.
- Use the new ESP-IDF drivers (`i2c_master`, not `driver/i2c.h`).
- Main Ts = 5 ms. Control task on core 1, SD writer on core 0, FreeRTOS queue with zero wait time; dropped records show up as gaps in the k counter.
- Duty D_{k-1} is applied at the START of cycle k (deterministic one-sample delay, section 3.1). The cycle order is identical for all applications, so the U1 verification holds for all of them.
- Settings that must live in `sdkconfig.defaults`: `CONFIG_FREERTOS_HZ=1000`, FATFS long file names (heap), 4 MB flash, CPU 160 MHz.
  (The fresh project template sets FREERTOS_HZ=100, which is wrong here.)

## Data format
- One record per cycle, fixed 80-byte binary, little-endian, identical for every recording type (proposal Table 3.5). Unused channels stay in the record (filled with zero); the format never changes between recordings.
- Each file starts with a header holding the full configuration. The JSON sidecar is generated on the PC, not by the firmware.
- File names: `scenario_config_parameter_replicate`, no decimal point in parameter values.
- Recordings that stopped on a safety limit or contain gaps in k are not used for estimation.

## Project structure
- `components/` used moderately, not one component per file.
  - `twsbr_platform`: configuration (pins, signs, constants), MPU6050 driver, PCNT encoders, LEDC motors, supply-voltage reading, safe outputs, angle filter.
  - `twsbr_logger`: 80-byte record struct, header, queue, SD writer task.
  - Further components (e.g. PRBS excitation, static controller) only when actually needed.
- `main/`: one source file per application (B0, B1, B2, ...), selected by a single macro in the config header.

## Safety (mandatory)
- Do not flash and do not run motors without my approval. All motors are off at start and on error.
- B2 actuator tests only with the wheels lifted and touching nothing; current stays far below the driver protection limit of 4.2 A.
- Closed-loop recording safety limits: |phi| > 15 deg or |x| > 0.5 m stops the recording and zeroes the duty. Supply voltage below 10.5 V ends the session.
- When unsure about hardware, ask. Do not guess.

## Reporting
- Answer me in Indonesian; technical terms stay in English. Code, comments and identifiers in English.
- State what was verified (build, unit test, re-reading the file) and what has NOT been tested on the robot.