/*
 * b2_config.h - parameters of the actuator characterization (B2)
 *
 * Duty values are magnitudes; the direction comes from the "sel" command.
 * Current estimates assume R ~ 4 ohm (3 A stall at 12 V, proposal). R_ef is NOT
 * measured yet: recompute after the locked-rotor test.
 * Reasons for every value: docs/rancangan_tahap1.md, section 6.4.
 */
#pragma once

#include "twsbr_config.h"

#define B2_CYCLES(sec)          ((uint32_t)((sec) * (1000.0f / (float)CTRL_PERIOD_MS) + 0.5f))

/* Supply limits (VM = buck-boost output: 10.5 V does NOT protect the battery) */
#define B2_VS_OPEN_MIN_V        (11.0f)
#define B2_VS_OPEN_MAX_V        (12.8f)
#define B2_VS_UNDER_V           (10.5f)
#define B2_VS_UNDER_CYCLES      40U         /* 200 ms */
#define B2_VS_OVER_V            (13.5f)     /* coarse guard only, watch the oscilloscope */
#define B2_VS_OVER_CYCLES       2U
#define B2_VS_ERR_CYCLES        10U

/* Operator current limit for the typed multimeter readings */
#define B2_ILIM_DEFAULT_A       (1.0f)
#define B2_ILIM_MAX_A           (2.5f)

/* LR: locked rotor. 0.05..0.20 -> about 0.15..0.6 A at 12 V */
#define B2_LR_LEVELS            { 0.05f, 0.10f, 0.15f, 0.20f }
#define B2_LR_MAX_DUTY          (0.25f)     /* about 0.75 A */
#define B2_LR_HOLD_S            (2.0f)
#define B2_LR_HOLD_MIN_S        (1.0f)
#define B2_LR_HOLD_MAX_S        (3.0f)
#define B2_LR_REST_S            (10.0f)     /* minimum pause between steps (heating) */
#define B2_LR_MOVE_LIMIT        40          /* counts: more means the wheel is not held */
#define B2_LR_MEAS_S            (0.5f)      /* averaging window at the end of a step */

/* DZ: slow ramp up and down, one trial per file */
#define B2_DZ_RATE_PER_S        (0.01f)
#define B2_DZ_MAX_DUTY          (0.30f)     /* about 0.9 A if the wheel is jammed */
#define B2_DZ_WINDOW            40U         /* cycles = 200 ms */
#define B2_DZ_MOVE_COUNTS       10          /* moving: >= 10 counts per window (4.4 deg) */
#define B2_DZ_STOP_COUNTS       2           /* stopped: < 2 counts per window */
#define B2_DZ_TAIL_S            (1.0f)

/* NL: no load, one level per "go" */
#define B2_NL_LEVELS            { 0.15f, 0.20f, 0.25f, 0.30f, 0.35f, 0.40f, 0.45f, 0.50f }
#define B2_NL_MAX_DUTY          (0.50f)
#define B2_NL_HOLD_S            (3.0f)
#define B2_NL_HOLD_MIN_S        (1.0f)
#define B2_NL_HOLD_MAX_S        (30.0f)     /* long holds for the oscilloscope check */
#define B2_NL_MEAS_S            (1.0f)      /* speed window at the end of the hold */
#define B2_RAMP_PER_S           (0.5f)      /* NL and REV duty ramps */

/* REV: instant reversal. I ~ 2*D*Vs/R: 0.2 -> 1.3 A, 0.4 -> 2.5 A, 0.67 -> 4.2 A (OCP) */
#define B2_REV_DEFAULT_DUTY     (0.20f)
#define B2_REV_MAX_DUTY         (0.40f)
#define B2_REV_HOLD_S           (2.0f)

/* Motion plausibility */
#define B2_STALL_DUTY           (0.20f)
#define B2_STALL_CYCLES         100U        /* 500 ms without any count */
#define B2_WRONG_DIR_COUNTS     50
#define B2_REV_BLANK_CYCLES     100U        /* direction check off after the reversal */
