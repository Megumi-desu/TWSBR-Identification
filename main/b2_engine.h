/*
 * b2_engine.h - B2 state machine inside the control cycle (no printf, no SD)
 *
 * The command task talks to it through b2_engine_send() and reads reports with
 * b2_engine_receive(). Everything that touches the motors happens in b2_engine_hook().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ctrl_cycle.h"

typedef enum {
    B2_LR = 0,
    B2_NL,
    B2_DZ,
    B2_REV,
    B2_TEST_COUNT
} b2_test_t;

typedef enum {
    B2C_ARM = 0,        /* a file is open: tested wheel brakes at duty 0 */
    B2C_DISARM,
    B2C_GO,             /* one step */
    B2C_CURRENT,        /* value = multimeter [A] */
    B2C_VREF,           /* value = external voltage reading [V] */
} b2_cmd_type_t;

typedef struct {
    b2_cmd_type_t type;
    motor_side_t side;      /* ARM */
    float dir;              /* ARM: +1 forward, -1 backward */
    b2_test_t test;         /* ARM */
    float duty;             /* GO: magnitude */
    uint32_t hold_cycles;   /* GO: LR and NL */
    uint32_t stop_gen;      /* GO: rejected if a stop came after the command */
    float value;            /* CURRENT, VREF */
} b2_cmd_t;

typedef enum {
    B2M_EVENT = 0,      /* an event was written */
    B2M_REJECTED,       /* GO not accepted */
    B2M_STEP_DONE,      /* step finished normally */
    B2M_STEP_ABORTED,   /* stop key or motion check */
    B2M_FAULT,          /* session fault: close the file */
} b2_msg_type_t;

typedef struct {
    b2_msg_type_t type;
    const char *event;      /* static string */
    const char *note;       /* static string or NULL */
    bool undervoltage;      /* FAULT only */
    uint32_t step;
    uint32_t k;
    float duty;
    float vs;
    float va;
    float value;
    int32_t n;
} b2_msg_t;

void b2_engine_init(void);
void b2_engine_hook(const cycle_in_t *in, cycle_out_t *out);
bool b2_engine_send(const b2_cmd_t *cmd);
bool b2_engine_receive(b2_msg_t *msg);
