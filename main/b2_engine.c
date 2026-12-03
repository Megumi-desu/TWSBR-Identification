/*
 * b2_engine.c - see b2_engine.h
 */
#include "b2_engine.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "b2_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "twsbr_logger.h"

#define PI_F            (3.14159265f)
#define CMD_QUEUE_LEN   4
#define MSG_QUEUE_LEN   24

typedef enum {
    PH_IDLE = 0,
    PH_LR_HOLD,
    PH_RAMP_UP,         /* NL, REV */
    PH_NL_HOLD,
    PH_REV_A,
    PH_REV_B,
    PH_RAMP_DOWN,       /* NL, REV */
    PH_DZ_UP,
    PH_DZ_DOWN,
    PH_DZ_TAIL,
} phase_t;

typedef struct {
    bool armed;
    bool brake_idle;        /* between steps: brake at duty 0 (true) or coast */
    motor_side_t side;
    float dir;
    b2_test_t test;

    phase_t phase;
    uint32_t phase_n;
    uint32_t step;
    float level;            /* target magnitude */
    float mag;              /* present magnitude */
    float sign;             /* present direction (REV flips it) */
    uint32_t hold;

    int32_t n_start;        /* counts at the start of the step */
    int32_t n_prev;
    int32_t n_meas;         /* counts at the start of the averaging window */
    float sum_vs;
    float sum_va;
    uint32_t sum_n;

    int32_t hist[B2_DZ_WINDOW];
    uint32_t hist_i;
    bool dz_moved;
    bool dz_stopped;

    uint32_t stall_n;
    int32_t progress;       /* net counts against the commanded direction (<= 0) */
    uint32_t blank;

    uint32_t vs_under_n;
    uint32_t vs_over_n;
    uint32_t vs_err_n;
} engine_t;

static engine_t s;

static StaticQueue_t s_cmd_buf;
static uint8_t s_cmd_store[CMD_QUEUE_LEN * sizeof(b2_cmd_t)];
static QueueHandle_t s_cmd_q;
static StaticQueue_t s_msg_buf;
static uint8_t s_msg_store[MSG_QUEUE_LEN * sizeof(b2_msg_t)];
static QueueHandle_t s_msg_q;

void b2_engine_init(void)
{
    memset(&s, 0, sizeof(s));
    s_cmd_q = xQueueCreateStatic(CMD_QUEUE_LEN, sizeof(b2_cmd_t), s_cmd_store, &s_cmd_buf);
    s_msg_q = xQueueCreateStatic(MSG_QUEUE_LEN, sizeof(b2_msg_t), s_msg_store, &s_msg_buf);
}

bool b2_engine_send(const b2_cmd_t *cmd)
{
    return xQueueSend(s_cmd_q, cmd, 0) == pdTRUE;
}

bool b2_engine_receive(b2_msg_t *msg)
{
    return xQueueReceive(s_msg_q, msg, 0) == pdTRUE;
}

static void report(b2_msg_type_t type, const cycle_in_t *in, const char *event, const char *note)
{
    const b2_msg_t m = { .type = type, .event = event, .note = note, .step = s.step, .k = in->k,
                         .duty = 0.0f, .vs = in->vs, .value = NAN };
    (void)xQueueSend(s_msg_q, &m, 0);
}

/* Write an event to the .EVT file, mark the record and tell the command task */
static void event_full(const cycle_in_t *in, cycle_out_t *out, const char *type, const char *note,
                       float duty, float vs, float va, float current, float value, int32_t n)
{
    const logger_event_t ev = { .type = type, .note = note, .step = s.step, .k = in->k,
                                .duty = duty, .vs = vs, .va = va, .current_a = current,
                                .value = value, .n = n };
    (void)logger_push_event(&ev);
    out->status |= REC_ST_EVENT;
    const b2_msg_t m = { .type = B2M_EVENT, .event = type, .note = note, .step = s.step,
                         .k = in->k, .duty = duty, .vs = vs, .va = va,
                         .value = isnan(current) ? value : current, .n = n };
    (void)xQueueSend(s_msg_q, &m, 0);
}

/* Event with the present values of the tested wheel */
static void event_now(const cycle_in_t *in, cycle_out_t *out, const char *type, const char *note)
{
    const motor_cmd_t *a = &in->applied[s.side];
    event_full(in, out, type, note, a->drive ? a->duty : 0.0f, in->vs, in->va[s.side],
               NAN, NAN, in->n[s.side]);
}

static void end_step(const cycle_in_t *in, b2_msg_type_t type, const char *why)
{
    s.phase = PH_IDLE;
    s.mag = 0.0f;
    report(type, in, "step", why);
}

static void abort_step(const cycle_in_t *in, cycle_out_t *out, const char *why)
{
    out->status |= REC_ST_SAFETY;
    out->disable_now = true;
    s.brake_idle = false;
    event_now(in, out, "safety", why);
    end_step(in, B2M_STEP_ABORTED, why);
}

static void session_fault(const cycle_in_t *in, cycle_out_t *out, const char *why, bool under)
{
    out->status |= REC_ST_SAFETY;
    out->disable_now = true;
    event_now(in, out, "safety", why);
    s.phase = PH_IDLE;
    s.armed = false;
    s.brake_idle = false;
    const b2_msg_t m = { .type = B2M_FAULT, .event = "fault", .note = why, .undervoltage = under,
                         .step = s.step, .k = in->k, .vs = in->vs, .value = NAN };
    (void)xQueueSend(s_msg_q, &m, 0);
}

static void meas_reset(void)
{
    s.sum_vs = 0.0f;
    s.sum_va = 0.0f;
    s.sum_n = 0;
}

static void meas_add(const cycle_in_t *in)
{
    s.sum_vs += in->vs;
    s.sum_va += in->va[s.side];
    s.sum_n++;
}

static void start_step(const cycle_in_t *in, cycle_out_t *out, const b2_cmd_t *c)
{
    s.step++;
    s.level = c->duty;
    s.mag = 0.0f;
    s.sign = s.dir;
    s.hold = c->hold_cycles;
    s.phase_n = 0;
    s.n_start = in->n[s.side];
    s.n_prev = in->n[s.side];
    s.stall_n = 0;
    s.progress = 0;
    s.blank = 0;
    s.dz_moved = false;
    s.dz_stopped = false;
    s.hist_i = 0;
    meas_reset();
    s.brake_idle = true;
    switch (s.test) {
    case B2_LR:
        s.phase = PH_LR_HOLD;
        break;
    case B2_DZ:
        s.phase = PH_DZ_UP;
        s.level = B2_DZ_MAX_DUTY;
        break;
    default:
        s.phase = PH_RAMP_UP;
        break;
    }
    event_full(in, out, "step_start", NULL, s.sign * s.level, in->vs, 0.0f, NAN, NAN,
               in->n[s.side]);
}

static void handle_command(const cycle_in_t *in, cycle_out_t *out)
{
    b2_cmd_t c;
    if (xQueueReceive(s_cmd_q, &c, 0) != pdTRUE) {
        return;
    }
    switch (c.type) {
    case B2C_ARM:
        memset(&s, 0, sizeof(s));
        s.armed = true;
        s.brake_idle = true;
        s.side = c.side;
        s.dir = c.dir;
        s.test = c.test;
        break;
    case B2C_DISARM:
        s.armed = false;
        s.phase = PH_IDLE;
        break;
    case B2C_GO:
        if (s.armed && in->recording && s.phase == PH_IDLE && !in->user_stop &&
            c.stop_gen == ctrl_cycle_stop_generation()) {
            start_step(in, out, &c);
        } else {
            report(B2M_REJECTED, in, "go", "not ready or stopped");
        }
        break;
    case B2C_CURRENT:
        if (s.armed && in->recording) {
            /* typed after a step: duty = level of that step (va is the present one) */
            const bool after = s.phase == PH_IDLE && s.step > 0U;
            const motor_cmd_t *a = &in->applied[s.side];
            const float d = after ? s.sign * s.level : (a->drive ? a->duty : 0.0f);
            event_full(in, out, "current",
                       after ? "typed after the step; duty = step level"
                             : (s.phase == PH_IDLE ? "typed before any step" : "typed during the step"),
                       d, in->vs, in->va[s.side], c.value, NAN, in->n[s.side]);
        }
        break;
    case B2C_VREF:
        if (s.armed && in->recording) {
            event_full(in, out, "vref", "external voltage reading", 0.0f, in->vs,
                       in->va[s.side], NAN, c.value, in->n[s.side]);
        }
        break;
    default:
        break;
    }
}

/* Returns false if the session has just failed */
static bool check_session(const cycle_in_t *in, cycle_out_t *out)
{
    if (in->motor_fault) {
        session_fault(in, out, "motor driver error", false);
        return false;
    }
    if (!in->enc_ok) {
        session_fault(in, out, "encoder read error", false);
        return false;
    }
    s.vs_err_n = in->vs_ok ? 0U : s.vs_err_n + 1U;
    s.vs_under_n = (in->vs_ok && in->vs < B2_VS_UNDER_V) ? s.vs_under_n + 1U : 0U;
    s.vs_over_n = (in->vs_ok && in->vs > B2_VS_OVER_V) ? s.vs_over_n + 1U : 0U;
    if (s.vs_err_n >= B2_VS_ERR_CYCLES) {
        session_fault(in, out, "supply ADC error", false);
        return false;
    }
    if (s.vs_under_n >= B2_VS_UNDER_CYCLES) {
        session_fault(in, out, "supply below 10.5 V", true);
        return false;
    }
    if (s.vs_over_n >= B2_VS_OVER_CYCLES) {
        session_fault(in, out, "supply over voltage", false);
        return false;
    }
    return true;
}

/* Returns false if the step has just been aborted */
static bool check_motion(const cycle_in_t *in, cycle_out_t *out)
{
    const int32_t n = in->n[s.side];
    const int32_t dn = n - s.n_prev;
    s.n_prev = n;
    const float d = in->applied[s.side].drive ? in->applied[s.side].duty : 0.0f;

    if (s.test == B2_LR) {
        if (abs((int)(n - s.n_start)) > B2_LR_MOVE_LIMIT) {
            abort_step(in, out, "wheel moved in the locked rotor test");
            return false;
        }
        return true;
    }
    if (s.test == B2_NL || s.test == B2_REV) {
        s.stall_n = (fabsf(d) >= B2_STALL_DUTY && dn == 0) ? s.stall_n + 1U : 0U;
        if (s.stall_n >= B2_STALL_CYCLES) {
            abort_step(in, out, "no encoder counts while driven");
            return false;
        }
    }
    if (s.blank > 0U) {
        s.blank--;
        s.progress = 0;
    } else if (d != 0.0f) {
        s.progress += (d > 0.0f) ? dn : -dn;
        if (s.progress > 0) {
            s.progress = 0;
        }
        if (s.progress < -B2_WRONG_DIR_COUNTS) {
            abort_step(in, out, "counts against the duty direction");
            return false;
        }
    }
    return true;
}

static void run_lr(const cycle_in_t *in, cycle_out_t *out)
{
    const uint32_t win = B2_CYCLES(B2_LR_MEAS_S);
    if (s.phase_n > 0U && s.phase_n + win > s.hold) {
        meas_add(in);
    }
    if (s.phase_n < s.hold) {
        s.mag = s.level;
        s.phase_n++;
        return;
    }
    const float k = (s.sum_n > 0U) ? 1.0f / (float)s.sum_n : 0.0f;
    event_full(in, out, "step_end", "means over the last part; enter i:<A>", s.sign * s.level,
               s.sum_vs * k, s.sum_va * k, NAN, NAN, in->n[s.side] - s.n_start);
    end_step(in, B2M_STEP_DONE, NULL);
}

static void run_ramped(const cycle_in_t *in, cycle_out_t *out)
{
    const float dmag = B2_RAMP_PER_S * CTRL_TS_S;
    const uint32_t win = (B2_CYCLES(B2_NL_MEAS_S) < s.hold) ? B2_CYCLES(B2_NL_MEAS_S) : s.hold;

    switch (s.phase) {
    case PH_RAMP_UP:
        s.mag += dmag;
        if (s.mag >= s.level) {
            s.mag = s.level;
            s.phase = (s.test == B2_NL) ? PH_NL_HOLD : PH_REV_A;
            s.phase_n = 0;
            event_now(in, out, "hold_start", NULL);
        }
        break;
    case PH_NL_HOLD:
        s.mag = s.level;
        if (s.phase_n == s.hold - win) {
            s.n_meas = in->n[s.side];
            meas_reset();
        } else if (s.phase_n > s.hold - win) {
            meas_add(in);
        }
        if (s.phase_n >= s.hold) {
            const float k = (s.sum_n > 0U) ? 1.0f / (float)s.sum_n : 0.0f;
            const int32_t dn = in->n[s.side] - s.n_meas;
            const float omega = (float)dn * 2.0f * PI_F / ENC_COUNTS_PER_REV /
                                ((float)win * CTRL_TS_S);
            event_full(in, out, "hold_end", "value = wheel speed [rad/s]; enter i:<A>",
                       s.sign * s.level, s.sum_vs * k, s.sum_va * k, NAN, omega, dn);
            s.phase = PH_RAMP_DOWN;
        }
        s.phase_n++;
        break;
    case PH_REV_A:
        s.mag = s.level;
        if (++s.phase_n >= B2_CYCLES(B2_REV_HOLD_S)) {
            s.sign = -s.sign;
            s.blank = B2_REV_BLANK_CYCLES;
            s.phase = PH_REV_B;
            s.phase_n = 0;
            event_now(in, out, "rev_flip", "duty reversed from the next cycle");
        }
        break;
    case PH_REV_B:
        s.mag = s.level;
        if (++s.phase_n >= B2_CYCLES(B2_REV_HOLD_S)) {
            s.phase = PH_RAMP_DOWN;
        }
        break;
    case PH_RAMP_DOWN:
        s.mag -= dmag;
        if (s.mag <= 0.0f) {
            s.mag = 0.0f;
            event_full(in, out, "step_end", NULL, 0.0f, in->vs, in->va[s.side], NAN, NAN,
                       in->n[s.side] - s.n_start);
            end_step(in, B2M_STEP_DONE, NULL);
        }
        break;
    default:
        break;
    }
}

static void run_dz(const cycle_in_t *in, cycle_out_t *out)
{
    const float dmag = B2_DZ_RATE_PER_S * CTRL_TS_S;
    const int32_t n = in->n[s.side];
    const int32_t n_old = s.hist[s.hist_i % B2_DZ_WINDOW];     /* one window ago */
    s.hist[s.hist_i % B2_DZ_WINDOW] = n;
    const bool full = s.hist_i >= B2_DZ_WINDOW;
    s.hist_i++;
    const int32_t delta = n - n_old;

    if (s.phase == PH_DZ_UP) {
        if (!s.dz_moved && full && (int32_t)s.dir * delta >= B2_DZ_MOVE_COUNTS) {
            s.dz_moved = true;
            event_now(in, out, "dz_move", "motion detected");
        }
        s.mag += dmag;
        s.phase_n++;
        if (s.mag >= s.level) {
            s.mag = s.level;
            if (!s.dz_moved) {
                event_now(in, out, "dz_no_motion", "maximum duty reached without motion");
            }
            s.phase = PH_DZ_DOWN;
            s.phase_n = 0;
        }
        return;
    }

    if (s.dz_moved && !s.dz_stopped && s.phase_n >= B2_DZ_WINDOW &&
        abs((int)delta) < B2_DZ_STOP_COUNTS) {
        s.dz_stopped = true;
        event_now(in, out, "dz_stop", "wheel stopped");
    }
    s.phase_n++;
    if (s.phase == PH_DZ_DOWN) {
        s.mag -= dmag;
        if (s.mag <= 0.0f) {
            s.mag = 0.0f;
            s.phase = PH_DZ_TAIL;
            s.phase_n = (s.phase_n > B2_DZ_WINDOW) ? B2_DZ_WINDOW : s.phase_n;
        }
    } else if (s.phase_n >= B2_DZ_WINDOW + B2_CYCLES(B2_DZ_TAIL_S)) {
        event_full(in, out, "step_end", s.dz_stopped ? NULL : "stop not detected", 0.0f, in->vs,
                   0.0f, NAN, NAN, n - s.n_start);
        end_step(in, B2M_STEP_DONE, NULL);
    }
}

void b2_engine_hook(const cycle_in_t *in, cycle_out_t *out)
{
    if (in->user_stop) {
        s.brake_idle = false;
        if (s.armed && s.phase != PH_IDLE) {
            event_now(in, out, "stop", "stop key");
            end_step(in, B2M_STEP_ABORTED, "stop key");
        }
    }
    handle_command(in, out);

    if (!s.armed || !in->recording) {
        return;                         /* both motors coast */
    }
    if (!check_session(in, out)) {
        return;
    }

    if (s.phase != PH_IDLE && check_motion(in, out)) {
        switch (s.phase) {
        case PH_LR_HOLD:
            run_lr(in, out);
            break;
        case PH_DZ_UP:
        case PH_DZ_DOWN:
        case PH_DZ_TAIL:
            run_dz(in, out);
            break;
        default:
            run_ramped(in, out);
            break;
        }
    }

    /* D_k of the tested wheel; the other wheel always coasts */
    if (s.phase != PH_IDLE) {
        out->next[s.side] = (motor_cmd_t){ true, s.sign * s.mag };
    } else if (s.brake_idle) {
        out->next[s.side] = (motor_cmd_t){ true, 0.0f };
    }
}
