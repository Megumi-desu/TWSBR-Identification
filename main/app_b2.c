/*
 * app_b2.c - actuator characterization (B2, proposal 3.4.4): serial commands and files
 *
 * The motors are driven only by b2_engine.c inside the control cycle, and only
 * while a file is open and a "go" command is accepted.
 */
#include "app_common.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "b2_config.h"
#include "b2_engine.h"
#include "console.h"
#include "ctrl_cycle.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "twsbr_led.h"
#include "twsbr_logger.h"

typedef enum {
    SUP_UNSET = 0,
    SUP_LAB,
    SUP_BB,         /* battery + buck-boost, the data-collection configuration */
} supply_t;

static const char *const TEST_NAME[B2_TEST_COUNT] = { "LR", "NL", "DZ", "REV" };

static const float LR_LEVELS[] = B2_LR_LEVELS;
static const float NL_LEVELS[] = B2_NL_LEVELS;
#define N_ELEM(a)   (sizeof(a) / sizeof((a)[0]))

static struct {
    bool selected;
    motor_side_t side;
    float dir;
    b2_test_t test;
    supply_t supply;
    float ilim;
    float hold_lr_s;
    float hold_nl_s;

    bool file_open;
    bool running;
    bool close_request;
    bool session_dead;          /* undervoltage: no new file until reset */
    logger_file_t file;
    size_t level_i;             /* next entry of the level list */
    bool from_list;
    float last_level;           /* magnitude of the last accepted step */
    float blocked_level;        /* duty at which a typed current reached ilim, 0 = none */
    int64_t lr_end_us;          /* end of the last LR step, kept across files */
} app;

static platform_info_t s_info;
static char s_body[TWSBR_HEADER_BYTES - 256U];

static void print_help(void)
{
    printf("#\n# B2 actuator characterization. Wheels OFF the ground.\n"
           "#   SPACE or x           STOP (no Enter, always active)\n"
           "#   sel:L,FWD,DZ         wheel L|R, direction FWD|BWD, test LR|NL|DZ|REV\n"
           "#   supply:lab | supply:bb   lab supply, or battery + buck-boost (REV needs bb)\n"
           "#   open                 check the supply, create a file, start recording\n"
           "#   go | go:0.12         next step of the list, or this duty (DZ: go only)\n"
           "#   hold:3               hold time in s (LR 1..3, NL 1..30)\n"
           "#   i:0.152              multimeter current [A] for the present/last step\n"
           "#   v:12.01              external supply voltage reading [V] (ADC scale check)\n"
           "#   ilim:1.0             stop and block if a typed current reaches this [A]\n"
           "#   close   st   h\n#\n");
}

static void print_status(void)
{
    cycle_snapshot_t snap;
    logger_status_t st;
    ctrl_cycle_snapshot(&snap);
    logger_get_status(&st);
    printf("# sel=%s %s %s supply=%s ilim=%.2f A hold LR=%.1f NL=%.1f s\n",
           app.selected ? (app.side == MOTOR_L ? "L" : "R") : "-",
           app.selected ? (app.dir > 0.0f ? "FWD" : "BWD") : "-",
           app.selected ? TEST_NAME[app.test] : "-",
           (app.supply == SUP_LAB) ? "lab" : (app.supply == SUP_BB) ? "bb" : "-",
           (double)app.ilim, (double)app.hold_lr_s, (double)app.hold_nl_s);
    printf("# file=%s %s k=%" PRIu32 " vs=%.3f V nL=%" PRId32 " nR=%" PRId32
           " written=%" PRIu32 " dropped=%" PRIu32 " imu_err=%" PRIu32 " overruns=%" PRIu32 "\n",
           app.file_open ? app.file.stem : "(none)", app.running ? "RUNNING" : "idle",
           snap.k, (double)snap.vs, snap.n[MOTOR_L], snap.n[MOTOR_R], st.written, st.dropped,
           snap.imu_errors, snap.overruns);
}

static void build_header(text_t *t, float vs)
{
    app_header_common(t, &s_info, "B2", "b2", vs);
    text_add(t, "controller: none\nexcitation: none\n");
    text_add(t, "wheel: %s\ndirection: %s\ntest: %s\nsupply: %s\n",
             (app.side == MOTOR_L) ? "L" : "R", (app.dir > 0.0f) ? "FWD" : "BWD",
             TEST_NAME[app.test], (app.supply == SUP_LAB) ? "lab" : "bb");
    text_add(t, "ilim_a: %.3f\n", (double)app.ilim);
    text_add(t, "vs_open_min_v: %.2f\nvs_open_max_v: %.2f\nvs_under_v: %.2f\nvs_over_v: %.2f\n",
             (double)B2_VS_OPEN_MIN_V, (double)B2_VS_OPEN_MAX_V, (double)B2_VS_UNDER_V,
             (double)B2_VS_OVER_V);
    switch (app.test) {
    case B2_LR:
        text_add(t, "lr_levels: 0.05,0.10,0.15,0.20\nlr_max_duty: %.3f\nlr_hold_default_s: %.2f\n"
                    "lr_rest_s: %.1f\nlr_move_limit_counts: %d\nlr_meas_s: %.2f\n",
                 (double)B2_LR_MAX_DUTY, (double)B2_LR_HOLD_S, (double)B2_LR_REST_S,
                 B2_LR_MOVE_LIMIT, (double)B2_LR_MEAS_S);
        break;
    case B2_NL:
        text_add(t, "nl_levels: 0.15,0.20,0.25,0.30,0.35,0.40,0.45,0.50\nnl_max_duty: %.3f\n"
                    "nl_hold_default_s: %.2f\nnl_meas_s: %.2f\nramp_per_s: %.3f\n",
                 (double)B2_NL_MAX_DUTY, (double)B2_NL_HOLD_S, (double)B2_NL_MEAS_S,
                 (double)B2_RAMP_PER_S);
        break;
    case B2_DZ:
        text_add(t, "dz_rate_per_s: %.4f\ndz_max_duty: %.3f\ndz_window_cycles: %u\n"
                    "dz_move_counts: %d\ndz_stop_counts_below: %d\ndz_tail_s: %.2f\n",
                 (double)B2_DZ_RATE_PER_S, (double)B2_DZ_MAX_DUTY, (unsigned)B2_DZ_WINDOW,
                 B2_DZ_MOVE_COUNTS, B2_DZ_STOP_COUNTS, (double)B2_DZ_TAIL_S);
        break;
    default:
        text_add(t, "rev_default_duty: %.3f\nrev_max_duty: %.3f\nrev_hold_s: %.2f\nramp_per_s: %.3f\n",
                 (double)B2_REV_DEFAULT_DUTY, (double)B2_REV_MAX_DUTY, (double)B2_REV_HOLD_S,
                 (double)B2_RAMP_PER_S);
        break;
    }
}

static void do_open(void)
{
    cycle_snapshot_t snap;
    ctrl_cycle_snapshot(&snap);
    if (app.file_open) {
        printf("# a file is already open, close it first\n");
    } else if (app.session_dead) {
        printf("# session ended by undervoltage: fix the supply and press EN\n");
    } else if (!app.selected || app.supply == SUP_UNSET) {
        printf("# set sel:... and supply:... first\n");
    } else if (app.test == B2_REV && app.supply != SUP_BB) {
        printf("# REV needs supply:bb (a lab supply cannot absorb regenerated current)\n");
    } else if (!(snap.vs >= B2_VS_OPEN_MIN_V && snap.vs <= B2_VS_OPEN_MAX_V)) {
        printf("# refused: supply %.3f V is outside %.1f..%.1f V\n", (double)snap.vs,
               (double)B2_VS_OPEN_MIN_V, (double)B2_VS_OPEN_MAX_V);
    } else {
        char stem[24];
        (void)snprintf(stem, sizeof(stem), "B2_%s_%s_%s", (app.side == MOTOR_L) ? "L" : "R",
                       (app.dir > 0.0f) ? "FWD" : "BWD", TEST_NAME[app.test]);
        text_t t;
        text_init(&t, s_body, sizeof(s_body));
        build_header(&t, snap.vs);
        const esp_err_t err = t.overflow ? ESP_ERR_INVALID_SIZE
                                         : logger_open(stem, s_body, &app.file);
        if (err != ESP_OK) {
            led_set(LED_BLINK_FAST);
            printf("# cannot create the file (%s). Motors stay off.\n", esp_err_to_name(err));
            return;
        }
        app.file_open = true;
        app.running = false;
        app.close_request = false;
        app.level_i = 0;
        app.blocked_level = 0.0f;
        app.last_level = 0.0f;
        ctrl_cycle_record(true);
        const b2_cmd_t c = { .type = B2C_ARM, .side = app.side, .dir = app.dir, .test = app.test };
        (void)b2_engine_send(&c);
        led_set(LED_ON);
        printf("# recording %s, supply %.3f V\n", app.file.stem, (double)snap.vs);
    }
}

static void handle_messages(void);

static void do_close(void)
{
    if (!app.file_open) {
        printf("# no file open\n");
        return;
    }
    if (app.running) {
        ctrl_cycle_request_stop();
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    const b2_cmd_t c = { .type = B2C_DISARM };
    (void)b2_engine_send(&c);
    vTaskDelay(pdMS_TO_TICKS(30));
    ctrl_cycle_record(false);
    vTaskDelay(pdMS_TO_TICKS(30));
    app.file_open = false;
    handle_messages();
    app.running = false;
    app.close_request = false;

    const esp_err_t err = logger_close();
    logger_status_t st;
    logger_get_status(&st);
    led_set((err == ESP_OK) ? LED_BLINK_SLOW : LED_BLINK_FAST);
    printf("# %s %s: written=%" PRIu32 " dropped=%" PRIu32 " max_write=%" PRIu32 " us%s\n",
           app.file.stem, (err == ESP_OK) ? "closed" : "CLOSED WITH ERROR", st.written,
           st.dropped, st.max_write_us,
           (st.dropped != 0U) ? "  -> GAPS IN k, do not use for estimation" : "");
}

static void do_go(const char *arg, uint32_t stop_gen)
{
    if (!app.file_open) {
        printf("# open a file first\n");
        return;
    }
    if (app.running) {
        printf("# a step is already running\n");
        return;
    }
    const float *list = NULL;
    size_t list_n = 0;
    float max = 0.0f;
    float hold_s = 0.0f;
    float duty = 0.0f;
    switch (app.test) {
    case B2_LR:
        list = LR_LEVELS;
        list_n = N_ELEM(LR_LEVELS);
        max = B2_LR_MAX_DUTY;
        hold_s = app.hold_lr_s;
        break;
    case B2_NL:
        list = NL_LEVELS;
        list_n = N_ELEM(NL_LEVELS);
        max = B2_NL_MAX_DUTY;
        hold_s = app.hold_nl_s;
        break;
    case B2_DZ:
        max = B2_DZ_MAX_DUTY;
        duty = B2_DZ_MAX_DUTY;
        break;
    default:
        max = B2_REV_MAX_DUTY;
        duty = B2_REV_DEFAULT_DUTY;
        break;
    }
    app.from_list = false;
    if (arg != NULL) {
        char *end = NULL;
        duty = strtof(arg, &end);
        if (app.test == B2_DZ || end == arg || *end != '\0' || !(duty > 0.0f && duty <= max)) {
            printf("# bad duty: DZ takes no value, otherwise 0 < duty <= %.2f\n", (double)max);
            return;
        }
    } else if (list != NULL) {
        if (app.level_i >= list_n) {
            printf("# end of the list; close, or use go:<duty>\n");
            return;
        }
        duty = list[app.level_i];
        app.from_list = true;
    }
    if (app.blocked_level > 0.0f && duty >= app.blocked_level) {
        printf("# blocked: the current reached ilim %.2f A at duty %.3f. Use a lower duty.\n",
               (double)app.ilim, (double)app.blocked_level);
        return;
    }
    if (app.test == B2_LR && app.lr_end_us != 0) {
        const float rest = (float)(esp_timer_get_time() - app.lr_end_us) * 1e-6f;
        if (rest < B2_LR_REST_S) {
            printf("# cooling: wait %.0f s more\n", (double)(B2_LR_REST_S - rest));
            return;
        }
    }
    const b2_cmd_t c = { .type = B2C_GO, .duty = duty, .hold_cycles = B2_CYCLES(hold_s),
                         .stop_gen = stop_gen };
    if (b2_engine_send(&c)) {
        app.running = true;
        app.last_level = duty;
        if (app.test == B2_DZ) {
            printf("# DZ ramp to %.2f and back, about %.0f s\n", (double)duty,
                   (double)(2.0f * B2_DZ_MAX_DUTY / B2_DZ_RATE_PER_S + B2_DZ_TAIL_S));
        } else {
            printf("# go: duty %.3f %s\n", (double)duty, (app.dir > 0.0f) ? "FWD" : "BWD");
        }
    }
}

static void do_value(const char *cmd, const char *arg)
{
    char *end = NULL;
    const float v = (arg != NULL) ? strtof(arg, &end) : 0.0f;
    if (arg == NULL || end == arg || *end != '\0' || !isfinite(v)) {
        printf("# %s needs a number, e.g. %s:0.15\n", cmd, cmd);
        return;
    }
    if (strcasecmp(cmd, "ilim") == 0) {
        if (app.file_open || !(v > 0.0f && v <= B2_ILIM_MAX_A)) {
            printf("# ilim: 0 < A <= %.1f, set before open\n", (double)B2_ILIM_MAX_A);
        } else {
            app.ilim = v;
            printf("# ilim %.2f A\n", (double)v);
        }
        return;
    }
    if (strcasecmp(cmd, "hold") == 0) {
        if (app.selected && app.test == B2_LR && v >= B2_LR_HOLD_MIN_S && v <= B2_LR_HOLD_MAX_S) {
            app.hold_lr_s = v;
        } else if (app.selected && app.test == B2_NL && v >= B2_NL_HOLD_MIN_S &&
                   v <= B2_NL_HOLD_MAX_S) {
            app.hold_nl_s = v;
        } else {
            printf("# hold: select LR (1..3 s) or NL (1..30 s) first\n");
            return;
        }
        printf("# hold %.1f s\n", (double)v);
        return;
    }
    if (!app.file_open) {
        printf("# open a file first, the value must be stored with the recording\n");
        return;
    }
    const bool is_current = strcasecmp(cmd, "i") == 0;
    if (is_current) {
        if (fabsf(v) >= app.ilim) {
            app.blocked_level = app.last_level;
            ctrl_cycle_request_stop();
            printf("# CURRENT %.3f A >= ilim %.2f A: STOP\n", (double)v, (double)app.ilim);
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }
    const b2_cmd_t c = { .type = is_current ? B2C_CURRENT : B2C_VREF, .value = v };
    if (!b2_engine_send(&c)) {
        printf("# not stored, type it again\n");
    }
}

static void do_select(char *arg)
{
    if (app.file_open) {
        printf("# close the file before changing the selection\n");
        return;
    }
    char *save = NULL;
    const char *w = (arg != NULL) ? strtok_r(arg, ",", &save) : NULL;
    const char *d = (w != NULL) ? strtok_r(NULL, ",", &save) : NULL;
    const char *t = (d != NULL) ? strtok_r(NULL, ",", &save) : NULL;
    int test = -1;
    for (int i = 0; t != NULL && i < B2_TEST_COUNT; i++) {
        if (strcasecmp(t, TEST_NAME[i]) == 0) {
            test = i;
        }
    }
    if (test < 0 || (strcasecmp(w, "L") != 0 && strcasecmp(w, "R") != 0) ||
        (strcasecmp(d, "FWD") != 0 && strcasecmp(d, "BWD") != 0)) {
        printf("# use sel:L|R,FWD|BWD,LR|NL|DZ|REV\n");
        return;
    }
    app.selected = true;
    app.side = (strcasecmp(w, "L") == 0) ? MOTOR_L : MOTOR_R;
    app.dir = (strcasecmp(d, "FWD") == 0) ? 1.0f : -1.0f;
    app.test = (b2_test_t)test;
    print_status();
}

static void handle_line(console_line_t *line)
{
    char *arg = strchr(line->text, ':');
    if (arg != NULL) {
        *arg++ = '\0';
    }
    const char *cmd = line->text;
    if (strcasecmp(cmd, "sel") == 0) {
        do_select(arg);
    } else if (strcasecmp(cmd, "supply") == 0) {
        if (!app.file_open && arg != NULL && strcasecmp(arg, "lab") == 0) {
            app.supply = SUP_LAB;
        } else if (!app.file_open && arg != NULL && strcasecmp(arg, "bb") == 0) {
            app.supply = SUP_BB;
        } else {
            printf("# supply:lab or supply:bb, with no file open\n");
            return;
        }
        print_status();
    } else if (strcasecmp(cmd, "open") == 0) {
        do_open();
    } else if (strcasecmp(cmd, "go") == 0) {
        do_go(arg, line->stop_gen);
    } else if (strcasecmp(cmd, "i") == 0 || strcasecmp(cmd, "v") == 0 ||
               strcasecmp(cmd, "ilim") == 0 || strcasecmp(cmd, "hold") == 0) {
        do_value(cmd, arg);
    } else if (strcasecmp(cmd, "close") == 0) {
        do_close();
    } else if (strcasecmp(cmd, "st") == 0) {
        print_status();
    } else if (strcasecmp(cmd, "h") == 0) {
        print_help();
    } else {
        printf("# unknown command, h = help\n");
    }
}

static void handle_messages(void)
{
    b2_msg_t m;
    while (b2_engine_receive(&m)) {
        switch (m.type) {
        case B2M_EVENT:
            printf("# k=%" PRIu32 " step %" PRIu32 " %s: duty=%.4f vs=%.3f va=%.3f",
                   m.k, m.step, m.event, (double)m.duty, (double)m.vs, (double)m.va);
            if (!isnan(m.value)) {
                printf(" value=%.4f", (double)m.value);
            }
            printf(" n=%" PRId32 "%s%s\n", m.n, (m.note != NULL) ? "  " : "",
                   (m.note != NULL) ? m.note : "");
            if (strcmp(m.event, "vref") == 0) {
                printf("#   ADC - reference = %+.3f V\n", (double)(m.vs - m.value));
            }
            break;
        case B2M_REJECTED:
            app.running = false;
            printf("# go rejected (%s)\n", m.note);
            break;
        case B2M_STEP_DONE:
        case B2M_STEP_ABORTED:
            app.running = false;
            if (app.test == B2_LR) {
                app.lr_end_us = esp_timer_get_time();
            }
            if (m.type == B2M_STEP_ABORTED) {
                printf("# step %" PRIu32 " ABORTED: %s. Motor off.\n", m.step, m.note);
            } else {
                if (app.from_list) {
                    app.level_i++;
                }
                printf("# step %" PRIu32 " done\n", m.step);
            }
            if (app.test == B2_DZ) {
                app.close_request = true;       /* one trial per file */
            }
            break;
        case B2M_FAULT:
            app.running = false;
            app.close_request = true;
            if (m.undervoltage) {
                app.session_dead = true;
            }
            printf("# FAULT: %s (vs=%.3f V). Motors off.\n", m.note, (double)m.vs);
            break;
        default:
            break;
        }
    }
}

static void cmd_task(void *arg)
{
    (void)arg;
    print_help();
    for (;;) {
        console_line_t line;
        if (console_get_line(&line, pdMS_TO_TICKS(50))) {
            handle_line(&line);
        }
        handle_messages();
        if (app.file_open) {
            logger_status_t st;
            logger_get_status(&st);
            if (st.error) {
                ctrl_cycle_request_stop();
                printf("# SD WRITE ERROR: motors off, closing\n");
                do_close();
            } else if (app.close_request) {
                do_close();
            }
        }
    }
}

static StaticTask_t s_cmd_tcb;
static StackType_t s_cmd_stack[CMD_TASK_STACK];

void app_b2_run(void)
{
    app.ilim = B2_ILIM_DEFAULT_A;
    app.hold_lr_s = B2_LR_HOLD_S;
    app.hold_nl_s = B2_NL_HOLD_S;

    esp_err_t err = logger_mount();
    if (err != ESP_OK) {
        app_halt("microSD mount failed", err);
    }
    b2_engine_init();
    err = ctrl_cycle_start(b2_engine_hook, &s_info);
    if (err != ESP_OK) {
        app_halt("hardware init failed", err);
    }
    err = console_start();
    if (err != ESP_OK) {
        app_halt("console init failed", err);
    }
    (void)xTaskCreateStaticPinnedToCore(cmd_task, "cmd", CMD_TASK_STACK, NULL, CMD_TASK_PRIO,
                                        s_cmd_stack, &s_cmd_tcb, CMD_TASK_CORE);
}
