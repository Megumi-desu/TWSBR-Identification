/*
 * app_rectest.c - foundation test: record the IMU and encoders, motors never driven
 *
 * Start: calibrate -> TEST_OFF_T05_rNN -> record RECTEST_S seconds (or stop key)
 * -> close -> idle. Turning the wheels by hand shows up in n_l / n_r.
 */
#include "app_common.h"

#include <inttypes.h>
#include <stdio.h>

#include "console.h"
#include "ctrl_cycle.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "twsbr_led.h"
#include "twsbr_logger.h"

#define RECTEST_S       60U

static char s_body[TWSBR_HEADER_BYTES - 256U];

static void rectest_hook(const cycle_in_t *in, cycle_out_t *out)
{
    (void)in;
    (void)out;      /* all outputs zero: both motors coast */
}

void app_rectest_run(void)
{
    platform_info_t info;
    esp_err_t err = logger_mount();
    if (err != ESP_OK) {
        app_halt("microSD mount failed", err);
    }
    err = ctrl_cycle_start(rectest_hook, &info);
    if (err != ESP_OK) {
        app_halt("hardware init failed", err);
    }
    err = console_start();
    if (err != ESP_OK) {
        app_halt("console init failed", err);
    }

    vTaskDelay(pdMS_TO_TICKS(100));
    cycle_snapshot_t snap;
    ctrl_cycle_snapshot(&snap);

    text_t t;
    text_init(&t, s_body, sizeof(s_body));
    app_header_common(&t, &info, "TEST", "rectest", snap.vs);
    text_add(&t, "controller: none\nexcitation: none\n");
    logger_file_t file;
    err = t.overflow ? ESP_ERR_INVALID_SIZE : logger_open("TEST_OFF_T05", s_body, &file);
    if (err != ESP_OK) {
        app_halt("cannot create the log file", err);
    }

    const uint32_t gen = ctrl_cycle_stop_generation();
    led_set(LED_ON);
    ctrl_cycle_record(true);
    printf("# recording %s for %u s (SPACE stops)\n", file.stem, (unsigned)RECTEST_S);

    logger_status_t st;
    for (uint32_t s = 0; s < RECTEST_S; s++) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        logger_get_status(&st);
        ctrl_cycle_snapshot(&snap);
        printf("# %2" PRIu32 " s  k=%" PRIu32 "  vs=%.3f V  nL=%" PRId32 " nR=%" PRId32
               "  phi=%.2f deg  drop=%" PRIu32 "\n", s + 1U, snap.k, (double)snap.vs,
               snap.n[MOTOR_L], snap.n[MOTOR_R], (double)(snap.phi_hat * 57.29578f), st.dropped);
        if (st.error || ctrl_cycle_stop_generation() != gen) {
            break;
        }
    }

    ctrl_cycle_record(false);
    vTaskDelay(pdMS_TO_TICKS(30));
    err = logger_close();
    logger_get_status(&st);
    ctrl_cycle_snapshot(&snap);
    led_set((err == ESP_OK) ? LED_BLINK_SLOW : LED_BLINK_FAST);
    printf("# %s %s: written=%" PRIu32 " dropped=%" PRIu32 " max_write=%" PRIu32
           " us imu_err=%" PRIu32 " overruns=%" PRIu32 "\n", file.stem,
           (err == ESP_OK) ? "closed" : "CLOSED WITH ERROR", st.written, st.dropped,
           st.max_write_us, snap.imu_errors, snap.overruns);
}
