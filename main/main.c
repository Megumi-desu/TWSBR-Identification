/*
 * main.c - TWSBR identification firmware
 *
 * The application is selected with TWSBR_APP in twsbr_config.h.
 * First action in every application: motor pins LOW (coast).
 */
#include "app_common.h"
#include "twsbr_config.h"
#include "twsbr_led.h"
#include "twsbr_safe_io.h"

void app_main(void)
{
    safe_outputs_init();
    const esp_err_t err = led_init();
    if (err != ESP_OK) {
        app_halt("LED init failed", err);
    }
#if TWSBR_APP == TWSBR_APP_RECTEST
    app_rectest_run();
#elif TWSBR_APP == TWSBR_APP_B2
    app_b2_run();
#else
#error "Unknown TWSBR_APP, select one in twsbr_config.h"
#endif
}
