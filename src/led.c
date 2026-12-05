#include "led.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(led, LOG_LEVEL_INF);

static const struct gpio_dt_spec red_led = GPIO_DT_SPEC_GET(DT_NODELABEL(red_led), gpios);
static const struct gpio_dt_spec green_led =
    GPIO_DT_SPEC_GET(DT_NODELABEL(green_led), gpios);
static const struct gpio_dt_spec blue_led =
    GPIO_DT_SPEC_GET(DT_NODELABEL(blue_led), gpios);

static int led_configure(const struct gpio_dt_spec *led, gpio_flags_t flags) {
    int rc;

    if (!gpio_is_ready_dt(led)) {
        LOG_ERR("LED GPIO not ready");
        return -ENODEV;
    }

    rc = gpio_pin_configure_dt(led, flags);
    if (rc < 0) {
        LOG_ERR("LED config failed: %d", rc);
    }

    return rc;
}

void led_init(void) {
    led_configure(&red_led, GPIO_OUTPUT_ACTIVE);
    led_configure(&green_led, GPIO_OUTPUT_INACTIVE);
    led_configure(&blue_led, GPIO_OUTPUT_INACTIVE);
}

static void led_set_rgb(bool red, bool green, bool blue) {
    gpio_pin_set_dt(&red_led, red);
    gpio_pin_set_dt(&green_led, green);
    gpio_pin_set_dt(&blue_led, blue);
}

void led_red_on(void) {
    led_set_rgb(true, false, false);
}

void led_green_on(void) {
    led_set_rgb(false, true, false);
}

void led_blue_on(void) {
    led_set_rgb(false, false, true);
}
