/*

MIT No Attribution

Copyright 2026 Mika Tuupola

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

-cut-

SPDX-License-Identifier: MIT-0

*/

#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "led.h"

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
