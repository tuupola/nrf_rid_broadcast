#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gnss.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <rid/message_pack.h>

#include "bt_le_ext_util.h"
#include "bt_le_util.h"
#include "rid_util.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define GNSS_DEV DEVICE_DT_GET(DT_NODELABEL(gnss))

static const struct gpio_dt_spec power_led = GPIO_DT_SPEC_GET(DT_NODELABEL(blue_led), gpios);
static const struct gpio_dt_spec fix_led = GPIO_DT_SPEC_GET(DT_NODELABEL(green_led), gpios);

/* The message pack also stores the state. */
static rid_message_pack_t pack;
static K_MUTEX_DEFINE(pack_lock);

static void status_led_set(bool fix) {
    gpio_pin_set_dt(&power_led, !fix);
    gpio_pin_set_dt(&fix_led, fix);
}

static void gnss_data_cb(const struct device *dev, const struct gnss_data *data) {
    int rc;
    ARG_UNUSED(dev);

    status_led_set(data->info.fix_status != GNSS_FIX_STATUS_NO_FIX);

    /* Update the location message in the message pack. */
    k_mutex_lock(&pack_lock, K_FOREVER);
    rc = rid_util_update_location(&pack, data);
    k_mutex_unlock(&pack_lock);
    if (rc < 0) {
        LOG_ERR("Location update failed: %s", rid_error_to_string(rc));
        return;
    }
}

GNSS_DATA_CALLBACK_DEFINE(GNSS_DEV, gnss_data_cb);

static void leds_init(void) {
    int rc;

    if (!gpio_is_ready_dt(&power_led) || !gpio_is_ready_dt(&fix_led)) {
        LOG_ERR("Status LED not ready");
        return;
    }

    rc = gpio_pin_configure_dt(&power_led, GPIO_OUTPUT_ACTIVE);
    if (rc < 0) {
        LOG_ERR("Status LED config failed: %d", rc);
        return;
    }

    rc = gpio_pin_configure_dt(&fix_led, GPIO_OUTPUT_INACTIVE);
    if (rc < 0) {
        LOG_ERR("Status LED config failed: %d", rc);
    }
}

int main(void) {
    int rc;

    leds_init();

    rid_util_init_message_pack(&pack, &pack_lock);

    if (!device_is_ready(GNSS_DEV)) {
        LOG_ERR("%s not ready", GNSS_DEV->name);
        return -ENODEV;
    }
    LOG_INF("GNSS UART ready");

    rc = bt_enable(NULL);
    if (rc < 0) {
        LOG_ERR("bt_enable() failed: %d", rc);
        return rc;
    }
    LOG_INF("Bluetooth initialized.");

    rc = bt_le_ext_util_adv_start(&pack, &pack_lock);
    if (rc < 0) {
        return rc;
    }
    LOG_INF("Extended advertising started");

    rc = bt_le_util_adv_start(&pack, &pack_lock);
    if (rc < 0) {
        return rc;
    }
    LOG_INF("Legacy advertising started");

    return 0;
}
