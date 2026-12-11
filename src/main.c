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

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gnss.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <rid/message_pack.h>

#include "bt_le_ext_util.h"
#include "bt_le_util.h"
#include "led.h"
#include "rid_util.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define GNSS_DEV DEVICE_DT_GET(DT_NODELABEL(gnss))

/* The message pack also stores the state. */
static rid_message_pack_t pack;
static K_MUTEX_DEFINE(pack_lock);

static void gnss_data_cb(const struct device *dev, const struct gnss_data *data) {
    int rc;
    ARG_UNUSED(dev);

    /* If data is flowing change led to blue. If also has fix turn led green. */
    if (data->info.fix_status == GNSS_FIX_STATUS_NO_FIX) {
        led_blue_on();
    } else {
        led_green_on();
    }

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

int main(void) {
    int rc;

    led_init();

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
