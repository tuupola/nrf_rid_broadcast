#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gnss.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <rid/message_pack.h>

#include "bt_le_ext_util.h"
#include "bt_le_util.h"
#include "rid_util.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

#define GNSS_DEV DEVICE_DT_GET(DT_NODELABEL(gnss))

/* The message pack stores the state. */
static rid_message_pack_t message_pack;
static K_MUTEX_DEFINE(message_pack_lock);

static void gnss_data_cb(const struct device *dev, const struct gnss_data *data) {
    int rc;
    static char json[1024];

    ARG_UNUSED(dev);

    /* Update the location message in the message pack. */
    k_mutex_lock(&message_pack_lock, K_FOREVER);
    rc = rid_util_update_location_message(&message_pack, data);
    k_mutex_unlock(&message_pack_lock);
    if (rc < 0) {
        LOG_ERR("Location update failed: %s", rid_error_to_string(rc));
        return;
    }

    LOG_HEXDUMP_DBG(&message_pack, rid_message_pack_size(&message_pack), "message_pack");

    rid_message_pack_to_json(&message_pack, json, sizeof(json), NULL);
    LOG_INF("%s", json);
}

GNSS_DATA_CALLBACK_DEFINE(GNSS_DEV, gnss_data_cb);

int main(void) {
    int rc;

    rid_util_init_message_pack(&message_pack, &message_pack_lock);

    if (!device_is_ready(GNSS_DEV)) {
        LOG_ERR("%s not ready", GNSS_DEV->name);
        return -ENODEV;
    }
    LOG_INF("GNSS ready");

    rc = bt_enable(NULL);
    if (rc < 0) {
        LOG_ERR("bt_enable() failed: %d", rc);
        return rc;
    }
    LOG_INF("Bluetooth initialized.");

    rc = bt_le_ext_util_adv_start(&message_pack, &message_pack_lock);
    if (rc < 0) {
        return rc;
    }
    LOG_INF("Extended advertising started");

    rc = bt_le_util_adv_start(&message_pack, &message_pack_lock);
    if (rc < 0) {
        return rc;
    }
    LOG_INF("Legacy advertising started");

    return 0;
}
