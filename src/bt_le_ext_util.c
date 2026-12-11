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

#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <rid/message_pack.h>
#include <rid/transport.h>

#include "bt_le_ext_util.h"

LOG_MODULE_REGISTER(bt_le_ext_util, LOG_LEVEL_DBG);

static rid_message_pack_t *pack;
static struct k_mutex *message_pack_lock;

/* Everything before message is the header. */
#define SVC_DATA_HEADER_SIZE RID_TRANSPORT_BT_MESSAGE_OFFSET

/* Reserve space for the header and max size message pack. */
static uint8_t ext_svc_data[SVC_DATA_HEADER_SIZE + RID_MESSAGE_PACK_MAX_SIZE] = {
    RID_TRANSPORT_BT_SERVICE_UUID_LO,
    RID_TRANSPORT_BT_SERVICE_UUID_HI,
    RID_TRANSPORT_BT_APP_CODE,
    0x00,
};

/* Initial extended advertising data. */
static struct bt_data ext_ad[] = {
    BT_DATA(BT_DATA_SVC_DATA16, ext_svc_data, SVC_DATA_HEADER_SIZE),
};

/* Extended advertising handle. */
static struct bt_le_ext_adv *ext_adv;

static int update_ext_advertising(void) {
    int rc;
    size_t pack_size;
    static char json[1024];

    if (ext_adv == NULL) {
        return 0;
    }

    /* Copy message pack data into service data. */
    k_mutex_lock(message_pack_lock, K_FOREVER);
    pack_size = rid_message_pack_size(pack);
    memcpy(&ext_svc_data[RID_TRANSPORT_BT_MESSAGE_OFFSET], pack, pack_size);
    rid_message_pack_to_json(pack, json, sizeof(json), NULL);
    k_mutex_unlock(message_pack_lock);
    ext_ad[0].data_len = SVC_DATA_HEADER_SIZE + pack_size;

    /* Tell bluetooth to start using the new data. */
    rc = bt_le_ext_adv_set_data(ext_adv, ext_ad, ARRAY_SIZE(ext_ad), NULL, 0);
    if (rc < 0) {
        LOG_ERR("bt_le_ext_adv_set_data() failed: %d", rc);
        return rc;
    }

    /* Increase counter if updating succeeded. */
    ext_svc_data[RID_TRANSPORT_BT_COUNTER_OFFSET]++;

    LOG_DBG("%s", json);

    return 0;
}

/* The work item callback. */
static void ext_adv_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    update_ext_advertising();
}

/* Create a work item. */
static K_WORK_DEFINE(ext_adv_work, ext_adv_work_handler);

/* When timer triggers put a work item in to the system work queue. */
static void ext_adv_timer_handler(struct k_timer *timer) {
    ARG_UNUSED(timer);
    k_work_submit(&ext_adv_work);
}

/* Create a timer. */
static K_TIMER_DEFINE(ext_adv_timer, ext_adv_timer_handler, NULL);

int bt_le_ext_util_adv_start(rid_message_pack_t *src, struct k_mutex *lock) {
    int rc;
    struct bt_le_ext_adv_info info;

    /* Exteded advertising is updated once per second. Make sure each */
    /* payload is advertised more than once. */
    const struct bt_le_adv_param *ext = BT_LE_ADV_PARAM(
        BT_LE_ADV_OPT_EXT_ADV | BT_LE_ADV_OPT_CODED | BT_LE_ADV_OPT_USE_IDENTITY,
        BT_GAP_MS_TO_ADV_INTERVAL(250),
        BT_GAP_MS_TO_ADV_INTERVAL(350),
        NULL
    );

    pack = src;
    message_pack_lock = lock;

    rc = bt_le_ext_adv_create(ext, NULL, &ext_adv);
    if (rc < 0) {
        LOG_ERR("bt_le_ext_adv_create() failed: %d", rc);
        return rc;
    }

    rc = bt_le_ext_adv_get_info(ext_adv, &info);
    if (rc < 0) {
        LOG_ERR("bt_le_ext_adv_get_info() failed: %d", rc);
    } else {
        LOG_INF("TX power: %d dBm", info.tx_power);
    }

    rc = update_ext_advertising();
    if (rc < 0) {
        return rc;
    }

    rc = bt_le_ext_adv_start(ext_adv, BT_LE_EXT_ADV_START_DEFAULT);
    if (rc < 0) {
        LOG_ERR("bt_le_ext_adv_start(): %d", rc);
        return rc;
    }

    /* Update ext advertising data at 1Hz. */
    k_timer_start(&ext_adv_timer, K_SECONDS(1), K_SECONDS(1));

    return 0;
}
