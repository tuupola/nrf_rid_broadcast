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

#include <rid/message.h>
#include <rid/message_pack.h>
#include <rid/transport.h>

#include "bt_le_util.h"

LOG_MODULE_REGISTER(bt_le_util, LOG_LEVEL_DBG);

static rid_message_pack_t *pack;
static struct k_mutex *message_pack_lock;

/* Everything before message is the header. */
#define SVC_DATA_HEADER_SIZE RID_TRANSPORT_BT_MESSAGE_OFFSET

/* Reserve space for the header and one RID message. */
static uint8_t legacy_svc_data[SVC_DATA_HEADER_SIZE + RID_MESSAGE_SIZE] = {
    RID_TRANSPORT_BT_SERVICE_UUID_LO,
    RID_TRANSPORT_BT_SERVICE_UUID_HI,
    RID_TRANSPORT_BT_APP_CODE,
    0x00,
};

/* Initial legacy advertising data. */
static struct bt_data legacy_ad[] = {
    BT_DATA(BT_DATA_SVC_DATA16, legacy_svc_data, sizeof(legacy_svc_data)),
};

/* One counter for each message type. */
/* TODO: Add RID_MESSAGE_TYPE_MAX to librid. */
static uint8_t message_counters[16];

static int update_legacy_advertising(void) {
    int rc;
    uint8_t count, index;
    static uint8_t last_index;
    const void *message;
    rid_message_type_t type;

    k_mutex_lock(message_pack_lock, K_FOREVER);

    /* Check if there are messages in the pack. */
    count = rid_message_pack_message_count(pack);
    if (count == 0) {
        k_mutex_unlock(message_pack_lock);
        LOG_ERR("No messages in pack");
        return -ENOENT;
    }

    /* Get the next message in the pack. */
    index = (last_index + 1) % count;
    message = rid_message_pack_get_message_at(pack, index);
    if (message == NULL) {
        k_mutex_unlock(message_pack_lock);
        LOG_ERR("No message in pack at index %d", index);
        return -ENOENT;
    }

    /* Copy the message into legacy advertising data. */
    type = rid_message_get_type(message);
    memcpy(&legacy_svc_data[RID_TRANSPORT_BT_MESSAGE_OFFSET], message, RID_MESSAGE_SIZE);
    legacy_svc_data[RID_TRANSPORT_BT_COUNTER_OFFSET] = message_counters[type];
    k_mutex_unlock(message_pack_lock);

    rc = bt_le_adv_update_data(legacy_ad, ARRAY_SIZE(legacy_ad), NULL, 0);
    if (rc < 0) {
        LOG_ERR("bt_le_adv_update_data() failed: %d", rc);
        return rc;
    }

    /* Save the index for next update and increase counter. */
    last_index = index;
    message_counters[type]++;

    return 0;
}

/* The work item callback. */
static void legacy_adv_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    update_legacy_advertising();
}

/* Create a work item. */
static K_WORK_DEFINE(legacy_adv_work, legacy_adv_work_handler);

/* When timer triggers put a work item in to the system work queue. */
static void legacy_adv_timer_handler(struct k_timer *timer) {
    ARG_UNUSED(timer);
    k_work_submit(&legacy_adv_work);
}

/* Create a timer. */
static K_TIMER_DEFINE(legacy_adv_timer, legacy_adv_timer_handler, NULL);

int bt_le_util_adv_start(rid_message_pack_t *src, struct k_mutex *lock) {
    int rc;
    const void *message;
    rid_message_type_t type;
    const struct bt_le_adv_param *legacy;

    pack = src;
    message_pack_lock = lock;

    k_mutex_lock(message_pack_lock, K_FOREVER);

    /* Check if we have messages in the pack. */
    message = rid_message_pack_get_message_at(pack, 0);
    if (message == NULL) {
        k_mutex_unlock(message_pack_lock);
        LOG_ERR("No message in pack at index 0");
        return -ENOENT;
    }

    /* Copy the first message from the pack to legacy advertising data. */
    type = rid_message_get_type(message);
    memcpy(&legacy_svc_data[RID_TRANSPORT_BT_MESSAGE_OFFSET], message, RID_MESSAGE_SIZE);
    legacy_svc_data[RID_TRANSPORT_BT_COUNTER_OFFSET] = message_counters[type];
    k_mutex_unlock(message_pack_lock);

    /* GAP recommendation for non-connectable is 100-150 ms. 30-60ms makes */
    /* sure each payload is advertised more than once. */
    legacy = BT_LE_ADV_PARAM(
        BT_LE_ADV_OPT_USE_IDENTITY,
        BT_GAP_ADV_FAST_INT_MIN_1, /* 30 ms */
        BT_GAP_ADV_FAST_INT_MAX_1, /* 60 ms */
        NULL
    );

    rc = bt_le_adv_start(legacy, legacy_ad, ARRAY_SIZE(legacy_ad), NULL, 0);
    if (rc < 0) {
        LOG_ERR("bt_le_adv_start() failed: %d", rc);
        return rc;
    }

    message_counters[type]++;

    /* Change the contents of legacy advertising data at 10Hz. */
    /* Message Pack is maximum 9 messages so this is more than enough. */
    k_timer_start(&legacy_adv_timer, K_MSEC(100), K_MSEC(100));

    return 0;
}
