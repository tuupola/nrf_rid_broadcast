#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gnss.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <rid/basic_id.h>
#include <rid/location.h>
#include <rid/message_pack.h>
#include <rid/operator_id.h>
#include <rid/self_id.h>
#include <rid/system.h>
#include <rid/transport.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

#define GNSS_DEV DEVICE_DT_GET(DT_NODELABEL(gnss))

/* The message pack stores the state. */
static rid_message_pack_t message_pack;
static K_MUTEX_DEFINE(message_pack_lock);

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

static int update_location_message(const struct gnss_data *data) {
    int rc;
    uint8_t index;
    rid_location_t location;

    /* Find the index of the location message. We assume it exists. */
    rc = rid_message_pack_find_message_index_by_type(
        &message_pack, RID_MESSAGE_TYPE_LOCATION, 0, &index
    );
    if (rc < 0) {
        return rc;
    }

    /* Make a copy we can work on. */
    rc = rid_message_pack_copy_message_at(&message_pack, index, &location);
    if (rc < 0) {
        return rc;
    }

    /* If we have no fix set location invalid. */
    if (data->info.fix_status == GNSS_FIX_STATUS_NO_FIX) {
        rc = rid_location_set_coordinates(
            &location, RID_LATITUDE_INVALID, RID_LONGITUDE_INVALID
        );
        if (rc < 0) {
            return rc;
        }

        /* Replace the location message in the pack. */
        return rid_message_pack_set_message_at(&message_pack, index, &location);
    }

    rc = rid_location_set_coordinates(
        &location,
        (double)data->nav_data.latitude / 1000000000.0,
        (double)data->nav_data.longitude / 1000000000.0
    );
    if (rc < 0) {
        return rc;
    }

    rc = rid_location_set_geodetic_altitude(
        &location,
        (float)(data->nav_data.altitude + data->info.geoid_separation) / 1000.0f
    );
    if (rc < 0) {
        return rc;
    }

    rc = rid_location_set_speed(&location, (float)data->nav_data.speed / 1000.0f);
    if (rc < 0) {
        return rc;
    }

    if (data->nav_data.speed == 0) {
        rc = rid_location_set_track_direction(&location, RID_TRACK_DIRECTION_UNKNOWN);
    } else {
        uint16_t degrees;

        degrees = (uint16_t)((data->nav_data.bearing / 1000U) % 360U);
        rc = rid_location_set_track_direction(&location, degrees);
    }
    if (rc < 0) {
        return rc;
    }

    /* If we have GNSS date. */
    if (data->utc.month_day != 0) {
        uint32_t deciseconds;

        deciseconds = (uint32_t)data->utc.minute * 600U;
        deciseconds += (uint32_t)data->utc.millisecond / 100U;
        if (deciseconds <= RID_TIMESTAMP_MAX) {
            rc = rid_location_set_timestamp(&location, (uint16_t)deciseconds);
            if (rc < 0) {
                return rc;
            }
        }
    }

    /* Replace the location message in the pack. */
    return rid_message_pack_set_message_at(&message_pack, index, &location);
}

static int update_ext_advertising(void) {
    int rc;
    size_t pack_size;

    if (ext_adv == NULL) {
        return 0;
    }

    /* Copy message pack data into service data. */
    k_mutex_lock(&message_pack_lock, K_FOREVER);
    pack_size = rid_message_pack_size(&message_pack);
    memcpy(&ext_svc_data[RID_TRANSPORT_BT_MESSAGE_OFFSET], &message_pack, pack_size);
    k_mutex_unlock(&message_pack_lock);
    ext_ad[0].data_len = SVC_DATA_HEADER_SIZE + pack_size;

    /* Tell bluetooth to start using the new data. */
    rc = bt_le_ext_adv_set_data(ext_adv, ext_ad, ARRAY_SIZE(ext_ad), NULL, 0);
    if (rc < 0) {
        LOG_ERR("bt_le_ext_adv_set_data() failed: %d", rc);
        return rc;
    }

    /* Increase counter if updating succeeded. */
    ext_svc_data[RID_TRANSPORT_BT_COUNTER_OFFSET]++;

    return 0;
}

static void gnss_data_cb(const struct device *dev, const struct gnss_data *data) {
    int rc;
    static char json[1024];

    ARG_UNUSED(dev);

    /* Update the location message in the message pack. */
    k_mutex_lock(&message_pack_lock, K_FOREVER);
    rc = update_location_message(data);
    k_mutex_unlock(&message_pack_lock);
    if (rc < 0) {
        LOG_ERR("Location update failed: %s", rid_error_to_string(rc));
        return;
    }

    LOG_HEXDUMP_DBG(&message_pack, rid_message_pack_size(&message_pack), "message_pack");

    rid_message_pack_to_json(&message_pack, json, sizeof(json), NULL);
    LOG_INF("%s", json);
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

GNSS_DATA_CALLBACK_DEFINE(GNSS_DEV, gnss_data_cb);

static int start_ext_advertising(void) {
    int rc;
    const struct bt_le_adv_param *ext = BT_LE_ADV_PARAM(
        BT_LE_ADV_OPT_EXT_ADV | BT_LE_ADV_OPT_CODED | BT_LE_ADV_OPT_USE_IDENTITY,
        BT_GAP_MS_TO_ADV_INTERVAL(250),
        BT_GAP_MS_TO_ADV_INTERVAL(350),
        NULL
    );

    rc = bt_le_ext_adv_create(ext, NULL, &ext_adv);
    if (rc < 0) {
        LOG_ERR("bt_le_ext_adv_create() failed: %d", rc);
        return rc;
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

static void init_message_pack(void) {
    rid_basic_id_t basic_id;
    rid_location_t location;
    rid_self_id_t self_id;
    rid_system_t system;
    rid_operator_id_t operator_id;

    k_mutex_lock(&message_pack_lock, K_FOREVER);
    rid_message_pack_init(&message_pack);

    rid_basic_id_init(&basic_id);
    rid_basic_id_set_type(&basic_id, RID_ID_TYPE_SERIAL_NUMBER);
    rid_basic_id_set_ua_type(&basic_id, RID_UA_TYPE_HELICOPTER_OR_MULTIROTOR);
    rid_basic_id_set_uas_id(&basic_id, "NRF-RID-EXAMPLE", strlen("NRF-RID-EXAMPLE"));
    rid_message_pack_add_message(&message_pack, &basic_id);

    rid_location_init(&location);
    rid_message_pack_add_message(&message_pack, &location);

    rid_self_id_init(&self_id);
    rid_self_id_set_description_type(&self_id, RID_DESCRIPTION_TYPE_TEXT);
    rid_self_id_set_description(&self_id, "It's got electrolytes");
    rid_message_pack_add_message(&message_pack, &self_id);

    rid_system_init(&system);
    rid_message_pack_add_message(&message_pack, &system);

    rid_operator_id_init(&operator_id);
    rid_operator_id_set_type(&operator_id, RID_OPERATOR_ID_TYPE_DEFAULT);
    rid_operator_id_set(&operator_id, "FIN87astrdge12k8");
    rid_message_pack_add_message(&message_pack, &operator_id);

    k_mutex_unlock(&message_pack_lock);
}

static int update_legacy_advertising(void) {
    int rc;
    uint8_t count, index;
    static uint8_t last_index;
    const void *message;

    k_mutex_lock(&message_pack_lock, K_FOREVER);

    /* Check if there are messages in the pack. */
    count = rid_message_pack_message_count(&message_pack);
    if (count == 0) {
        k_mutex_unlock(&message_pack_lock);
        LOG_ERR("No messages in pack");
        return -ENOENT;
    }

    /* Get the next message in the pack. */
    index = (last_index + 1) % count;
    message = rid_message_pack_get_message_at(&message_pack, index);
    if (message == NULL) {
        k_mutex_unlock(&message_pack_lock);
        LOG_ERR("No message in pack at index %d", index);
        return -ENOENT;
    }

    /* Copy the message into legacy advertising data. */
    memcpy(&legacy_svc_data[RID_TRANSPORT_BT_MESSAGE_OFFSET], message, RID_MESSAGE_SIZE);
    k_mutex_unlock(&message_pack_lock);

    rc = bt_le_adv_update_data(legacy_ad, ARRAY_SIZE(legacy_ad), NULL, 0);
    if (rc < 0) {
        LOG_ERR("bt_le_adv_update_data() failed: %d", rc);
        return rc;
    }

    /* Update successful, save the index for next update. */
    last_index = index;
    legacy_svc_data[RID_TRANSPORT_BT_COUNTER_OFFSET]++;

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

static int start_legacy_advertising(void) {
    int rc;
    const void *message;
    const struct bt_le_adv_param *legacy;

    k_mutex_lock(&message_pack_lock, K_FOREVER);

    /* Check if we have messages in the pack. */
    message = rid_message_pack_get_message_at(&message_pack, 0);
    if (message == NULL) {
        k_mutex_unlock(&message_pack_lock);
        LOG_ERR("No message in pack at index 0");
        return -ENOENT;
    }

    /* Copy the first message from the pack to legacy advertising data. */
    memcpy(&legacy_svc_data[RID_TRANSPORT_BT_MESSAGE_OFFSET], message, RID_MESSAGE_SIZE);
    k_mutex_unlock(&message_pack_lock);

    /* Use the recommended Bluetooth fast advertising values. */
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

    legacy_svc_data[RID_TRANSPORT_BT_COUNTER_OFFSET]++;

    /* Change the contents of legacy advertising data at 10Hz. */
    /* Message Pack is maximum 9 messages so this is more than enough. */
    k_timer_start(&legacy_adv_timer, K_MSEC(100), K_MSEC(100));

    return 0;
}

int main(void) {
    int rc;

    init_message_pack();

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

    rc = start_ext_advertising();
    if (rc < 0) {
        return rc;
    }
    LOG_INF("Extended advertising started");

    rc = start_legacy_advertising();
    if (rc < 0) {
        return rc;
    }
    LOG_INF("Legacy advertising started");

    return 0;
}
