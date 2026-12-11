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

#include <zephyr/drivers/gnss.h>
#include <zephyr/kernel.h>

#include <rid/basic_id.h>
#include <rid/location.h>
#include <rid/message_pack.h>
#include <rid/operator_id.h>
#include <rid/self_id.h>
#include <rid/system.h>

#include "rid_util.h"

void rid_util_init_message_pack(rid_message_pack_t *pack, struct k_mutex *lock) {
    rid_basic_id_t basic_id;
    rid_location_t location;
    rid_self_id_t self_id;
    rid_system_t system;
    rid_operator_id_t operator_id;

    k_mutex_lock(lock, K_FOREVER);
    rid_message_pack_init(pack);

    rid_basic_id_init(&basic_id);
    rid_basic_id_set_type(&basic_id, RID_ID_TYPE_SERIAL_NUMBER);
    rid_basic_id_set_ua_type(&basic_id, RID_UA_TYPE_HELICOPTER_OR_MULTIROTOR);
    /* ANSI/CTA-2063-A: MFR "NRF0", length code A = 10, serial "R1DEXAMPLE". */
    rid_basic_id_set_uas_id(&basic_id, "NRF0AR1DEXAMPLE", strlen("NRF0AR1DEXAMPLE"));
    rid_message_pack_add_message(pack, &basic_id);

    rid_location_init(&location);
    rid_message_pack_add_message(pack, &location);

    rid_self_id_init(&self_id);
    rid_self_id_set_description_type(&self_id, RID_DESCRIPTION_TYPE_TEXT);
    rid_self_id_set_description(&self_id, "It's got electrolytes");
    rid_message_pack_add_message(pack, &self_id);

    rid_system_init(&system);
    rid_message_pack_add_message(pack, &system);

    rid_operator_id_init(&operator_id);
    rid_operator_id_set_type(&operator_id, RID_OPERATOR_ID_TYPE_DEFAULT);
    rid_operator_id_set(&operator_id, "FIN87astrdge12k8");
    rid_message_pack_add_message(pack, &operator_id);

    k_mutex_unlock(lock);
}

int rid_util_update_location(rid_message_pack_t *pack, const struct gnss_data *data) {
    int rc;
    uint8_t index;
    rid_location_t location;

    /* Find the index of the location message. We assume it exists. */
    rc = rid_message_pack_find_message_index_by_type(
        pack, RID_MESSAGE_TYPE_LOCATION, 0, &index
    );
    if (rc < 0) {
        return rc;
    }

    /* Make a copy we can work on. */
    rc = rid_message_pack_copy_message_at(pack, index, &location);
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
        return rid_message_pack_set_message_at(pack, index, &location);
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
    return rid_message_pack_set_message_at(pack, index, &location);
}
