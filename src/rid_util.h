#ifndef RID_UTIL_H
#define RID_UTIL_H

#include <zephyr/drivers/gnss.h>
#include <zephyr/kernel.h>

#include <rid/message_pack.h>

void rid_util_init_message_pack(rid_message_pack_t *pack, struct k_mutex *lock);

int rid_util_update_location_message(rid_message_pack_t *pack, const struct gnss_data *data);

#endif
