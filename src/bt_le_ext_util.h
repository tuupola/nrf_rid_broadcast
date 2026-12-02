#ifndef BT_LE_EXT_UTIL_H
#define BT_LE_EXT_UTIL_H

#include <zephyr/kernel.h>

#include <rid/message_pack.h>

int bt_le_ext_util_adv_start(rid_message_pack_t *pack, struct k_mutex *lock);

#endif
