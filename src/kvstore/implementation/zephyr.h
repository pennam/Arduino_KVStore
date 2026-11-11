/*
 * This file is part of Arduino_KVStore.
 *
 * Copyright (c) 2024 Arduino SA
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 */

#pragma once
#include "../kvstore.h"
#include <zephyr/devicetree.h>

/*
 * Backend selection:
 * - boards providing a "kvs_partition" flash partition use the Mbed OS TDBStore on-flash format
 *   on it. This is the same partition and format used by the Arduino Mbed OS cores (QSPI MBR
 *   partition 3), so data stored by an Mbed OS sketch (e.g. network configuration) is preserved
 *   when moving the board to Zephyr and vice versa. It only needs the flash map API.
 * - otherwise Zephyr settings over NVS, when the loader is built with CONFIG_SETTINGS and CONFIG_NVS.
 */
#if DT_NODE_EXISTS(DT_NODELABEL(kvs_partition)) && defined(CONFIG_FLASH_MAP)
#define KVSTORE_ZEPHYR_TDBSTORE 1
#include "../utility/TDBStore.h"
#elif defined(CONFIG_SETTINGS) && defined(CONFIG_NVS)
#define KVSTORE_ZEPHYR_SETTINGS 1
#include <zephyr/settings/settings.h>
#else
#error "unable to use kvstore on zephyr: a kvs_partition with CONFIG_FLASH_MAP, or CONFIG_SETTINGS and CONFIG_NVS are required"
#endif

class ZephyrKVStore: public KVStoreInterface {
public:
    ZephyrKVStore();
    ~ZephyrKVStore() { end(); }

    bool begin() override;
    bool end() override;
    bool clear() override;

    typename KVStoreInterface::res_t remove(const key_t& key) override;
    bool exists(const key_t& key) const override;
    typename KVStoreInterface::res_t putBytes(const key_t& key, const uint8_t b[], size_t s) override;
    typename KVStoreInterface::res_t getBytes(const key_t& key, uint8_t b[], size_t s) const override;
    size_t getBytesLength(const key_t& key) const override;

#if KVSTORE_ZEPHYR_TDBSTORE
private:
    kvstore::TDBStoreBlockDevice *_bd;
    kvstore::TDBStore *_store;
#endif
};
