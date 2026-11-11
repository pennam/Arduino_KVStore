/*
 * This file is part of Arduino_KVStore.
 *
 * Copyright (c) 2024 Arduino SA
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 */

#ifdef ARDUINO_ARCH_ZEPHYR

#include "zephyr.h"

#if KVSTORE_ZEPHYR_TDBSTORE

#include <zephyr/storage/flash_map.h>
#include <zephyr/drivers/flash.h>

#ifdef PARTITION_ID
#define KVSTORE_PARTITION_ID PARTITION_ID(kvs_partition)
#else
#define KVSTORE_PARTITION_ID FIXED_PARTITION_ID(kvs_partition)
#endif

/* Erase unit used by the Mbed OS QSPIF block device (and MBR LBA unit) on Arduino boards */
#define KVSTORE_DEFAULT_ERASE_SIZE 4096

namespace {

class FlashAreaBlockDevice: public kvstore::TDBStoreBlockDevice {
public:
    FlashAreaBlockDevice(): _fa(nullptr), _erase_size(KVSTORE_DEFAULT_ERASE_SIZE) {}

    ~FlashAreaBlockDevice() {
        if (_fa != nullptr) {
            flash_area_close(_fa);
        }
    }

    bool open() {
        if (flash_area_open(KVSTORE_PARTITION_ID, &_fa) != 0) {
            _fa = nullptr;
            return false;
        }

#if defined(CONFIG_FLASH_PAGE_LAYOUT)
        struct flash_pages_info info;
        // fa_dev instead of flash_area_get_device(): the latter is not inline (and not
        // exported to sketches) in older Zephyr versions such as the one in core 1.1.0
        const struct device *dev = _fa->fa_dev;
        if (dev != nullptr && flash_get_page_info_by_offs(dev, _fa->fa_off, &info) == 0 &&
            info.size > 0 && (_fa->fa_off % info.size) == 0) {
            // TDBStore needs to erase at least whole flash pages
            _erase_size = info.size > KVSTORE_DEFAULT_ERASE_SIZE ? info.size : KVSTORE_DEFAULT_ERASE_SIZE;
        }
#endif
        if (_erase_size == 0 || (_fa->fa_size % _erase_size) != 0) {
            flash_area_close(_fa);
            _fa = nullptr;
            return false;
        }
        return true;
    }

    int read(uint32_t addr, void *buf, uint32_t size) override {
        return flash_area_read(_fa, addr, buf, size);
    }

    int program(uint32_t addr, const void *buf, uint32_t size) override {
        return flash_area_write(_fa, addr, buf, size);
    }

    int erase(uint32_t addr, uint32_t size) override {
        return flash_area_erase(_fa, addr, size);
    }

    uint32_t size() const override { return _fa != nullptr ? _fa->fa_size : 0; }
    uint32_t eraseSize() const override { return _erase_size; }

private:
    const struct flash_area *_fa;
    uint32_t _erase_size;
};

} // anonymous namespace

ZephyrKVStore::ZephyrKVStore(): _bd(nullptr), _store(nullptr) {

}

bool ZephyrKVStore::begin() {
    if (_store != nullptr) {
        return true;
    }

    FlashAreaBlockDevice *bd = new FlashAreaBlockDevice();
    if (bd == nullptr) {
        return false;
    }
    if (!bd->open()) {
        delete bd;
        return false;
    }

    kvstore::TDBStore *store = new kvstore::TDBStore(bd);
    if (store == nullptr || store->init() != kvstore::TDBStore::OK) {
        delete store;
        delete bd;
        return false;
    }

    _bd = bd;
    _store = store;
    return true;
}

bool ZephyrKVStore::end() {
    if (_store == nullptr) {
        return false;
    }

    _store->deinit();
    delete _store;
    _store = nullptr;

    delete _bd;
    _bd = nullptr;
    return true;
}

bool ZephyrKVStore::clear() {
    return _store != nullptr ? _store->reset() == kvstore::TDBStore::OK : false;
}

typename KVStoreInterface::res_t ZephyrKVStore::remove(const key_t& key) {
    if (_store == nullptr) {
        return -1;
    }
    int res = _store->remove(key);
    return res == kvstore::TDBStore::OK ? 1 : res;
}

typename KVStoreInterface::res_t ZephyrKVStore::putBytes(const key_t& key, const uint8_t buf[], size_t len) {
    if (_store == nullptr) {
        return -1;
    }
    int res = _store->set(key, buf, len, 0);
    return res == kvstore::TDBStore::OK ? (typename KVStoreInterface::res_t)len : res;
}

typename KVStoreInterface::res_t ZephyrKVStore::getBytes(const key_t& key, uint8_t buf[], size_t maxLen) const {
    if (_store == nullptr) {
        return -1;
    }
    size_t actual_size = 0;
    int res = _store->get(key, buf, maxLen, &actual_size);
    return res == kvstore::TDBStore::OK ? (typename KVStoreInterface::res_t)actual_size : res;
}

size_t ZephyrKVStore::getBytesLength(const key_t& key) const {
    if (_store == nullptr) {
        return 0;
    }
    size_t size = 0;
    return _store->getInfo(key, &size) == kvstore::TDBStore::OK ? size : 0;
}

bool ZephyrKVStore::exists(const key_t& key) const {
    return getBytesLength(key) > 0;
}

#elif KVSTORE_ZEPHYR_SETTINGS

#include <zephyr/kvss/nvs.h>

ZephyrKVStore::ZephyrKVStore() {

}

bool ZephyrKVStore::begin() {
	return settings_subsys_init() == 0;
}

bool ZephyrKVStore::end() {
	return true;
}

bool ZephyrKVStore::clear() {
	// Zephyr settings do not provide a function to clear all settings present in the used
	// backend, we make the assumption the backend is always nvs and clear that
	void *storage;
	if (settings_storage_get(&storage) == 0) {
		nvs_clear((struct nvs_fs *)storage);
		nvs_mount((struct nvs_fs *)storage);
	}
	return true;
}

typename KVStoreInterface::res_t ZephyrKVStore::remove(const key_t& key) {
	return settings_delete(key) == 0;
}

typename KVStoreInterface::res_t ZephyrKVStore::putBytes(const key_t& key, const uint8_t buf[], size_t len) {
	int rc = settings_save_one(key, buf, len);
	return rc == 0 ? len : rc;
}

typename KVStoreInterface::res_t ZephyrKVStore::getBytes(const key_t& key, uint8_t buf[], size_t maxLen) const {
	return settings_load_one(key, buf, maxLen);
}

size_t ZephyrKVStore::getBytesLength(const key_t& key) const {
	return settings_get_val_len(key);
}

bool ZephyrKVStore::exists(const key_t& key) const {
	return settings_get_val_len(key) > 0;
}

#endif // KVSTORE_ZEPHYR_TDBSTORE / KVSTORE_ZEPHYR_SETTINGS

#endif // ARDUINO_ARCH_ZEPHYR
