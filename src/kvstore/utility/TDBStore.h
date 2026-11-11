/*
 * This file is part of Arduino_KVStore.
 *
 * Copyright (c) 2026 Arduino SA
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 */

#pragma once

/*
 * Portable implementation of the Mbed OS TDBStore (Tiny Database Store) on-flash format.
 *
 * The data layout, record format, CRC, area selection and garbage collection strategy
 * follow mbed-os/storage/kvstore/tdbstore/source/TDBStore.cpp, so that a storage
 * partition written by an Mbed OS based core can be read and updated by a different
 * core (e.g. Zephyr) and vice versa.
 *
 * The storage medium is abstracted by TDBStoreBlockDevice, which must behave like a NOR
 * flash: erased bytes read as 0xFF, programming only clears bits, erase is performed in
 * uniform erase units.
 */

#include <stddef.h>
#include <stdint.h>

namespace kvstore {

class TDBStoreBlockDevice {
public:
    virtual ~TDBStoreBlockDevice() {}

    virtual int read(uint32_t addr, void *buf, uint32_t size) = 0;
    virtual int program(uint32_t addr, const void *buf, uint32_t size) = 0;
    virtual int erase(uint32_t addr, uint32_t size) = 0;

    virtual uint32_t size() const = 0;
    virtual uint32_t eraseSize() const = 0;
    virtual uint32_t programSize() const { return 1; }
};

class TDBStore {
public:
    /* Same values as mbed::KVStore */
    static const uint32_t MAX_KEY_SIZE       = 128;
    static const uint32_t WRITE_ONCE_FLAG    = (1 << 0);
    static const uint32_t RESERVED_AREA_SIZE = 64;

    enum Error {
        OK                  =  0,
        ERR_NOT_READY       = -1,
        ERR_INVALID_ARG     = -2,
        ERR_NOT_FOUND       = -3,
        ERR_INVALID_DATA    = -4,
        ERR_INVALID_SIZE    = -5,
        ERR_READ_FAILED     = -6,
        ERR_WRITE_FAILED    = -7,
        ERR_WRITE_PROTECTED = -8,
        ERR_MEDIA_FULL      = -9,
        ERR_NO_MEMORY       = -10,
    };

    explicit TDBStore(TDBStoreBlockDevice *bd);
    ~TDBStore();

    int init();
    int deinit();
    int reset();

    int set(const char *key, const void *buffer, size_t size, uint32_t create_flags = 0);
    int get(const char *key, void *buffer, size_t buffer_size, size_t *actual_size = nullptr);
    int getInfo(const char *key, size_t *size, uint32_t *flags = nullptr);
    int remove(const char *key);

    bool isInitialized() const { return _is_initialized; }

    /* exposed for testing */
    static uint32_t crc(uint32_t init_crc, uint32_t size, const void *data);

private:
    struct ram_table_entry_t {
        uint32_t hash;
        uint32_t bd_offset;
    };

    struct area_params_t {
        uint32_t address;
        uint32_t size;
    };

    static const int _num_areas = 2;

    TDBStoreBlockDevice *_bd;
    ram_table_entry_t *_ram_table;
    uint32_t _max_keys;
    uint32_t _num_keys;
    uint32_t _free_space_offset;
    uint32_t _master_record_offset;
    uint32_t _master_record_size;
    bool _is_initialized;
    uint8_t _active_area;
    uint16_t _active_area_version;
    uint32_t _size;
    area_params_t _area_params[_num_areas];
    uint32_t _prog_size;
    uint8_t *_work_buf;
    uint32_t _work_buf_size;
    char *_key_buf;

    int readArea(uint8_t area, uint32_t offset, uint32_t size, void *buf);
    int writeArea(uint8_t area, uint32_t offset, uint32_t size, const void *buf);
    int eraseArea(uint8_t area, uint32_t offset, uint32_t size);
    void calcAreaParams();

    int readRecord(uint8_t area, uint32_t offset, char *key,
                   void *data_buf, uint32_t data_buf_size,
                   uint32_t &actual_data_size, bool copy_key, bool copy_data,
                   bool check_expected_key, bool calc_hash,
                   uint32_t &hash, uint32_t &flags, uint32_t &next_offset);
    int findRecord(const char *key, uint32_t &offset, uint32_t &ram_table_ind, uint32_t &hash);
    uint32_t recordSize(const char *key, uint32_t data_size);
    int writeRecord(uint32_t base_offset, const char *key, const void *data, uint32_t data_size,
                    uint32_t flags);
    int writeMasterRecord(uint16_t version);
    int copyRecord(uint8_t from_area, uint32_t from_offset, uint32_t to_offset, uint32_t &to_next_offset);
    int garbageCollection();
    int buildRamTable();
    int incrementMaxKeys();
    int resetArea(uint8_t area);
    int reservedDataGet(void *reserved_data, size_t reserved_data_buf_size, void *copy_trailer);
    void offsetInEraseUnit(uint8_t area, uint32_t offset, uint32_t &offset_from_start, uint32_t &dist_to_end);
    int checkEraseBeforeWrite(uint8_t area, uint32_t offset, uint32_t size, bool force_check = false);
    static bool isValidKey(const char *key);
};

} // namespace kvstore
