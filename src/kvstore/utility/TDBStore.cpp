/*
 * This file is part of Arduino_KVStore.
 *
 * Copyright (c) 2026 Arduino SA
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 *
 * The on-flash format and the algorithms implemented here are derived from
 * Mbed OS TDBStore (mbed-os/storage/kvstore/tdbstore/source/TDBStore.cpp),
 * Copyright (c) 2018 ARM Limited, SPDX-License-Identifier: Apache-2.0.
 */

#if defined(ARDUINO_ARCH_ZEPHYR) || defined(KVSTORE_TDBSTORE_HOST)

#include "TDBStore.h"

#include <stdlib.h>
#include <string.h>

namespace kvstore {

/******************************************************************************
 * On-flash format definitions, these must match Mbed OS TDBStore
 ******************************************************************************/

namespace {

struct __attribute__((packed)) record_header_t {
    uint32_t magic;
    uint16_t header_size;
    uint16_t revision;
    uint32_t flags;
    uint16_t key_size;
    uint16_t reserved;
    uint32_t data_size;
    uint32_t crc;
};
static_assert(sizeof(record_header_t) == 24, "TDBStore record header size mismatch");

struct __attribute__((packed)) master_record_data_t {
    uint16_t version;
    uint16_t tdbstore_revision;
    uint32_t reserved;
};
static_assert(sizeof(master_record_data_t) == 8, "TDBStore master record size mismatch");

struct __attribute__((packed)) reserved_trailer_t {
    uint16_t trailer_size;
    uint16_t data_size;
    uint32_t crc;
};
static_assert(sizeof(reserved_trailer_t) == 8, "TDBStore reserved trailer size mismatch");

const char    *master_rec_key       = "TDBS";
const uint32_t tdbstore_magic       = 0x54686683;
const uint32_t tdbstore_revision    = 1;
const uint32_t delete_flag          = (1UL << 31);
const uint32_t internal_flags       = delete_flag;
/* WRITE_ONCE, REQUIRE_CONFIDENTIALITY and REQUIRE_REPLAY_PROTECTION, only the first one is enforced */
const uint32_t supported_flags      = (1 << 0) | (1 << 1) | (1 << 3);
const uint32_t min_work_buf_size    = 64;
const uint32_t initial_crc          = 0xFFFFFFFF;
const uint32_t initial_max_keys     = 16;
const uint32_t max_keys_increment   = 8;
const uint32_t max_store_size       = 0x80000000UL;

enum area_state_e {
    AREA_STATE_NONE = 0,
    AREA_STATE_ERASED,
    AREA_STATE_INVALID,
    AREA_STATE_VALID,
};

inline uint32_t align_up(uint32_t val, uint32_t size) {
    return (((val - 1) / size) + 1) * size;
}

inline uint32_t min_u32(uint32_t a, uint32_t b) {
    return a < b ? a : b;
}

inline uint32_t reflect32(uint32_t v) {
    v = ((v >> 1) & 0x55555555) | ((v & 0x55555555) << 1);
    v = ((v >> 2) & 0x33333333) | ((v & 0x33333333) << 2);
    v = ((v >> 4) & 0x0F0F0F0F) | ((v & 0x0F0F0F0F) << 4);
    v = ((v >> 8) & 0x00FF00FF) | ((v & 0x00FF00FF) << 8);
    return (v >> 16) | (v << 16);
}

} // anonymous namespace

/*
 * Mbed TDBStore uses MbedCRC<POLY_32BIT_ANSI, 32>(init, 0x0, reflect_data=true, reflect_remainder=false):
 * the usual reflected CRC-32 register update (polynomial 0xEDB88320) whose register is loaded with
 * the bit-reversed initial value and whose result is bit-reversed back, without the final xor.
 * This makes chained calls (passing the previous result as initial value) equivalent to a single call.
 */
uint32_t TDBStore::crc(uint32_t init_crc, uint32_t size, const void *data) {
    static const uint32_t nibble_table[16] = {
        0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
        0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C,
    };
    const uint8_t *p = static_cast<const uint8_t *>(data);
    uint32_t reg = reflect32(init_crc);

    while (size--) {
        reg ^= *p++;
        reg = (reg >> 4) ^ nibble_table[reg & 0x0F];
        reg = (reg >> 4) ^ nibble_table[reg & 0x0F];
    }
    return reflect32(reg);
}

/******************************************************************************
 * Public API
 ******************************************************************************/

TDBStore::TDBStore(TDBStoreBlockDevice *bd)
: _bd(bd), _ram_table(nullptr), _max_keys(0), _num_keys(0), _free_space_offset(0),
  _master_record_offset(0), _master_record_size(0), _is_initialized(false), _active_area(0),
  _active_area_version(0), _size(0), _area_params{}, _prog_size(1), _work_buf(nullptr),
  _work_buf_size(0), _key_buf(nullptr) {
}

TDBStore::~TDBStore() {
    deinit();
}

int TDBStore::init() {
    area_state_e area_state[_num_areas];
    uint16_t versions[_num_areas];
    uint32_t next_offset, flags, hash, actual_data_size;
    int ret;

    if (_is_initialized) {
        return OK;
    }

    if (_bd == nullptr || _bd->eraseSize() == 0 || _bd->programSize() == 0) {
        return ERR_INVALID_ARG;
    }

    _max_keys = initial_max_keys;
    _num_keys = 0;
    _prog_size = _bd->programSize();
    _work_buf_size = _prog_size > min_work_buf_size ? _prog_size : min_work_buf_size;

    _ram_table = static_cast<ram_table_entry_t *>(calloc(_max_keys, sizeof(ram_table_entry_t)));
    _work_buf = static_cast<uint8_t *>(malloc(_work_buf_size));
    _key_buf = static_cast<char *>(malloc(MAX_KEY_SIZE));
    if (_ram_table == nullptr || _work_buf == nullptr || _key_buf == nullptr) {
        ret = ERR_NO_MEMORY;
        goto fail;
    }

    _master_record_offset = align_up(RESERVED_AREA_SIZE + sizeof(reserved_trailer_t), _prog_size);
    _master_record_size = recordSize(master_rec_key, sizeof(master_record_data_t));

    calcAreaParams();
    _size = min_u32(_area_params[0].size, _area_params[1].size);

    if (_size == 0 || _area_params[0].size != _area_params[1].size ||
        _size < _master_record_offset + _master_record_size) {
        ret = ERR_INVALID_SIZE;
        goto fail;
    }

    for (uint8_t area = 0; area < _num_areas; area++) {
        master_record_data_t master_rec;

        area_state[area] = AREA_STATE_NONE;
        versions[area] = 0;

        ret = readRecord(area, _master_record_offset, const_cast<char *>(master_rec_key),
                         &master_rec, sizeof(master_rec), actual_data_size,
                         false, true, true, false, hash, flags, next_offset);
        if (ret == ERR_READ_FAILED) {
            goto fail;
        }

        // Master record may be either corrupt, erased or not belonging to a TDBStore
        if (ret != OK || actual_data_size != sizeof(master_rec)) {
            area_state[area] = AREA_STATE_INVALID;
            continue;
        }

        versions[area] = master_rec.version;
        area_state[area] = AREA_STATE_VALID;

        // Unless both areas are valid (a case handled later), getting here means
        // that we found our active area.
        _active_area = area;
        _active_area_version = versions[area];
    }

    // In case we have two empty areas, arbitrarily use area 0 as the active one.
    if ((area_state[0] == AREA_STATE_INVALID) && (area_state[1] == AREA_STATE_INVALID)) {
        ret = resetArea(0);
        if (ret) {
            goto fail;
        }
        _active_area = 0;
        _active_area_version = 1;
        area_state[0] = AREA_STATE_ERASED;
        ret = writeMasterRecord(_active_area_version);
        if (ret) {
            goto fail;
        }
        _free_space_offset = _master_record_offset + _master_record_size;
        _is_initialized = true;
        return OK;
    }

    // In case we have two valid areas, choose the one having the higher version (or 0
    // in case of wrap around).
    if ((area_state[0] == AREA_STATE_VALID) && (area_state[1] == AREA_STATE_VALID)) {
        if ((versions[0] > versions[1]) || (!versions[0])) {
            _active_area = 0;
        } else {
            _active_area = 1;
        }
        _active_area_version = versions[_active_area];
    }

    // Currently set free space offset pointer to the end of free space.
    // Ram table build process needs it, but will update it.
    _free_space_offset = _size;
    ret = buildRamTable();

    // buildRamTable() scans all keys, until invalid data found.
    // Therefore INVALID_DATA is not considered error.
    if ((ret != OK) && (ret != ERR_INVALID_DATA)) {
        goto fail;
    }

    _is_initialized = true;
    return OK;

fail:
    free(_ram_table);
    free(_work_buf);
    free(_key_buf);
    _ram_table = nullptr;
    _work_buf = nullptr;
    _key_buf = nullptr;
    return ret;
}

int TDBStore::deinit() {
    if (_is_initialized) {
        free(_ram_table);
        free(_work_buf);
        free(_key_buf);
        _ram_table = nullptr;
        _work_buf = nullptr;
        _key_buf = nullptr;
    }
    _is_initialized = false;
    return OK;
}

int TDBStore::reset() {
    int ret;

    if (!_is_initialized) {
        return ERR_NOT_READY;
    }

    // Reset both areas
    for (uint8_t area = 0; area < _num_areas; area++) {
        ret = checkEraseBeforeWrite(area, 0, _master_record_offset + _master_record_size + _prog_size, true);
        if (ret) {
            return ret;
        }
    }

    _active_area = 0;
    _num_keys = 0;
    _free_space_offset = _master_record_offset;
    _active_area_version = 1;
    memset(_ram_table, 0, sizeof(ram_table_entry_t) * _max_keys);

    // Write an initial master record on active area
    ret = writeMasterRecord(_active_area_version);
    if (ret == OK) {
        _free_space_offset = _master_record_offset + _master_record_size;
    }
    return ret;
}

int TDBStore::set(const char *key, const void *buffer, size_t size, uint32_t create_flags) {
    uint32_t offset = 0, hash = 0, ram_table_ind = 0;
    uint32_t actual_data_size, flags, next_offset;
    bool new_key;
    int ret;

    if (!_is_initialized) {
        return ERR_NOT_READY;
    }
    if (!buffer && size) {
        return ERR_INVALID_ARG;
    }
    if (!isValidKey(key) || !strcmp(key, master_rec_key)) {
        return ERR_INVALID_ARG;
    }
    if (create_flags & ~(supported_flags | internal_flags)) {
        return ERR_INVALID_ARG;
    }
    if (size >= max_store_size) {
        return ERR_INVALID_SIZE;
    }

    // If we have no room for the record, perform garbage collection.
    // Note: Mbed TDBStore checks for "> _size" here, but readRecord() (both here and in Mbed)
    // rejects a record ending exactly at the end of the area, so such a record would be lost
    // at the next init. Never write it.
    uint32_t rec_size = recordSize(key, size);
    if (_free_space_offset + rec_size >= _size) {
        ret = garbageCollection();
        if (ret) {
            return ret;
        }
    }

    // If even after GC we have no room for the record, return error
    if (_free_space_offset + rec_size >= _size) {
        return ERR_MEDIA_FULL;
    }

    ret = findRecord(key, offset, ram_table_ind, hash);
    const uint32_t key_hash = hash;

    if (ret == OK) {
        record_header_t header;
        ret = readArea(_active_area, offset, sizeof(header), &header);
        if (ret) {
            return ret;
        }
        if (header.flags & WRITE_ONCE_FLAG) {
            return ERR_WRITE_PROTECTED;
        }
        new_key = false;
    } else if (ret == ERR_NOT_FOUND) {
        if (create_flags & delete_flag) {
            return ERR_NOT_FOUND;
        }
        if (_num_keys >= _max_keys) {
            ret = incrementMaxKeys();
            if (ret) {
                return ret;
            }
        }
        new_key = true;
    } else {
        return ret;
    }

    uint32_t base_offset = _free_space_offset;

    ret = checkEraseBeforeWrite(_active_area, base_offset, rec_size);
    if (ret) {
        return ret;
    }

    ret = writeRecord(base_offset, key, buffer, size, create_flags);
    if (ret) {
        garbageCollection();
        return ret;
    }

    // Writes may fail without returning a failure (especially in flash components). Reread the record
    // to ensure write success (this won't read the data anywhere - just use the CRC calculation).
    ret = readRecord(_active_area, base_offset, nullptr, nullptr, (uint32_t) -1,
                     actual_data_size, false, false, false, false, hash, flags, next_offset);
    if (ret) {
        garbageCollection();
        return ret;
    }

    // Update RAM table
    if (create_flags & delete_flag) {
        _num_keys--;
        if (ram_table_ind < _num_keys) {
            memmove(&_ram_table[ram_table_ind], &_ram_table[ram_table_ind + 1],
                    sizeof(ram_table_entry_t) * (_num_keys - ram_table_ind));
        }
    } else {
        if (new_key) {
            if (ram_table_ind < _num_keys) {
                memmove(&_ram_table[ram_table_ind + 1], &_ram_table[ram_table_ind],
                        sizeof(ram_table_entry_t) * (_num_keys - ram_table_ind));
            }
            _num_keys++;
        }
        _ram_table[ram_table_ind].hash = key_hash;
        _ram_table[ram_table_ind].bd_offset = base_offset;
    }

    _free_space_offset = next_offset;

    // Safety check: If there seems to be valid keys on the free space
    // we should erase one sector more, just to ensure that in case of power failure
    // next init() would not extend the scan phase to that section as well.
    ret = readRecord(_active_area, _free_space_offset, nullptr, nullptr, 0, actual_data_size,
                     false, false, false, false, hash, flags, next_offset);
    if (ret == OK) {
        checkEraseBeforeWrite(_active_area, _free_space_offset, sizeof(record_header_t));
    }

    return OK;
}

int TDBStore::remove(const char *key) {
    return set(key, nullptr, 0, delete_flag);
}

int TDBStore::get(const char *key, void *buffer, size_t buffer_size, size_t *actual_size) {
    uint32_t bd_offset, next_offset, flags, hash, ram_table_ind, actual_data_size;
    int ret;

    if (!_is_initialized) {
        return ERR_NOT_READY;
    }
    if (!isValidKey(key)) {
        return ERR_INVALID_ARG;
    }

    ret = findRecord(key, bd_offset, ram_table_ind, hash);
    if (ret != OK) {
        return ret;
    }

    ret = readRecord(_active_area, bd_offset, const_cast<char *>(key), buffer, buffer_size,
                     actual_data_size, false, true, false, false, hash, flags, next_offset);

    if (actual_size) {
        *actual_size = actual_data_size;
    }
    return ret;
}

int TDBStore::getInfo(const char *key, size_t *size, uint32_t *flags) {
    uint32_t bd_offset, next_offset, rec_flags, hash, ram_table_ind, actual_data_size;
    int ret;

    if (!_is_initialized) {
        return ERR_NOT_READY;
    }
    if (!isValidKey(key)) {
        return ERR_INVALID_ARG;
    }

    ret = findRecord(key, bd_offset, ram_table_ind, hash);
    if (ret) {
        return ret;
    }

    // Give a large dummy buffer size in order to achieve actual data size
    // (as copy_data flag is not set, data won't be copied anywhere)
    ret = readRecord(_active_area, bd_offset, const_cast<char *>(key), nullptr, (uint32_t) -1,
                     actual_data_size, false, false, false, false, hash, rec_flags, next_offset);
    if (ret) {
        return ret;
    }

    if (size) {
        *size = actual_data_size;
    }
    if (flags) {
        *flags = rec_flags;
    }
    return OK;
}

/******************************************************************************
 * Private helpers
 ******************************************************************************/

bool TDBStore::isValidKey(const char *key) {
    if (!key || !strlen(key) || (strlen(key) > MAX_KEY_SIZE)) {
        return false;
    }
    if (strpbrk(key, " */?:;\"|<>\\")) {
        return false;
    }
    return true;
}

int TDBStore::readArea(uint8_t area, uint32_t offset, uint32_t size, void *buf) {
    // Check that we are not crossing area boundary
    if (offset + size > _size) {
        return ERR_READ_FAILED;
    }
    if (_bd->read(_area_params[area].address + offset, buf, size)) {
        return ERR_READ_FAILED;
    }
    return OK;
}

int TDBStore::writeArea(uint8_t area, uint32_t offset, uint32_t size, const void *buf) {
    if (size == 0) {
        return OK;
    }
    if (_bd->program(_area_params[area].address + offset, buf, size)) {
        return ERR_WRITE_FAILED;
    }
    return OK;
}

int TDBStore::eraseArea(uint8_t area, uint32_t offset, uint32_t size) {
    if (_bd->erase(_area_params[area].address + offset, size)) {
        return ERR_WRITE_FAILED;
    }
    return OK;
}

void TDBStore::calcAreaParams() {
    // TDBStore can't exceed 32 bits
    uint32_t bd_size = min_u32(_bd->size(), max_store_size);
    uint32_t erase_unit_size = _bd->eraseSize();

    // Both areas are made of whole erase units, and the first area never goes
    // over half of the total size.
    uint32_t area_size = ((bd_size / 2) / erase_unit_size) * erase_unit_size;

    _area_params[0].address = 0;
    _area_params[0].size = area_size;
    _area_params[1].address = area_size;
    _area_params[1].size = area_size;
}

/*
 * Read a record from the store, used for multiple purposes:
 * - init (scan all records, no need to return key and data)
 * - get (return data)
 * - key lookup (check whether the key matches)
 */
int TDBStore::readRecord(uint8_t area, uint32_t offset, char *key,
                         void *data_buf, uint32_t data_buf_size,
                         uint32_t &actual_data_size, bool copy_key, bool copy_data,
                         bool check_expected_key, bool calc_hash,
                         uint32_t &hash, uint32_t &flags, uint32_t &next_offset) {
    record_header_t header;
    uint32_t total_size, key_size, data_size;
    uint32_t curr_data_offset = 0;
    char *user_key_ptr;
    uint32_t record_crc = initial_crc;
    int ret = OK;

    // next offset should only be updated to the end of record if successful
    next_offset = offset;
    actual_data_size = 0;

    ret = readArea(area, offset, sizeof(header), &header);
    if (ret) {
        return ret;
    }

    if (header.magic != tdbstore_magic) {
        return ERR_INVALID_DATA;
    }

    offset += align_up(sizeof(header), _prog_size);

    key_size = header.key_size;
    data_size = header.data_size;
    flags = header.flags;

    if ((!key_size) || (key_size >= MAX_KEY_SIZE)) {
        return ERR_INVALID_DATA;
    }

    total_size = key_size + data_size;

    // Make sure our read sizes didn't cause any wraparounds
    if ((total_size < key_size) || (total_size < data_size)) {
        return ERR_INVALID_DATA;
    }

    if (offset + total_size >= _size || offset + total_size < offset) {
        return ERR_INVALID_DATA;
    }

    actual_data_size = min_u32(data_buf_size, data_size);

    if (copy_data && actual_data_size && !data_buf) {
        return ERR_INVALID_ARG;
    }

    if (check_expected_key && strlen(key) != key_size) {
        ret = ERR_NOT_FOUND;
    }

    // Calculate CRC on header (excluding CRC itself)
    record_crc = crc(record_crc, sizeof(record_header_t) - sizeof(record_crc), &header);

    user_key_ptr = key;
    hash = initial_crc;

    while (total_size) {
        uint8_t *dest_buf;
        uint32_t chunk_size;
        if (key_size) {
            // This means that we're on the key part
            if (copy_key) {
                dest_buf = reinterpret_cast<uint8_t *>(user_key_ptr);
                chunk_size = key_size;
                user_key_ptr[key_size] = '\0';
            } else {
                dest_buf = _work_buf;
                chunk_size = min_u32(key_size, _work_buf_size);
            }
        } else {
            // This means that we're on the data part
            if (copy_data && (curr_data_offset < actual_data_size)) {
                chunk_size = actual_data_size;
                dest_buf = static_cast<uint8_t *>(data_buf);
            } else {
                chunk_size = min_u32(_work_buf_size, total_size);
                dest_buf = _work_buf;
            }
        }

        int rd = readArea(area, offset, chunk_size, dest_buf);
        if (rd) {
            return rd;
        }

        record_crc = crc(record_crc, chunk_size, dest_buf);

        if (key_size) {
            // We're on key part. May need to calculate hash or check whether key is the expected one
            if (check_expected_key && ret == OK) {
                if (memcmp(user_key_ptr, dest_buf, chunk_size)) {
                    ret = ERR_NOT_FOUND;
                }
            }

            if (calc_hash) {
                hash = crc(hash, chunk_size, dest_buf);
            }

            user_key_ptr += chunk_size;
            key_size -= chunk_size;
        } else {
            curr_data_offset += chunk_size;
        }

        total_size -= chunk_size;
        offset += chunk_size;
    }

    if (record_crc != header.crc) {
        return ERR_INVALID_DATA;
    }

    next_offset = align_up(offset, _prog_size);
    return ret;
}

int TDBStore::findRecord(const char *key, uint32_t &offset, uint32_t &ram_table_ind, uint32_t &hash) {
    uint32_t actual_data_size, flags, dummy_hash, next_offset;
    int ret = ERR_NOT_FOUND;

    hash = crc(initial_crc, strlen(key), key);

    // The RAM table is sorted by descending hash
    for (ram_table_ind = 0; ram_table_ind < _num_keys; ram_table_ind++) {
        ram_table_entry_t *entry = &_ram_table[ram_table_ind];
        offset = entry->bd_offset;
        if (hash < entry->hash)  {
            continue;
        }
        if (hash > entry->hash)  {
            return ERR_NOT_FOUND;
        }
        ret = readRecord(_active_area, offset, const_cast<char *>(key), nullptr, 0, actual_data_size,
                         false, false, true, false, dummy_hash, flags, next_offset);
        // not found return code here means that hash doesn't belong to name. Continue searching.
        if (ret != ERR_NOT_FOUND) {
            break;
        }
    }

    return ret;
}

uint32_t TDBStore::recordSize(const char *key, uint32_t data_size) {
    return align_up(sizeof(record_header_t), _prog_size) +
           align_up(strlen(key) + data_size, _prog_size);
}

int TDBStore::writeRecord(uint32_t base_offset, const char *key, const void *data, uint32_t data_size,
                          uint32_t flags) {
    record_header_t header;
    uint32_t offset = base_offset + align_up(sizeof(record_header_t), _prog_size);
    int ret;

    header.magic = tdbstore_magic;
    header.header_size = sizeof(record_header_t);
    header.revision = tdbstore_revision;
    header.flags = flags;
    header.key_size = strlen(key);
    header.reserved = 0;
    header.data_size = data_size;
    // CRC is computed on header (excluding CRC itself), key and data
    header.crc = crc(initial_crc, sizeof(record_header_t) - sizeof(header.crc), &header);
    header.crc = crc(header.crc, header.key_size, key);
    header.crc = crc(header.crc, data_size, data);

    // Key and data are written first, the header last: a record is valid only when complete
    ret = writeArea(_active_area, offset, header.key_size, key);
    if (ret) {
        return ret;
    }
    offset += header.key_size;

    ret = writeArea(_active_area, offset, data_size, data);
    if (ret) {
        return ret;
    }

    return writeArea(_active_area, base_offset, sizeof(record_header_t), &header);
}

int TDBStore::writeMasterRecord(uint16_t version) {
    master_record_data_t master_rec;

    master_rec.version = version;
    master_rec.tdbstore_revision = tdbstore_revision;
    master_rec.reserved = 0;
    return writeRecord(_master_record_offset, master_rec_key, &master_rec, sizeof(master_rec), 0);
}

int TDBStore::copyRecord(uint8_t from_area, uint32_t from_offset, uint32_t to_offset,
                         uint32_t &to_next_offset) {
    record_header_t header;
    uint32_t total_size, chunk_size;
    int ret;

    ret = readArea(from_area, from_offset, sizeof(header), &header);
    if (ret) {
        return ret;
    }

    total_size = align_up(sizeof(record_header_t), _prog_size) +
                 align_up(header.key_size + header.data_size, _prog_size);

    if (to_offset + total_size >= _size) {
        // We are trying to copy more that the area can hold (see note in set())
        return ERR_MEDIA_FULL;
    }
    ret = checkEraseBeforeWrite(1 - from_area, to_offset, total_size);
    if (ret) {
        return ret;
    }

    // The record header takes up whole program units
    chunk_size = align_up(sizeof(record_header_t), _prog_size);
    if (chunk_size > _work_buf_size) {
        return ERR_INVALID_SIZE;
    }
    memset(_work_buf, 0, chunk_size);
    memcpy(_work_buf, &header, sizeof(record_header_t));
    ret = writeArea(1 - from_area, to_offset, chunk_size, _work_buf);
    if (ret) {
        return ret;
    }

    from_offset += chunk_size;
    to_offset += chunk_size;
    total_size -= chunk_size;

    while (total_size) {
        chunk_size = min_u32(total_size, _work_buf_size);
        ret = readArea(from_area, from_offset, chunk_size, _work_buf);
        if (ret) {
            return ret;
        }

        ret = writeArea(1 - from_area, to_offset, chunk_size, _work_buf);
        if (ret) {
            return ret;
        }

        from_offset += chunk_size;
        to_offset += chunk_size;
        total_size -= chunk_size;
    }

    to_next_offset = align_up(to_offset, _prog_size);
    return OK;
}

int TDBStore::garbageCollection() {
    uint32_t to_offset, to_next_offset;
    int ret;

    // Reset the standby area
    ret = resetArea(1 - _active_area);
    if (ret) {
        return ret;
    }

    to_offset = _master_record_offset + _master_record_size;

    // Initialize in case table is empty
    to_next_offset = to_offset;

    // Go over ram table and copy all entries to opposite area
    for (uint32_t ind = 0; ind < _num_keys; ind++) {
        uint32_t from_offset = _ram_table[ind].bd_offset;
        ret = copyRecord(_active_area, from_offset, to_offset, to_next_offset);
        if (ret) {
            return ret;
        }
        // Update RAM table
        _ram_table[ind].bd_offset = to_offset;
        to_offset = to_next_offset;
    }

    _free_space_offset = to_next_offset;

    // Now we can switch to the new active area
    _active_area = 1 - _active_area;

    // Now write master record, with version incremented by 1.
    _active_area_version++;
    return writeMasterRecord(_active_area_version);
}

int TDBStore::buildRamTable() {
    uint32_t offset, next_offset = 0, dummy, hash, flags, actual_data_size, ram_table_ind;
    int ret = OK;

    _num_keys = 0;
    offset = _master_record_offset;

    while (offset + sizeof(record_header_t) < _free_space_offset) {
        ret = readRecord(_active_area, offset, _key_buf, nullptr, 0, actual_data_size,
                         true, false, false, true, hash, flags, next_offset);
        if (ret) {
            break;
        }

        ret = findRecord(_key_buf, dummy, ram_table_ind, hash);
        if ((ret != OK) && (ret != ERR_NOT_FOUND)) {
            break;
        }

        uint32_t save_offset = offset;
        offset = next_offset;

        if (ret == ERR_NOT_FOUND) {
            // Key doesn't exist, need to add it to RAM table
            ret = OK;

            if (flags & delete_flag) {
                continue;
            }
            if (_num_keys >= _max_keys) {
                ret = incrementMaxKeys();
                if (ret) {
                    break;
                }
            }
            memmove(&_ram_table[ram_table_ind + 1], &_ram_table[ram_table_ind],
                    sizeof(ram_table_entry_t) * (_num_keys - ram_table_ind));

            _num_keys++;
        } else if (flags & delete_flag) {
            _num_keys--;
            memmove(&_ram_table[ram_table_ind], &_ram_table[ram_table_ind + 1],
                    sizeof(ram_table_entry_t) * (_num_keys - ram_table_ind));
            continue;
        }

        // update record parameters
        _ram_table[ram_table_ind].hash = hash;
        _ram_table[ram_table_ind].bd_offset = save_offset;
    }

    _free_space_offset = next_offset;
    return ret;
}

int TDBStore::incrementMaxKeys() {
    uint32_t new_max = _max_keys + max_keys_increment;
    ram_table_entry_t *new_table = static_cast<ram_table_entry_t *>(calloc(new_max, sizeof(ram_table_entry_t)));
    if (new_table == nullptr) {
        return ERR_NO_MEMORY;
    }
    memcpy(new_table, _ram_table, sizeof(ram_table_entry_t) * _max_keys);
    free(_ram_table);
    _ram_table = new_table;
    _max_keys = new_max;
    return OK;
}

int TDBStore::resetArea(uint8_t area) {
    uint8_t buf[RESERVED_AREA_SIZE + sizeof(reserved_trailer_t)];
    int ret;
    bool copy_reserved_data = reservedDataGet(buf, sizeof(buf), buf + RESERVED_AREA_SIZE) == OK;

    // Erase reserved area and master record
    ret = checkEraseBeforeWrite(area, 0, _master_record_offset + _master_record_size + _prog_size, true);
    if (ret) {
        return ret;
    }
    if (copy_reserved_data) {
        ret = writeArea(area, 0, sizeof(buf), buf);
    }
    return ret;
}

int TDBStore::reservedDataGet(void *reserved_data, size_t reserved_data_buf_size, void *copy_trailer) {
    reserved_trailer_t trailer;
    uint8_t buf[RESERVED_AREA_SIZE];
    int ret;

    /*
     * Reserved data is kept identical on both areas, therefore
     * we can return any of these data, if the checksum is correct.
     */
    for (uint8_t i = 0; i < _num_areas; ++i) {
        ret = readArea(i, RESERVED_AREA_SIZE, sizeof(trailer), &trailer);
        if (ret) {
            return ret;
        }

        // First validity check: is the trailer header size correct
        if (trailer.trailer_size != sizeof(trailer)) {
            continue;
        }
        // Second validity check: Is the data too big (corrupt header)
        if (trailer.data_size > RESERVED_AREA_SIZE) {
            continue;
        }

        // Next, verify the checksum
        ret = readArea(i, 0, trailer.data_size, buf);
        if (ret) {
            return ret;
        }
        if (crc(initial_crc, trailer.data_size, buf) == trailer.crc) {
            // Correct data, copy it and return to caller
            if (reserved_data) {
                if (reserved_data_buf_size < trailer.data_size) {
                    return ERR_INVALID_SIZE;
                }
                memcpy(reserved_data, buf, trailer.data_size);
            }
            if (copy_trailer) {
                memcpy(copy_trailer, &trailer, sizeof(trailer));
            }
            return OK;
        }
    }

    return ERR_NOT_FOUND;
}

void TDBStore::offsetInEraseUnit(uint8_t area, uint32_t offset,
                                 uint32_t &offset_from_start, uint32_t &dist_to_end) {
    uint32_t bd_offset = _area_params[area].address + offset;
    uint32_t erase_unit = _bd->eraseSize();

    offset_from_start = bd_offset % erase_unit;
    dist_to_end = erase_unit - offset_from_start;
}

int TDBStore::checkEraseBeforeWrite(uint8_t area, uint32_t offset, uint32_t size, bool force_check) {
    // In order to save init time, we don't check that the entire area is erased.
    // Instead, whenever reaching an erase unit start erase it.
    bool erase = false;
    uint32_t start_offset = 0;
    uint32_t end_offset = 0;

    while (size) {
        uint32_t dist, offset_from_start;
        offsetInEraseUnit(area, offset, offset_from_start, dist);
        uint32_t chunk = min_u32(size, dist);

        if (offset_from_start == 0 || force_check) {
            if (!erase) {
                erase = true;
                start_offset = offset - offset_from_start;
            }
            end_offset = offset + dist;
        }
        offset += chunk;
        size -= chunk;
    }

    if (erase) {
        return eraseArea(area, start_offset, end_offset - start_offset);
    }

    return OK;
}

} // namespace kvstore

#endif // defined(ARDUINO_ARCH_ZEPHYR) || defined(KVSTORE_TDBSTORE_HOST)
