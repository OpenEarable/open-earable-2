/* SPDX-License-Identifier: Apache-2.0 */
// Exercise the production BQ27220 configuration sequence with virtual time.
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include "BQ27220.h"

const device fake_device{};
bool cd_high = false;
std::atomic<uint64_t> clock_us{0};
static bool in_config, stuck_enter, stuck_exit;
static int fail_read, fail_write, reads, entries, exits, seals, profile_writes;
static int64_t command_time;
static uint16_t command;

int i2c_burst_read(const device *, uint16_t, uint8_t reg, uint8_t *data, uint32_t len) {
    std::memset(data, 0, len);
    if (reg == BQ27220::OP_STAT) {
        assert(len == 2);
        if (++reads == fail_read) return -EIO;
        data[1] = in_config ? 4 : 0;
    }
    return 0;
}

int i2c_burst_write(const device *, uint16_t, uint8_t reg, const uint8_t *data, uint32_t len) {
    assert(len == 1);
    if (reg == fail_write) return -EIO;
    if (reg == 0) command = *data;
    if (reg == BQ27220::DATA) {
        assert(in_config);
        ++profile_writes;
    }
    if (reg != 1) return 0;
    command |= uint16_t(*data) << 8;
    if (command == BQ27220::CONFIG_UPDATE_ENTER) {
        ++entries;
        command_time = k_uptime_get();
        if (!stuck_enter) in_config = true;
    } else if (command == BQ27220::CONFIG_UPDATE_EXIT ||
               command == BQ27220::CONFIG_UPDATE_EXIT_NO_INIT) {
        ++exits;
        command_time = k_uptime_get();
        if (!stuck_exit) in_config = false;
    } else if (command == BQ27220::SEAL) {
        assert(!in_config);
        ++seals;
    }
    return 0;
}

static void reset() {
    in_config = stuck_enter = stuck_exit = false;
    fail_read = fail_write = -1;
    reads = entries = exits = seals = profile_writes = 0;
    assert(fuel_gauge.begin() == 0);
}

int main() {
    battery_settings profile{};
    reset();
    stuck_enter = true;
    assert(fuel_gauge.setup(profile) == -ETIMEDOUT);
    assert(k_uptime_get() - command_time == 5000 && !profile_writes && !seals);
    stuck_enter = false;
    assert(fuel_gauge.setup(profile) == 0);
    assert(entries == 2 && exits == 1 && profile_writes && seals == 1);
    std::puts("PASS: lost ENTER times out in 5 s and a fresh setup resends it");

    reset();
    stuck_exit = true;
    assert(fuel_gauge.setup(profile) == -ETIMEDOUT);
    assert(k_uptime_get() - command_time == 5000 && !seals);
    const int writes = profile_writes;
    stuck_exit = false;
    assert(fuel_gauge.setup(profile, false) == 0);
    assert(exits == 2 && profile_writes == writes * 2 && seals == 1);
    std::puts("PASS: stuck EXIT times out in 5 s and retry reapplies the profile");

    // In particular, a failed EXIT poll must not look like a cleared flag.
    for (int n : {1, 2, 3, 4}) {
        reset();
        fail_read = n;
        assert(fuel_gauge.setup(profile) == -EIO && !seals);
    }
    for (int reg : {0, 1, 0x3e, 0x40, 0x60, 0x61}) {
        reset();
        fail_write = reg;
        assert(fuel_gauge.setup(profile) == -EIO && !seals && !in_config);
    }
    std::puts("PASS: status reads, commands and profile transfers propagate I2C errors");
}
