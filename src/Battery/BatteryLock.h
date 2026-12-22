/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <zephyr/kernel.h>

extern struct k_mutex battery_mutex;

/** Serialize gauge setup with battery decisions and diagnostics. Take this
 * recursive mutex before any TWIM lock so other devices can use the bus
 * while the gauge settles. Release it before publishing events or rebooting.
 */
class BatteryLock {
public:
    explicit BatteryLock(k_timeout_t timeout = K_FOREVER)
        : locked(k_mutex_lock(&battery_mutex, timeout) == 0) {}
    explicit operator bool() const { return locked; }
    ~BatteryLock() { unlock(); }
    BatteryLock(const BatteryLock &) = delete;
    BatteryLock &operator=(const BatteryLock &) = delete;

    void unlock() {
        if (locked) {
            k_mutex_unlock(&battery_mutex);
            locked = false;
        }
    }

private:
    bool locked;
};
