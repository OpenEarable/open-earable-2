#pragma once
#include "battery_settings.h"
#include <zephyr/kernel.h>
inline uint64_t micros() {return clock_us.load();}

#define CONFIG_BATTERY_SYSDOWN_SET_OFFSET 250
#define CONFIG_BATTERY_SYSDOWN_HYSTERESIS 100
#define CONFIG_BATTERY_FD_SET_OFFSET 100
#define CONFIG_BATTERY_FD_HYSTERESIS 100
#define CONFIG_BATTERY_FC_VOLTAGE_OFFSET 10
#define k_malloc std::malloc
#define k_free std::free
