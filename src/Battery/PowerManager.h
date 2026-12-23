#ifndef _POWER_MANAGER_H
#define _POWER_MANAGER_H

#include <atomic>
#include <zephyr/kernel.h>

#include "BQ27220.h"
#include "BQ25120a.h"
#include "battery_profile.h"

#include "../bluetooth/gatt_services/battery_service.h"

#include "openearable_common.h"
#include "BootState.h"

#define DEBOUNCE_POWER_MS K_MSEC(1000)

class PowerManager {
public:
    int begin();

    int power_down(bool fault = false, bool stay_off_while_charging = false);

    /** Erase Bluetooth bonds and shut down, retaining hardware/set identity.
     * Call from a worker outside the Bluetooth RX/advertising threads. On failure, returns errno and leaves
     * advertising suppressed until restart; never reports an erase as success.
     */
    int clear_bonds_and_power_down();
    //bool check_boot_condition();

    //static LoadSwitch v1_8_switch;

    void reboot();

    bool gauge_ready();
    void get_battery_status(battery_level_status &status);
    void get_energy_status(battery_energy_status &status);
    void get_health_status(battery_health_status &status);

    void set_error_led(int val = 1);

    static k_work_delayable power_down_work;
private:
    void configure_charger_for_startup();
    int setup_gauge();
    bool gauge_check_pending = false;
    void configure_3v3(int attempts);
    std::atomic<bool> rail_ready{false};
    std::atomic<bool> power_on{false};
    std::atomic<bool> resume_update{false};
    void update_charging(const bat_status &bat, uint8_t control, int fault);
    void check_usb_session();
    void pause_precharge();
    static void precharge_timeout(struct k_timer *timer);
    static struct k_timer precharge_timer;
    std::atomic<bool> usb_removed{false};
    std::atomic<bool> in_startup{true};
    bool first_voltage_pending = true;
    int64_t confirm_zero_at = 0;
    int64_t precharge_start = -1;
    int64_t precharge_enabled_since = -1;
    int64_t precharge_enabled_ms = 0;
    bool precharging = false;
    bool profile_pending = true;
    bool reduced_current = false;
    bool charging_disabled = true;
    std::atomic<uint16_t> last_charging_state{0};
    std::atomic<bool> poll_usb{false};

    enum charging_state last_charging_msg_state = DISCHARGING;

    void charge_task();

    void power_connected();

    bool check_battery();

    k_timeout_t chrg_interval = K_SECONDS(CONFIG_BATTERY_CHARGE_CONTROLLER_NORMAL_INTERVAL_SECONDS);

    static k_work_delayable charge_ctrl_delayable;

    //static k_work power_down_work;
    static k_work fuel_gauge_work;
    static k_work battery_controller_work;

    static void charge_ctrl_work_handler(struct k_work * work);
    static void power_down_work_handler(struct k_work * work);
    static void fuel_gauge_work_handler(struct k_work * work);
    static void battery_controller_work_handler(struct k_work * work);

    static void power_good_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
    static void fuel_gauge_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
    static void battery_controller_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);

    // Default is conservative until the powered IMU probe positively identifies a board.
    const battery_profile *_battery_profile = battery_profile_for_imu(0);
    battery_settings _battery_settings = _battery_profile->settings;
    uint8_t _imu_address = 0;

    const struct gpio_dt_spec error_led = GPIO_DT_SPEC_GET(DT_NODELABEL(led_error), gpios);

    friend int cmd_setup_fuel_gauge(const struct shell *shell, size_t argc, const char **argv);
    friend int cmd_battery_info(const struct shell *shell, size_t argc, const char **argv);
};

extern PowerManager power_manager;

#endif
