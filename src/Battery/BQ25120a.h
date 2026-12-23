#ifndef _BQ25120a_H
#define _BQ25120a_H

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <atomic>

#include <math.h>
//#include <Wire.h>
#include <TWIM.h>

#include "openearable_common.h"

#define BQ25120a_I2C_TIMEOUT_US 66
#define BQ25120a_HIGH_Z_TIMEOUT_US 1000

#define EPS 1e-3f

struct chrg_state {
        float mAh = 0;
        bool enabled = false;
        bool high_impedance = false;
};

struct button_state {
        bool wake_1 = false;
        bool wake_2 = false;
};

struct ilim_uvlo {
        float lim_mA = 0;
        float uvlo_v = 0;
};

class BQ25120a {
public:
    enum registers : uint8_t {
        CTRL = 0x00,
        FAULT = 0x01,
        TS_FAULT = 0x02,
        CHARGE_CTRL = 0x03,
        TERM_CTRL = 0x04,
        BAT_VOL_CTRL = 0x05,
        LS_LDO_CTRL = 0x07,
        BTN_CTRL = 0x08,
        ILIM_UVLO = 0x09
    };

    BQ25120a(TWIM * i2c);

    int begin();
    int set_wakeup_int();

    int reset();

    /** Configure the 3.3 V rail before any consumers are started. */
    int configure_3v3_at_boot();

    void setup_ts_control();

    /** Program the profile and check that the charger accepted it. */
    void setup(const battery_settings &_battery_settings, bool reduced_current = false,
               bool precharge = false);
    bool needs_setup() const { return _retry_setup; }
    bool profile_matches();

    bool power_connected();
    void enter_high_impedance();
    void exit_high_impedance();
    void disable_charge();
    void enable_charge();
    void hold_on_usb_insert();
    void begin_usb_check();
    /** True when external power is present and the CD pin inhibits charging. */
    bool charge_inhibited();
    /** The recovery timer can stop CD from interrupt context, even when I2C stalls. */
    void stop_charge_session();
    bool session_stopped() const { return _session_stopped; }
    void reset_charge_session();
    
    uint8_t read_charging_state();
    int read_fault();
    uint8_t read_ts_fault();
    chrg_state read_charging_control();
    uint8_t write_charging_control(float mA);
    float read_battery_voltage_control();
    uint8_t write_battery_voltage_control(float volt);
    struct chrg_state read_termination_control();
    uint8_t write_termination_control(float mA, bool enable_termination = true);
    ilim_uvlo read_uvlo_ilim();
    uint8_t write_uvlo_ilim(ilim_uvlo param);
    void disable_ts();
    uint8_t write_LDO_voltage_control(float volt);
    float read_ldo_voltage();
    uint8_t write_LS_control(bool enable);

    button_state read_button_state();

    int set_power_connect_callback(gpio_callback_handler_t handler);
    int set_int_callback(gpio_callback_handler_t handler);
private:
    uint8_t _pending_button_wake = 0;
    // Collect I/O errors for the regulator and charger setup transactions.
    bool _io_error = false;
    bool _retry_setup = false;
    struct {
        uint8_t voltage, charge, term, input;
    } _expected{};
    bool _profile_exceeded = false;
    bool _pins_ready = false;
    bool _pg_irq_ready = false;
    bool _inhibit_requested = true;
    std::atomic<bool> _usb_check_pending{false};
    std::atomic<bool> _session_stopped{false};
    bool readReg(uint8_t reg, uint8_t * buffer, uint16_t len);
    void writeReg(uint8_t reg, uint8_t * buffer, uint16_t len);

    const int address = DT_REG_ADDR(DT_NODELABEL(bq25120a));

    uint64_t last_i2c;
    uint64_t last_high_z;

    TWIM *_i2c;

    gpio_callback power_connect_cb_data;
    gpio_callback int_cb_data;

    const struct gpio_dt_spec pg_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(bq25120a), pg_gpios);
    const struct gpio_dt_spec cd_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(bq25120a), cd_gpios);
    const struct gpio_dt_spec int_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(bq25120a), int_gpios);
    const struct gpio_dt_spec lsctrl_pin = GPIO_DT_SPEC_GET(DT_CHILD(DT_NODELABEL(bq25120a), load_switch), enable_gpios);

    /*const struct gpio_dt_spec pg_pin = GPIO_DT_SPEC_GET_OR(DT_NODELABEL(bq25120a), pg_gpios, {0});
    const struct gpio_dt_spec cd_pin = GPIO_DT_SPEC_GET_OR(DT_NODELABEL(bq25120a), cd_gpios, {0});
    const struct gpio_dt_spec int_pin = GPIO_DT_SPEC_GET_OR(DT_NODELABEL(bq25120a), int_gpios, {0});*/
};

extern BQ25120a battery_controller;

#endif
