#include "BQ25120a.h"
#include <errno.h>

#include "openearable_common.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(bq25120a, LOG_LEVEL_DBG);

BQ25120a battery_controller(&I2C1);

BQ25120a::BQ25120a(TWIM * i2c) : _i2c(i2c) { //, load_switch(LoadSwitch(GPIO_DT_SPEC_GET(DT_NODELABEL(bq25120a), lsctrl_gpios))) {

}

int BQ25120a::begin() {
        int ret;

        ret = device_is_ready(pg_pin.port); //bool
        if (!ret) {
                LOG_ERR("BQ25120a pins not ready.\n");
                return -1;
        }

        ret = gpio_pin_configure_dt(&pg_pin, GPIO_INPUT);
	if (ret != 0) {
                LOG_ERR("Failed to set PG as input.\n");
                return ret;
        }

        ret = gpio_pin_configure_dt(&int_pin, GPIO_INPUT);
	if (ret != 0) {
                LOG_ERR("Failed to set INT as input.\n");
                return ret;
        }

        // Do not start a retained profile before a valid battery check.
        ret = gpio_pin_configure_dt(&cd_pin, GPIO_OUTPUT_ACTIVE | GPIO_INPUT);
        if (ret != 0) {
                LOG_ERR("Failed to configure CD: %d", ret);
                return ret;
        }

        ret = gpio_pin_interrupt_configure_dt(&pg_pin, GPIO_INT_EDGE_BOTH);
        _pg_irq_ready = ret == 0;
        if (ret != 0) {
                LOG_WRN("PG interrupt unavailable (%d), continuing charger setup", ret);
        }

        ret = gpio_pin_interrupt_configure_dt(&int_pin, GPIO_INT_EDGE_TO_ACTIVE);
        if (ret != 0) {
                LOG_WRN("INT interrupt unavailable (%d), continuing charger setup", ret);
        }

        _i2c->begin();

        uint64_t now = micros();
        last_i2c = last_high_z = now;
        _pins_ready = true;

        return 0;
}

int BQ25120a::reset() {
        uint8_t val = 0x80;
        writeReg(registers::ILIM_UVLO, &val, sizeof(val));

        k_usleep(1000); //TODO: check value

        return 0;
}

int BQ25120a::set_wakeup_int() {
        int ret;

        ret = device_is_ready(pg_pin.port); //bool
        if (!ret) {
                LOG_ERR("BQ25120a pins not ready.\n");
                return -1;
        }

        const int pg = gpio_pin_interrupt_configure_dt(&pg_pin, GPIO_INT_LEVEL_ACTIVE);
        const int button = gpio_pin_interrupt_configure_dt(&int_pin, GPIO_INT_LEVEL_ACTIVE);
        if (pg) LOG_WRN("USB wake unavailable: %d", pg);
        if (button) LOG_WRN("Button wake unavailable: %d", button);
        // Require at least one way for the user to wake from System OFF.
        return pg && button ? pg : 0;
}

bool BQ25120a::readReg(uint8_t reg, uint8_t * buffer, uint16_t len) {
        TWIMLock lock(*_i2c);
        int ret;
        uint64_t now = micros();
        int delay = MIN(BQ25120a_I2C_TIMEOUT_US - (int)(now - last_i2c), BQ25120a_I2C_TIMEOUT_US);
        int delay_hz = MIN(BQ25120a_HIGH_Z_TIMEOUT_US - (int)(now - last_high_z), BQ25120a_HIGH_Z_TIMEOUT_US);

        delay = MAX(delay, delay_hz);

        if (delay > 0) k_usleep(delay);

        if (reg == registers::LS_LDO_CTRL && len == 1) {
                // Capture the adjacent read-to-clear button flags as well.
                uint8_t status[2];
                ret = i2c_burst_read(_i2c->master, address, reg, status, sizeof(status));
                if (!ret) {
                        *buffer = status[0];
                        _pending_button_wake |= status[1] & 0x03;
                }
        } else {
                ret = i2c_burst_read(_i2c->master, address, reg, buffer, len);
        }
        if (ret) { _io_error = true; LOG_WRN("I2C read failed: %d\n", ret); }

        last_i2c = micros();

        return ret == 0;
}

void BQ25120a::writeReg(uint8_t reg, uint8_t *buffer, uint16_t len) {
        TWIMLock lock(*_i2c);
        int ret;
        uint64_t now = micros();
        int delay = MIN(BQ25120a_I2C_TIMEOUT_US - (int)(now - last_i2c), BQ25120a_I2C_TIMEOUT_US);
        int delay_hz = MIN(BQ25120a_HIGH_Z_TIMEOUT_US - (int)(now - last_high_z), BQ25120a_HIGH_Z_TIMEOUT_US);

        delay = MAX(delay, delay_hz);

        if (delay > 0) k_usleep(delay);  //TODO: assert no message ?

        ret = i2c_burst_write(_i2c->master, address, reg, buffer, len);
        if (ret) { _io_error = true; LOG_WRN("I2C write failed: %d", ret); }

        last_i2c = micros();
}

int BQ25120a::configure_3v3_at_boot() {
        TWIMLock lock(*_i2c);
        if (!_pins_ready) return -EIO;
        _io_error = false;

        // This is called only at startup, before any 3.3 V consumers run.
        // Both enable paths must be low before the voltage field can change.
        int ret = gpio_pin_set_dt(&lsctrl_pin, 0);
        if (ret) return ret;

        uint8_t status = 0;
        if (!readReg(registers::LS_LDO_CTRL, &status, sizeof(status))) return -EIO;
        if (status & 0x80) {
                uint8_t disabled = status & ~0x80;
                writeReg(registers::LS_LDO_CTRL, &disabled, sizeof(disabled));
                if (_io_error || !readReg(registers::LS_LDO_CTRL, &status, sizeof(status)) ||
                    (status & 0x80)) return -EIO;
        }

        constexpr uint8_t voltage_mask = 0x7c;
        constexpr uint8_t voltage_3v3 = 25 << 2;
        if ((status & voltage_mask) != voltage_3v3) {
                // Preserve MRRESET_VIN while leaving the software enable clear.
                uint8_t requested = (status & 0x01) | voltage_3v3;
                writeReg(registers::LS_LDO_CTRL, &requested, sizeof(requested));
                if (_io_error || !readReg(registers::LS_LDO_CTRL, &status, sizeof(status))) return -EIO;
        }
        if ((status & (0x80 | voltage_mask)) != voltage_3v3) {
                LOG_ERR("3.3 V regulator readback failed: 0x%02x", status);
                return -EIO;
        }
        return 0;
}

void BQ25120a::setup(const battery_settings &_battery_settings, bool reduced_current,
                     bool precharge) {
        TWIMLock lock(*_i2c);
        _io_error = false;
        ilim_uvlo params;
        params.lim_mA = _battery_settings.i_max;
        params.uvlo_v = _battery_settings.u_vlo;

        exit_high_impedance();

        setup_ts_control();
        const uint8_t voltage = write_battery_voltage_control(_battery_settings.u_term);
        // IPRETERM also sets termination. Restore the normal value on recovery.
        // Limit ICHG as well in case the IC leaves UVLO before the next sample.
        const float mA = precharge ? MAX(5.0f, _battery_settings.i_precharge) :
                         reduced_current ? _battery_settings.i_charge / 2 : _battery_settings.i_charge;
        const uint8_t charge = write_charging_control(mA);
        const uint8_t term = write_termination_control(precharge ? _battery_settings.i_precharge :
                                                      _battery_settings.i_term);
        const uint8_t input = write_uvlo_ilim(params);
        _expected = {voltage, charge, term, input};
        const bool matches = profile_matches();
        _retry_setup = _io_error || !matches;
        if (!_retry_setup) _profile_exceeded = false;
        else LOG_WRN("Charger profile not confirmed, retrying on USB");

        enter_high_impedance();
}

bool BQ25120a::profile_matches() {
        TWIMLock lock(*_i2c);
        // Compare encoded values, including the 45 mA request rounded to 40 mA.
        uint8_t v = 0, c = 0, t = 0, i = 0, ts = 0;
        const bool got_v = readReg(registers::BAT_VOL_CTRL, &v, 1);
        const bool got_c = readReg(registers::CHARGE_CTRL, &c, 1);
        const bool got_t = readReg(registers::TERM_CTRL, &t, 1);
        if ((got_v && (v >> 1) > (_expected.voltage >> 1)) ||
            (got_c && (c >> 2) > (_expected.charge >> 2)) ||
            (got_t && (t >> 2) > (_expected.term >> 2))) {
                _profile_exceeded = true;
        }
        return got_v && got_c && got_t && v == _expected.voltage && c == _expected.charge &&
               t == _expected.term && readReg(registers::ILIM_UVLO, &i, 1) &&
               (i & 0x3f) == _expected.input && readReg(registers::TS_FAULT, &ts, 1) && !(ts & 0x80);
}

uint8_t BQ25120a::read_charging_state() {
        uint8_t status = 0;
        (void)readReg(registers::CTRL, (uint8_t *) &status, sizeof(status));

        return status;
}

int BQ25120a::read_fault() {
        uint8_t status = 0;
        return readReg(registers::FAULT, &status, sizeof(status)) ? status : -EIO;
}

uint8_t BQ25120a::read_ts_fault() {
        uint8_t status = 0;
        (void)readReg(registers::TS_FAULT, (uint8_t *) &status, sizeof(status));

        return status;
}

chrg_state BQ25120a::read_charging_control() {
        uint8_t status = 0;
        (void)readReg(registers::CHARGE_CTRL, (uint8_t *) &status, sizeof(status));

        chrg_state chrg;

        chrg.enabled = !(status & 0x2);
        chrg.high_impedance = status & 0x1;

        // charger disabled
        if (!chrg.enabled) return chrg;

        float mAh = (status & 0x7F) >> 2;

        if (status & (1 << 7)) {
                mAh = 40 + mAh * 10;
        } else {
                mAh += 5;
        }

        chrg.mAh = mAh;

        return chrg;
}


uint8_t BQ25120a::write_charging_control(float mA) {
        // CD controls charge inhibition. Clear retained CE and HZ_MODE when
        // programming the current, otherwise even CD low can leave BAT off.
        uint8_t status = 0;

        if (mA >= 40) {
                if (mA > 300) mA = 300;
                status |= (((uint16_t)((mA - 40.0f) / 10.0f + EPS)) & 0x1F) << 2;
                status |= 1 << 7;
        } else {
                if (mA > 35) mA = 35;
                status |= (((uint16_t)(mA - 5)) & 0x1F) << 2;
        }

        writeReg(registers::CHARGE_CTRL, &status, sizeof(status));

        return status;
}


uint8_t BQ25120a::write_LS_control(bool enable) {
        uint8_t status = 0;

        readReg(registers::LS_LDO_CTRL, &status, sizeof(status));

        uint8_t ls_bit = enable ? 1 : 0;

        status &= ~(1 << 7);
        status |= ls_bit << 7;

        writeReg(registers::LS_LDO_CTRL, &status, sizeof(status));

        return status;
}

uint8_t BQ25120a::write_LDO_voltage_control(float volt) {
        uint8_t status = 0;

        if (volt > 10) volt /= 1000;

        volt = CLAMP(volt, 0.8f, 3.3f);

        readReg(registers::LS_LDO_CTRL, &status, sizeof(status));

        status &= 1 << 7;
        status |= ((uint8_t)((volt - 0.8f) * 10.0f + EPS)) << 2;

        writeReg(registers::LS_LDO_CTRL, &status, sizeof(status));

        return status;
}

float BQ25120a::read_ldo_voltage() {
        uint8_t status = 0;
        (void)readReg(registers::LS_LDO_CTRL, (uint8_t *) &status, sizeof(status));

        float voltage = 0.8f + ((status >> 2 & 0x1F)) * 0.1f;

        return voltage;
}

float BQ25120a::read_battery_voltage_control() {
        uint8_t status = 0;
        (void)readReg(registers::BAT_VOL_CTRL, (uint8_t *) &status, sizeof(status));

        float voltage = 3.6f + (status >> 1) * 0.01f;

        return voltage;
}


uint8_t BQ25120a::write_battery_voltage_control(float volt) {
        uint8_t status = 0;

        if (volt > 10) volt /= 1000;

        volt = CLAMP(volt, 3.6f, 4.65f);

        status |= (((uint16_t)((volt - 3.6f) * 100.0f + EPS)) & 0x7F) << 1;

        writeReg(registers::BAT_VOL_CTRL, &status, sizeof(status));

        return status;
}

chrg_state BQ25120a::read_termination_control() {
        uint8_t status = 0;
        (void)readReg(registers::TERM_CTRL, (uint8_t *) &status, sizeof(status));

        struct chrg_state chrg;

        chrg.enabled = status & 0x2;
        //chrg.high_impedance = status & 0x1;

        // charger disabled
        if (!chrg.enabled) return chrg;

        float mAh = (status & 0x7F) >> 2;

        if (status & (1 << 7)) {
                mAh = 6 + mAh * 1;
        } else {
                mAh = 0.5f + mAh * 0.5f;
        }

        chrg.mAh = mAh;

        return chrg;
}

uint8_t BQ25120a::write_termination_control(float mA, bool enable_termination) {
        uint8_t status = 0;

        //bool ret = readReg(registers::TERM_CTRL, &status, sizeof(status));
        //status &= 0x3;

        if (mA >= 6) {
                if (mA > 37) mA = 37;
                status |= (((uint16_t)(mA - 6)) & 0x1F) << 2;
                status |= 1 << 7;
        } else {
                if (mA > 5) mA = 5;
                status |= (((uint16_t)(2.0f * (mA - 0.5f))) & 0x1F) << 2;
        }

        if (enable_termination) {
                status |= 0x2; // enable termination
        }

        writeReg(registers::TERM_CTRL, &status, sizeof(status));

        return status;
}

ilim_uvlo BQ25120a::read_uvlo_ilim() {
        struct ilim_uvlo param;
        uint8_t status = 0;

        (void)readReg(registers::ILIM_UVLO, (uint8_t *) &status, sizeof(status));

        param.uvlo_v = CLAMP(3.0f- 0.2f * ((status & 0x7) - 2), 2.2f, 3.0f);
        param.lim_mA = 50.f + 50.f * ((status >> 3) & 0x7);

        return param;
}

uint8_t BQ25120a::write_uvlo_ilim(ilim_uvlo param) {
        float mA = CLAMP(param.lim_mA, 50.0f, 400.0f);
        float v = CLAMP(param.uvlo_v, 2.2f, 3.0f);

        uint8_t status = 0;

        status |= ((uint16_t)(mA / 50.0f - 1.0f) & 0x7) << 3;
        status |= ((uint16_t)((3.0f - v) * 5.0f + 2.0f) & 0x7);

        writeReg(registers::ILIM_UVLO, &status, sizeof(status));

        return status;
}

void BQ25120a::setup_ts_control() {
        uint8_t ts_fault = 0;

        writeReg(registers::TS_FAULT, (uint8_t *) &ts_fault, sizeof(ts_fault));
}

void BQ25120a::disable_ts() {
        uint8_t ts_fault = read_ts_fault();

        ts_fault &= ~(1 << 7);

        writeReg(registers::TS_FAULT, (uint8_t *) &ts_fault, sizeof(ts_fault));
}

bool BQ25120a::power_connected() {
        int pg = gpio_pin_get_dt(&pg_pin);
        return pg;
}

void BQ25120a::enter_high_impedance() {
        TWIMLock lock(*_i2c);
        // USB may have arrived while CD was high for battery-only I2C.
        // Restore the requested state, including any confirmed profile mismatch.
        const unsigned int key = irq_lock();
        gpio_pin_set_dt(&cd_pin, _session_stopped ||
                        (power_connected() && (_usb_check_pending || _inhibit_requested || _profile_exceeded)));
        irq_unlock(key);
}

void BQ25120a::hold_on_usb_insert() {
        // PG interrupt: an in-flight battery-only transaction may still restore CD.
        _usb_check_pending = true;
        gpio_pin_set_dt(&cd_pin, 1);
}

void BQ25120a::begin_usb_check() {
        // Only a measurement started after this edge may release the hold.
        if (_usb_check_pending.exchange(false)) _inhibit_requested = true;
}

void BQ25120a::stop_charge_session() {
        _session_stopped = true;
        // CD is an on-chip nRF GPIO. Do not wait for the I2C mutex here.
        gpio_pin_set_dt(&cd_pin, 1);
}

void BQ25120a::reset_charge_session() {
        TWIMLock lock(*_i2c);
        _inhibit_requested = true;
        _session_stopped = false;
        enter_high_impedance();
}

void BQ25120a::exit_high_impedance() {
        TWIMLock lock(*_i2c);
        if (!power_connected()) {
                gpio_pin_set_dt(&cd_pin, 1);
                last_high_z = micros();
        }
}

void BQ25120a::disable_charge() {
        TWIMLock lock(*_i2c);
        _inhibit_requested = true;
        enter_high_impedance();
}

void BQ25120a::enable_charge() {
        TWIMLock lock(*_i2c);
        _inhibit_requested = false;
        enter_high_impedance();
}

bool BQ25120a::charge_inhibited() {
        return power_connected() && gpio_pin_get_dt(&cd_pin) > 0;
}


button_state BQ25120a::read_button_state() {
        TWIMLock lock(*_i2c);
        struct button_state btn;

        uint8_t status = 0;
        (void)readReg(registers::BTN_CTRL, (uint8_t *) &status, sizeof(status));

        status |= _pending_button_wake;
        _pending_button_wake = 0;

        btn.wake_1 = status & 0x2;
        btn.wake_2 = status & 0x1;

        return btn;
}

int BQ25120a::set_power_connect_callback(gpio_callback_handler_t handler) {
    if (!_pg_irq_ready) return -ENOTSUP;
    gpio_init_callback(&power_connect_cb_data, handler, power_connect_cb_data.pin_mask | BIT(pg_pin.pin));
    return gpio_add_callback(pg_pin.port, &power_connect_cb_data);
}

int BQ25120a::set_int_callback(gpio_callback_handler_t handler) {
    gpio_init_callback(&int_cb_data, handler, int_cb_data.pin_mask | BIT(int_pin.pin));
    return gpio_add_callback(int_pin.port, &int_cb_data);
}
