#include "ADAU1860.h"
#include "zbus_common.h"
#include "openearable_common.h"
#include <math.h>
#include <stdlib.h>

#include <zephyr/logging/log_ctrl.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ADAU1860, 3);

#include <zephyr/shell/shell.h>

#include "Lark-eq.c"
#include "Lark-fdsp.c"

ADAU1860 dac(&I2C2);

/* Upper limit for the power-up and clock flags of the codec. */
#define CODEC_READY_TIMEOUT_MS 1000

#define STATUS2_FM_CLK_READY      BIT(1)
#define STATUS2_ASRCI_LOCK        BIT(2)
#define STATUS2_SPT0_LOCK         BIT(4)
#define STATUS2_POWER_UP_COMPLETE BIT(7)

/*
 * The Lark SDK builds its control port frames in static buffers, so only one
 * thread may be inside it at a time (k_mutex is recursive).
 */
static K_MUTEX_DEFINE(codec_lock);

struct codec_lock_guard {
        codec_lock_guard() { k_mutex_lock(&codec_lock, K_FOREVER); }
        ~codec_lock_guard() { k_mutex_unlock(&codec_lock); }
};

ADAU1860::ADAU1860(TWIM * i2c) : _i2c(i2c) {

}

/* Control port of the Lark SDK. wr_buf holds the address, followed by the data. */
int32_t adau_read(void* user_data, uint8_t *rd_buf, uint32_t rd_len, uint8_t *wr_buf, uint32_t wr_len) {
        ARG_UNUSED(user_data);
        int ret;
        struct i2c_msg msg[2];

	msg[0].buf = wr_buf;
	msg[0].len = wr_len;
	msg[0].flags = I2C_MSG_WRITE;

	msg[1].buf = rd_buf;
	msg[1].len = rd_len;
	msg[1].flags = I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP;

        dac._i2c->aquire();

        ret = i2c_transfer(dac._i2c->master, msg, 2, dac.address);
        if (ret) {
                LOG_WRN("I2C read failed: %d", ret);
        }

        dac._i2c->release();

        return ret;
}

int32_t adau_write(void* user_data, uint8_t *wr_buf, uint32_t len) {
        ARG_UNUSED(user_data);
        int ret;
        struct i2c_msg msg;

	msg.buf = wr_buf;
	msg.len = len;
	msg.flags = I2C_MSG_WRITE | I2C_MSG_STOP;

        dac._i2c->aquire();

	ret = i2c_transfer(dac._i2c->master, &msg, 1, dac.address);
        if (ret) {
                LOG_WRN("I2C write failed: %d", ret);
        }

        dac._i2c->release();

        return ret;
}

/* Waits until all bits of mask are set in STATUS2. */
static int wait_status2(adi_lark_device_t *device, uint32_t mask) {
        const int64_t deadline = k_uptime_get() + CODEC_READY_TIMEOUT_MS;

        while (true) {
                uint32_t status = 0;
                int32_t err = adi_lark_hal_reg_read(device, REG_STATUS2_ADDR, &status);
                LARK_ERROR_RETURN(err);

                if ((status & mask) == mask) return 0;

                if (k_uptime_get() >= deadline) {
                        LOG_ERR("Codec not ready (STATUS2: 0x%02x)", status);
                        return -ETIMEDOUT;
                }
                k_usleep(10);
        }
}

int ADAU1860::begin() {
        codec_lock_guard guard;
        int ret;

        if (_active) return 0;

        ret = pm_device_runtime_get(ls_1_8);
        if (ret != 0) {
                LOG_ERR("Failed to get power domain 1.8V");
                return ret;
        }

        _active = true;

        _i2c->begin();

        // pull-up PD pin
        ret = gpio_pin_configure_dt(&dac_enable_pin, GPIO_OUTPUT_ACTIVE);
        if (ret != 0) {
                LOG_ERR("Failed to set DAC enable as output.\n");
        } else {
                ret = init_codec();
        }

        if (ret != 0) {
                LOG_ERR("Failed to start the codec: %d", ret);
                end();
                return ret;
        }

        LOG_DBG("DAC booted successfully");

        return 0;
}

/* 49.152 MHz from the frequency multiplier, the PLL stays off. */
int ADAU1860::setup_clock() {
        int32_t err;

        // bypass the multiplier until it is running
        err = adi_lark_clk_set_mclk_freq(&device, API_LARK_MCLK_FREQ_49P152, true);
        LARK_ERROR_RETURN(err);
        err = wait_status2(&device, STATUS2_POWER_UP_COMPLETE);
        LARK_ERROR_RETURN(err);

        err = adi_lark_clk_enable_2x_output(&device, true);
        LARK_ERROR_RETURN(err);
        err = adi_lark_clk_set_mclk_freq(&device, API_LARK_MCLK_FREQ_49P152, false);
        LARK_ERROR_RETURN(err);

        return wait_status2(&device, STATUS2_POWER_UP_COMPLETE | STATUS2_FM_CLK_READY);
}

int ADAU1860::init_codec() {
        int32_t err;

        device = {};
        device.cp_mode = API_LARK_CP_I2C;
        device.read = adau_read;
        device.write = adau_write;

        k_msleep(35); // CM rise time (see datasheet)

        // Non self-boot
        err = adi_lark_pmu_enable_dlycnt_byp(&device, true);
        LARK_ERROR_RETURN(err);

        // Power saving
        err = adi_lark_pmu_enable_cm_pin_fast_charge(&device, false);
        LARK_ERROR_RETURN(err);

        err = setup_clock();
        LARK_ERROR_RETURN(err);

        // The HiFi 3z is not used: TDSP_RUN is set after a reset, and Hibernate 1
        // keeps the SOC domain with the HiFi 3z powered off.
        err = adi_lark_tdsp_enable_run(&device, false);
        LARK_ERROR_RETURN(err);
        err = adi_lark_pmu_set_chip_power_mode(&device, API_LARK_PWR_MODE_HIBERNATE1);
        LARK_ERROR_RETURN(err);
        err = adi_lark_pmu_enable_master_block(&device, true);
        LARK_ERROR_RETURN(err);

        err = adi_lark_sap_set_slot_width(&device, 0, API_LARK_SAP_CTRL_SLOT_WIDTH_16);
        LARK_ERROR_RETURN(err);

        err = adi_lark_sap_enable_chnl_input(&device, 0, true);
        LARK_ERROR_RETURN(err);

        if (IS_ENABLED(CONFIG_STREAM_BIDIRECTIONAL) && (CONFIG_AUDIO_DEV == HEADSET)) {
                err = adi_lark_sap_enable_chnl_output(&device, 0, true);
                LARK_ERROR_RETURN(err);
                err = adi_lark_dmic_enable_clock_power_on(&device, true);
                LARK_ERROR_RETURN(err);

                // ASRCO1 | ASRCO0 | ASRCI0
                err = adi_lark_asrc_enable_multi_chnls_power_on(&device, 0x31, true);
                LARK_ERROR_RETURN(err);
                // DMIC channel 0 (outer mic) and 1 (inner mic)
                err = adi_lark_dmic_enable_multi_chnls_power_on(&device, 0x03, true);
                LARK_ERROR_RETURN(err);

                err = adi_lark_fdec_enable_multi_chnls_power_on(&device, 0x03, true);
                LARK_ERROR_RETURN(err);
                err = adi_lark_fdec_select_pair_chnls_fs(&device,
                        API_LARK_FDEC_PAIR_CHNL_0_1, API_LARK_FDEC_IN_FS_192K,
                        API_LARK_FDEC_OUT_FS_48K);
                LARK_ERROR_RETURN(err);
                err = adi_lark_fdec_select_chnl_route(&device, 0, API_LARK_FDEC_ROUTE_DMIC0);
                LARK_ERROR_RETURN(err);
                err = adi_lark_fdec_select_chnl_route(&device, 1, API_LARK_FDEC_ROUTE_DMIC1);
                LARK_ERROR_RETURN(err);

                err = adi_lark_asrc_select_asrco_route(&device, 0, API_LARK_ASRCO_ROUTE_FDEC0);
                LARK_ERROR_RETURN(err);
                err = adi_lark_asrc_select_asrco_route(&device, 1, API_LARK_ASRCO_ROUTE_FDEC1);
                LARK_ERROR_RETURN(err);

                err = adi_lark_sap_select_out_route(&device, 0, 0,
                                                    API_LARK_SAP_OUT_ROUTE_FROM_ASRCO0);
                LARK_ERROR_RETURN(err);
                err = adi_lark_sap_select_out_route(&device, 0, 1,
                                                    API_LARK_SAP_OUT_ROUTE_FROM_ASRCO1);
                LARK_ERROR_RETURN(err);

                err = adi_lark_dmic_set_channel_volume(&device, 0, 0x20); // 12dB
                LARK_ERROR_RETURN(err);
                err = adi_lark_dmic_set_channel_volume(&device, 1, 0x20);
                LARK_ERROR_RETURN(err);
                err = adi_lark_clk_set_dmic_clk_rate(&device, API_LARK_DMIC_CLK_RATE_3072KHZ);
                LARK_ERROR_RETURN(err);
                err = adi_lark_clk_set_dmic_clk1_rate(&device, API_LARK_DMIC_CLK_RATE_3072KHZ);
                LARK_ERROR_RETURN(err);
                err = adi_lark_dmic_set_channel_out_sample_rate(
                        &device, 0, API_LARK_DMIC_OUT_SAMPLE_RATE_192KHZ);
                LARK_ERROR_RETURN(err);
        } else {
                err = adi_lark_asrc_enable_chnl_power_on(&device, API_LARK_ASRC_CHNL_ASRCI0, true);
                LARK_ERROR_RETURN(err);
        }

        adi_lark_dac_input_route_e dac_route = API_LARK_DAC_ROUTE_SAI0_00;

#if CONFIG_EQAULIZER_DSP
        err = setup_EQ();
        LARK_ERROR_RETURN(err);
        dac_route = API_LARK_DAC_ROUTE_EQ;

#if CONFIG_FDSP
        err = setup_FDSP();
        LARK_ERROR_RETURN(err);
        dac_route = API_LARK_DAC_ROUTE_FDSP0;
#endif
#endif
        err = adi_lark_dac_select_input_route(&device, dac_route);
        LARK_ERROR_RETURN(err);

        return setup_DAC();
}

int ADAU1860::setup_DAC() {
        int32_t err;

        //Headphone power on
        err = adi_lark_dac_enable_power_on(&device, true);
        LARK_ERROR_RETURN(err);

        // low voltage
        err = adi_lark_hpamp_enable_lvm_mode(&device, true);
        LARK_ERROR_RETURN(err);
        err = adi_lark_hpamp_enable_lvm_mode_cm(&device, true);
        LARK_ERROR_RETURN(err);
        err = adi_lark_hpamp_select_voltage_mode(&device, API_LARK_HPAMP_SWITCH_TO_LVM);
        LARK_ERROR_RETURN(err);
        err = adi_lark_hpamp_enable_ldo(&device, true);
        LARK_ERROR_RETURN(err);

        err = adi_lark_dac_set_sample_rate(&device, API_LARK_DAC_SAMPLE_RATE_192KHz);
        LARK_ERROR_RETURN(err);

        // The SDK has no functions for these analog settings.
        err = adi_lark_hal_bf_write(&device, BF_DAC_LOW_NOISE_EN1_INFO, 1);
        LARK_ERROR_RETURN(err);
        err = adi_lark_hal_bf_write(&device, BF_DAC_LOW_NOISE_EN2_INFO, 1);
        LARK_ERROR_RETURN(err);
        // high performance
        err = adi_lark_hal_bf_write(&device, BF_PB_POWER_CTRL_INFO, 2);
        LARK_ERROR_RETURN(err);

#if CONFIG_FDSP
        // set volume
        err = adi_lark_dac_set_volume(&device, 0xFF - MAX_VOLUME_REG_VAL);
        LARK_ERROR_RETURN(err);

        // Unmute DAC, volume and mute are handled by the FDSP
        err = adi_lark_dac_set_volume_control(&device, false, false);
        LARK_ERROR_RETURN(err);
        err = adi_lark_dac_enable_mute(&device, false);
        LARK_ERROR_RETURN(err);
#endif

        return 0;
}

int ADAU1860::setup_EQ() {
        int32_t err;

        // stop and clear EQ
        err = adi_lark_eq_enable_run(&device, false);
        LARK_ERROR_RETURN(err);
        err = adi_lark_eq_clear_param_ram(&device);
        LARK_ERROR_RETURN(err);

        // Not adi_lark_eq_get_param_ram_clear_status(): it reads the latched
        // interrupt flag, which can still be set from an earlier clear.
        const int64_t deadline = k_uptime_get() + CODEC_READY_TIMEOUT_MS;
        uint32_t clear_done = 0;
        while (true) {
                err = adi_lark_hal_bf_read(&device, BF_EQ_CLEAR_DONE_INFO, &clear_done);
                LARK_ERROR_RETURN(err);
                if (clear_done) break;
                if (k_uptime_get() >= deadline) {
                        LOG_ERR("EQ memory not cleared");
                        return -ETIMEDOUT;
                }
                k_usleep(100);
        }

        err = adi_lark_eq_select_route(&device, API_LARK_EQ_ROUTE_ASRCI_0);
        LARK_ERROR_RETURN(err);

        // set Eq params
        err = adi_lark_hal_mem_write(&device, EQ_PROG_MEM, (uint8_t*) eq_program, sizeof(eq_program));
        LARK_ERROR_RETURN(err);
        err = adi_lark_hal_mem_write(&device, EQ_BANK_0, (uint8_t*) eq_param_bank0, sizeof(eq_param_bank0));
        LARK_ERROR_RETURN(err);
        err = adi_lark_hal_mem_write(&device, EQ_BANK_1, (uint8_t*) eq_param_bank1, sizeof(eq_param_bank1));
        LARK_ERROR_RETURN(err);

        // activate eq
        err = adi_lark_eq_sel_param_ram(&device, 0);
        LARK_ERROR_RETURN(err);
        err = adi_lark_eq_enable_run(&device, true);
        LARK_ERROR_RETURN(err);

        return 0;
}

int ADAU1860::setup_FDSP() {
        int32_t err;

        err = adi_lark_fdsp_enable_power_on(&device, true);
        LARK_ERROR_RETURN(err);

        err = adi_lark_hal_mem_write(&device, FDSP_PROG_MEM, (uint8_t*) fdsp_program, sizeof(fdsp_program));
        LARK_ERROR_RETURN(err);

        for (int i = 0; i < FDSP_NUM_PARAMS; i++) {
                err = adi_lark_hal_mem_write(&device, FDSP_BANK_A(i), (uint8_t*) fdsp_param_bank_a[i], sizeof(fdsp_param_bank_a[i]));
                LARK_ERROR_RETURN(err);
                err = adi_lark_hal_mem_write(&device, FDSP_BANK_B(i), (uint8_t*) fdsp_param_bank_b[i], sizeof(fdsp_param_bank_b[i]));
                LARK_ERROR_RETURN(err);
                err = adi_lark_hal_mem_write(&device, FDSP_BANK_C(i), (uint8_t*) fdsp_param_bank_c[i], sizeof(fdsp_param_bank_c[i]));
                LARK_ERROR_RETURN(err);
        }

        // bank switches ramp over 20 ms
        err = adi_lark_fdsp_config_bank_switch_settings(&device, API_LARK_FDSP_PARAM_SWICTH_RAMP,
                                                        API_LARK_FDSP_RAMP_RATE_0P02SEC, false, 63);
        LARK_ERROR_RETURN(err);

        // framerate source DMIC01, the divider (reset value) is only used for a fixed rate
        err = adi_lark_fdsp_set_rate(&device, API_LARK_FDSP_RATE_SRC_DMIC0_1, 0x7F);
        LARK_ERROR_RETURN(err);

        // run dsp
        err = adi_lark_fdsp_enable_run(&device, true);
        LARK_ERROR_RETURN(err);

        return 0;
}

int ADAU1860::tdsp_boot(const struct tdsp_segment *segments, size_t num_segments, uint32_t reset_vector) {
        codec_lock_guard guard;
        int32_t err;

        if (!_active) return -EAGAIN;
        if (segments == NULL || num_segments == 0) return -EINVAL;

        err = adi_lark_tdsp_enable_run(&device, false);
        LARK_ERROR_RETURN(err);

        // The HiFi 3z and its memory are in the SOC domain.
        err = adi_lark_pmu_set_chip_power_mode(&device, API_LARK_PWR_MODE_ACTIVE);
        LARK_ERROR_RETURN(err);
        err = wait_status2(&device, STATUS2_POWER_UP_COMPLETE);
        LARK_ERROR_RETURN(err);

        for (size_t i = 0; i < num_segments; i++) {
                // The SDK does not modify the source buffer.
                err = adi_lark_hal_mem_write(&device, segments[i].addr,
                                             const_cast<uint8_t *>(segments[i].data), segments[i].len);
                LARK_ERROR_RETURN(err);
        }

        err = adi_lark_tdsp_set_alt_vec(&device, true, reset_vector);
        LARK_ERROR_RETURN(err);
        err = adi_lark_tdsp_enable_run(&device, true);
        LARK_ERROR_RETURN(err);

        return adi_lark_tdsp_reset(&device);
}

int ADAU1860::tdsp_stop() {
        codec_lock_guard guard;
        int32_t err;

        if (!_active) return 0;

        err = adi_lark_tdsp_enable_run(&device, false);
        LARK_ERROR_RETURN(err);

        return adi_lark_pmu_set_chip_power_mode(&device, API_LARK_PWR_MODE_HIBERNATE1);
}

int ADAU1860::end() {
        codec_lock_guard guard;
        int ret;

        if (!_active) return 0;
        _active = false;

        // pull-down PD pin
        gpio_pin_set_dt(&dac_enable_pin, 0);

        ret = pm_device_runtime_put(ls_1_8);

        return ret;
}

int ADAU1860::setup() {
        codec_lock_guard guard;
        // UG-2257 STATUS2: power-up complete, SPT0 lock, ASRC input lock,
        // and frequency-multiplier ready. PLL_LOCK is not used in FM mode.
        constexpr uint32_t required = STATUS2_POWER_UP_COMPLETE | STATUS2_SPT0_LOCK |
                                      STATUS2_ASRCI_LOCK | STATUS2_FM_CLK_READY;
        const int64_t deadline = k_uptime_get() + 1000;
        int64_t stable_since = -1;

        while (true) {
                uint32_t status = 0;
                if (adi_lark_hal_reg_read(&device, REG_STATUS2_ADDR, &status) != API_LARK_ERROR_OK) {
                        return -EIO;
                }
                const int64_t now = k_uptime_get();
                if ((status & required) == required) {
                        if (stable_since < 0) stable_since = now;
                        if (now - stable_since >= 100) break;
                } else {
                        stable_since = -1;
                }
                if (now >= deadline) {
                        LOG_ERR("Codec clocks did not settle (STATUS2: 0x%02x)", status);
                        return -ETIMEDOUT;
                }
                k_msleep(5);
        }

        return 0;
}

int ADAU1860::mute(bool active) {
        codec_lock_guard guard;
#if CONFIG_FDSP
        // Unmute I2S Datapath
        return fdsp_mute(active);
#else
        // soft mute, adi_lark_dac_enable_mute() would also force it
        return adi_lark_hal_bf_write(&device, BF_DAC0_MUTE_INFO, active ? 1 : 0);
#endif
}

int ADAU1860::fdsp_safe_load(sl_address safe_load_address, safe_load_params params, bool update_inactive) {
        codec_lock_guard guard;

        // TODO: not working
        if (update_inactive) {
                // write to non active banks
                for (int i = 0; i < FDSP_NUM_BANKS; i++) {
                        if (i == _active_bank) continue;
                        int32_t err = adi_lark_hal_mem_write(&device, FDSP_BANK(i, safe_load_address),
                                                             (uint8_t *) params, sizeof(safe_load_params));
                        LARK_ERROR_RETURN(err);
                }
        }

        return adi_lark_fdsp_safeload(&device, (uint8_t) safe_load_address, params);
}

int ADAU1860::fdsp_safe_load(sl_address safe_load_address, int n, uint32_t param, bool update_inactive) {
        uint32_t params[FDSP_NUM_PARAMS];

        for (int i = 0; i < FDSP_NUM_PARAMS; i++) {
                params[i] = fdsp_param_bank_a[i][safe_load_address];
        }

        params[n] = param;

        return fdsp_safe_load(safe_load_address, params, update_inactive);
}

int ADAU1860::fdsp_mute(bool active) {
        uint32_t val = active ? 0x00000000 : 0x08000000;

        return fdsp_safe_load(MUTE, 4, val, false);
}

int ADAU1860::set_volume(uint8_t volume) {
        codec_lock_guard guard;
#if CONFIG_FDSP
        // Unmute I2S Datapath
        return fdsp_set_volume(volume);
#else
        return adi_lark_dac_set_volume(&device, 0xFF - volume);
#endif
}


int ADAU1860::fdsp_set_volume(uint8_t volume) {
        float _val = ((float) (1<<27)) * powf(10.f, -3.f * (((float) (0xFF - volume)) / 255.f)); 
        uint32_t val = MIN(_val, (1 << 27));

        return fdsp_safe_load(VOLUME, 4, val, false);
}

#if CONFIG_FDSP
int ADAU1860::fdsp_bank_select(uint8_t bank) {
        codec_lock_guard guard;

        int32_t err = adi_lark_fdsp_select_param_bank(&device, (adi_lark_fdsp_param_bank_e) bank);
        LARK_ERROR_RETURN(err);
        _active_bank = bank;

        return 0;
}
#endif

uint8_t ADAU1860::get_volume() {
        codec_lock_guard guard;
        uint32_t dac_vol = 0;

        (void)adi_lark_hal_bf_read(&device, BF_DAC0_VOL_INFO, &dac_vol);
        return 0xFF - (uint8_t) dac_vol;
}

uint8_t ADAU1860::fdsp_get_volume() {
        return get_volume();
}

int ADAU1860::mic_gain_write(uint8_t channel, uint8_t gain) {
        codec_lock_guard guard;

        return adi_lark_dmic_set_channel_volume(&device, (channel == 0) ? 0 : 1, gain);
}

uint8_t ADAU1860::mic_gain_read(uint8_t channel) {
        codec_lock_guard guard;
        uint32_t val = 0;

        (void)adi_lark_hal_reg_read(&device, (channel == 0) ? REG_DMIC_VOL0_ADDR : REG_DMIC_VOL1_ADDR, &val);
        return (uint8_t) val;
}

int ADAU1860::soft_reset(bool full_reset) {
        codec_lock_guard guard;

        return adi_lark_device_reset_device(&device, full_reset);
}

#ifdef NOISE_GATE_ACTIVE
int cmd_dsp_noise_gate(const struct shell *shell, size_t argc, char **argv) {
    if (argc != 6) {
        shell_print(shell, "Usage: dsp_noise_gate <threshold> <gain_min> <gain_max> <attack> <release>");
        return -EINVAL;
    }

    safe_load_params params;

    params[0] = static_cast<uint32_t>(strtoul(argv[1], nullptr, 16)) | 0xC80U;
    params[1] = static_cast<uint32_t>(strtoul(argv[2], nullptr, 16)) | 0xD00U;
    params[2] = static_cast<uint32_t>(strtoul(argv[3], nullptr, 16));
    params[3] = static_cast<uint32_t>(strtoul(argv[4], nullptr, 16));
    params[4] =
        static_cast<uint32_t>(strtoul(argv[5], nullptr, 16)) | 0x80000000U;

    shell_print(shell, "Params:");
    for (int i = 0; i < FDSP_NUM_PARAMS; i++) {
        shell_print(shell, "  [%d] 0x%08X", i, params[i]);
    }

    dac.fdsp_safe_load(EXPANDER, params, false);

    shell_print(shell, "Noise gate parameters set.");
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(dsp_cmd,
        SHELL_COND_CMD(CONFIG_SHELL, noise_gate, NULL, "Set DSP noise gate parameters",
                cmd_dsp_noise_gate),
        SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(dsp, &dsp_cmd, "Set DSP parameters", NULL);
#endif
