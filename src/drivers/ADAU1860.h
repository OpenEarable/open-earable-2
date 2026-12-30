#ifndef _ADAU1860_H
#define _ADAU1860_H

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

//#include <Wire.h>
#include <TWIM.h>

#include "Lark_SDK/inc/adi_lark.h"

#define OUT_VOLUME_DEFAULT 0x80
#define MAX_VOLUME_REG_VAL 0xC0
#define MIN_VOLUME_REG_VAL 0x20
#define MAX_VOLUME_DB 24

//#define OUT_VOLUME_DEFAULT 0x40
//#define MAX_VOLUME_REG_VAL 0x80

#define EQ_PROG_MEM 0x4000A000
#define EQ_BANK_0   0x4000A200
#define EQ_BANK_1   0x4000A400

#define FDSP_NUM_BANKS 3

#define FDSP_PARAM_SIZE 0x100
#define FDSP_NUM_PARAMS 5

#define FDSP_PROG_MEM 0x40008000
#define FDSP_BANK(K,N)  (0x40008100 + K * FDSP_PARAM_SIZE * FDSP_NUM_PARAMS + N * FDSP_PARAM_SIZE)
#define FDSP_BANK_A(N)   FDSP_BANK(0,N)
#define FDSP_BANK_B(N)   FDSP_BANK(1,N)
#define FDSP_BANK_C(N)   FDSP_BANK(2,N)
#define FDSP_STATE    0x40009000

#define FDSP_USED_BANK_SIZE 5
#define NOISE_GATE_ACTIVE

typedef uint32_t safe_load_params[FDSP_NUM_PARAMS];

enum sl_address {
    BIQ_0 = 0,
# ifdef NOISE_GATE_ACTIVE
    EXPANDER = FDSP_USED_BANK_SIZE,
    VOLUME,
# else
    VOLUME = FDSP_USED_BANK_SIZE,
#endif
    MUTE,
    MIXER,
    LIMITER_MASTER,
};

/* One contiguous block of a HiFi 3z (TDSP) program. */
struct tdsp_segment {
    uint32_t addr;       /* Byte address in the memory map of the codec */
    const uint8_t *data;
    uint32_t len;        /* Multiple of 4 */
};

class ADAU1860 {
public:
    ADAU1860(TWIM * i2c);

    int begin();
    int end();
    int setup();
    int mute(bool active);
    int set_volume(uint8_t volume);

    int soft_reset(bool full_reset = false);

    uint8_t get_volume();

    // DMIC gain control
    int mic_gain_write(uint8_t channel, uint8_t gain);
    uint8_t mic_gain_read(uint8_t channel);

#if CONFIG_FDSP
    int fdsp_bank_select(uint8_t bank);
#endif

    /* Loads a program into the HiFi 3z (TDSP) and starts it. The firmware does
     * not use the HiFi 3z: nothing calls this, and begin() keeps it stopped.
     */
    int tdsp_boot(const struct tdsp_segment *segments, size_t num_segments,
                  uint32_t reset_vector);
    int tdsp_stop();
private:
    int init_codec();
    int setup_clock();

    int setup_EQ();
    int setup_FDSP();
    int setup_DAC();

    int fdsp_mute(bool active);
    int fdsp_set_volume(uint8_t volume);
    uint8_t fdsp_get_volume();

    int fdsp_safe_load(sl_address address, safe_load_params params, bool update_inactive = false);
    int fdsp_safe_load(sl_address address, int n, uint32_t param, bool update_inactive = false);

    const uint16_t address = DT_REG_ADDR(DT_NODELABEL(adau1860));

    const struct gpio_dt_spec dac_enable_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(adau1860), enable_gpios);

    adi_lark_device_t device = {};

    TWIM *_i2c;

    bool _active = false;

    uint8_t _active_bank = 0;

    //const struct gpio_dt_spec pg_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(bq25120a), pg_gpios);

    friend int cmd_dsp_noise_gate(const struct shell *shell, size_t argc, char **argv);

    friend int32_t adau_read(void* user_data, uint8_t *rd_buf, uint32_t rd_len, uint8_t *wr_buf, uint32_t wr_len);
    friend int32_t adau_write(void* user_data, uint8_t *wr_buf, uint32_t len);
};

extern ADAU1860 dac;

#endif
