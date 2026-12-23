/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/fatal.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/drivers/gpio.h>

#if defined(CONFIG_BOARD_OPENEARABLE_V2_NRF5340_CPUAPP)
#include <hal/nrf_gpio.h>
#include <soc.h>
#endif

/* Print everything from the error handler */
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(error_handler, CONFIG_ERROR_HANDLER_LOG_LEVEL);

#if (defined(CONFIG_BOARD_NRF5340_AUDIO_DK_NRF5340_CPUAPP) && (CONFIG_DEBUG))
/* nRF5340 Audio DK center RGB LED */
static const struct gpio_dt_spec center_led_r = GPIO_DT_SPEC_GET(DT_NODELABEL(rgb1_red), gpios);
static const struct gpio_dt_spec center_led_g = GPIO_DT_SPEC_GET(DT_NODELABEL(rgb1_green), gpios);
static const struct gpio_dt_spec center_led_b = GPIO_DT_SPEC_GET(DT_NODELABEL(rgb1_blue), gpios);
#endif /* (defined(CONFIG_BOARD_NRF5340_AUDIO_DK_NRF5340_CPUAPP) && (CONFIG_DEBUG)) */

void error_handler(unsigned int reason, const struct arch_esf *esf)
{
	ARG_UNUSED(esf);
#if defined(CONFIG_BOARD_OPENEARABLE_V2_NRF5340_CPUAPP)
	const uint32_t cd = NRF_DT_GPIOS_TO_PSEL(DT_NODELABEL(bq25120a), cd_gpios);
	const uint32_t led = NRF_DT_GPIOS_TO_PSEL(DT_NODELABEL(led_error), gpios);
	const uint32_t button = NRF_DT_GPIOS_TO_PSEL(DT_ALIAS(sw0), gpios);

	/* A fault can precede driver initialization or interrupt a bus transaction.
	 * Hold CD high while charging supervision and the precharge timer are stopped.
	 */
	irq_lock();
	nrf_gpio_pin_set(cd);
	nrf_gpio_cfg_output(cd);
	nrf_gpio_pin_set(led);
	nrf_gpio_cfg_output(led);
	nrf_gpio_cfg_input(button, NRF_GPIO_PIN_PULLDOWN);
	LOG_ERR("System error %u. Press the button to restart.", reason);
	LOG_PANIC();

	/* A button held through the fault must not cause a reboot loop. */
	while (nrf_gpio_pin_read(button)) {
		k_busy_wait(10000);
	}
	while (!nrf_gpio_pin_read(button)) {
		k_busy_wait(10000);
	}
	sys_reboot(SYS_REBOOT_COLD);
#elif defined(CONFIG_BOARD_NRF5340_AUDIO_DK_NRF5340_CPUAPP) && CONFIG_DEBUG
	LOG_ERR("Caught system error -- reason %d. Entering infinite loop", reason);
	LOG_PANIC();
	(void)gpio_pin_configure_dt(&center_led_r, GPIO_OUTPUT_ACTIVE);
	(void)gpio_pin_configure_dt(&center_led_g, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&center_led_b, GPIO_OUTPUT_INACTIVE);

	irq_lock();
	while (1) {
		__asm__ volatile("nop");
	}
#else
	LOG_ERR("Caught system error -- reason %d. Cold rebooting.", reason);
#if (CONFIG_LOG)
	LOG_PANIC();
#endif /* (CONFIG_LOG) */
	sys_reboot(SYS_REBOOT_COLD);
#endif
	CODE_UNREACHABLE;
}

void bt_ctlr_assert_handle(char *c, int code)
{
	LOG_ERR("BT controller assert: %s, code: 0x%x", c, code);
	error_handler(code, NULL);
}

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	error_handler(reason, esf);
}

void assert_post_action(const char *file, unsigned int line)
{
	LOG_ERR("Assert post action: file: %s, line %d", file, line);
	error_handler(0, NULL);
}
