/*
 * Copyright (c) 2025 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nuvoton_nct_watchdog

/**
 * @file
 * @brief Nuvoton NCT watchdog modules driver
 *
 * This file contains the drivers of NCT Watchdog module that generates the
 * clocks and interrupts (T0 Timer) used for its callback functions in the
 * system. It also provides watchdog reset signal generation in response to a
 * failure detection. Please refer the block diagram for more detail.
 *
 *            +---------------------+    +-----------------+
 *  LFCLK --->| T0 Prescale Counter |-+->| 16-Bit T0 Timer |--------> T0 Timer
 * (32kHz)    |     (TWCP 1:32)     | |  |     (TWDT0)     |           Event
 *            +---------------------+ |  +-----------------+
 *  +---------------------------------+
 *  |  T0IN = 1024 Hz
 *  |    +-------------------+    +-----------------+
 *  +--->| Watchdog Prescale |--->| 8-Bit Watchdog  |-----> Watchdog Event/Reset
 *       |    (WDCP 1:128)   |    | Counter (WDCNT) |       after n clocks
 *       +-------------------+    +-----------------+
 *         watchdog tick = 128 / 1024 Hz = 125 ms
 *
 * The watchdog event always generates a Watchdog reset (Core Domain reset).
 * The hardware has no interrupt-only or CPU-core-only reset mode, so only
 * WDT_FLAG_RESET_SOC is supported.
 */

#include "soc_miwu.h"

#include <assert.h>

#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <soc.h>
#include "soc_dbg.h"
LOG_MODULE_REGISTER(wdt_nct, CONFIG_WDT_LOG_LEVEL);

/* Watchdog operating frequency is fixed to LFCLK (32.768) kHz */
#define NCT_WDT_CLK 32768

/* Prescalers programmed in wdt_nct_init(): TWCP = 2^5, WDCP = 2^7 */
#define NCT_WDT_TWCP_DIV 32UL
#define NCT_WDT_WDCP_DIV 128UL

/* Watchdog tick: 32 * 128 / 32768 Hz = 125 ms (exact) */
#define NCT_WDT_TICK_MS (NCT_WDT_TWCP_DIV * NCT_WDT_WDCP_DIV * 1000UL / NCT_WDT_CLK)

/* WDCNT is an 8-bit preset register; 00h is invalid. */
#define NCT_WDT_WDCNT_MAX 0xffUL

/*
 * The watchdog prescaler is free running, so the first watchdog tick after a
 * touch can occur anywhere between 0 and one tick later. One extra tick is
 * added to WDCNT so that the reset never occurs earlier than requested.
 */
#define NCT_WDT_PHASE_CYCLES 1UL

/*
 * WDCNT = ceil(timeout / tick) + CONFIG_WDT_NCT_DELAY_CYCLES + phase cycle.
 * Maximum timeout so that WDCNT still fits in 8 bits:
 * (255 - DELAY_CYCLES - 1) * 125 ms (31625 ms with DELAY_CYCLES = 1).
 */
#define NCT_WDT_MAX_TIMEOUT_MS                                                 \
	((NCT_WDT_WDCNT_MAX - CONFIG_WDT_NCT_DELAY_CYCLES - NCT_WDT_PHASE_CYCLES) * \
	 NCT_WDT_TICK_MS)

BUILD_ASSERT(NCT_WDT_TICK_MS * NCT_WDT_CLK ==
	     NCT_WDT_TWCP_DIV * NCT_WDT_WDCP_DIV * 1000UL,
	     "Watchdog tick is not an integer number of milliseconds");
BUILD_ASSERT(CONFIG_WDT_NCT_DELAY_CYCLES + NCT_WDT_PHASE_CYCLES < NCT_WDT_WDCNT_MAX,
	     "CONFIG_WDT_NCT_DELAY_CYCLES too large");

/*
 * The first byte of the stop sequence may only be written after three
 * watchdog clock cycles following the last touch are complete.
 * 3 * 125 ms = 375 ms, plus 1 ms to cover k_uptime_get() granularity.
 */
#define NCT_WDT_STOP_WAIT_MS (3UL * NCT_WDT_TICK_MS + 1UL)

/* Timeout for reloading and restarting Timer 0. (Unit:ms) */
#define NCT_T0CSR_RST_TIMEOUT 2

/* Timeout for stopping watchdog. (Unit:ms) */
#define NCT_WATCHDOG_STOP_TIMEOUT 1

/* Device config */
struct wdt_nct_config {
	/* wdt controller base address */
	uintptr_t base;
	/* t0 timer wake-up input source configuration */
	const struct nct_wui t0out;
};

/* Driver data */
struct wdt_nct_data {
	/* Timestamp of touching watchdog last time */
	int64_t last_watchdog_touch;
	/* Timeout callback used to handle watchdog event */
	wdt_callback_t cb;
	/* Watchdog feed timeout in milliseconds */
	uint32_t timeout;
	/* Indicate whether a watchdog timeout is installed */
	bool timeout_installed;
};

struct miwu_callback miwu_cb;

/* Driver convenience defines */
#define HAL_INSTANCE(dev) ((struct twd_reg *)((const struct wdt_nct_config *)(dev)->config)->base)

/* WDT local inline functions */
static inline int wdt_t0out_reload(const struct device *dev)
{
	struct twd_reg *const inst = HAL_INSTANCE(dev);
	uint64_t st;

	/* Reload and restart T0 timer */
	inst->T0CSR = (inst->T0CSR & ~BIT(NCT_T0CSR_WDRST_STS)) |
		      BIT(NCT_T0CSR_RST);
	/* Wait for timer is loaded and restart */
	st = k_uptime_get();
	while (IS_BIT_SET(inst->T0CSR, NCT_T0CSR_RST)) {
		if (k_uptime_get() - st > NCT_T0CSR_RST_TIMEOUT) {
			/* RST bit is still set? */
			if (IS_BIT_SET(inst->T0CSR, NCT_T0CSR_RST)) {
				LOG_ERR("Timeout: reload T0 timer!");
				return -ETIMEDOUT;
			}
		}
	}

	return 0;
}

static inline int wdt_wait_stopped(const struct device *dev)
{
	struct twd_reg *const inst = HAL_INSTANCE(dev);
	uint64_t st;

	st = k_uptime_get();
	/* If watchdog is still running? */
	while (IS_BIT_SET(inst->T0CSR, NCT_T0CSR_WD_RUN)) {
		if (k_uptime_get() - st > NCT_WATCHDOG_STOP_TIMEOUT) {
			/* WD_RUN bit is still set? */
			if (IS_BIT_SET(inst->T0CSR, NCT_T0CSR_WD_RUN)) {
				LOG_ERR("Timeout: stop watchdog timer!");
				return -ETIMEDOUT;
			}
		}
	}

	return 0;
}

/* WDT local functions */
static void wdt_t0out_isr(const struct device *dev, struct nct_wui *wui)
{
	struct wdt_nct_data *const data = dev->data;
	ARG_UNUSED(wui);

	LOG_DBG("WDT reset will issue after %d delay cycle! WUI(%d %d %d)",
		CONFIG_WDT_NCT_DELAY_CYCLES, wui->table, wui->group, wui->bit);

	/* Handle watchdog event here. */
	if (data->cb) {
		data->cb(dev, 0);
	}
}

static void wdt_config_t0out_interrupt(const struct device *dev)
{
	struct twd_reg *const inst = HAL_INSTANCE(dev);
	const struct wdt_nct_config *const config = dev->config;

	/* Enable t0out without clearing WDRST_STS (write-1-to-clear) */
	inst->T0CSR = (inst->T0CSR & ~BIT(NCT_T0CSR_WDRST_STS)) |
		      BIT(NCT_T0CSR_T0EN);

	/* Initialize a miwu device input and its callback function */
	nct_miwu_init_dev_callback(&miwu_cb, &config->t0out, wdt_t0out_isr,
			dev);
	nct_miwu_manage_callback(&miwu_cb, true);

	/*
	 * Configure the T0 wake-up event triggered from a rising edge
	 * on T0OUT signal.
	 */
	nct_miwu_interrupt_configure(&config->t0out,
			NCT_MIWU_MODE_EDGE, NCT_MIWU_TRIG_HIGH);
}

/* WDT api functions */
static int wdt_nct_install_timeout(const struct device *dev,
				   const struct wdt_timeout_cfg *cfg)
{
	struct wdt_nct_data *const data = dev->data;
	struct twd_reg *const inst = HAL_INSTANCE(dev);

	/* If watchdog is already running */
	if (IS_BIT_SET(inst->T0CSR, NCT_T0CSR_WD_RUN)) {
		return -EBUSY;
	}

	/*
	 * The watchdog event always generates a Watchdog (Core Domain) reset.
	 * Reset-none and CPU-core-only reset are not supported by hardware.
	 */
	if (cfg->flags != WDT_FLAG_RESET_SOC) {
		data->timeout_installed = false;
		return -ENOTSUP;
	}

	/* No window watchdog support */
	if (cfg->window.min != 0) {
		data->timeout_installed = false;
		return -EINVAL;
	}

	/*
	 * WDCNT is 8 bits and one watchdog tick is 125 ms. Including delay
	 * cycles and phase compensation, the allowed range is
	 * 1 .. NCT_WDT_MAX_TIMEOUT_MS. Out-of-range values are rejected,
	 * never clamped.
	 */
	if (cfg->window.max > NCT_WDT_MAX_TIMEOUT_MS || cfg->window.max == 0) {
		data->timeout_installed = false;
		return -EINVAL;
	}

	/* Save watchdog timeout */
	data->timeout = cfg->window.max;

	/* Install user timeout isr */
	data->cb = cfg->callback;
	data->timeout_installed = true;

	return 0;
}

static int wdt_nct_setup(const struct device *dev, uint8_t options)
{
	struct twd_reg *const inst = HAL_INSTANCE(dev);
	const struct wdt_nct_config *const config = dev->config;
	struct wdt_nct_data *const data = dev->data;
	uint32_t wdcnt;
	int rv;

	if (!data->timeout_installed) {
		LOG_ERR("No valid WDT timeout installed");
		return -EINVAL;
	}

	if (IS_BIT_SET(inst->T0CSR, NCT_T0CSR_WD_RUN)) {
		LOG_ERR("WDT timer is busy");
		return -EBUSY;
	}

	if ((options & WDT_OPT_PAUSE_IN_SLEEP) != 0) {
		LOG_ERR("WDT_OPT_PAUSE_IN_SLEEP is not supported");
		return -ENOTSUP;
	}

	/* Disable irq of t0-out expired event before reprogramming */
	nct_miwu_irq_disable(&config->t0out);

	/* Stall the WDT counter when halted by debugger */
	if ((options & WDT_OPT_PAUSE_HALTED_BY_DBG) != 0) {
		nct_dbg_freeze_enable(true);
	} else {
		nct_dbg_freeze_enable(false);
	}

	/*
	 * One clock period of T0 timer is 32/32.768 KHz = 0.976 ms.
	 * Then the counter value is timeout/0.976 - 1.
	 */

	inst->TWDT0 = MAX(DIV_ROUND_UP(data->timeout * NCT_WDT_CLK,
				NCT_WDT_TWCP_DIV * 1000) - 1, 1);

	/*
	 * Configure 8-bit watchdog counter. Round the timeout up to whole
	 * 125 ms ticks, then add the delay cycles (window for the T0OUT
	 * pre-warning callback) and one phase-compensation tick. The range is
	 * already validated in install_timeout, so no clamping is needed.
	 */
	wdcnt = DIV_ROUND_UP(data->timeout, NCT_WDT_TICK_MS) +
		CONFIG_WDT_NCT_DELAY_CYCLES + NCT_WDT_PHASE_CYCLES;
	__ASSERT_NO_MSG(wdcnt <= NCT_WDT_WDCNT_MAX);

	/* Writing WDCNT starts (touches) the watchdog */
	inst->WDCNT = (uint8_t)wdcnt;
	data->last_watchdog_touch = k_uptime_get();

	LOG_DBG("WDT setup: TWDT0, WDCNT are %d, %d", inst->TWDT0, inst->WDCNT);

	/* Reload and restart T0 timer */
	rv = wdt_t0out_reload(dev);

	/* Configure t0 timer interrupt and its isr. */
	wdt_config_t0out_interrupt(dev);

	/* Enable irq of t0-out expired event */
	nct_miwu_irq_enable(&config->t0out);

	return rv;
}

static int wdt_nct_disable(const struct device *dev)
{
	const struct wdt_nct_config *const config = dev->config;
	struct wdt_nct_data *const data = dev->data;
	struct twd_reg *const inst = HAL_INSTANCE(dev);

	/*
	 * Ensure we have waited at least 3 watchdog ticks (3 * 125 ms) since
	 * the last touch (setup or feed) before stopping watchdog
	 */
	while (k_uptime_get() - data->last_watchdog_touch < NCT_WDT_STOP_WAIT_MS) {
		continue;
	}

	/*
	 * Stop and unlock watchdog by writing 87h, 61h and 63h
	 * sequence bytes to WDSDM register
	 */
	inst->WDSDM = 0x87;
	inst->WDSDM = 0x61;
	inst->WDSDM = 0x63;

	/* Disable irq of t0-out expired event and mark it uninstalled */
	nct_miwu_irq_disable(&config->t0out);
	data->timeout_installed = false;

	/* Wait until watchdog is stopped. */
	return wdt_wait_stopped(dev);
}

static int wdt_nct_feed(const struct device *dev, int channel_id)
{
	struct wdt_nct_data *const data = dev->data;
	struct twd_reg *const inst = HAL_INSTANCE(dev);

	/* A feed starts a stopped watchdog using the previous WDCNT value. */
	if (channel_id != 0 || !data->timeout_installed ||
	    !IS_BIT_SET(inst->T0CSR, NCT_T0CSR_WD_RUN)) {
		return -EINVAL;
	}

	/* Feed watchdog by writing 5Ch to WDSDM */
	inst->WDSDM = 0x5C;
	data->last_watchdog_touch = k_uptime_get();

	/* Reload and restart T0 timer */
	return wdt_t0out_reload(dev);
}

/* WDT driver registration */
static DEVICE_API(wdt, wdt_nct_driver_api) = {
	.setup = wdt_nct_setup,
	.disable = wdt_nct_disable,
	.install_timeout = wdt_nct_install_timeout,
	.feed = wdt_nct_feed,
};

static int wdt_nct_init(const struct device *dev)
{
	struct twd_reg *const inst = HAL_INSTANCE(dev);

	/*
	 * TWCFG (Timer Watchdog Configuration) setting
	 * [7:6]- Reserved = 0
	 * [5]  - WDSDME   = 1: Feed watchdog by writing 5Ch to WDSDM
	 * [4]  - WDCT0I   = 1: Select T0IN as watchdog prescaler clock
	 * [3]  - LWDCNT   = 0: Don't lock WDCNT register
	 * [2]  - LTWDT0   = 0: Don't lock TWDT0 register
	 * [1]  - LTWCP    = 0: Don't lock TWCP register
	 * [0]  - LTWCFG   = 0: Don't lock TWCFG register
	 */
	inst->TWCFG = BIT(NCT_TWCFG_WDSDME) | BIT(NCT_TWCFG_WDCT0I);

	/* Disable early touch functionality */
	inst->T0CSR = (inst->T0CSR & ~BIT(NCT_T0CSR_WDRST_STS)) |
		      BIT(NCT_T0CSR_TESDIS);
	/*
	 * Plan clock frequency of T0 timer and watchdog timer as below:
	 * - T0 Timer freq is LFCLK/32 Hz (T0IN = 1024 Hz)
	 * - Watchdog freq is T0IN/128 Hz (ie. LFCLK/4096 = 8 Hz, 125 ms tick)
	 */
	inst->TWCP = 0x05; /* Prescaler is 32 in T0 Timer */
	inst->WDCP = 0x07; /* Prescaler is 128 in Watchdog Timer */

	return 0;
}

static const struct wdt_nct_config wdt_nct_cfg_0 = {
	.base = DT_INST_REG_ADDR(0),
	.t0out = NCT_DT_WUI_ITEM_BY_NAME(0, t0_out)
};

static struct wdt_nct_data wdt_nct_data_0;

DEVICE_DT_INST_DEFINE(0, wdt_nct_init, NULL,
			&wdt_nct_data_0, &wdt_nct_cfg_0,
			PRE_KERNEL_1,
			CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,
			&wdt_nct_driver_api);
