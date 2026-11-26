/*
 * Copyright (c) 2025 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nuvoton_nct_i2c

#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/dt-bindings/i2c/i2c.h>
#include <soc.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(i2c_nct, LOG_LEVEL_ERR);

/* Configure TX and RX buffer size for I2C DMA
 * This setting applies to all (12c1a, 12c1b, 12c2a ...)
 */
#define CONFIG_I2C_MAX_TX_SIZE 256
#define CONFIG_I2C_MAX_RX_SIZE 256

/* Default maximum time we allow for an I2C transfer (unit:ms) */
#define I2C_TRANS_TIMEOUT K_MSEC(500)

/* Default max waiting time for i2c ready (unit:ms) */
#define I2C_WAITING_TIME K_MSEC(1000)

/* Hardware Timeout configuration (unit:ms) */
#define CONFIG_CONTROLLER_HW_TIMEOUT_EN 'N'
#define CONFIG_CONTROLLER_HW_TIMEOUT_CLK_LOW_TIME 25
#define CONFIG_CONTROLLER_HW_TIMEOUT_CLK_CYCLE_TIME 50

/* when using Quick command (SMBUS), do not enable target timeout */
#define CONFIG_TARGET_HW_TIMEOUT_EN 'N'
#define CONFIG_TARGET_HW_TIMEOUT_CLK_LOW_TIME 25
#define CONFIG_TARGET_HW_TIMEOUT_CLK_CYCLE_TIME 50

/* Data abort timeout */
#define ABORT_TIMEOUT 10000

/* Bus recovery: polling interval and limits (unit: us) */
#define I2C_RECOVER_BUS_DELAY_US 5
#define I2C_RECOVER_SCL_TIMEOUT_US 1000
#define I2C_RECOVER_STEP_TIMEOUT_US 2000
/* Bus recovery: max SCL cycles to release SDA, max START attempts */
#define I2C_RECOVER_SCL_CYCLES 9
#define I2C_RECOVER_START_RETRY 9
/* Bus recovery: address byte sent after START, reserved address 0x7F (write) */
#define I2C_RECOVER_ADDR_BYTE (0x7F << 1)

/* I2C operation state */
enum i2c_nct_oper_state {
	I2C_NCT_OPER_STA_IDLE,
	I2C_NCT_OPER_STA_START,
	I2C_NCT_OPER_STA_WRITE,
	I2C_NCT_OPER_STA_READ,
	I2C_NCT_OPER_STA_QUICK,
};

/* Device configuration */
struct i2c_nct_config {
	uintptr_t base;				/* i2c controller base address */
	uint32_t clk_cfg;			/* clock configuration */
	uint32_t default_bitrate;
	uint8_t irq;				/* i2c controller irq */
	const struct pinctrl_dev_config *pcfg;  /* pinmux configuration */
};

/*rx_buf and tx_buf address must 4-align for DMA */
#pragma pack(4)
struct i2c_nct_data {
	struct k_sem lock_sem;  /* mutex of i2c controller */
	struct k_sem sync_sem;  /* semaphore used for synchronization */
	enum i2c_nct_oper_state ctrl_oper_state;
	enum i2c_nct_oper_state target_oper_state;
	uint32_t bitrate;
	uint32_t source_clk;
	uint16_t rx_cnt;
	uint16_t tx_cnt;
	uint8_t dev_addr; /* device address (8 bits) */
	uint8_t rx_buf[CONFIG_I2C_MAX_TX_SIZE];
	uint8_t tx_buf[CONFIG_I2C_MAX_RX_SIZE];
	uint8_t *rx_msg_buf;
	int err_code;
	struct i2c_target_config *target_cfg;
};
#pragma pack()

/* Driver convenience defines */
#define I2C_INSTANCE(dev) ((struct i2c_reg *)((const struct i2c_nct_config *)(dev)->config)->base)


/* This macro should be set only when in Controller mode or when requesting Controller mode.
 * Set START bit to CTL1 register of I2C module, but exclude STOP bit, ACK bit.
 */
static inline void i2c_nct_start(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->SMBnCTL1 = (inst->SMBnCTL1 & ~0x13) | BIT(NCT_SMBnCTL1_START);
}

static inline void i2c_nct_stop(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	(inst)->SMBnCTL1 = ((inst)->SMBnCTL1 & ~0x13) | BIT(NCT_SMBnCTL1_STOP);
}

static inline void i2c_nct_enable_stall(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->SMBnCTL1 = (inst->SMBnCTL1 & ~0x13) | BIT(NCT_SMBnCTL1_STASTRE);
}

static inline void i2c_nct_disable_stall(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->SMBnCTL1 = inst->SMBnCTL1 & ~(0x13 | BIT(NCT_SMBnCTL1_STASTRE));
}

static inline void i2c_nct_nack(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->SMBnCTL1 = (inst->SMBnCTL1 & ~0x13) | BIT(NCT_SMBnCTL1_ACK);
}

static void i2c_nct_start_DMA(const struct device *dev,
				  uint32_t addr, uint16_t len)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	/* address */
	inst->DMA_ADDR1 = (uint8_t)((addr) >> 0);
	inst->DMA_ADDR2 = (uint8_t)((addr) >> 8);
	inst->DMA_ADDR3 = (uint8_t)((addr) >> 16);
	inst->DMA_ADDR4 = (uint8_t)((addr) >> 24);

	/* length */
	inst->DATA_LEN1 = (uint8_t)((len) >> 0);
	inst->DATA_LEN2 = (uint8_t)((len) >> 8);

	/* clear interrupt bit */
	inst->DMA_CTRL = BIT(NCT_DMA_CTRL_DMA_INT_CLR);

	/* Set DMA enable */
	inst->DMA_CTRL = BIT(NCT_DMA_CTRL_DMA_EN);
}

/* return Negative Acknowledge when DMA received last byte. */
static void i2c_nct_DMA_lastbyte(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->DMA_CTRL = (inst->DMA_CTRL & ~BIT(NCT_DMA_CTRL_DMA_INT_CLR)) |
			 BIT(NCT_DMA_CTRL_LAST_PEC);
}

void Set_Cumulative_ClockLow_Timeout(const struct device *dev, uint8_t interval_ms)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_nct_data *const data = dev->data;
	uint8_t div;

	div = data->source_clk / 1000 / 1000;
	div = div - 1;
	if ((div < 0x03) || (div > 0x3F)) {
		return;
	}
	inst->SMBnCTL2 |= BIT(NCT_SMBnCTL2_ENABLE);
	inst->TIMEOUT_EN = (div << NCT_TIMEOUT_EN_TO_CKDIV);
	inst->TIMEOUT_ST |= BIT(NCT_TIMEOUT_ST_T_OUTST1_EN);
	inst->TIMEOUT_ST = BIT(NCT_TIMEOUT_ST_T_OUTST1);
	inst->TIMEOUT_CTL2 = interval_ms;
}

void Set_Cumulative_ClockCycle_Timeout(const struct device *dev, uint8_t interval_ms)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_nct_data *const data = dev->data;
	uint8_t div;

	div = data->source_clk / 1000 / 1000;
	div = div - 1;
	if ((div < 0x03) || (div > 0x3F)) {
		return;
	}
	inst->SMBnCTL2 |= BIT(NCT_SMBnCTL2_ENABLE);
	inst->TIMEOUT_EN = (div << NCT_TIMEOUT_EN_TO_CKDIV);
	inst->TIMEOUT_ST |= BIT(NCT_TIMEOUT_ST_T_OUTST2_EN);
	inst->TIMEOUT_ST = BIT(NCT_TIMEOUT_ST_T_OUTST2);
	inst->TIMEOUT_CTL1 = interval_ms;
}

static void i2c_nct_reset_module(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_nct_data *const data = dev->data;
	uint32_t ctl1_tmp;
	uint32_t timeout_en_tmp;

	ctl1_tmp = inst->SMBnCTL1;
	timeout_en_tmp = inst->TIMEOUT_EN;

	/* Disable and then Enable I2C module */
	inst->SMBnCTL2 &= ~BIT(NCT_SMBnCTL2_ENABLE);
	inst->SMBnCTL2 |= BIT(NCT_SMBnCTL2_ENABLE);

	inst->SMBnCTL1 = (ctl1_tmp & (BIT(NCT_SMBnCTL1_INTEN) | BIT(NCT_SMBnCTL1_EOBINTE) |
				      BIT(NCT_SMBnCTL1_GCMEN) | BIT(NCT_SMBnCTL1_NMINTE)));
	inst->TIMEOUT_EN = timeout_en_tmp;

	data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;
}

static void i2c_nct_abort_data(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	uint16_t timeout = ABORT_TIMEOUT;

	/* Generate a STOP condition */
	i2c_nct_stop(dev);

	/* Clear NEGACK, STASTR and BER bits */
	inst->SMBnST = (BIT(NCT_SMBnST_STASTR) |
			BIT(NCT_SMBnST_NEGACK) |
			BIT(NCT_SMBnST_BER));

	/* Wait till STOP condition is generated */
	while (--timeout) {
		if ((inst->SMBnCTL1 & BIT(NCT_SMBnCTL1_STOP)) == 0x00) {
			break;
		}
	}

	/* Clear BB (BUS BUSY) bit */
	inst->SMBnCST = BIT(NCT_SMBnCST_BB);
}

static uint16_t i2c_nct_get_DMA_cnt(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	return (uint16_t)(((uint16_t)(inst->DATA_CNT1) << 8) + (uint16_t)(inst->DATA_CNT2));
}

static void i2c_nct_set_baudrate(const struct device *dev, uint32_t bus_freq)
{
	uint32_t reg_tmp;
	const struct i2c_nct_config *const config = dev->config;
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	const struct device *const clk_dev = DEVICE_DT_GET(DT_NODELABEL(pcc));
	struct i2c_nct_data *const data = dev->data;

	if (clock_control_get_rate(clk_dev, (clock_control_subsys_t)config->clk_cfg,
				   &data->source_clk) != 0) {
		LOG_ERR("Get %s clock source.", dev->name);
	}

	LOG_DBG("i2c clock source: %d", data->source_clk);

	reg_tmp = (data->source_clk) / (bus_freq * 4);

	if (bus_freq < 400000) {
		if (reg_tmp < 8) {
			reg_tmp = 8;
		} else if (reg_tmp > 511) {
			reg_tmp = 511;
		}

		/* Disable fast mode and fast mode plus */
		inst->SMBnCTL3 &= ~BIT(NCT_SMBnCTL3_400K_MODE);
		SET_FIELD(inst->SMBnCTL2, NCT_SMBnCTL2_SCLFRQ60_FIELD, reg_tmp & 0x7f);
		SET_FIELD(inst->SMBnCTL3, NCT_SMBnCTL3_SCLFRQ87_FIELD, reg_tmp >> 7);

		/* Set HLDT (48MHz, HLDT = 17, Hold Time = 360ns) */
		if (data->source_clk >= 40000000) {
			inst->SMBnCTL4 = 17;
		} else if (data->source_clk >= 20000000) {
			inst->SMBnCTL4 = 9;
		} else {
			inst->SMBnCTL4 = 7;
		}
	} else {
		if (reg_tmp < 5) {
			reg_tmp = 5;
		} else if (reg_tmp > 255) {
			reg_tmp = 255;
		}

		/* Enable fast mode and fast mode plus */
		inst->SMBnCTL3 |= BIT(NCT_SMBnCTL3_400K_MODE);
		SET_FIELD(inst->SMBnCTL2, NCT_SMBnCTL2_SCLFRQ60_FIELD, 0);
		SET_FIELD(inst->SMBnCTL3, NCT_SMBnCTL3_SCLFRQ87_FIELD, 0);
		inst->SMBnSCLHT = reg_tmp - 3;
		inst->SMBnSCLLT = reg_tmp - 1;

		/* Set HLDT (48MHz, HLDT = 17, Hold Time = 360ns) */
		if (data->source_clk >= 40000000) {
			inst->SMBnCTL4 = 17;
		} else if (data->source_clk >= 20000000) {
			inst->SMBnCTL4 = 9;
		} else {
			inst->SMBnCTL4 = 7;
		}
	}
}

static void i2c_nct_notify(const struct device *dev, int error)
{
#if (CONFIG_CONTROLLER_HW_TIMEOUT_EN == 'Y')
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
#endif
	struct i2c_nct_data *const data = dev->data;

#if (CONFIG_CONTROLLER_HW_TIMEOUT_EN == 'Y')
	/* Disable HW Timeout */
	inst->TIMEOUT_EN &= ~BIT(NCT_TIMEOUT_EN_TIMEOUT_EN);
#endif

	data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;
	data->err_code = error;

	k_sem_give(&data->sync_sem);
}

static int i2c_nct_wait_completion(const struct device *dev)
{
	struct i2c_nct_data *const data = dev->data;
	int ret;

	ret = k_sem_take(&data->sync_sem, I2C_TRANS_TIMEOUT);
	if (ret != 0) {
		i2c_nct_reset_module(dev);
		data->err_code = -ETIMEDOUT;
	}

	return data->err_code;
}

/* NPCX specific I2C controller functions */
static int i2c_nct_mutex_lock(const struct device *dev, k_timeout_t timeout)
{
	struct i2c_nct_data *const data = dev->data;

	return k_sem_take(&data->lock_sem, timeout);
}

static void i2c_nct_mutex_unlock(const struct device *dev)
{
	struct i2c_nct_data *const data = dev->data;

	k_sem_give(&data->lock_sem);
}

static void i2c_nct_ctrl_isr(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_nct_data *const data = dev->data;

	/* --------------------------------------------- */
	/* Timeout occurred                              */
	/* --------------------------------------------- */
#if (CONFIG_CONTROLLER_HW_TIMEOUT_EN == 'Y')
	if (inst->TIMEOUT_ST & BIT(NCT_TIMEOUT_ST_T_OUTST1)) {
		/* clear timeout flag */
		inst->TIMEOUT_ST = BIT(NCT_TIMEOUT_ST_T_OUTST1);
		i2c_nct_reset_module(dev);
		i2c_nct_notify(dev, -ETIMEDOUT);
	}
	if (inst->TIMEOUT_ST & BIT(NCT_TIMEOUT_ST_T_OUTST2)) {
		/* clear timeout flag */
		inst->TIMEOUT_ST = BIT(NCT_TIMEOUT_ST_T_OUTST2);
		i2c_nct_reset_module(dev);
		i2c_nct_notify(dev, -ETIMEDOUT);
	}
#endif

	/* --------------------------------------------- */
	/* NACK occurred                                 */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_NEGACK)) {
		i2c_nct_abort_data(dev);
		/* Clear DMA flag */
		inst->DMA_CTRL = BIT(NCT_DMA_CTRL_DMA_INT_CLR);
		data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;
		i2c_nct_notify(dev, -ENXIO);
	}

	/* --------------------------------------------- */
	/* BUS ERROR occurred                            */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_BER)) {
		i2c_nct_abort_data(dev);
		data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;
		i2c_nct_reset_module(dev);
		i2c_nct_notify(dev, -EAGAIN);
	}

	/* --------------------------------------------- */
	/* SDA status is set - transmit or receive       */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_SDAST)) {
		if (data->ctrl_oper_state == I2C_NCT_OPER_STA_START) {
			if (data->tx_cnt == 0 && data->rx_cnt == 0) {
				/* Quick command (SMBUS protocol) */
				data->ctrl_oper_state = I2C_NCT_OPER_STA_QUICK;
				i2c_nct_enable_stall(dev);
				/* quick read or quick write is determined by address */
				inst->SMBnSDA = data->dev_addr;
			} else if (data->tx_cnt == 0 && data->rx_cnt > 0) {
				/* receive mode */
				data->ctrl_oper_state = I2C_NCT_OPER_STA_READ;
				i2c_nct_enable_stall(dev);
				/* send read address */
				inst->SMBnSDA = data->dev_addr | 0x1;
			} else if (data->tx_cnt > 0) {
				/* transmit mode */
				data->ctrl_oper_state = I2C_NCT_OPER_STA_WRITE;
				/* send write address */
				inst->SMBnSDA = data->dev_addr & 0xFE;
			}
		} else if (data->ctrl_oper_state == I2C_NCT_OPER_STA_WRITE) {
			/* Set DMA register to send data */
			i2c_nct_start_DMA(dev, (uint32_t)data->tx_buf, data->tx_cnt);
		} else {
			/* Error */
		}
	}

	/* --------------------------------------------- */
	/* stall occurred                                */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_STASTR)) {
		if (data->ctrl_oper_state == I2C_NCT_OPER_STA_READ) {
			/* Set DMA register to read data */
			i2c_nct_DMA_lastbyte(dev);
			i2c_nct_start_DMA(dev, (uint32_t)data->rx_buf, data->rx_cnt);
		} else if (data->ctrl_oper_state == I2C_NCT_OPER_STA_QUICK) {
			i2c_nct_stop(dev);
			data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;
			i2c_nct_notify(dev, 0);
		} else {
			/* error */
		}

		i2c_nct_disable_stall(dev);
		/* clear STASTR flag */
		inst->SMBnST = BIT(NCT_SMBnST_STASTR);
	}

	/* --------------------------------------------- */
	/* DMA IRQ occurred                              */
	/* --------------------------------------------- */
	if (inst->DMA_CTRL & BIT(NCT_DMA_CTRL_DMA_IRQ)) {
		if (data->ctrl_oper_state == I2C_NCT_OPER_STA_WRITE) {
			/* Transmit mode */
			if (data->rx_cnt == 0) {
				/* no need to receive data */
				i2c_nct_stop(dev);
				data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;
				i2c_nct_notify(dev, 0);
			} else {
				data->ctrl_oper_state = I2C_NCT_OPER_STA_READ;
				i2c_nct_enable_stall(dev);
				i2c_nct_start(dev);
				inst->SMBnSDA = (data->dev_addr | 0x1);
			}
		} else {
			/* received mode */
			i2c_nct_stop(dev);
			data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;
			data->rx_cnt = i2c_nct_get_DMA_cnt(dev);
			i2c_nct_notify(dev, 0);
		}
		/* Clear DMA flag */
		inst->DMA_CTRL = BIT(NCT_DMA_CTRL_DMA_INT_CLR);
	}
}

static void i2c_nct_target_isr(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_nct_data *const data = dev->data;
	struct i2c_target_config *const target_cfg = data->target_cfg;
	const struct i2c_target_callbacks *target_cb;
	uint8_t val;

	if (target_cfg == NULL) {
		/* No registered target, just clear target related status */
		inst->SMBnST = BIT(NCT_SMBnST_NMATCH) | BIT(NCT_SMBnST_SLVSTP) |
			       BIT(NCT_SMBnST_NEGACK) | BIT(NCT_SMBnST_BER);
		data->target_oper_state = I2C_NCT_OPER_STA_IDLE;
		return;
	}
	target_cb = target_cfg->callbacks;

#if (CONFIG_TARGET_HW_TIMEOUT_EN == 'Y')
	/* --------------------------------------------- */
	/* Timeout occurred                              */
	/* --------------------------------------------- */
	if (inst->TIMEOUT_ST & BIT(NCT_TIMEOUT_ST_T_OUTST1)) {
		LOG_ERR("target: HW timeout");
		data->target_oper_state = I2C_NCT_OPER_STA_START;
		inst->TIMEOUT_ST = BIT(NCT_TIMEOUT_ST_T_OUTST1);
		i2c_nct_reset_module(dev);
	}
	if (inst->TIMEOUT_ST & BIT(NCT_TIMEOUT_ST_T_OUTST2)) {
		LOG_ERR("target: HW timeout");
		data->target_oper_state = I2C_NCT_OPER_STA_START;
		inst->TIMEOUT_ST = BIT(NCT_TIMEOUT_ST_T_OUTST2);
		i2c_nct_reset_module(dev);
	}
#endif

	/* Target mode is single-byte driven, clear any stale DMA status */
	if (inst->DMA_CTRL & BIT(NCT_DMA_CTRL_DMA_IRQ)) {
		inst->DMA_CTRL = BIT(NCT_DMA_CTRL_DMA_INT_CLR);
	}

	/* --------------------------------------------- */
	/* BUS ERROR occurred                            */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_BER)) {
		if (data->target_oper_state != I2C_NCT_OPER_STA_QUICK) {
			LOG_ERR("target: bus error");
		}
		/* clear BER */
		inst->SMBnST = BIT(NCT_SMBnST_BER);

		if ((data->target_oper_state != I2C_NCT_OPER_STA_START) &&
		    (data->target_oper_state != I2C_NCT_OPER_STA_IDLE) &&
		    (target_cb != NULL) && (target_cb->stop != NULL)) {
			target_cb->stop(target_cfg);
		}
		data->target_oper_state = I2C_NCT_OPER_STA_START;
		i2c_nct_reset_module(dev);
		return;
	}

	/* --------------------------------------------- */
	/* Target STOP occurred                          */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_SLVSTP)) {
		/* clear STOP flag */
		inst->SMBnST = BIT(NCT_SMBnST_SLVSTP);

		if ((data->target_oper_state != I2C_NCT_OPER_STA_START) &&
		    (data->target_oper_state != I2C_NCT_OPER_STA_IDLE) &&
		    (target_cb != NULL) && (target_cb->stop != NULL)) {
			target_cb->stop(target_cfg);
		}
		data->target_oper_state = I2C_NCT_OPER_STA_START;
	}

	/* --------------------------------------------- */
	/* NACK occurred (last byte of a target transmit) */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_NEGACK)) {
		inst->SMBnST = BIT(NCT_SMBnST_NEGACK);
	}

	/* --------------------------------------------- */
	/* Address match occurred                        */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_NMATCH)) {
		/* Distinguish the direction by reading XMIT bit */
		if (inst->SMBnST & BIT(NCT_SMBnST_XMIT)) {
			/* target received Read-Address, send first byte now */
			val = 0xFF;
			if ((target_cb != NULL) && (target_cb->read_requested != NULL) &&
			    (target_cb->read_requested(target_cfg, &val) == 0)) {
				data->target_oper_state = I2C_NCT_OPER_STA_WRITE;
			} else {
				/* target has no data to send */
				val = 0xFF;
				data->target_oper_state = I2C_NCT_OPER_STA_QUICK;
			}
			/* Clear address match bit, then feed the first byte (clears SDAST) */
			inst->SMBnST = BIT(NCT_SMBnST_NMATCH);
			inst->SMBnSDA = val;
		} else {
			/* target received Write-Address */
			data->target_oper_state = I2C_NCT_OPER_STA_READ;
			if ((target_cb != NULL) && (target_cb->write_requested != NULL)) {
				target_cb->write_requested(target_cfg);
			}
			/* Clear address match bit */
			inst->SMBnST = BIT(NCT_SMBnST_NMATCH);
		}
		return;
	}

	/* --------------------------------------------- */
	/* SDA status is set - transmit or receive       */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NCT_SMBnST_SDAST)) {
		if (data->target_oper_state == I2C_NCT_OPER_STA_WRITE) {
			/* Controller ACKed the previous byte, provide the next one */
			val = 0xFF;
			if ((target_cb != NULL) && (target_cb->read_processed != NULL) &&
			    (target_cb->read_processed(target_cfg, &val) != 0)) {
				/* No more data from upper layer */
				val = 0xFF;
				data->target_oper_state = I2C_NCT_OPER_STA_QUICK;
			}
			inst->SMBnSDA = val;
		} else if (data->target_oper_state == I2C_NCT_OPER_STA_QUICK) {
			/* Upper layer has no data, keep releasing the bus */
			inst->SMBnSDA = 0xFF;
		} else if (data->target_oper_state == I2C_NCT_OPER_STA_READ) {
			/* One byte received from controller */
			val = inst->SMBnSDA;
			if ((target_cb != NULL) && (target_cb->write_received != NULL)) {
				target_cb->write_received(target_cfg, val);
			}
		} else {
			LOG_ERR("target: unexpected SDAST in state %d",
				data->target_oper_state);
		}
	}
}

static void i2c_set_target_addr(const struct device *dev, uint8_t target_addr)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	/* set target addr 1 */
	inst->SMBnADDR1 = (target_addr | BIT(NCT_SMBnADDR_SAEN));

	/* Enable I2C address match interrupt */
	inst->SMBnCTL1 |= BIT(NCT_SMBnCTL1_NMINTE);
}

static int i2c_nct_target_register(const struct device *dev,
				      struct i2c_target_config *cfg)
{
	struct i2c_nct_data *data = dev->data;
	int ret = 0;

	if (!cfg) {
		return -EINVAL;
	}
	if (cfg->flags & I2C_TARGET_FLAGS_ADDR_10_BITS) {
		return -ENOTSUP;
	}
	if (i2c_nct_mutex_lock(dev, I2C_WAITING_TIME) != 0) {
		return -EBUSY;
	}

	if (data->target_cfg) {
		/* target is already registered */
		ret = -EBUSY;
		goto exit;
	}

	data->target_cfg = cfg;
	data->target_oper_state = I2C_NCT_OPER_STA_START;
	/* set target addr, cfg->address is 7 bit address */
	i2c_set_target_addr(dev, cfg->address);

#if (CONFIG_TARGET_HW_TIMEOUT_EN == 'Y')
	/* Set I2C HW timeout value */
	Set_Cumulative_ClockCycle_Timeout(dev, CONFIG_TARGET_HW_TIMEOUT_CLK_CYCLE_TIME);
	Set_Cumulative_ClockLow_Timeout(dev, CONFIG_TARGET_HW_TIMEOUT_CLK_LOW_TIME);
	/* Enable HW Timeout */
	inst->TIMEOUT_EN |= BIT(NCT_TIMEOUT_EN_TIMEOUT_EN);
#endif

exit:
	i2c_nct_mutex_unlock(dev);
	return ret;
}

static int i2c_nct_target_unregister(const struct device *dev,
					struct i2c_target_config *config)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_nct_data *data = dev->data;


	if (!data->target_cfg) {
		return -EINVAL;
	}

	if (data->target_oper_state != I2C_NCT_OPER_STA_START &&
	    data->ctrl_oper_state != I2C_NCT_OPER_STA_IDLE) {
		return -EBUSY;
	}

	if (i2c_nct_mutex_lock(dev, I2C_WAITING_TIME) != 0) {
		return -EBUSY;
	}

	/* clear target addr 1 */
	inst->SMBnADDR1 = 0;

	/* Disable I2C address match interrupt */
	inst->SMBnCTL1 &= ~BIT(NCT_SMBnCTL1_NMINTE);

	/* clear all interrupt status */
	inst->SMBnST = 0xFF;

	data->target_oper_state = I2C_NCT_OPER_STA_IDLE;
	data->target_cfg = NULL;

	i2c_nct_mutex_unlock(dev);

	return 0;
}

/* I2C controller isr function */
static void i2c_nct_isr(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_nct_data *data = dev->data;

	if ((inst->SMBnST & BIT(NCT_SMBnST_NMATCH))||
		(data->target_oper_state == I2C_NCT_OPER_STA_WRITE) ||
		(data->target_oper_state == I2C_NCT_OPER_STA_READ) ||
		(data->target_oper_state == I2C_NCT_OPER_STA_QUICK)) {
		i2c_nct_target_isr(dev);
	} else {
		i2c_nct_ctrl_isr(dev);
	}
}


/* I2C controller driver registration */
static int i2c_nct_init(const struct device *dev)
{
	const struct i2c_nct_config *const config = dev->config;
	struct i2c_nct_data *const data = dev->data;
	const struct device *const clk_dev = DEVICE_DT_GET(DT_NODELABEL(pcc));
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	int ret;

	LOG_DBG("Device name: %s", dev->name);

	/* Configure pin-mux for I2C device */
	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("I2C pinctrl setup failed (%d)", ret);
		return ret;
	}

	/* Turn on device clock first and get source clock freq. */
	if (clock_control_on(clk_dev, (clock_control_subsys_t)config->clk_cfg) != 0) {
		LOG_ERR("Turn on %s clock fail.", dev->name);
		return -EIO;
	}

	/* reset data */
	gdma_memset_u8((uint8_t *)data, 0, sizeof(struct i2c_nct_data));

	/* Set default baud rate for i2c*/
	data->bitrate = config->default_bitrate;
	LOG_DBG("bitrate: %d", data->bitrate);
	i2c_nct_set_baudrate(dev, data->bitrate);

	/* Enable I2C module */
	inst->SMBnCTL2 |= BIT(NCT_SMBnCTL2_ENABLE);
	/* Enable I2C interrupt */
	inst->SMBnCTL1 |= BIT(NCT_SMBnCTL1_INTEN);

	/* initialize mutux and semaphore for i2c controller */
	ret = k_sem_init(&data->lock_sem, 1, 1);
	ret = k_sem_init(&data->sync_sem, 0, 1);

	/* Initialize driver status machine */
	data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;

	data->target_cfg = NULL;

	return 0;
}

static int i2c_nct_configure(const struct device *dev, uint32_t dev_config)
{
	struct i2c_nct_data *const data = dev->data;

	if (!(dev_config & I2C_MODE_CONTROLLER)) {
		return -ENOTSUP;
	}

	if (dev_config & I2C_ADDR_10_BITS) {
		return -ENOTSUP;
	}

	switch (I2C_SPEED_GET(dev_config)) {
	case I2C_SPEED_STANDARD:
		/* 100 Kbit/s */
		data->bitrate = I2C_BITRATE_STANDARD;
		break;

	case I2C_SPEED_FAST:
		/* 400 Kbit/s */
		data->bitrate = I2C_BITRATE_FAST;
		break;

	case I2C_SPEED_FAST_PLUS:
		/* 1 Mbit/s */
		data->bitrate = I2C_BITRATE_FAST_PLUS;
		break;

	default:
		/* Not supported */
		return -ERANGE;
	}

	i2c_nct_set_baudrate(dev, data->bitrate);

	return 0;
}

static int i2c_nct_combine_msg(const struct device *dev,
				   struct i2c_msg *msgs, uint8_t num_msgs)
{
	struct i2c_nct_data *const data = dev->data;
	uint8_t step = 0;
	uint8_t i;

	for (i = 0U; i < num_msgs; i++) {
		struct i2c_msg *msg = msgs + i;

		if ((msg->flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) {
			/* support more than one write msg in a transfer */
			if (step == 0) {
				gdma_memcpy_u8(data->tx_buf + data->tx_cnt, msg->buf, msg->len);
				data->tx_cnt += msg->len;
			} else {
				return -1;
			}
		} else {
			/* just support one read msg in a transfer */
			if (step == 1) {
				return -1;
			}
			step = 1;
			data->rx_cnt = msg->len;
			data->rx_msg_buf = msg->buf;
		}
	}
	return 0;
}

static int i2c_nct_transfer(const struct device *dev, struct i2c_msg *msgs,
				uint8_t num_msgs, uint16_t addr)
{
	struct i2c_nct_data *const data = dev->data;
	int ret;

	if (i2c_nct_mutex_lock(dev, I2C_WAITING_TIME) != 0) {
		return -EBUSY;
	}

	/* prepare data to transfer */
	data->rx_cnt = 0;
	data->tx_cnt = 0;
	data->dev_addr = addr << 1;
	data->ctrl_oper_state = I2C_NCT_OPER_STA_START;
	data->err_code = 0;
	if (i2c_nct_combine_msg(dev, msgs, num_msgs) < 0) {
		i2c_nct_mutex_unlock(dev);
		return -EPROTONOSUPPORT;
	}

	if (data->rx_cnt == 0 && data->tx_cnt == 0) {
		/* Quick command */
		if (num_msgs != 1) {
			/* Quick command must have one msg */
			i2c_nct_mutex_unlock(dev);
			return -EPROTONOSUPPORT;
		}
		if ((msgs->flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) {
			/* set address to write address */
			data->dev_addr = data->dev_addr & 0xFE;
		} else {
			/* set address to read address */
			data->dev_addr = data->dev_addr | 0x1;
		}
	}

#if (CONFIG_CONTROLLER_HW_TIMEOUT_EN == 'Y')
	/* Set I2C HW timeout value */
	Set_Cumulative_ClockCycle_Timeout(dev, CONFIG_CONTROLLER_HW_TIMEOUT_CLK_CYCLE_TIME);
	Set_Cumulative_ClockLow_Timeout(dev, CONFIG_CONTROLLER_HW_TIMEOUT_CLK_LOW_TIME);
	/* Enable HW Timeout */
	inst->TIMEOUT_EN |= BIT(NCT_TIMEOUT_EN_TIMEOUT_EN);
#endif

	k_sem_reset(&data->sync_sem);

	i2c_nct_start(dev);

	ret = i2c_nct_wait_completion(dev);

	if (data->rx_cnt != 0) {
		gdma_memcpy_u8(data->rx_msg_buf, data->rx_buf, data->rx_cnt);
	}

	i2c_nct_mutex_unlock(dev);

	return ret;
}

static inline bool i2c_nct_scl_sda_both_high(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	const uint8_t lvl = BIT(NCT_SMBnCTL3_SCL_LVL) | BIT(NCT_SMBnCTL3_SDA_LVL);

	return (inst->SMBnCTL3 & lvl) == lvl;
}

/*
 * Release SDA with SCL cycles, then synchronize all targets with a
 * START, address and STOP sequence (SMB Usage Hints #5, steps b-h).
 * The SMB interrupt is disabled, so all steps are polled.
 */
static void i2c_nct_recover_sequence(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	bool done;
	int i;

	/* b, c: toggle SCL until the target releases SDA */
	for (i = 0; i < I2C_RECOVER_SCL_CYCLES; i++) {
		if (IS_BIT_SET(inst->SMBnCST, NCT_SMBnCST_TSDA)) {
			break;
		}
		/* Write TGSCL only, a read-modify-write would also clear BB */
		inst->SMBnCST = BIT(NCT_SMBnCST_TGSCL);
		done = WAIT_FOR(!IS_BIT_SET(inst->SMBnCST, NCT_SMBnCST_TGSCL),
				I2C_RECOVER_STEP_TIMEOUT_US,
				k_busy_wait(I2C_RECOVER_BUS_DELAY_US));
		if (!done) {
			LOG_ERR("Recover: SCL toggle timeout");
			return;
		}
	}

	if (!IS_BIT_SET(inst->SMBnCST, NCT_SMBnCST_TSDA)) {
		LOG_ERR("Recover SDA fail");
		return;
	}

	/* d, e, f: clear BB and BER, then retry START until module is master */
	done = false;
	for (i = 0; i < I2C_RECOVER_START_RETRY && !done; i++) {
		inst->SMBnST = BIT(NCT_SMBnST_BER);
		inst->SMBnCST = BIT(NCT_SMBnCST_BB);
		inst->SMBnCTL1 = BIT(NCT_SMBnCTL1_STASTRE) | BIT(NCT_SMBnCTL1_START);
		done = WAIT_FOR((inst->SMBnST & (BIT(NCT_SMBnST_MASTER) | BIT(NCT_SMBnST_SDAST))) ==
				(BIT(NCT_SMBnST_MASTER) | BIT(NCT_SMBnST_SDAST)),
				I2C_RECOVER_STEP_TIMEOUT_US,
				k_busy_wait(I2C_RECOVER_BUS_DELAY_US));
	}
	if (!done) {
		LOG_ERR("Recover: START fail");
		return;
	}

	/* g: send an address byte, the bus stalls after its ACK/NACK */
	inst->SMBnSDA = I2C_RECOVER_ADDR_BYTE;
	done = WAIT_FOR(inst->SMBnST & (BIT(NCT_SMBnST_STASTR) | BIT(NCT_SMBnST_NEGACK) |
					BIT(NCT_SMBnST_BER)),
			I2C_RECOVER_STEP_TIMEOUT_US, k_busy_wait(I2C_RECOVER_BUS_DELAY_US));
	if (!done || IS_BIT_SET(inst->SMBnST, NCT_SMBnST_BER)) {
		LOG_ERR("Recover: address fail");
		return;
	}

	/* h: set STOP before clearing the stall flag, then wait for the STOP */
	i2c_nct_stop(dev);
	inst->SMBnST = BIT(NCT_SMBnST_STASTR) | BIT(NCT_SMBnST_NEGACK);
	done = WAIT_FOR(!IS_BIT_SET(inst->SMBnCTL1, NCT_SMBnCTL1_STOP),
			I2C_RECOVER_STEP_TIMEOUT_US, k_busy_wait(I2C_RECOVER_BUS_DELAY_US));
	if (!done) {
		LOG_ERR("Recover: STOP fail");
	}
}

static int i2c_nct_recover_bus(const struct device *dev)
{
	const struct i2c_nct_config *const config = dev->config;
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_nct_data *const data = dev->data;
	uint8_t ctl1_int;
	uint8_t timeout_en;
	int ret = 0;

	if (i2c_nct_mutex_lock(dev, I2C_WAITING_TIME) != 0) {
		return -EBUSY;
	}

	/* Do not break a controller or target transaction in progress */
	if ((data->ctrl_oper_state != I2C_NCT_OPER_STA_IDLE) ||
	    (data->target_oper_state == I2C_NCT_OPER_STA_WRITE) ||
	    (data->target_oper_state == I2C_NCT_OPER_STA_READ) ||
	    (data->target_oper_state == I2C_NCT_OPER_STA_QUICK)) {
		ret = -EBUSY;
		goto unlock;
	}

	/* Nothing to recover if the bus is idle */
	if (i2c_nct_scl_sda_both_high(dev) && !IS_BIT_SET(inst->SMBnCST, NCT_SMBnCST_BB)) {
		goto unlock;
	}

	irq_disable(config->irq);
	ctl1_int = inst->SMBnCTL1 & (BIT(NCT_SMBnCTL1_INTEN) | BIT(NCT_SMBnCTL1_EOBINTE) |
				     BIT(NCT_SMBnCTL1_GCMEN) | BIT(NCT_SMBnCTL1_NMINTE));
	timeout_en = inst->TIMEOUT_EN;

	/* a: disable DMA, then disable and re-enable the module (not addressed) */
	inst->DMA_CTRL = BIT(NCT_DMA_CTRL_DMA_INT_CLR);
	inst->SMBnCTL2 &= ~BIT(NCT_SMBnCTL2_ENABLE);
	inst->SMBnCTL2 |= BIT(NCT_SMBnCTL2_ENABLE);

	/* SCL low: wait in case a target stretches the clock, it must release SCL */
	if (!WAIT_FOR(IS_BIT_SET(inst->SMBnCTL3, NCT_SMBnCTL3_SCL_LVL),
		      I2C_RECOVER_SCL_TIMEOUT_US, k_busy_wait(I2C_RECOVER_BUS_DELAY_US))) {
		LOG_ERR("Recover SCL fail");
	} else {
		i2c_nct_recover_sequence(dev);
	}

	/* Back to "not addressed" state, then restore interrupts and timeout */
	inst->SMBnCTL2 &= ~BIT(NCT_SMBnCTL2_ENABLE);
	inst->SMBnCTL2 |= BIT(NCT_SMBnCTL2_ENABLE);
	inst->DMA_CTRL = BIT(NCT_DMA_CTRL_DMA_INT_CLR);
	inst->SMBnCTL1 = ctl1_int;
	inst->TIMEOUT_EN = timeout_en;

	if (!i2c_nct_scl_sda_both_high(dev)) {
		ret = -EBUSY;
	}

	data->ctrl_oper_state = I2C_NCT_OPER_STA_IDLE;
	k_sem_reset(&data->sync_sem);
	irq_enable(config->irq);

unlock:
	i2c_nct_mutex_unlock(dev);

	return ret;
}

static DEVICE_API(i2c, i2c_nct_driver_api) = {
	.configure = i2c_nct_configure,
	.transfer = i2c_nct_transfer,
	.target_register = i2c_nct_target_register,
	.target_unregister = i2c_nct_target_unregister,
	.recover_bus = i2c_nct_recover_bus,
};


/* I2C controller init macro functions */
#define I2C_NCT_CTRL_INIT_FUNC(inst) _CONCAT(i2c_nct_init_, inst)
#define I2C_NCT_CTRL_INIT_FUNC_DECL(inst)					 \
	static int i2c_nct_init_##inst(const struct device *dev)
#define I2C_NCT_CTRL_INIT_FUNC_IMPL(inst)					 \
	static int i2c_nct_init_##inst(const struct device *dev)		 \
	{									 \
		int ret;							 \
										 \
		ret = i2c_nct_init(dev);					 \
		IRQ_CONNECT(DT_INST_IRQN(inst),					 \
			    DT_INST_IRQ(inst, priority),			 \
			    i2c_nct_isr,					 \
			    DEVICE_DT_INST_GET(inst),				 \
			    0);							 \
		irq_enable(DT_INST_IRQN(inst));					 \
										 \
		return ret;							 \
	}


#define I2C_NCT_CTRL_INIT(inst)						 \
	PINCTRL_DT_INST_DEFINE(inst);						 \
										 \
	I2C_NCT_CTRL_INIT_FUNC_DECL(inst);					 \
										 \
	static const struct i2c_nct_config i2c_nct_cfg_##inst = {		 \
		.base = DT_INST_REG_ADDR(inst),					 \
		.clk_cfg = DT_INST_PHA(inst, clocks, clk_cfg),			 \
		.default_bitrate = DT_INST_PROP(inst, clock_frequency),		 \
		.irq = DT_INST_IRQN(inst),					 \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),			 \
	};									 \
										 \
	static struct i2c_nct_data i2c_nct_data_##inst;			 \
										 \
	DEVICE_DT_INST_DEFINE(inst,						 \
			      I2C_NCT_CTRL_INIT_FUNC(inst),			 \
			      NULL,						 \
			      &i2c_nct_data_##inst, &i2c_nct_cfg_##inst,	 \
			      PRE_KERNEL_1, CONFIG_I2C_INIT_PRIORITY,		 \
			      &i2c_nct_driver_api);				 \
										 \
	I2C_NCT_CTRL_INIT_FUNC_IMPL(inst)

DT_INST_FOREACH_STATUS_OKAY(I2C_NCT_CTRL_INIT)
