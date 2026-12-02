/*
 * Copyright (c) 2025 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * USB Device Controller (UDC) driver for NCT family devices
 * Based on usb_dc_nct.c implementation adapted for UDC API.
 */

#include "udc_common.h"

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/drivers/pinctrl.h>
#include <soc.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(udc_nct, CONFIG_UDC_DRIVER_LOG_LEVEL);

#define DT_DRV_COMPAT nuvoton_nct_usbd

/* Timeout for USB PHY clock ready (Unit: ms) */
#define NCT_USB_PHY_TIMEOUT			(50)

/* Timeout for USB Write Data to Host (Unit: ms) */
#define NCT_USB_WRITE_TIMEOUT			(200)

/*
 * Optional DMA acceleration switches for bulk data moves.
 * Keep TX/RX independent so throughput/CPU impact can be measured separately.
 */
/* #define UDC_NCT_DMA_TX_ENABLE */
/* #define UDC_NCT_DMA_RX_ENABLE */

/* defined only for debug ISR */
/* #define DBG_USBD_IRQ */

/* Endpoint index enum */
enum {
	EPA = 0,
	EPB,
	EPC,
	EPD,
	EPE,
	EPF,
	EPG,
	EPH,
	EPI,
	EPJ,
	EPK,
	EPL,
	CEP = 0xFF,
};

#define NCT_EP_HW_FIRST				(EPA)
#define NCT_EP_HW_LAST				(EPL)
#define NCT_EP_CEP					(CEP)

/*
 * num_bidir_endpoints = 13 => 1 cep + 12 ep
 * Example for mctp usbd
 *   cfg.ep0 = cepout + cepin
 *   cep.ep1 = bulk_out,
 *   cep.ep2 = bulk_in
 */

#define NUM_OF_EP_MAX					(DT_INST_PROP(0, num_bidir_endpoints))
#define USB_RAM_SIZE					(DT_INST_PROP(0, usbd_ram_size))
	#define CEP_BUF_BASE					(0)
	#define CEP_MAX_PKT_SIZE				(64)
	#define EP_MAX_PKT_SIZE					(1024)

#define USBD_BASE_ADDR					(DT_INST_REG_ADDR(0))
#define USBD							((struct usbd_reg *) USBD_BASE_ADDR)


#define USBD_EP_CFG_DIR_MASK			((uint32_t)0x00000008ul)
	#define USBD_EP_CFG_DIR_IN				((uint32_t)0x00000008ul)
	#define USBD_EP_CFG_DIR_OUT				((uint32_t)0x00000000ul)
#define USBD_EP_CFG_TYPE_MASK			((uint32_t)0x00000006ul)
	#define USBD_EP_CFG_TYPE_BULK			((uint32_t)0x00000002ul)
	#define USBD_EP_CFG_TYPE_INT			((uint32_t)0x00000004ul)
	#define USBD_EP_CFG_TYPE_ISO			((uint32_t)0x00000006ul)

/* EPRSPCTL MODE[2:1]: IN endpoint operation mode */
#define UDC_NCT_EPRSPCTL_MODE_MASK		GENMASK(2, 1)
#define UDC_NCT_EPRSPCTL_MODE_AUTO		0U
#define UDC_NCT_EPRSPCTL_MODE_MANUAL		1U
#define UDC_NCT_EPRSPCTL_MODE_FLY		2U

#define USBD_SET_CEP_STATE(flag)		(USBD->USBD_CEPCTL = (flag))
#define USBD_CEPCTL_NAKCLR				((uint32_t)0x00000000ul)
#define USBD_CEPCTL_STALL				((uint32_t)0x00000002ul)
#define USBD_CEPCTL_ZEROLEN				((uint32_t)0x00000004ul)
#define USBD_CEPCTL_FLUSH				((uint32_t)0x00000008ul)


/*
 * Non-control EP RAM allocation policy
 */
#define UDC_NCT_EP_RAM_ALLOC_AVG_BY_COUNT				(0U)
#define UDC_NCT_EP_RAM_ALLOC_BULKIN_MULT_BULKOUT_MPS	(1U)

/* Default policy: CEP=64, remaining RAM split equally to 2 non-control EPs. */
#define UDC_NCT_EP_RAM_ALLOC_STRATEGY			UDC_NCT_EP_RAM_ALLOC_BULKIN_MULT_BULKOUT_MPS
#define UDC_NCT_EP_RAM_AVG_NON_CTRL_EP_COUNT	(2U)
	#define UDC_NCT_EP_RAM_MULTIPLIER				(2U)

struct udc_nct_config {
	struct usbd_reg *base;
	const struct pinctrl_dev_config *pincfg;
	struct udc_ep_config *ep_cfg_out;
	struct udc_ep_config *ep_cfg_in;
	void (*make_thread)(const struct device *dev);
	uint32_t num_bidir_endpoints;
	int speed_idx;
};

struct udc_nct_ep_data {
	volatile uint16_t mps;
	volatile uint16_t in_batch_pkts;
	volatile uint32_t ram_base;	/* ep.buf_start */
	volatile uint32_t ram_len;	/* ep.buf_end = buf_start + buf_len - 1 */
	volatile uint32_t type;
};

enum udc_nct_ctrl_evt_type {
	CTRL_EVT_SETUP = 0,
	CTRL_EVT_RXPK,
	CTRL_EVT_TXPK,
	CTRL_EVT_STSDONE,
	CTRL_EVT_RESET,
	CTRL_EVT_XFER,
};

struct udc_nct_ctrl_evt {
	uint8_t type;
	/* XFER: control endpoint address with enqueued buffer */
	uint8_t ep;
	/* SETUP: received SETUP data */
	uint8_t setup[sizeof(struct usb_setup_packet)];
};

#define NCT_CTRL_EVT_Q_LEN			(16U)

struct udc_nct_data {
	struct k_thread thread_data;
	struct k_msgq ctrl_evt_msgq;
	char ctrl_evt_msgq_buffer[NCT_CTRL_EVT_Q_LEN * sizeof(struct udc_nct_ctrl_evt)];
	/* Number of SETUP events not yet processed by the driver thread */
	atomic_t setup_cnt;
	/* Remaining length of the control write Data OUT stage */
	uint16_t ctrl_out_rem;
	/* Status stage is on control OUT (true) or control IN (false) */
	bool status_out;
	/* Control endpoint RAM [0..CEP_MAX_PKT_SIZE - 1] has been programmed */
	bool cep_ram_ready;
	uint8_t in_batch_buf[EP_MAX_PKT_SIZE];
	struct udc_nct_ep_data ep_data[NUM_OF_EP_MAX];
	struct k_spinlock dma_lock;
	struct k_spinlock state_lock;
};

static struct udc_ep_config *nct_ep_cfg(const struct device *dev, uint8_t ep)
{
	return udc_get_ep_cfg(dev, ep);
}

static struct net_buf *nct_buf_get(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *ep_cfg = nct_ep_cfg(dev, ep);

	return ep_cfg != NULL ? udc_buf_get(ep_cfg) : NULL;
}

static struct net_buf *nct_buf_peek(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *ep_cfg = nct_ep_cfg(dev, ep);

	return ep_cfg != NULL ? udc_buf_peek(ep_cfg) : NULL;
}

static struct net_buf *nct_buf_get_all(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *ep_cfg = nct_ep_cfg(dev, ep);
	struct net_buf *buf;

	if (ep_cfg == NULL) {
		return NULL;
	}

	buf = k_fifo_get(&ep_cfg->fifo, K_NO_WAIT);
	if (buf == NULL) {
		return NULL;
	}

	for (struct net_buf *n = buf; !k_fifo_is_empty(&ep_cfg->fifo); n = n->frags) {
		n->frags = k_fifo_get(&ep_cfg->fifo, K_NO_WAIT);
		if (n->frags == NULL) {
			break;
		}
	}

	return buf;
}

static void nct_ep_set_busy(const struct device *dev, uint8_t ep, bool busy)
{
	struct udc_ep_config *ep_cfg = nct_ep_cfg(dev, ep);

	if (ep_cfg != NULL) {
		udc_ep_set_busy(ep_cfg, busy);
	}
}

static bool nct_ep_is_busy(const struct device *dev, uint8_t ep)
{
	struct udc_ep_config *ep_cfg = nct_ep_cfg(dev, ep);

	return ep_cfg != NULL && udc_ep_is_busy(ep_cfg);
}

static void udc_nct_reset_ep_ram_state(const struct device *dev)
{
	const struct udc_nct_config *config = dev->config;
	struct udc_nct_data *priv = udc_get_private(dev);

	/*
	 * CEP shared RAM [0..63] stays reserved for the control endpoint, it
	 * is programmed once when the control endpoint is enabled.
	 */
	priv->cep_ram_ready = true;

	for (int i = 0; i < config->num_bidir_endpoints; i++) {
		priv->ep_data[i].mps = 0U;
		priv->ep_data[i].in_batch_pkts = 0U;
		priv->ep_data[i].ram_base = 0U;
		priv->ep_data[i].ram_len = 0U;
		priv->ep_data[i].type = 0U;
	}
}

static inline const struct device *nct_udc_device_get(void)
{
	return DEVICE_DT_INST_GET(0);
}

static inline bool usbd_ep_is_enabled(uint8_t ep_idx)
{
	if (ep_idx == 0U) {
		return true;
	}

	return IS_BIT_SET(USBD->EP[ep_idx - 1].USBD_EPCFG, NCT_USBD_EPCFG_EPEN);
}

static inline void usbd_set_ep_max_payload(uint32_t ep, uint32_t size)
{
	USBD->EP[ep - 1].USBD_EPMPS = size;
}

static inline void usbd_set_ep_buf_addr(uint32_t ep, uint32_t base, uint32_t len)
{
	if (ep == NCT_EP_CEP) {
		USBD->USBD_CEPBUFSTART = base;
		USBD->USBD_CEPBUFEND = 63; /* base + len - 1ul; */
	} else {
		USBD->EP[ep - 1].USBD_EPBUFSTART = base;
		USBD->EP[ep - 1].USBD_EPBUFEND = base + len - 1ul;
	}
}

#define RUN_AUTO_VALIDATE_MODE 		0
#define RUN_MANUAL_VALIDATE_MODE 	1
#define RUN_FLY_MODE 				2
#define RUN_BULK_IN_MODE	 		RUN_AUTO_VALIDATE_MODE

static inline void usbd_config_ep(uint32_t ep, uint32_t ep_type, uint32_t ep_dir)
{
	/*
	 * Flush OUT-PIPE FIFO DATA, even for IN-PIPE, to ensure no stale data remains in FIFO
	 * set IN-PIPE mode to manual validation for bulk and interrupt endpoint
	 */
	if (ep_type == USBD_EP_CFG_TYPE_BULK) {
		USBD->EP[ep - 1].USBD_EPRSPCTL =
			BIT(NCT_USBD_EPRSPCTL_FLUSH) |
			FIELD_PREP(UDC_NCT_EPRSPCTL_MODE_MASK,
				   UDC_NCT_EPRSPCTL_MODE_MANUAL);
	} else if (ep_type == USBD_EP_CFG_TYPE_INT) {
		USBD->EP[ep - 1].USBD_EPRSPCTL =
			BIT(NCT_USBD_EPRSPCTL_FLUSH) |
			FIELD_PREP(UDC_NCT_EPRSPCTL_MODE_MASK,
				   UDC_NCT_EPRSPCTL_MODE_MANUAL);
	} else if (ep_type == USBD_EP_CFG_TYPE_ISO) {
		/* MODE is ignored by the controller for OUT endpoints. */
		USBD->EP[ep - 1].USBD_EPRSPCTL =
			BIT(NCT_USBD_EPRSPCTL_FLUSH) |
			FIELD_PREP(UDC_NCT_EPRSPCTL_MODE_MASK,
				   UDC_NCT_EPRSPCTL_MODE_FLY);
	}

	USBD->EP[ep - 1].USBD_EPCFG = (ep_type | ep_dir | ((ep) << 4));
}

static inline void usbd_reset_dma(void)
{
	USBD->USBD_DMACNT = 0ul;
	USBD->USBD_DMACTL = 0x80ul;
	USBD->USBD_DMACTL = 0x00ul;
}

/**
 * Write endpoint data from RAM to USB FIFO.
 * @param ep_idx Endpoint index (1-based for EPA-EPL, 0xFF for CEP)
 * @param data Pointer to data buffer
 * @param len Number of bytes to transfer
 * @return 0 on success, negative error code otherwise
 */
static inline int usbd_write_ep(uint8_t ep_idx, const uint8_t *data, uint32_t len)
{
	if ((ep_idx > NCT_EP_HW_LAST) && (ep_idx != NCT_EP_CEP)) {
		return -EINVAL;
	}

#if (RUN_BULK_IN_MODE == RUN_AUTO_VALIDATE_MODE)
	/*
	 * MODE was previously written as the reserved value 11b, which the
	 * controller treats as Auto-Validate mode. Write Auto-Validate mode
	 * explicitly instead.
	 */
	uint32_t rspctl = FIELD_PREP(UDC_NCT_EPRSPCTL_MODE_MASK, UDC_NCT_EPRSPCTL_MODE_AUTO);
	uint32_t mps = USBD->EP[ep_idx - 1].USBD_EPMPS;

	USBD->EP[ep_idx - 1].USBD_EPRSPCTL = 0;

	#if defined(UDC_NCT_DMA_TX_ENABLE)
    const struct device *dev = nct_udc_device_get();
    struct udc_nct_data *priv = udc_get_private(dev);
    k_spinlock_key_t key = k_spin_lock(&priv->dma_lock);

	/* Wait for any previous DMA to complete before starting new transfer */
	while (USBD->USBD_DMACTL & BIT(NCT_USBD_DMACTL_DMAEN)) {
		/* This should be fast, just checking if previous DMA is done */
	}

	/* Configure DMA to transfer data from RAM to FIFO */
	USBD->USBD_DMAADDR = (uint32_t)data;
	USBD->USBD_DMACNT = len;
	
	/* Trigger DMA read transfer (hardware will copy len bytes from data to FIFO) */
	USBD->USBD_DMACTL = BIT(NCT_USBD_DMACTL_DMAEN) | BIT(NCT_USBD_DMACTL_SVINEP) | BIT(NCT_USBD_DMACTL_DMARD) | (ep_idx & 0x0FU);

	/* Wait for DMA to complete (DMAEN will be cleared by hardware automatically) */
	while (USBD->USBD_DMACTL & BIT(NCT_USBD_DMACTL_DMAEN)) {
		/* Busy-wait for DMA completion */
	}

	k_spin_unlock(&priv->dma_lock, key);

	#else	
	for (uint32_t i = 0; i < len; i++) {
		M8(&USBD->EP[ep_idx - 1].USBD_EPDAT_BYTE) = data[i];
	}

	#endif

	/* In auto mode, mode bits must be set for both short and full-MPS transfers. */
	if ((mps != 0U) && ((len % mps) != 0U)) {
		rspctl |= BIT(NCT_USBD_EPRSPCTL_SHORTTXEN);
	}

	USBD->EP[ep_idx - 1].USBD_EPRSPCTL = rspctl;

#elif (RUN_BULK_IN_MODE == RUN_MANUAL_VALIDATE_MODE)
	/*
	 * In manual mode, avoid EPRSPCTL read-modify-write.
	 * TOGGLE (bit3) may have write side effects on this controller, so
	 * program only the required response bits explicitly per transfer.
	 */
	uint32_t rspctl = FIELD_PREP(UDC_NCT_EPRSPCTL_MODE_MASK, UDC_NCT_EPRSPCTL_MODE_MANUAL);

	/* Performance measurement: start timing */
	int64_t start_time = k_uptime_ticks();

	#if defined(UDC_NCT_DMA_TX_ENABLE)
    const struct device *dev = nct_udc_device_get();
    struct udc_nct_data *priv = udc_get_private(dev);
    k_spinlock_key_t key = k_spin_lock(&priv->dma_lock);

	/* Wait for any previous DMA to complete before starting new transfer */
	while (USBD->USBD_DMACTL & BIT(NCT_USBD_DMACTL_DMAEN)) {
		/* This should be fast, just checking if previous DMA is done */
	}

	/* Configure DMA to transfer data from RAM to FIFO */
	USBD->USBD_DMAADDR = (uint32_t)data;
	USBD->USBD_DMACNT = len;
	
	/* Trigger DMA transfer (hardware will copy len bytes from data to FIFO) */
	USBD->USBD_DMACTL = BIT(NCT_USBD_DMACTL_DMAEN) | BIT(NCT_USBD_DMACTL_SVINEP) | BIT(NCT_USBD_DMACTL_DMARD) | (ep_idx & 0x0FU);

	/* Wait for DMA to complete (DMAEN will be cleared by hardware automatically) */
	while (USBD->USBD_DMACTL & BIT(NCT_USBD_DMACTL_DMAEN)) {
		/* Busy-wait for DMA completion */
	}

	k_spin_unlock(&priv->dma_lock, key);

	int64_t end_time = k_uptime_ticks();
	int64_t dma_time_us = k_ticks_to_us_near64(end_time - start_time);
	LOG_INF("DMA transfer: len=%u bytes, time=%lld us (%.3f us/byte)", 
		len, dma_time_us, (double)dma_time_us / (double)len);

	#else	
	for (uint32_t i = 0; i < len; i++) {
		M8(&USBD->EP[ep_idx - 1].USBD_EPDAT_BYTE) = data[i];
	}

	int64_t end_time = k_uptime_ticks();
	int64_t pio_time_us = k_ticks_to_us_near64(end_time - start_time);
	LOG_INF("PIO transfer:  len=%u bytes, time=%lld us (%.3f us/byte)", 
		len, pio_time_us, (double)pio_time_us / (double)len);
	#endif

	if (len % USBD->EP[ep_idx - 1].USBD_EPMPS) {
		rspctl |= BIT(NCT_USBD_EPRSPCTL_SHORTTXEN);
	}

	USBD->EP[ep_idx - 1].USBD_EPRSPCTL = rspctl;	
	USBD->EP[ep_idx - 1].USBD_EPTXCNT = len;

#elif (RUN_BULK_IN_MODE == RUN_FLY_MODE)
	/* Only supported when every data payload equals MPS */
#endif

	return 0;
}

/**
 * Read endpoint data from USB FIFO to RAM.
 * @param ep_hw Endpoint index (EPA-EPL, 0xFF for CEP)
 * @param buf Pointer to net_buf structure
 * @param len Number of bytes to transfer
 * @return 0 on success, negative error code otherwise
 */
static inline int usbd_read_ep(uint8_t ep_hw, struct net_buf *buf, uint32_t len)
{
	if ((ep_hw > NCT_EP_HW_LAST) && (ep_hw != NCT_EP_CEP)) {
		return -EINVAL;
	}

	if ((buf == NULL) || (buf->data == NULL)) {
		return -EINVAL;
	}

	if (net_buf_tailroom(buf) < len) {
		return -EOVERFLOW;
	}

	#if defined(UDC_NCT_DMA_RX_ENABLE)
	const struct device *dev = nct_udc_device_get();
	struct udc_nct_data *priv = udc_get_private(dev);
	k_spinlock_key_t key = k_spin_lock(&priv->dma_lock);

	while (USBD->USBD_DMACTL & BIT(NCT_USBD_DMACTL_DMAEN)) {
		/* wait until DMA is ready (previous transfer is done) */
	}

	USBD->USBD_DMAADDR = (uint32_t)buf->data;
	USBD->USBD_DMACNT = len;

	/*
	 * For bulk OUT receive, data flows from the USB buffer into system RAM.
	 * Per the datasheet definitions, RX must keep both control bits cleared:
	 * DMARD=0 selects DMA write (USB buffer -> RAM) and SVINEP=0 selects the
	 * OUT side of the endpoint. Like the vendor HSUSBD example, DMACTL.EPNUM
	 * uses the USB endpoint number (EPA = 1), not the EP[] array index.
	 */


	/* Trigger DMA write transfer (hardware will copy len bytes from FIFO to buffer) */
	USBD->USBD_DMACTL = (ep_hw & 0x0FU) | BIT(NCT_USBD_DMACTL_DMAEN);

	while (USBD->USBD_DMACTL & BIT(NCT_USBD_DMACTL_DMAEN)) {
		/* Busy-wait for DMA completion */
	}

	net_buf_add(buf, len);
	k_spin_unlock(&priv->dma_lock, key);
	#else
	for (uint32_t i = 0U; i < len; i++) {
		net_buf_add_u8(buf, USBD->EP[ep_hw].USBD_EPDAT_BYTE);
	}

	#endif
	return 0;
}

static inline void usbd_flush_all_ep(void)
{
	uint8_t i;

	for (i = NCT_EP_HW_FIRST; i <= NCT_EP_HW_LAST; i++) {
		USBD->EP[i].USBD_EPRSPCTL = BIT(NCT_USBD_EPRSPCTL_FLUSH) | BIT(1);
	}
}

/*
 * Flush the packet buffer of a non-control endpoint. The IN mode and halt
 * state are kept, TOGGLE is written as 0 so the data toggle is not changed.
 */
static inline void usbd_flush_ep(uint8_t ep_hw)
{
	uint32_t rspctl = USBD->EP[ep_hw].USBD_EPRSPCTL;

	rspctl &= UDC_NCT_EPRSPCTL_MODE_MASK | BIT(NCT_USBD_EPRSPCTL_HALT);
	USBD->EP[ep_hw].USBD_EPRSPCTL = rspctl | BIT(NCT_USBD_EPRSPCTL_FLUSH);
}

static inline void usbd_clear_all_ep_intsts(void)
{
	uint8_t i;

	USBD->USBD_CEPINTSTS = 0x1FFF;

	for (i = NCT_EP_HW_FIRST; i <= NCT_EP_HW_LAST; i++) {
		USBD->EP[i].USBD_EPINTSTS = 0x1FFF;
	}
}

static inline void usbd_setup_control_pipe(void)
{
	/* RXPKIEN is enabled only while a Data OUT buffer is enqueued */
	USBD->USBD_CEPINTEN = BIT(NCT_USBD_CEPINTEN_SETUPPKIEN) |
			      BIT(NCT_USBD_CEPINTEN_TXPKIEN) |
			      BIT(NCT_USBD_CEPINTEN_STSDONEIEN);
}

static void udc_nct_resume_pending_out(const struct device *dev, uint8_t ep_addr)
{
	uint8_t ep_hw = USB_EP_GET_IDX(ep_addr) - 1U;
	unsigned int lock_key;
	int err;
	uint32_t rx_int_mask = BIT(NCT_USBD_EPINTEN_RXPKIEN) |
			      BIT(NCT_USBD_EPINTEN_SHORTRXIEN);

	/*
	 * Serialize pending FIFO drain against the OUT ISR. If RX interrupts remain
	 * enabled here, the ISR can observe the same hardware-resident packet before
	 * this thread-context resume path finishes consuming it, causing duplicate
	 * delivery of the same OUT payload.
	 */
	lock_key = irq_lock();
	USBD->EP[ep_hw].USBD_EPINTEN &= ~rx_int_mask;
	USBD->EP[ep_hw].USBD_EPINTSTS = BIT(NCT_USBD_EPINTSTS_RXPKIF) |
				     BIT(NCT_USBD_EPINTSTS_SHORTRXIF);

	while (true) {
		uint32_t pending_len = USBD->EP[ep_hw].USBD_EPDATCNT & 0xFFFFul;
		struct net_buf *buf;

		if (pending_len == 0U) {
			break;
		}

		buf = nct_buf_get(dev, ep_addr);
		if (buf == NULL) {
			break;
		}

		err = usbd_read_ep(ep_hw, buf, pending_len);
		if (err != 0) {
			/* Drop the packet that does not fit, or the FIFO stays stuck. */
			usbd_flush_ep(ep_hw);
		}

		nct_ep_set_busy(dev, ep_addr, false);
		udc_submit_ep_event(dev, buf, err);
		if (err != 0) {
			break;
		}
	}

	irq_unlock(lock_key);
}

/*
 * Load one isochronous IN packet. The endpoint is in Fly mode, the packet
 * buffer content is sent on the next IN token, so the buffer must never
 * hold more than one request. Completion is signaled by TXPKIF, because
 * there is no handshake for isochronous transfers.
 */
static int udc_nct_kick_iso_in(const struct device *dev, struct udc_ep_config *cfg)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	uint8_t ep_idx = USB_EP_GET_IDX(cfg->addr);
	uint16_t mps = priv->ep_data[ep_idx].mps;
	struct net_buf *buf;

	while (true) {
		buf = nct_buf_peek(dev, cfg->addr);
		if (buf == NULL) {
			return 0;
		}

		if (buf->len <= mps) {
			break;
		}

		/* High-bandwidth transfers are not supported, one request is one packet. */
		LOG_ERR("EP 0x%02x ISO IN: len %u exceeds MPS %u", cfg->addr, buf->len, mps);
		buf = nct_buf_get(dev, cfg->addr);
		udc_submit_ep_event(dev, buf, -EMSGSIZE);
	}

	USBD->EP[ep_idx - 1].USBD_EPINTSTS = BIT(NCT_USBD_EPINTSTS_INTKIF) |
					     BIT(NCT_USBD_EPINTSTS_TXPKIF) |
					     BIT(NCT_USBD_EPINTSTS_SHORTTXIF);

	if (buf->len == 0U) {
		USBD->EP[ep_idx - 1].USBD_EPRSPCTL =
			FIELD_PREP(UDC_NCT_EPRSPCTL_MODE_MASK, UDC_NCT_EPRSPCTL_MODE_FLY) |
			BIT(NCT_USBD_EPRSPCTL_ZEROLEN);
	} else {
		for (uint32_t i = 0U; i < buf->len; i++) {
			M8(&USBD->EP[ep_idx - 1].USBD_EPDAT_BYTE) = buf->data[i];
		}
	}

	priv->ep_data[ep_idx].in_batch_pkts = 1U;
	nct_ep_set_busy(dev, cfg->addr, true);
	USBD->EP[ep_idx - 1].USBD_EPINTEN = BIT(NCT_USBD_EPINTEN_TXPKIEN);

	return 0;
}

static int udc_nct_kick_ep(const struct device *dev, struct udc_ep_config *cfg)
{
	struct net_buf *buf;
	struct udc_nct_data *priv = udc_get_private(dev);
	uint8_t ep = cfg->addr;
	uint8_t ep_idx = USB_EP_GET_IDX(ep);

	/* Control endpoint is handled by the control transfer events. */
	if (ep_idx == 0U) {
		return 0;
	}

	if (!cfg->stat.enabled || cfg->stat.halted) {
		return 0;
	}

	/* Zero bandwidth endpoints have no hardware endpoint enabled. */
	if (!usbd_ep_is_enabled(ep_idx)) {
		return 0;
	}

	if (nct_ep_is_busy(dev, ep)) {
		if (USB_EP_DIR_IS_IN(ep)) {
			sys_slist_t q_list;
			struct net_buf *q_iter;
			uint16_t q_depth = 0U;

			q_list.head = k_fifo_peek_head(&cfg->fifo);
			q_list.tail = k_fifo_peek_tail(&cfg->fifo);
			SYS_SLIST_FOR_EACH_CONTAINER(&q_list, q_iter, node) {
				q_depth++;
			}

			if (q_depth > 1U) {
				LOG_DBG("EP 0x%02x IN: busy skip kick, q_depth=%u", ep,
					(uint32_t)q_depth);
			}
		}
		return 0;
	}

	buf = nct_buf_peek(dev, ep);
	if (buf == NULL) {
		return 0;
	}

	if (USB_EP_DIR_IS_OUT(ep)) {
		if ((USBD->EP[ep_idx - 1].USBD_EPDATCNT & 0xFFFFul) != 0U) {
			udc_nct_resume_pending_out(dev, ep);
			if (nct_buf_peek(dev, ep) == NULL) {
				return 0;
			}
		}

		nct_ep_set_busy(dev, ep, true);
		/* Drop stale OUT receive flags before enabling RX interrupts. */
		USBD->EP[ep_idx - 1].USBD_EPINTSTS = BIT(NCT_USBD_EPINTSTS_RXPKIF) |
						 BIT(NCT_USBD_EPINTSTS_SHORTRXIF);
		if (priv->ep_data[ep_idx].type == USBD_EP_CFG_TYPE_ISO) {
			/* SHORTRXIF is only reported for bulk OUT short packets. */
			USBD->EP[ep_idx - 1].USBD_EPINTEN = BIT(NCT_USBD_EPINTEN_RXPKIEN);
		} else {
			USBD->EP[ep_idx - 1].USBD_EPINTEN = BIT(NCT_USBD_EPINTEN_RXPKIEN) |
							 BIT(NCT_USBD_EPINTEN_SHORTRXIEN);
		}
		return 0;
	}

	if (priv->ep_data[ep_idx].type == USBD_EP_CFG_TYPE_ISO) {
		return udc_nct_kick_iso_in(dev, cfg);
	}

	const uint8_t *tx_data = buf->data;
	uint32_t tx_len = buf->len;
	uint16_t tx_pkts = 1U;

	/*
	 * Aggregate queued IN requests when endpoint is idle, bounded by endpoint
	 * RAM length so one kick can transmit as much queued data as possible.
	 */
	if (priv->ep_data[ep_idx].ram_len > 0U) {
		sys_slist_t list;
		struct net_buf *iter;
		struct net_buf *depth_iter;
		uint32_t cap = priv->ep_data[ep_idx].ram_len;
		uint32_t merged = 0U;
		uint16_t merged_pkts = 0U;
		uint16_t q_depth = 0U;

		if (cap > sizeof(priv->in_batch_buf)) {
			cap = sizeof(priv->in_batch_buf);
		}

		list.head = k_fifo_peek_head(&cfg->fifo);
		list.tail = k_fifo_peek_tail(&cfg->fifo);

		SYS_SLIST_FOR_EACH_CONTAINER(&list, depth_iter, node) {
			q_depth++;
		}

		SYS_SLIST_FOR_EACH_CONTAINER(&list, iter, node) {
			if (iter->len == 0U) {
				if (merged_pkts == 0U) {
					tx_len = 0U;
					tx_pkts = 1U;
				}
				break;
			}

			if ((merged + iter->len) > cap) {
				break;
			}

			memcpy(&priv->in_batch_buf[merged], iter->data, iter->len);
			merged += iter->len;
			merged_pkts++;
		}

		if (merged_pkts > 1U) {
			tx_data = priv->in_batch_buf;
			tx_len = merged;
			tx_pkts = merged_pkts;
			LOG_DBG("EP 0x%02x IN: aggregate %u pkts total=%u cap=%u", ep,
				(uint32_t)tx_pkts, tx_len, cap);
		} else if (q_depth > 1U) {
			LOG_DBG("EP 0x%02x IN: q_depth=%u but aggregate miss (merged=%u cap=%u)",
				ep, (uint32_t)q_depth, merged, cap);
		}
	}

	LOG_DBG("EP 0x%02x IN: write_ep len=%u pkts=%u", ep, tx_len, (uint32_t)tx_pkts);
	int ret = usbd_write_ep(ep_idx, tx_data, tx_len);
	if (ret < 0) {
		LOG_ERR("EP 0x%02x IN: write_ep failed %d", ep, ret);
		priv->ep_data[ep_idx].in_batch_pkts = 0U;
		return ret;
	}

	priv->ep_data[ep_idx].in_batch_pkts = tx_pkts;

	nct_ep_set_busy(dev, ep, true);
	/*
	 * IN completion must be keyed off INTKIF (host IN token/data handshake),
	 * not BUFEMPTYIF (FIFO condition), to avoid premature completion.
	 */
	USBD->EP[ep_idx - 1].USBD_EPINTSTS = BIT(NCT_USBD_EPINTSTS_INTKIF) |
					 BIT(NCT_USBD_EPINTSTS_TXPKIF) |
					 BIT(NCT_USBD_EPINTSTS_SHORTTXIF);
	USBD->EP[ep_idx - 1].USBD_EPINTEN = BIT(NCT_USBD_EPINTEN_INTKIEN);
	LOG_DBG("EP 0x%02x IN: armed INTKIEN, busy=true, EPINTEN=0x%02x", ep,
		USBD->EP[ep_idx - 1].USBD_EPINTEN);

	return 0;
}

static int udc_nct_kick_ep_sync(const struct device *dev, struct udc_ep_config *cfg)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	k_spinlock_key_t key = k_spin_lock(&priv->state_lock);
	int err = udc_nct_kick_ep(dev, cfg);

	k_spin_unlock(&priv->state_lock, key);
	return err;
}

static int udc_nct_ctrl_post(const struct device *dev, const struct udc_nct_ctrl_evt *evt)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	int err;

	err = k_msgq_put(&priv->ctrl_evt_msgq, evt, K_NO_WAIT);
	if (err != 0) {
		LOG_ERR("Control event %u dropped, queue full", evt->type);
	}

	return err;
}

/*
 * Write the next control Data IN packet to the CEP buffer. The control
 * endpoint operates like manual validation mode, the packet is sent after
 * USBD_CEPTXCNT is written, writing 0 sends a zero length packet.
 */
static void udc_nct_ctrl_xfer_in(const struct device *dev)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_IN);
	struct net_buf *buf;
	uint32_t len;

	if (udc_ep_is_busy(cfg)) {
		return;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL || !udc_get_buf_info(buf)->data) {
		return;
	}

	len = MIN(buf->len, CEP_MAX_PKT_SIZE);
	if (len == 0U) {
		/* Initially empty buffer or ZLP, send exactly once */
		udc_ep_buf_clear_zlp(buf);
	}

	for (uint32_t i = 0U; i < len; i++) {
		M8(&USBD->USBD_CEPDAT_BYTE) = buf->data[i];
	}

	net_buf_pull(buf, len);
	udc_ep_set_busy(cfg, true);
	USBD->USBD_CEPTXCNT = len;
}

/* Handle control endpoint buffer enqueued by the USB stack */
static void udc_nct_ctrl_xfer(const struct device *dev, const uint8_t ep)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	struct udc_buf_info *bi;
	struct net_buf *buf;
	unsigned int key;

	/* Serialize against SETUP reception in the CEP ISR */
	key = irq_lock();

	/*
	 * A newer SETUP is waiting for the thread, the queued Data or Status
	 * stage buffers are obsolete and udc_setup_received() cancels them.
	 */
	if (atomic_get(&priv->setup_cnt) != 0) {
		goto out;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		goto out;
	}

	bi = udc_get_buf_info(buf);
	if (bi->setup) {
		goto out;
	}

	if (bi->status) {
		/*
		 * The controller NAKs the Status stage until NAKCLR is cleared,
		 * STSDONEIF reports completion of the Status stage.
		 */
		priv->status_out = USB_EP_DIR_IS_OUT(ep);
		USBD_SET_CEP_STATE(USBD_CEPCTL_NAKCLR);
		goto out;
	}

	if (USB_EP_DIR_IS_OUT(ep)) {
		/* Data OUT packet is reported by RXPKIF */
		USBD->USBD_CEPINTEN |= BIT(NCT_USBD_CEPINTEN_RXPKIEN);
	} else {
		udc_nct_ctrl_xfer_in(dev);
	}

out:
	irq_unlock(key);
}

static void udc_nct_ctrl_handle_setup(const struct device *dev,
				      const struct udc_nct_ctrl_evt *evt)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	const struct usb_setup_packet *setup = (const void *)evt->setup;

	/* Only the last received SETUP data is relevant */
	if (atomic_dec(&priv->setup_cnt) != 1) {
		return;
	}

	LOG_DBG("SETUP %02x %02x %04x %04x %u", setup->bmRequestType, setup->bRequest,
		sys_le16_to_cpu(setup->wValue), sys_le16_to_cpu(setup->wIndex),
		sys_le16_to_cpu(setup->wLength));

	if (USB_REQTYPE_GET_DIR(setup->bmRequestType) == USB_REQTYPE_DIR_TO_DEVICE) {
		priv->ctrl_out_rem = sys_le16_to_cpu(setup->wLength);
	} else {
		priv->ctrl_out_rem = 0U;
	}

	/* Control endpoint STALL is cleared by hardware on SETUP token */
	udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT)->stat.halted = false;
	udc_get_ep_cfg(dev, USB_CONTROL_EP_IN)->stat.halted = false;

	udc_setup_received(dev, evt->setup);
}

static void udc_nct_ctrl_handle_rxpk(const struct device *dev)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT);
	uint32_t len = USBD->USBD_CEPDATCNT & 0xFFFFUL;
	struct net_buf *buf;
	uint32_t room;
	int err = 0;

	buf = udc_buf_peek(cfg);
	if (buf == NULL || !udc_get_buf_info(buf)->data) {
		LOG_WRN("Control Data OUT without buffer, len %u", len);
		return;
	}

	room = MIN(net_buf_tailroom(buf), priv->ctrl_out_rem);
	if (len > room) {
		LOG_ERR("Control Data OUT overflow, len %u room %u", len, room);
		err = -EOVERFLOW;
	}

	for (uint32_t i = 0U; i < len; i++) {
		uint8_t byte = USBD->USBD_CEPDAT_BYTE;

		if (i < room) {
			net_buf_add_u8(buf, byte);
		}
	}

	priv->ctrl_out_rem -= MIN(len, room);
	if (err == 0 && priv->ctrl_out_rem != 0U && len == CEP_MAX_PKT_SIZE) {
		/* Wait for the next Data OUT packet */
		udc_nct_ctrl_xfer(dev, USB_CONTROL_EP_OUT);
		return;
	}

	buf = udc_buf_get(cfg);
	udc_submit_ep_event(dev, buf, err);
}

static void udc_nct_ctrl_handle_txpk(const struct device *dev)
{
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_CONTROL_EP_IN);
	struct net_buf *buf;

	if (!udc_ep_is_busy(cfg)) {
		return;
	}

	udc_ep_set_busy(cfg, false);
	buf = udc_buf_peek(cfg);
	if (buf == NULL || !udc_get_buf_info(buf)->data) {
		return;
	}

	if (buf->len != 0U || udc_ep_buf_has_zlp(buf)) {
		/* Continue with the next Data IN packet */
		udc_nct_ctrl_xfer(dev, USB_CONTROL_EP_IN);
		return;
	}

	buf = udc_buf_get(cfg);
	udc_submit_ep_event(dev, buf, 0);
}

static void udc_nct_ctrl_handle_stsdone(const struct device *dev)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	uint8_t ep = priv->status_out ? USB_CONTROL_EP_OUT : USB_CONTROL_EP_IN;
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, ep);
	struct net_buf *buf;

	buf = udc_buf_peek(cfg);
	if (buf == NULL || !udc_get_buf_info(buf)->status) {
		LOG_DBG("Status stage done without status buffer, ep 0x%02x", ep);
		return;
	}

	buf = udc_buf_get(cfg);
	udc_submit_ep_event(dev, buf, 0);
}

static void udc_nct_ctrl_handle_reset(const struct device *dev)
{
	const struct udc_nct_config *config = dev->config;
	struct udc_nct_data *priv = udc_get_private(dev);

	for (int i = 0; i < config->num_bidir_endpoints; i++) {
		config->ep_cfg_out[i].stat.halted = false;
		config->ep_cfg_in[i].stat.halted = false;
		nct_ep_set_busy(dev, config->ep_cfg_out[i].addr, false);
		nct_ep_set_busy(dev, config->ep_cfg_in[i].addr, false);
		priv->ep_data[i].in_batch_pkts = 0U;
	}

	/*
	 * Control endpoint buffers are kept across bus reset, obsolete Data
	 * and Status stage buffers are cancelled on the next SETUP.
	 */
	priv->ctrl_out_rem = 0U;
	USBD->USBD_FADDR = 0;
	usbd_reset_dma();
	usbd_flush_all_ep();
	udc_nct_reset_ep_ram_state(dev);
	/* Drop latched CEP/EP status bits from pre-reset transactions. */
	usbd_clear_all_ep_intsts();
	usbd_setup_control_pipe();
	USBD->USBD_GINTEN |= BIT(NCT_USBD_GINTEN_CEPIEN);

	if (udc_is_enabled(dev)) {
		udc_submit_event(dev, UDC_EVT_RESET, 0);
	}
}

static void udc_nct_ctrl_process_evt(const struct device *dev,
				     const struct udc_nct_ctrl_evt *evt)
{
	switch (evt->type) {
	case CTRL_EVT_SETUP:
		udc_nct_ctrl_handle_setup(dev, evt);
		break;
	case CTRL_EVT_RXPK:
		udc_nct_ctrl_handle_rxpk(dev);
		break;
	case CTRL_EVT_TXPK:
		udc_nct_ctrl_handle_txpk(dev);
		break;
	case CTRL_EVT_STSDONE:
		udc_nct_ctrl_handle_stsdone(dev);
		break;
	case CTRL_EVT_RESET:
		udc_nct_ctrl_handle_reset(dev);
		break;
	case CTRL_EVT_XFER:
		udc_nct_ctrl_xfer(dev, evt->ep);
		break;
	default:
		LOG_WRN("Unknown control event %u", evt->type);
		break;
	}
}

static void udc_nct_cep_isr(const struct device *dev)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	uint32_t irq = USBD->USBD_CEPINTSTS & USBD->USBD_CEPINTEN;
	struct udc_nct_ctrl_evt evt = {0};

	/* SETUPPKIF is cleared after the SETUP data is read */
	USBD->USBD_CEPINTSTS = irq & ~BIT(NCT_USBD_CEPINTSTS_SETUPPKIF);

	if (IS_BIT_SET(irq, NCT_USBD_CEPINTSTS_RXPKIF)) {
		/* Block Data OUT reception until next packet is requested */
		USBD->USBD_CEPINTEN &= ~BIT(NCT_USBD_CEPINTEN_RXPKIEN);
		evt.type = CTRL_EVT_RXPK;
		(void)udc_nct_ctrl_post(dev, &evt);
	}

	if (IS_BIT_SET(irq, NCT_USBD_CEPINTSTS_TXPKIF)) {
		evt.type = CTRL_EVT_TXPK;
		(void)udc_nct_ctrl_post(dev, &evt);
	}

	if (IS_BIT_SET(irq, NCT_USBD_CEPINTSTS_STSDONEIF)) {
		evt.type = CTRL_EVT_STSDONE;
		(void)udc_nct_ctrl_post(dev, &evt);
	}

	/*
	 * Data OUT received after SETUP does not set RXPKIF until SETUPPKIF is
	 * cleared, check SETUP as the last item.
	 */
	if (IS_BIT_SET(irq, NCT_USBD_CEPINTSTS_SETUPPKIF)) {
		/* Block Data OUT reception until Data OUT buffer is enqueued */
		USBD->USBD_CEPINTEN &= ~BIT(NCT_USBD_CEPINTEN_RXPKIEN);

		sys_put_le16(USBD->USBD_SETUP1_0, &evt.setup[0]);
		sys_put_le16(USBD->USBD_SETUP3_2, &evt.setup[2]);
		sys_put_le16(USBD->USBD_SETUP5_4, &evt.setup[4]);
		sys_put_le16(USBD->USBD_SETUP7_6, &evt.setup[6]);
		USBD->USBD_CEPINTSTS = BIT(NCT_USBD_CEPINTSTS_SETUPPKIF);

		evt.type = CTRL_EVT_SETUP;
		atomic_inc(&priv->setup_cnt);
		if (udc_nct_ctrl_post(dev, &evt) != 0) {
			atomic_dec(&priv->setup_cnt);
		}
	}
}

/**
 * @brief  USBD_SetEpBufAddr, Set Endpoint buffer address
 * @param[in]  u32Ep      Endpoint Number
 * @param[in]  u32Base    Buffer Start Address
 * @param[in]  u32Len     Buffer length
 * @retval None.
 */
__STATIC_INLINE void USBD_SetEpBufAddr(uint32_t u32Ep, uint32_t u32Base, uint32_t u32Len)
{
    if (u32Ep == CEP)
    {
        USBD->USBD_CEPBUFSTART = u32Base;
        USBD->USBD_CEPBUFEND   = u32Base + u32Len - 1ul;
    }
    else
    {
        USBD->EP[u32Ep].USBD_EPBUFSTART = u32Base;
        USBD->EP[u32Ep].USBD_EPBUFEND = u32Base + u32Len - 1ul;
    }
}



static void InitForHighSpeed(void)
{
    /* Control endpoint */
    USBD_SetEpBufAddr(CEP, CEP_BUF_BASE, CEP_MAX_PKT_SIZE);
}

/* static */ void InitForFullSpeed(void)
{
	InitForHighSpeed();
}

static void udc_nct_isr(const struct device *dev)
{
	volatile uint32_t IrqStL, IrqSt;
	struct udc_nct_ctrl_evt evt = { 0 };
	struct udc_nct_data *priv = udc_get_private(dev);
	k_spinlock_key_t state_key;

	/* get interrupt status */
	IrqStL = USBD->USBD_GINTSTS & USBD->USBD_GINTEN;
	/* Avoid log flood in ISR hot path; enable only for focused debugging. */
	LOG_DBG("isr: GINTSTS=0x%08x GINTEN=0x%08x", USBD->USBD_GINTSTS, USBD->USBD_GINTEN);
	if (!IrqStL) {
		return;
	}

	state_key = k_spin_lock(&priv->state_lock);

	bool enabled = udc_is_enabled(dev);	

	/* USB interrupt */
	if (IS_BIT_SET(IrqStL, NCT_USBD_GINTSTS_USBIF)) {
		/* Bus Status */
		IrqSt = USBD->USBD_BUSINTSTS & USBD->USBD_BUSINTEN;
#if defined(DBG_USBD_IRQ)		
		LOG_DBG("isr: BUSINTSTS=0x%08x BUSINTEN=0x%08x", IrqSt, USBD->USBD_BUSINTEN);
#endif

		/* SOF */
		if (IS_BIT_SET(IrqSt, NCT_USBD_BUSINTSTS_SOFIF)) {
			/* Clear Bus interrupt flag */
			USBD->USBD_BUSINTSTS = BIT(NCT_USBD_BUSINTSTS_SOFIF);
		}

		/* Reset */
		if (IS_BIT_SET(IrqSt, NCT_USBD_BUSINTSTS_RSTIF)) {
#if defined(DBG_USBD_IRQ)					
			LOG_DBG("reset_isr");
#endif
			evt.type = CTRL_EVT_RESET;
			(void)udc_nct_ctrl_post(dev, &evt);

			/* Clear Bus interrupt flag */
			USBD->USBD_BUSINTSTS = BIT(NCT_USBD_BUSINTSTS_RSTIF);
			k_spin_unlock(&priv->state_lock, state_key);
			return;
		}

		if (IS_BIT_SET(IrqSt, NCT_USBD_BUSINTSTS_RESUMEIF)) {
			if (enabled) {
				udc_submit_event(dev, UDC_EVT_RESUME, 0);
			}

			/* After resume, next meaningful transitions are suspend or reset. */
			USBD->USBD_BUSINTEN = BIT(NCT_USBD_BUSINTEN_RSTIEN) |
					      BIT(NCT_USBD_BUSINTEN_SUSPENDIEN);

			USBD->USBD_BUSINTSTS = BIT(NCT_USBD_BUSINTSTS_RESUMEIF);
		}

		if (IS_BIT_SET(IrqSt, NCT_USBD_BUSINTSTS_SUSPENDIF)) {
			if (enabled) {
				udc_submit_event(dev, UDC_EVT_SUSPEND, 0);
			}
			/* While suspended, wait for resume or reset. */
			USBD->USBD_BUSINTEN = BIT(NCT_USBD_BUSINTEN_RSTIEN) |
					      BIT(NCT_USBD_BUSINTEN_RESUMEIEN);
			USBD->USBD_BUSINTSTS = BIT(NCT_USBD_BUSINTSTS_SUSPENDIF);
		}

		if (IS_BIT_SET(IrqSt, NCT_USBD_BUSINTSTS_HISPDIF)) {
			USBD->USBD_BUSINTSTS = BIT(NCT_USBD_BUSINTSTS_HISPDIF);
		}

		if (IS_BIT_SET(IrqSt, NCT_USBD_BUSINTSTS_DMADONEIF)) {
			USBD->USBD_BUSINTSTS = BIT(NCT_USBD_BUSINTSTS_DMADONEIF);
        }

		if (IS_BIT_SET(IrqSt, NCT_USBD_BUSINTSTS_PHYCLKVLDIF)) {
			USBD->USBD_BUSINTSTS = BIT(NCT_USBD_BUSINTSTS_PHYCLKVLDIF);
		}

		if (IS_BIT_SET(IrqSt, NCT_USBD_BUSINTSTS_VBUSDETIF)) {
			/* Handle cable plug/unplug transition and clear latch. */
			if (!IS_BIT_SET(USBD->USBD_PHYCTL, NCT_USBD_PHYCTL_VBUSDET)) {
				USBD->USBD_PHYCTL &= ~BIT(NCT_USBD_PHYCTL_DPPUEN);
			} else {
				/*
				 * USBD->USBD_PHYCTL |= BIT(NCT_USBD_PHYCTL_PHYEN) |
				 *                      BIT(NCT_USBD_PHYCTL_DPPUEN);
				 */
			}

			USBD->USBD_BUSINTSTS = BIT(NCT_USBD_BUSINTSTS_VBUSDETIF);
		}
	}

	if (IS_BIT_SET(IrqStL, NCT_USBD_GINTSTS_CEPIF)) {
		udc_nct_cep_isr(dev);
	}

	for (uint8_t ep_hw = NCT_EP_HW_FIRST; ep_hw <= NCT_EP_HW_LAST; ep_hw++) {
		if (!IS_BIT_SET(IrqStL, (NCT_USBD_GINTSTS_EPAIF + ep_hw))) {
			continue;
		}

		volatile uint32_t epintsts_raw = USBD->EP[ep_hw].USBD_EPINTSTS;
		volatile uint32_t irq_ep = epintsts_raw & USBD->EP[ep_hw].USBD_EPINTEN;
		bool in = IS_BIT_SET(USBD->EP[ep_hw].USBD_EPCFG, NCT_USBD_EPCFG_EPDIR);
		uint8_t ep_addr = (ep_hw + 1U) | (in ? USB_EP_DIR_IN : USB_EP_DIR_OUT);
		struct net_buf *buf;

		/*
		 * Always clear ALL EPINTSTS bits (not just the enabled ones).
		 * Clearing only irq_ep leaves TXPKIF/INTKIF bits set which accumulate
		 * and cause spurious ISR re-entry when EPINTEN is re-armed for the
		 * next transfer.
		 */
		USBD->EP[ep_hw].USBD_EPINTSTS = epintsts_raw;
		if (!irq_ep) {
			continue;
		}

		if (!in) {
			LOG_DBG("EP%d OUT IRQ: raw=0x%08x en=0x%08x irq=0x%08x", ep_hw,
				epintsts_raw, USBD->EP[ep_hw].USBD_EPINTEN, irq_ep);
		}

#if defined(DBG_USBD_IRQ)		
		LOG_DBG("EP%d%s IRQ: raw=0x%08x en=0x%08x irq=0x%08x", ep_hw, in ? " IN" : " OUT", epintsts_raw, USBD->EP[ep_hw].USBD_EPINTEN, irq_ep);
#endif

		if (in && priv->ep_data[ep_hw + 1U].type == USBD_EP_CFG_TYPE_ISO) {
			int err;

			/*
			 * TXPKIF: the isochronous packet was sent. Complete the
			 * request and load the next packet right away, so that it
			 * is ready for the next frame.
			 */
			USBD->EP[ep_hw].USBD_EPINTEN = 0U;
			if (priv->ep_data[ep_hw + 1U].in_batch_pkts == 0U) {
				continue;
			}

			priv->ep_data[ep_hw + 1U].in_batch_pkts = 0U;
			nct_ep_set_busy(dev, ep_addr, false);
			buf = nct_buf_get(dev, ep_addr);
			if (buf != NULL) {
				udc_submit_ep_event(dev, buf, 0);
			}

			err = udc_nct_kick_ep(dev, udc_get_ep_cfg(dev, ep_addr));
			if (err != 0) {
				LOG_ERR("EP 0x%02x ISO IN: kick failed %d", ep_addr, err);
			}

			continue;
		}

		/*
		 * For bulk IN: INTKIF fires once per ACKed packet, not once per
		 * complete transfer. If FIFO still has data, more packets remain.
		 * Re-arm INTKIEN without popping the buffer so the transfer continues.
		 */
		if (in) {
			uint32_t remaining = USBD->EP[ep_hw].USBD_EPDATCNT & 0xFFFFul;

#if defined(DBG_USBD_IRQ)
			uint32_t ctl = USBD->EP[ep_hw].USBD_EPRSPCTL;
			LOG_DBG("EP%d IN: INTKIF with %u bytes remaining, EPRSPCTL=0x%08x",
				ep_hw, remaining, ctl);
#endif


			if (remaining > 0) {
#if defined(DBG_USBD_IRQ)
				LOG_DBG("EP%d IN: partial done, remaining=%u, re-arm INTKIEN",
					ep_hw, remaining);
#endif
				USBD->EP[ep_hw].USBD_EPINTSTS = BIT(NCT_USBD_EPINTSTS_INTKIF) |
							BIT(NCT_USBD_EPINTSTS_TXPKIF) |
							BIT(NCT_USBD_EPINTSTS_SHORTTXIF);
				USBD->EP[ep_hw].USBD_EPINTEN = BIT(NCT_USBD_EPINTEN_INTKIEN);
				continue;
			}

			/*
			 * INTKIF with empty endpoint FIFO means current HW transfer is done.
			 * Stop INTK IRQ here; next kick will re-enable when new TX is queued.
			 */
			USBD->EP[ep_hw].USBD_EPINTEN &= ~BIT(NCT_USBD_EPINTEN_INTKIEN);

			/*
			 * Batch-complete as many queued IN requests as were aggregated into
			 * the just-finished hardware transfer.
			 */
			uint8_t ep_idx = ep_hw + 1U;
			uint16_t done_pkts = priv->ep_data[ep_idx].in_batch_pkts;
			if (done_pkts == 0U) {
				/*
				 * No software request is associated with this INTKIF anymore
				 * (for example queue was purged/cancelled). Treat as spurious
				 * completion and stop IN-token IRQ storm until next kick.
				 */
				LOG_DBG("EP%d IN completion without queued batch, disable INTKIEN",
					ep_hw);
				USBD->EP[ep_hw].USBD_EPINTEN &= ~BIT(NCT_USBD_EPINTEN_INTKIEN);
				continue;
			}

			nct_ep_set_busy(dev, ep_addr, false);
			for (uint16_t i = 0U; i < done_pkts; i++) {
				buf = nct_buf_get(dev, ep_addr);
				if (buf == NULL) {
					LOG_WRN("EP%d IN completion: queue underrun (%u/%u), disable INTKIEN",
						ep_hw, (uint32_t)i + 1U, (uint32_t)done_pkts);
					USBD->EP[ep_hw].USBD_EPINTEN &= ~BIT(NCT_USBD_EPINTEN_INTKIEN);
					break;
				}

				udc_submit_ep_event(dev, buf, 0);
			}

			priv->ep_data[ep_idx].in_batch_pkts = 0U;
			continue;
		}

		buf = nct_buf_get(dev, ep_addr);
		if (buf == NULL) {
			/*
			 * No buffer queued for this endpoint yet.
			 * Keep busy state unchanged; software layer (thread queue pump
			 * or next enqueue) will re-kick when buffer becomes available.
			 * For IN endpoints, disable the interrupt to prevent the host's
			 * IN token from re-firing this ISR every poll cycle while there
			 * is no data (would starve the UDC thread).
			 */
			if (in) {
LOG_DBG("EP%d IN IRQ: no buffer, disable INT to avoid ISR flood", ep_hw);
				USBD->EP[ep_hw].USBD_EPINTEN &= ~BIT(NCT_USBD_EPINTEN_INTKIEN);
			}
			continue;
		}

		if (!in) {
			uint32_t len = USBD->EP[ep_hw].USBD_EPDATCNT & 0xFFFFul;
			int err;

			err = usbd_read_ep(ep_hw, buf, len);
			if (err != 0) {
				/* Drop the packet that does not fit, or the FIFO stays stuck. */
				usbd_flush_ep(ep_hw);
			}

			nct_ep_set_busy(dev, ep_addr, false);
			udc_submit_ep_event(dev, buf, err);

			while (err == 0) {
				uint32_t pending_len = USBD->EP[ep_hw].USBD_EPDATCNT & 0xFFFFul;

				if (pending_len == 0U) {
					break;
				}

				buf = nct_buf_get(dev, ep_addr);
				if (buf == NULL) {
					break;
				}

				err = usbd_read_ep(ep_hw, buf, pending_len);
				if (err != 0) {
					usbd_flush_ep(ep_hw);
				}

				udc_submit_ep_event(dev, buf, err);
			}

			continue;
		} else {
			/*
			 * FIFO empty: all packets for this transfer have been ACKed by host.
			 * Disable INTKIEN so host IN polling does not re-fire ISR.
			 */
#if defined(DBG_USBD_IRQ)		
			LOG_DBG("EP%d IN: all sent (FIFO empty), disabling INTKIEN, ep_addr=0x%02x",
				ep_hw, ep_addr);
#endif
			USBD->EP[ep_hw].USBD_EPINTEN &= ~BIT(NCT_USBD_EPINTEN_INTKIEN);
		}

		nct_ep_set_busy(dev, ep_addr, false);
		udc_submit_ep_event(dev, buf, 0);
	}

	k_spin_unlock(&priv->state_lock, state_key);
}



static void udc_nct_process_ep_queue(const struct device *dev,
				     struct udc_ep_config *cfg)
{
	struct net_buf *buf;
	int err;
	unsigned int lock_key;

	if (!cfg->stat.enabled) {
		return;
	}

	/*
	 * Do not pop the buffer here. The transfer completion path (ISR) owns
	 * nct_buf_get() when the HW transaction is done.
	 */
	buf = nct_buf_peek(dev, cfg->addr);
	if (buf == NULL) {
		return;
	}

	/* Serialize against the ISR, which also invokes udc_nct_kick_ep(). */
	lock_key = irq_lock();
	err = udc_nct_kick_ep_sync(dev, cfg);
	irq_unlock(lock_key);
	if (err != 0 && err != -EPERM) {
		LOG_WRN("submit ep 0x%02x event failed: %d", cfg->addr, err);
	}
}

/* Helper thread function for driver operations */
static ALWAYS_INLINE void udc_nct_thread_handler(void *const arg)
{
	const struct device *dev = (const struct device *)arg;
	const struct udc_nct_config *config = dev->config;
	struct udc_nct_data *priv = udc_get_private(dev);
	struct udc_nct_ctrl_evt evt;

	LOG_INF("UDC NCT driver %p thread started", dev);
	while (true) {
		if (k_msgq_get(&priv->ctrl_evt_msgq, &evt, K_MSEC(1)) == 0) {
			udc_nct_ctrl_process_evt(dev, &evt);

			/* Drain all control events queued up meanwhile */
			while (k_msgq_get(&priv->ctrl_evt_msgq, &evt, K_NO_WAIT) == 0) {
				udc_nct_ctrl_process_evt(dev, &evt);
			}
		}

		/* Control endpoint is driven by the control events only */
		for (int i = 1; i < config->num_bidir_endpoints; i++) {
			udc_nct_process_ep_queue(dev, &config->ep_cfg_out[i]);
			udc_nct_process_ep_queue(dev, &config->ep_cfg_in[i]);
		}
	}
}

/* UDC EP enqueue */
static int udc_nct_ep_enqueue(const struct device *dev,
				struct udc_ep_config *const cfg,
				struct net_buf *buf)
{
	int err;
	unsigned int lock_key;

	udc_buf_put(cfg, buf);

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		struct udc_nct_ctrl_evt evt = {
			.type = CTRL_EVT_XFER,
			.ep = cfg->addr,
		};

		return udc_nct_ctrl_post(dev, &evt);
	}

	if (cfg->stat.halted) {
		LOG_DBG("ep 0x%02x halted", cfg->addr);
		return 0;
	}

	/* Serialize against the ISR, which also invokes udc_nct_kick_ep(). */
	lock_key = irq_lock();
	err = udc_nct_kick_ep_sync(dev, cfg);
	irq_unlock(lock_key);
	if (err != 0 && err != -EPERM) {
		LOG_WRN("submit ep 0x%02x on enqueue failed: %d", cfg->addr, err);
	}

	return 0;
}

/* UDC EP dequeue */
static int udc_nct_ep_dequeue(const struct device *dev,
				struct udc_ep_config *const cfg)
{
	unsigned int lock_key;
	struct net_buf *buf;
	struct udc_nct_data *priv = udc_get_private(dev);
	uint8_t ep_idx = USB_EP_GET_IDX(cfg->addr);

	lock_key = irq_lock();

	if (USB_EP_DIR_IS_IN(cfg->addr) && ep_idx < NUM_OF_EP_MAX) {
		priv->ep_data[ep_idx].in_batch_pkts = 0U;
	}

	if (ep_idx != 0U && ep_idx < NUM_OF_EP_MAX &&
	    priv->ep_data[ep_idx].type == USBD_EP_CFG_TYPE_ISO) {
		/*
		 * An isochronous packet still in the packet buffer would be sent
		 * or delivered after its request was cancelled, drop it.
		 */
		if (usbd_ep_is_enabled(ep_idx)) {
			USBD->EP[ep_idx - 1].USBD_EPINTEN = 0U;
			usbd_flush_ep(ep_idx - 1U);
			USBD->EP[ep_idx - 1].USBD_EPINTSTS = 0x1FFF;
		}

		nct_ep_set_busy(dev, cfg->addr, false);
	}

	buf = nct_buf_get_all(dev, cfg->addr);
	if (buf) {
		udc_submit_ep_event(dev, buf, -ECONNABORTED);
	}

	irq_unlock(lock_key);

	return 0;
}

/*
 * Find the lowest free range of endpoint RAM, after the control endpoint
 * buffer, that does not overlap the RAM used by other enabled endpoints.
 */
static int udc_nct_ep_ram_alloc(const struct device *dev, const uint8_t ep_idx,
				const uint32_t size, uint32_t *const base)
{
	const struct udc_nct_config *config = dev->config;
	struct udc_nct_data *priv = udc_get_private(dev);
	uint32_t start = CEP_MAX_PKT_SIZE;
	bool moved;

	do {
		moved = false;

		for (uint8_t i = 1U; i < config->num_bidir_endpoints; i++) {
			const struct udc_nct_ep_data *ep_data = &priv->ep_data[i];
			uint32_t end = ep_data->ram_base + ep_data->ram_len;

			if (i == ep_idx || ep_data->ram_len == 0U) {
				continue;
			}

			if (start < end && ep_data->ram_base < start + size) {
				start = end;
				moved = true;
			}
		}
	} while (moved && start + size <= USB_RAM_SIZE);

	if (start + size > USB_RAM_SIZE) {
		return -ENOMEM;
	}

	*base = start;

	return 0;
}

/* UDC EP enable */
static int udc_nct_ep_enable(const struct device *dev,
			       struct udc_ep_config *const cfg)
{
	struct udc_nct_data *priv = udc_get_private(dev);
	uint8_t ep = cfg->addr;
	uint8_t ep_idx = USB_EP_GET_IDX(ep);
	uint16_t mps = udc_mps_ep_size(cfg);
	uint32_t ep_type;
	uint32_t ep_dir;
	bool is_in;
	uint32_t ram_base;
	uint32_t ram_end;
	int err;

	LOG_INF("Enable ep 0x%02x", cfg->addr);

	if (ep_idx >= NUM_OF_EP_MAX) {
		return -EINVAL;
	}

	if (ep_idx == 0U) {
		/* Reserve CEP shared RAM [0..63] for control endpoint. */
		if (!priv->cep_ram_ready) {
			usbd_set_ep_buf_addr(NCT_EP_CEP, CEP_BUF_BASE, CEP_MAX_PKT_SIZE);
			priv->cep_ram_ready = true;
		}

		return 0;
	}

	switch (cfg->attributes & USB_EP_TRANSFER_TYPE_MASK) {
	case USB_EP_TYPE_BULK:
		ep_type = USBD_EP_CFG_TYPE_BULK;
		break;
	case USB_EP_TYPE_INTERRUPT:
		ep_type = USBD_EP_CFG_TYPE_INT;
		break;
	case USB_EP_TYPE_ISO:
		ep_type = USBD_EP_CFG_TYPE_ISO;
		break;
	default:
		return -EINVAL;
	}

	/* Determine endpoint direction based on address */
	ep_dir = (ep & USB_EP_DIR_MASK) ? USBD_EP_CFG_DIR_IN : USBD_EP_CFG_DIR_OUT;
	is_in = USB_EP_DIR_IS_IN(ep);

	if (mps == 0U) {
		/*
		 * Zero bandwidth endpoint, e.g. isochronous alternate setting 0.
		 * Do not allocate endpoint RAM and keep the hardware endpoint
		 * disabled, only the logical endpoint state is enabled.
		 */
		priv->ep_data[ep_idx].mps = 0U;
		priv->ep_data[ep_idx].in_batch_pkts = 0U;
		priv->ep_data[ep_idx].ram_base = 0U;
		priv->ep_data[ep_idx].ram_len = 0U;
		priv->ep_data[ep_idx].type = ep_type;
		LOG_INF("EP 0x%02x enabled with zero MPS", ep);

		return 0;
	}

	uint32_t buf_size;	
#if (UDC_NCT_EP_RAM_ALLOC_STRATEGY == UDC_NCT_EP_RAM_ALLOC_AVG_BY_COUNT)
	buf_size = (USB_RAM_SIZE - CEP_MAX_PKT_SIZE) / UDC_NCT_EP_RAM_AVG_NON_CTRL_EP_COUNT;
#else
	if (is_in) {
		buf_size = mps * UDC_NCT_EP_RAM_MULTIPLIER;
	} else {
		buf_size = mps;
	}
#endif

	if (buf_size < mps) {
		LOG_ERR("EP 0x%02x: buf_size %u < mps %u", ep, buf_size, mps);
		return -EINVAL;
	}

	err = udc_nct_ep_ram_alloc(dev, ep_idx, buf_size, &ram_base);
	if (err != 0) {
		LOG_ERR("EP 0x%02x: no free endpoint RAM for %u bytes", ep,
			buf_size);
		return err;
	}

	ram_end = ram_base + buf_size - 1U;

	usbd_set_ep_buf_addr(ep_idx, ram_base, buf_size);
	usbd_set_ep_max_payload(ep_idx, mps);
	usbd_config_ep(ep_idx, ep_type, ep_dir);
	USBD->EP[ep_idx - 1].USBD_EPCFG |= BIT(NCT_USBD_EPCFG_EPEN);

	priv->ep_data[ep_idx].mps = mps;
	priv->ep_data[ep_idx].in_batch_pkts = 0U;
	priv->ep_data[ep_idx].ram_base = ram_base;
	priv->ep_data[ep_idx].ram_len = buf_size;
	priv->ep_data[ep_idx].type = ep_type;

	LOG_INF("EP 0x%02x RAM range: [%u..%u] (%u bytes, mps=%u)",
		ep, ram_base, ram_end, buf_size, mps);

	USBD->USBD_GINTEN |= (BIT(ep_idx) << 1);
	(void)udc_nct_kick_ep_sync(dev, cfg);

	return 0;
}

/* UDC EP disable */
static int udc_nct_ep_disable(const struct device *dev,
				struct udc_ep_config *const cfg)
{
	uint8_t ep_idx = USB_EP_GET_IDX(cfg->addr);
	struct udc_nct_data *priv = udc_get_private(dev);

	LOG_DBG("Disable ep 0x%02x", cfg->addr);
	if (ep_idx >= NUM_OF_EP_MAX) {
		return -EINVAL;
	}

	if (ep_idx == 0U) {
		USBD->USBD_CEPINTSTS = 0x1FFF;
		USBD->USBD_CEPINTEN = 0;
		return 0;
	}

	if (USB_EP_DIR_IS_IN(cfg->addr) && ep_idx < NUM_OF_EP_MAX) {
		priv->ep_data[ep_idx].in_batch_pkts = 0U;
	}

	USBD->EP[ep_idx - 1].USBD_EPINTSTS = 0x1FFF;
	USBD->EP[ep_idx - 1].USBD_EPINTEN = 0;
	if (priv->ep_data[ep_idx].type == USBD_EP_CFG_TYPE_ISO) {
		/* Do not leave a stale isochronous packet in the packet buffer. */
		if (usbd_ep_is_enabled(ep_idx)) {
			usbd_flush_ep(ep_idx - 1U);
		}

		nct_ep_set_busy(dev, cfg->addr, false);
	}

	USBD->EP[ep_idx - 1].USBD_EPCFG &= ~BIT(NCT_USBD_EPCFG_EPEN);

	/* Release the endpoint RAM range for reuse */
	priv->ep_data[ep_idx].mps = 0U;
	priv->ep_data[ep_idx].ram_base = 0U;
	priv->ep_data[ep_idx].ram_len = 0U;

	return 0;
}

/* UDC EP set halt */
static int udc_nct_ep_set_halt(const struct device *dev,
				 struct udc_ep_config *const cfg)
{
	LOG_DBG("Set halt ep 0x%02x", cfg->addr);

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		/*
		 * Control endpoint STALL, NAKCLR is cleared at the same time and
		 * the STALL is cleared by hardware on the next SETUP token.
		 */
		USBD_SET_CEP_STATE(USBD_CEPCTL_STALL);
		return 0;
	}

	cfg->stat.halted = true;

	return 0;
}

/* UDC EP clear halt */
static int udc_nct_ep_clear_halt(const struct device *dev,
				   struct udc_ep_config *const cfg)
{
	LOG_DBG("Clear halt ep 0x%02x", cfg->addr);

	cfg->stat.halted = false;

	return 0;
}

/* UDC set address */
static int udc_nct_set_address(const struct device *dev, const uint8_t addr)
{
	LOG_DBG("Set new address %u for %p", addr, dev);
	USBD->USBD_FADDR = addr;

	return 0;
}

/* UDC host wakeup */
static int udc_nct_host_wakeup(const struct device *dev)
{
	LOG_DBG("Remote wakeup from %p", dev);

	return 0;
}

/* UDC device speed */
static enum udc_bus_speed udc_nct_device_speed(const struct device *dev)
{
	struct udc_data *data = dev->data;

	return data->caps.hs ? UDC_BUS_SPEED_HS : UDC_BUS_SPEED_FS;
}

/* UDC enable device */
static int udc_nct_enable(const struct device *dev)
{
	const struct udc_nct_config *config = dev->config;

	LOG_DBG("Enable device %p", dev);

	usbd_reset_dma();
	usbd_flush_all_ep();

	USBD->USBD_FADDR = 0;
	USBD->USBD_OPER = (config->speed_idx == 2) ? BIT(NCT_USBD_OPER_HISPDEN) : 0;

	/* Drop stale CEP/EP and bus status before enabling interrupts */
	usbd_clear_all_ep_intsts();
	USBD->USBD_BUSINTSTS = USBD->USBD_BUSINTSTS;

	usbd_setup_control_pipe();

	USBD->USBD_BUSINTEN = BIT(NCT_USBD_BUSINTEN_RESUMEIEN) |
			      BIT(NCT_USBD_BUSINTEN_SUSPENDIEN) |
			      BIT(NCT_USBD_BUSINTEN_RSTIEN) |
			      BIT(NCT_USBD_BUSINTEN_VBUSDETIEN);

	USBD->USBD_GINTEN = BIT(NCT_USBD_GINTEN_USBIEN) | BIT(NCT_USBD_GINTEN_CEPIEN);

	irq_enable(DT_INST_IRQN(0));

	/* Controller is ready, enable pull-up to signal presence to host. */
	USBD->USBD_PHYCTL |= BIT(NCT_USBD_PHYCTL_DPPUEN);

	LOG_DBG("enable: GINTEN 0x%08x BUSINTEN 0x%08x OPER 0x%08x PHYCTL 0x%08x",
		USBD->USBD_GINTEN, USBD->USBD_BUSINTEN, USBD->USBD_OPER, USBD->USBD_PHYCTL);

	return 0;
}

/* UDC disable device */
static int udc_nct_disable(const struct device *dev)
{
	LOG_DBG("Disable device %p", dev);
	irq_disable(DT_INST_IRQN(0));
	
	USBD->USBD_PHYCTL &= ~BIT(NCT_USBD_PHYCTL_PHYEN);
	USBD->USBD_PHYCTL &= ~BIT(NCT_USBD_PHYCTL_DPPUEN);

	return 0;
}

/* UDC init */
static int udc_nct_init(const struct device *dev)
{
	/* Init endpoint for Control Pipe */
	if (udc_ep_enable_internal(dev, 
			USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL, CEP_MAX_PKT_SIZE, 0)) {
		LOG_ERR("Failed to enable control endpoint OUT");
		return -EIO;
	}

	if (udc_ep_enable_internal(dev, 
			USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL, CEP_MAX_PKT_SIZE, 0)) {
		LOG_ERR("Failed to enable control endpoint IN");
		return -EIO;
	}

	return 0;
}

/* UDC shutdown */
static int udc_nct_shutdown(const struct device *dev)
{
	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT)) {
		LOG_ERR("Failed to disable control endpoint OUT");
		return -EIO;
	}

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_IN)) {
		LOG_ERR("Failed to disable control endpoint IN");
		return -EIO;
	}

	return 0;
}

/* UDC preinit driver */
static int udc_nct_driver_preinit(const struct device *dev)
{
	const struct udc_nct_config *config = dev->config;
	struct udc_data *data = dev->data;
	struct udc_nct_data *priv = udc_get_private(dev);
	int err;

	uint64_t st;

	/*
	 * Pin configuration selects the USB PHY clock source, the clock source
	 * must be switched before the PHY is enabled.
	 */
	err = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
	if (err != 0 && err != -ENOENT) {
		LOG_ERR("Failed to apply pinctrl state: %d", err);
		return err;
	}

	/* Enable USB PHY and drive SE0 */
	USBD->USBD_PHYCTL = BIT(NCT_USBD_PHYCTL_PHYEN);

	/* Wait PHY clock ready */
	/* Don't access other USBD registers */
	st = k_uptime_get();
	while (1) {
		if (k_uptime_get() - st > NCT_USB_PHY_TIMEOUT) {
			LOG_ERR("Timeout: USB PHY!");
			return -ETIMEDOUT;
		}

		USBD->EP[EPA].USBD_EPMPS = 0x20;
		if (USBD->EP[EPA].USBD_EPMPS == 0x20ul) {
			USBD->EP[EPA].USBD_EPMPS = 0x0ul;
			break;
		}
	}

	priv->cep_ram_ready = false;
	atomic_clear(&priv->setup_cnt);

	k_msgq_init(&priv->ctrl_evt_msgq, priv->ctrl_evt_msgq_buffer,
		    sizeof(struct udc_nct_ctrl_evt), NCT_CTRL_EVT_Q_LEN);

	data->caps.rwup = true;
	data->caps.out_ack = false;
	data->caps.addr_before_status = false;
	data->caps.mps0 = UDC_MPS0_64;	/* control pipe max packet size */
	
	/*
	 * Non-control endpoints support a maximum packet size up to 1024
	 * bytes (EPMPS[10:0]); report the USB specification limit per speed.
	 */
	uint16_t mps = 1023;

	if (config->speed_idx == 2) {
		data->caps.hs = true;
		mps = 1024;
	}

	/* Init OUT endpoint configurations and register with UDC core */
	int i;
	for (i = 0; i < config->num_bidir_endpoints; i++) {
		config->ep_cfg_out[i].caps.out = 1;
		if (i == 0) {
			config->ep_cfg_out[i].caps.control = 1;
			config->ep_cfg_out[i].caps.mps = CEP_MAX_PKT_SIZE;
		} else if ((i & BIT(0))) {
			continue;
		} else {
			/* NCT driver rule: non-control even endpoint numbers are OUT only. */
			config->ep_cfg_out[i].caps.bulk = 1;
			config->ep_cfg_out[i].caps.interrupt = 1;
			config->ep_cfg_out[i].caps.iso = 1;
			config->ep_cfg_out[i].caps.mps = mps;
		}

		config->ep_cfg_out[i].addr = USB_EP_DIR_OUT | i;
		err = udc_register_ep(dev, &config->ep_cfg_out[i]);
		if (err != 0) {
			LOG_ERR("Failed to register OUT endpoint");
			return err;
		}
	}

	/* Init IN endpoint configurations and register with UDC core */
	for (i = 0; i < config->num_bidir_endpoints; i++) {
		config->ep_cfg_in[i].caps.in = 1;
		if (i == 0) {
			config->ep_cfg_in[i].caps.control = 1;
			config->ep_cfg_in[i].caps.mps = 64;
		} else if ((i & BIT(0)) == 0) {
			continue;
		} else {
			/* NCT driver rule: non-control odd endpoint numbers are IN only. */
			config->ep_cfg_in[i].caps.bulk = 1;
			config->ep_cfg_in[i].caps.interrupt = 1;
			config->ep_cfg_in[i].caps.iso = 1;
			config->ep_cfg_in[i].caps.mps = mps;
		}

		config->ep_cfg_in[i].addr = USB_EP_DIR_IN | i;
		err = udc_register_ep(dev, &config->ep_cfg_in[i]);
		if (err != 0) {
			LOG_ERR("Failed to register IN endpoint");
			return err;
		}
	}

	IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority), udc_nct_isr, DEVICE_DT_INST_GET(0), 0);

	/*
	 * Start bottom-half thread: process control events queued by ISR and
	 * keep non-control endpoint queue pumping.
	 */
	config->make_thread(dev);
	LOG_INF("Device %p (max. speed %d)", dev, config->speed_idx);

	return 0;
}

/* UDC lock */
static void udc_nct_lock(const struct device *dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

/* UDC unlock */
static void udc_nct_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
}

/* UDC API structure */
static const struct udc_api udc_nct_api = {
	.lock = udc_nct_lock,
	.unlock = udc_nct_unlock,
	.device_speed = udc_nct_device_speed,
	.init = udc_nct_init,
	.enable = udc_nct_enable,
	.disable = udc_nct_disable,
	.shutdown = udc_nct_shutdown,
	.set_address = udc_nct_set_address,
	.host_wakeup = udc_nct_host_wakeup,
	.ep_enable = udc_nct_ep_enable,
	.ep_disable = udc_nct_ep_disable,
	.ep_set_halt = udc_nct_ep_set_halt,
	.ep_clear_halt = udc_nct_ep_clear_halt,
	.ep_enqueue = udc_nct_ep_enqueue,
	.ep_dequeue = udc_nct_ep_dequeue,
};

/* Device definition macro */
#define UDC_NCT_DEVICE_DEFINE(n)					\
	PINCTRL_DT_INST_DEFINE(n);					\
									\
	K_THREAD_STACK_DEFINE(udc_nct_stack_##n,			\
			CONFIG_UDC_NCT_THREAD_STACK_SIZE);	\
									\
	static void udc_nct_thread_##n(void *dev, void *arg1,	\
					 void *arg2)			\
	{								\
		udc_nct_thread_handler(dev);			\
	}								\
									\
	static void udc_nct_make_thread_##n(const struct device *dev) \
	{								\
		struct udc_nct_data *priv = udc_get_private(dev);	\
									\
		k_thread_create(&priv->thread_data,			\
				udc_nct_stack_##n,			\
				K_THREAD_STACK_SIZEOF(			\
					udc_nct_stack_##n),		\
				udc_nct_thread_##n,			\
				(void *)dev, NULL, NULL,		\
				K_PRIO_COOP(8),				\
				K_ESSENTIAL,				\
				K_NO_WAIT);				\
		k_thread_name_set(&priv->thread_data, dev->name);	\
	}								\
									\
	static struct udc_ep_config					\
		ep_cfg_out_##n[DT_INST_PROP(n, num_bidir_endpoints)]; \
	static struct udc_ep_config					\
		ep_cfg_in_##n[DT_INST_PROP(n, num_bidir_endpoints)];  \
									\
	static const struct udc_nct_config udc_nct_config_##n = { \
		.ep_cfg_out = ep_cfg_out_##n,				\
		.ep_cfg_in = ep_cfg_in_##n,				\
		.pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),		\
		.make_thread = udc_nct_make_thread_##n,			\
		.num_bidir_endpoints = DT_INST_PROP(n, 		\
						num_bidir_endpoints), \
		.speed_idx = DT_INST_ENUM_IDX_OR(n, maximum_speed, 1),	\
	};								\
									\
	static struct udc_nct_data udc_priv_##n = {		\
	};								\
									\
	static struct udc_data udc_data_##n = {				\
		.mutex = Z_MUTEX_INITIALIZER(udc_data_##n.mutex),	\
		.priv = &udc_priv_##n,					\
	};								\
									\
	DEVICE_DT_INST_DEFINE(n, udc_nct_driver_preinit, NULL,	\
			      &udc_data_##n,				\
			      &udc_nct_config_##n,			\
			      POST_KERNEL,				\
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE,	\
			      &udc_nct_api);

DT_INST_FOREACH_STATUS_OKAY(UDC_NCT_DEVICE_DEFINE)
