/*
 * Copyright (c) 2026 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * USB host controller (UHC) driver for the Nuvoton NCT OHCI compatible
 * USB 1.1 host controller.
 *
 * The driver supports control, bulk and interrupt transfers to a single
 * device connected directly to one of the root hub ports. Each pending
 * transfer gets its own endpoint descriptor (ED) and its own chain of
 * general transfer descriptors (TDs). Endpoint descriptors are linked behind
 * static, always skipped anchor EDs, so the list head registers of the
 * controller are written only once. The data toggle of bulk and interrupt
 * endpoints is kept in a table and loaded into the ED toggle carry when a
 * transfer is started.
 */

#include "uhc_common.h"

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/usb/uhc.h>
#include <zephyr/usb/usb_ch9.h>
#include <soc.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(uhc_nct, CONFIG_UHC_DRIVER_LOG_LEVEL);

#define DT_DRV_COMPAT nuvoton_nct_uhc

/*
 * Data structures shared with the controller are statically allocated, only
 * one controller instance is supported.
 */
BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) <= 1,
	     "Only one NCT USB host controller instance is supported");

/* OHCI operational registers */
#define OHCI_HC_REVISION		0x00
#define OHCI_HC_CONTROL			0x04
#define OHCI_HC_COMMAND_STATUS		0x08
#define OHCI_HC_INT_STATUS		0x0C
#define OHCI_HC_INT_ENABLE		0x10
#define OHCI_HC_INT_DISABLE		0x14
#define OHCI_HC_HCCA			0x18
#define OHCI_HC_CONTROL_HEAD_ED		0x20
#define OHCI_HC_CONTROL_CURRENT_ED	0x24
#define OHCI_HC_BULK_HEAD_ED		0x28
#define OHCI_HC_BULK_CURRENT_ED		0x2C
#define OHCI_HC_FM_INTERVAL		0x34
#define OHCI_HC_FM_NUMBER		0x3C
#define OHCI_HC_PERIODIC_START		0x40
#define OHCI_HC_LS_THRESHOLD		0x44
#define OHCI_HC_RH_DESCRIPTOR_A		0x48
#define OHCI_HC_RH_DESCRIPTOR_B		0x4C
#define OHCI_HC_RH_STATUS		0x50
#define OHCI_HC_RH_PORT_STATUS(n)	(0x54 + ((n) * 4))
/* Nuvoton specific PHY configuration register */
#define NCT_HC_CONFIG4			0x20C

/* HcControl */
#define OHCI_CTRL_CBSR_MASK		GENMASK(1, 0)
#define OHCI_CTRL_PLE			BIT(2)
#define OHCI_CTRL_IE			BIT(3)
#define OHCI_CTRL_CLE			BIT(4)
#define OHCI_CTRL_BLE			BIT(5)
#define OHCI_CTRL_HCFS_MASK		GENMASK(7, 6)
#define OHCI_CTRL_HCFS_RESET		0U
#define OHCI_CTRL_HCFS_RESUME		1U
#define OHCI_CTRL_HCFS_OPERATIONAL	2U
#define OHCI_CTRL_HCFS_SUSPEND		3U
#define OHCI_CTRL_LISTS			(OHCI_CTRL_PLE | OHCI_CTRL_CLE | OHCI_CTRL_BLE)

/* HcCommandStatus */
#define OHCI_CMD_HCR			BIT(0)
#define OHCI_CMD_CLF			BIT(1)
#define OHCI_CMD_BLF			BIT(2)

/* HcInterruptStatus, HcInterruptEnable and HcInterruptDisable */
#define OHCI_INT_SO			BIT(0)
#define OHCI_INT_WDH			BIT(1)
#define OHCI_INT_SF			BIT(2)
#define OHCI_INT_RD			BIT(3)
#define OHCI_INT_UE			BIT(4)
#define OHCI_INT_FNO			BIT(5)
#define OHCI_INT_RHSC			BIT(6)
#define OHCI_INT_OC			BIT(30)
#define OHCI_INT_MIE			BIT(31)
#define OHCI_INT_ALL			(OHCI_INT_SO | OHCI_INT_WDH | OHCI_INT_SF | \
					 OHCI_INT_RD | OHCI_INT_UE | OHCI_INT_FNO | \
					 OHCI_INT_RHSC | OHCI_INT_OC)

/* HcFmInterval, values for a 1 ms frame of 12000 bit times */
#define OHCI_FM_INTERVAL_FI		11999U
#define OHCI_FM_INTERVAL_FSMPS		((6U * (OHCI_FM_INTERVAL_FI - 210U)) / 7U)
#define OHCI_FM_INTERVAL_FIT		BIT(31)
#define OHCI_PERIODIC_START		((OHCI_FM_INTERVAL_FI * 9U) / 10U)
#define OHCI_LS_THRESHOLD		0x628U

/* HcRhDescriptorA */
#define OHCI_RHA_NDP_MASK		GENMASK(7, 0)
#define OHCI_RHA_PSM			BIT(8)
#define OHCI_RHA_NPS			BIT(9)
#define OHCI_RHA_POTPGT_MASK		GENMASK(31, 24)

/* HcRhStatus */
#define OHCI_RHS_LPS			BIT(0)
#define OHCI_RHS_LPSC			BIT(16)

/* HcRhPortStatus */
#define OHCI_PORT_CCS			BIT(0)
#define OHCI_PORT_PES			BIT(1)
#define OHCI_PORT_PSS			BIT(2)
#define OHCI_PORT_POCI			BIT(3)
#define OHCI_PORT_PRS			BIT(4)
#define OHCI_PORT_LSDA			BIT(9)
#define OHCI_PORT_CSC			BIT(16)
#define OHCI_PORT_PESC			BIT(17)
#define OHCI_PORT_PSSC			BIT(18)
#define OHCI_PORT_OCIC			BIT(19)
#define OHCI_PORT_PRSC			BIT(20)
#define OHCI_PORT_CHANGES		(OHCI_PORT_CSC | OHCI_PORT_PESC | OHCI_PORT_PSSC | \
					 OHCI_PORT_OCIC | OHCI_PORT_PRSC)

/* HcConfig4 */
#define NCT_CONFIG4_OP_MODE_MASK	GENMASK(7, 6)
#define NCT_CONFIG4_DPPULLDOWN		BIT(4)
#define NCT_CONFIG4_DMPULLDOWN		BIT(3)

/* Endpoint descriptor control field */
#define OHCI_ED_FA_MASK			GENMASK(6, 0)
#define OHCI_ED_EN_MASK			GENMASK(10, 7)
#define OHCI_ED_D_MASK			GENMASK(12, 11)
#define OHCI_ED_D_TD			0U
#define OHCI_ED_S			BIT(13)
#define OHCI_ED_K			BIT(14)
#define OHCI_ED_MPS_MASK		GENMASK(26, 16)
/* Endpoint descriptor TD queue head pointer field */
#define OHCI_ED_HEADP_H			BIT(0)
#define OHCI_ED_HEADP_C			BIT(1)
#define OHCI_ED_PTR_MASK		GENMASK(31, 4)

/* General transfer descriptor control field */
#define OHCI_TD_R			BIT(18)
#define OHCI_TD_DP_MASK			GENMASK(20, 19)
#define OHCI_TD_DP_SETUP		0U
#define OHCI_TD_DP_OUT			1U
#define OHCI_TD_DP_IN			2U
#define OHCI_TD_DI_MASK			GENMASK(23, 21)
#define OHCI_TD_DI_NONE			7U
#define OHCI_TD_T_MASK			GENMASK(25, 24)
#define OHCI_TD_T_CARRY			0U
#define OHCI_TD_T_DATA0			2U
#define OHCI_TD_T_DATA1			3U
#define OHCI_TD_EC_MASK			GENMASK(27, 26)
#define OHCI_TD_CC_MASK			GENMASK(31, 28)

/* Condition codes */
#define OHCI_CC_NOERROR			0x0U
#define OHCI_CC_CRC			0x1U
#define OHCI_CC_BITSTUFFING		0x2U
#define OHCI_CC_DATATOGGLEMISMATCH	0x3U
#define OHCI_CC_STALL			0x4U
#define OHCI_CC_DEVICENOTRESPONDING	0x5U
#define OHCI_CC_PIDCHECKFAILURE		0x6U
#define OHCI_CC_UNEXPECTEDPID		0x7U
#define OHCI_CC_DATAOVERRUN		0x8U
#define OHCI_CC_DATAUNDERRUN		0x9U
#define OHCI_CC_BUFFEROVERRUN		0xCU
#define OHCI_CC_BUFFERUNDERRUN		0xDU
#define OHCI_CC_NOTACCESSED		0xFU

/* A general TD buffer may cross one 4 KiB page boundary, use one page per TD */
#define OHCI_TD_MAX_LEN			4096U
#define OHCI_NUM_INTS			32U
#define OHCI_NUM_PORTS_MAX		2U

#define NCT_HC_RESET_TIMEOUT_US		100U
#define NCT_PORT_RESET_TIMEOUT_MS	50U
/* USB 2.0, 7.1.7.3 connect debounce interval */
#define NCT_CONNECT_DEBOUNCE_MS		100U
/* USB 2.0, 7.1.7.5 reset recovery time */
#define NCT_RESET_RECOVERY_MS		10U
/* USB 2.0, 7.1.7.7 resume signaling duration */
#define NCT_RESUME_SIGNALING_MS		20U
/* USB 2.0, 9.2.6.3 set address recovery interval */
#define NCT_SET_ADDRESS_RECOVERY_MS	2U
/*
 * Endpoint descriptors removed from a list are freed after the next start of
 * frame. If some TDs may still be on the controller done queue, wait for the
 * done queue write back, at most this number of frames.
 */
#define NCT_RECLAIM_MAX_FRAMES		64U

/* Driver thread events */
#define NCT_EVT_WDH			BIT(0)
#define NCT_EVT_RHSC			BIT(1)
#define NCT_EVT_SF			BIT(2)
#define NCT_EVT_UE			BIT(3)
#define NCT_EVT_RD			BIT(4)
#define NCT_EVT_XFER			BIT(5)

/* Host Controller Communication Area */
struct ohci_hcca {
	uint32_t int_table[OHCI_NUM_INTS];
	uint16_t frame_number;
	uint16_t pad1;
	uint32_t done_head;
	uint8_t reserved[120];
} __packed;

BUILD_ASSERT(sizeof(struct ohci_hcca) == 256, "Wrong HCCA size");

/* Endpoint descriptor, hardware part */
struct ohci_hw_ed {
	uint32_t ctrl;
	uint32_t tailp;
	uint32_t headp;
	uint32_t nexted;
};

/* General transfer descriptor, hardware part */
struct ohci_hw_td {
	uint32_t ctrl;
	uint32_t cbp;
	uint32_t nexttd;
	uint32_t be;
};

enum nct_ed_state {
	NCT_ED_FREE = 0,
	NCT_ED_ANCHOR,
	NCT_ED_ACTIVE,
	NCT_ED_UNLINKED,
};

struct nct_ed {
	/* Must be the first member, the controller accesses only this part */
	volatile struct ohci_hw_ed hw;
	/* Software list of the endpoint descriptors behind an anchor */
	struct nct_ed *next;
	struct uhc_transfer *xfer;
	/* First TD of the transfer, TDs are linked by sw_next */
	struct nct_td *td_head;
	/* Dummy TD at the tail of the TD queue */
	struct nct_td *td_tail;
	/* Value of the SOF counter when the ED was removed from the list */
	uint32_t unlink_sof;
	uint8_t state;
	uint8_t addr;
	uint8_t ep;
	bool aborted;
} __aligned(32);

struct nct_td {
	/* Must be the first member, the controller accesses only this part */
	volatile struct ohci_hw_td hw;
	struct nct_td *sw_next;
	/* Buffer start address and length, used to calculate actual length */
	uint32_t buf_start;
	uint16_t len;
	bool in_use;
	/* TD was returned by the controller on the done queue */
	volatile bool done;
} __aligned(32);

struct uhc_nct_config {
	mm_reg_t base;
	mm_reg_t scfg_base;
	const struct pinctrl_dev_config *pcfg;
	void (*irq_config_func)(const struct device *dev);
	void (*make_thread)(const struct device *dev);
	unsigned int irq;
};

struct uhc_nct_data {
	const struct device *dev;
	struct k_thread thread_data;
	struct k_event events;
	/* Number of SOF interrupts, used to free unlinked EDs */
	atomic_t sof_count;
	/* Root hub port with the connected device or -1 */
	int port;
	uint8_t num_ports;
	bool ls_device;
	bool suspended;
	/* Data toggle bit map per device address, IN endpoints use bit 16 + n */
	uint32_t toggle[128];
};

/* Memory shared with the controller, the HCCA must be 256 bytes aligned */
static struct ohci_hcca nct_hcca __aligned(256);
static struct nct_ed nct_ed_ctrl_anchor;
static struct nct_ed nct_ed_bulk_anchor;
static struct nct_ed nct_ed_intr_anchor;
static struct nct_ed nct_ed_pool[CONFIG_UHC_NCT_MAX_EDS];
static struct nct_td nct_td_pool[CONFIG_UHC_NCT_MAX_TDS];

static inline uint32_t nct_read(const struct device *dev, const uint32_t reg)
{
	const struct uhc_nct_config *config = dev->config;

	return sys_read32(config->base + reg);
}

static inline void nct_write(const struct device *dev, const uint32_t reg,
			     const uint32_t val)
{
	const struct uhc_nct_config *config = dev->config;

	sys_write32(val, config->base + reg);
}

static inline uint32_t nct_ptr(const volatile void *ptr)
{
	return (uint32_t)(uintptr_t)ptr;
}

static void nct_set_hcfs(const struct device *dev, const uint32_t hcfs)
{
	uint32_t ctrl = nct_read(dev, OHCI_HC_CONTROL);

	ctrl &= ~OHCI_CTRL_HCFS_MASK;
	ctrl |= FIELD_PREP(OHCI_CTRL_HCFS_MASK, hcfs);
	nct_write(dev, OHCI_HC_CONTROL, ctrl);
}

static inline uint32_t nct_toggle_bit(const uint8_t ep)
{
	return BIT(USB_EP_GET_IDX(ep) + (USB_EP_DIR_IS_IN(ep) ? 16U : 0U));
}

static bool nct_toggle_get(struct uhc_nct_data *priv, const uint8_t addr, const uint8_t ep)
{
	return (priv->toggle[addr & 0x7FU] & nct_toggle_bit(ep)) != 0U;
}

static void nct_toggle_set(struct uhc_nct_data *priv, const uint8_t addr, const uint8_t ep,
			   const bool toggle)
{
	if (toggle) {
		priv->toggle[addr & 0x7FU] |= nct_toggle_bit(ep);
	} else {
		priv->toggle[addr & 0x7FU] &= ~nct_toggle_bit(ep);
	}
}

static struct nct_td *nct_td_alloc(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(nct_td_pool); i++) {
		struct nct_td *td = &nct_td_pool[i];

		if (!td->in_use) {
			memset(td, 0, sizeof(*td));
			td->in_use = true;
			return td;
		}
	}

	return NULL;
}

static void nct_td_free_chain(struct nct_td *td)
{
	while (td != NULL) {
		struct nct_td *next = td->sw_next;

		td->in_use = false;
		td = next;
	}
}

static size_t nct_td_free_count(void)
{
	size_t count = 0;

	for (size_t i = 0; i < ARRAY_SIZE(nct_td_pool); i++) {
		if (!nct_td_pool[i].in_use) {
			count++;
		}
	}

	return count;
}

static struct nct_td *nct_td_from_addr(const uint32_t addr)
{
	uintptr_t first = (uintptr_t)&nct_td_pool[0];
	uintptr_t end = (uintptr_t)&nct_td_pool[ARRAY_SIZE(nct_td_pool)];

	if (addr < first || addr >= end || ((addr - first) % sizeof(struct nct_td)) != 0) {
		return NULL;
	}

	return (struct nct_td *)(uintptr_t)addr;
}

static struct nct_ed *nct_ed_alloc(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(nct_ed_pool); i++) {
		struct nct_ed *ed = &nct_ed_pool[i];

		if (ed->state == NCT_ED_FREE) {
			memset(ed, 0, sizeof(*ed));
			ed->state = NCT_ED_ACTIVE;
			return ed;
		}
	}

	return NULL;
}

static struct nct_ed *nct_ed_anchor(const uint8_t type)
{
	switch (type) {
	case USB_EP_TYPE_CONTROL:
		return &nct_ed_ctrl_anchor;
	case USB_EP_TYPE_BULK:
		return &nct_ed_bulk_anchor;
	default:
		return &nct_ed_intr_anchor;
	}
}

static void nct_anchor_init(struct nct_ed *anchor)
{
	memset(anchor, 0, sizeof(*anchor));
	anchor->state = NCT_ED_ANCHOR;
	anchor->hw.ctrl = OHCI_ED_K;
}

static void nct_reset_schedule(void)
{
	memset(&nct_hcca, 0, sizeof(nct_hcca));
	memset(nct_ed_pool, 0, sizeof(nct_ed_pool));
	memset(nct_td_pool, 0, sizeof(nct_td_pool));
	nct_anchor_init(&nct_ed_ctrl_anchor);
	nct_anchor_init(&nct_ed_bulk_anchor);
	nct_anchor_init(&nct_ed_intr_anchor);

	/*
	 * All interrupt table entries point to the same list. Interrupt
	 * endpoints are polled every frame, that is never less often than
	 * requested by the endpoint bInterval.
	 */
	for (size_t i = 0; i < OHCI_NUM_INTS; i++) {
		nct_hcca.int_table[i] = nct_ptr(&nct_ed_intr_anchor);
	}
}

static int nct_cc_to_errno(const uint32_t cc)
{
	switch (cc) {
	case OHCI_CC_NOERROR:
		return 0;
	case OHCI_CC_STALL:
		return -EPIPE;
	case OHCI_CC_DEVICENOTRESPONDING:
		return -ETIMEDOUT;
	case OHCI_CC_DATAOVERRUN:
		return -EOVERFLOW;
	case OHCI_CC_BUFFEROVERRUN:
	case OHCI_CC_BUFFERUNDERRUN:
		return -ENOMEM;
	default:
		return -EIO;
	}
}

static inline uint32_t nct_td_cc(const struct nct_td *td)
{
	return FIELD_GET(OHCI_TD_CC_MASK, td->hw.ctrl);
}

/* Returns true if the controller has (or may have) put the TD on the done queue */
static bool nct_td_retired(const struct nct_td *td)
{
	uint32_t cc = nct_td_cc(td);

	switch (cc) {
	case OHCI_CC_NOTACCESSED:
	case 0xEU:
		return false;
	case OHCI_CC_CRC:
	case OHCI_CC_BITSTUFFING:
	case OHCI_CC_DATATOGGLEMISMATCH:
	case OHCI_CC_DEVICENOTRESPONDING:
	case OHCI_CC_PIDCHECKFAILURE:
	case OHCI_CC_UNEXPECTEDPID:
		/* Transmission errors are retried until the error count reaches 3 */
		return FIELD_GET(OHCI_TD_EC_MASK, td->hw.ctrl) >= 2U;
	default:
		return true;
	}
}

static size_t nct_td_actual_len(const struct nct_td *td)
{
	uint32_t cbp = td->hw.cbp;

	if (td->len == 0U || cbp == 0U) {
		return td->len;
	}

	return cbp - td->buf_start;
}

static struct nct_td *nct_td_append(struct nct_td **last, const uint32_t dp,
				    const uint32_t toggle, uint8_t *const buf,
				    const size_t len, const bool rounding)
{
	struct nct_td *td = nct_td_alloc();

	if (td == NULL) {
		return NULL;
	}

	td->hw.ctrl = FIELD_PREP(OHCI_TD_CC_MASK, OHCI_CC_NOTACCESSED) |
		      FIELD_PREP(OHCI_TD_T_MASK, toggle) |
		      FIELD_PREP(OHCI_TD_DI_MASK, OHCI_TD_DI_NONE) |
		      FIELD_PREP(OHCI_TD_DP_MASK, dp) |
		      (rounding ? OHCI_TD_R : 0U);

	if (len != 0U) {
		td->buf_start = nct_ptr(buf);
		td->hw.cbp = td->buf_start;
		td->hw.be = td->buf_start + len - 1U;
		td->len = len;
	}

	if (*last != NULL) {
		(*last)->sw_next = td;
	}

	*last = td;

	return td;
}

/* Data stage TDs, one TD per 4 KiB, only the last TD accepts a short packet */
static int nct_td_append_data(struct nct_td **first, struct nct_td **last, const uint32_t dp,
			      uint32_t toggle, uint8_t *buf, size_t len)
{
	do {
		size_t chunk = MIN(len, OHCI_TD_MAX_LEN);
		struct nct_td *td;

		td = nct_td_append(last, dp, toggle, buf, chunk, chunk == len);
		if (td == NULL) {
			return -ENOMEM;
		}

		if (*first == NULL) {
			*first = td;
		}

		toggle = OHCI_TD_T_CARRY;
		buf += chunk;
		len -= chunk;
	} while (len != 0U);

	return 0;
}

static size_t nct_xfer_num_tds(const struct uhc_transfer *const xfer, const size_t len)
{
	size_t num = 1U + MAX(1U, DIV_ROUND_UP(len, OHCI_TD_MAX_LEN));

	if (xfer->type == USB_EP_TYPE_CONTROL) {
		/* setup and status stage */
		num += 2U;
	}

	return num;
}

static size_t nct_xfer_data_len(const struct uhc_transfer *const xfer)
{
	struct net_buf *buf = xfer->buf;

	if (buf == NULL) {
		return 0U;
	}

	if (xfer->type == USB_EP_TYPE_CONTROL) {
		const struct usb_setup_packet *setup = (const void *)xfer->setup_pkt;

		if (usb_reqtype_is_to_host(setup)) {
			return MIN(net_buf_tailroom(buf), sys_le16_to_cpu(setup->wLength));
		}

		return MIN(buf->len, sys_le16_to_cpu(setup->wLength));
	}

	if (USB_EP_DIR_IS_IN(xfer->ep)) {
		return net_buf_tailroom(buf);
	}

	return buf->len;
}

static uint8_t *nct_xfer_data_ptr(const struct uhc_transfer *const xfer, const bool in)
{
	if (xfer->buf == NULL) {
		return NULL;
	}

	return in ? net_buf_tail(xfer->buf) : xfer->buf->data;
}

static int nct_build_control(struct nct_ed *ed, struct uhc_transfer *const xfer)
{
	const struct usb_setup_packet *setup = (const void *)xfer->setup_pkt;
	const bool in = usb_reqtype_is_to_host(setup);
	const size_t len = nct_xfer_data_len(xfer);
	struct nct_td *first = NULL;
	struct nct_td *last = NULL;
	int err;

	first = nct_td_append(&last, OHCI_TD_DP_SETUP, OHCI_TD_T_DATA0,
			      xfer->setup_pkt, sizeof(xfer->setup_pkt), false);
	if (first == NULL) {
		return -ENOMEM;
	}

	ed->td_head = first;

	if (len != 0U) {
		struct nct_td *data_first = NULL;

		err = nct_td_append_data(&data_first, &last,
					 in ? OHCI_TD_DP_IN : OHCI_TD_DP_OUT,
					 OHCI_TD_T_DATA1, nct_xfer_data_ptr(xfer, in), len);
		if (err) {
			return err;
		}
	}

	if (!xfer->no_status) {
		uint32_t dp = (in && len != 0U) ? OHCI_TD_DP_OUT : OHCI_TD_DP_IN;

		if (nct_td_append(&last, dp, OHCI_TD_T_DATA1, NULL, 0, false) == NULL) {
			return -ENOMEM;
		}
	}

	/* Interrupt immediately when the last TD is retired */
	last->hw.ctrl &= ~OHCI_TD_DI_MASK;

	return 0;
}

static int nct_build_data(struct nct_ed *ed, struct uhc_transfer *const xfer)
{
	const bool in = USB_EP_DIR_IS_IN(xfer->ep);
	struct nct_td *first = NULL;
	struct nct_td *last = NULL;
	int err;

	err = nct_td_append_data(&first, &last, in ? OHCI_TD_DP_IN : OHCI_TD_DP_OUT,
				 OHCI_TD_T_CARRY, nct_xfer_data_ptr(xfer, in),
				 nct_xfer_data_len(xfer));
	ed->td_head = first;
	if (err) {
		return err;
	}

	last->hw.ctrl &= ~OHCI_TD_DI_MASK;

	return 0;
}

static void nct_ed_link(const struct device *dev, struct nct_ed *ed, const uint8_t type)
{
	struct nct_ed *prev = nct_ed_anchor(type);

	while (prev->next != NULL) {
		prev = prev->next;
	}

	ed->hw.nexted = 0U;
	ed->next = NULL;
	prev->next = ed;
	/* Make the ED visible to the controller as the last step */
	barrier_dmem_fence_full();
	prev->hw.nexted = nct_ptr(ed);
	barrier_dmem_fence_full();

	if (type == USB_EP_TYPE_CONTROL) {
		nct_write(dev, OHCI_HC_COMMAND_STATUS, OHCI_CMD_CLF);
	} else if (type == USB_EP_TYPE_BULK) {
		nct_write(dev, OHCI_HC_COMMAND_STATUS, OHCI_CMD_BLF);
	}
}

static void nct_ed_unlink(const struct device *dev, struct nct_ed *ed)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	struct nct_ed *prev = nct_ed_anchor(ed->xfer->type);

	ed->hw.ctrl |= OHCI_ED_K;

	while (prev != NULL && prev->next != ed) {
		prev = prev->next;
	}

	if (prev != NULL) {
		prev->hw.nexted = ed->hw.nexted;
		prev->next = ed->next;
	}

	barrier_dmem_fence_full();
	ed->next = NULL;
	ed->state = NCT_ED_UNLINKED;

	/*
	 * The controller may still use the ED until the end of the current
	 * frame, it can be reused after the next start of frame.
	 */
	nct_write(dev, OHCI_HC_INT_STATUS, OHCI_INT_SF);
	ed->unlink_sof = atomic_get(&priv->sof_count);
	nct_write(dev, OHCI_HC_INT_ENABLE, OHCI_INT_SF);
}

static int nct_ed_schedule(const struct device *dev, struct uhc_transfer *const xfer)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	uint8_t addr = (xfer->udev != NULL) ? xfer->udev->addr : 0U;
	uint16_t mps = xfer->mps != 0U ? xfer->mps : 8U;
	size_t num_tds = nct_xfer_num_tds(xfer, nct_xfer_data_len(xfer));
	struct nct_ed *ed;
	struct nct_td *dummy;
	uint32_t headp;
	int err;

	if (num_tds > ARRAY_SIZE(nct_td_pool)) {
		LOG_ERR("Transfer ep 0x%02x needs %zu TDs", xfer->ep, num_tds);
		return -ENOMEM;
	}

	if (num_tds > nct_td_free_count()) {
		return -EAGAIN;
	}

	ed = nct_ed_alloc();
	if (ed == NULL) {
		return -EAGAIN;
	}

	ed->xfer = xfer;
	ed->addr = addr;
	ed->ep = xfer->ep;

	if (xfer->type == USB_EP_TYPE_CONTROL) {
		err = nct_build_control(ed, xfer);
	} else {
		err = nct_build_data(ed, xfer);
	}

	dummy = nct_td_alloc();
	if (err != 0 || dummy == NULL) {
		/* Should not happen, the number of free TDs was checked */
		nct_td_free_chain(ed->td_head);
		nct_td_free_chain(dummy);
		ed->state = NCT_ED_FREE;
		return -EAGAIN;
	}

	ed->td_tail = dummy;
	/* Terminate the hardware TD queue with the dummy TD */
	for (struct nct_td *td = ed->td_head; td != NULL; td = td->sw_next) {
		td->hw.nexttd = nct_ptr(td->sw_next != NULL ? td->sw_next : dummy);
	}

	headp = nct_ptr(ed->td_head);
	if (xfer->type != USB_EP_TYPE_CONTROL && nct_toggle_get(priv, addr, xfer->ep)) {
		headp |= OHCI_ED_HEADP_C;
	}

	ed->hw.ctrl = FIELD_PREP(OHCI_ED_FA_MASK, addr) |
		      FIELD_PREP(OHCI_ED_EN_MASK, USB_EP_GET_IDX(xfer->ep)) |
		      FIELD_PREP(OHCI_ED_D_MASK, OHCI_ED_D_TD) |
		      FIELD_PREP(OHCI_ED_MPS_MASK, mps) |
		      (priv->ls_device ? OHCI_ED_S : 0U);
	ed->hw.tailp = nct_ptr(dummy);
	ed->hw.headp = headp;

	LOG_DBG("Schedule xfer %p ep 0x%02x addr %u mps %u", (void *)xfer, xfer->ep, addr, mps);
	nct_ed_link(dev, ed, xfer->type);

	return 0;
}

static struct nct_ed *nct_ed_find_xfer(const struct uhc_transfer *const xfer)
{
	for (size_t i = 0; i < ARRAY_SIZE(nct_ed_pool); i++) {
		struct nct_ed *ed = &nct_ed_pool[i];

		if ((ed->state == NCT_ED_ACTIVE || ed->state == NCT_ED_UNLINKED) &&
		    ed->xfer == xfer) {
			return ed;
		}
	}

	return NULL;
}

static bool nct_ep_busy(const struct uhc_transfer *const xfer)
{
	uint8_t addr = (xfer->udev != NULL) ? xfer->udev->addr : 0U;

	for (size_t i = 0; i < ARRAY_SIZE(nct_ed_pool); i++) {
		struct nct_ed *ed = &nct_ed_pool[i];

		if (ed->addr != addr || USB_EP_GET_IDX(ed->ep) != USB_EP_GET_IDX(xfer->ep)) {
			continue;
		}

		if (USB_EP_GET_IDX(xfer->ep) != 0U && ed->ep != xfer->ep) {
			continue;
		}

		/* The toggle of an aborted transfer is saved when the ED is freed */
		if (ed->state == NCT_ED_ACTIVE ||
		    (ed->state == NCT_ED_UNLINKED && ed->aborted)) {
			return true;
		}
	}

	return false;
}

static void nct_snoop_request(struct uhc_nct_data *priv, const struct uhc_transfer *const xfer)
{
	const struct usb_setup_packet *setup = (const void *)xfer->setup_pkt;
	uint8_t addr = (xfer->udev != NULL) ? xfer->udev->addr : 0U;

	if (usb_reqtype_is_to_host(setup) || setup->RequestType.type != USB_REQTYPE_TYPE_STANDARD) {
		return;
	}

	switch (setup->bRequest) {
	case USB_SREQ_SET_ADDRESS:
		priv->toggle[sys_le16_to_cpu(setup->wValue) & 0x7FU] = 0U;
		/* Give the device time to switch to the new address */
		k_msleep(NCT_SET_ADDRESS_RECOVERY_MS);
		break;
	case USB_SREQ_SET_CONFIGURATION:
	case USB_SREQ_SET_INTERFACE:
		priv->toggle[addr & 0x7FU] = 0U;
		break;
	case USB_SREQ_CLEAR_FEATURE:
		if (setup->RequestType.recipient == USB_REQTYPE_RECIPIENT_ENDPOINT &&
		    sys_le16_to_cpu(setup->wValue) == USB_SFS_ENDPOINT_HALT) {
			nct_toggle_set(priv, addr, sys_le16_to_cpu(setup->wIndex) & 0xFFU, false);
		}
		break;
	default:
		break;
	}
}

/* Check whether the transfer of an active ED is finished and complete it */
static void nct_ed_check_done(const struct device *dev, struct nct_ed *ed)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	struct uhc_transfer *const xfer = ed->xfer;
	const bool halted = (ed->hw.headp & OHCI_ED_HEADP_H) != 0U;
	const bool in = (xfer->type == USB_EP_TYPE_CONTROL) ?
			usb_reqtype_is_to_host((const void *)xfer->setup_pkt) :
			USB_EP_DIR_IS_IN(xfer->ep);
	size_t actual = 0U;
	int err = 0;

	for (struct nct_td *td = ed->td_head; td != NULL; td = td->sw_next) {
		if (!td->done && (!halted || nct_td_retired(td))) {
			/* Still processed or not yet on the written back done queue */
			return;
		}
	}

	for (struct nct_td *td = ed->td_head; td != NULL; td = td->sw_next) {
		uint32_t dp = FIELD_GET(OHCI_TD_DP_MASK, td->hw.ctrl);
		uint32_t cc;

		if (!td->done) {
			continue;
		}

		cc = nct_td_cc(td);
		if (dp != OHCI_TD_DP_SETUP && td->len != 0U &&
		    (cc == OHCI_CC_NOERROR || cc == OHCI_CC_DATAUNDERRUN)) {
			actual += nct_td_actual_len(td);
		}

		if (cc == OHCI_CC_DATAUNDERRUN && in && dp == OHCI_TD_DP_IN && td->len != 0U) {
			/*
			 * Short packet in a TD without buffer rounding, the
			 * transfer is complete. For a control transfer the
			 * status stage was not executed.
			 */
			if (xfer->type == USB_EP_TYPE_CONTROL && !xfer->no_status) {
				err = -EIO;
			}

			break;
		}

		if (cc != OHCI_CC_NOERROR) {
			err = nct_cc_to_errno(cc);
			LOG_DBG("xfer %p ep 0x%02x cc %u", (void *)xfer, xfer->ep, cc);
			break;
		}
	}

	if (xfer->type != USB_EP_TYPE_CONTROL) {
		nct_toggle_set(priv, ed->addr, ed->ep, (ed->hw.headp & OHCI_ED_HEADP_C) != 0U);
	}

	nct_ed_unlink(dev, ed);

	if (xfer->buf != NULL && in && actual != 0U) {
		net_buf_add(xfer->buf, MIN(actual, net_buf_tailroom(xfer->buf)));
	}

	if (err == 0 && xfer->type == USB_EP_TYPE_CONTROL) {
		nct_snoop_request(priv, xfer);
	}

	if (xfer->err == -ECONNRESET) {
		/* Dequeued after completion, report it as cancelled */
		err = -ECONNRESET;
	}

	ed->xfer = NULL;
	uhc_xfer_return(dev, xfer, err);
}

static void nct_process_done_head(const struct device *dev)
{
	uint32_t addr = nct_hcca.done_head & OHCI_ED_PTR_MASK;
	unsigned int count = 0;

	nct_hcca.done_head = 0U;
	barrier_dmem_fence_full();
	/* The controller writes the next done queue after WDH is cleared */
	nct_write(dev, OHCI_HC_INT_STATUS, OHCI_INT_WDH);
	nct_write(dev, OHCI_HC_INT_ENABLE, OHCI_INT_WDH);

	while (addr != 0U) {
		struct nct_td *td = nct_td_from_addr(addr);

		if (td == NULL || !td->in_use || count++ > ARRAY_SIZE(nct_td_pool)) {
			LOG_ERR("Invalid TD 0x%08x on the done queue", addr);
			break;
		}

		td->done = true;
		addr = td->hw.nexttd & OHCI_ED_PTR_MASK;
	}
}

static bool nct_ed_can_free(const struct uhc_nct_data *priv, const struct nct_ed *ed)
{
	uint32_t frames = (uint32_t)atomic_get(&priv->sof_count) - ed->unlink_sof;

	if (frames == 0U) {
		return false;
	}

	if (frames > NCT_RECLAIM_MAX_FRAMES) {
		return true;
	}

	/* Do not reuse TDs that may still be linked on the done queue */
	for (struct nct_td *td = ed->td_head; td != NULL; td = td->sw_next) {
		if (!td->done && nct_td_retired(td)) {
			return false;
		}
	}

	return true;
}

static void nct_reclaim(const struct device *dev)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	bool pending = false;

	for (size_t i = 0; i < ARRAY_SIZE(nct_ed_pool); i++) {
		struct nct_ed *ed = &nct_ed_pool[i];
		struct uhc_transfer *xfer;

		if (ed->state != NCT_ED_UNLINKED) {
			continue;
		}

		if (!nct_ed_can_free(priv, ed)) {
			pending = true;
			continue;
		}

		xfer = ed->xfer;
		if (ed->aborted && xfer != NULL && xfer->type != USB_EP_TYPE_CONTROL) {
			nct_toggle_set(priv, ed->addr, ed->ep,
				       (ed->hw.headp & OHCI_ED_HEADP_C) != 0U);
		}

		nct_td_free_chain(ed->td_head);
		nct_td_free_chain(ed->td_tail);
		ed->td_head = NULL;
		ed->td_tail = NULL;
		ed->xfer = NULL;
		ed->state = NCT_ED_FREE;

		if (xfer != NULL) {
			uhc_xfer_return(dev, xfer, -ECONNRESET);
		}
	}

	if (!pending) {
		nct_write(dev, OHCI_HC_INT_DISABLE, OHCI_INT_SF);
	}
}

static void nct_abort_ed(const struct device *dev, struct nct_ed *ed)
{
	if (ed->state != NCT_ED_ACTIVE) {
		return;
	}

	ed->aborted = true;
	nct_ed_unlink(dev, ed);
}

static void nct_handle_xfers(const struct device *dev)
{
	struct uhc_data *data = dev->data;
	struct uhc_transfer *xfer;
	struct uhc_transfer *tmp;

	/* Completed transfers */
	for (size_t i = 0; i < ARRAY_SIZE(nct_ed_pool); i++) {
		if (nct_ed_pool[i].state == NCT_ED_ACTIVE) {
			nct_ed_check_done(dev, &nct_ed_pool[i]);
		}
	}

	/* Cancelled transfers */
	SYS_DLIST_FOR_EACH_CONTAINER_SAFE(&data->ctrl_xfers, xfer, tmp, node) {
		struct nct_ed *ed;

		if (xfer->err != -ECONNRESET) {
			continue;
		}

		ed = nct_ed_find_xfer(xfer);
		if (ed == NULL) {
			uhc_xfer_return(dev, xfer, -ECONNRESET);
		} else {
			nct_abort_ed(dev, ed);
		}
	}

	nct_reclaim(dev);

	if (!uhc_is_enabled(dev) || nct_read(dev, OHCI_HC_CONTROL) == 0U) {
		return;
	}

	/* New transfers, in the order they were enqueued */
	SYS_DLIST_FOR_EACH_CONTAINER_SAFE(&data->ctrl_xfers, xfer, tmp, node) {
		int err;

		if (xfer->err == -ECONNRESET || nct_ed_find_xfer(xfer) != NULL ||
		    nct_ep_busy(xfer)) {
			continue;
		}

		err = nct_ed_schedule(dev, xfer);
		if (err == -EAGAIN) {
			break;
		}

		if (err != 0) {
			uhc_xfer_return(dev, xfer, err);
		}
	}
}

static void nct_return_all(const struct device *dev, const int err)
{
	struct uhc_data *data = dev->data;
	struct uhc_transfer *xfer;
	struct uhc_transfer *tmp;

	SYS_DLIST_FOR_EACH_CONTAINER_SAFE(&data->ctrl_xfers, xfer, tmp, node) {
		uhc_xfer_return(dev, xfer, xfer->err == -ECONNRESET ? -ECONNRESET : err);
	}

	SYS_DLIST_FOR_EACH_CONTAINER_SAFE(&data->bulk_xfers, xfer, tmp, node) {
		uhc_xfer_return(dev, xfer, xfer->err == -ECONNRESET ? -ECONNRESET : err);
	}
}

static void nct_port_connected(const struct device *dev, const unsigned int port)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	uint32_t status;

	/* The driver lock is held, other API calls wait for the debounce interval */
	k_msleep(NCT_CONNECT_DEBOUNCE_MS);
	status = nct_read(dev, OHCI_HC_RH_PORT_STATUS(port));
	if (!(status & OHCI_PORT_CCS)) {
		LOG_DBG("Port %u connection not stable", port);
		return;
	}

	priv->port = port;
	priv->ls_device = (status & OHCI_PORT_LSDA) != 0U;
	memset(priv->toggle, 0, sizeof(priv->toggle));
	LOG_INF("Port %u %s speed device connected", port, priv->ls_device ? "low" : "full");

	uhc_submit_event(dev, priv->ls_device ? UHC_EVT_DEV_CONNECTED_LS :
			 UHC_EVT_DEV_CONNECTED_FS, 0);
}

static void nct_handle_rhsc(const struct device *dev)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);

	for (unsigned int port = 0; port < priv->num_ports; port++) {
		uint32_t status = nct_read(dev, OHCI_HC_RH_PORT_STATUS(port));
		uint32_t changes = status & OHCI_PORT_CHANGES;

		if (changes != 0U) {
			LOG_DBG("Port %u status 0x%08x", port, status);
			nct_write(dev, OHCI_HC_RH_PORT_STATUS(port), changes);
		}

		if (priv->port == (int)port &&
		    ((changes & OHCI_PORT_CSC) || !(status & OHCI_PORT_CCS))) {
			LOG_INF("Port %u device removed", port);
			priv->port = -1;
			uhc_submit_event(dev, UHC_EVT_DEV_REMOVED, 0);
		}

		if (!(status & OHCI_PORT_CCS)) {
			continue;
		}

		if (priv->port < 0) {
			nct_port_connected(dev, port);
		} else if (priv->port != (int)port && (changes & OHCI_PORT_CSC)) {
			LOG_WRN("Port %u device ignored, only one device is supported", port);
		}
	}

	nct_write(dev, OHCI_HC_INT_STATUS, OHCI_INT_RHSC);
	nct_write(dev, OHCI_HC_INT_ENABLE, OHCI_INT_RHSC);
}

static ALWAYS_INLINE void nct_thread_handler(const struct device *dev)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	uint32_t evt;

	evt = k_event_wait(&priv->events, UINT32_MAX, false, K_FOREVER);
	k_event_clear(&priv->events, evt);

	uhc_lock_internal(dev, K_FOREVER);

	if (evt & NCT_EVT_UE) {
		LOG_ERR("Unrecoverable controller error");
		uhc_submit_event(dev, UHC_EVT_ERROR, -EIO);
	}

	if (evt & NCT_EVT_RD) {
		LOG_DBG("Resume detected");
		uhc_submit_event(dev, UHC_EVT_RWUP, 0);
	}

	if (evt & NCT_EVT_RHSC) {
		nct_handle_rhsc(dev);
	}

	if (evt & NCT_EVT_WDH) {
		nct_process_done_head(dev);
	}

	nct_handle_xfers(dev);

	uhc_unlock_internal(dev);
}

static void nct_isr(const struct device *dev)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	uint32_t status = nct_read(dev, OHCI_HC_INT_STATUS);
	uint32_t evt = 0U;

	status &= nct_read(dev, OHCI_HC_INT_ENABLE);

	if (status & OHCI_INT_WDH) {
		/* Status is cleared when the done head was processed */
		nct_write(dev, OHCI_HC_INT_DISABLE, OHCI_INT_WDH);
		evt |= NCT_EVT_WDH;
	}

	if (status & OHCI_INT_RHSC) {
		/* Status is cleared when the port changes were processed */
		nct_write(dev, OHCI_HC_INT_DISABLE, OHCI_INT_RHSC);
		evt |= NCT_EVT_RHSC;
	}

	if (status & OHCI_INT_SF) {
		atomic_inc(&priv->sof_count);
		evt |= NCT_EVT_SF;
	}

	if (status & OHCI_INT_UE) {
		nct_write(dev, OHCI_HC_INT_DISABLE, OHCI_INT_UE);
		evt |= NCT_EVT_UE;
	}

	if (status & OHCI_INT_RD) {
		evt |= NCT_EVT_RD;
	}

	nct_write(dev, OHCI_HC_INT_STATUS,
		  status & (OHCI_INT_SO | OHCI_INT_SF | OHCI_INT_RD | OHCI_INT_UE |
			    OHCI_INT_FNO | OHCI_INT_OC));

	if (evt != 0U) {
		k_event_post(&priv->events, evt);
	}
}

static int nct_hc_reset(const struct device *dev)
{
	nct_write(dev, OHCI_HC_INT_DISABLE, OHCI_INT_ALL | OHCI_INT_MIE);
	nct_write(dev, OHCI_HC_CONTROL, 0U);
	nct_write(dev, OHCI_HC_COMMAND_STATUS, OHCI_CMD_HCR);

	if (!WAIT_FOR(!(nct_read(dev, OHCI_HC_COMMAND_STATUS) & OHCI_CMD_HCR),
		      NCT_HC_RESET_TIMEOUT_US, k_busy_wait(1))) {
		LOG_ERR("Host controller reset timeout");
		return -EIO;
	}

	return 0;
}

static void nct_phy_config(const struct device *dev)
{
	uint32_t cfg4 = nct_read(dev, NCT_HC_CONFIG4);

	/* Normal operation with the D+/D- pull-down resistors of a host */
	cfg4 &= ~NCT_CONFIG4_OP_MODE_MASK;
	cfg4 |= NCT_CONFIG4_DPPULLDOWN | NCT_CONFIG4_DMPULLDOWN;
	nct_write(dev, NCT_HC_CONFIG4, cfg4);
}

static int uhc_nct_lock(const struct device *dev)
{
	return uhc_lock_internal(dev, K_FOREVER);
}

static int uhc_nct_unlock(const struct device *dev)
{
	return uhc_unlock_internal(dev);
}

static int uhc_nct_sof_enable(const struct device *dev)
{
	uint32_t hcfs = FIELD_GET(OHCI_CTRL_HCFS_MASK, nct_read(dev, OHCI_HC_CONTROL));

	/* The controller generates SOF packets in the operational state */
	if (hcfs != OHCI_CTRL_HCFS_OPERATIONAL) {
		return -EINVAL;
	}

	return 0;
}

static int uhc_nct_bus_suspend(const struct device *dev)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	uint32_t ctrl;

	if (priv->suspended) {
		return -EALREADY;
	}

	/* Stop list processing and wait until the current frame is finished */
	ctrl = nct_read(dev, OHCI_HC_CONTROL);
	nct_write(dev, OHCI_HC_CONTROL, ctrl & ~OHCI_CTRL_LISTS);
	k_msleep(2);

	nct_set_hcfs(dev, OHCI_CTRL_HCFS_SUSPEND);
	priv->suspended = true;
	uhc_submit_event(dev, UHC_EVT_SUSPENDED, 0);

	return 0;
}

static int uhc_nct_bus_resume(const struct device *dev)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	uint32_t ctrl;

	if (!priv->suspended) {
		return -EALREADY;
	}

	nct_set_hcfs(dev, OHCI_CTRL_HCFS_RESUME);
	k_msleep(NCT_RESUME_SIGNALING_MS);
	nct_set_hcfs(dev, OHCI_CTRL_HCFS_OPERATIONAL);

	ctrl = nct_read(dev, OHCI_HC_CONTROL);
	nct_write(dev, OHCI_HC_CONTROL, ctrl | OHCI_CTRL_LISTS);
	nct_write(dev, OHCI_HC_COMMAND_STATUS, OHCI_CMD_CLF | OHCI_CMD_BLF);
	/* USB 2.0, 7.1.7.7, resume recovery time */
	k_msleep(NCT_RESET_RECOVERY_MS);

	priv->suspended = false;
	uhc_submit_event(dev, UHC_EVT_RESUMED, 0);

	return 0;
}

static int uhc_nct_bus_reset(const struct device *dev)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	uint32_t status;
	int port = priv->port;

	if (port < 0) {
		/* No device yet, reset the first port with a device attached */
		for (unsigned int i = 0; i < priv->num_ports; i++) {
			if (nct_read(dev, OHCI_HC_RH_PORT_STATUS(i)) & OHCI_PORT_CCS) {
				port = i;
				break;
			}
		}
	}

	if (port < 0) {
		LOG_WRN("No device connected");
		return -ENODEV;
	}

	nct_write(dev, OHCI_HC_RH_PORT_STATUS(port), OHCI_PORT_PRS);
	status = nct_read(dev, OHCI_HC_RH_PORT_STATUS(port));

	/* The controller drives reset for 10 ms and enables the port */
	for (unsigned int ms = 0; ms < NCT_PORT_RESET_TIMEOUT_MS; ms++) {
		k_msleep(1);
		status = nct_read(dev, OHCI_HC_RH_PORT_STATUS(port));
		if (!(status & OHCI_PORT_PRS) && (status & OHCI_PORT_PRSC)) {
			break;
		}
	}

	nct_write(dev, OHCI_HC_RH_PORT_STATUS(port), OHCI_PORT_PRSC);
	if (status & OHCI_PORT_PRS) {
		LOG_ERR("Port %d reset timeout", port);
		return -EIO;
	}

	k_msleep(NCT_RESET_RECOVERY_MS);

	status = nct_read(dev, OHCI_HC_RH_PORT_STATUS(port));
	if (status & OHCI_PORT_CCS) {
		priv->ls_device = (status & OHCI_PORT_LSDA) != 0U;
	}

	memset(priv->toggle, 0, sizeof(priv->toggle));
	LOG_DBG("Port %d reset, status 0x%08x", port, status);
	uhc_submit_event(dev, UHC_EVT_RESETED, 0);

	return 0;
}

static int uhc_nct_enqueue(const struct device *dev, struct uhc_transfer *const xfer)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);

	if (xfer->type == USB_EP_TYPE_ISO) {
		return -ENOTSUP;
	}

	if (xfer->type == USB_EP_TYPE_CONTROL && xfer->buf != NULL &&
	    nct_xfer_data_len(xfer) > OHCI_TD_MAX_LEN) {
		LOG_ERR("Control transfer data stage is limited to %u bytes", OHCI_TD_MAX_LEN);
		return -EINVAL;
	}

	uhc_xfer_append(dev, xfer);
	k_event_post(&priv->events, NCT_EVT_XFER);

	return 0;
}

static int uhc_nct_dequeue(const struct device *dev, struct uhc_transfer *const xfer)
{
	struct uhc_nct_data *priv = uhc_get_private(dev);
	struct uhc_data *data = dev->data;
	struct uhc_transfer *tmp;

	SYS_DLIST_FOR_EACH_CONTAINER(&data->ctrl_xfers, tmp, node) {
		if (tmp == xfer) {
			/* The transfer is returned with -ECONNRESET by the thread */
			tmp->err = -ECONNRESET;
			k_event_post(&priv->events, NCT_EVT_XFER);
			break;
		}
	}

	return 0;
}

static int uhc_nct_enable(const struct device *dev)
{
	const struct uhc_nct_config *config = dev->config;
	struct uhc_nct_data *priv = uhc_get_private(dev);
	uint32_t rha;
	uint16_t frame;
	int err;

	err = nct_hc_reset(dev);
	if (err) {
		return err;
	}

	nct_phy_config(dev);
	nct_reset_schedule();
	priv->port = -1;
	priv->suspended = false;
	priv->ls_device = false;
	memset(priv->toggle, 0, sizeof(priv->toggle));
	k_event_clear(&priv->events, UINT32_MAX);

	/* The controller is in the suspend state after reset, configure it within 2 ms */
	nct_write(dev, OHCI_HC_HCCA, nct_ptr(&nct_hcca));
	if (nct_read(dev, OHCI_HC_HCCA) != nct_ptr(&nct_hcca)) {
		LOG_ERR("Failed to set HCCA address %p", (void *)&nct_hcca);
		return -EIO;
	}

	nct_write(dev, OHCI_HC_CONTROL_HEAD_ED, nct_ptr(&nct_ed_ctrl_anchor));
	nct_write(dev, OHCI_HC_CONTROL_CURRENT_ED, 0U);
	nct_write(dev, OHCI_HC_BULK_HEAD_ED, nct_ptr(&nct_ed_bulk_anchor));
	nct_write(dev, OHCI_HC_BULK_CURRENT_ED, 0U);

	nct_write(dev, OHCI_HC_FM_INTERVAL,
		  ((nct_read(dev, OHCI_HC_FM_INTERVAL) & OHCI_FM_INTERVAL_FIT) ^
		   OHCI_FM_INTERVAL_FIT) |
		  (OHCI_FM_INTERVAL_FSMPS << 16) | OHCI_FM_INTERVAL_FI);
	nct_write(dev, OHCI_HC_PERIODIC_START, OHCI_PERIODIC_START);
	nct_write(dev, OHCI_HC_LS_THRESHOLD, OHCI_LS_THRESHOLD);

	nct_write(dev, OHCI_HC_CONTROL,
		  FIELD_PREP(OHCI_CTRL_HCFS_MASK, OHCI_CTRL_HCFS_OPERATIONAL) |
		  OHCI_CTRL_LISTS | FIELD_PREP(OHCI_CTRL_CBSR_MASK, 3U));

	nct_write(dev, OHCI_HC_INT_STATUS, OHCI_INT_ALL);
	nct_write(dev, OHCI_HC_INT_ENABLE,
		  OHCI_INT_WDH | OHCI_INT_RHSC | OHCI_INT_UE | OHCI_INT_RD | OHCI_INT_MIE);

	/* Ports are always powered, no power switching */
	rha = nct_read(dev, OHCI_HC_RH_DESCRIPTOR_A);
	priv->num_ports = MIN(FIELD_GET(OHCI_RHA_NDP_MASK, rha), OHCI_NUM_PORTS_MAX);
	nct_write(dev, OHCI_HC_RH_DESCRIPTOR_A, (rha | OHCI_RHA_NPS) & ~OHCI_RHA_PSM);
	nct_write(dev, OHCI_HC_RH_STATUS, OHCI_RHS_LPSC);

	/* Scan the ports, a device may already be attached */
	k_event_post(&priv->events, NCT_EVT_RHSC);
	irq_enable(config->irq);

	/* Power on to power good time, in units of 2 ms, at least one frame */
	k_msleep(MAX(2U * FIELD_GET(OHCI_RHA_POTPGT_MASK, rha), 2U));

	/* The frame number in the HCCA is written by the controller each frame */
	frame = sys_read16((mem_addr_t)&nct_hcca.frame_number);
	if (frame == 0U && nct_read(dev, OHCI_HC_FM_NUMBER) > 1U) {
		LOG_ERR("Controller does not update HCCA, check the DMA memory range");
		irq_disable(config->irq);
		(void)nct_hc_reset(dev);
		return -EIO;
	}

	LOG_INF("OHCI rev 0x%02x, %u ports, frame %u", nct_read(dev, OHCI_HC_REVISION) & 0xFFU,
		priv->num_ports, frame);

	return 0;
}

static int uhc_nct_disable(const struct device *dev)
{
	const struct uhc_nct_config *config = dev->config;
	struct uhc_nct_data *priv = uhc_get_private(dev);

	irq_disable(config->irq);
	nct_write(dev, OHCI_HC_INT_DISABLE, OHCI_INT_ALL | OHCI_INT_MIE);

	/* Stop the controller, wait until it has finished the current frame */
	nct_write(dev, OHCI_HC_CONTROL, 0U);
	k_msleep(2);
	nct_write(dev, OHCI_HC_RH_STATUS, OHCI_RHS_LPS);

	nct_return_all(dev, -ESHUTDOWN);
	nct_reset_schedule();
	k_event_clear(&priv->events, UINT32_MAX);

	if (priv->port >= 0) {
		priv->port = -1;
		uhc_submit_event(dev, UHC_EVT_DEV_REMOVED, 0);
	}

	return 0;
}

static int uhc_nct_init(const struct device *dev)
{
	const struct uhc_nct_config *config = dev->config;
	struct scfg_reg *const scfg = (struct scfg_reg *)config->scfg_base;
	int err;

	/* Route the USB port to the USB 1.1 host PHY and release the PHY reset */
	err = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (err != 0 && err != -ENOENT) {
		LOG_ERR("Failed to apply pin configuration, %d", err);
		return err;
	}

	/* Enable the USB 1.1 host PHY */
	scfg->DEV_CTL4 |= BIT(NCT_DEV_CTL4_USB_PWRDN);

	err = nct_hc_reset(dev);
	if (err) {
		return err;
	}

	nct_phy_config(dev);

	return 0;
}

static int uhc_nct_shutdown(const struct device *dev)
{
	const struct uhc_nct_config *config = dev->config;
	uint32_t cfg4;

	irq_disable(config->irq);
	(void)nct_hc_reset(dev);

	cfg4 = nct_read(dev, NCT_HC_CONFIG4);
	nct_write(dev, NCT_HC_CONFIG4, cfg4 & ~(NCT_CONFIG4_DPPULLDOWN | NCT_CONFIG4_DMPULLDOWN));

	return 0;
}

static int uhc_nct_driver_preinit(const struct device *dev)
{
	const struct uhc_nct_config *config = dev->config;
	struct uhc_nct_data *priv = uhc_get_private(dev);
	struct uhc_data *data = dev->data;

	data->caps.hs = 0;
	priv->dev = dev;
	priv->port = -1;
	k_event_init(&priv->events);
	config->irq_config_func(dev);
	config->make_thread(dev);

	LOG_DBG("NCT USB host controller at 0x%08lx", (unsigned long)config->base);

	return 0;
}

static const struct uhc_api uhc_nct_api = {
	.lock = uhc_nct_lock,
	.unlock = uhc_nct_unlock,
	.init = uhc_nct_init,
	.enable = uhc_nct_enable,
	.disable = uhc_nct_disable,
	.shutdown = uhc_nct_shutdown,
	.bus_reset = uhc_nct_bus_reset,
	.sof_enable = uhc_nct_sof_enable,
	.bus_suspend = uhc_nct_bus_suspend,
	.bus_resume = uhc_nct_bus_resume,
	.ep_enqueue = uhc_nct_enqueue,
	.ep_dequeue = uhc_nct_dequeue,
};

#define UHC_NCT_DEVICE_DEFINE(n)                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	K_KERNEL_STACK_DEFINE(uhc_nct_stack_##n, CONFIG_UHC_NCT_THREAD_STACK_SIZE);                \
                                                                                                   \
	static void uhc_nct_thread_##n(void *dev, void *arg1, void *arg2)                          \
	{                                                                                          \
		ARG_UNUSED(arg1);                                                                  \
		ARG_UNUSED(arg2);                                                                  \
                                                                                                   \
		while (true) {                                                                     \
			nct_thread_handler(dev);                                                   \
		}                                                                                  \
	}                                                                                          \
                                                                                                   \
	static void uhc_nct_make_thread_##n(const struct device *dev)                              \
	{                                                                                          \
		struct uhc_nct_data *priv = uhc_get_private(dev);                                  \
                                                                                                   \
		k_thread_create(&priv->thread_data, uhc_nct_stack_##n,                             \
				K_KERNEL_STACK_SIZEOF(uhc_nct_stack_##n), uhc_nct_thread_##n,      \
				(void *)dev, NULL, NULL,                                           \
				K_PRIO_COOP(CONFIG_UHC_NCT_THREAD_PRIORITY), K_ESSENTIAL,          \
				K_NO_WAIT);                                                        \
		k_thread_name_set(&priv->thread_data, dev->name);                                  \
	}                                                                                          \
                                                                                                   \
	static void uhc_nct_irq_config_##n(const struct device *dev)                               \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), nct_isr,                    \
			    DEVICE_DT_INST_GET(n), 0);                                             \
	}                                                                                          \
                                                                                                   \
	static const struct uhc_nct_config uhc_nct_config_##n = {                                  \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.scfg_base = DT_REG_ADDR_BY_NAME(DT_NODELABEL(scfg), scfg),                        \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.irq_config_func = uhc_nct_irq_config_##n,                                         \
		.make_thread = uhc_nct_make_thread_##n,                                            \
		.irq = DT_INST_IRQN(n),                                                            \
	};                                                                                         \
                                                                                                   \
	static struct uhc_nct_data uhc_nct_priv_##n;                                               \
                                                                                                   \
	static struct uhc_data uhc_data_##n = {                                                    \
		.mutex = Z_MUTEX_INITIALIZER(uhc_data_##n.mutex),                                  \
		.priv = &uhc_nct_priv_##n,                                                         \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, uhc_nct_driver_preinit, NULL, &uhc_data_##n,                      \
			      &uhc_nct_config_##n, POST_KERNEL,                                    \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &uhc_nct_api);

DT_INST_FOREACH_STATUS_OKAY(UHC_NCT_DEVICE_DEFINE)
