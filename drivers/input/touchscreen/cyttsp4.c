// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cypress TrueTouch(TM) Standard Product Gen4 (CY8CTMA445 / CYTTSP4)
 * I2C touchscreen driver.
 *
 * Based on the original Cypress cyttsp4 driver:
 *   Copyright (C) 2012-2013 Cypress Semiconductor, Inc.
 * Modernized for Device Tree, regulator, gpiod, and mainline Linux input APIs.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <asm/byteorder.h>

#define CY_REG_BASE			0x00
#define CY_I2C_MAX_XFER			255
#define CY_I2C_XFER_BUF_SIZE		(CY_I2C_MAX_XFER + 1)

/* Host mode register bits */
#define CY_HST_TOGGLE			BIT(7)
#define CY_HST_MODE_MASK		GENMASK(6, 4)
#define CY_HST_OPERATE			0x00
#define CY_HST_SYSINFO			0x10
#define CY_HST_MODE_CHANGE		BIT(3)
#define CY_HST_BL_MASK			BIT(0)

/* Touch record system information masks */
#define CY_BYTE_OFS_MASK		0x1F
#define CY_BOFS_MASK			0xE0
#define CY_BOFS_SHIFT			5

#define CY_TMA1036_TCH_REC_SIZE		6
#define CY_TMA4XX_MAX_TCH		30
#define CY_NUM_TCH_FIELDS		7
#define CY_NUM_EXT_TCH_FIELDS		3
#define CY_NUM_REVCTRL			8

/* Report & status helpers */
#define CY_GET_NUM_TOUCHES(x)		((x) & 0x1F)
#define CY_IS_BAD_PKT(x)		((x) & BIT(5))
#define CY_IS_BOOTLOADER(m0, m1)	(((m0) & CY_HST_BL_MASK) || (m1) != 0)

#define CY_POST_CODEL_WDG_RST		BIT(0)
#define CY_POST_CODEL_CFG_CRC_OK	BIT(1)
#define CY_POST_CODEL_PANEL_TEST_OK	BIT(2)

#define CY_PCFG_RES_MASK		GENMASK(14, 0)

/* Timeouts and delays (ms) */
#define CY_MODE_CHANGE_TIMEOUT_MS	1000
#define CY_RESET_TIMEOUT_MS		1000
#define CY_WATCHDOG_TIMEOUT_MS		1000
#define CY_POWER_SETTLE_MS		50
#define CY_RESET_PULSE_MS		20
#define CY_STARTUP_RETRIES		3

enum cyttsp4_mode {
	CY_MODE_UNKNOWN,
	CY_MODE_BOOTLOADER,
	CY_MODE_SYSINFO,
	CY_MODE_OPERATIONAL,
};

enum cyttsp4_tch_abs {
	CY_TCH_X,
	CY_TCH_Y,
	CY_TCH_P,
	CY_TCH_T,
	CY_TCH_E,
	CY_TCH_O,
	CY_TCH_W,
	CY_TCH_MAJ,
	CY_TCH_MIN,
	CY_TCH_OR,
	CY_TCH_NUM_ABS
};

enum cyttsp4_object_id {
	CY_OBJ_STANDARD_FINGER	= 0,
	CY_OBJ_PROXIMITY	= 1,
	CY_OBJ_STYLUS		= 2,
	CY_OBJ_HOVER		= 3,
};

enum cyttsp4_event_id {
	CY_EV_NO_EVENT,
	CY_EV_TOUCHDOWN,
	CY_EV_MOVE,
	CY_EV_LIFTOFF,
};

struct cyttsp4_sysinfo_data {
	u8 hst_mode;
	u8 reserved;
	__be16 map_sz;
	__be16 cydata_ofs;
	__be16 test_ofs;
	__be16 pcfg_ofs;
	__be16 opcfg_ofs;
	__be16 ddata_ofs;
	__be16 mdata_ofs;
} __packed;

struct cyttsp4_cydata {
	__be16 ttpid;
	u8 fw_ver_major;
	u8 fw_ver_minor;
	u8 revctrl[CY_NUM_REVCTRL];
	u8 blver_major;
	u8 blver_minor;
	u8 jtag_si_id[4];
	u8 mfgid_sz;
	__be16 cyito_id;
	__be16 cyito_ver;
	u8 ttsp_ver_major;
	u8 ttsp_ver_minor;
	u8 device_info;
} __packed;

struct cyttsp4_test {
	u8 post_codeh;
	u8 post_codel;
} __packed;

struct cyttsp4_pcfg {
	u8 electrodes_x;
	u8 electrodes_y;
	__be16 len_x;
	__be16 len_y;
	__be16 res_x;
	__be16 res_y;
	__be16 max_z;
	u8 panel_info0;
} __packed;

struct cyttsp4_tch_rec_params {
	u8 loc;
	u8 size;
} __packed;

struct cyttsp4_opcfg {
	u8 cmd_ofs;
	u8 rep_ofs;
	__be16 rep_sz;
	u8 num_btns;
	u8 tt_stat_ofs;
	u8 obj_cfg0;
	u8 max_tchs;
	u8 tch_rec_size;
	struct cyttsp4_tch_rec_params tch_rec_old[CY_NUM_TCH_FIELDS];
	u8 btn_rec_size;
	u8 btn_diff_ofs;
	u8 btn_diff_size;
	struct cyttsp4_tch_rec_params tch_rec_new[CY_NUM_EXT_TCH_FIELDS];
} __packed;

struct cyttsp4_tch_abs_params {
	u8 ofs;
	u8 size;
	u8 bofs;
	u32 mask;
};

struct cyttsp4_sysinfo {
	bool ready;
	u16 ttpid;
	u8 fw_ver_major;
	u8 fw_ver_minor;
	u8 bl_ver_major;
	u8 bl_ver_minor;
	u16 max_x;
	u16 max_y;
	u16 max_p;
	u8 rep_ofs;
	u8 tt_stat_ofs;
	u8 max_tchs;
	u8 tch_rec_size;
	size_t mode_size;
	size_t data_size;
	struct cyttsp4_tch_abs_params tch_abs[CY_TCH_NUM_ABS];
	u8 *xy_mode;
	u8 *xy_data;
};

struct cyttsp4 {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct regulator *vdd;
	struct regulator *vddio;
	struct gpio_desc *reset_gpiod;

	struct mutex lock; /* serializes hardware state & mode transitions */
	struct mutex bus_lock; /* serializes xfer_buf I2C transactions */
	wait_queue_head_t wait_q;
	struct work_struct recovery_work;
	struct delayed_work watchdog_work;

	struct cyttsp4_sysinfo si;
	enum cyttsp4_mode mode;
	bool powered;
	bool started;
	bool mode_change_pending;
	bool recovery_queued;
	unsigned int max_slots;
	int num_prv_tch;
	u8 xfer_buf[CY_I2C_XFER_BUF_SIZE];
};

static const u8 cyttsp4_ldr_exit[] = {
	0xFF, 0x01, 0x3B, 0x00, 0x00, 0x4F, 0x6D, 0x17
};

static const u8 cyttsp4_ldr_err_app[] = {
	0x01, 0x02, 0x00, 0x00, 0x55, 0xDD, 0x17
};

static int cyttsp4_i2c_read(struct cyttsp4 *ts, u16 addr, void *values,
			    size_t length)
{
	struct i2c_client *client = ts->client;
	u8 *dst = values;
	int rc = 0;

	mutex_lock(&ts->bus_lock);

	while (length > 0) {
		size_t chunk = min_t(size_t, length, CY_I2C_MAX_XFER);
		u8 client_addr = client->addr | ((addr >> 8) & 0x1);
		struct i2c_msg msgs[] = {
			{
				.addr = client_addr,
				.flags = 0,
				.len = 1,
				.buf = &ts->xfer_buf[0],
			},
			{
				.addr = client_addr,
				.flags = I2C_M_RD,
				.len = chunk,
				.buf = &ts->xfer_buf[1],
			},
		};

		ts->xfer_buf[0] = addr & 0xFF;

		rc = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
		if (rc < 0)
			break;
		if (rc != ARRAY_SIZE(msgs)) {
			rc = -EIO;
			break;
		}
		rc = 0;

		memcpy(dst, &ts->xfer_buf[1], chunk);

		length -= chunk;
		dst += chunk;
		addr += chunk;
	}

	mutex_unlock(&ts->bus_lock);
	return rc;
}

static int cyttsp4_i2c_write(struct cyttsp4 *ts, u16 addr, const void *values,
			     size_t length)
{
	struct i2c_client *client = ts->client;
	const u8 *src = values;
	int rc = 0;

	mutex_lock(&ts->bus_lock);

	while (length > 0) {
		size_t chunk = min_t(size_t, length, CY_I2C_MAX_XFER);
		u8 client_addr = client->addr | ((addr >> 8) & 0x1);
		struct i2c_msg msg = {
			.addr = client_addr,
			.flags = 0,
			.len = chunk + 1,
			.buf = ts->xfer_buf,
		};

		ts->xfer_buf[0] = addr & 0xFF;
		memcpy(&ts->xfer_buf[1], src, chunk);

		rc = i2c_transfer(client->adapter, &msg, 1);
		if (rc < 0)
			break;
		if (rc != 1) {
			rc = -EIO;
			break;
		}
		rc = 0;

		length -= chunk;
		src += chunk;
		addr += chunk;
	}

	mutex_unlock(&ts->bus_lock);
	return rc;
}

static int cyttsp4_power_on(struct cyttsp4 *ts)
{
	int rc;

	if (ts->powered)
		return 0;

	/* Digital I/O rail (vddio) must be brought up before analog vdd. */
	rc = regulator_enable(ts->vddio);
	if (rc) {
		dev_err(&ts->client->dev, "failed to enable vddio: %d\n", rc);
		return rc;
	}

	rc = regulator_enable(ts->vdd);
	if (rc) {
		dev_err(&ts->client->dev, "failed to enable vdd: %d\n", rc);
		regulator_disable(ts->vddio);
		return rc;
	}

	ts->powered = true;
	msleep(CY_POWER_SETTLE_MS);

	return 0;
}

static void cyttsp4_power_off(struct cyttsp4 *ts)
{
	if (!ts->powered)
		return;

	regulator_disable(ts->vdd);
	regulator_disable(ts->vddio);
	ts->powered = false;
	msleep(CY_POWER_SETTLE_MS);
}

static int cyttsp4_hw_reset(struct cyttsp4 *ts)
{
	if (ts->reset_gpiod) {
		gpiod_set_value_cansleep(ts->reset_gpiod, 1);
		msleep(CY_RESET_PULSE_MS);
		gpiod_set_value_cansleep(ts->reset_gpiod, 0);
		msleep(CY_POWER_SETTLE_MS);
		return 0;
	}

	/* Without a reset GPIO, perform a hard reset by power-cycling rails. */
	cyttsp4_power_off(ts);
	return cyttsp4_power_on(ts);
}

static int cyttsp4_handshake(struct cyttsp4 *ts, u8 mode)
{
	u8 cmd = mode ^ CY_HST_TOGGLE;

	if (mode & CY_HST_MODE_CHANGE)
		return 0;

	return cyttsp4_i2c_write(ts, CY_REG_BASE, &cmd, sizeof(cmd));
}

static int cyttsp4_parse_tch_param(struct cyttsp4_tch_abs_params *dst,
				   const struct cyttsp4_tch_rec_params *src,
				   u8 rec_size)
{
	unsigned int nbits = src->size;

	dst->ofs = src->loc & CY_BYTE_OFS_MASK;
	dst->bofs = (src->loc & CY_BOFS_MASK) >> CY_BOFS_SHIFT;
	dst->size = DIV_ROUND_UP(nbits, 8);
	dst->mask = nbits >= 32 ? U32_MAX : (BIT(nbits) - 1);

	if (dst->size && (unsigned int)dst->ofs + dst->size > rec_size)
		return -EINVAL;

	return 0;
}

static int cyttsp4_read_sysinfo(struct cyttsp4 *ts)
{
	struct device *dev = &ts->client->dev;
	struct cyttsp4_sysinfo *si = &ts->si;
	struct cyttsp4_sysinfo_data si_data;
	struct cyttsp4_cydata cydata;
	struct cyttsp4_test test;
	struct cyttsp4_pcfg pcfg;
	struct cyttsp4_opcfg opcfg;
	u16 cydata_ofs, test_ofs, pcfg_ofs, opcfg_ofs, ddata_ofs;
	size_t head_sz;
	enum cyttsp4_tch_abs abs;
	int i, rc;

	rc = cyttsp4_i2c_read(ts, CY_REG_BASE, &si_data, sizeof(si_data));
	if (rc)
		return rc;

	/* On subsequent starts after probe, just acknowledge SYSINFO mode. */
	if (si->ready)
		return cyttsp4_handshake(ts, si_data.hst_mode);

	cydata_ofs = be16_to_cpu(si_data.cydata_ofs);
	test_ofs = be16_to_cpu(si_data.test_ofs);
	pcfg_ofs = be16_to_cpu(si_data.pcfg_ofs);
	opcfg_ofs = be16_to_cpu(si_data.opcfg_ofs);
	ddata_ofs = be16_to_cpu(si_data.ddata_ofs);

	if (test_ofs <= cydata_ofs || pcfg_ofs <= test_ofs ||
	    opcfg_ofs <= pcfg_ofs || ddata_ofs <= opcfg_ofs) {
		dev_err(dev, "invalid sysinfo section offsets\n");
		return -EINVAL;
	}

	head_sz = offsetof(struct cyttsp4_cydata, mfgid_sz) +
		  sizeof(cydata.mfgid_sz);

	rc = cyttsp4_i2c_read(ts, cydata_ofs, &cydata, head_sz);
	if (rc)
		return rc;

	if ((size_t)(test_ofs - cydata_ofs) != sizeof(cydata) + cydata.mfgid_sz) {
		dev_err(dev, "unexpected cydata size (%u vs %zu)\n",
			test_ofs - cydata_ofs, sizeof(cydata) + cydata.mfgid_sz);
		return -EINVAL;
	}

	si->ttpid = be16_to_cpu(cydata.ttpid);
	si->fw_ver_major = cydata.fw_ver_major;
	si->fw_ver_minor = cydata.fw_ver_minor;
	si->bl_ver_major = cydata.blver_major;
	si->bl_ver_minor = cydata.blver_minor;

	rc = cyttsp4_i2c_read(ts, test_ofs, &test, sizeof(test));
	if (rc)
		return rc;

	if (test.post_codel & CY_POST_CODEL_WDG_RST)
		dev_info(dev, "controller reset was watchdog reset\n");
	if (!(test.post_codel & CY_POST_CODEL_CFG_CRC_OK))
		dev_warn(dev, "controller config CRC failed (0x%02x)\n",
			 test.post_codel);
	if (!(test.post_codel & CY_POST_CODEL_PANEL_TEST_OK))
		dev_warn(dev, "controller panel test failed (0x%02x)\n",
			 test.post_codel);

	rc = cyttsp4_i2c_read(ts, pcfg_ofs, &pcfg, sizeof(pcfg));
	if (rc)
		return rc;

	si->max_x = be16_to_cpu(pcfg.res_x) & CY_PCFG_RES_MASK;
	si->max_y = be16_to_cpu(pcfg.res_y) & CY_PCFG_RES_MASK;
	si->max_p = be16_to_cpu(pcfg.max_z);

	if ((size_t)(ddata_ofs - opcfg_ofs) < sizeof(opcfg)) {
		dev_err(dev, "opcfg section too small (%u)\n",
			ddata_ofs - opcfg_ofs);
		return -EINVAL;
	}

	rc = cyttsp4_i2c_read(ts, opcfg_ofs, &opcfg, sizeof(opcfg));
	if (rc)
		return rc;

	si->rep_ofs = opcfg.rep_ofs;
	si->tt_stat_ofs = opcfg.tt_stat_ofs;
	si->max_tchs = opcfg.max_tchs & CY_BYTE_OFS_MASK;
	si->tch_rec_size = opcfg.tch_rec_size & CY_BYTE_OFS_MASK;

	if (!si->max_tchs || si->max_tchs > CY_TMA4XX_MAX_TCH ||
	    !si->tch_rec_size || si->tt_stat_ofs < si->rep_ofs + 2) {
		dev_err(dev, "invalid touch config: max_tchs=%u rec_size=%u\n",
			si->max_tchs, si->tch_rec_size);
		return -EINVAL;
	}

	for (abs = CY_TCH_X; abs < CY_NUM_TCH_FIELDS; abs++) {
		rc = cyttsp4_parse_tch_param(&si->tch_abs[abs],
					     &opcfg.tch_rec_old[abs],
					     si->tch_rec_size);
		if (rc)
			return rc;
	}

	if (si->tch_rec_size > CY_TMA1036_TCH_REC_SIZE) {
		for (i = 0; i < CY_NUM_EXT_TCH_FIELDS; abs++, i++) {
			rc = cyttsp4_parse_tch_param(&si->tch_abs[abs],
						     &opcfg.tch_rec_new[i],
						     si->tch_rec_size);
			if (rc)
				return rc;
		}
	}

	si->mode_size = si->tt_stat_ofs + 1;
	si->data_size = (size_t)si->max_tchs * si->tch_rec_size;

	si->xy_mode = devm_kzalloc(dev, si->mode_size, GFP_KERNEL);
	if (!si->xy_mode)
		return -ENOMEM;

	si->xy_data = devm_kzalloc(dev, si->data_size, GFP_KERNEL);
	if (!si->xy_data)
		return -ENOMEM;

	dev_info(dev, "ttpid=0x%04x fw=%u.%u bl=%u.%u res=%ux%u max_tch=%u rec_sz=%u\n",
		 si->ttpid, si->fw_ver_major, si->fw_ver_minor,
		 si->bl_ver_major, si->bl_ver_minor,
		 si->max_x, si->max_y, si->max_tchs, si->tch_rec_size);

	si->ready = true;
	return cyttsp4_handshake(ts, si_data.hst_mode);
}

static void cyttsp4_start_watchdog(struct cyttsp4 *ts)
{
	schedule_delayed_work(&ts->watchdog_work,
			      msecs_to_jiffies(CY_WATCHDOG_TIMEOUT_MS));
}

static void cyttsp4_queue_recovery_locked(struct cyttsp4 *ts)
{
	if (ts->started && !ts->recovery_queued) {
		ts->recovery_queued = true;
		schedule_work(&ts->recovery_work);
	}
}

static void cyttsp4_lift_all(struct cyttsp4 *ts)
{
	if (!ts->input || !ts->num_prv_tch)
		return;

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	ts->num_prv_tch = 0;
}

static int cyttsp4_extract_axis(const struct cyttsp4_tch_abs_params *p,
				const u8 *rec)
{
	u32 val = 0;
	u8 i;

	for (i = 0; i < p->size; i++)
		val = (val << 8) | (rec[p->ofs + i] >> p->bofs);

	return val & p->mask;
}

static void cyttsp4_report_touches(struct cyttsp4 *ts)
{
	struct cyttsp4_sysinfo *si = &ts->si;
	u8 rep_len, rep_stat, tt_stat, num_tch;
	int i, rc;

	if (!ts->input)
		return;

	rc = cyttsp4_i2c_read(ts, CY_REG_BASE, si->xy_mode, si->mode_size);
	if (rc) {
		dev_err(&ts->client->dev, "failed reading status regs: %d\n", rc);
		return;
	}

	rep_len = si->xy_mode[si->rep_ofs];
	rep_stat = si->xy_mode[si->rep_ofs + 1];
	tt_stat = si->xy_mode[si->tt_stat_ofs];
	num_tch = CY_GET_NUM_TOUCHES(tt_stat);

	if (rep_len == 0 && num_tch > 0)
		return;

	if (num_tch > si->max_tchs)
		num_tch = si->max_tchs;

	if (num_tch > 0) {
		rc = cyttsp4_i2c_read(ts, si->tt_stat_ofs + 1, si->xy_data,
				      (size_t)num_tch * si->tch_rec_size);
		if (rc) {
			dev_err(&ts->client->dev,
				"failed reading touch records: %d\n", rc);
			return;
		}
	}

	if (CY_IS_BAD_PKT(rep_stat))
		return;

	if (!num_tch) {
		cyttsp4_lift_all(ts);
		return;
	}

	for (i = 0; i < num_tch; i++) {
		const u8 *rec = si->xy_data + (size_t)i * si->tch_rec_size;
		int obj = cyttsp4_extract_axis(&si->tch_abs[CY_TCH_O], rec);
		int slot = cyttsp4_extract_axis(&si->tch_abs[CY_TCH_T], rec);
		int ev = cyttsp4_extract_axis(&si->tch_abs[CY_TCH_E], rec);
		int x, y, p;

		if (obj == CY_OBJ_PROXIMITY)
			continue;

		if (slot < 0 || (unsigned int)slot >= ts->max_slots)
			continue;

		if (ev == CY_EV_LIFTOFF) {
			input_mt_slot(ts->input, slot);
			input_mt_report_slot_inactive(ts->input);
			continue;
		}

		x = cyttsp4_extract_axis(&si->tch_abs[CY_TCH_X], rec);
		y = cyttsp4_extract_axis(&si->tch_abs[CY_TCH_Y], rec);
		p = cyttsp4_extract_axis(&si->tch_abs[CY_TCH_P], rec);

		input_mt_slot(ts->input, slot);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		input_report_abs(ts->input, ABS_MT_PRESSURE, p);

		if (si->tch_rec_size > CY_TMA1036_TCH_REC_SIZE) {
			int maj = cyttsp4_extract_axis(&si->tch_abs[CY_TCH_MAJ],
						       rec);
			int min = cyttsp4_extract_axis(&si->tch_abs[CY_TCH_MIN],
						       rec);
			s8 orient = (s8)cyttsp4_extract_axis(&si->tch_abs[CY_TCH_OR],
							     rec);

			if (p > 0 && maj == 0) {
				maj = 1;
				min = 1;
			}
			input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, maj);
			input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, min);
			input_report_abs(ts->input, ABS_MT_ORIENTATION, orient);
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	ts->num_prv_tch = num_tch;
}

static irqreturn_t cyttsp4_irq(int irq, void *data)
{
	struct cyttsp4 *ts = data;
	struct device *dev = &ts->client->dev;
	enum cyttsp4_mode cur_mode;
	u8 mode[3];
	int rc;

	mutex_lock(&ts->lock);

	if (!ts->powered)
		goto out;

	rc = cyttsp4_i2c_read(ts, CY_REG_BASE, mode, sizeof(mode));
	if (rc) {
		dev_err(dev, "irq status read failed: %d\n", rc);
		goto out;
	}

	if (CY_IS_BOOTLOADER(mode[0], mode[1])) {
		if (ts->mode == CY_MODE_BOOTLOADER) {
			wake_up(&ts->wait_q);
			goto out;
		}
		if (ts->mode != CY_MODE_UNKNOWN) {
			ts->mode = CY_MODE_UNKNOWN;
			cyttsp4_queue_recovery_locked(ts);
			goto out;
		}
		ts->mode = CY_MODE_BOOTLOADER;
		wake_up(&ts->wait_q);
		goto out;
	}

	switch (mode[0] & CY_HST_MODE_MASK) {
	case CY_HST_OPERATE:
		cur_mode = CY_MODE_OPERATIONAL;
		break;
	case CY_HST_SYSINFO:
		cur_mode = CY_MODE_SYSINFO;
		break;
	default:
		cur_mode = CY_MODE_UNKNOWN;
		dev_dbg(dev, "unexpected HST mode 0x%02x\n", mode[0]);
		break;
	}

	if (ts->mode_change_pending && !(mode[0] & CY_HST_MODE_CHANGE)) {
		ts->mode_change_pending = false;
		ts->mode = cur_mode;
		wake_up(&ts->wait_q);
		goto handshake;
	}

	if (!(mode[0] & CY_HST_MODE_CHANGE) && ts->mode != cur_mode) {
		dev_warn(dev, "unexpected mode %d -> %d; recovering\n",
			 ts->mode, cur_mode);
		cyttsp4_queue_recovery_locked(ts);
		goto out;
	}

	if (ts->mode == CY_MODE_OPERATIONAL)
		cyttsp4_report_touches(ts);

handshake:
	cyttsp4_handshake(ts, mode[0]);

out:
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

static int cyttsp4_set_operational(struct cyttsp4 *ts)
{
	u8 mode;
	long t;
	int rc;

	mutex_lock(&ts->lock);
	rc = cyttsp4_i2c_read(ts, CY_REG_BASE, &mode, sizeof(mode));
	if (rc) {
		mutex_unlock(&ts->lock);
		return rc;
	}

	mode = (mode & ~CY_HST_MODE_MASK) | CY_HST_OPERATE | CY_HST_MODE_CHANGE;
	ts->mode_change_pending = true;
	rc = cyttsp4_i2c_write(ts, CY_REG_BASE, &mode, sizeof(mode));
	mutex_unlock(&ts->lock);
	if (rc)
		return rc;

	t = wait_event_timeout(ts->wait_q, !ts->mode_change_pending,
			       msecs_to_jiffies(CY_MODE_CHANGE_TIMEOUT_MS));
	if (!t) {
		mutex_lock(&ts->lock);
		ts->mode_change_pending = false;
		mutex_unlock(&ts->lock);
		dev_err(&ts->client->dev, "timeout entering operational mode\n");
		return -ETIMEDOUT;
	}

	return 0;
}

static int cyttsp4_startup(struct cyttsp4 *ts)
{
	struct device *dev = &ts->client->dev;
	int retry, rc = -ETIMEDOUT;
	long t;

	for (retry = 0; retry < CY_STARTUP_RETRIES; retry++) {
		mutex_lock(&ts->lock);
		if (!ts->started) {
			mutex_unlock(&ts->lock);
			return 0;
		}
		ts->mode = CY_MODE_UNKNOWN;
		ts->mode_change_pending = false;
		rc = cyttsp4_hw_reset(ts);
		mutex_unlock(&ts->lock);
		if (rc)
			continue;

		t = wait_event_timeout(ts->wait_q,
				       ts->mode == CY_MODE_BOOTLOADER,
				       msecs_to_jiffies(CY_RESET_TIMEOUT_MS));
		if (!t) {
			dev_err(dev, "timeout waiting for BL heartbeat\n");
			rc = -ETIMEDOUT;
			continue;
		}

		mutex_lock(&ts->lock);
		ts->mode_change_pending = true;
		rc = cyttsp4_i2c_write(ts, CY_REG_BASE, cyttsp4_ldr_exit,
				       sizeof(cyttsp4_ldr_exit));
		mutex_unlock(&ts->lock);
		if (rc)
			continue;

		t = wait_event_timeout(ts->wait_q,
				       ts->mode == CY_MODE_SYSINFO,
				       msecs_to_jiffies(CY_MODE_CHANGE_TIMEOUT_MS));
		if (!t) {
			u8 buf[sizeof(cyttsp4_ldr_err_app)];

			mutex_lock(&ts->lock);
			ts->mode_change_pending = false;
			mutex_unlock(&ts->lock);

			if (!cyttsp4_i2c_read(ts, CY_REG_BASE, buf, sizeof(buf)) &&
			    !memcmp(buf, cyttsp4_ldr_err_app, sizeof(buf))) {
				dev_err(dev, "invalid touch app in controller flash\n");
				return -EIO;
			}
			dev_err(dev, "timeout waiting for sysinfo mode\n");
			rc = -ETIMEDOUT;
			continue;
		}

		rc = cyttsp4_read_sysinfo(ts);
		if (rc)
			continue;

		rc = cyttsp4_set_operational(ts);
		if (rc)
			continue;

		mutex_lock(&ts->lock);
		cyttsp4_lift_all(ts);
		if (ts->started)
			cyttsp4_start_watchdog(ts);
		mutex_unlock(&ts->lock);

		return 0;
	}

	return rc;
}

static void cyttsp4_watchdog_work(struct work_struct *work)
{
	struct cyttsp4 *ts = container_of(work, struct cyttsp4,
					  watchdog_work.work);
	u8 mode[2];
	int rc;

	mutex_lock(&ts->lock);
	if (!ts->started || !ts->powered)
		goto out;

	rc = cyttsp4_i2c_read(ts, CY_REG_BASE, mode, sizeof(mode));
	if (rc || CY_IS_BOOTLOADER(mode[0], mode[1])) {
		dev_warn(&ts->client->dev,
			 "watchdog check failed (rc=%d, mode=%02x %02x); restarting\n",
			 rc, mode[0], mode[1]);
		cyttsp4_queue_recovery_locked(ts);
		goto out;
	}

	cyttsp4_start_watchdog(ts);
out:
	mutex_unlock(&ts->lock);
}

static void cyttsp4_recovery_work(struct work_struct *work)
{
	struct cyttsp4 *ts = container_of(work, struct cyttsp4, recovery_work);
	int rc;

	cancel_delayed_work_sync(&ts->watchdog_work);

	if (!ts->started)
		goto clear;

	rc = cyttsp4_startup(ts);
	if (rc)
		dev_err(&ts->client->dev, "controller recovery failed: %d\n", rc);

clear:
	mutex_lock(&ts->lock);
	ts->recovery_queued = false;
	mutex_unlock(&ts->lock);
}

static int cyttsp4_start(struct cyttsp4 *ts)
{
	int rc;

	if (ts->started)
		return 0;

	ts->started = true;
	enable_irq(ts->client->irq);

	rc = cyttsp4_startup(ts);
	if (rc) {
		ts->started = false;
		disable_irq(ts->client->irq);
		mutex_lock(&ts->lock);
		cyttsp4_power_off(ts);
		ts->mode = CY_MODE_UNKNOWN;
		mutex_unlock(&ts->lock);
	}

	return rc;
}

static void cyttsp4_stop(struct cyttsp4 *ts)
{
	if (!ts->started)
		return;

	mutex_lock(&ts->lock);
	ts->started = false;
	mutex_unlock(&ts->lock);

	cancel_delayed_work_sync(&ts->watchdog_work);
	cancel_work_sync(&ts->recovery_work);
	disable_irq(ts->client->irq);

	mutex_lock(&ts->lock);
	cyttsp4_lift_all(ts);
	cyttsp4_power_off(ts);
	ts->mode = CY_MODE_UNKNOWN;
	mutex_unlock(&ts->lock);
}

static int cyttsp4_input_open(struct input_dev *dev)
{
	struct cyttsp4 *ts = input_get_drvdata(dev);

	return cyttsp4_start(ts);
}

static void cyttsp4_input_close(struct input_dev *dev)
{
	struct cyttsp4 *ts = input_get_drvdata(dev);

	cyttsp4_stop(ts);
}

static void cyttsp4_devm_cleanup(void *data)
{
	struct cyttsp4 *ts = data;

	cyttsp4_stop(ts);
}

static int cyttsp4_init_input_dev(struct cyttsp4 *ts)
{
	struct device *dev = &ts->client->dev;
	struct cyttsp4_sysinfo *si = &ts->si;
	struct input_dev *input;
	unsigned int max_x, max_y, max_p, max_slots;
	int rc;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	ts->input = input;

	input->name = "Cypress TrueTouch Gen4 Touchscreen";
	input->phys = "input/ts";
	input->id.bustype = BUS_I2C;
	input->open = cyttsp4_input_open;
	input->close = cyttsp4_input_close;
	input_set_drvdata(input, ts);

	max_x = si->max_x ? si->max_x - 1 : 479;
	max_y = si->max_y ? si->max_y - 1 : 799;
	max_p = si->max_p ? si->max_p : 255;

	max_slots = si->tch_abs[CY_TCH_T].mask + 1;
	if (!max_slots || max_slots > CY_TMA4XX_MAX_TCH)
		max_slots = si->max_tchs;
	ts->max_slots = max_slots;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, max_y, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, max_p, 0, 0);

	if (si->tch_rec_size > CY_TMA1036_TCH_REC_SIZE) {
		input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
		input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
		input_set_abs_params(input, ABS_MT_ORIENTATION, -128, 127, 0, 0);
	}

	touchscreen_parse_properties(input, true, &ts->prop);

	rc = input_mt_init_slots(input, max_slots,
				 INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (rc)
		return rc;

	return input_register_device(input);
}

static int cyttsp4_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cyttsp4 *ts;
	unsigned long irq_flags;
	int rc;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(dev, "I2C functionality not supported\n");
		return -EIO;
	}

	if (client->irq <= 0) {
		dev_err(dev, "invalid IRQ %d\n", client->irq);
		return -EINVAL;
	}

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	i2c_set_clientdata(client, ts);

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd),
				     "failed to get vdd regulator\n");

	ts->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ts->vddio))
		return dev_err_probe(dev, PTR_ERR(ts->vddio),
				     "failed to get vddio regulator\n");

	ts->reset_gpiod = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpiod))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpiod),
				     "failed to get reset gpio\n");

	rc = devm_mutex_init(dev, &ts->lock);
	if (rc)
		return rc;

	rc = devm_mutex_init(dev, &ts->bus_lock);
	if (rc)
		return rc;

	init_waitqueue_head(&ts->wait_q);
	INIT_WORK(&ts->recovery_work, cyttsp4_recovery_work);
	INIT_DELAYED_WORK(&ts->watchdog_work, cyttsp4_watchdog_work);

	irq_flags = irq_get_trigger_type(client->irq);
	if (irq_flags == IRQF_TRIGGER_NONE)
		irq_flags = IRQF_TRIGGER_FALLING;
	irq_flags |= IRQF_ONESHOT | IRQF_NO_AUTOEN;

	rc = devm_request_threaded_irq(dev, client->irq, NULL, cyttsp4_irq,
				       irq_flags, dev_name(dev), ts);
	if (rc)
		return dev_err_probe(dev, rc, "failed to request irq %d\n",
				     client->irq);

	rc = devm_add_action_or_reset(dev, cyttsp4_devm_cleanup, ts);
	if (rc)
		return rc;

	/* Probe hardware once to populate SYSINFO, then power down until open. */
	rc = cyttsp4_start(ts);
	if (rc)
		return dev_err_probe(dev, rc, "controller startup failed\n");

	cyttsp4_stop(ts);

	return cyttsp4_init_input_dev(ts);
}

static int cyttsp4_suspend(struct device *dev)
{
	struct cyttsp4 *ts = dev_get_drvdata(dev);

	mutex_lock(&ts->input->mutex);
	if (input_device_enabled(ts->input))
		cyttsp4_stop(ts);
	mutex_unlock(&ts->input->mutex);

	return 0;
}

static int cyttsp4_resume(struct device *dev)
{
	struct cyttsp4 *ts = dev_get_drvdata(dev);
	int rc = 0;

	mutex_lock(&ts->input->mutex);
	if (input_device_enabled(ts->input))
		rc = cyttsp4_start(ts);
	mutex_unlock(&ts->input->mutex);

	return rc;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cyttsp4_pm_ops, cyttsp4_suspend, cyttsp4_resume);

static const struct i2c_device_id cyttsp4_i2c_id[] = {
	{ "cy8ctma445" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cyttsp4_i2c_id);

static const struct of_device_id cyttsp4_of_match[] = {
	{ .compatible = "cypress,cy8ctma445" },
	{ }
};
MODULE_DEVICE_TABLE(of, cyttsp4_of_match);

static struct i2c_driver cyttsp4_driver = {
	.driver = {
		.name = "cyttsp4",
		.of_match_table = cyttsp4_of_match,
		.pm = pm_sleep_ptr(&cyttsp4_pm_ops),
	},
	.probe = cyttsp4_probe,
	.id_table = cyttsp4_i2c_id,
};

module_i2c_driver(cyttsp4_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Cypress TrueTouch Gen4 (CY8CTMA445) I2C touchscreen driver");
MODULE_AUTHOR("Cypress Semiconductor");
MODULE_AUTHOR("Giammarco Senatore <giammasena@gmail.com>");
