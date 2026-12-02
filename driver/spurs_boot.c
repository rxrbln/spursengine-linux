// SPDX-License-Identifier: GPL-2.0
/*
 * Toshiba SpursEngine: firmware boot, SCP reset, mailbox 7 requests,
 * fatal errors and the heartbeat watchdog.
 *
 * Boot: hold the SCP in reset, copy the first 8 KB of the payload into
 * the SCP window, hand the card a descriptor list of the whole payload at
 * card address 0xb1000000, release reset and serve its boot requests on
 * mailbox 0 until the init reply and the boot-complete event arrive.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <linux/delay.h>
#include <linux/unaligned.h>
#include "spurs.h"

int spurs_scp_hold(struct spurs_dev *d)
{
	if (spurs_rd(d, REG_SY_SCPRST) == SCP_RESET_VALUE)
		return -ENODEV;
	spurs_wr(d, REG_SY_SCPRST, 1);
	udelay(1);
	return spurs_rd(d, REG_SY_SCPRST) == 1 ? 0 : -ETIMEDOUT;
}

static int spurs_scp_release(struct spurs_dev *d)
{
	u32 r = spurs_rd(d, REG_SY_SCPRST);

	if (r == SCP_RESET_VALUE)
		return -ENODEV;
	if (r != 1)
		return -EBUSY;
	spurs_wr(d, REG_SY_SVR0, SCP_SVR0_VALUE);
	spurs_wr(d, REG_RESET_PHASE, spurs_reset_phase);
	spurs_wr(d, REG_SY_SCPRST, 0);
	return 0;
}

void spurs_fw_free(struct spurs_dev *d)
{
	unsigned int i;

	for (i = 0; i < d->fw_chunks; i++)
		spurs_dma_free(d, &d->fw_chunk[i]);
	d->fw_chunks = 0;
	d->fw_size = 0;
	spurs_dma_free(d, &d->boot_desc);
}

/* payload into DMA chunks and the boot descriptor list */
static int spurs_fw_load(struct spurs_dev *d)
{
	struct device *dev = &d->pdev->dev;
	const struct firmware *fw;
	const u8 *payload;
	size_t size, off;
	unsigned int i;
	int ret;

	ret = request_firmware(&fw, spurs_fw_name, dev);
	if (ret)
		return ret;
	if (fw->size <= FW_HEADER_SIZE || fw->size - FW_HEADER_SIZE > FW_PAYLOAD_MAX ||
	    memcmp(fw->data, "SPURS", 5) || fw->data[0x10] != '0') {
		dev_err(dev, "%s: not a SpursEngine firmware image\n", spurs_fw_name);
		ret = -EINVAL;
		goto out;
	}
	payload = fw->data + FW_HEADER_SIZE;
	size = fw->size - FW_HEADER_SIZE;

	ret = spurs_dma_alloc(d, &d->boot_desc, round_up(BOOT_DESC_MAX * BOOT_DESC_SIZE, 128));
	if (ret)
		goto out;
	for (off = 0, i = 0; off < size; off += FW_CHUNK, i++) {
		size_t n = min_t(size_t, size - off, FW_CHUNK);
		u8 *e = d->boot_desc.va + i * BOOT_DESC_SIZE;

		ret = spurs_dma_alloc(d, &d->fw_chunk[i], FW_CHUNK);
		if (ret)
			goto out;
		d->fw_chunks = i + 1;
		memcpy(d->fw_chunk[i].va, payload + off, n);
		memset(e, 0, BOOT_DESC_SIZE);
		put_unaligned_be32(off + n < size, e);
		put_unaligned_be32(n, e + 0x14);
		put_unaligned_be64(d->fw_chunk[i].bus, e + 8);
		put_unaligned_be32(FW_CARD_BASE + off, e + 0x10);
	}
	d->fw_size = size;
	dev_info(dev, "firmware %.17s, %zu bytes in %u descriptors\n", fw->data, size, d->fw_chunks);
out:
	if (ret)
		spurs_fw_free(d);
	release_firmware(fw);
	return ret;
}

/* copy payload bytes [off, off + n) to the SCP window at dst */
static int spurs_fw_to_window(struct spurs_dev *d, size_t off, u32 dst, size_t n)
{
	if (off + n > d->fw_size || dst + n > BOOT_WINDOW_SIZE ||
	    BOOT_WINDOW + BOOT_WINDOW_SIZE > d->bar_size)
		return -EINVAL;
	while (n) {
		size_t c = min_t(size_t, n, FW_CHUNK - off % FW_CHUNK);

		/* 64-bit stores like the Windows driver's memcpy, byte order kept */
		__iowrite64_copy(d->mmio + BOOT_WINDOW + dst,
				 d->fw_chunk[off / FW_CHUNK].va + off % FW_CHUNK, DIV_ROUND_UP(c, 8));
		off += c;
		dst += c;
		n -= c;
	}
	return 0;
}

static void spurs_init_block(struct spurs_dev *d)
{
	u8 *b = d->init.va;
	unsigned int units = d->pl_pool.size / PL_UNIT_SIZE;

	memset(b, 0, INIT_BLOCK_SIZE);
	put_unaligned_be32(INIT_VERSION, b);
	put_unaligned_be32(1 | (spurs_wdt_disable ? 2 : 0) | (spurs_wdt_api_switch & 1) << 2 |
			   (spurs_gpio_d3hot & 3) << 4, b + 4);
	b[8] = EVENT_SLOTS_MAX;
	b[9] = CMD_SLOTS_MAX;
	b[10] = CMD_SLOTS_MAX;
	b[11] = XFER_INDEX_MAX;
	put_unaligned_be32(spurs_sp3_info, b + 0x0c);
	put_unaligned_be64(d->events.bus, b + 0x10);
	put_unaligned_be64(d->cmd_ring.bus, b + 0x18);
	put_unaligned_be64(d->res_ring.bus, b + 0x20);
	/* one page-list pool chunk, so tag n lies at pool + n * stride */
	b[0x28] = units;
	put_unaligned_be64(d->pl_pool.bus, b + 0x30);
	put_unaligned_be64(d->trace.bus, b + 0x70);
	put_unaligned_be32(TRACE_SIZE, b + 0x78);
	wmb();
	spurs_mbox(d, 0, upper_32_bits(d->init.bus));
	spurs_mbox(d, 1, lower_32_bits(d->init.bus) | 0x40 | (spurs_pci_inorder & 1));
}

static int spurs_init_reply(struct spurs_dev *d)
{
	const u8 *r = d->init.va + INIT_REPLY;
	unsigned int i, n, tags;

	for (i = 0; i < 100 && !READ_ONCE(r[0x18]); i++)
		udelay(10);
	rmb();
	d->fw_version = get_unaligned_be32(r);
	d->slm_size = r[0x08];
	tags = get_unaligned_be16(r + 0x10);
	d->n_events = min_t(unsigned int, r[0x18], EVENT_SLOTS_MAX);
	d->n_cmd = min_t(unsigned int, r[0x19], CMD_SLOTS_MAX);
	d->n_res = min_t(unsigned int, r[0x1a], CMD_SLOTS_MAX);
	d->xfer_index = min_t(unsigned int, r[0x1b], XFER_INDEX_MAX);
	n = d->xfer_index;
	d->max_transfer = n ? n << 20 : 2 << 20;
	d->max_pages = n ? n * 0x100 + 0x10 : 0x210;
	d->pl_stride = d->max_pages * 8;
	d->n_tags = min3(tags, (unsigned int)(d->pl_pool.size / d->pl_stride), (unsigned int)PL_UNITS);
	if (!d->n_events || !d->n_cmd || !d->n_res || !d->n_tags) {
		dev_err(&d->pdev->dev, "bad init reply: events %u, cmd %u, res %u, tags %u\n",
			d->n_events, d->n_cmd, d->n_res, d->n_tags);
		return -EIO;
	}
	dev_info(&d->pdev->dev,
		 "runtime %08x, SLM %u MB, %u events, %u command / %u response slots, %u tags, %u MB transfers\n",
		 d->fw_version, d->slm_size * 64, d->n_events, d->n_cmd, d->n_res, d->n_tags,
		 d->max_transfer >> 20);
	return 0;
}

static void spurs_boot_fail(struct spurs_dev *d, int err)
{
	d->boot_result = err;
	spurs_scp_hold(d);
	d->fw_state = SPURS_FW_PANIC;
	wake_up_all(&d->state_wq);
}

/* mailbox 0 while booting; lock held */
void spurs_boot_request(struct spurs_dev *d, u32 v)
{
	u32 desc = round_up(d->fw_chunks * BOOT_DESC_SIZE, 128);

	d->boot_status[0] = v;
	dev_dbg(&d->pdev->dev, "boot request %08x, mailbox 5 %08x\n", v, d->boot_status[1]);
	switch (v >> 24) {
	case 0x00:	/* only 1 reports the init reply written */
		if (v != 1)
			goto fail;
		if (spurs_init_reply(d)) {
			spurs_boot_fail(d, -EIO);
			return;
		}
		d->fw_state = SPURS_FW_INITTING;
		wake_up_all(&d->state_wq);
		return;
	case 0x01:	/* copy cc * 128 bytes from payload ss * 128 to window dd * 128 */
		if (spurs_fw_to_window(d, (v >> 16 & 0xff) << 7, (v >> 8 & 0xff) << 7, (v & 0xff) << 7))
			goto fail;
		break;
	case 0x02:	/* init block */
		if (v & 0x00ff0000)
			goto fail;
		spurs_init_block(d);
		return;
	case 0x03:	/* boot descriptor list */
		dev_dbg(&d->pdev->dev, "boot descriptors at %pad, %u bytes\n", &d->boot_desc.bus, desc);
		spurs_mbox(d, 1, upper_32_bits(d->boot_desc.bus));
		spurs_mbox(d, 2, lower_32_bits(d->boot_desc.bus) | (spurs_xdr_test & 0x7f));
		spurs_mbox(d, 3, desc);
		spurs_mbox(d, 7, 0);
		break;
	default:
		goto fail;
	}
	spurs_mbox(d, 0, v);
	return;
fail:
	/* any other value is a boot error report: abort like Windows (28c88) */
	dev_err(&d->pdev->dev, "boot error %08x, mailbox 5 %08x\n", v, d->boot_status[1]);
	spurs_boot_fail(d, -EIO);
}

int spurs_boot(struct spurs_dev *d, u32 flags)
{
	struct device *dev = &d->pdev->dev;
	struct spurs_session *s;
	bool replace;
	long t;
	int ret;

	mutex_lock(&d->boot_lock);
	mutex_lock(&d->lock);
	if (d->dead) {
		ret = -ENODEV;
		goto out;
	}
	if (d->fw_state == SPURS_FW_RUNNING && !(flags & SPURS_BOOT_FORCE)) {
		ret = 0;
		goto out;
	}
	replace = d->fw_state == SPURS_FW_RUNNING || d->fw_state == SPURS_FW_PANIC;
	mutex_unlock(&d->lock);

	if (d->fw_state == SPURS_FW_RUNNING)
		spurs_mb7_request(d, MB7_SOFT_RESET_CMD);
	cancel_delayed_work_sync(&d->heartbeat);
	cancel_work_sync(&d->boot_work);

	mutex_lock(&d->lock);
	spurs_scp_hold(d);
	d->fw_state = SPURS_FW_HALTED;
	spurs_fail_all(d, -ECANCELED);
	/* the old runtime's sessions and objects are gone */
	if (replace)
		list_for_each_entry(s, &d->sessions, node) {
			s->reject = true;
			wake_up_interruptible(&s->event_wq);
		}
	if (!d->fw_chunks) {
		ret = spurs_fw_load(d);
		if (ret)
			goto out;
	}
	ret = spurs_scp_hold(d);
	if (ret)
		goto out;
	spurs_drain_mailboxes(d);
	spurs_rings_reset(d);
	/* presence check before the copy, like Windows (28902) */
	if (spurs_rd(d, BOOT_WINDOW) == SCP_RESET_VALUE) {
		ret = -ENODEV;
		goto out;
	}
	ret = spurs_fw_to_window(d, 0, 0, min_t(size_t, d->fw_size, BOOT_COPY_MAX));
	if (ret)
		goto out;
	d->boot_status[0] = d->boot_status[1] = 0;
	d->boot_result = 0;
	d->fw_version = 0;
	d->fw_state = SPURS_FW_BOOTING;
	ret = spurs_scp_release(d);
	if (ret) {
		d->fw_state = SPURS_FW_HALTED;
		goto out;
	}
	mutex_unlock(&d->lock);

	/* not interruptible: holding the SCP in the middle of a boot loses the PCI configuration */
	t = wait_event_timeout(d->state_wq,
		d->fw_state != SPURS_FW_BOOTING && d->fw_state != SPURS_FW_INITTING,
		msecs_to_jiffies(spurs_boot_timeout));

	mutex_lock(&d->lock);
	if (d->fw_state == SPURS_FW_RUNNING) {
		ret = 0;
		goto out;
	}
	ret = !t ? -ETIMEDOUT : d->boot_result ?: -EIO;
	dev_err(dev, "boot failed (%d), state %u, boot status %08x %08x\n", ret, d->fw_state,
		d->boot_status[0], d->boot_status[1]);
	spurs_scp_hold(d);
	d->fw_state = SPURS_FW_HALTED;
out:
	mutex_unlock(&d->lock);
	mutex_unlock(&d->boot_lock);
	return ret;
}

/* boot-complete event with status 0: runtime up */
void spurs_boot_work(struct work_struct *w)
{
	struct spurs_dev *d = container_of(w, struct spurs_dev, boot_work);
	__be32 cfg[4];
	u16 status = 0;
	int ret;

	mutex_lock(&d->lock);
	if (d->fw_state != SPURS_FW_INITTING) {
		mutex_unlock(&d->lock);
		return;
	}
	d->fw_state = SPURS_FW_RUNNING;
	d->heartbeat_pending = false;
	mutex_unlock(&d->lock);
	if (!spurs_wdt_disable)
		schedule_delayed_work(&d->heartbeat, 10 * HZ);

	cfg[0] = cpu_to_be32(spurs_clk_mode);
	cfg[1] = cpu_to_be32(spurs_clk_mode_limit);
	cfg[2] = cpu_to_be32(spurs_cg_disable);
	cfg[3] = cpu_to_be32(spurs_cg_delay);
	ret = spurs_sys_cmd(d, SP3_SC_SYSTEM_CONFIG, cfg, sizeof(cfg), &status);
	if (ret || status)
		dev_warn(&d->pdev->dev, "system config command: %d, status %#x\n", ret, status);
	wake_up_all(&d->state_wq);
}

/* card fault, watchdog or failed boot: stop the SCP; lock held */
void spurs_fatal(struct spurs_dev *d, u32 code)
{
	struct spurs_session *s;

	dev_err(&d->pdev->dev, "firmware failure %08x in state %u\n", code, d->fw_state);
	cancel_delayed_work(&d->heartbeat);
	d->reset_state = 0;
	spurs_scp_hold(d);
	if (d->fw_state == SPURS_FW_BOOTING || d->fw_state == SPURS_FW_INITTING)
		d->boot_result = -EIO;
	d->fw_state = SPURS_FW_PANIC;
	spurs_fail_all(d, -EIO);
	list_for_each_entry(s, &d->sessions, node) {
		s->reject = true;
		wake_up_interruptible(&s->event_wq);
	}
	wake_up_all(&d->state_wq);
}

/* inbound mailbox 7; lock held */
void spurs_mb7(struct spurs_dev *d, u32 v)
{
	switch (v) {
	case MB7_SOFT_RESET_CMD:		/* accepted, completion follows */
		d->reset_state = 1;
		break;
	case MB7_SOFT_RESET_COMPLETE:
	case MB7_D3HOT_REQUIRE:
		d->reset_state = 0;
		wake_up_all(&d->state_wq);
		break;
	default:
		spurs_fatal(d, v);
		break;
	}
}

/* soft reset or D3 request on mailbox 7, then hold the SCP; lock not held */
int spurs_mb7_request(struct spurs_dev *d, u32 code)
{
	unsigned int ms = code == MB7_SOFT_RESET_CMD ? 5000 : 100;
	int ret = 0;

	mutex_lock(&d->lock);
	if (spurs_fw_up(d)) {
		d->reset_state = 2;
		spurs_mbox(d, 7, code);
		mutex_unlock(&d->lock);
		if (!wait_event_timeout(d->state_wq, !READ_ONCE(d->reset_state), msecs_to_jiffies(ms)))
			ret = -ETIMEDOUT;
		mutex_lock(&d->lock);
	}
	d->reset_state = 0;
	spurs_scp_hold(d);
	d->fw_state = SPURS_FW_HALTED;
	mutex_unlock(&d->lock);
	return ret;
}

/* the card must report busy / idle (event 2) at least every 10 s */
void spurs_heartbeat(struct work_struct *w)
{
	struct spurs_dev *d = container_of(to_delayed_work(w), struct spurs_dev, heartbeat);

	mutex_lock(&d->lock);
	if (d->fw_state == SPURS_FW_RUNNING) {
		if (d->heartbeat_pending) {
			spurs_fatal(d, 0xffffff01);
		} else {
			d->heartbeat_pending = true;
			schedule_delayed_work(&d->heartbeat, 10 * HZ);
		}
	}
	mutex_unlock(&d->lock);
}

/* before power-down: tell the runtime, let it acknowledge D3, hold reset */
int spurs_suspend_fw(struct spurs_dev *d)
{
	struct spurs_session *s;
	struct spurs_req *r, *n;
	u16 status = 0;
	int ret;

	mutex_lock(&d->lock);
	if (d->fw_state != SPURS_FW_RUNNING) {
		/* also ends a boot in progress */
		spurs_scp_hold(d);
		if (d->fw_state == SPURS_FW_BOOTING || d->fw_state == SPURS_FW_INITTING)
			d->boot_result = -ECANCELED;
		d->fw_state = SPURS_FW_HALTED;
		mutex_unlock(&d->lock);
		wake_up_all(&d->state_wq);
		return 0;
	}
	list_for_each_entry(s, &d->sessions, node)
		s->reject = true;
	/* unsent user commands must not run after ENTER_D3 */
	list_for_each_entry_safe(r, n, &d->queue, node)
		if (r->cmd_type == CMD_TYPE_USER)
			spurs_fail_req(d, r, -ECANCELED);
	mutex_unlock(&d->lock);

	ret = spurs_sys_cmd(d, SP3_SC_ENTER_D3, NULL, 0, &status);
	if (ret || status)
		dev_warn(&d->pdev->dev, "enter D3 command: %d, status %#x\n", ret, status);
	ret = spurs_mb7_request(d, MB7_D3HOT_REQUIRE);
	mutex_lock(&d->lock);
	spurs_fail_all(d, -ECANCELED);
	mutex_unlock(&d->lock);
	return ret;
}
