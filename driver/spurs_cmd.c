// SPDX-License-Identifier: GPL-2.0
/*
 * Toshiba SpursEngine: command / response / event rings, sessions, page
 * list data transfers.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <linux/delay.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include "spurs.h"

#define SYS_CMD_TIMEOUT		(10 * HZ)
#define CARD_PAGE		0x1000ULL

int spurs_rings_alloc(struct spurs_dev *d)
{
	unsigned int units;
	int ret;

	ret = spurs_dma_alloc(d, &d->init, INIT_BLOCK_SIZE);
	ret = ret ?: spurs_dma_alloc(d, &d->events, EVENT_SLOTS_MAX * EVENT_SLOT_SIZE);
	ret = ret ?: spurs_dma_alloc(d, &d->trace, TRACE_SIZE);
	ret = ret ?: spurs_dma_alloc(d, &d->cmd_ring, CMD_SLOTS_MAX * CMD_SLOT_SIZE);
	ret = ret ?: spurs_dma_alloc(d, &d->res_ring, CMD_SLOTS_MAX * CMD_SLOT_SIZE);
	if (ret)
		goto fail;
	/* one contiguous page-list chunk, as large as possible */
	for (units = PL_UNITS; units; units /= 2)
		if (!spurs_dma_alloc(d, &d->pl_pool, units * PL_UNIT_SIZE))
			break;
	if (!units) {
		ret = -ENOMEM;
		goto fail;
	}
	spurs_rings_reset(d);
	return 0;
fail:
	spurs_rings_free(d);
	return ret;
}

void spurs_rings_free(struct spurs_dev *d)
{
	spurs_dma_free(d, &d->init);
	spurs_dma_free(d, &d->events);
	spurs_dma_free(d, &d->trace);
	spurs_dma_free(d, &d->cmd_ring);
	spurs_dma_free(d, &d->res_ring);
	spurs_dma_free(d, &d->pl_pool);
}

static void spurs_res_empty(u8 *slot)
{
	memset(slot, 0, CMD_SLOT_SIZE);
	put_unaligned_be16(CMD_TYPE_EMPTY, slot + PKT_CMD_TYPE);
}

/* ring contents and negotiated sizes before a boot; lock held */
void spurs_rings_reset(struct spurs_dev *d)
{
	unsigned int i;

	memset(d->init.va, 0, d->init.size);
	memset(d->events.va, 0, d->events.size);
	memset(d->trace.va, 0, d->trace.size);
	memset(d->cmd_ring.va, 0, d->cmd_ring.size);
	for (i = 0; i < CMD_SLOTS_MAX; i++)
		spurs_res_empty(d->res_ring.va + i * CMD_SLOT_SIZE);
	d->n_events = d->n_cmd = d->n_res = d->n_tags = 0;
	d->max_transfer = 0;
	d->slot_busy = 0;
	memset(d->slot_req, 0, sizeof(d->slot_req));
	d->clk_mode = d->alert = d->busy = 0;
}

static struct spurs_req *spurs_req_alloc(void)
{
	struct spurs_req *r = kzalloc(sizeof(*r), GFP_KERNEL_ACCOUNT);

	if (r) {
		init_completion(&r->done);
		r->tag = -1;
	}
	return r;
}

/* unpin the user pages and free the tag; lock held */
static void spurs_req_release(struct spurs_dev *d, struct spurs_req *r)
{
	if (r->mapped)
		dma_unmap_sgtable(&d->pdev->dev, &r->sgt, r->dir, 0);
	r->mapped = false;
	if (r->sgt.sgl)
		sg_free_table(&r->sgt);
	r->sgt.sgl = NULL;
	if (r->pages)
		unpin_user_pages_dirty_lock(r->pages, r->npages, r->dir == DMA_FROM_DEVICE);
	kvfree(r->pages);
	r->pages = NULL;
	if (r->tag >= 0) {
		clear_bit(r->tag, d->tag_used);
		wake_up(&d->tag_wq);
	}
	r->tag = -1;
}

static void spurs_req_free(struct spurs_dev *d, struct spurs_req *r)
{
	spurs_req_release(d, r);
	if (r->counted && !--d->sid_refs[r->sid] && test_and_clear_bit(r->sid, d->sid_closed))
		ida_free(&d->sid_ida, r->sid);
	kfree(r);
}

/*
 * complete a request; abandoned ones are freed here; lock held. A failed
 * request (card stopped) gives its pages back at once, so nothing touches
 * DMA after a remove.
 */
static void spurs_req_finish(struct spurs_dev *d, struct spurs_req *r, int result)
{
	list_del_init(&r->node);
	r->result = result;
	/* nobody may ever resume an interrupted one */
	if (result || r->interrupted)
		spurs_req_release(d, r);
	if (r->abandoned)
		spurs_req_free(d, r);
	else
		complete(&r->done);
	wake_up_all(&d->state_wq);
}

/* fill free command slots and ring the doorbell once all slots are acked */
static void spurs_dispatch(struct spurs_dev *d)
{
	u32 bell = 0;
	unsigned int i;

	if (d->slot_busy || d->fw_state != SPURS_FW_RUNNING)
		return;
	for (i = 0; i < d->n_cmd && !list_empty(&d->queue); i++) {
		struct spurs_req *r = list_first_entry(&d->queue, struct spurs_req, node);
		unsigned int len = get_unaligned_be16(r->pkt + PKT_DATA_SIZE);

		memcpy(d->cmd_ring.va + i * CMD_SLOT_SIZE, r->pkt, CMD_SLOT_SIZE);
		list_move_tail(&r->node, &d->inflight);
		r->sent = true;
		d->slot_busy |= BIT(i);
		bell |= DIV_ROUND_UP(PKT_DATA + len, 128) << (4 * i);
	}
	if (bell) {
		wmb();
		spurs_mbox(d, 0, bell);
	}
}

/* inbound mailbox 0 while running: command slots the card has read */
void spurs_cmd_ack(struct spurs_dev *d, u32 v)
{
	if (v & ~0xffu)
		dev_warn(&d->pdev->dev, "bad command ack %08x\n", v);
	d->slot_busy &= ~v;
	spurs_dispatch(d);
}

static struct spurs_req *spurs_find(struct spurs_dev *d, u16 type, u16 sid, u16 rid)
{
	struct spurs_req *r;

	list_for_each_entry(r, &d->inflight, node)
		if (r->cmd_type == type && r->sid == sid && r->rid == rid)
			return r;
	return NULL;
}

/*
 * inbound mailbox 1: response slots first..last (bits 7:0, 15:8); Toshiba's
 * Linux driver requires the valid bit 16, the Windows driver for this
 * firmware only rejects bits 31:17
 */
void spurs_responses(struct spurs_dev *d, u32 v)
{
	unsigned int first = v & 0xff, last = (v >> 8) & 0xff, i;

	if ((v & 0xfffe0000) || first >= d->n_res || last >= d->n_res) {
		dev_warn(&d->pdev->dev, "bad response range %08x\n", v);
		spurs_mbox(d, 1, v);
		return;
	}
	rmb();
	for (i = first;; i = (i + 1) % d->n_res) {
		if (get_unaligned_be16(d->res_ring.va + i * CMD_SLOT_SIZE) == CMD_TYPE_EMPTY) {
			spurs_mbox(d, 1, v | MBOX_RETRY);
			return;
		}
		if (i == last)
			break;
	}
	for (i = first;; i = (i + 1) % d->n_res) {
		u8 *slot = d->res_ring.va + i * CMD_SLOT_SIZE;
		struct spurs_req *r = spurs_find(d, get_unaligned_be16(slot + PKT_CMD_TYPE),
						 get_unaligned_be16(slot + PKT_SESSION),
						 get_unaligned_be16(slot + PKT_REQUEST));

		if (r) {
			memcpy(r->res, slot, CMD_SLOT_SIZE);
			spurs_req_finish(d, r, 0);
		} else {
			dev_dbg(&d->pdev->dev, "response without request: session %u, request %u\n",
				get_unaligned_be16(slot + PKT_SESSION), get_unaligned_be16(slot + PKT_REQUEST));
		}
		spurs_res_empty(slot);
		if (i == last)
			break;
	}
	wmb();
	udelay(20);
	spurs_mbox(d, 1, v);
	spurs_dispatch(d);
}

static void spurs_session_event(struct spurs_dev *d, bool all, u16 sid, u32 bits)
{
	struct spurs_session *s;

	list_for_each_entry(s, &d->sessions, node) {
		if (!all && s->sid != sid)
			continue;
		s->event_bits |= bits;
		wake_up_interruptible(&s->event_wq);
	}
}

/* inbound mailbox 2: bit n = event slot n */
void spurs_events(struct spurs_dev *d, u32 v)
{
	unsigned int i;

	rmb();
	for (i = 0; i < 32; i++)
		if ((v & BIT(i)) && (i >= d->n_events ||
				     !get_unaligned_be32(d->events.va + i * EVENT_SLOT_SIZE))) {
			spurs_mbox(d, 2, v | MBOX_RETRY);
			return;
		}

	for (i = 0; i < d->n_events; i++) {
		u8 *e = d->events.va + i * EVENT_SLOT_SIZE;
		u32 type;

		if (!(v & BIT(i)))
			continue;
		type = get_unaligned_be32(e);
		switch (type) {
		case EVT_BOOT_COMPLETE:
			if (d->fw_state != SPURS_FW_INITTING)
				break;
			if (get_unaligned_be32(e + 8))
				spurs_fatal(d, get_unaligned_be32(e + 8));
			else
				schedule_work(&d->boot_work);
			break;
		case EVT_BUSY:
			d->busy = get_unaligned_be32(e + 8);
			d->heartbeat_pending = false;
			break;
		case EVT_CLK_MODE:
			d->clk_mode = e[8];
			break;
		case EVT_SESSION:
			spurs_session_event(d, get_unaligned_be16(e + 8), get_unaligned_be16(e + 0xa),
					    get_unaligned_be32(e + 0xc));
			break;
		case EVT_ALERT:
			d->alert = get_unaligned_be32(e + 8);
			if (d->alert & 3)
				dev_warn(&d->pdev->dev, "%s%s alert\n", d->alert & 1 ? "thermal " : "",
					 d->alert & 2 ? "power" : "");
			break;
		default:
			dev_warn(&d->pdev->dev, "unknown event type %u\n", type);
			break;
		}
		put_unaligned_be32(0, e);
	}
	wmb();
	spurs_mbox(d, 2, v);
}

/* inbound mailbox 6: num << 16 | size of records {BE16 0x0fff length, text} */
void spurs_trace(struct spurs_dev *d, u32 v)
{
	unsigned int num = v >> 16, off = 0, i;
	const u8 *b = d->trace.va;

	rmb();
	for (i = 0; i < num; i++) {
		unsigned int len;

		if (off + 2 > TRACE_SIZE || !get_unaligned_be16(b + off)) {
			spurs_mbox(d, 6, v | MBOX_RETRY);
			return;
		}
		len = get_unaligned_be16(b + off) & 0x0fff;
		if (off + 2 + len > TRACE_SIZE)
			break;
		dev_info(&d->pdev->dev, "trace: %.*s\n", len, b + off + 2);
		off += 2 + len;
	}
	spurs_mbox(d, 6, v);
}

void spurs_fail_req(struct spurs_dev *d, struct spurs_req *r, int err)
{
	spurs_req_finish(d, r, err);
}

/* device stopped: fail everything queued or in flight; lock held */
void spurs_fail_all(struct spurs_dev *d, int err)
{
	struct spurs_req *r, *n;

	list_for_each_entry_safe(r, n, &d->queue, node)
		spurs_req_finish(d, r, err);
	list_for_each_entry_safe(r, n, &d->inflight, node)
		spurs_req_finish(d, r, err);
	d->slot_busy = 0;
}

static void spurs_pkt_header(struct spurs_req *r, u16 op, u16 len)
{
	put_unaligned_be16(r->cmd_type, r->pkt + PKT_CMD_TYPE);
	put_unaligned_be16(r->sid, r->pkt + PKT_SESSION);
	put_unaligned_be16(r->rid, r->pkt + PKT_REQUEST);
	put_unaligned_be16(op, r->pkt + PKT_OP);
	put_unaligned_be16(len, r->pkt + PKT_DATA_SIZE);
}

/*
 * wait for a system command, also while exiting on a signal: a session
 * close must reach the card; after a timeout the device owns the request
 */
static int spurs_sys_wait(struct spurs_dev *d, struct spurs_req *r)
{
	if (wait_for_completion_timeout(&r->done, SYS_CMD_TIMEOUT))
		return 0;
	mutex_lock(&d->lock);
	if (completion_done(&r->done)) {
		mutex_unlock(&d->lock);
		return 0;
	}
	if (r->sent) {
		r->abandoned = true;
	} else {
		list_del_init(&r->node);
		spurs_req_free(d, r);
	}
	mutex_unlock(&d->lock);
	return -ETIMEDOUT;
}

int spurs_sys_cmd(struct spurs_dev *d, u16 op, const void *data, u16 len, u16 *status)
{
	struct spurs_req *r;
	int ret;

	if (len > SPURS_CMD_DATA_SIZE)
		return -EINVAL;
	r = spurs_req_alloc();
	if (!r)
		return -ENOMEM;
	mutex_lock(&d->lock);
	if (d->fw_state != SPURS_FW_RUNNING) {
		mutex_unlock(&d->lock);
		kfree(r);
		return -ENODEV;
	}
	r->cmd_type = CMD_TYPE_SYSTEM;
	r->sid = 0;
	r->rid = d->sys_rid++;
	spurs_pkt_header(r, op, len);
	if (len)
		memcpy(r->pkt + PKT_DATA, data, len);
	list_add_tail(&r->node, &d->queue);
	spurs_dispatch(d);
	mutex_unlock(&d->lock);

	ret = spurs_sys_wait(d, r);
	if (ret)
		return ret;
	ret = r->result;
	if (!ret && status)
		*status = get_unaligned_be16(r->res + PKT_STATUS);
	mutex_lock(&d->lock);
	spurs_req_free(d, r);
	mutex_unlock(&d->lock);
	return ret;
}

static bool spurs_rid_live(struct spurs_dev *d, u16 sid, u16 rid)
{
	struct spurs_req *r;

	list_for_each_entry(r, &d->queue, node)
		if (r->cmd_type == CMD_TYPE_USER && r->sid == sid && r->rid == rid)
			return true;
	return spurs_find(d, CMD_TYPE_USER, sid, rid);
}

/* request for a user command; lock held */
static int spurs_user_req(struct spurs_session *s, struct spurs_req *r, struct spurs_cmd *c)
{
	struct spurs_dev *d = s->dev;

	if (d->fw_state != SPURS_FW_RUNNING || d->dead)
		return -ENODEV;
	if (s->reject)
		return -EIO;
	r->session = s;
	r->cmd_type = CMD_TYPE_USER;
	r->sid = s->sid;
	do
		r->rid = s->next_rid++;
	while (spurs_rid_live(d, r->sid, r->rid));
	r->counted = true;
	d->sid_refs[r->sid]++;
	spurs_pkt_header(r, c->op, c->len);
	memcpy(r->pkt + PKT_SDATA, c->sdata, sizeof(c->sdata));
	memcpy(r->pkt + PKT_DATA, c->data, c->len);
	return 0;
}

#define SP3_DATA_TRANSFER	0x0e
#define SP3_DATA_TRANSFER_R	0x0f

static int spurs_user_check(struct spurs_cmd *c)
{
	/* session delete is the driver's, transfers need a page list (SPURS_IOC_XFER) */
	if (c->len > SPURS_CMD_DATA_SIZE || c->op == SP3_CC_SESSION_DELETE ||
	    c->op == SP3_DATA_TRANSFER || c->op == SP3_DATA_TRANSFER_R)
		return -EINVAL;
	return 0;
}

/* the transfer op must agree with the pinned direction and size */
static int spurs_xfer_check(struct spurs_xfer *x)
{
	const struct spurs_cmd *c = &x->cmd;
	u32 op, size;

	if (c->op != SP3_DATA_TRANSFER_R || c->len < 0x24 || c->len > SPURS_CMD_DATA_SIZE ||
	    (x->addr & 0x7f) || !x->size || (x->size & 0x7f) || x->dir > SPURS_XFER_TO_CARD)
		return -EINVAL;
	op = get_unaligned_be32(c->data);		/* 1 / 3 to the card, 2 / 4 from it */
	size = get_unaligned_be32(c->data + 0x18);	/* true_size */
	if (x->dir == SPURS_XFER_TO_CARD ? op != 1 && op != 3 : op != 2 && op != 4)
		return -EINVAL;
	return size <= x->size ? 0 : -EINVAL;
}

/* reply into the user's command buffer */
static void spurs_user_reply(struct spurs_session *s, struct spurs_req *r, struct spurs_cmd *c)
{
	u16 len = min_t(u16, get_unaligned_be16(r->res + PKT_DATA_SIZE), SPURS_CMD_DATA_SIZE);

	c->status = get_unaligned_be16(r->res + PKT_STATUS);
	c->spd_status = get_unaligned_be16(r->res + PKT_SPD_STATUS);
	if (READ_ONCE(s->event_bits))
		c->spd_status |= SPD_STATUS_EVENT_INFO;
	c->len = len;
	memcpy(c->sdata, r->res + PKT_SDATA, sizeof(c->sdata));
	memcpy(c->data, r->res + PKT_DATA, len);
}

static int spurs_user_run(struct spurs_session *s, struct spurs_req *r, struct spurs_cmd *c)
{
	struct spurs_dev *d = s->dev;
	int ret;

	if (wait_for_completion_interruptible(&r->done)) {
		/* never restart the command: SPURS_IOC_RESUME waits on for it */
		mutex_lock(&d->lock);
		if (!completion_done(&r->done)) {
			r->interrupted = true;
			r->tid = task_pid_nr(current);
			list_add(&r->intr_node, &s->interrupted);
			mutex_unlock(&d->lock);
			return -EINTR;
		}
		mutex_unlock(&d->lock);
	}
	ret = r->result;
	if (!ret)
		spurs_user_reply(s, r, c);
	mutex_lock(&d->lock);
	spurs_req_free(d, r);
	mutex_unlock(&d->lock);
	return ret;
}

int spurs_user_resume(struct spurs_session *s, struct spurs_cmd *c)
{
	struct spurs_dev *d = s->dev;
	struct spurs_req *r;

	mutex_lock(&d->lock);
	list_for_each_entry(r, &s->interrupted, intr_node)
		if (r->tid == task_pid_nr(current)) {
			list_del_init(&r->intr_node);
			r->interrupted = false;
			mutex_unlock(&d->lock);
			return spurs_user_run(s, r, c);
		}
	mutex_unlock(&d->lock);
	return -ENOENT;
}

int spurs_user_cmd(struct spurs_session *s, struct spurs_cmd *c)
{
	struct spurs_dev *d = s->dev;
	struct spurs_req *r;
	int ret = spurs_user_check(c);

	if (ret)
		return ret;
	r = spurs_req_alloc();
	if (!r)
		return -ENOMEM;
	mutex_lock(&d->lock);
	ret = spurs_user_req(s, r, c);
	if (ret) {
		mutex_unlock(&d->lock);
		kfree(r);
		return ret;
	}
	list_add_tail(&r->node, &d->queue);
	spurs_dispatch(d);
	mutex_unlock(&d->lock);
	return spurs_user_run(s, r, c);
}

/* pin and map the user buffer; lock not held */
static int spurs_xfer_map(struct spurs_dev *d, struct spurs_req *r, u64 addr, u32 size)
{
	struct device *dev = &d->pdev->dev;
	unsigned long first = addr & PAGE_MASK;
	unsigned int off = offset_in_page(addr);
	int ret;

	r->npages = DIV_ROUND_UP(off + size, PAGE_SIZE);
	r->pages = kvmalloc_array(r->npages, sizeof(*r->pages), GFP_KERNEL);
	if (!r->pages)
		return -ENOMEM;
	ret = pin_user_pages_fast(first, r->npages, r->dir == DMA_FROM_DEVICE ? FOLL_WRITE : 0,
				  r->pages);
	if (ret != r->npages) {
		if (ret > 0)
			unpin_user_pages(r->pages, ret);
		kvfree(r->pages);
		r->pages = NULL;
		return ret < 0 ? ret : -EFAULT;
	}
	ret = sg_alloc_table_from_pages_segment(&r->sgt, r->pages, r->npages, off, size,
						dma_max_mapping_size(dev), GFP_KERNEL);
	if (ret)
		return ret;
	ret = dma_map_sgtable(dev, &r->sgt, r->dir, 0);
	if (ret)
		return ret;
	r->mapped = true;
	/* the card takes the in-page offset from the virtual address */
	if ((sg_dma_address(r->sgt.sgl) ^ addr) & (CARD_PAGE - 1))
		return -EIO;
	return 0;
}

/* the tag's page list (BE64 per 4 KB card page) and packet fields; lock held */
static int spurs_xfer_list(struct spurs_dev *d, struct spurs_req *r, u64 addr, u32 size)
{
	__be64 *pl = d->pl_pool.va + r->tag * d->pl_stride;
	struct scatterlist *sg;
	unsigned int n = 0;
	int i;

	for_each_sgtable_dma_sg(&r->sgt, sg, i) {
		u64 a = sg_dma_address(sg), end = a + sg_dma_len(sg);

		for (a &= ~(CARD_PAGE - 1); a < end; a += CARD_PAGE) {
			if (n == d->max_pages)
				return -E2BIG;
			pl[n++] = cpu_to_be64(a);
		}
	}
	memset(pl + n, 0, (d->max_pages - n) * sizeof(*pl));
	wmb();
	put_unaligned_be16(SLC_TAG_UPDATE | SLC_TAG_REFERENCE |
			   (r->dir == DMA_TO_DEVICE ? SLC_TAG_TO_CARD : 0) | r->tag,
			   r->pkt + PKT_SL_CACHE_CTRL);
	put_unaligned_be16(n, r->pkt + PKT_SL_LENGTH);
	put_unaligned_be64(addr, r->pkt + PKT_BUFFER_UVA);
	put_unaligned_be64(addr & ~(CARD_PAGE - 1), r->pkt + PKT_SL_UVA_BASE);
	put_unaligned_be32(size, r->pkt + PKT_BUFFER_SIZE);
	return 0;
}

int spurs_user_xfer(struct spurs_session *s, struct spurs_xfer *x)
{
	struct spurs_dev *d = s->dev;
	struct spurs_req *r;
	int ret = spurs_xfer_check(x);

	if (ret)
		return ret;
	if (x->size > READ_ONCE(d->max_transfer))
		return -EINVAL;
	r = spurs_req_alloc();
	if (!r)
		return -ENOMEM;
	r->dir = x->dir == SPURS_XFER_TO_CARD ? DMA_TO_DEVICE : DMA_FROM_DEVICE;

	/* a free page-list tag */
	mutex_lock(&d->lock);
	while ((r->tag = find_first_zero_bit(d->tag_used, d->n_tags)) >= d->n_tags) {
		mutex_unlock(&d->lock);
		/* not interruptible: -EINTR means that the card has the request */
		ret = wait_event_state(d->tag_wq,
			find_first_zero_bit(d->tag_used, d->n_tags) < d->n_tags ||
			READ_ONCE(d->fw_state) != SPURS_FW_RUNNING, TASK_KILLABLE | TASK_FREEZABLE);
		mutex_lock(&d->lock);
		if (ret || d->fw_state != SPURS_FW_RUNNING || d->dead) {
			mutex_unlock(&d->lock);
			kfree(r);
			return ret ?: -ENODEV;
		}
	}
	set_bit(r->tag, d->tag_used);
	ret = spurs_user_req(s, r, &x->cmd);
	mutex_unlock(&d->lock);
	if (!ret)
		ret = spurs_xfer_map(d, r, x->addr, x->size);
	mutex_lock(&d->lock);
	if (!ret && (d->fw_state != SPURS_FW_RUNNING || d->dead))
		ret = -ENODEV;
	if (!ret)
		ret = spurs_xfer_list(d, r, x->addr, x->size);
	if (ret) {
		spurs_req_free(d, r);
		mutex_unlock(&d->lock);
		return ret;
	}
	list_add_tail(&r->node, &d->queue);
	spurs_dispatch(d);
	mutex_unlock(&d->lock);
	return spurs_user_run(s, r, &x->cmd);
}

struct spurs_session *spurs_session_open(struct spurs_dev *d)
{
	struct spurs_session *s = kzalloc(sizeof(*s), GFP_KERNEL);
	int sid;

	if (!s)
		return ERR_PTR(-ENOMEM);
	sid = ida_alloc_max(&d->sid_ida, SPURS_SESSIONS - 1, GFP_KERNEL);
	if (sid < 0) {
		kfree(s);
		return ERR_PTR(sid);
	}
	s->dev = d;
	s->sid = sid;
	init_waitqueue_head(&s->event_wq);
	INIT_LIST_HEAD(&s->interrupted);
	mutex_lock(&d->lock);
	list_add_tail(&s->node, &d->sessions);
	mutex_unlock(&d->lock);
	return s;
}

static bool spurs_session_idle(struct spurs_dev *d, struct spurs_session *s)
{
	return !READ_ONCE(d->sid_refs[s->sid]) || READ_ONCE(d->fw_state) != SPURS_FW_RUNNING;
}

void spurs_session_close(struct spurs_session *s)
{
	struct spurs_dev *d = s->dev;
	struct spurs_req *r, *n;
	__be16 sid = cpu_to_be16(s->sid);
	bool free_sid;
	u16 status;

	/* interrupted and never resumed: nobody waits for them any more */
	mutex_lock(&d->lock);
	list_for_each_entry_safe(r, n, &s->interrupted, intr_node) {
		list_del_init(&r->intr_node);
		if (completion_done(&r->done)) {
			spurs_req_free(d, r);
		} else if (!r->sent) {
			list_del_init(&r->node);
			spurs_req_free(d, r);
		} else {
			r->abandoned = true;
		}
	}
	mutex_unlock(&d->lock);

	/* the runtime drops the session's objects; answers to open requests may follow */
	if (READ_ONCE(d->fw_state) == SPURS_FW_RUNNING && !READ_ONCE(d->dead)) {
		spurs_sys_cmd(d, SP3_CC_SESSION_DELETE, &sid, sizeof(sid), &status);
		wait_event_timeout(d->state_wq, spurs_session_idle(d, s), SYS_CMD_TIMEOUT);
	}

	mutex_lock(&d->lock);
	list_for_each_entry_safe(r, n, &d->queue, node)
		if (r->session == s) {
			list_del_init(&r->node);
			spurs_req_free(d, r);
		}
	list_for_each_entry(r, &d->inflight, node)
		if (r->session == s) {
			r->session = NULL;
			r->abandoned = true;
		}
	list_del(&s->node);
	/* answers to the abandoned requests still carry this session id */
	free_sid = !d->sid_refs[s->sid];
	if (!free_sid)
		set_bit(s->sid, d->sid_closed);
	mutex_unlock(&d->lock);
	if (free_sid)
		ida_free(&d->sid_ida, s->sid);
	kfree(s);
}

int spurs_wait_event(struct spurs_session *s, struct spurs_wait_event *w)
{
	struct spurs_dev *d = s->dev;
	long t;

	if (!w->mask)
		return -EINVAL;
	w->bits = 0;
	if (w->timeout_ms) {
		long j = w->timeout_ms < 0 ? MAX_SCHEDULE_TIMEOUT : msecs_to_jiffies(w->timeout_ms);

		t = wait_event_interruptible_timeout(s->event_wq,
			(READ_ONCE(s->event_bits) & w->mask) || READ_ONCE(s->reject), j);
		if (t < 0)
			return t;
	}
	mutex_lock(&d->lock);
	w->bits = s->event_bits & w->mask;
	s->event_bits &= ~w->mask;
	mutex_unlock(&d->lock);
	if (w->bits)
		return 0;
	return s->reject ? -EIO : -ETIMEDOUT;
}
