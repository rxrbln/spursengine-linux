/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Toshiba SpursEngine (SE1000) PCIe accelerator driver.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef SPURS_H
#define SPURS_H

#include <linux/completion.h>
#include <linux/firmware.h>
#include <linux/idr.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/scatterlist.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <uapi/linux/spurs.h>

#define SPURS_NAME		"spurs"

/* BAR0, all registers big-endian */
#define SPURS_BAR_MIN		0x800000
#define REG_SY_SCPRST		0x528000	/* SCP reset: 1 = held in reset */
#define REG_SY_SVR0		0x52800c	/* SCP start program counter */
#define REG_SY_REVISION		0x528018
#define REG_RESET_PHASE		0x52d004
#define BOOT_WINDOW		0x530000	/* SCP instruction memory window */
#define BOOT_WINDOW_SIZE	0x3000
#define BOOT_COPY_MAX		0x2000
#define REG_SCP_HOSTAT		0x541004	/* inbound mailbox status, bit n = mailbox n */
#define REG_SCP_HIMND(n)	(0x541024 + 0x20 * (n))	/* host to card */
#define REG_SCP_HOMD(n)		(0x541030 + 0x20 * (n))	/* card to host */

#define SCP_SVR0_VALUE		0xd8084000
#define SCP_RESET_VALUE		0xffffffff	/* read: card gone */

#define SPURS_MBOX_NUM		8
#define MBOX_MASK_REQUEST	0x80000000
#define MBOX_RETRY		0x80000000	/* ack: range or event slots incomplete */

/* mailbox 7 codes */
#define MB7_SOFT_RESET_CMD	0xfffffffe	/* host request, card ack */
#define MB7_SOFT_RESET_COMPLETE	0xfffffffd
#define MB7_D3HOT_REQUIRE	0xfffffffc	/* host request, card ack */

/* firmware image */
#define FW_HEADER_SIZE		0x40
#define FW_PAYLOAD_MAX		0x208000
#define FW_CARD_BASE		0xb1000000	/* card address of payload offset 0 */
#define FW_CHUNK		0x10000
#define BOOT_DESC_MAX		0x20c
#define BOOT_DESC_SIZE		32

/* init block (host to card) and reply (card to host, +0x200) */
#define INIT_BLOCK_SIZE		0x400
#define INIT_VERSION		0x0102020b
#define INIT_REPLY		0x200

#define EVENT_SLOTS_MAX		31
#define EVENT_SLOT_SIZE		0x80
#define CMD_SLOTS_MAX		8
#define CMD_SLOT_SIZE		0x400
#define TRACE_SIZE		0x1000
#define XFER_INDEX_MAX		8
#define PL_UNIT_SIZE		0x4080	/* page list of one 8 MB + 4 KB transfer */
#define PL_UNITS		64

/* command packet (1 KB slot, big-endian) */
#define PKT_CMD_TYPE		0x00	/* SPD_CMD_TYPE_USER 0, _SYSTEM 1, empty slot 0xffff */
#define PKT_SESSION		0x02
#define PKT_REQUEST		0x04
#define PKT_OP			0x06
#define PKT_STATUS		0x08
#define PKT_DATA_SIZE		0x0a
#define PKT_SL_CACHE_CTRL	0x0c
#define PKT_SL_LENGTH		0x0e
#define PKT_BUFFER_UVA		0x10
#define PKT_SL_UVA_BASE		0x18
#define PKT_SDATA		0x20
#define PKT_BUFFER_SIZE		0x48
#define PKT_SPD_STATUS		0x4e
#define PKT_DATA		0x80

#define CMD_TYPE_USER		0
#define CMD_TYPE_SYSTEM		1
#define CMD_TYPE_EMPTY		0xffff

#define SLC_TAG_UPDATE		0x8000
#define SLC_TAG_REFERENCE	0x0100
#define SLC_TAG_TO_CARD		0x4000

/* system commands (cmd_type 1) */
#define SP3_CC_SESSION_DELETE	0x01
#define SP3_SC_ENTER_D3		0x02
#define SP3_SC_SYSTEM_CONFIG	0x03

/* event ring */
#define EVT_BOOT_COMPLETE	1
#define EVT_BUSY		2
#define EVT_CLK_MODE		3
#define EVT_SESSION		4
#define EVT_ALERT		5

#define SPD_STATUS_EVENT_INFO	0x8000
#define SPURS_SESSIONS		256

struct spurs_dma {
	void *va;
	dma_addr_t bus;
	size_t size;
};

struct spurs_dev;

struct spurs_session {
	struct spurs_dev *dev;
	u32 sid;
	u16 next_rid;
	bool reject;
	u32 event_bits;
	wait_queue_head_t event_wq;
	struct list_head node;
	struct list_head interrupted;	/* requests a signal interrupted, newest first */
};

struct spurs_req {
	struct list_head node;
	struct spurs_session *session;	/* NULL for system commands */
	u16 cmd_type, sid, rid;
	u8 pkt[CMD_SLOT_SIZE];		/* packet image, big-endian */
	u8 res[CMD_SLOT_SIZE];		/* response copy */
	int result;
	bool counted;			/* in sid_refs */
	bool sent;
	bool abandoned;
	bool interrupted;		/* on the session's list for SPURS_IOC_RESUME */
	pid_t tid;			/* by this thread */
	struct list_head intr_node;
	struct completion done;
	/* data transfer */
	int tag;
	struct page **pages;
	unsigned int npages;
	struct sg_table sgt;
	bool mapped;
	enum dma_data_direction dir;
};

struct spurs_dev {
	struct kref ref;		/* device, open files */
	bool dead;			/* removed; files may still be open */
	bool powered_down;		/* runtime suspended: no MMIO */
	struct pci_dev *pdev;
	void __iomem *mmio;
	resource_size_t bar_size;
	int id;
	struct miscdevice misc;
	char name[16];
	struct dentry *debugfs;

	/* mailbox values latched by the hard interrupt handler */
	spinlock_t mb_lock;
	u32 mb_pending;
	u32 mb_val[SPURS_MBOX_NUM];

	/* protocol state, process context (threaded irq, ioctl, work) */
	struct mutex lock;
	struct mutex boot_lock;		/* one boot at a time */
	u32 fw_state;
	u32 clk_mode, alert, busy;
	bool heartbeat_pending;
	u32 reset_state;		/* mailbox 7 request in flight */
	wait_queue_head_t state_wq;

	/* firmware */
	const struct firmware *fw;
	struct spurs_dma fw_chunk[FW_PAYLOAD_MAX / FW_CHUNK + 1];
	unsigned int fw_chunks;
	size_t fw_size;
	struct spurs_dma boot_desc;
	u32 boot_status[2];
	int boot_result;

	/* host memory shared with the card */
	struct spurs_dma init, events, trace, cmd_ring, res_ring, pl_pool;
	u32 fw_version, slm_size;
	unsigned int n_events, n_cmd, n_res, n_tags;
	unsigned int xfer_index, max_transfer, max_pages, pl_stride;

	/* commands */
	struct list_head queue;		/* waiting for a slot */
	struct list_head inflight;	/* sent, waiting for the response */
	struct spurs_req *slot_req[CMD_SLOTS_MAX];
	u32 slot_busy;
	unsigned long tag_used[BITS_TO_LONGS(PL_UNITS)];
	wait_queue_head_t tag_wq;
	u16 sys_rid;

	struct ida sid_ida;
	struct list_head sessions;
	/* user requests per session id; a closed session's id stays taken until 0 */
	u16 sid_refs[SPURS_SESSIONS];
	DECLARE_BITMAP(sid_closed, SPURS_SESSIONS);

	/* console (mailbox 3) */
	char con[256];
	unsigned int con_len;

	struct work_struct boot_work;
	struct delayed_work heartbeat;
};

/* register access */
static inline u32 spurs_rd(struct spurs_dev *d, u32 off)
{
	return ioread32be(d->mmio + off);
}

static inline void spurs_wr(struct spurs_dev *d, u32 off, u32 v)
{
	iowrite32be(v, d->mmio + off);
}

static inline void spurs_mbox(struct spurs_dev *d, unsigned int n, u32 v)
{
	spurs_wr(d, REG_SCP_HIMND(n), v);
}

static inline bool spurs_fw_up(struct spurs_dev *d)
{
	return d->fw_state == SPURS_FW_INITTING || d->fw_state == SPURS_FW_RUNNING;
}

/* module parameters (spurs_main.c) */
extern char *spurs_fw_name;
extern unsigned int spurs_reset_phase, spurs_boot_timeout, spurs_wdt_disable;
extern unsigned int spurs_clk_mode, spurs_clk_mode_limit, spurs_cg_disable, spurs_cg_delay;
extern unsigned int spurs_pci_inorder, spurs_gpio_d3hot, spurs_xdr_test, spurs_sp3_info;
extern unsigned int spurs_wdt_api_switch;

/* spurs_main.c */
void spurs_dev_put(struct spurs_dev *d);
int spurs_dma_alloc(struct spurs_dev *d, struct spurs_dma *m, size_t size);
void spurs_dma_free(struct spurs_dev *d, struct spurs_dma *m);
void spurs_drain_mailboxes(struct spurs_dev *d);

/* spurs_boot.c */
int spurs_scp_hold(struct spurs_dev *d);
int spurs_boot(struct spurs_dev *d, u32 flags);
void spurs_boot_request(struct spurs_dev *d, u32 v);
void spurs_mb7(struct spurs_dev *d, u32 v);
int spurs_mb7_request(struct spurs_dev *d, u32 code);
void spurs_fw_free(struct spurs_dev *d);
void spurs_boot_work(struct work_struct *w);
void spurs_heartbeat(struct work_struct *w);
void spurs_fatal(struct spurs_dev *d, u32 code);
int spurs_suspend_fw(struct spurs_dev *d);

/* spurs_cmd.c */
int spurs_rings_alloc(struct spurs_dev *d);
void spurs_rings_free(struct spurs_dev *d);
void spurs_rings_reset(struct spurs_dev *d);
void spurs_cmd_ack(struct spurs_dev *d, u32 v);
void spurs_responses(struct spurs_dev *d, u32 v);
void spurs_events(struct spurs_dev *d, u32 v);
void spurs_trace(struct spurs_dev *d, u32 v);
void spurs_fail_all(struct spurs_dev *d, int err);
void spurs_fail_req(struct spurs_dev *d, struct spurs_req *r, int err);
int spurs_sys_cmd(struct spurs_dev *d, u16 op, const void *data, u16 len, u16 *status);
int spurs_user_cmd(struct spurs_session *s, struct spurs_cmd *cmd);
int spurs_user_xfer(struct spurs_session *s, struct spurs_xfer *x);
int spurs_user_resume(struct spurs_session *s, struct spurs_cmd *c);
struct spurs_session *spurs_session_open(struct spurs_dev *d);
void spurs_session_close(struct spurs_session *s);
int spurs_wait_event(struct spurs_session *s, struct spurs_wait_event *w);

#endif
