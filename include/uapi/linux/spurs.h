/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Toshiba SpursEngine (SE1000) PCIe accelerator: user interface.
 *
 * One character device per card, /dev/spursN. Every open file is an SP3
 * runtime session. Command and transfer buffers keep the layout of
 * Toshiba's spd_cmd_umode_t / spd_data_transfer_t; the payload is the SP3
 * command payload in the card's (big-endian) byte order.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#ifndef _UAPI_LINUX_SPURS_H
#define _UAPI_LINUX_SPURS_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define SPURS_CMD_DATA_SIZE	0x380

/* firmware state */
#define SPURS_FW_HALTED		0
#define SPURS_FW_BOOTING	1
#define SPURS_FW_INITTING	2
#define SPURS_FW_RUNNING	3
#define SPURS_FW_PANIC		4

struct spurs_info {
	__u16 vendor, device, subsys_vendor, subsys_device;
	__u32 revision;			/* PCI revision id */
	__u32 sy_revision;		/* raw SY_REVISION register */
	__u32 num_spe;			/* SY_REVISION [19:16] */
	__u32 pcie_lanes;		/* [23:20] */
	__u32 scp_type;			/* [25:24], 0 = MeP */
	__u32 mem_type;			/* [27:26], 0 = XDR */
	__u32 units;			/* [31:28]: 1 VIP (H.264/VC-1 dec), 2 VDEC (MPEG-2 dec), 4 ENCM, 8 ENCH */
	__u32 fw_state;
	__u32 fw_version;		/* runtime version from the init reply, 0 before boot */
	__u32 slm_size;			/* SLM size code (x 64 MB), 0 before boot */
	__u32 max_transfer;		/* largest data transfer in bytes, 0 before boot */
	__u32 bar_size;
	__u32 reserved[4];
};

struct spurs_state {
	__u32 fw_state;
	__u32 clk_mode;			/* current SPE clock divisor (event 3) */
	__u32 alert;			/* bit 0 thermal, bit 1 AC adapter (event 5) */
	__u32 cmd_reject;		/* the session can not send commands (device error, D3) */
};

/* SPURS_IOC_BOOT flags */
#define SPURS_BOOT_FORCE	1	/* stop a running firmware and boot again */

struct spurs_boot {
	__u32 flags;
	__u32 status[2];		/* out: last boot request (mailbox 0), mailbox 5 */
	__u32 reserved;
};

/* SP3 command, in and out (the reply overwrites the request) */
struct spurs_cmd {
	__u16 spd_status;		/* out: driver status, 0x8000 = session events pending */
	__u16 op;			/* in: SP3 opcode */
	__u16 status;			/* out: SP3 result code */
	__u16 len;			/* in / out: payload length <= SPURS_CMD_DATA_SIZE */
	__u32 sdata[8];			/* opaque header, returned unchanged by the runtime */
	__u8 data[SPURS_CMD_DATA_SIZE];	/* payload, big-endian words */
};

/* SPURS_XFER direction */
#define SPURS_XFER_TO_CARD	1
#define SPURS_XFER_FROM_CARD	0

/* data transfer (runtime op 0x0f DATA_TRANSFER_R with a page list) */
struct spurs_xfer {
	__u64 addr;			/* user buffer, 128-byte aligned */
	__u32 size;			/* multiple of 128, <= max_transfer */
	__u32 dir;
	struct spurs_cmd cmd;
};

struct spurs_wait_event {
	__u32 mask;			/* session event bits to wait for */
	__s32 timeout_ms;		/* 0 = poll, -1 = forever */
	__u32 bits;			/* out: the bits that were pending (and are now consumed) */
	__u32 reserved;
};

#define SPURS_IOC_MAGIC		'S'
#define SPURS_IOC_INFO		_IOR(SPURS_IOC_MAGIC, 0, struct spurs_info)
#define SPURS_IOC_STATE		_IOR(SPURS_IOC_MAGIC, 1, struct spurs_state)
#define SPURS_IOC_BOOT		_IOWR(SPURS_IOC_MAGIC, 2, struct spurs_boot)
#define SPURS_IOC_SESSION_ID	_IOR(SPURS_IOC_MAGIC, 3, __u32)
#define SPURS_IOC_CMD		_IOWR(SPURS_IOC_MAGIC, 4, struct spurs_cmd)
#define SPURS_IOC_XFER		_IOWR(SPURS_IOC_MAGIC, 5, struct spurs_xfer)
#define SPURS_IOC_WAIT_EVENT	_IOWR(SPURS_IOC_MAGIC, 6, struct spurs_wait_event)
#define SPURS_IOC_SET_EVENT	_IOW(SPURS_IOC_MAGIC, 7, __u32)
/*
 * After CMD or XFER returned -EINTR the card still has the request: do not
 * send it again. RESUME waits on for the calling thread's last interrupted
 * request and returns its reply; -ENOENT when there is none.
 */
#define SPURS_IOC_RESUME	_IOR(SPURS_IOC_MAGIC, 8, struct spurs_cmd)

#endif
