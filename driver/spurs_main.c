// SPDX-License-Identifier: GPL-2.0
/*
 * Toshiba SpursEngine (SE1000) PCIe accelerator: PCI device, interrupt,
 * character device.
 *
 * Copyright © 2026, René Rebe <rene@exactco.de>
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include "spurs.h"

char *spurs_fw_name = "spurs_engine.img";
module_param_named(firmware, spurs_fw_name, charp, 0644);
MODULE_PARM_DESC(firmware, "firmware image (with the 64-byte SPURS header)");

unsigned int spurs_reset_phase = 11;
module_param_named(reset_phase, spurs_reset_phase, uint, 0644);
unsigned int spurs_boot_timeout = 30000;
module_param_named(boot_timeout, spurs_boot_timeout, uint, 0644);
MODULE_PARM_DESC(boot_timeout, "firmware boot timeout in ms");
unsigned int spurs_wdt_disable;
module_param_named(wdt_disable, spurs_wdt_disable, uint, 0644);
MODULE_PARM_DESC(wdt_disable, "no firmware heartbeat watchdog");
unsigned int spurs_clk_mode = 8;
module_param_named(clk_mode, spurs_clk_mode, uint, 0644);
MODULE_PARM_DESC(clk_mode, "slowest SPE clock divisor allowed (1, 2, 3, 4, 5, 6, 8, 10)");
unsigned int spurs_clk_mode_limit = 1;
module_param_named(clk_mode_limit, spurs_clk_mode_limit, uint, 0644);
MODULE_PARM_DESC(clk_mode_limit, "fastest SPE clock divisor allowed");
unsigned int spurs_cg_disable;
module_param_named(cg_disable, spurs_cg_disable, uint, 0644);
unsigned int spurs_cg_delay = 120;
module_param_named(cg_delay, spurs_cg_delay, uint, 0644);
unsigned int spurs_pci_inorder;
module_param_named(pci_inorder, spurs_pci_inorder, uint, 0644);
unsigned int spurs_gpio_d3hot = 1;
module_param_named(gpio_d3hot, spurs_gpio_d3hot, uint, 0644);
static unsigned int spurs_d3_delay = 120000;
module_param_named(d3_delay, spurs_d3_delay, uint, 0444);
MODULE_PARM_DESC(d3_delay, "ms without open sessions before the card is powered down (D3hot), 0 = never");
unsigned int spurs_xdr_test;
module_param_named(xdr_test, spurs_xdr_test, uint, 0644);
unsigned int spurs_sp3_info;
module_param_named(sp3_info, spurs_sp3_info, uint, 0644);
unsigned int spurs_wdt_api_switch;
module_param_named(wdt_api_switch, spurs_wdt_api_switch, uint, 0644);
static bool spurs_msi;
module_param_named(msi, spurs_msi, bool, 0444);
MODULE_PARM_DESC(msi, "try MSI before the legacy INTx line");

static DEFINE_IDA(spurs_ids);
static struct dentry *spurs_debugfs;

int spurs_dma_alloc(struct spurs_dev *d, struct spurs_dma *m, size_t size)
{
	m->va = dma_alloc_coherent(&d->pdev->dev, size, &m->bus, GFP_KERNEL);
	if (!m->va)
		return -ENOMEM;
	m->size = size;
	return 0;
}

void spurs_dma_free(struct spurs_dev *d, struct spurs_dma *m)
{
	if (m->va)
		dma_free_coherent(&d->pdev->dev, m->size, m->va, m->bus);
	m->va = NULL;
	m->size = 0;
}

/* read all inbound mailboxes, clear the outbound ones (Windows D0 entry) */
void spurs_drain_mailboxes(struct spurs_dev *d)
{
	unsigned int n;

	for (n = 0; n < SPURS_MBOX_NUM; n++) {
		if (spurs_rd(d, REG_SCP_HOMD(n)) == SCP_RESET_VALUE)
			break;
		spurs_mbox(d, n, 0);
	}
}

static irqreturn_t spurs_irq(int irq, void *arg)
{
	struct spurs_dev *d = arg;
	unsigned int n;
	u32 st;

	/* the line is shared: a powered down card raises nothing */
	if (READ_ONCE(d->powered_down))
		return IRQ_NONE;
	st = spurs_rd(d, REG_SCP_HOSTAT);
	if (st == SCP_RESET_VALUE || !(st & 0xff))
		return IRQ_NONE;

	spin_lock(&d->mb_lock);
	for (n = 0; n < SPURS_MBOX_NUM; n++) {
		u32 v;

		if (!(st & BIT(n)))
			continue;
		v = spurs_rd(d, REG_SCP_HOMD(n));
		if (v) {
			d->mb_val[n] = v;
			d->mb_pending |= BIT(n);
		}
	}
	/* hold the card's further mailbox interrupts until the thread ran */
	if (!(d->mb_pending & BIT(7)) && spurs_fw_up(d) && !READ_ONCE(d->reset_state))
		spurs_mbox(d, 7, MBOX_MASK_REQUEST | BIT(4) | BIT(5) | (d->mb_pending & 0xcf));
	spin_unlock(&d->mb_lock);

	return IRQ_WAKE_THREAD;
}

static void spurs_console(struct spurs_dev *d, u32 v)
{
	char c = v & 0xff;

	if (c != '\n' && c != '\r' && d->con_len < sizeof(d->con) - 1)
		d->con[d->con_len++] = c;
	if (c == '\n' || d->con_len == sizeof(d->con) - 1) {
		d->con[d->con_len] = 0;
		dev_info(&d->pdev->dev, "scp: %s\n", d->con);
		d->con_len = 0;
	}
	spurs_mbox(d, 3, v);
}

static irqreturn_t spurs_irq_thread(int irq, void *arg)
{
	struct spurs_dev *d = arg;
	u32 val[SPURS_MBOX_NUM], pending;
	bool mb7 = false;

	for (;;) {
		spin_lock_irq(&d->mb_lock);
		pending = d->mb_pending;
		memcpy(val, d->mb_val, sizeof(val));
		d->mb_pending = 0;
		if (!pending) {
			/* unmask; mailboxes 4 and 5 stay masked */
			if (!mb7 && spurs_fw_up(d) && !READ_ONCE(d->reset_state))
				spurs_mbox(d, 7, MBOX_MASK_REQUEST | BIT(4) | BIT(5));
			spin_unlock_irq(&d->mb_lock);
			break;
		}
		spin_unlock_irq(&d->mb_lock);

		mutex_lock(&d->lock);
		if (pending & BIT(0)) {
			if (d->fw_state == SPURS_FW_BOOTING)
				spurs_boot_request(d, val[0]);
			else if (d->fw_state == SPURS_FW_RUNNING)
				spurs_cmd_ack(d, val[0]);
			else
				spurs_mbox(d, 0, val[0]);
		}
		if (pending & BIT(1)) {
			if (spurs_fw_up(d))
				spurs_responses(d, val[1]);
			else
				spurs_mbox(d, 1, val[1]);
		}
		if (pending & BIT(2))
			spurs_events(d, val[2]);
		if (pending & BIT(3))
			spurs_console(d, val[3]);
		if (pending & BIT(4))
			spurs_mbox(d, 4, val[4]);
		if (pending & BIT(5)) {
			if (d->fw_state == SPURS_FW_BOOTING)
				d->boot_status[1] = val[5];
			spurs_mbox(d, 5, val[5]);
		}
		if (pending & BIT(6))
			spurs_trace(d, val[6]);
		if (pending & BIT(7)) {
			spurs_mb7(d, val[7]);
			mb7 = true;
		}
		mutex_unlock(&d->lock);
	}
	return IRQ_HANDLED;
}

static void spurs_get_info(struct spurs_dev *d, struct spurs_info *i)
{
	struct pci_dev *p = d->pdev;
	u32 r = READ_ONCE(d->dead) ? 0 : spurs_rd(d, REG_SY_REVISION);

	memset(i, 0, sizeof(*i));
	i->vendor = p->vendor;
	i->device = p->device;
	i->subsys_vendor = p->subsystem_vendor;
	i->subsys_device = p->subsystem_device;
	i->revision = p->revision;
	i->sy_revision = r;
	i->num_spe = (r >> 16) & 0xf;
	i->pcie_lanes = (r >> 20) & 0xf;
	i->scp_type = (r >> 24) & 3;
	i->mem_type = (r >> 26) & 3;
	i->units = r >> 28;
	i->bar_size = d->bar_size;
	mutex_lock(&d->lock);
	i->fw_state = d->fw_state;
	i->fw_version = d->fw_version;
	i->slm_size = d->slm_size;
	i->max_transfer = spurs_fw_up(d) ? d->max_transfer : 0;
	mutex_unlock(&d->lock);
}

static void spurs_dev_release(struct kref *ref)
{
	struct spurs_dev *d = container_of(ref, struct spurs_dev, ref);

	ida_destroy(&d->sid_ida);
	pci_dev_put(d->pdev);
	kfree(d);
}

void spurs_dev_put(struct spurs_dev *d)
{
	kref_put(&d->ref, spurs_dev_release);
}

static int spurs_open(struct inode *inode, struct file *f)
{
	struct spurs_dev *d = container_of(f->private_data, struct spurs_dev, misc);
	struct spurs_session *s;
	int ret;

	mutex_lock(&d->lock);
	if (d->dead) {
		mutex_unlock(&d->lock);
		return -ENODEV;
	}
	kref_get(&d->ref);
	mutex_unlock(&d->lock);
	/* an open session keeps the card powered */
	ret = pm_runtime_resume_and_get(&d->pdev->dev);
	if (ret) {
		spurs_dev_put(d);
		return ret;
	}
	s = spurs_session_open(d);
	if (IS_ERR(s)) {
		pm_runtime_put_autosuspend(&d->pdev->dev);
		spurs_dev_put(d);
		return PTR_ERR(s);
	}
	f->private_data = s;
	return 0;
}

static int spurs_release(struct inode *inode, struct file *f)
{
	struct spurs_session *s = f->private_data;
	struct spurs_dev *d = s->dev;

	spurs_session_close(s);
	pm_runtime_mark_last_busy(&d->pdev->dev);
	pm_runtime_put_autosuspend(&d->pdev->dev);
	spurs_dev_put(d);
	return 0;
}

static long spurs_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct spurs_session *s = f->private_data;
	struct spurs_dev *d = s->dev;
	void __user *up = (void __user *)arg;
	long ret;

	if (READ_ONCE(d->dead))
		return -ENODEV;
	switch (cmd) {
	case SPURS_IOC_INFO: {
		struct spurs_info i;

		spurs_get_info(d, &i);
		return copy_to_user(up, &i, sizeof(i)) ? -EFAULT : 0;
	}
	case SPURS_IOC_STATE: {
		struct spurs_state st = {};

		mutex_lock(&d->lock);
		st.fw_state = d->fw_state;
		st.clk_mode = d->clk_mode;
		st.alert = d->alert;
		st.cmd_reject = s->reject;
		mutex_unlock(&d->lock);
		return copy_to_user(up, &st, sizeof(st)) ? -EFAULT : 0;
	}
	case SPURS_IOC_BOOT: {
		struct spurs_boot b;

		if (copy_from_user(&b, up, sizeof(b)))
			return -EFAULT;
		/* booting a halted card disturbs nobody, a forced reboot ends every session */
		if ((b.flags & SPURS_BOOT_FORCE) && !capable(CAP_SYS_ADMIN))
			return -EPERM;
		ret = spurs_boot(d, b.flags);
		b.status[0] = d->boot_status[0];
		b.status[1] = d->boot_status[1];
		if (copy_to_user(up, &b, sizeof(b)))
			return -EFAULT;
		if (!ret) {
			mutex_lock(&d->lock);
			s->reject = false;
			mutex_unlock(&d->lock);
		}
		return ret;
	}
	case SPURS_IOC_SESSION_ID:
		return put_user(s->sid, (u32 __user *)up);
	case SPURS_IOC_CMD: {
		struct spurs_cmd *c = kmalloc(sizeof(*c), GFP_KERNEL);

		if (!c)
			return -ENOMEM;
		ret = copy_from_user(c, up, sizeof(*c)) ? -EFAULT : spurs_user_cmd(s, c);
		if (!ret && copy_to_user(up, c, sizeof(*c)))
			ret = -EFAULT;
		kfree(c);
		return ret;
	}
	case SPURS_IOC_XFER: {
		struct spurs_xfer *x = kmalloc(sizeof(*x), GFP_KERNEL);

		if (!x)
			return -ENOMEM;
		ret = copy_from_user(x, up, sizeof(*x)) ? -EFAULT : spurs_user_xfer(s, x);
		if (!ret && copy_to_user(up, x, sizeof(*x)))
			ret = -EFAULT;
		kfree(x);
		return ret;
	}
	case SPURS_IOC_RESUME: {
		struct spurs_cmd *c = kzalloc(sizeof(*c), GFP_KERNEL);

		if (!c)
			return -ENOMEM;
		ret = spurs_user_resume(s, c);
		if (!ret && copy_to_user(up, c, sizeof(*c)))
			ret = -EFAULT;
		kfree(c);
		return ret;
	}
	case SPURS_IOC_WAIT_EVENT: {
		struct spurs_wait_event w;

		if (copy_from_user(&w, up, sizeof(w)))
			return -EFAULT;
		ret = spurs_wait_event(s, &w);
		if (copy_to_user(up, &w, sizeof(w)))
			return -EFAULT;
		return ret;
	}
	case SPURS_IOC_SET_EVENT: {
		u32 bits;

		if (get_user(bits, (u32 __user *)up))
			return -EFAULT;
		if (!bits)
			return -EINVAL;
		mutex_lock(&d->lock);
		s->event_bits |= bits;
		mutex_unlock(&d->lock);
		wake_up_interruptible(&s->event_wq);
		return 0;
	}
	}
	return -ENOTTY;
}

static const struct file_operations spurs_fops = {
	.owner = THIS_MODULE,
	.open = spurs_open,
	.release = spurs_release,
	.unlocked_ioctl = spurs_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static const char *const fw_state_name[] = { "halted", "booting", "initting", "running", "panic" };

static int spurs_debugfs_show(struct seq_file *m, void *v)
{
	struct spurs_dev *d = m->private;
	struct spurs_info i;

	if (READ_ONCE(d->powered_down)) {
		seq_puts(m, "powered down (D3hot, no open sessions)\n");
		return 0;
	}
	spurs_get_info(d, &i);
	seq_printf(m, "SY_SCPRST       %08x\nSY_REVISION     %08x\nSCP_HOSTAT      %08x\n",
		   spurs_rd(d, REG_SY_SCPRST), i.sy_revision, spurs_rd(d, REG_SCP_HOSTAT));
	seq_printf(m, "spe %u, pcie lanes %u, scp %s, memory %s, units%s%s%s%s\n", i.num_spe,
		   i.pcie_lanes, i.scp_type ? "?" : "MeP", i.mem_type ? "?" : "XDR",
		   i.units & 1 ? " vip" : "", i.units & 2 ? " vdec" : "", i.units & 4 ? " encm" : "",
		   i.units & 8 ? " ench" : "");
	mutex_lock(&d->lock);
	seq_printf(m, "firmware        %s, version %08x, slm %u x 64 MB\n",
		   d->fw_state < ARRAY_SIZE(fw_state_name) ? fw_state_name[d->fw_state] : "?",
		   d->fw_version, d->slm_size);
	seq_printf(m, "rings           events %u, cmd %u, res %u, tags %u, max transfer %u\n",
		   d->n_events, d->n_cmd, d->n_res, d->n_tags, d->max_transfer);
	seq_printf(m, "clk_mode %u, alert %x, busy %u, boot status %08x %08x\n",
		   d->clk_mode, d->alert, d->busy, d->boot_status[0], d->boot_status[1]);
	mutex_unlock(&d->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(spurs_debugfs);

static int spurs_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct spurs_dev *d;
	u32 r;
	int ret;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	kref_init(&d->ref);
	d->pdev = pci_dev_get(pdev);
	ida_init(&d->sid_ida);
	pci_set_drvdata(pdev, d);

	ret = pcim_enable_device(pdev);
	if (ret)
		goto err_put;
	d->bar_size = pci_resource_len(pdev, 0);
	if (!(pci_resource_flags(pdev, 0) & IORESOURCE_MEM) || d->bar_size < SPURS_BAR_MIN) {
		ret = dev_err_probe(dev, -ENODEV, "BAR0 %pR too small\n", &pdev->resource[0]);
		goto err_put;
	}
	d->mmio = pcim_iomap_region(pdev, 0, SPURS_NAME);
	if (IS_ERR(d->mmio)) {
		ret = PTR_ERR(d->mmio);
		goto err_put;
	}
	pci_set_master(pdev);
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_put;
	/* bounce buffers keep the offset in the 4 KB card page */
	dma_set_min_align_mask(dev, 0xfff);

	spin_lock_init(&d->mb_lock);
	mutex_init(&d->lock);
	mutex_init(&d->boot_lock);
	init_waitqueue_head(&d->state_wq);
	init_waitqueue_head(&d->tag_wq);
	INIT_LIST_HEAD(&d->queue);
	INIT_LIST_HEAD(&d->inflight);
	INIT_LIST_HEAD(&d->sessions);
	INIT_WORK(&d->boot_work, spurs_boot_work);
	INIT_DELAYED_WORK(&d->heartbeat, spurs_heartbeat);

	r = spurs_rd(d, REG_SY_SCPRST);
	if (r == SCP_RESET_VALUE) {
		ret = dev_err_probe(dev, -ENODEV, "no response from the card\n");
		goto err_put;
	}
	spurs_drain_mailboxes(d);
	ret = spurs_scp_hold(d);
	if (ret) {
		dev_err_probe(dev, ret, "can not hold the SCP in reset\n");
		goto err_put;
	}
	d->fw_state = SPURS_FW_HALTED;

	ret = spurs_rings_alloc(d);
	if (ret)
		goto err_rings;

	ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_INTX | (spurs_msi ? PCI_IRQ_MSI : 0));
	if (ret < 0)
		goto err_rings;
	ret = request_threaded_irq(pci_irq_vector(pdev, 0), spurs_irq, spurs_irq_thread,
				   IRQF_SHARED, SPURS_NAME, d);
	if (ret)
		goto err_vec;

	d->id = ida_alloc(&spurs_ids, GFP_KERNEL);
	if (d->id < 0) {
		ret = d->id;
		goto err_irq;
	}
	snprintf(d->name, sizeof(d->name), SPURS_NAME "%d", d->id);
	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = d->name;
	d->misc.fops = &spurs_fops;
	d->misc.parent = dev;
	d->misc.mode = 0660;
	ret = misc_register(&d->misc);
	if (ret)
		goto err_id;
	d->debugfs = debugfs_create_file(d->name, 0444, spurs_debugfs, d, &spurs_debugfs_fops);

	r = spurs_rd(d, REG_SY_REVISION);
	dev_info(dev, "%s: SY_REVISION %08x: %u SPEs, x%u, %s, %s, units %x, BAR0 %pR, %s\n",
		 d->name, r, (r >> 16) & 0xf, (r >> 20) & 0xf, (r >> 24) & 3 ? "SCP?" : "MeP",
		 (r >> 26) & 3 ? "memory?" : "XDR", r >> 28, &pdev->resource[0],
		 pdev->msi_enabled ? "MSI" : "INTx");

	/* power down after d3_delay without sessions, like the Windows driver's S0 idle */
	pm_runtime_set_autosuspend_delay(dev, spurs_d3_delay);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_put_noidle(dev);
	if (spurs_d3_delay)
		pm_runtime_allow(dev);
	return 0;

err_id:
	ida_free(&spurs_ids, d->id);
err_irq:
	free_irq(pci_irq_vector(pdev, 0), d);
err_vec:
	pci_free_irq_vectors(pdev);
err_rings:
	spurs_rings_free(d);
err_put:
	pci_set_drvdata(pdev, NULL);
	spurs_dev_put(d);
	return ret;
}

static void spurs_shutdown_fw(struct spurs_dev *d)
{
	if (spurs_fw_up(d) && spurs_mb7_request(d, MB7_SOFT_RESET_CMD))
		dev_warn(&d->pdev->dev, "no soft reset acknowledge\n");
	cancel_work_sync(&d->boot_work);
	cancel_delayed_work_sync(&d->heartbeat);
	mutex_lock(&d->lock);
	spurs_scp_hold(d);
	d->fw_state = SPURS_FW_HALTED;
	spurs_fail_all(d, -ENODEV);
	mutex_unlock(&d->lock);
	wake_up_all(&d->state_wq);
}

static void spurs_remove(struct pci_dev *pdev)
{
	struct spurs_dev *d = pci_get_drvdata(pdev);
	struct spurs_session *s;

	pm_runtime_get_sync(&pdev->dev);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	debugfs_remove(d->debugfs);
	misc_deregister(&d->misc);
	spurs_shutdown_fw(d);
	free_irq(pci_irq_vector(pdev, 0), d);
	pci_free_irq_vectors(pdev);

	/* open files keep d; they see dead and touch neither MMIO nor DMA */
	mutex_lock(&d->boot_lock);
	mutex_lock(&d->lock);
	d->dead = true;
	spurs_fail_all(d, -ENODEV);
	list_for_each_entry(s, &d->sessions, node) {
		s->reject = true;
		wake_up_interruptible(&s->event_wq);
	}
	spurs_rings_free(d);
	spurs_fw_free(d);
	mutex_unlock(&d->lock);
	mutex_unlock(&d->boot_lock);
	wake_up_all(&d->state_wq);
	wake_up_all(&d->tag_wq);
	ida_free(&spurs_ids, d->id);
	spurs_dev_put(d);
}

static int spurs_suspend(struct device *dev)
{
	struct spurs_dev *d = dev_get_drvdata(dev);

	spurs_suspend_fw(d);
	cancel_work_sync(&d->boot_work);
	cancel_delayed_work_sync(&d->heartbeat);
	return 0;
}

static int spurs_resume(struct device *dev)
{
	struct spurs_dev *d = dev_get_drvdata(dev);

	/* the firmware must be booted again */
	msleep(30);
	spurs_drain_mailboxes(d);
	mutex_lock(&d->lock);
	spurs_scp_hold(d);
	d->fw_state = SPURS_FW_HALTED;
	mutex_unlock(&d->lock);
	return 0;
}

/* idle: stop the firmware like a suspend, the PCI core puts the card into D3hot */
static int spurs_runtime_suspend(struct device *dev)
{
	struct spurs_dev *d = dev_get_drvdata(dev);
	int ret = spurs_suspend(dev);

	WRITE_ONCE(d->powered_down, true);
	return ret;
}

static int spurs_runtime_resume(struct device *dev)
{
	struct spurs_dev *d = dev_get_drvdata(dev);

	WRITE_ONCE(d->powered_down, false);
	/* the firmware is booted again on demand (libspurs does it when it connects) */
	return spurs_resume(dev);
}

static const struct dev_pm_ops spurs_pm = {
	SYSTEM_SLEEP_PM_OPS(spurs_suspend, spurs_resume)
	RUNTIME_PM_OPS(spurs_runtime_suspend, spurs_runtime_resume, NULL)
};

static const struct pci_device_id spurs_ids_table[] = {
	{ PCI_DEVICE(0x102f, 0x01ba) },		/* Toshiba SpursEngine SE1000 */
	{ }
};
MODULE_DEVICE_TABLE(pci, spurs_ids_table);

static struct pci_driver spurs_driver = {
	.name = SPURS_NAME,
	.id_table = spurs_ids_table,
	.probe = spurs_probe,
	.remove = spurs_remove,
	.driver.pm = pm_ptr(&spurs_pm),
};

static int __init spurs_init(void)
{
	int ret;

	spurs_debugfs = debugfs_create_dir(SPURS_NAME, NULL);
	ret = pci_register_driver(&spurs_driver);
	if (ret)
		debugfs_remove(spurs_debugfs);
	return ret;
}

static void __exit spurs_exit(void)
{
	pci_unregister_driver(&spurs_driver);
	debugfs_remove(spurs_debugfs);
}

module_init(spurs_init);
module_exit(spurs_exit);

MODULE_DESCRIPTION("Toshiba SpursEngine (SE1000) PCIe accelerator");
MODULE_AUTHOR("René Rebe <rene@exactco.de>");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("spurs_engine.img");
