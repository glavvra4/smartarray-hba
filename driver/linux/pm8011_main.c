// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver of the HPE Smart Array controllers on the PM8011 (P212, P410i and others) with the PM8011-HBA firmware.
 *
 * This file has the handshake, the queues, the interrupts, the DMA self-test and the commands with a waiting caller.
 * The disks are in pm8011_scsi.c; with a firmware that has no SAS the driver works without them. The commands of the
 * administrator are in pm8011_cdev.c; they are there even when the controller does not start, so that its log can be
 * read and its bank switched.
 *
 * The stock firmware has the same PCI ID. The driver writes nothing to the card until it has read the signature of
 * PM8011-HBA from the configuration table; a card with other firmware is left to hpsa.
 *
 * The memory of a command that does not complete must not be reused before the controller has aborted the command, has
 * confirmed a reset or has lost the right to master the bus. A hung command to a disk is aborted by a reset of its
 * PHY; a hung command to the controller itself stops the controller. A reset of the SCSI host starts it again.
 */
#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/completion.h>
#include <linux/cpumask.h>
#include <linux/crc32.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/version.h>

#include "pm8011_hba.h"

#define DRV_NAME			"pm8011_hba"

#define PM8011_BAR			0
#define PM8011_MIN_BAR_LEN		0x2000

/* The depth the driver asks for by default; the firmware may allow less */
#define PM8011_DEFAULT_QUEUE_DEPTH	256
#define PM8011_SELF_TEST_LEN		4096

#define PM8011_POLL_US			1000
#define PM8011_BOOT_TIMEOUT_US		(30 * USEC_PER_SEC)
/*
 * While the firmware erases and writes a sector of the flash, it answers neither the doorbell nor another command:
 * docs/protocol.md, section 7.14, gives it 15 seconds. A reset waits for the end of the sector.
 */
#define PM8011_DOORBELL_TIMEOUT_US	(15 * USEC_PER_SEC)
/*
 * The firmware gives a command up first, so that the host sees its status and not a silent controller. The limit of the
 * host is that of every command to the controller itself, not only of the flash: any of them may wait behind a sector,
 * and a timeout stops the controller.
 */
#define PM8011_FW_CMD_TIMEOUT_MS	5000
#define PM8011_HOST_CMD_TIMEOUT_MS	30000
/*
 * With disks the firmware has no limit (docs/protocol.md, section 10.3): it has one number for all commands, and FORMAT
 * UNIT, SANITIZE or a flush of a cache may take minutes or hours. Nothing is left without a limit by that:
 *  - a SCSI command has the timeout of its request, and the error handling aborts it;
 *  - a command with a waiting caller has a limit in pm8011_wait_command(), which resets the disk or stops the controller;
 *  - only ASYNC_EVENT waits without one, by design, and the firmware never applies its own limit to it.
 * The limit of the firmware covers no more than ECHO_DMA and the commands that go to a disk or an expander, so PHY_INFO,
 * TARGET_LIST and FLASH_* lose nothing either.
 *
 * This is the limit for a caller that waits for a disk, enough for one that spins up.
 */
#define PM8011_DISK_CMD_TIMEOUT_MS	30000
/*
 * The limit of an SSP task management function, after which eh_abort gives way to eh_device_reset. It is above the 15
 * seconds a command may wait behind a sector of the flash.
 */
#define PM8011_TMF_CMD_TIMEOUT_MS	20000
/* A reset of the PHY has aborted the command already; this is the time for its completion to be handled */
#define PM8011_ABORTED_CMD_TIMEOUT_MS	1000
/* How long to wait before ASYNC_EVENT is sent again when the queue or the firmware had no place for it */
#define PM8011_AEN_RETRY_MS		200

/* How much of the log of a firmware that has stopped goes to the log of the kernel */
#define PM8011_LOG_TAIL			512
/* The largest log ring exported via sysfs fw_log */
#define PM8011_FW_LOG_MAX_SIZE		SZ_64K
/* The firmware may print while the log is copied; then the copy is made once more */
#define PM8011_LOG_ATTEMPTS		2

/* The microcode of the SAS block. It is data of the vendor: the owner of the card takes it from its flash. */
#define PM8011_WCS_REV_B		"pm8011/wcs_rev1.bin"
#define PM8011_WCS_REV_C		"pm8011/wcs_rev2.bin"

static bool run_self_test = true;
module_param(run_self_test, bool, 0444);
MODULE_PARM_DESC(run_self_test, "Run NOP, IDENTIFY and a DMA echo with a CRC check during probe (default: true)");

static unsigned int queue_depth = PM8011_DEFAULT_QUEUE_DEPTH;
module_param(queue_depth, uint, 0444);
MODULE_PARM_DESC(queue_depth, "Requested ring depth, power of two in 16..1024 (default: 256)");

static unsigned int max_queues;
module_param(max_queues, uint, 0444);
MODULE_PARM_DESC(max_queues, "Maximum queue pairs to use, 0 = automatic up to firmware and CPU count (default: 0)");

static const char *pm8011_state_name(u32 state)
{
	switch (state) {
	case PM8011_FW_STATE_BOOTING:
		return "booting";
	case PM8011_FW_STATE_READY:
		return "ready";
	case PM8011_FW_STATE_RUNNING:
		return "running";
	}
	switch (state & ~PM8011_FW_STATE_CODE_MASK) {
	case PM8011_FW_STATE_FAULT:
		return "fault";
	case PM8011_FW_STATE_BOOT_FAULT_9F:
	case PM8011_FW_STATE_BOOT_FAULT_C0:
		return "boot fault";
	}
	return "unknown";
}

u32 pm8011_read_state(struct pm8011_hba *hba)
{
	return readl(hba->regs + PM8011_REG_SCRATCHPAD);
}

/* Maps the log ring at @offset of BAR0. Without a place for it hba->log stays NULL. */
static void pm8011_map_log(struct pm8011_hba *hba, u32 offset, u32 size)
{
	/* Both numbers may come from the card. */
	if (size <= sizeof(struct pm8011_log_ring_header) || !IS_ALIGNED(offset, sizeof(u32)) ||
	    !IS_ALIGNED(size, sizeof(u32)) || (u64)offset + size > pci_resource_len(hba->pdev, PM8011_BAR))
		return;
	/* pm8011_read_log() allocates this much. */
	size = min_t(u32, size, PM8011_FW_LOG_MAX_SIZE + sizeof(struct pm8011_log_ring_header));
	hba->log = pci_iomap_range(hba->pdev, PM8011_BAR, offset, size);
	hba->log_size = size;
}

ssize_t pm8011_read_log(struct pm8011_hba *hba, u8 *text, size_t text_len, struct pm8011_log_snapshot *snapshot)
{
	struct pm8011_log_ring_header header;
	unsigned int attempt;
	ssize_t ret = -ENODATA;
	size_t data_len;
	u8 *data;

	memset(snapshot, 0, sizeof(*snapshot));
	if (!hba->log)
		return -ENODATA;
	data_len = hba->log_size - sizeof(header);
	data = kvmalloc(data_len, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	for (attempt = 0; attempt < PM8011_LOG_ATTEMPTS; attempt++) {
		/* The GSM takes only aligned words. */
		__ioread32_copy(&header, hba->log, sizeof(header) / sizeof(u32));
		snapshot->flags = le32_to_cpu(header.flags);
		snapshot->capacity = le32_to_cpu(header.capacity);
		snapshot->write_pos = le32_to_cpu(header.write_pos);
		if (le32_to_cpu(header.magic) != PM8011_LOG_MAGIC || !snapshot->capacity ||
		    snapshot->capacity > data_len) {
			ret = -ENODATA;
			break;
		}
		__ioread32_copy(data, hba->log + sizeof(header), DIV_ROUND_UP(snapshot->capacity, sizeof(u32)));
		ret = pm8011_extract_log(snapshot->capacity, snapshot->write_pos, snapshot->flags, data, text,
					 text_len);
		snapshot->overwritten = readl(hba->log + offsetof(struct pm8011_log_ring_header, write_pos)) !=
					snapshot->write_pos;
		if (!snapshot->overwritten)
			break;
	}
	kvfree(data);
	return ret;
}

/* Prints the end of the log when the firmware has stopped. Only reads the card. */
static void pm8011_report_fault(struct pm8011_hba *hba)
{
	struct device *dev = &hba->pdev->dev;
	u32 state = pm8011_read_state(hba);
	struct pm8011_log_snapshot snapshot;
	char *text, *next, *line;
	ssize_t len;

	switch (state & ~PM8011_FW_STATE_CODE_MASK) {
	case PM8011_FW_STATE_FAULT:
	case PM8011_FW_STATE_BOOT_FAULT_9F:
	case PM8011_FW_STATE_BOOT_FAULT_C0:
		break;
	default:
		return;
	}

	text = kmalloc(PM8011_LOG_TAIL + 1, GFP_KERNEL);
	if (!text)
		return;
	len = pm8011_read_log(hba, (u8 *)text, PM8011_LOG_TAIL, &snapshot);
	/* Without the ring it is another firmware, or this one before it has made the ring. */
	if (len < 0)
		goto free;
	text[len] = '\0';

	dev_err(dev, "the firmware has stopped, state %#010x%s%s; the end of its log:\n", state,
		snapshot.flags & PM8011_LOG_FLAG_PANIC ? ", panic" : "",
		snapshot.flags & PM8011_LOG_FLAG_EXCEPTION ? ", exception" : "");
	next = text;
	while ((line = strsep(&next, "\r\n")))
		if (*line)
			dev_err(dev, "fw: %*pE\n", (int)strlen(line), line);
free:
	kfree(text);
}

/* Sets a bit of the inbound doorbell and waits until the firmware has done the work and has cleared the bit. */
static int pm8011_ring_doorbell(struct pm8011_hba *hba, u32 bit)
{
	u32 val;

	writel(bit, hba->regs + PM8011_REG_INBOUND_DOORBELL);
	return readl_poll_timeout(hba->regs + PM8011_REG_INBOUND_DOORBELL, val, !(val & bit), PM8011_POLL_US,
				  PM8011_DOORBELL_TIMEOUT_US);
}

/* After success the firmware has stopped the queues and does no DMA to the memory of the host. */
static int pm8011_soft_reset(struct pm8011_hba *hba)
{
	int ret = pm8011_ring_doorbell(hba, PM8011_DB_SOFT_RESET);

	if (ret)
		return ret;
	return pm8011_read_state(hba) == PM8011_FW_STATE_READY ? 0 : -EIO;
}

struct pm8011_cmd_slot *pm8011_slot_get(struct pm8011_queue *q)
{
	struct pm8011_cmd_slot *slot;
	unsigned int id;

	do {
		id = find_first_zero_bit(q->busy, q->num_slots);
		if (id >= q->num_slots)
			return NULL;
	} while (test_and_set_bit_lock(id, q->busy));

	slot = &q->slots[id];
	slot->scmd = NULL;
	slot->is_aen = false;
	slot->error = 0;
	reinit_completion(&slot->completion);
	/* The sequence number tells a late completion from that of the next command in the slot. */
	WRITE_ONCE(slot->tag, ((u32)atomic_inc_return(&q->sequence) << 16) | id);
	return slot;
}

void pm8011_slot_put(struct pm8011_queue *q, struct pm8011_cmd_slot *slot)
{
	slot->is_aen = false;
	WRITE_ONCE(slot->state, PM8011_SLOT_IDLE);
	/* Pairs with pm8011_slot_holds(): who sees the slot free sees its command completed. */
	smp_store_release(&slot->tag, PM8011_TAG_NONE);
	clear_bit_unlock(slot - q->slots, q->busy);
}

bool pm8011_slot_holds(const struct pm8011_cmd_slot *slot, u32 tag)
{
	return smp_load_acquire(&slot->tag) == tag;
}

/* The slot of a SCSI command goes to the list, for pm8011_complete_scsi() without the lock of the queue */
static void pm8011_slot_done(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, struct list_head *done)
{
	WRITE_ONCE(slot->state, PM8011_SLOT_DONE);
	if (slot->scmd)
		list_add_tail(&slot->done_node, done);
	else if (slot->is_aen)
		mod_delayed_work(system_wq, &q->hba->aen_work, 0);
	else
		complete(&slot->completion);
}

static void pm8011_complete_scsi(struct pm8011_queue *q, struct list_head *done)
{
	struct pm8011_cmd_slot *slot, *next;

	/* A slot may be in another list as soon as it is free. */
	list_for_each_entry_safe(slot, next, done, done_node) {
		struct pm8011_target_state *target = pm8011_scsi_complete(q->hba, slot);

		pm8011_slot_put(q, slot);
		/* Error handling waits for this after both scsi_done() and slot release. */
		atomic_dec(&target->inflight);
	}
}

static void pm8011_complete(struct pm8011_queue *q, const struct pm8011_cqe *cqe, struct list_head *done)
{
	struct device *dev = &q->hba->pdev->dev;
	u16 sq_head = le16_to_cpu(cqe->sq_head);
	u32 tag = le32_to_cpu(cqe->tag);
	u32 id = tag & 0xffff;
	struct pm8011_cmd_slot *slot;

	if (pm8011_ring_head_valid(q->sq_head, q->sq_tail, sq_head, q->depth))
		q->sq_head = sq_head;
	else
		dev_err_ratelimited(dev, "queue %u: completion with invalid SQ head %u\n", q->id, sq_head);

	slot = id < q->num_slots ? &q->slots[id] : NULL;
	if (slot && slot->tag == tag) {
		if (slot->state == PM8011_SLOT_INFLIGHT) {
			slot->cqe = *cqe;
			pm8011_slot_done(q, slot, done);
			return;
		}
		if (slot->state == PM8011_SLOT_ABANDONED) {
			dev_info(dev, "queue %u: late completion of an abandoned command, tag %#010x\n", q->id, tag);
			pm8011_slot_put(q, slot);
			return;
		}
	}
	dev_err_ratelimited(dev, "queue %u: completion with unknown tag %#010x\n", q->id, tag);
}

/*
 * Handles every new completion. The caller passes @done to pm8011_complete_scsi() after it has released the lock.
 * Returns whether there was a completion.
 */
static bool pm8011_process_cq(struct pm8011_queue *q, struct list_head *done)
{
	bool handled = false;

	lockdep_assert_held(&q->lock);

	for (;;) {
		const struct pm8011_cqe *cqe = &q->cq[q->cq_head];

		if (pm8011_cqe_phase(le16_to_cpu(READ_ONCE(cqe->status))) != q->phase)
			return handled;
		/* The rest of the entry, and the data it reports, are read after the phase. */
		dma_rmb();
		pm8011_complete(q, cqe, done);

		q->cq_head = pm8011_ring_next(q->cq_head, q->depth);
		if (!q->cq_head)
			q->phase ^= 1;
		handled = true;
	}
}

bool pm8011_poll_completion(struct pm8011_queue *q, const struct pm8011_cmd_slot *slot, u32 tag)
{
	struct device *dev = &q->hba->pdev->dev;
	bool completed, found = false;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&q->lock, flags);
	/* The interrupt may have come before the lock was taken. */
	completed = slot->tag != tag || slot->state != PM8011_SLOT_INFLIGHT;
	if (!completed) {
		pm8011_process_cq(q, &done);
		found = slot->state != PM8011_SLOT_INFLIGHT;
	}
	spin_unlock_irqrestore(&q->lock, flags);
	pm8011_complete_scsi(q, &done);

	if (found) {
		dev_err(dev, "queue %u: the command with the tag %#010x completed without an interrupt\n", q->id, tag);
		atomic_inc(&q->hba->missed_irqs);
	}
	return completed || found;
}

static irqreturn_t pm8011_irq_msi(int irq, void *data)
{
	struct pm8011_queue *q = data;
	unsigned long flags;
	LIST_HEAD(done);
	bool handled;

	spin_lock_irqsave(&q->lock, flags);
	handled = pm8011_process_cq(q, &done);
	spin_unlock_irqrestore(&q->lock, flags);
	pm8011_complete_scsi(q, &done);

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static irqreturn_t pm8011_irq_intx(int irq, void *data)
{
	struct pm8011_queue *q = data;
	void __iomem *regs = q->hba->regs;
	u32 status = readl(regs + PM8011_REG_OUTDB_STATUS);

	/* All ones: the card has left the bus, and the interrupt is of another device on the line. */
	if (status == ~0u || !(status & PM8011_OUTDB_PENDING))
		return IRQ_NONE;

	writel(PM8011_OUTDB_PENDING, regs + PM8011_REG_OUTDB_CLEAR);
	/* The line must fall before the ring is read, or a completion in between is lost. */
	readl(regs + PM8011_REG_OUTDB_STATUS);

	pm8011_irq_msi(irq, data);
	return IRQ_HANDLED;
}

/* Ends every command in flight with an error. The controller must not be able to do DMA any more. */
static void pm8011_abort_commands(struct pm8011_queue *q, int error)
{
	unsigned long flags;
	unsigned int id;
	LIST_HEAD(done);

	spin_lock_irqsave(&q->lock, flags);
	for (id = 0; id < q->num_slots; id++) {
		struct pm8011_cmd_slot *slot = &q->slots[id];

		if (slot->state == PM8011_SLOT_ABANDONED)
			pm8011_slot_put(q, slot);
		if (slot->state != PM8011_SLOT_INFLIGHT)
			continue;
		slot->error = error;
		pm8011_slot_done(q, slot, &done);
	}
	spin_unlock_irqrestore(&q->lock, flags);
	pm8011_complete_scsi(q, &done);
}

static void pm8011_set_queue_state(struct pm8011_hba *hba, enum pm8011_queue_state state)
{
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < hba->num_queues; i++) {
		spin_lock_irqsave(&hba->queues[i].lock, flags);
		hba->queues[i].state = state;
		spin_unlock_irqrestore(&hba->queues[i].lock, flags);
	}
}

/* Waits until no handler of an interrupt is running. The interrupts must be requested. */
static void pm8011_synchronize_irqs(struct pm8011_hba *hba)
{
	unsigned int i;

	for (i = 0; i < hba->num_queues; i++)
		synchronize_irq(pci_irq_vector(hba->pdev, i));
}

/* Takes the memory of the host away from the controller and ends the commands. The queues must be closed. */
static void pm8011_end_commands(struct pm8011_hba *hba)
{
	unsigned int i;

	/* Holds even when the firmware has not answered. */
	pci_clear_master(hba->pdev);
	pm8011_synchronize_irqs(hba);
	for (i = 0; i < hba->num_queues; i++)
		pm8011_abort_commands(&hba->queues[i], -ENODEV);
}

/*
 * Stops the queues and the controller. Afterwards it cannot reach the memory of the host, and no command is in flight.
 * With @reset false the registers are not touched: they cannot be reached, the reset has failed already, or the firmware
 * is READY and the interrupts are masked.
 */
static void pm8011_quiesce(struct pm8011_hba *hba, bool reset)
{
	lockdep_assert_held(&hba->stop_lock);

	/* No doorbell word may follow the reset, so the queues close first. */
	pm8011_set_queue_state(hba, PM8011_QUEUE_DEAD);
	if (reset) {
		writel(PM8011_INTR_MASK, hba->regs + PM8011_REG_OUTBOUND_INTR_MASK);
		if (pm8011_soft_reset(hba))
			dev_err(&hba->pdev->dev, "soft reset failed, state %#010x\n", pm8011_read_state(hba));
	}
	pm8011_end_commands(hba);
}

/* Stops the controller until pm8011_reset_controller(). The caller holds hba->stop_lock. */
static void pm8011_fault_locked(struct pm8011_hba *hba, bool reset)
{
	WRITE_ONCE(hba->state, PM8011_STATE_FAULTED);
	pm8011_quiesce(hba, reset);
}

/*
 * Stops the controller for good; the second call does nothing. May sleep. @accessible is false when the registers
 * cannot be reached, after a PCIe error.
 */
static void pm8011_stop(struct pm8011_hba *hba, bool accessible)
{
	mutex_lock(&hba->stop_lock);
	/* In any other state it is quiet already. */
	if (hba->state == PM8011_STATE_LIVE)
		pm8011_quiesce(hba, accessible);
	WRITE_ONCE(hba->state, PM8011_STATE_REMOVED);
	mutex_unlock(&hba->stop_lock);
}

static int pm8011_slot_issue_locked(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, const struct pm8011_sqe *sqe)
{
	u16 next;

	lockdep_assert_held(&q->lock);

	if (q->state != PM8011_QUEUE_LIVE)
		return q->state == PM8011_QUEUE_RESETTING ? -EAGAIN : -ENODEV;
	next = pm8011_ring_next(q->sq_tail, q->depth);
	if (next == q->sq_head)
		return -EBUSY;

	WRITE_ONCE(slot->state, PM8011_SLOT_INFLIGHT);
	q->sq[q->sq_tail] = *sqe;
	q->sq[q->sq_tail].tag = cpu_to_le32(slot->tag);
	q->sq_tail = next;
	/* Order the SQE and any SGL/DSM writes in coherent DMA memory before ringing the doorbell. */
	dma_wmb();
	writel(pm8011_doorbell_word(q->id, next), q->hba->regs + PM8011_REG_INBOUND_POST_Q);
	return 0;
}

int pm8011_slot_issue(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, const struct pm8011_sqe *sqe)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&q->lock, flags);
	ret = pm8011_slot_issue_locked(q, slot, sqe);
	spin_unlock_irqrestore(&q->lock, flags);
	return ret;
}

int pm8011_slot_issue_target(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, const struct pm8011_sqe *sqe,
			     const struct pm8011_target_state *target)
{
	unsigned long flags;
	int ret = -ENOLINK;

	spin_lock_irqsave(&q->lock, flags);
	/* Pairs with pm8011_sync_queues(). */
	if (READ_ONCE(target->handle) == le16_to_cpu(sqe->target_id) && !atomic_read(&target->resetting))
		ret = pm8011_slot_issue_locked(q, slot, sqe);
	spin_unlock_irqrestore(&q->lock, flags);
	return ret;
}

void pm8011_sync_queues(struct pm8011_hba *hba)
{
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < hba->num_queues; i++) {
		spin_lock_irqsave(&hba->queues[i].lock, flags);
		spin_unlock_irqrestore(&hba->queues[i].lock, flags);
	}
}

/*
 * A command had no interrupt in time. Either its completion is in the ring, then the command is done and the missed
 * interrupt is counted, or there is none, then the controller does not work and is stopped. After the return the command
 * does no DMA.
 */
static int pm8011_handle_timeout(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, u16 opcode)
{
	struct device *dev = &q->hba->pdev->dev;
	unsigned long flags;
	bool in_time, found = false;
	LIST_HEAD(done);

	spin_lock_irqsave(&q->lock, flags);
	/* The interrupt or pm8011_stop() may have come between the timeout and the lock. */
	in_time = slot->state == PM8011_SLOT_DONE;
	if (!in_time) {
		pm8011_process_cq(q, &done);
		found = slot->state == PM8011_SLOT_DONE;
	}
	spin_unlock_irqrestore(&q->lock, flags);
	pm8011_complete_scsi(q, &done);

	if (in_time)
		return 0;
	if (found) {
		dev_err(dev, "queue %u: opcode %#06x completed without an interrupt\n", q->id, opcode);
		atomic_inc(&q->hba->missed_irqs);
		return 0;
	}

	mutex_lock(&q->hba->stop_lock);
	/* A reset of the controller may have ended the command while this waited for the mutex. */
	if (READ_ONCE(slot->state) == PM8011_SLOT_INFLIGHT) {
		dev_err(dev, "queue %u: opcode %#06x timed out, state %#010x; stopping the controller\n", q->id,
			opcode, pm8011_read_state(q->hba));
		pm8011_fault_locked(q->hba, true);
	}
	mutex_unlock(&q->hba->stop_lock);
	return -ETIMEDOUT;
}

static int pm8011_status_to_errno(u16 code)
{
	switch (code) {
	case PM8011_SC_OK:
		return 0;
	case PM8011_SC_INVALID_OPCODE:
	case PM8011_SC_INVALID_PARAM:
		return -EINVAL;
	case PM8011_SC_TIMEOUT:
		return -ETIMEDOUT;
	case PM8011_SC_UNSUPPORTED:
		return -EOPNOTSUPP;
	case PM8011_SC_LINK_DOWN:
		return -ENOLINK;
	case PM8011_SC_BUSY:
		return -EBUSY;
	case PM8011_SC_ABORTED:
		return -ECANCELED;
	case PM8011_SC_DMA_ERROR:
	case PM8011_SC_DEVICE_ERROR:
	default:
		/* A code of a later protocol is an error as well. */
		return -EIO;
	}
}

/* Whether the command waits for a disk, which may hang while the controller works */
static bool pm8011_is_disk_opcode(u16 opcode)
{
	switch (opcode) {
	case PM8011_OP_STP_EXEC:
	case PM8011_OP_SSP_EXEC:
	case PM8011_OP_SMP_EXEC:
		return true;
	default:
		return false;
	}
}

static bool pm8011_wait_slot(struct pm8011_cmd_slot *slot, unsigned int timeout_ms)
{
	return wait_for_completion_timeout(&slot->completion, msecs_to_jiffies(timeout_ms));
}

/*
 * An SSP TMF has no DMA buffers and is issued by SCSI EH's eh_abort_handler. If it times out without a
 * completion, return -ETIMEDOUT without silently resetting the PHY or faulting the controller, letting
 * eh_abort return FAILED cleanly to eh_device_reset.
 *
 * The firmware still has the command, and its completion will take a place in the CQ. So the slot is abandoned and not
 * freed: a new command in it would put more than depth - 1 commands in flight, and the CQ would overflow. A reset of the
 * target leaves it alone as well; only the late completion or a reset of the controller frees it.
 */
static int pm8011_handle_tmf_timeout(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, bool *abandoned)
{
	struct device *dev = &q->hba->pdev->dev;
	unsigned long flags;
	bool in_time, found = false;
	LIST_HEAD(done);

	spin_lock_irqsave(&q->lock, flags);
	in_time = slot->state == PM8011_SLOT_DONE;
	if (!in_time) {
		pm8011_process_cq(q, &done);
		found = slot->state == PM8011_SLOT_DONE;
		if (!found) {
			WRITE_ONCE(slot->state, PM8011_SLOT_ABANDONED);
			*abandoned = true;
		}
	}
	spin_unlock_irqrestore(&q->lock, flags);
	pm8011_complete_scsi(q, &done);

	if (in_time)
		return 0;
	if (found) {
		dev_err(dev, "queue %u: opcode %#06x completed without an interrupt\n", q->id, PM8011_OP_SSP_TMF);
		atomic_inc(&q->hba->missed_irqs);
		return 0;
	}
	dev_warn(dev, "queue %u: SSP TMF timed out; escalating to device reset\n", q->id);
	return -ETIMEDOUT;
}

/*
 * Resolves a legacy direct-attach target_id (PHY number or ITCT handle) back to its HBA PHY number. The handle may be of
 * a disk that is not a target yet, or not again: only IDENTIFY DEVICE goes to it then.
 */
static int pm8011_target_phy(const struct pm8011_hba *hba, u16 target_id)
{
	unsigned int id;

	if (target_id < PM8011_MAX_PHYS)
		return target_id;
	for (id = 0; id < PM8011_MAX_PHYS; id++)
		if (READ_ONCE(hba->targets[id].handle) == target_id ||
		    READ_ONCE(hba->targets[id].probing_handle) == target_id)
			return id;
	return -1;
}

/*
 * Waits for a command, @disk_timeout_ms for one to a disk, and deals with a hung one. After the return the command does
 * no DMA. When it sets @abandoned, the slot belongs to the caller no more.
 */
static int pm8011_wait_command(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, const struct pm8011_sqe *sqe,
			       unsigned int disk_timeout_ms, bool *abandoned)
{
	u16 opcode = le16_to_cpu(sqe->opcode);
	u16 target_id = le16_to_cpu(sqe->target_id);
	int phy_id;

	if (opcode == PM8011_OP_SSP_TMF) {
		if (pm8011_wait_slot(slot, PM8011_TMF_CMD_TIMEOUT_MS))
			return 0;
		return pm8011_handle_tmf_timeout(q, slot, abandoned);
	}

	if (!pm8011_is_disk_opcode(opcode)) {
		if (pm8011_wait_slot(slot, PM8011_HOST_CMD_TIMEOUT_MS))
			return 0;
		return pm8011_handle_timeout(q, slot, opcode);
	}

	if (pm8011_wait_slot(slot, disk_timeout_ms))
		return 0;

	if (target_id >= PM8011_MIN_HANDLE && pm8011_has_expander(q->hba)) {
		int tid = pm8011_find_target_by_handle(q->hba, target_id);
		struct pm8011_cqe reset_cqe;

		dev_err(&q->hba->pdev->dev,
			"target handle %u: opcode %#06x timed out, issuing TARGET_RESET\n", target_id, opcode);
		if (tid >= 0)
			pm8011_scsi_reset_begin(q->hba, tid);
		/* When this fails, the controller has trouble of its own, and the wait below ends in a timeout. */
		(void)pm8011_cmd_target_reset(q->hba, target_id, PM8011_TARGET_HARD_RESET, &reset_cqe);
		if (tid >= 0)
			pm8011_scsi_reset_end(q->hba, tid, true);
		pm8011_scsi_await_links(q->hba);
	} else {
		phy_id = pm8011_target_phy(q->hba, target_id);
		if (phy_id >= 0) {
			dev_err(&q->hba->pdev->dev, "PHY %d: opcode %#06x timed out, resetting the PHY\n", phy_id,
				opcode);
			/* Clears target->handle so stale ITCT handles cannot alias another PHY after reset. */
			pm8011_scsi_reset_begin(q->hba, phy_id);
			/* When this fails, the controller has trouble of its own, and the wait below ends in a timeout. */
			(void)pm8011_phy_control(q->hba, phy_id, PM8011_PHY_HARD_RESET);
			pm8011_scsi_reset_end(q->hba, phy_id, true);
			pm8011_scsi_await_links(q->hba);
		} else {
			dev_err(&q->hba->pdev->dev, "target %u: opcode %#06x timed out\n", target_id, opcode);
		}
	}
	if (pm8011_wait_slot(slot, PM8011_ABORTED_CMD_TIMEOUT_MS))
		return 0;
	return pm8011_handle_timeout(q, slot, opcode);
}

int pm8011_exec_cqe(struct pm8011_queue *q, const struct pm8011_sqe *sqe, struct pm8011_cqe *cqe)
{
	return pm8011_exec_disk_cqe(q, sqe, PM8011_DISK_CMD_TIMEOUT_MS, cqe);
}

int pm8011_exec_disk_cqe(struct pm8011_queue *q, const struct pm8011_sqe *sqe, unsigned int timeout_ms,
			 struct pm8011_cqe *cqe)
{
	struct pm8011_cmd_slot *slot;
	bool abandoned = false;
	int ret;

	memset(cqe, 0, sizeof(*cqe));
	slot = pm8011_slot_get(q);
	if (!slot)
		return -EBUSY;
	ret = pm8011_slot_issue(q, slot, sqe);
	if (!ret)
		ret = pm8011_wait_command(q, slot, sqe, timeout_ms, &abandoned);
	if (abandoned)
		return ret;
	if (!ret)
		ret = slot->error;
	/* Otherwise the slot still has the completion of its previous command. */
	if (!ret)
		*cqe = slot->cqe;
	pm8011_slot_put(q, slot);
	return ret;
}

int pm8011_exec(struct pm8011_queue *q, const struct pm8011_sqe *sqe, struct pm8011_cqe *cqe)
{
	int ret = pm8011_exec_cqe(q, sqe, cqe);

	return ret ? ret : pm8011_check_cqe(q, le16_to_cpu(sqe->opcode), cqe);
}

int pm8011_check_cqe(struct pm8011_queue *q, u16 opcode, const struct pm8011_cqe *cqe)
{
	u16 code = pm8011_cqe_status(le16_to_cpu(cqe->status));

	if (code != PM8011_SC_OK)
		dev_err(&q->hba->pdev->dev, "queue %u: opcode %#06x failed with status %u, detail %#010x\n", q->id,
			opcode, code, le32_to_cpu(cqe->detail));
	return pm8011_status_to_errno(code);
}

int pm8011_phy_control(struct pm8011_hba *hba, u16 phy_id, u8 action)
{
	struct pm8011_cqe cqe;
	int ret = pm8011_phy_control_cqe(hba, phy_id, action, 0, &cqe);

	return ret ? ret : pm8011_check_cqe(&hba->queues[0], PM8011_OP_PHY_CONTROL, &cqe);
}

int pm8011_phy_control_cqe(struct pm8011_hba *hba, u16 phy_id, u8 action, u8 rate_mask, struct pm8011_cqe *cqe)
{
	const struct pm8011_phy_control_cmd cmd = { .action = action, .rate_mask = rate_mask };
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_PHY_CONTROL),
		.flags = cpu_to_le16(PM8011_SQE_DIR_NONE),
		.target_id = cpu_to_le16(phy_id),
	};

	memcpy(sqe.cmd, &cmd, sizeof(cmd));
	return pm8011_exec_cqe(&hba->queues[0], &sqe, cqe);
}

int pm8011_cmd_target_list(struct pm8011_hba *hba, void *buf, size_t len, struct pm8011_cqe *cqe, u32 *written)
{
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_TARGET_LIST),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
	};
	int ret;

	if (written)
		*written = 0;
	if (!buf || len < sizeof(struct pm8011_target_list_header) || len > PM8011_TARGET_LIST_BUF_SIZE ||
	    len > le32_to_cpu(hba->table.max_transfer_bytes))
		return -EINVAL;

	mutex_lock(&hba->target_list_lock);
	if (!hba->target_list_buf) {
		ret = -ENODEV;
		goto unlock;
	}
	memset(hba->target_list_buf, 0, len);
	sqe.data_len = cpu_to_le32(len);
	sqe.sgl_addr = cpu_to_le64(hba->target_list_dma);

	ret = pm8011_exec_cqe(&hba->queues[0], &sqe, cqe);
	if (!ret && pm8011_cqe_status(le16_to_cpu(cqe->status)) == PM8011_SC_OK) {
		struct pm8011_target_list_header hdr;
		size_t max_entries = (len - sizeof(hdr)) / sizeof(struct pm8011_target_entry);
		u32 residual = le32_to_cpu(cqe->residual);
		size_t transferred, count, bytes;

		if (residual > len || len - residual < sizeof(hdr)) {
			dev_err_ratelimited(&hba->pdev->dev,
					    "TARGET_LIST truncated DMA header: len %zu, residual %u\n", len, residual);
			ret = -EIO;
			goto unlock;
		}
		transferred = len - residual;
		memcpy(&hdr, hba->target_list_buf, sizeof(hdr));
		count = min_t(size_t, le16_to_cpu(hdr.count), max_entries);
		bytes = sizeof(hdr) + count * sizeof(struct pm8011_target_entry);
		if (transferred < bytes) {
			dev_err_ratelimited(&hba->pdev->dev,
					    "TARGET_LIST truncated DMA payload: transferred %zu, need %zu\n",
					    transferred, bytes);
			ret = -EIO;
			goto unlock;
		}
		/* The header counts the entries that follow it, not those the buffer had no place for. */
		hdr.count = cpu_to_le16(count);
		memcpy(buf, hba->target_list_buf, bytes);
		memcpy(buf, &hdr, sizeof(hdr));
		if (written)
			*written = (u32)bytes;
	}
unlock:
	mutex_unlock(&hba->target_list_lock);
	return ret;
}

int pm8011_cmd_target_reset(struct pm8011_hba *hba, u16 handle, u8 action, struct pm8011_cqe *cqe)
{
	const struct pm8011_target_reset_cmd cmd = { .action = action };
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_TARGET_RESET),
		.flags = cpu_to_le16(PM8011_SQE_DIR_NONE),
		.target_id = cpu_to_le16(handle),
	};

	if (handle < PM8011_MIN_HANDLE || handle > PM8011_MAX_HANDLE)
		return -EINVAL;
	if (action != PM8011_TARGET_LINK_RESET && action != PM8011_TARGET_HARD_RESET)
		return -EINVAL;

	memcpy(sqe.cmd, &cmd, sizeof(cmd));
	return pm8011_exec_cqe(&hba->queues[0], &sqe, cqe);
}

static int pm8011_cmd_nop(struct pm8011_queue *q)
{
	const struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_NOP),
		.flags = cpu_to_le16(PM8011_SQE_DIR_NONE),
	};
	struct pm8011_cqe cqe;

	return pm8011_exec(q, &sqe, &cqe);
}

static int pm8011_cmd_identify(struct pm8011_queue *q)
{
	struct pm8011_hba *hba = q->hba;
	struct device *dev = &hba->pdev->dev;
	struct pm8011_identify_data *data;
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_IDENTIFY_CONTROLLER),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
		.data_len = cpu_to_le32(sizeof(*data)),
	};
	struct pm8011_cqe cqe;
	dma_addr_t data_dma;
	int ret;

	data = dma_alloc_coherent(dev, sizeof(*data), &data_dma, GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	sqe.sgl_addr = cpu_to_le64(data_dma);

	ret = pm8011_exec(q, &sqe, &cqe);
	if (ret)
		goto free;

	if (data->fw_version != hba->table.fw_version || data->asic_rev != hba->table.asic_rev ||
	    data->board_id != hba->table.board_id || data->subsys_vendor != hba->table.subsys_vendor ||
	    data->subsys_device != hba->table.subsys_device) {
		dev_err(dev, "IDENTIFY data does not match the configuration table\n");
		ret = -EPROTO;
		goto free;
	}
	/* The strings come from the card and may lack a NUL. */
	dev_info(dev, "model %*pE, build %*pE, %u MiB DDR2, WWN %016llx, PHYs %#x\n",
		 (int)strnlen(data->model, sizeof(data->model)), data->model,
		 (int)strnlen(data->fw_build, sizeof(data->fw_build)), data->fw_build,
		 le32_to_cpu(data->ddr_size_mib), le64_to_cpu(data->sas_wwn), le32_to_cpu(data->phy_present_mask));
free:
	dma_free_coherent(dev, sizeof(*data), data, data_dma);
	return ret;
}

int pm8011_cmd_echo_dma(struct pm8011_queue *q, size_t len, u32 seed, struct pm8011_cqe *cqe)
{
	const struct pm8011_echo_params params = { .seed = cpu_to_le32(seed) };
	struct device *dev = &q->hba->pdev->dev;
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_ECHO_DMA),
		.flags = cpu_to_le16(PM8011_SQE_DIR_BIDIR),
		.data_len = cpu_to_le32(len),
	};
	dma_addr_t src_dma, dst_dma;
	u32 expected_crc, crc;
	u8 *src, *dst;
	size_t i;
	int ret;

	src = dma_alloc_coherent(dev, len, &src_dma, GFP_KERNEL);
	if (!src)
		return -ENOMEM;
	dst = dma_alloc_coherent(dev, len, &dst_dma, GFP_KERNEL);
	if (!dst) {
		ret = -ENOMEM;
		goto free_src;
	}

	for (i = 0; i < len; i++) {
		/* The term i >> 8 makes the 256-byte blocks differ, so that swapped TLPs are noticed. */
		src[i] = (u8)(i * 31 + (i >> 8));
		/* No byte is right until the controller has written it. */
		dst[i] = (u8)~src[i];
	}
	expected_crc = ~crc32_le(~seed, src, len);

	dev_dbg(dev, "echo_dma %zu B: src=%pad dst=%pad\n", len, &src_dma, &dst_dma);
	memcpy(sqe.cmd, &params, sizeof(params));
	sqe.sgl_addr = cpu_to_le64(src_dma);
	sqe.aux_addr = cpu_to_le64(dst_dma);
	ret = pm8011_exec_cqe(q, &sqe, cqe);
	if (ret || pm8011_cqe_status(le16_to_cpu(cqe->status)) != PM8011_SC_OK)
		goto free_dst;

	crc = le32_to_cpu(cqe->residual);
	if (crc != expected_crc) {
		dev_err(dev, "echo of %zu bytes: the controller has read CRC %#010x, expected %#010x\n", len, crc,
			expected_crc);
		ret = -EIO;
	} else if (memcmp(src, dst, len)) {
		dev_err(dev, "echo of %zu bytes: the controller has written other data back\n", len);
		ret = -EIO;
	}
free_dst:
	dma_free_coherent(dev, len, dst, dst_dma);
free_src:
	dma_free_coherent(dev, len, src, src_dma);
	return ret;
}

/* Runs the echo and turns a failure of any kind into an error */
static int pm8011_echo_test(struct pm8011_hba *hba, size_t len)
{
	struct pm8011_cqe cqe;
	int ret = pm8011_cmd_echo_dma(&hba->queues[0], len, 0, &cqe);

	return ret ? ret : pm8011_check_cqe(&hba->queues[0], PM8011_OP_ECHO_DMA, &cqe);
}

static int pm8011_self_test(struct pm8011_hba *hba)
{
	struct device *dev = &hba->pdev->dev;
	unsigned int i;
	int ret;

	/* A NOP on each queue checks each interrupt vector. */
	for (i = 0; i < hba->num_queues; i++) {
		ret = pm8011_cmd_nop(&hba->queues[i]);
		if (ret)
			return ret;
		/* The command is done, but disks would wait for their timeouts. */
		if (atomic_read(&hba->missed_irqs))
			return -EIO;
	}
	ret = pm8011_cmd_identify(&hba->queues[0]);
	if (ret)
		return ret;
	if (!pm8011_has_cap(hba, PM8011_CAP_ECHO_DMA)) {
		dev_warn(dev, "the firmware has no ECHO_DMA, the DMA test is skipped\n");
		return 0;
	}
	ret = pm8011_echo_test(hba, PM8011_SELF_TEST_LEN);
	if (ret)
		return ret;
	if (atomic_read(&hba->missed_irqs))
		return -EIO;
	dev_info(dev, "self-test passed: %u queues (depth %u), DMA %u-bit (sq0=%pad), echo %u B\n", hba->num_queues,
		 hba->depth, hba->dma_mask_bits, &hba->queues[0].sq_dma, PM8011_SELF_TEST_LEN);
	return 0;
}

static void pm8011_aen_retry_later(struct pm8011_hba *hba)
{
	mod_delayed_work(system_wq, &hba->aen_work, msecs_to_jiffies(PM8011_AEN_RETRY_MS));
}

/* When there is no place for the command now, hba->aen_work tries again later. */
static void pm8011_aen_arm_locked(struct pm8011_hba *hba)
{
	const struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_ASYNC_EVENT),
		.flags = cpu_to_le16(PM8011_SQE_DIR_NONE),
	};
	struct pm8011_cmd_slot *slot;
	int ret;

	lockdep_assert_held(&hba->aen_lock);
	if (hba->aen_slot || !pm8011_has_cap(hba, PM8011_CAP_AEN) || !pm8011_disks_ready(hba))
		return;
	slot = pm8011_slot_get(&hba->queues[0]);
	if (!slot) {
		pm8011_aen_retry_later(hba);
		return;
	}
	slot->is_aen = true;
	hba->aen_slot = slot;
	ret = pm8011_slot_issue(&hba->queues[0], slot, &sqe);
	if (!ret)
		return;
	hba->aen_slot = NULL;
	pm8011_slot_put(&hba->queues[0], slot);
	if (ret == -EBUSY || ret == -EAGAIN)
		pm8011_aen_retry_later(hba);
}

void pm8011_aen_arm(struct pm8011_hba *hba)
{
	mutex_lock(&hba->aen_lock);
	pm8011_aen_arm_locked(hba);
	mutex_unlock(&hba->aen_lock);
}

static void pm8011_aen_work(struct work_struct *work)
{
	struct pm8011_hba *hba = container_of(to_delayed_work(work), struct pm8011_hba, aen_work);
	struct device *dev = &hba->pdev->dev;
	struct pm8011_cmd_slot *slot;
	bool should_rescan = false;
	bool retry_later = false;
	bool can_rearm = true;
	u32 detail = 0;

	mutex_lock(&hba->aen_lock);
	slot = hba->aen_slot;
	if (slot && READ_ONCE(slot->state) == PM8011_SLOT_DONE) {
		int err = slot->error;
		u16 code = pm8011_cqe_status(le16_to_cpu(slot->cqe.status));

		detail = le32_to_cpu(slot->cqe.detail);
		hba->aen_slot = NULL;
		pm8011_slot_put(&hba->queues[0], slot);
		if (!err && code == PM8011_SC_OK) {
			atomic_inc(&hba->aen_events);
			should_rescan = true;
		} else if (!err && (code == PM8011_SC_UNSUPPORTED || code == PM8011_SC_INVALID_OPCODE)) {
			can_rearm = false;
		} else if (!err && code == PM8011_SC_INVALID_PARAM) {
			/* The same command gets the same answer; the disks are still found by a rescan on request. */
			dev_warn(dev, "the firmware refuses ASYNC_EVENT, no notifications of the PHYs\n");
			can_rearm = false;
		} else if (!err && code != PM8011_SC_ABORTED) {
			/* BUSY and errors come at once, so that a retry without a pause would take the whole CPU. */
			retry_later = true;
		}
	}
	/* Always re-arm when live, including after -ECANCELED / PM8011_SC_ABORTED from controller reset. */
	if (can_rearm && !hba->aen_slot && pm8011_disks_ready(hba)) {
		if (retry_later)
			pm8011_aen_retry_later(hba);
		else
			pm8011_aen_arm_locked(hba);
	}
	mutex_unlock(&hba->aen_lock);

	if (should_rescan && pm8011_disks_ready(hba)) {
		u8 event_flags = pm8011_aen_event_flags(detail);

		dev_info(dev, "AEN: phy_mask=%#06x flags=%#04x%s%s, rescanning targets\n",
			 pm8011_aen_phy_mask(detail), event_flags,
			 (event_flags & PM8011_AEN_EVENT_PHY_CHANGE) ? " [PHY_CHANGE]" : "",
			 (event_flags & PM8011_AEN_EVENT_BROADCAST) ? " [BROADCAST]" : "");
		if (!event_flags || (event_flags & (PM8011_AEN_EVENT_PHY_CHANGE | PM8011_AEN_EVENT_BROADCAST))) {
			(void)pm8011_scsi_rescan(hba);
			if (READ_ONCE(hba->discovery_in_progress) || (event_flags & PM8011_AEN_EVENT_BROADCAST))
				pm8011_scsi_await_links(hba);
		}
	}
}

int pm8011_cmd_load_wcs(struct pm8011_hba *hba, const u8 *microcode, struct pm8011_cqe *cqe)
{
	struct device *dev = &hba->pdev->dev;
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_LOAD_WCS),
		.flags = cpu_to_le16(PM8011_SQE_DIR_TO_DEVICE),
		.data_len = cpu_to_le32(PM8011_WCS_SIZE),
	};
	dma_addr_t data_dma;
	u8 *data;
	int ret;

	data = dma_alloc_coherent(dev, PM8011_WCS_SIZE, &data_dma, GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	memcpy(data, microcode, PM8011_WCS_SIZE);
	sqe.sgl_addr = cpu_to_le64(data_dma);
	ret = pm8011_exec_cqe(&hba->queues[0], &sqe, cqe);
	dma_free_coherent(dev, PM8011_WCS_SIZE, data, data_dma);
	if (ret || pm8011_cqe_status(le16_to_cpu(cqe->status)) != PM8011_SC_OK)
		return ret;

	__ioread32_copy(&hba->table.capabilities, hba->cfg + offsetof(struct pm8011_cfg_table, capabilities),
			sizeof(hba->table.capabilities) / sizeof(u32));
	atomic64_set(&hba->capabilities, le64_to_cpu(hba->table.capabilities));
	hba->wcs_crc32 = le32_to_cpu(cqe->residual);
	dev_info(dev, "microcode of the SAS block loaded, CRC-32 %#010x\n", hba->wcs_crc32);

	/* The limit for the commands was chosen without disks, and only a new configuration changes it. */
	return pm8011_has_disks(hba) ? pm8011_reset_controller(hba) : 0;
}

/*
 * Gives the firmware the microcode of the SAS block when it waits for one. Without a file, or with a file the firmware
 * refuses, the controller works without disks. A failure is only reported.
 */
static void pm8011_load_microcode(struct pm8011_hba *hba)
{
	struct device *dev = &hba->pdev->dev;
	const struct firmware *fw;
	struct pm8011_cqe cqe;
	const char *name;
	int ret;

	switch (le32_to_cpu(hba->table.asic_rev)) {
	case 1:
		name = PM8011_WCS_REV_B;
		break;
	case 2:
		name = PM8011_WCS_REV_C;
		break;
	default:
		dev_info(dev, "no microcode for the chip revision %u, no disks\n", le32_to_cpu(hba->table.asic_rev));
		return;
	}
	ret = firmware_request_nowarn(&fw, name, dev);
	if (ret) {
		dev_info(dev, "no microcode %s (%d), no disks\n", name, ret);
		return;
	}
	if (fw->size == PM8011_WCS_SIZE) {
		ret = pm8011_cmd_load_wcs(hba, fw->data, &cqe);
		if (!ret)
			ret = pm8011_check_cqe(&hba->queues[0], PM8011_OP_LOAD_WCS, &cqe);
		if (ret)
			dev_err(dev, "the microcode %s is not loaded (%d), no disks\n", name, ret);
	} else {
		dev_err(dev, "%s has %zu bytes instead of %u, no disks\n", name, fw->size, PM8011_WCS_SIZE);
	}
	release_firmware(fw);
}

int pm8011_start_disks(struct pm8011_hba *hba)
{
	int ret = pm8011_scsi_init(hba);

	if (ret) {
		dev_err(&hba->pdev->dev, "no disks: %d\n", ret);
	} else {
		pm8011_aen_arm(hba);
		/* Keep bounded initial link_work as fallback when firmware lacks CAP_AEN (or while spinning up). */
		pm8011_scsi_await_links(hba);
	}
	return ret;
}

int pm8011_emergency_switch(struct pm8011_hba *hba, u8 bank, u32 *last_error, u32 *fw_state)
{
	void __iomem *magic_reg = hba->cfg + offsetof(struct pm8011_cfg_table, emergency_magic);
	void __iomem *bank_reg = hba->cfg + offsetof(struct pm8011_cfg_table, emergency_bank);
	int ret;

	if (!pm8011_has_cap(hba, PM8011_CAP_EMERGENCY_BANK_SWITCH))
		return -EOPNOTSUPP;

	/* No disk comes while the lock is held. */
	mutex_lock(&hba->rescan_lock);
	if (pm8011_scsi_has_devices(hba)) {
		ret = -EBUSY;
		goto unlock_rescan;
	}
	mutex_lock(&hba->stop_lock);
	if (hba->state == PM8011_STATE_REMOVED) {
		ret = -ENODEV;
		goto unlock_stop;
	}

	/* The firmware switches in a state of its own, which a soft reset would end: only the host stops. */
	if (hba->state == PM8011_STATE_LIVE)
		WRITE_ONCE(hba->state, PM8011_STATE_FAULTED);
	pm8011_set_queue_state(hba, PM8011_QUEUE_DEAD);
	writel(PM8011_INTR_MASK, hba->regs + PM8011_REG_OUTBOUND_INTR_MASK);
	pm8011_synchronize_irqs(hba);

	writel(bank, bank_reg);
	writel(PM8011_EMERGENCY_SWITCH_MAGIC, magic_reg);
	ret = pm8011_ring_doorbell(hba, PM8011_DB_EMERGENCY_SWITCH_BANK);
	*last_error = readl(hba->cfg + offsetof(struct pm8011_cfg_table, last_error));
	*fw_state = pm8011_read_state(hba);
	/* Nothing may start the switch once more, whether it has ended or not. */
	writel(0, magic_reg);
	writel(0, bank_reg);
	pm8011_end_commands(hba);
	dev_warn(&hba->pdev->dev, "emergency switch to bank %u: %d, error %u, state %#010x\n", bank, ret, *last_error,
		 *fw_state);
unlock_stop:
	mutex_unlock(&hba->stop_lock);
unlock_rescan:
	mutex_unlock(&hba->rescan_lock);
	return ret;
}

/* Reads a field of the configuration table as it is now */
static ssize_t pm8011_show_cfg_word(struct device *dev, size_t offset, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	if (READ_ONCE(hba->state) == PM8011_STATE_REMOVED || !pci_device_is_present(hba->pdev))
		return -ENODEV;
	return sysfs_emit(buf, "%u\n", readl(hba->cfg + offset));
}

static ssize_t board_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s %04x:%04x\n", pm8011_board_name(le16_to_cpu(hba->table.board_id)),
			  le16_to_cpu(hba->table.subsys_vendor), le16_to_cpu(hba->table.subsys_device));
}
static DEVICE_ATTR_RO(board);

static ssize_t fw_version_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);
	u32 version = le32_to_cpu(hba->table.fw_version);

	return sysfs_emit(buf, "%u.%u.%u\n", version >> 24, (version >> 16) & 0xff, version & 0xffff);
}
static DEVICE_ATTR_RO(fw_version);

static ssize_t asic_rev_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", le32_to_cpu(hba->table.asic_rev));
}
static DEVICE_ATTR_RO(asic_rev);

static ssize_t heartbeat_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return pm8011_show_cfg_word(dev, offsetof(struct pm8011_cfg_table, heartbeat), buf);
}
static DEVICE_ATTR_RO(heartbeat);

static ssize_t last_error_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return pm8011_show_cfg_word(dev, offsetof(struct pm8011_cfg_table, last_error), buf);
}
static DEVICE_ATTR_RO(last_error);

static ssize_t capabilities_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%#018llx\n", (u64)atomic64_read(&hba->capabilities));
}
static DEVICE_ATTR_RO(capabilities);

static const char *pm8011_driver_state_name(enum pm8011_state state)
{
	switch (state) {
	case PM8011_STATE_LIVE:
		return "live";
	case PM8011_STATE_FAULTED:
		return "faulted";
	case PM8011_STATE_DEGRADED:
		return "degraded";
	case PM8011_STATE_REMOVED:
		return "removed";
	default:
		return "unknown";
	}
}

static ssize_t driver_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", pm8011_driver_state_name(READ_ONCE(hba->state)));
}
static DEVICE_ATTR_RO(driver_state);

static ssize_t missed_irqs_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&hba->missed_irqs));
}
static DEVICE_ATTR_RO(missed_irqs);

static ssize_t aen_events_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&hba->aen_events));
}
static DEVICE_ATTR_RO(aen_events);

static ssize_t num_queues_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", hba->num_queues);
}
static DEVICE_ATTR_RO(num_queues);

static ssize_t queue_depth_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", hba->depth);
}
static DEVICE_ATTR_RO(queue_depth);

static ssize_t irq_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);
	const char *mode = "none";

	if (hba->num_queues) {
		if (hba->pdev->msix_enabled)
			mode = "msix";
		else if (hba->pdev->msi_enabled)
			mode = "msi";
		else
			mode = "intx";
	}
	return sysfs_emit(buf, "%s\n", mode);
}
static DEVICE_ATTR_RO(irq_mode);

/* A write of 1 resets a LIVE or FAULTED controller even when no SCSI host is attached. */
static ssize_t controller_reset_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);
	bool do_reset;
	int ret;

	ret = kstrtobool(buf, &do_reset);
	if (ret)
		return ret;
	if (!do_reset)
		return -EINVAL;
	if (mutex_lock_interruptible(&hba->admin_lock))
		return -ERESTARTSYS;
	ret = pm8011_reset_controller(hba);
	mutex_unlock(&hba->admin_lock);
	return ret ? ret : (ssize_t)count;
}
static DEVICE_ATTR_WO(controller_reset);

static ssize_t fw_dma_mask_bits_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", hba->dma_mask_bits);
}
static DEVICE_ATTR_RO(fw_dma_mask_bits);

static ssize_t fw_log_flags_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	if (!pm8011_has_cap(hba, PM8011_CAP_LOG_RING) || !hba->log)
		return -EOPNOTSUPP;
	if (READ_ONCE(hba->state) == PM8011_STATE_REMOVED || !pci_device_is_present(hba->pdev))
		return -ENODEV;
	return sysfs_emit(buf, "%#x\n", readl(hba->log + offsetof(struct pm8011_log_ring_header, flags)));
}
static DEVICE_ATTR_RO(fw_log_flags);

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);
	u32 state;

	if (READ_ONCE(hba->state) == PM8011_STATE_REMOVED || !pci_device_is_present(hba->pdev))
		return -ENODEV;
	state = pm8011_read_state(hba);
	return sysfs_emit(buf, "%s %#010x\n", pm8011_state_name(state), state);
}
static DEVICE_ATTR_RO(state);

/* A write of a length in bytes runs the DMA echo; the write fails when the echo does. */
static ssize_t echo_test_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);
	unsigned int len;
	int ret;

	ret = kstrtouint(buf, 0, &len);
	if (ret)
		return ret;
	if (!len || len > le32_to_cpu(hba->table.max_transfer_bytes))
		return -EINVAL;
	if (!pm8011_has_cap(hba, PM8011_CAP_ECHO_DMA))
		return -EOPNOTSUPP;

	if (mutex_lock_interruptible(&hba->admin_lock))
		return -ERESTARTSYS;
	ret = pm8011_is_live(hba) ? pm8011_echo_test(hba, len) : -ENODEV;
	mutex_unlock(&hba->admin_lock);
	return ret ? ret : (ssize_t)count;
}
static DEVICE_ATTR_WO(echo_test);

static ssize_t phy_info_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	if (!pm8011_has_disks(hba))
		return -EOPNOTSUPP;
	return pm8011_disks_ready(hba) ? pm8011_scsi_show_phys(hba, buf) : -ENODEV;
}
static DEVICE_ATTR_RO(phy_info);

static ssize_t target_info_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);

	if (!pm8011_has_disks(hba))
		return -EOPNOTSUPP;
	return pm8011_disks_ready(hba) ? pm8011_scsi_show_targets(hba, buf) : -ENODEV;
}
static DEVICE_ATTR_RO(target_info);

/* A write of 1 looks for disks that have come or gone. */
static ssize_t rescan_phys_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct pm8011_hba *hba = dev_get_drvdata(dev);
	bool rescan;
	int ret;

	ret = kstrtobool(buf, &rescan);
	if (ret)
		return ret;
	if (!rescan)
		return -EINVAL;
	if (!pm8011_has_disks(hba))
		return -EOPNOTSUPP;

	if (pm8011_disks_ready(hba)) {
		unsigned int i;

		/* A rescan in progress would write its own counts over the zeros. */
		mutex_lock(&hba->rescan_lock);
		for (i = 0; i < PM8011_MAX_TARGETS; i++) {
			WRITE_ONCE(hba->targets[i].probe_retries, 0);
			WRITE_ONCE(hba->targets[i].add_failures, 0);
		}
		mutex_unlock(&hba->rescan_lock);
		ret = pm8011_scsi_rescan(hba);
	} else {
		ret = -ENODEV;
	}
	return ret ? ret : (ssize_t)count;
}
static DEVICE_ATTR_WO(rescan_phys);

static struct attribute *pm8011_attrs[] = {
	&dev_attr_board.attr,
	&dev_attr_fw_version.attr,
	&dev_attr_asic_rev.attr,
	&dev_attr_heartbeat.attr,
	&dev_attr_state.attr,
	&dev_attr_driver_state.attr,
	&dev_attr_last_error.attr,
	&dev_attr_capabilities.attr,
	&dev_attr_fw_dma_mask_bits.attr,
	&dev_attr_fw_log_flags.attr,
	&dev_attr_num_queues.attr,
	&dev_attr_queue_depth.attr,
	&dev_attr_irq_mode.attr,
	&dev_attr_missed_irqs.attr,
	&dev_attr_aen_events.attr,
	&dev_attr_echo_test.attr,
	&dev_attr_phy_info.attr,
	&dev_attr_target_info.attr,
	&dev_attr_rescan_phys.attr,
	&dev_attr_controller_reset.attr,
	NULL
};

/* The log as it is now: when the firmware prints between two reads of the file, the text between them shifts. */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 16, 0)
static ssize_t fw_log_read(struct file *file, struct kobject *kobj, const struct bin_attribute *attr, char *buf,
			   loff_t off, size_t count)
#else
static ssize_t fw_log_read(struct file *file, struct kobject *kobj, struct bin_attribute *attr, char *buf, loff_t off,
			   size_t count)
#endif
{
	struct pm8011_hba *hba = dev_get_drvdata(kobj_to_dev(kobj));
	struct pm8011_log_snapshot snapshot;
	size_t max_len;
	ssize_t ret;
	u8 *text;

	if (!pm8011_has_cap(hba, PM8011_CAP_LOG_RING))
		return -EOPNOTSUPP;
	if (READ_ONCE(hba->state) == PM8011_STATE_REMOVED || !pci_device_is_present(hba->pdev))
		return -ENODEV;
	if (!hba->log || hba->log_size <= sizeof(struct pm8011_log_ring_header))
		return -ENODATA;
	max_len = min_t(size_t, hba->log_size - sizeof(struct pm8011_log_ring_header), PM8011_FW_LOG_MAX_SIZE);
	text = kvmalloc(max_len, GFP_KERNEL);
	if (!text)
		return -ENOMEM;
	ret = pm8011_read_log(hba, text, max_len, &snapshot);
	if (ret >= 0)
		ret = memory_read_from_buffer(buf, count, &off, text, ret);
	kvfree(text);
	return ret;
}
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 16, 0)
static const BIN_ATTR_RO(fw_log, 0);

static const struct bin_attribute *const pm8011_bin_attrs[] = {
	&bin_attr_fw_log,
	NULL
};
#else
static BIN_ATTR_RO(fw_log, 0);

static struct bin_attribute *pm8011_bin_attrs[] = {
	&bin_attr_fw_log,
	NULL
};
#endif

static const struct attribute_group pm8011_group = {
	.attrs = pm8011_attrs,
	.bin_attrs = pm8011_bin_attrs,
};
__ATTRIBUTE_GROUPS(pm8011);

/* Reads the half of the configuration table that the firmware fills in */
static void pm8011_read_cfg_table(struct pm8011_hba *hba)
{
	__ioread32_copy(&hba->table, hba->cfg, PM8011_CFG_HOST_OFFSET / sizeof(u32));
	atomic64_set(&hba->capabilities, le64_to_cpu(hba->table.capabilities));
}

/*
 * Maps the configuration table when the card runs PM8011-HBA. Only reads the card.
 *
 * Returns -ENODEV for other firmware, the stock one first of all.
 */
static int pm8011_detect_firmware(struct pm8011_hba *hba)
{
	struct pci_dev *pdev = hba->pdev;
	resource_size_t bar_len = pci_resource_len(pdev, PM8011_BAR);
	u32 ctcfg, ctmem, state;
	int ret;

	/* The registers of the table are not valid while the firmware of this project boots; no other has this state. */
	ret = readl_poll_timeout(hba->regs + PM8011_REG_SCRATCHPAD, state, state != PM8011_FW_STATE_BOOTING,
				 PM8011_POLL_US, PM8011_BOOT_TIMEOUT_US);
	if (ret) {
		dev_err(&pdev->dev, "the firmware does not finish booting\n");
		return ret;
	}

	ctcfg = readl(hba->regs + PM8011_REG_CTCFG_OFFSET) & PM8011_CTCFG_MASK;
	ctmem = readl(hba->regs + PM8011_REG_CTMEM_OFFSET);
	if (ctcfg != PM8011_CTCFG_BAR0 || ctmem < PM8011_REGS_SIZE || !IS_ALIGNED(ctmem, PM8011_CFG_TABLE_ALIGN) ||
	    ctmem > bar_len - sizeof(hba->table)) {
		dev_info(&pdev->dev,
			 "stock or non-PM8011-HBA firmware detected, refusing probe (state %#010x, table %#x:%#x)\n",
			 state, ctcfg, ctmem);
		return -ENODEV;
	}

	hba->cfg = pci_iomap_range(pdev, PM8011_BAR, ctmem, sizeof(hba->table));
	if (!hba->cfg)
		return -ENOMEM;
	pm8011_read_cfg_table(hba);

	if (memcmp(hba->table.signature, PM8011_SIGNATURE, PM8011_SIGNATURE_LEN)) {
		dev_info(&pdev->dev, "stock or non-PM8011-HBA firmware detected, refusing probe (signature %*pE)\n",
			 PM8011_SIGNATURE_LEN, hba->table.signature);
		ret = -ENODEV;
		goto unmap;
	}
	if (le16_to_cpu(hba->table.proto_major) != PM8011_PROTO_MAJOR) {
		dev_err(&pdev->dev, "the firmware speaks protocol %u.%u, the driver %u.x\n",
			le16_to_cpu(hba->table.proto_major), le16_to_cpu(hba->table.proto_minor), PM8011_PROTO_MAJOR);
		ret = -ENODEV;
		goto unmap;
	}
	return 0;

unmap:
	pci_iounmap(pdev, hba->cfg);
	hba->cfg = NULL;
	return ret;
}

/* Brings the firmware to READY: a previous driver may have left it running, or it may have stopped with a fault. */
static int pm8011_make_ready(struct pm8011_hba *hba)
{
	int ret;

	writel(PM8011_INTR_MASK, hba->regs + PM8011_REG_OUTBOUND_INTR_MASK);
	if (pm8011_read_state(hba) == PM8011_FW_STATE_READY)
		return 0;

	ret = pm8011_soft_reset(hba);
	if (ret) {
		dev_err(&hba->pdev->dev, "the firmware does not become ready, state %#010x\n", pm8011_read_state(hba));
		return ret;
	}
	/* The Option ROM may have changed what the firmware offers since the table was read: it loads the microcode. */
	pm8011_read_cfg_table(hba);
	return 0;
}

/* Chooses the number of queues, of vectors with it, and the depth within the limits of the firmware. */
static int pm8011_setup_vectors(struct pm8011_hba *hba)
{
	struct pci_dev *pdev = hba->pdev;
	unsigned int fw_queues = le16_to_cpu(hba->table.max_queues);
	unsigned int fw_depth = le16_to_cpu(hba->table.max_queue_depth);
	u32 max_transfer = le32_to_cpu(hba->table.max_transfer_bytes);
	unsigned int req_depth = queue_depth;
	unsigned int max_vectors;
	int vectors;

	if (!fw_queues || fw_queues > PM8011_MAX_QUEUES || !is_power_of_2(fw_depth) ||
	    fw_depth < PM8011_MIN_QUEUE_DEPTH || fw_depth > PM8011_MAX_QUEUE_DEPTH ||
	    max_transfer < PM8011_MIN_MAX_TRANSFER) {
		dev_err(&pdev->dev, "invalid limits: %u queues of %u, %u bytes\n", fw_queues, fw_depth, max_transfer);
		return -EPROTO;
	}
	if (!is_power_of_2(req_depth) || req_depth < PM8011_MIN_QUEUE_DEPTH || req_depth > PM8011_MAX_QUEUE_DEPTH) {
		dev_warn(&pdev->dev, "ignoring invalid queue_depth=%u, using %u\n", req_depth,
			 PM8011_DEFAULT_QUEUE_DEPTH);
		req_depth = PM8011_DEFAULT_QUEUE_DEPTH;
	}
	hba->depth = min_t(unsigned int, fw_depth, req_depth);

	max_vectors = min_t(unsigned int, fw_queues, num_possible_cpus());
	if (max_queues && max_queues < max_vectors)
		max_vectors = max_queues;

	vectors = -ENOSPC;
	if (pm8011_has_cap(hba, PM8011_CAP_MSIX))
		vectors = pci_alloc_irq_vectors(pdev, 1, max_vectors, PCI_IRQ_MSIX | PCI_IRQ_AFFINITY);
	if (vectors < 0)
		vectors = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI | PCI_IRQ_INTX);
	if (vectors < 0) {
		dev_err(&pdev->dev, "no interrupt vectors: %d\n", vectors);
		return vectors;
	}
	/* Without MSI-X the firmware has one vector for all queues, so more than one queue gives nothing. */
	hba->num_queues = pdev->msix_enabled ? vectors : 1;
	return 0;
}

static void pm8011_free_queues(struct pm8011_hba *hba)
{
	struct device *dev = &hba->pdev->dev;
	unsigned int i;

	mutex_lock(&hba->target_list_lock);
	if (hba->target_list_buf) {
		dma_free_coherent(dev, PM8011_TARGET_LIST_BUF_SIZE, hba->target_list_buf, hba->target_list_dma);
		hba->target_list_buf = NULL;
	}
	mutex_unlock(&hba->target_list_lock);
	if (hba->queue_descs)
		dma_free_coherent(dev, hba->num_queues * sizeof(*hba->queue_descs), hba->queue_descs,
				  hba->queue_descs_dma);
	for (i = 0; hba->queues && i < hba->num_queues; i++) {
		struct pm8011_queue *q = &hba->queues[i];
		unsigned int id;

		for (id = 0; q->slots && id < q->num_slots; id++)
			if (q->slots[id].dma)
				dma_pool_free(hba->slot_pool, q->slots[id].dma, q->slots[id].dma_addr);
		if (q->cq)
			dma_free_coherent(dev, q->depth * sizeof(*q->cq), q->cq, q->cq_dma);
		if (q->sq)
			dma_free_coherent(dev, q->depth * sizeof(*q->sq), q->sq, q->sq_dma);
		kfree(q->slots);
	}
	kfree(hba->queues);
	if (hba->slot_pool)
		dma_pool_destroy(hba->slot_pool);
	hba->queue_descs = NULL;
	hba->queues = NULL;
	hba->slot_pool = NULL;
}

/* Fills a zeroed queue. After a failure pm8011_free_queues() frees what was allocated. */
static int pm8011_init_queue(struct pm8011_hba *hba, struct pm8011_queue *q, u16 id)
{
	struct device *dev = &hba->pdev->dev;
	struct pm8011_queue_desc *desc = &hba->queue_descs[id];
	unsigned int i;

	q->hba = hba;
	q->id = id;
	q->depth = hba->depth;
	q->num_slots = hba->depth - 1;
	/* The ring is zeroed by the allocation, so the first lap has the phase 1. */
	q->phase = 1;
	spin_lock_init(&q->lock);

	q->slots = kcalloc(q->num_slots, sizeof(*q->slots), GFP_KERNEL);
	if (!q->slots)
		return -ENOMEM;
	for (i = 0; i < q->num_slots; i++) {
		struct pm8011_cmd_slot *slot = &q->slots[i];

		slot->tag = PM8011_TAG_NONE;
		init_completion(&slot->completion);
		slot->dma = dma_pool_alloc(hba->slot_pool, GFP_KERNEL, &slot->dma_addr);
		if (!slot->dma)
			return -ENOMEM;
	}

	/* The allocations are aligned to a page, which covers PM8011_RING_ALIGN. */
	q->sq = dma_alloc_coherent(dev, q->depth * sizeof(*q->sq), &q->sq_dma, GFP_KERNEL);
	if (!q->sq)
		return -ENOMEM;
	q->cq = dma_alloc_coherent(dev, q->depth * sizeof(*q->cq), &q->cq_dma, GFP_KERNEL);
	if (!q->cq)
		return -ENOMEM;

	desc->sq_dma_addr = cpu_to_le64(q->sq_dma);
	desc->cq_dma_addr = cpu_to_le64(q->cq_dma);
	desc->depth = cpu_to_le16(q->depth);
	desc->msix_vector = cpu_to_le16(id);
	desc->flags = cpu_to_le32(PM8011_QUEUE_ENABLE | PM8011_QUEUE_IRQ_ENABLE);
	return 0;
}

static int pm8011_alloc_queues(struct pm8011_hba *hba)
{
	unsigned int i;
	int ret;

	hba->queues = kcalloc(hba->num_queues, sizeof(*hba->queues), GFP_KERNEL);
	if (!hba->queues)
		return -ENOMEM;
	hba->queue_descs = dma_alloc_coherent(&hba->pdev->dev, hba->num_queues * sizeof(*hba->queue_descs),
					      &hba->queue_descs_dma, GFP_KERNEL);
	hba->target_list_buf = dma_alloc_coherent(&hba->pdev->dev, PM8011_TARGET_LIST_BUF_SIZE,
						  &hba->target_list_dma, GFP_KERNEL);
	hba->slot_pool = dma_pool_create(DRV_NAME, &hba->pdev->dev, sizeof(struct pm8011_slot_dma), PM8011_RING_ALIGN, 0);
	if (!hba->queue_descs || !hba->target_list_buf || !hba->slot_pool) {
		ret = -ENOMEM;
		goto free;
	}
	for (i = 0; i < hba->num_queues; i++) {
		ret = pm8011_init_queue(hba, &hba->queues[i], i);
		if (ret)
			goto free;
	}
	return 0;

free:
	pm8011_free_queues(hba);
	return ret;
}

static void pm8011_free_irqs(struct pm8011_hba *hba, unsigned int count)
{
	while (count--)
		free_irq(pci_irq_vector(hba->pdev, count), &hba->queues[count]);
}

static int pm8011_request_irqs(struct pm8011_hba *hba)
{
	struct pci_dev *pdev = hba->pdev;
	bool intx = !pdev->msix_enabled && !pdev->msi_enabled;
	unsigned int i;
	int ret;

	for (i = 0; i < hba->num_queues; i++) {
		struct pm8011_queue *q = &hba->queues[i];

		snprintf(q->irq_name, sizeof(q->irq_name), DRV_NAME "%d-q%u", hba->id, i);
		ret = request_irq(pci_irq_vector(pdev, i), intx ? pm8011_irq_intx : pm8011_irq_msi,
				  intx ? IRQF_SHARED : 0, q->irq_name, q);
		if (ret) {
			dev_err(&pdev->dev, "no interrupt for queue %u: %d\n", i, ret);
			pm8011_free_irqs(hba, i);
			return ret;
		}
	}
	return 0;
}

/*
 * Hands the configuration over and waits until the queues work. Returns -EIO when the firmware has answered and does
 * not run, -ETIMEDOUT when it has not answered.
 */
static int pm8011_start(struct pm8011_hba *hba)
{
	struct device *dev = &hba->pdev->dev;
	struct pm8011_cfg_table host = {
		.host_proto_major = cpu_to_le16(PM8011_PROTO_MAJOR),
		/* The firmware refuses a minor version above its own. */
		.host_proto_minor = cpu_to_le16(min_t(u16, PM8011_PROTO_MINOR, le16_to_cpu(hba->table.proto_minor))),
		.host_features = cpu_to_le64(hba->pdev->msix_enabled ? PM8011_FEAT_MSIX : 0),
		.num_queues = cpu_to_le16(hba->num_queues),
		.queue_depth = cpu_to_le16(hba->depth),
		.queue_desc_addr = cpu_to_le64(hba->queue_descs_dma),
		.host_page_size = cpu_to_le32(PM8011_HOST_PAGE_SIZE),
		/* A limit here would cut long SCSI commands off: see PM8011_DISK_CMD_TIMEOUT_MS. */
		.cmd_timeout_ms = cpu_to_le32(pm8011_has_disks(hba) ? 0 : PM8011_FW_CMD_TIMEOUT_MS),
	};
	u32 state;
	int ret;

	__iowrite32_copy(hba->cfg + PM8011_CFG_HOST_OFFSET, &host.host_proto_major,
			 (sizeof(host) - PM8011_CFG_HOST_OFFSET) / sizeof(u32));
	/* Order the host cfg table and queue descriptors in DMA memory before ringing the commit doorbell. */
	dma_wmb();
	ret = pm8011_ring_doorbell(hba, PM8011_DB_CFG_COMMIT);
	state = pm8011_read_state(hba);
	if (ret || state != PM8011_FW_STATE_RUNNING) {
		dev_err(dev, "the firmware refuses the configuration: state %#010x, error %u\n", state,
			readl(hba->cfg + offsetof(struct pm8011_cfg_table, last_error)));
		return ret ? ret : -EIO;
	}
	/* No command is out yet, so an interrupt that is still pending is of the previous driver, the Option ROM. */
	writel(PM8011_OUTDB_PENDING, hba->regs + PM8011_REG_OUTDB_CLEAR);
	writel(PM8011_INTR_UNMASK, hba->regs + PM8011_REG_OUTBOUND_INTR_MASK);
	return 0;
}

/*
 * Whether the controller needs a soft reset after pm8011_start() has returned @error. A firmware that has refused the
 * configuration stays READY and does no DMA, and a reset would only wipe the reason in last_error. In any other state,
 * and without an answer, only a reset stops it.
 */
static bool pm8011_needs_reset(struct pm8011_hba *hba, int error)
{
	return error != -EIO || pm8011_read_state(hba) != PM8011_FW_STATE_READY;
}

/* Puts the rings into the state after the allocation. The controller must be stopped. */
static void pm8011_rewind_queue(struct pm8011_queue *q)
{
	unsigned long flags;

	spin_lock_irqsave(&q->lock, flags);
	memset(q->cq, 0, q->depth * sizeof(*q->cq));
	q->sq_tail = 0;
	q->sq_head = 0;
	q->cq_head = 0;
	q->phase = 1;
	spin_unlock_irqrestore(&q->lock, flags);
}

/* Ends the commands and starts the queues again, which must be RESETTING. After a failure the controller is FAULTED. */
static int pm8011_restart_locked(struct pm8011_hba *hba)
{
	unsigned int i;
	int ret;

	lockdep_assert_held(&hba->stop_lock);

	writel(PM8011_INTR_MASK, hba->regs + PM8011_REG_OUTBOUND_INTR_MASK);
	pm8011_synchronize_irqs(hba);
	ret = pm8011_soft_reset(hba);
	if (ret) {
		dev_err(&hba->pdev->dev, "soft reset failed, state %#010x\n", pm8011_read_state(hba));
		pm8011_fault_locked(hba, false);
		return ret;
	}
	/* A stop has taken the bus away. The queues are stopped, so nothing old goes over it. */
	pci_set_master(hba->pdev);
	pm8011_synchronize_irqs(hba);
	for (i = 0; i < hba->num_queues; i++) {
		pm8011_abort_commands(&hba->queues[i], -ECANCELED);
		pm8011_rewind_queue(&hba->queues[i]);
	}
	ret = pm8011_start(hba);
	if (ret) {
		pm8011_fault_locked(hba, pm8011_needs_reset(hba, ret));
		return ret;
	}
	WRITE_ONCE(hba->state, PM8011_STATE_LIVE);
	pm8011_set_queue_state(hba, PM8011_QUEUE_LIVE);
	return 0;
}

int pm8011_reset_controller(struct pm8011_hba *hba)
{
	unsigned int i;
	int ret;

	mutex_lock(&hba->stop_lock);
	if (hba->state == PM8011_STATE_REMOVED || hba->state == PM8011_STATE_DEGRADED) {
		ret = -ENODEV;
		goto unlock;
	}

	pm8011_set_queue_state(hba, PM8011_QUEUE_RESETTING);
	/*
	 * The handles go away, so that no target can alias another one after the reset, and the commands of the disks wait
	 * for the new ones: see pm8011_get_handle(). scsi_block_requests() would not do: it does not stop a command that is
	 * past its check already, and link_work could not remove a lost disk while the whole host is blocked.
	 */
	pm8011_scsi_reset_begin_all(hba);
	for (i = 0; i < PM8011_MAX_TARGETS; i++) {
		WRITE_ONCE(hba->targets[i].probe_retries, 0);
		WRITE_ONCE(hba->targets[i].add_failures, 0);
	}
	ret = pm8011_restart_locked(hba);
	for (i = 0; i < PM8011_MAX_TARGETS; i++)
		pm8011_scsi_reset_end(hba, i, !ret);

	/* Re-arm AEN and refresh target handles/links immediately after a reset. */
	if (!ret && pm8011_disks_ready(hba)) {
		mod_delayed_work(system_wq, &hba->aen_work, 0);
		pm8011_scsi_await_links_now(hba);
	}
unlock:
	mutex_unlock(&hba->stop_lock);
	return ret;
}

/*
 * The PM8011 PCIe/AXI outbound bridge reserves internal address windows starting at 0x100_0000_0000 (1 TiB)
 * for MSI/outbound translations, so 64-bit DMA (full DAC > 4 GiB) is capped at 40 bits (< 1 TiB).
 */
#define PM8011_DMA_MASK_BITS		40

static int pm8011_set_dma_mask(struct pm8011_hba *hba)
{
	struct device *dev = &hba->pdev->dev;
	int ret = -EIO;

	if (pm8011_has_cap(hba, PM8011_CAP_DMA_64BIT)) {
		hba->dma_mask_bits = PM8011_DMA_MASK_BITS;
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(PM8011_DMA_MASK_BITS));
	} else {
		dev_info(dev, "the firmware has only 32-bit DMA, buffers above 4 GiB are copied\n");
	}
	if (ret) {
		hba->dma_mask_bits = 32;
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	}
	if (ret) {
		hba->dma_mask_bits = 0;
		dev_err(dev, "no usable DMA mask: %d\n", ret);
		return ret;
	}
	dma_set_max_seg_size(dev, PM8011_SGL_MAX_LEN);
	return 0;
}

/* pm8011_fault_locked() for the probe */
static void pm8011_fault(struct pm8011_hba *hba, bool reset)
{
	mutex_lock(&hba->stop_lock);
	pm8011_fault_locked(hba, reset);
	mutex_unlock(&hba->stop_lock);
}

/* Starts the queues and tests them. After a failure nothing of them is left, and the controller is silent. */
static int pm8011_bring_up(struct pm8011_hba *hba)
{
	int ret;

	ret = pm8011_make_ready(hba);
	if (ret) {
		pm8011_report_fault(hba);
		return ret;
	}
	/* After the capabilities have been read for the last time */
	ret = pm8011_set_dma_mask(hba);
	if (ret)
		return ret;
	pci_set_master(hba->pdev);
	ret = pm8011_setup_vectors(hba);
	if (ret)
		goto clear_master;
	ret = pm8011_alloc_queues(hba);
	if (ret)
		goto free_vectors;
	ret = pm8011_request_irqs(hba);
	if (ret)
		goto free_queues;

	ret = pm8011_start(hba);
	if (ret) {
		pm8011_fault(hba, pm8011_needs_reset(hba, ret));
		goto free_irqs;
	}
	WRITE_ONCE(hba->state, PM8011_STATE_LIVE);
	if (run_self_test) {
		ret = pm8011_self_test(hba);
		if (ret) {
			/* A command that hangs has stopped the controller itself. */
			if (pm8011_is_live(hba))
				pm8011_fault(hba, true);
			goto free_irqs;
		}
	}
	return 0;

free_irqs:
	pm8011_free_irqs(hba, hba->num_queues);
free_queues:
	pm8011_free_queues(hba);
free_vectors:
	pci_free_irq_vectors(hba->pdev);
	hba->num_queues = 0;
clear_master:
	pci_clear_master(hba->pdev);
	return ret;
}

static int pm8011_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct pm8011_hba *hba;
	int ret;

	hba = kzalloc(sizeof(*hba), GFP_KERNEL);
	if (!hba)
		return -ENOMEM;
	hba->targets = kvcalloc(PM8011_MAX_TARGETS, sizeof(*hba->targets), GFP_KERNEL);
	if (!hba->targets) {
		kfree(hba);
		return -ENOMEM;
	}
	hba->pdev = pdev;
	hba->state = PM8011_STATE_FAULTED;
	mutex_init(&hba->admin_lock);
	mutex_init(&hba->stop_lock);
	mutex_init(&hba->rescan_lock);
	mutex_init(&hba->phy_info_lock);
	mutex_init(&hba->target_list_lock);
	mutex_init(&hba->aen_lock);
	INIT_DELAYED_WORK(&hba->link_work, pm8011_link_work);
	INIT_DELAYED_WORK(&hba->aen_work, pm8011_aen_work);
	pci_set_drvdata(pdev, hba);

	/* The number of the device is also in the names of the interrupts. */
	ret = pm8011_cdev_alloc(hba);
	if (ret)
		goto free_hba;
	ret = pci_enable_device_mem(pdev);
	if (ret)
		goto remove_cdev;
	if (!(pci_resource_flags(pdev, PM8011_BAR) & IORESOURCE_MEM) ||
	    pci_resource_len(pdev, PM8011_BAR) < PM8011_MIN_BAR_LEN) {
		dev_err(&pdev->dev, "BAR0 is not a memory window of the expected size\n");
		ret = -ENODEV;
		goto disable_device;
	}
	ret = pci_request_mem_regions(pdev, DRV_NAME);
	if (ret)
		goto disable_device;
	hba->regs = pci_iomap_range(pdev, PM8011_BAR, 0, PM8011_REGS_SIZE);
	if (!hba->regs) {
		ret = -ENOMEM;
		goto release_regions;
	}

	ret = pm8011_detect_firmware(hba);
	if (ret) {
		/* A fault of the boot leaves no table, so the log is looked for at its default place. */
		pm8011_map_log(hba, PM8011_DEFAULT_LOG_OFFSET, PM8011_DEFAULT_LOG_SIZE);
		pm8011_report_fault(hba);
		goto unmap_log;
	}
	if (pm8011_has_cap(hba, PM8011_CAP_LOG_RING))
		pm8011_map_log(hba, le32_to_cpu(hba->table.log_offset), le32_to_cpu(hba->table.log_size));

	/* From here on the card is known to run PM8011-HBA and may be written. */
	ret = pm8011_bring_up(hba);
	if (ret) {
		WRITE_ONCE(hba->state, PM8011_STATE_DEGRADED);
		dev_err(&pdev->dev, "the controller does not start: %d; only its state and its log are available\n", ret);
		ret = pm8011_cdev_register(hba);
		if (ret)
			goto unmap_log;
		return 0;
	}
	dev_info(&pdev->dev, "Smart Array %s (%04x:%04x), %u queues of %u\n",
		 pm8011_board_name(le16_to_cpu(hba->table.board_id)), le16_to_cpu(hba->table.subsys_vendor),
		 le16_to_cpu(hba->table.subsys_device), hba->num_queues, hba->depth);

	if (!pm8011_has_disks(hba) && pm8011_has_cap(hba, PM8011_CAP_LOAD_WCS))
		pm8011_load_microcode(hba);
	/* The administrator needs the controller without its disks as well, so the errors are only reported. */
	if (pm8011_has_disks(hba) && pm8011_is_live(hba))
		(void)pm8011_start_disks(hba);
	/* The disks work without it, so its failure is no reason to give the card up. */
	ret = pm8011_cdev_register(hba);
	if (ret)
		dev_warn(&pdev->dev, "control device unavailable: %d\n", ret);
	return 0;

unmap_log:
	if (hba->log)
		pci_iounmap(pdev, hba->log);
	if (hba->cfg)
		pci_iounmap(pdev, hba->cfg);
	pci_iounmap(pdev, hba->regs);
release_regions:
	pci_release_mem_regions(pdev);
disable_device:
	pci_disable_device(pdev);
remove_cdev:
	pm8011_cdev_remove(hba);
free_hba:
	kvfree(hba->targets);
	kfree(hba);
	return ret;
}

static void pm8011_remove(struct pci_dev *pdev)
{
	struct pm8011_hba *hba = pci_get_drvdata(pdev);

	/* A card that has left the bus answers nothing: its commands end now, or each disk waits for its timeouts. */
	if (!pci_device_is_present(pdev))
		pm8011_stop(hba, false);
	/* While the queues work, so that a write of a sector ends by itself. */
	pm8011_cdev_remove(hba);
	/* Before the stop of the queues: the disks flush their caches. */
	if (hba->shost)
		pm8011_scsi_remove(hba);
	pm8011_stop(hba, true);
	cancel_delayed_work_sync(&hba->aen_work);
	pm8011_free_irqs(hba, hba->num_queues);
	pm8011_free_queues(hba);
	pci_free_irq_vectors(pdev);
	if (hba->log)
		pci_iounmap(pdev, hba->log);
	pci_iounmap(pdev, hba->cfg);
	pci_iounmap(pdev, hba->regs);
	pci_release_mem_regions(pdev);
	pci_disable_device(pdev);
	kvfree(hba->targets);
	kfree(hba);
}

/*
 * Silences the card cleanly for reboot, poweroff or kexec: detaches the character device first so any in-flight
 * flash write finishes and open fds get -ENODEV, then stops the queues and DMA so no work can re-arm itself, cancels
 * background workers, and disables MSI-X and the PCI device.
 */
static void pm8011_shutdown(struct pci_dev *pdev)
{
	struct pm8011_hba *hba = pci_get_drvdata(pdev);
	bool present = pci_device_is_present(pdev);

	if (!present)
		pm8011_stop(hba, false);
	pm8011_cdev_remove(hba);
	pm8011_stop(hba, present);
	cancel_delayed_work_sync(&hba->link_work);
	cancel_delayed_work_sync(&hba->aen_work);
	pm8011_free_irqs(hba, hba->num_queues);
	pci_free_irq_vectors(pdev);
	/* The memory of the queues stays, but nobody may look for their vectors any more. */
	hba->num_queues = 0;
	pci_disable_device(pdev);
}

/*
 * After a non-fatal error the link works and lost requests end in a timeout. After any other the card has lost its
 * state, and only a new probe can restore it.
 */
static pci_ers_result_t pm8011_error_detected(struct pci_dev *pdev, pci_channel_state_t state)
{
	struct pm8011_hba *hba = pci_get_drvdata(pdev);

	if (state == pci_channel_io_normal)
		return PCI_ERS_RESULT_CAN_RECOVER;

	dev_err(&pdev->dev, "PCIe error, channel state %u; stopping the controller\n", state);
	pm8011_stop(hba, false);
	return PCI_ERS_RESULT_DISCONNECT;
}

static pci_ers_result_t pm8011_slot_reset(struct pci_dev *pdev)
{
	dev_warn(&pdev->dev, "PCIe slot reset is not recoverable without re-probe\n");
	return PCI_ERS_RESULT_DISCONNECT;
}

static void pm8011_error_resume(struct pci_dev *pdev)
{
	struct pm8011_hba *hba = pci_get_drvdata(pdev);

	dev_info(&pdev->dev, "PCIe non-fatal error recovered\n");
	if (pm8011_disks_ready(hba))
		pm8011_aen_arm(hba);
}

static const struct pci_error_handlers pm8011_error_handlers = {
	.error_detected = pm8011_error_detected,
	.slot_reset = pm8011_slot_reset,
	.resume = pm8011_error_resume,
};

#define PM8011_PCI_BOARD(subsys_device) \
	PCI_DEVICE_SUB(PCI_VENDOR_ID_HP, PM8011_PCI_DEVICE, PCI_VENDOR_ID_HP, subsys_device)

static const struct pci_device_id pm8011_pci_ids[] = {
	{ PM8011_PCI_BOARD(PM8011_SUBSYS_P212) },
	{ PM8011_PCI_BOARD(PM8011_SUBSYS_P410) },
	{ PM8011_PCI_BOARD(PM8011_SUBSYS_P410I) },
	{ PM8011_PCI_BOARD(PM8011_SUBSYS_P411) },
	{ PM8011_PCI_BOARD(PM8011_SUBSYS_P812) },
	{ PM8011_PCI_BOARD(PM8011_SUBSYS_P712M) },
	{ PM8011_PCI_BOARD(PM8011_SUBSYS_P711M) },
	/* Any other board on the chip: the signature decides, not the ID. */
	{ PCI_DEVICE(PCI_VENDOR_ID_HP, PM8011_PCI_DEVICE) },
	{ }
};
MODULE_DEVICE_TABLE(pci, pm8011_pci_ids);

static struct pci_driver pm8011_driver = {
	.name = DRV_NAME,
	.id_table = pm8011_pci_ids,
	.probe = pm8011_probe,
	.remove = pm8011_remove,
	.shutdown = pm8011_shutdown,
	.err_handler = &pm8011_error_handlers,
	.dev_groups = pm8011_groups,
};

static int __init pm8011_module_init(void)
{
	return pci_register_driver(&pm8011_driver);
}
module_init(pm8011_module_init);

static void __exit pm8011_module_exit(void)
{
	pci_unregister_driver(&pm8011_driver);
	pm8011_cdev_exit();
}
module_exit(pm8011_module_exit);

MODULE_DESCRIPTION("HPE Smart Array on the PM8011 with the PM8011-HBA firmware");
MODULE_VERSION("0.3.0");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(PM8011_WCS_REV_B);
MODULE_FIRMWARE(PM8011_WCS_REV_C);
