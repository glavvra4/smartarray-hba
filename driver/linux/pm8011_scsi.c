// SPDX-License-Identifier: GPL-2.0-only
/*
 * The disks: direct-attach drives use SCSI target IDs 0..7 matching their HBA PHY, and expander-attached drives use
 * stable SCSI target IDs 8..247 keyed by SAS address.
 *
 * A SAS disk gets the CDB as it is, a SATA/STP disk gets what pm8011_satl.c makes of it. The data goes between the
 * disk and the pages of the request, without a copy. A command has a slot of the hardware queue of its CPU; its list
 * and the answer of the disk lie in the DMA memory of the slot.
 *
 * The protocol has two guarantees the error handling is built on: the commands that a reset of a PHY/target or a task
 * management function aborts are completed before the reset or the function itself is, and the controller does no DMA
 * for them any more.
 */
#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/blk-mq.h>
#if __has_include(<linux/blk-mq-pci.h>)
#include <linux/blk-mq-pci.h>
#define PM8011_HAS_BLK_MQ_PCI 1
#else
#define PM8011_HAS_BLK_MQ_PCI 0
#endif
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/version.h>
#include <linux/workqueue.h>

#include <scsi/scsi.h>
#include <scsi/scsi_cmnd.h>
#include <scsi/scsi_device.h>
#include <scsi/scsi_host.h>

#include "pm8011_hba.h"
#include "pm8011_probe.h"

#define PM8011_POLL_MS			10
/* How long an aborted command may take to be completed */
#define PM8011_ABORT_WAIT_MS		2000
/* How long a disk may take to come back after a reset: it may have to spin up */
#define PM8011_LINK_WAIT_MS		15000
#define PM8011_LINK_POLL_MS		100
/* How often to look for disks while the PHYs start */
#define PM8011_LINK_SCAN_MS		1000
/* How often to re-poll TARGET_LIST while firmware is running expander discovery */
#define PM8011_DISCOVERY_POLL_MS	500
/* Maximum probe attempts for a target whose first INQUIRY or IDENTIFY DEVICE has a transient error */
#define PM8011_PROBE_RETRIES		5
/*
 * A disk answers INQUIRY without the medium, also while it spins up. The limit is the one SCSI has for its own INQUIRY,
 * and it is above the 15 seconds a command may wait behind a sector of the flash. The probe holds hba->rescan_lock for
 * one try only, so a dead target delays the others by this much at a time, PM8011_PROBE_RETRIES times at most.
 */
#define PM8011_INQUIRY_TIMEOUT_MS	20000
/* How long the commands of a SATA disk may take to make way for IDENTIFY DEVICE */
#define PM8011_IDLE_WAIT_MS		5000
/*
 * How long a SATA disk may take to answer IDENTIFY DEVICE. The rescan sends it under hba->rescan_lock and the error
 * handling within PM8011_LINK_WAIT_MS, so one hung disk must leave time for the others. When a sector of the flash keeps
 * the command waiting for longer, the disk pays with a reset and another try, not with its removal.
 */
#define PM8011_IDENTIFY_TIMEOUT_MS	5000
static_assert(PM8011_IDLE_WAIT_MS + PM8011_IDENTIFY_TIMEOUT_MS < PM8011_LINK_WAIT_MS);
/* How long the commands of a disk wait for link_work to find it after a reset: the link and IDENTIFY DEVICE */
#define PM8011_RETURN_WAIT_MS		(PM8011_LINK_WAIT_MS + PM8011_IDLE_WAIT_MS)
/*
 * Idle expiration for PM8011_ATA_WANT_UNQUEUED once all NCQ tags have drained (no tags in flight),
 * and a generous hard fallback timeout so an HDD draining 32 random NCQ I/Os in 1-2 s never starves
 * SYNCHRONIZE CACHE / UNMAP / smartctl.
 */
#define PM8011_WANT_UNQUEUED_IDLE_MS	500
#define PM8011_WANT_UNQUEUED_HARD_MS	10000

#define PM8011_SECTOR_SHIFT		9

/* How much of the answer to INQUIRY pm8011_scsi_probe_disk() asks for */
#define PM8011_INQUIRY_LEN		96

/* The buffers of IDENTIFY DEVICE and of INQUIRY */
struct pm8011_identify_dma {
	u8 data[PM8011_ATA_IDENT_SIZE];
	u8 aux[PM8011_MAX_SENSE_SIZE];	/* the D2H FIS or the sense data */
};

/* The driver's part of a SCSI command */
struct pm8011_cmd_priv {
	struct pm8011_target_state *target;
	struct pm8011_cmd_slot *slot;	/* NULL when the controller has not got the command */
	u32 tag;
	u32 data_len;			/* what the disk is to transfer from or to the buffer */
	bool is_sata;			/* the kind of the disk may change before the command is completed */
	bool scsi_mapped;		/* the buffer is mapped for the DMA */
	u64 ata_claim;			/* the bits of pm8011_target_state.ata_busy that the command holds */
	struct pm8011_satl_task task;	/* SATA */
};

static struct pm8011_hba *pm8011_shost_hba(struct Scsi_Host *shost)
{
	return *(struct pm8011_hba **)shost_priv(shost);
}

static bool pm8011_valid_handle(u16 handle)
{
	return handle >= PM8011_MIN_HANDLE && handle <= PM8011_MAX_HANDLE;
}

static size_t pm8011_target_list_len(const struct pm8011_hba *hba)
{
	return min_t(size_t, PM8011_TARGET_LIST_BUF_SIZE, le32_to_cpu(hba->table.max_transfer_bytes));
}

/* PHYs and targets */

static int pm8011_read_phy_info(struct pm8011_hba *hba, struct pm8011_phy_info_table *table)
{
	const struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_PHY_INFO),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
		.data_len = cpu_to_le32(sizeof(*table)),
		.sgl_addr = cpu_to_le64(hba->phy_info_dma),
	};
	struct pm8011_cqe cqe;
	int ret;

	mutex_lock(&hba->phy_info_lock);
	ret = pm8011_exec(&hba->queues[0], &sqe, &cqe);
	if (!ret)
		*table = *hba->phy_info;
	mutex_unlock(&hba->phy_info_lock);
	return ret;
}

static int pm8011_read_target_list(struct pm8011_hba *hba, u8 *buf, size_t len, struct pm8011_target_list_header *hdr,
				   u16 *count)
{
	struct pm8011_cqe cqe;
	u32 written = 0;
	size_t max_entries;
	int ret;

	ret = pm8011_cmd_target_list(hba, buf, len, &cqe, &written);
	if (!ret)
		ret = pm8011_check_cqe(&hba->queues[0], PM8011_OP_TARGET_LIST, &cqe);
	if (ret)
		return ret;
	if (written < sizeof(*hdr))
		return -EIO;
	memcpy(hdr, buf, sizeof(*hdr));
	max_entries = (written - sizeof(*hdr)) / sizeof(struct pm8011_target_entry);
	*count = (u16)min_t(size_t, le16_to_cpu(hdr->count), max_entries);
	return 0;
}

static enum pm8011_target_kind pm8011_proto_to_kind(const struct pm8011_hba *hba, u8 protocol)
{
	switch (protocol) {
	case PM8011_PHY_PROTO_SATA:
		return pm8011_has_cap(hba, PM8011_CAP_SAS_STP) ? PM8011_TARGET_SATA : PM8011_TARGET_NONE;
	case PM8011_PHY_PROTO_SAS_SSP:
		return pm8011_has_cap(hba, PM8011_CAP_SAS_SSP) ? PM8011_TARGET_SAS : PM8011_TARGET_NONE;
	default:
		return PM8011_TARGET_NONE;
	}
}

/* Which kind of target the driver can make of the PHY as it is now */
static enum pm8011_target_kind pm8011_phy_kind(const struct pm8011_hba *hba, const struct pm8011_phy_info_entry *entry)
{
	if (entry->link_state != PM8011_LINK_UP)
		return PM8011_TARGET_NONE;
	return pm8011_proto_to_kind(hba, entry->protocol);
}

int pm8011_find_target_by_handle(const struct pm8011_hba *hba, u16 handle)
{
	unsigned int id;

	if (!pm8011_valid_handle(handle))
		return -1;
	for (id = 0; id < PM8011_MAX_TARGETS; id++) {
		if (READ_ONCE(hba->targets[id].handle) == handle &&
		    smp_load_acquire(&hba->targets[id].kind) != PM8011_TARGET_NONE)
			return id;
	}
	return -1;
}

int pm8011_find_target_for_reset(const struct pm8011_hba *hba, u16 handle)
{
	unsigned int id;

	if (!pm8011_valid_handle(handle))
		return -1;
	/* First: a target that still has the same number as its @handle has lost that disk, and a rescan is to find out. */
	for (id = 0; id < PM8011_MAX_TARGETS; id++) {
		if (READ_ONCE(hba->targets[id].probing_handle) == handle)
			return id;
	}
	return pm8011_find_target_by_handle(hba, handle);
}

/*
 * Assigns a stable SCSI target ID in 8..247 for an expander-attached target keyed by SAS address.
 * Reuses an active slot or a remembered slot with the same SAS address so /dev/sdX stays stable across
 * resets and hot-replugs; picks the lowest never-used free slot for a brand-new SAS address.
 */
static int pm8011_assign_expander_id(const struct pm8011_hba *hba, const struct pm8011_target_entry *entry,
				     const unsigned long *seen)
{
	u64 sas_addr = le64_to_cpu(entry->sas_addr);
	u64 parent_sas = le64_to_cpu(entry->parent_sas_addr);
	unsigned int id;

	/* Pass 1: currently active target with the same identity. */
	for (id = PM8011_MAX_PHYS; id < PM8011_MAX_TARGETS; id++) {
		const struct pm8011_target_state *t = &hba->targets[id];

		if (!t->in_use || test_bit(id, seen))
			continue;
		if (sas_addr) {
			if (t->sas_addr == sas_addr)
				return id;
		} else if (t->behind_expander && t->parent_sas_addr == parent_sas &&
			   t->expander_phy_id == entry->expander_phy_id) {
			return id;
		}
	}

	/* Pass 2: previously seen (removed) slot with the same SAS address. */
	if (sas_addr) {
		for (id = PM8011_MAX_PHYS; id < PM8011_MAX_TARGETS; id++) {
			const struct pm8011_target_state *t = &hba->targets[id];

			if (!t->in_use && !test_bit(id, seen) && t->sas_addr == sas_addr)
				return id;
		}
	}

	/* Pass 3: lowest never-used free slot. */
	for (id = PM8011_MAX_PHYS; id < PM8011_MAX_TARGETS; id++) {
		const struct pm8011_target_state *t = &hba->targets[id];

		if (!t->in_use && !test_bit(id, seen) && !t->sas_addr)
			return id;
	}

	/* Pass 4: lowest free slot (evicting an unused historical reservation). */
	for (id = PM8011_MAX_PHYS; id < PM8011_MAX_TARGETS; id++) {
		if (!hba->targets[id].in_use && !test_bit(id, seen))
			return id;
	}
	return -ENOSPC;
}

/*
 * A SATA disk takes no other command while it has queued ones, and the other way round. The claim of a command is a
 * tag or PM8011_ATA_UNQUEUED. Returns 0 when the command has to wait.
 *
 * PM8011_ATA_WANT_UNQUEUED holds back new queued tags until the waiting unqueued command claims the disk, avoiding
 * starvation under heavy NCQ load. Never expire it quickly while NCQ tags are actively draining; once all tags have
 * drained (or after the hard fallback timeout), expire a stale bit so NCQ cannot stay blocked if the waiting command
 * was canceled.
 */
static u64 pm8011_claim_tag(struct pm8011_target_state *target)
{
	s64 busy = atomic64_read(&target->ata_busy);
	int position;

	do {
		if (busy & (PM8011_ATA_UNQUEUED | PM8011_ATA_DRAIN_MASK))
			return 0;
		if (busy & PM8011_ATA_WANT_UNQUEUED) {
			unsigned long set_at, timeout;

			/* Pairs with smp_wmb() before setting WANT_UNQUEUED or releasing the last claim. */
			smp_rmb();
			set_at = READ_ONCE(target->want_unqueued_at);
			timeout = (busy & PM8011_ATA_TAGS_MASK) ? msecs_to_jiffies(PM8011_WANT_UNQUEUED_HARD_MS) :
								  msecs_to_jiffies(PM8011_WANT_UNQUEUED_IDLE_MS);
			if (!time_after(jiffies, set_at + timeout))
				return 0;
			/* Stale WANT_UNQUEUED: clear it and continue claiming a tag. */
			if (!atomic64_try_cmpxchg(&target->ata_busy, &busy, busy & ~PM8011_ATA_WANT_UNQUEUED))
				continue;
			busy &= ~PM8011_ATA_WANT_UNQUEUED;
		}
		position = ffs(~(u32)busy);
		if (!position || position > target->ident.queue_depth)
			return 0;
	} while (!atomic64_try_cmpxchg(&target->ata_busy, &busy, busy | BIT_ULL(position - 1)));
	return BIT_ULL(position - 1);
}

/* For a SCSI command. Callers in pm8011_wait_claim_unqueued() go first, or the commands could keep them out. */
static u64 pm8011_claim_unqueued(struct pm8011_target_state *target)
{
	s64 busy = atomic64_read(&target->ata_busy);

	do {
		if (busy & (PM8011_ATA_TAGS_MASK | PM8011_ATA_UNQUEUED | PM8011_ATA_DRAIN_MASK))
			return 0;
	} while (!atomic64_try_cmpxchg(&target->ata_busy, &busy,
				       (busy & ~PM8011_ATA_WANT_UNQUEUED) | PM8011_ATA_UNQUEUED));
	return PM8011_ATA_UNQUEUED;
}

/* For pm8011_wait_claim_unqueued(). PM8011_ATA_WANT_UNQUEUED stays: it is of a SCSI command that still waits. */
static bool pm8011_claim_unqueued_drain(struct pm8011_target_state *target)
{
	s64 busy = atomic64_read(&target->ata_busy);

	do {
		if (busy & (PM8011_ATA_TAGS_MASK | PM8011_ATA_UNQUEUED))
			return false;
	} while (!atomic64_try_cmpxchg(&target->ata_busy, &busy, busy | PM8011_ATA_UNQUEUED));
	return true;
}

static void pm8011_release_claim(struct pm8011_target_state *target, u64 claim)
{
	if (!claim)
		return;
	/*
	 * Refresh the idle timer before releasing the claim while an unqueued command is waiting, so the
	 * 500 ms idle window starts only after the final NCQ/unqueued command actually drains.
	 */
	if (atomic64_read(&target->ata_busy) & PM8011_ATA_WANT_UNQUEUED) {
		WRITE_ONCE(target->want_unqueued_at, jiffies);
		/* Pairs with smp_rmb() in pm8011_claim_tag(). */
		smp_wmb();
	}
	atomic64_andnot(claim, &target->ata_busy);
}

static int pm8011_wait_claim_unqueued(struct pm8011_target_state *target)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PM8011_IDLE_WAIT_MS);
	int ret = 0;

	atomic64_add(PM8011_ATA_DRAIN_INC, &target->ata_busy);
	while (!pm8011_claim_unqueued_drain(target)) {
		if (time_after(jiffies, deadline)) {
			ret = -EBUSY;
			break;
		}
		msleep(PM8011_POLL_MS);
	}
	atomic64_sub(PM8011_ATA_DRAIN_INC, &target->ata_busy);
	return ret;
}

/* The part of pm8011_reset_begin() before pm8011_sync_queues() */
static void pm8011_take_handle(struct pm8011_target_state *target)
{
	atomic_inc(&target->resetting);
	/*
	 * Clear cached ITCT handle so an unrecovered/unplugged target can never alias another target later.
	 * Pairs with pm8011_get_handle(): who sees no handle sees the reset.
	 */
	smp_store_release(&target->handle, 0);
}

/*
 * The target is going to lose its commands; a rescan leaves it alone until pm8011_reset_end(). No command goes to the
 * controller with the old handle after the return.
 */
static void pm8011_reset_begin(struct pm8011_hba *hba, struct pm8011_target_state *target)
{
	pm8011_take_handle(target);
	pm8011_sync_queues(hba);
}

/*
 * With @is_returning the caller has not waited for the disk and leaves it to pm8011_link_work(). Otherwise a target
 * without a handle has not come back, and its commands fail from now on.
 */
static void pm8011_reset_end(struct pm8011_target_state *target, bool is_returning)
{
	/* 0 means no deadline. */
	unsigned long deadline = (jiffies + msecs_to_jiffies(PM8011_RETURN_WAIT_MS)) | 1;

	/* The command that wanted the disk for itself may be among the aborted ones. */
	atomic64_andnot(PM8011_ATA_WANT_UNQUEUED, &target->ata_busy);
	WRITE_ONCE(target->return_deadline, is_returning ? deadline : 0);
	atomic_inc(&target->resets);
	/* Who sees no reset in progress sees that one has ended, and the deadline and the handle it has left. */
	atomic_dec_return_release(&target->resetting);
}

/* Whether a target without a handle may get one soon. Every wait for it ends: a reset does, and the deadline comes. */
static bool pm8011_is_returning(const struct pm8011_hba *hba, const struct pm8011_target_state *target)
{
	unsigned long deadline;

	/* Pairs with pm8011_reset_end(). */
	if (atomic_read_acquire(&target->resetting))
		return true;
	deadline = READ_ONCE(target->return_deadline);
	return deadline && time_before(jiffies, deadline) && pm8011_is_live(hba);
}

/* Whether a disk has not been found yet after a reset, so that another look at the targets is due */
static bool pm8011_has_returning(const struct pm8011_hba *hba)
{
	unsigned int id;

	for (id = 0; id < PM8011_MAX_TARGETS; id++) {
		const struct pm8011_target_state *target = &hba->targets[id];

		if (target->kind != PM8011_TARGET_NONE && !pm8011_valid_handle(READ_ONCE(target->handle)) &&
		    pm8011_is_returning(hba, target))
			return true;
	}
	return false;
}

/* The handle for a command: 0, -ENOLINK while the disk is on its way back after a reset, -ENODEV when it is gone */
static int pm8011_get_handle(const struct pm8011_hba *hba, const struct pm8011_target_state *target, u16 *handle)
{
	/* Pairs with pm8011_reset_begin(), pm8011_remove_target() and pm8011_publish_handle(). */
	*handle = smp_load_acquire(&target->handle);
	if (pm8011_valid_handle(*handle))
		return 0;
	if (pm8011_is_returning(hba, target))
		return -ENOLINK;
	/* The reset may have ended, and the disk come back, since the first look. Pairs as above. */
	*handle = smp_load_acquire(&target->handle);
	return pm8011_valid_handle(*handle) ? 0 : -ENODEV;
}

/* Lets the commands go to the disk with the handle. The description of the disk is complete by now. */
static void pm8011_publish_handle(struct pm8011_target_state *target, u16 handle)
{
	/* Pairs with pm8011_get_handle(): who sees the handle sees the description of its disk. */
	smp_store_release(&target->handle, handle);
}

void pm8011_scsi_reset_begin(struct pm8011_hba *hba, u16 target_id)
{
	if (target_id < PM8011_MAX_TARGETS)
		pm8011_reset_begin(hba, &hba->targets[target_id]);
}

void pm8011_scsi_reset_begin_all(struct pm8011_hba *hba)
{
	unsigned int id;

	for (id = 0; id < PM8011_MAX_TARGETS; id++)
		pm8011_take_handle(&hba->targets[id]);
	pm8011_sync_queues(hba);
}

void pm8011_scsi_reset_end(struct pm8011_hba *hba, u16 target_id, bool is_returning)
{
	if (target_id < PM8011_MAX_TARGETS)
		pm8011_reset_end(&hba->targets[target_id], is_returning);
}

/* Runs IDENTIFY DEVICE against ITCT @handle with the buffers at @buf_dma and leaves the status to the caller */
static int pm8011_exec_identify(struct pm8011_hba *hba, struct pm8011_target_state *target, u16 handle,
				dma_addr_t buf_dma, struct pm8011_cqe *cqe)
{
	static const struct pm8011_stp_exec_cmd cmd = {
		/* A Register H2D FIS with the bit C and the command 0xec */
		.fis = { PM8011_FIS_REG_H2D, 0x80, 0xec },
		.protocol = PM8011_STP_PIO,
		.aux_len = cpu_to_le16(PM8011_FIS_SIZE),
	};
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_STP_EXEC),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
		.target_id = cpu_to_le16(handle),
		.data_len = cpu_to_le32(PM8011_ATA_IDENT_SIZE),
		.sgl_addr = cpu_to_le64(buf_dma + offsetof(struct pm8011_identify_dma, data)),
		.aux_addr = cpu_to_le64(buf_dma + offsetof(struct pm8011_identify_dma, aux)),
	};
	int ret;

	if (!pm8011_valid_handle(handle))
		return -ENOLINK;
	memcpy(sqe.cmd, &cmd, sizeof(cmd));
	if (target) {
		ret = pm8011_wait_claim_unqueued(target);
		if (ret)
			return ret;
		/* The claim lets only one caller be here at a time. */
		WRITE_ONCE(target->probing_handle, handle);
	}
	ret = pm8011_exec_disk_cqe(&hba->queues[0], &sqe, PM8011_IDENTIFY_TIMEOUT_MS, cqe);
	if (target) {
		WRITE_ONCE(target->probing_handle, 0);
		pm8011_release_claim(target, PM8011_ATA_UNQUEUED);
	}
	return ret;
}

/* Runs INQUIRY against ITCT @handle with the buffers at @buf_dma and leaves the status to the caller */
static int pm8011_exec_inquiry(struct pm8011_hba *hba, u16 handle, dma_addr_t buf_dma, struct pm8011_cqe *cqe)
{
	static const struct pm8011_ssp_exec_cmd cmd = {
		.cdb = { INQUIRY, 0, 0, 0, PM8011_INQUIRY_LEN, 0 },
		.task_attr = PM8011_TASK_SIMPLE,
		.aux_len = cpu_to_le16(PM8011_MAX_SENSE_SIZE),
		.cdb_len = 6,
	};
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_SSP_EXEC),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
		.target_id = cpu_to_le16(handle),
		.data_len = cpu_to_le32(PM8011_INQUIRY_LEN),
		.sgl_addr = cpu_to_le64(buf_dma + offsetof(struct pm8011_identify_dma, data)),
		.aux_addr = cpu_to_le64(buf_dma + offsetof(struct pm8011_identify_dma, aux)),
	};

	if (!pm8011_valid_handle(handle))
		return -ENOLINK;
	memcpy(sqe.cmd, &cmd, sizeof(cmd));
	return pm8011_exec_disk_cqe(&hba->queues[0], &sqe, PM8011_INQUIRY_TIMEOUT_MS, cqe);
}

/* Reads who the SATA disk is. GFP_NOIO: the error handling needs it while the writes of the system wait for the disk. */
static int pm8011_identify_disk(struct pm8011_hba *hba, struct pm8011_target_state *target, unsigned int id, u16 handle,
				struct pm8011_ata_ident *ident)
{
	struct device *dev = &hba->pdev->dev;
	struct pm8011_identify_dma *buf;
	struct pm8011_cqe cqe;
	dma_addr_t buf_dma;
	int ret;

	buf = dma_alloc_coherent(dev, sizeof(*buf), &buf_dma, GFP_NOIO);
	if (!buf)
		return -ENOMEM;
	ret = pm8011_exec_identify(hba, target, handle, buf_dma, &cqe);
	if (!ret)
		ret = pm8011_check_cqe(&hba->queues[0], PM8011_OP_STP_EXEC, &cqe);
	if (ret)
		goto free;
	if (cqe.residual || !pm8011_ata_ident_parse(ident, buf->data)) {
		dev_err(dev, "target %u (handle %u): the device is not a disk the driver supports\n", id, handle);
		ret = -ENODEV;
	}
free:
	dma_free_coherent(dev, sizeof(*buf), buf, buf_dma);
	return ret;
}

/*
 * Probes a SAS target with INQUIRY before adding it to SCSI.
 * Returns -EAGAIN when the target has not answered this time (e.g. drive still spinning up, or a command that hung until
 * the target was reset), and -ECANCELED when the controller is being reset or has stopped.
 */
static int pm8011_probe_sas_disk(struct pm8011_hba *hba, unsigned int id, u16 handle, u64 sas_addr)
{
	struct device *dev = &hba->pdev->dev;
	struct pm8011_identify_dma *buf;
	struct pm8011_cqe cqe;
	dma_addr_t buf_dma;
	u16 code;
	int ret;

	buf = dma_alloc_coherent(dev, sizeof(*buf), &buf_dma, GFP_NOIO);
	if (!buf)
		return -ENOMEM;
	ret = pm8011_exec_inquiry(hba, handle, buf_dma, &cqe);
	/* A missing handle leaves @cqe as it was; its status counts only without an error. */
	code = ret ? PM8011_SC_OK : pm8011_cqe_status(le16_to_cpu(cqe.status));
	switch (pm8011_classify_probe(ret, code, pm8011_is_live(hba))) {
	case PM8011_PROBE_ANSWERED:
		break;
	case PM8011_PROBE_RETRY:
		ret = -EAGAIN;
		goto free;
	case PM8011_PROBE_STOPPED:
		ret = -ECANCELED;
		goto free;
	case PM8011_PROBE_FAILED:
		if (!ret)
			ret = pm8011_check_cqe(&hba->queues[0], PM8011_OP_SSP_EXEC, &cqe);
		goto free;
	}
	if (code == PM8011_SC_OK &&
	    PM8011_INQUIRY_LEN - min_t(u32, le32_to_cpu(cqe.residual), PM8011_INQUIRY_LEN) >= 32) {
		dev_info(dev, "target %u (handle %u): SAS device %016llx (%.8s %.16s)\n", id, handle, sas_addr,
			 &buf->data[8], &buf->data[16]);
	} else {
		dev_info(dev, "target %u (handle %u): SAS device %016llx\n", id, handle, sas_addr);
	}
free:
	dma_free_coherent(dev, sizeof(*buf), buf, buf_dma);
	return ret;
}

/* The place and the address by which the probes of a disk that is no target yet are counted */
struct pm8011_probe_id {
	u64 sas_addr;
	u8 phy_id;
	bool behind_expander;
};

/* How many probes of the disk in a row have had no answer. Another disk in the slot starts from 0. */
static u8 pm8011_probe_tries(struct pm8011_target_state *target, const struct pm8011_probe_id *probe)
{
	if (target->sas_addr != probe->sas_addr || target->behind_expander != probe->behind_expander ||
	    target->expander_phy_id != probe->phy_id)
		WRITE_ONCE(target->probe_retries, 0);
	return READ_ONCE(target->probe_retries);
}

/* Counts a probe without an answer. Returns -EAGAIN when another one is due, and -ETIMEDOUT after the last one. */
static int pm8011_count_probe(struct pm8011_hba *hba, unsigned int id, u16 handle, const char *kind,
			      const struct pm8011_probe_id *probe)
{
	struct pm8011_target_state *target = &hba->targets[id];
	u8 tries = pm8011_probe_tries(target, probe) + 1;
	struct device *dev = &hba->pdev->dev;

	WRITE_ONCE(target->probe_retries, tries);
	target->behind_expander = probe->behind_expander;
	target->expander_phy_id = probe->phy_id;
	target->sas_addr = probe->sas_addr;
	if (tries < PM8011_PROBE_RETRIES) {
		dev_info(dev, "target %u (handle %u): %s device %016llx busy/not ready, will retry (%u/%u)\n", id, handle,
			 kind, probe->sas_addr, tries, PM8011_PROBE_RETRIES);
		return -EAGAIN;
	}
	dev_warn(dev, "target %u (handle %u): %s device %016llx did not respond after %u attempts\n", id, handle, kind,
		 probe->sas_addr, tries);
	return -ETIMEDOUT;
}

/*
 * Reads who the SATA disk of a new target is. Returns -EAGAIN when it has not answered this time and has tries left,
 * and -ETIMEDOUT when it has none.
 */
static int pm8011_probe_sata_disk(struct pm8011_hba *hba, unsigned int id, u16 handle,
				  const struct pm8011_probe_id *probe)
{
	struct pm8011_target_state *target = &hba->targets[id];
	int ret;

	if (pm8011_probe_tries(target, probe) >= PM8011_PROBE_RETRIES)
		return -ETIMEDOUT;
	ret = pm8011_identify_disk(hba, target, id, handle, &target->ident);
	/* A controller that has stopped tells nothing of the disk. */
	if (pm8011_is_transient_probe_err(ret) && pm8011_is_live(hba))
		return pm8011_count_probe(hba, id, handle, "SATA", probe);
	WRITE_ONCE(target->probe_retries, 0);
	return ret;
}

/*
 * Legacy v1.0-1.2 path: makes a target of the disk on a direct PHY that has none.
 * Returns -EAGAIN when a SATA disk did not answer the probe and still has retries remaining.
 */
static int pm8011_attach_phy(struct pm8011_hba *hba, unsigned int id, const struct pm8011_phy_info_entry *entry)
{
	const struct pm8011_probe_id probe = {
		.sas_addr = le64_to_cpu(entry->attached_sas_addr),
		.phy_id = (u8)id,
	};
	enum pm8011_target_kind kind = pm8011_phy_kind(hba, entry);
	struct pm8011_target_state *target = &hba->targets[id];
	u16 handle = le16_to_cpu(entry->itct_handle);
	struct device *dev = &hba->pdev->dev;
	u8 flags = PM8011_TARGET_FLAG_DIRECT_ATTACH;
	int ret;

	if (entry->link_state == PM8011_LINK_UP && entry->protocol == PM8011_PHY_PROTO_SAS_EXPANDER)
		dev_warn(dev, "PHY %u: expanders require firmware with CAP_EXPANDER\n", id);

	if (kind == PM8011_TARGET_NONE || !pm8011_valid_handle(handle)) {
		/* The next disk on the PHY has all its tries. */
		WRITE_ONCE(target->probe_retries, 0);
		return 0;
	}

	memset(&target->ident, 0, sizeof(target->ident));
	switch (kind) {
	case PM8011_TARGET_NONE:
		return 0;
	case PM8011_TARGET_SATA:
		ret = pm8011_probe_sata_disk(hba, id, handle, &probe);
		if (ret)
			return ret;
		if (le16_to_cpu(entry->flags) & PM8011_PHY_NCQ_CAPABLE)
			flags |= PM8011_TARGET_FLAG_NCQ_CAPABLE;
		if (!pm8011_has_cap(hba, PM8011_CAP_NCQ) || !(flags & PM8011_TARGET_FLAG_NCQ_CAPABLE))
			pm8011_ata_ident_disable_ncq(&target->ident);
		dev_info(dev, "PHY %u: SATA disk %s, serial number %s, queue depth %u\n", id, target->ident.model,
			 target->ident.serial, target->ident.queue_depth);
		break;
	case PM8011_TARGET_SAS:
		dev_info(dev, "PHY %u: SAS device %016llx\n", id, le64_to_cpu(entry->attached_sas_addr));
		break;
	}

	target->in_use = true;
	target->behind_expander = false;
	target->port_id = entry->port_id;
	target->parent_phy_mask = entry->port_phy_mask ? entry->port_phy_mask : (u8)BIT(id);
	target->expander_phy_id = (u8)id;
	target->link_rate = entry->link_rate;
	target->flags = flags;
	target->parent_handle = PM8011_NO_HANDLE;
	target->sas_addr = probe.sas_addr;
	target->parent_sas_addr = 0;
	atomic64_andnot(PM8011_ATA_WANT_UNQUEUED, &target->ata_busy);
	pm8011_publish_handle(target, handle);
	/* Pairs with pm8011_queuecommand(). */
	smp_store_release(&target->kind, kind);
	return 0;
}

/*
 * Protocol v1.3 path: attaches a direct or expander-behind target from TARGET_LIST.
 * Returns -EAGAIN when the target did not answer the probe and still has retries remaining.
 */
static int pm8011_attach_target_entry(struct pm8011_hba *hba, unsigned int id,
				      const struct pm8011_target_entry *entry)
{
	enum pm8011_target_kind kind = pm8011_proto_to_kind(hba, entry->protocol);
	struct pm8011_target_state *target = &hba->targets[id];
	u16 handle = le16_to_cpu(entry->itct_handle);
	u64 sas_addr = le64_to_cpu(entry->sas_addr);
	bool behind_expander = (entry->flags & PM8011_TARGET_FLAG_BEHIND_EXPANDER) != 0;
	const struct pm8011_probe_id probe = {
		.sas_addr = sas_addr,
		.phy_id = entry->expander_phy_id,
		.behind_expander = behind_expander,
	};
	struct device *dev = &hba->pdev->dev;
	int ret;

	if (kind == PM8011_TARGET_NONE || !pm8011_valid_handle(handle))
		return 0;
	/* Another disk has another handle. */
	if (READ_ONCE(target->add_failures) >= PM8011_PROBE_RETRIES && target->refused_handle == handle)
		return -ENODEV;

	memset(&target->ident, 0, sizeof(target->ident));
	switch (kind) {
	case PM8011_TARGET_NONE:
		return 0;
	case PM8011_TARGET_SATA:
		ret = pm8011_probe_sata_disk(hba, id, handle, &probe);
		if (ret)
			return ret;
		if (!pm8011_has_cap(hba, PM8011_CAP_NCQ) || !(entry->flags & PM8011_TARGET_FLAG_NCQ_CAPABLE))
			pm8011_ata_ident_disable_ncq(&target->ident);
		if (behind_expander)
			dev_info(dev,
				 "target %u (handle %u, exp %016llx phy %u): SATA/STP disk %s, serial %s, qd %u\n",
				 id, handle, le64_to_cpu(entry->parent_sas_addr), entry->expander_phy_id,
				 target->ident.model, target->ident.serial, target->ident.queue_depth);
		else
			dev_info(dev, "target %u (handle %u, PHY %u): SATA disk %s, serial %s, qd %u\n", id, handle,
				 entry->expander_phy_id, target->ident.model, target->ident.serial,
				 target->ident.queue_depth);
		break;
	case PM8011_TARGET_SAS:
		if (pm8011_probe_tries(target, &probe) >= PM8011_PROBE_RETRIES)
			return -ETIMEDOUT;
		ret = pm8011_probe_sas_disk(hba, id, handle, sas_addr);
		if (ret == -EAGAIN)
			return pm8011_count_probe(hba, id, handle, "SAS", &probe);
		if (ret) {
			WRITE_ONCE(target->probe_retries, 0);
			return ret;
		}
		break;
	}

	WRITE_ONCE(target->probe_retries, 0);
	target->in_use = true;
	target->behind_expander = behind_expander;
	target->port_id = entry->port_id;
	target->parent_phy_mask = entry->parent_phy_mask;
	target->expander_phy_id = entry->expander_phy_id;
	target->link_rate = entry->link_rate;
	target->flags = entry->flags;
	target->parent_handle = le16_to_cpu(entry->parent_handle);
	target->sas_addr = sas_addr;
	target->parent_sas_addr = le64_to_cpu(entry->parent_sas_addr);
	atomic64_andnot(PM8011_ATA_WANT_UNQUEUED, &target->ata_busy);
	pm8011_publish_handle(target, handle);
	/* Pairs with pm8011_queuecommand(). */
	smp_store_release(&target->kind, kind);
	return 0;
}

static void pm8011_update_target_meta(struct pm8011_target_state *target, const struct pm8011_target_entry *entry)
{
	target->port_id = entry->port_id;
	target->parent_phy_mask = entry->parent_phy_mask;
	target->expander_phy_id = entry->expander_phy_id;
	target->link_rate = entry->link_rate;
	target->flags = entry->flags;
	target->parent_handle = le16_to_cpu(entry->parent_handle);
	target->parent_sas_addr = le64_to_cpu(entry->parent_sas_addr);
}

/*
 * Whether the SATA disk with the handle is that of the target; then the target gets its setting of the cache. Returns 1
 * for the same disk, 0 for another one, and a negative error when it could not be checked.
 */
static int pm8011_is_same_sata_disk(struct pm8011_hba *hba, unsigned int id, u16 handle)
{
	struct pm8011_target_state *target = &hba->targets[id];
	struct pm8011_ata_ident *ident;
	int ret;

	ident = kmalloc(sizeof(*ident), GFP_NOIO);
	if (!ident)
		return -ENOMEM;
	ret = pm8011_identify_disk(hba, target, id, handle, ident);
	if (!ret)
		ret = !strcmp(ident->serial, target->ident.serial) && !strcmp(ident->model, target->ident.model) &&
		      ident->sectors == target->ident.sectors;
	else if (!pm8011_is_transient_probe_err(ret) && pm8011_is_live(hba))
		ret = 0;	/* the disk itself does not answer as it did */
	/* A reset may bring the disk back with its own setting of the cache. */
	if (ret > 0)
		pm8011_ata_ident_set_write_cache(&target->ident, ident->write_cache);
	kfree(ident);
	return ret;
}

/*
 * Legacy PHY_INFO identity check: whether the PHY still has the disk of its target; then the target gets the new
 * handle. Returns 1 for the same disk, 0 for another one or none, and a negative error when it could not be checked.
 */
static int pm8011_is_same_phy_disk(struct pm8011_hba *hba, unsigned int id, const struct pm8011_phy_info_entry *entry)
{
	struct pm8011_target_state *target = &hba->targets[id];
	u16 handle = le16_to_cpu(entry->itct_handle);
	int ret;

	if (target->kind == PM8011_TARGET_NONE || pm8011_phy_kind(hba, entry) != target->kind ||
	    !pm8011_valid_handle(handle))
		return 0;
	if (target->kind == PM8011_TARGET_SAS)
		ret = le64_to_cpu(entry->attached_sas_addr) == target->sas_addr;
	else
		ret = pm8011_is_same_sata_disk(hba, id, handle);
	if (ret > 0) {
		target->link_rate = entry->link_rate;
		target->port_id = entry->port_id;
		target->parent_phy_mask = entry->port_phy_mask ? entry->port_phy_mask : (u8)BIT(id);
		pm8011_publish_handle(target, handle);
	}
	return ret;
}

/*
 * Protocol v1.3 TARGET_LIST identity check: verifies whether @entry describes the same disk as hba->targets[id]
 * and updates its handle on match. Returns 1 for same disk, 0 for different/absent, < 0 on transient error.
 */
static int pm8011_is_same_target(struct pm8011_hba *hba, unsigned int id, const struct pm8011_target_entry *entry)
{
	struct pm8011_target_state *target = &hba->targets[id];
	enum pm8011_target_kind kind = pm8011_proto_to_kind(hba, entry->protocol);
	bool behind_expander = (entry->flags & PM8011_TARGET_FLAG_BEHIND_EXPANDER) != 0;
	u16 handle = le16_to_cpu(entry->itct_handle);
	u64 sas_addr = le64_to_cpu(entry->sas_addr);
	int ret;

	if (!target->in_use || target->kind == PM8011_TARGET_NONE || kind != target->kind ||
	    target->behind_expander != behind_expander || !pm8011_valid_handle(handle))
		return 0;

	if (target->kind == PM8011_TARGET_SAS) {
		ret = sas_addr && sas_addr == target->sas_addr;
	} else {
		if (behind_expander && target->sas_addr && sas_addr != target->sas_addr)
			return 0;
		ret = pm8011_is_same_sata_disk(hba, id, handle);
	}
	if (ret > 0) {
		pm8011_update_target_meta(target, entry);
		pm8011_publish_handle(target, handle);
	}
	return ret;
}

/* Finds the TARGET_LIST entry matching hba->targets[@id], if present. */
static bool pm8011_find_entry_for_target(const struct pm8011_target_state *target, unsigned int id, const u8 *buf,
					 u16 count, struct pm8011_target_entry *out)
{
	u16 i;

	for (i = 0; i < count; i++) {
		struct pm8011_target_entry entry;
		bool behind;

		memcpy(&entry, buf + sizeof(struct pm8011_target_list_header) + i * sizeof(entry), sizeof(entry));
		behind = (entry.flags & PM8011_TARGET_FLAG_BEHIND_EXPANDER) != 0;
		if (behind != target->behind_expander)
			continue;
		if (!behind) {
			if (entry.expander_phy_id == id) {
				*out = entry;
				return true;
			}
		} else if (target->sas_addr) {
			if (le64_to_cpu(entry.sas_addr) == target->sas_addr) {
				*out = entry;
				return true;
			}
		} else if (le64_to_cpu(entry.parent_sas_addr) == target->parent_sas_addr &&
			   entry.expander_phy_id == target->expander_phy_id) {
			*out = entry;
			return true;
		}
	}
	return false;
}

/*
 * Waits until the targets in @mask are back, all within PM8011_LINK_WAIT_MS.
 * Updates @mask in place to the subset of targets that did not return; returns true if any are missing.
 */
static bool pm8011_wait_disks_target_list(struct pm8011_hba *hba, unsigned long *mask)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PM8011_LINK_WAIT_MS);
	DECLARE_BITMAP(lost, PM8011_MAX_TARGETS);
	size_t buf_len = pm8011_target_list_len(hba);
	u8 *buf;

	bitmap_zero(lost, PM8011_MAX_TARGETS);
	buf = kmalloc(buf_len, GFP_NOIO);
	if (!buf)
		return !bitmap_empty(mask, PM8011_MAX_TARGETS);

	while (!bitmap_empty(mask, PM8011_MAX_TARGETS)) {
		struct pm8011_target_list_header hdr;
		unsigned int id;
		u16 count = 0;
		int err;

		err = pm8011_read_target_list(hba, buf, buf_len, &hdr, &count);
		if (err) {
			if (!pm8011_is_live(hba) || time_after(jiffies, deadline))
				break;
			msleep(PM8011_LINK_POLL_MS);
			continue;
		}
		for_each_set_bit(id, mask, PM8011_MAX_TARGETS) {
			struct pm8011_target_entry entry;
			int same;

			if (!pm8011_find_entry_for_target(&hba->targets[id], id, buf, count, &entry))
				continue;
			if (pm8011_proto_to_kind(hba, entry.protocol) != hba->targets[id].kind)
				continue;
			same = pm8011_is_same_target(hba, id, &entry);
			if (same < 0)
				continue;
			if (!same)
				__set_bit(id, lost);
			__clear_bit(id, mask);
		}
		if (bitmap_empty(mask, PM8011_MAX_TARGETS) || time_after(jiffies, deadline))
			break;
		msleep(PM8011_LINK_POLL_MS);
	}
	kfree(buf);
	bitmap_or(mask, mask, lost, PM8011_MAX_TARGETS);
	return !bitmap_empty(mask, PM8011_MAX_TARGETS);
}

static bool pm8011_wait_disks_phy_info(struct pm8011_hba *hba, unsigned long *mask)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PM8011_LINK_WAIT_MS);
	DECLARE_BITMAP(lost, PM8011_MAX_TARGETS);
	struct pm8011_phy_info_table *table;
	unsigned int id;

	bitmap_zero(lost, PM8011_MAX_TARGETS);
	table = kmalloc(sizeof(*table), GFP_NOIO);
	if (!table)
		return !bitmap_empty(mask, PM8011_MAX_TARGETS);
	while (!bitmap_empty(mask, PM8011_MAX_PHYS)) {
		int err = pm8011_read_phy_info(hba, table);

		if (err) {
			if (!pm8011_is_live(hba) || time_after(jiffies, deadline))
				break;
			msleep(PM8011_LINK_POLL_MS);
			continue;
		}
		for_each_set_bit(id, mask, PM8011_MAX_PHYS) {
			int same;

			if (pm8011_phy_kind(hba, &table->entries[id]) != hba->targets[id].kind)
				continue;
			same = pm8011_is_same_phy_disk(hba, id, &table->entries[id]);
			if (same < 0)
				continue;
			if (!same)
				__set_bit(id, lost);
			__clear_bit(id, mask);
		}
		if (bitmap_empty(mask, PM8011_MAX_PHYS) || time_after(jiffies, deadline))
			break;
		msleep(PM8011_LINK_POLL_MS);
	}
	kfree(table);
	bitmap_or(mask, mask, lost, PM8011_MAX_TARGETS);
	return !bitmap_empty(mask, PM8011_MAX_TARGETS);
}

static bool pm8011_wait_disks(struct pm8011_hba *hba, unsigned long *mask)
{
	if (pm8011_has_expander(hba))
		return pm8011_wait_disks_target_list(hba, mask);
	return pm8011_wait_disks_phy_info(hba, mask);
}

/* SCSI commands */

static enum pm8011_satl_dir pm8011_cmd_dir(struct scsi_cmnd *scmd)
{
	if (!scsi_bufflen(scmd))
		return PM8011_SATL_DIR_NONE;
	switch (scmd->sc_data_direction) {
	case DMA_TO_DEVICE:
		return PM8011_SATL_DIR_TO_DEVICE;
	case DMA_FROM_DEVICE:
		return PM8011_SATL_DIR_FROM_DEVICE;
	default:
		return PM8011_SATL_DIR_NONE;
	}
}

static u16 pm8011_sqe_dir(enum pm8011_satl_dir dir)
{
	switch (dir) {
	case PM8011_SATL_DIR_TO_DEVICE:
		return PM8011_SQE_DIR_TO_DEVICE;
	case PM8011_SATL_DIR_FROM_DEVICE:
		return PM8011_SQE_DIR_FROM_DEVICE;
	case PM8011_SATL_DIR_NONE:
		break;
	}
	return PM8011_SQE_DIR_NONE;
}

/* Return type of scsi_host_template.queuecommand: int on Linux < 6.19, enum scsi_qc_status on >= 6.19 / 7.0. */
typedef typeof(((struct scsi_host_template *)0)->queuecommand(NULL, NULL)) pm8011_qc_ret_t;

/* Completes a command the controller has not got. The return value is that of queuecommand. */
static pm8011_qc_ret_t pm8011_finish_host(struct scsi_cmnd *scmd, enum scsi_host_status status)
{
	scsi_set_resid(scmd, scsi_bufflen(scmd));
	scmd->result = status << 16;
	scsi_done(scmd);
	return 0;
}

static void pm8011_set_reply(struct scsi_cmnd *scmd, const struct pm8011_satl_reply *reply)
{
	scmd->result = reply->status;
	if (reply->sense_len) {
		memset(scmd->sense_buffer, 0, SCSI_SENSE_BUFFERSIZE);
		memcpy(scmd->sense_buffer, reply->sense,
		       min_t(size_t, reply->sense_len, min_t(size_t, sizeof(reply->sense), SCSI_SENSE_BUFFERSIZE)));
	}
}

static pm8011_qc_ret_t pm8011_finish_reply(struct scsi_cmnd *scmd, const struct pm8011_satl_reply *reply, u32 data_len)
{
	scsi_set_resid(scmd, scsi_bufflen(scmd) - data_len);
	pm8011_set_reply(scmd, reply);
	scsi_done(scmd);
	return 0;
}

/* The answer takes much of the stack, which the path of reads and writes should not pay for. */
static noinline_for_stack pm8011_qc_ret_t pm8011_emulate(struct scsi_cmnd *scmd,
							 const struct pm8011_ata_ident *ident,
							 const struct pm8011_satl_request *req)
{
	struct pm8011_satl_reply reply;
	u8 resp[PM8011_SATL_RESP_SIZE];
	u32 len;

	len = min_t(u32, pm8011_satl_emulate(ident, req, resp, &reply), scsi_bufflen(scmd));
	if (len)
		len = scsi_sg_copy_from_buffer(scmd, resp, len);
	return pm8011_finish_reply(scmd, &reply, len);
}

static void pm8011_unmap_data(struct scsi_cmnd *scmd)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);

	if (priv->scsi_mapped)
		scsi_dma_unmap(scmd);
	priv->scsi_mapped = false;
}

/* Maps the buffer and describes its first priv->data_len bytes to the controller */
static int pm8011_map_data(struct pm8011_hba *hba, struct scsi_cmnd *scmd, struct pm8011_cmd_slot *slot,
			   struct pm8011_sqe *sqe)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	unsigned int max_sgl = scmd->device->host->sg_tablesize;
	u32 left = priv->data_len;
	struct scatterlist *sg;
	int count, i;

	if (left > le32_to_cpu(hba->table.max_transfer_bytes))
		return -EINVAL;
	count = scsi_dma_map(scmd);
	if (count < 0)
		return -ENOMEM;
	if (count == 0)
		return -EINVAL;
	priv->scsi_mapped = true;
	/* The block layer keeps to sg_tablesize, and the IOMMU to the limit of a segment; the list has no room for more. */
	if (count > (int)max_sgl || count > PM8011_MAX_SGL_ENTRIES)
		goto unmap;

	/* Single-segment transfer: use direct buffer address and avoid an indirect SGL BDMA read per I/O. */
	if (count == 1) {
		sg = scsi_sglist(scmd);
		if (sg_dma_len(sg) < left || left > PM8011_SGL_MAX_LEN)
			goto unmap;
		sqe->sgl_count = 0;
		sqe->data_len = cpu_to_le32(priv->data_len);
		sqe->sgl_addr = cpu_to_le64(sg_dma_address(sg));
		return 0;
	}

	scsi_for_each_sg(scmd, sg, count, i) {
		struct pm8011_sgl_entry *entry = &slot->dma->sgl[i];
		u32 len = min_t(u32, sg_dma_len(sg), left);

		if (!len || len > PM8011_SGL_MAX_LEN)
			goto unmap;
		left -= len;
		entry->addr_lo = cpu_to_le32(lower_32_bits(sg_dma_address(sg)));
		entry->addr_hi = cpu_to_le32(upper_32_bits(sg_dma_address(sg)));
		entry->len = cpu_to_le32(len);
		entry->flags = cpu_to_le32(left ? 0 : PM8011_SGL_LAST);
		if (!left)
			break;
	}
	if (left)
		goto unmap;

	sqe->flags |= cpu_to_le16(PM8011_SQE_SGL_INDIRECT);
	sqe->sgl_count = cpu_to_le16(i + 1);
	sqe->data_len = cpu_to_le32(priv->data_len);
	sqe->sgl_addr = cpu_to_le64(slot->dma_addr + offsetof(struct pm8011_slot_dma, sgl));
	return 0;

unmap:
	pm8011_unmap_data(scmd);
	return -EINVAL;
}

/*
 * Sends a command to the controller. After success another CPU may have completed it already, and the slot may have
 * another command, so the caller must touch neither. After an error the caller has the slot and the claim back.
 */
static int pm8011_send(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, struct scsi_cmnd *scmd,
		       struct pm8011_sqe *sqe)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	struct pm8011_target_state *target = priv->target;
	u16 handle;
	int ret;

	/* Before the handle is read: a reset that takes the handle away then waits for this command as well. */
	atomic_inc(&target->inflight);
	/*
	 * Address the disk by its ITCT handle (8..255), never by bare PHY or SCSI target number: if a drive is
	 * swapped before a rescan, the firmware rejects the stale handle with LINK_DOWN instead of writing to the
	 * wrong disk.
	 */
	ret = pm8011_get_handle(q->hba, target, &handle);
	if (ret)
		goto uncount;
	if (priv->data_len) {
		ret = pm8011_map_data(q->hba, scmd, slot, sqe);
		if (ret)
			goto uncount;
	}
	sqe->target_id = cpu_to_le16(handle);
	sqe->aux_addr = cpu_to_le64(slot->dma_addr + offsetof(struct pm8011_slot_dma, aux));

	slot->scmd = scmd;
	priv->slot = slot;
	priv->tag = slot->tag;
	ret = pm8011_slot_issue_target(q, slot, sqe, target);
	if (!ret)
		return 0;

	priv->slot = NULL;
	slot->scmd = NULL;
	pm8011_unmap_data(scmd);
uncount:
	atomic_dec(&target->inflight);
	return ret;
}

/* Turns the error of pm8011_send() into the return value of queuecommand */
static pm8011_qc_ret_t pm8011_refuse(struct scsi_cmnd *scmd, int error)
{
	switch (error) {
	case -ENODEV:
		return pm8011_finish_host(scmd, DID_NO_CONNECT);
	case -ENOLINK:
		/* Only this disk waits after a reset; the others go on. */
		return SCSI_MLQUEUE_TARGET_BUSY;
	case -EINVAL:
		return pm8011_finish_host(scmd, DID_ERROR);
	default:
		/* No slot, no space in the IOMMU or a reset of the controller: later. */
		return SCSI_MLQUEUE_HOST_BUSY;
	}
}

static pm8011_qc_ret_t pm8011_queue_sas(struct pm8011_queue *q, struct scsi_cmnd *scmd)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	struct pm8011_ssp_exec_cmd cmd = {
		.task_attr = PM8011_TASK_SIMPLE,
		.aux_len = cpu_to_le16(PM8011_MAX_SENSE_SIZE),
		.cdb_len = scmd->cmd_len,
	};
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_SSP_EXEC),
		.flags = cpu_to_le16(pm8011_sqe_dir(pm8011_cmd_dir(scmd))),
	};
	struct pm8011_cmd_slot *slot;
	struct scsi_lun lun;
	int ret;

	/* The host has max_cmd_len, so this is only for a caller that goes past it. */
	if (!scmd->cmd_len || scmd->cmd_len > sizeof(cmd.cdb))
		return pm8011_finish_host(scmd, DID_ERROR);
	int_to_scsilun(scmd->device->lun, &lun);
	memcpy(cmd.lun, &lun, sizeof(cmd.lun));
	memcpy(cmd.cdb, scmd->cmnd, scmd->cmd_len);
	memcpy(sqe.cmd, &cmd, sizeof(cmd));

	slot = pm8011_slot_get(q);
	if (!slot)
		return SCSI_MLQUEUE_HOST_BUSY;
	priv->data_len = scsi_bufflen(scmd);
	ret = pm8011_send(q, slot, scmd, &sqe);
	if (!ret)
		return 0;
	pm8011_slot_put(q, slot);
	return pm8011_refuse(scmd, ret);
}

static int pm8011_send_sata(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, struct scsi_cmnd *scmd)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	const struct pm8011_satl_task *task = &priv->task;
	bool queued = task->protocol == PM8011_STP_NCQ;
	struct pm8011_stp_exec_cmd cmd = {
		.protocol = task->protocol,
		.ncq_tag = task->ncq_tag,
		.aux_len = cpu_to_le16(PM8011_FIS_SIZE),
	};
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_STP_EXEC),
		.flags = cpu_to_le16(pm8011_sqe_dir(task->dir) | (queued ? PM8011_SQE_NCQ : 0)),
	};

	/* A queued command has no D2H FIS of its own, and the firmware refuses it with RETURN_D2H_ALWAYS. */
	if (queued)
		cmd.stp_flags = cpu_to_le32(PM8011_STP_READ_LOG_RECOVERY);
	else if (task->ck_cond)
		cmd.stp_flags = cpu_to_le32(PM8011_STP_RETURN_D2H_ALWAYS);
	memcpy(cmd.fis, task->fis, sizeof(cmd.fis));
	memcpy(sqe.cmd, &cmd, sizeof(cmd));
	if (task->use_dsm_buf) {
		/* The data is in the slot already, and the buffer of the command stays out of it. */
		sqe.data_len = cpu_to_le32(task->data_len);
		sqe.sgl_addr = cpu_to_le64(slot->dma_addr + offsetof(struct pm8011_slot_dma, dsm));
	} else {
		priv->data_len = task->data_len;
	}
	return pm8011_send(q, slot, scmd, &sqe);
}

/* Translates a command and sends it. When it is not sent, the slot is put before the command is completed. */
static pm8011_qc_ret_t pm8011_queue_sata(struct pm8011_queue *q, struct scsi_cmnd *scmd)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	struct pm8011_target_state *target = priv->target;
	struct pm8011_satl_request req = {
		.cdb = scmd->cmnd,
		.cdb_len = scmd->cmd_len,
		.buf_len = scsi_bufflen(scmd),
		.dir = pm8011_cmd_dir(scmd),
		.ncq_tag = PM8011_SATL_NO_TAG,
	};
	struct pm8011_satl_reply reply;
	bool has_param_list = pm8011_satl_has_param_list(scmd->cmnd[0]);
	enum pm8011_satl_action action;
	struct pm8011_cmd_slot *slot;
	u8 *param = NULL;
	u64 claim = 0;
	int ret;

	if (scmd->device->lun)
		return pm8011_finish_host(scmd, DID_BAD_TARGET);
	slot = pm8011_slot_get(q);
	if (!slot)
		return SCSI_MLQUEUE_HOST_BUSY;
	if (pm8011_satl_is_queueable(&target->ident, scmd->cmnd[0])) {
		claim = pm8011_claim_tag(target);
		if (!claim) {
			pm8011_slot_put(q, slot);
			return SCSI_MLQUEUE_DEVICE_BUSY;
		}
		req.ncq_tag = __ffs64(claim);
	}
	if (has_param_list && req.dir == PM8011_SATL_DIR_TO_DEVICE) {
		param = kmalloc(PM8011_SATL_PARAM_SIZE, GFP_ATOMIC);
		if (!param) {
			pm8011_release_claim(target, claim);
			pm8011_slot_put(q, slot);
			return SCSI_MLQUEUE_HOST_BUSY;
		}
		req.param_data = param;
		req.param_len = scsi_sg_copy_to_buffer(scmd, param, PM8011_SATL_PARAM_SIZE);
	}
	req.dsm_out = slot->dma->dsm;

	action = pm8011_satl_translate_cdb(&target->ident, &req, &priv->task, &reply);
	kfree(param);
	if (action != PM8011_SATL_SEND) {
		pm8011_release_claim(target, claim);
		pm8011_slot_put(q, slot);
		if (action == PM8011_SATL_EMULATE)
			return pm8011_emulate(scmd, &target->ident, &req);
		/* An accepted parameter list is read whole. */
		return pm8011_finish_reply(scmd, &reply,
					   has_param_list && reply.status == SAM_STAT_GOOD ? scsi_bufflen(scmd) : 0);
	}
	if (!claim) {
		claim = pm8011_claim_unqueued(target);
		if (!claim) {
			WRITE_ONCE(target->want_unqueued_at, jiffies);
			/* Pairs with smp_rmb() in pm8011_claim_tag(). */
			smp_wmb();
			atomic64_or(PM8011_ATA_WANT_UNQUEUED, &target->ata_busy);
			/* Re-check in case the last in-flight command finished before WANT_UNQUEUED was set. */
			claim = pm8011_claim_unqueued(target);
			if (!claim) {
				pm8011_slot_put(q, slot);
				return SCSI_MLQUEUE_DEVICE_BUSY;
			}
		}
	}

	priv->ata_claim = claim;
	ret = pm8011_send_sata(q, slot, scmd);
	if (!ret)
		return 0;
	pm8011_release_claim(target, claim);
	pm8011_slot_put(q, slot);
	return pm8011_refuse(scmd, ret);
}

static pm8011_qc_ret_t pm8011_queuecommand(struct Scsi_Host *shost, struct scsi_cmnd *scmd)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	struct pm8011_hba *hba = pm8011_shost_hba(shost);
	u16 hwq = blk_mq_unique_tag_to_hwq(blk_mq_unique_tag(scsi_cmd_to_rq(scmd)));
	struct pm8011_target_state *target;

	priv->slot = NULL;
	priv->ata_claim = 0;
	priv->data_len = 0;
	priv->is_sata = false;
	priv->scsi_mapped = false;
	if (scmd_id(scmd) >= PM8011_MAX_TARGETS || hwq >= hba->num_queues)
		return pm8011_finish_host(scmd, DID_BAD_TARGET);
	/* No disk command has two buffers; pm8011_cmd_dir() would send it as one without data. */
	if (scmd->sc_data_direction == DMA_BIDIRECTIONAL)
		return pm8011_finish_host(scmd, DID_ERROR);
	target = &hba->targets[scmd_id(scmd)];
	priv->target = target;

	/* Pairs with pm8011_attach_*(): the description of the disk is read after its kind. */
	switch (smp_load_acquire(&target->kind)) {
	case PM8011_TARGET_SATA:
		priv->is_sata = true;
		return pm8011_queue_sata(&hba->queues[hwq], scmd);
	case PM8011_TARGET_SAS:
		return pm8011_queue_sas(&hba->queues[hwq], scmd);
	case PM8011_TARGET_NONE:
		break;
	}
	return pm8011_finish_host(scmd, DID_NO_CONNECT);
}

/* What SCSI does about a command the disk has not answered */
static enum scsi_host_status pm8011_host_status(u16 code)
{
	switch (code) {
	case PM8011_SC_LINK_DOWN:
		return DID_TRANSPORT_DISRUPTED;
	case PM8011_SC_TIMEOUT:
		return DID_TIME_OUT;
	case PM8011_SC_ABORTED:
		/* Another command of the disk has failed, or the target was reset: the command itself is not to blame. */
		return DID_REQUEUE;
	default:
		return DID_ERROR;
	}
}

static void pm8011_decode_sas(struct scsi_cmnd *scmd, const struct pm8011_cmd_slot *slot)
{
	u32 detail = le32_to_cpu(slot->cqe.detail);
	size_t sense_len = min_t(size_t, pm8011_ssp_sense_len(detail), SCSI_SENSE_BUFFERSIZE);

	scmd->result = pm8011_ssp_scsi_status(detail);
	if (pm8011_ssp_datapres(detail) == PM8011_DATAPRES_SENSE) {
		memset(scmd->sense_buffer, 0, SCSI_SENSE_BUFFERSIZE);
		memcpy(scmd->sense_buffer, slot->dma->aux, sense_len);
	}
}

static void pm8011_decode_sata(struct scsi_cmnd *scmd, const struct pm8011_cmd_slot *slot, bool success)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	u32 detail = le32_to_cpu(slot->cqe.detail);
	struct pm8011_satl_reply reply;
	u8 fis[PM8011_FIS_SIZE];

	if (pm8011_stp_fis_len(detail) == PM8011_FIS_SIZE)
		memcpy(fis, slot->dma->aux, sizeof(fis));
	else
		pm8011_satl_make_fis(fis, pm8011_stp_ata_status(detail), pm8011_stp_ata_error(detail));

	/* The caller has asked for the registers, and zeros in their place would pass for the answer of the disk. */
	if (success && priv->task.ck_cond && fis[0] != PM8011_FIS_REG_D2H) {
		/*
		 * Per SATA 3.x §11.7, a successful PIO Data-In transfer ends with PIO Setup + Data FIS and no trailing
		 * Register D2H FIS, so PM8011 delivers IMQ 0x200 with fis_len == 0 (matching aap2.mem 0x9c85c39c and
		 * 0x9c8641c4..0x9c8642b4). Synthesize DRDY|DSC (0x50) so ATA PASS-THROUGH PIO-IN with CK_COND (such as
		 * udev ata_id IDENTIFY DEVICE) returns a valid ATA Status Return descriptor without failing the I/O.
		 * Non-Data, DMA and PIO Data-Out always carry a trailing D2H FIS, so missing one stays DID_ERROR.
		 */
		if (priv->task.protocol != PM8011_STP_PIO || priv->task.dir != PM8011_SATL_DIR_FROM_DEVICE) {
			scmd->result = DID_ERROR << 16;
			return;
		}
		pm8011_satl_make_fis(fis, 0x50, 0x00);
	}
	pm8011_satl_complete(&priv->task, fis, &reply);
	pm8011_set_reply(scmd, &reply);
	if (!success)
		return;
	switch (priv->task.update_write_cache) {
	case PM8011_SATL_WRITE_CACHE_KEEP:
		break;
	case PM8011_SATL_WRITE_CACHE_ON:
		pm8011_ata_ident_set_write_cache(&priv->target->ident, true);
		break;
	case PM8011_SATL_WRITE_CACHE_OFF:
		pm8011_ata_ident_set_write_cache(&priv->target->ident, false);
		break;
	}
}

/* Fills in the result of a command whose completion has come */
static void pm8011_decode(struct pm8011_hba *hba, struct scsi_cmnd *scmd, const struct pm8011_cmd_slot *slot)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	u16 code = pm8011_cqe_status(le16_to_cpu(slot->cqe.status));
	u32 residual;

	/* Until the disk has answered, nothing is known to be transferred. */
	scsi_set_resid(scmd, scsi_bufflen(scmd));
	if (code == PM8011_SC_BUSY) {
		scmd->result = SAM_STAT_BUSY;
		return;
	}
	if (code != PM8011_SC_OK && code != PM8011_SC_DEVICE_ERROR) {
		enum scsi_host_status status = pm8011_host_status(code);

		scmd->result = status << 16;
		if (status == DID_ERROR)
			dev_err_ratelimited(&hba->pdev->dev,
					    "target %u: CDB %#04x failed with status %u, detail %#010x\n",
					    scmd_id(scmd), scmd->cmnd[0], code, le32_to_cpu(slot->cqe.detail));
		return;
	}

	if (priv->is_sata && pm8011_satl_has_param_list(scmd->cmnd[0])) {
		/* The disk has got what the list says and not the list, so its residual is of something else. */
		if (code == PM8011_SC_OK)
			scsi_set_resid(scmd, 0);
	} else {
		residual = min_t(u32, le32_to_cpu(slot->cqe.residual), priv->data_len);
		scsi_set_resid(scmd, scsi_bufflen(scmd) - priv->data_len + residual);
	}
	if (priv->is_sata)
		pm8011_decode_sata(scmd, slot, code == PM8011_SC_OK);
	else
		pm8011_decode_sas(scmd, slot);
	/* An error of the disk without its status must not pass for success. */
	if (code == PM8011_SC_DEVICE_ERROR && !scmd->result)
		scmd->result = DID_ERROR << 16;
}

struct pm8011_target_state *pm8011_scsi_complete(struct pm8011_hba *hba, struct pm8011_cmd_slot *slot)
{
	struct scsi_cmnd *scmd = slot->scmd;
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	struct pm8011_target_state *target = priv->target;

	pm8011_unmap_data(scmd);
	if (slot->error) {
		scsi_set_resid(scmd, scsi_bufflen(scmd));
		scmd->result = (slot->error == -ECANCELED ? DID_RESET : DID_NO_CONNECT) << 16;
	} else {
		pm8011_decode(hba, scmd, slot);
	}
	pm8011_release_claim(target, priv->ata_claim);

	scsi_done(scmd);
	return target;
}

/* Error handling */

/* Waits until the command is completed to SCSI and its slot is free */
static bool pm8011_wait_aborted(const struct pm8011_cmd_priv *priv)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PM8011_ABORT_WAIT_MS);

	while (pm8011_slot_holds(priv->slot, priv->tag)) {
		if (time_after(jiffies, deadline))
			return false;
		msleep(PM8011_POLL_MS);
	}
	return true;
}

static bool pm8011_wait_inflight_zero(const struct pm8011_target_state *target)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PM8011_ABORT_WAIT_MS);

	while (atomic_read(&target->inflight)) {
		if (time_after(jiffies, deadline))
			return false;
		msleep(PM8011_POLL_MS);
	}
	return true;
}

static void pm8011_abort_task(struct pm8011_hba *hba, struct scsi_cmnd *scmd)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	u16 hwq = blk_mq_unique_tag_to_hwq(blk_mq_unique_tag(scsi_cmd_to_rq(scmd)));
	unsigned int id = scmd_id(scmd);
	u16 handle;
	struct pm8011_ssp_tmf_cmd cmd = {
		.function = PM8011_TMF_ABORT_TASK,
		.managed_tag = cpu_to_le32(priv->tag),
	};
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_SSP_TMF),
		.flags = cpu_to_le16(PM8011_SQE_DIR_NONE),
	};
	struct scsi_lun lun;
	struct pm8011_cqe cqe;
	u8 response;

	if (id >= PM8011_MAX_TARGETS)
		return;
	handle = READ_ONCE(hba->targets[id].handle);
	if (!pm8011_valid_handle(handle))
		return;
	sqe.target_id = cpu_to_le16(handle);
	int_to_scsilun(scmd->device->lun, &lun);
	memcpy(cmd.lun, &lun, sizeof(cmd.lun));
	memcpy(sqe.cmd, &cmd, sizeof(cmd));
	/* The queue of the command: a tag is unique only within its queue. */
	if (pm8011_exec(&hba->queues[hwq], &sqe, &cqe))
		return;
	response = pm8011_tmf_response(le32_to_cpu(cqe.detail));
	if (response != PM8011_TMF_RESP_COMPLETE && response != PM8011_TMF_RESP_SUCCEEDED)
		scmd_printk(KERN_WARNING, scmd, "ABORT TASK is refused with the response %#04x\n", response);
}

static int pm8011_eh_abort(struct scsi_cmnd *scmd)
{
	struct pm8011_hba *hba = pm8011_shost_hba(scmd->device->host);
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	u16 hwq = blk_mq_unique_tag_to_hwq(blk_mq_unique_tag(scsi_cmd_to_rq(scmd)));

	if (!priv->slot || !pm8011_slot_holds(priv->slot, priv->tag))
		return SUCCESS;
	/* The disk may have answered, and only the interrupt be lost: then there is nothing to abort or to reset. */
	if (pm8011_poll_completion(&hba->queues[hwq], priv->slot, priv->tag))
		return pm8011_wait_aborted(priv) ? SUCCESS : FAILED;
	/*
	 * A SATA disk cannot abort one command, so the reset of the device follows at once. For a SAS disk the command
	 * itself shows whether the abort has worked.
	 */
	if (priv->is_sata)
		return FAILED;
	pm8011_abort_task(hba, scmd);
	return pm8011_wait_aborted(priv) ? SUCCESS : FAILED;
}

/*
 * Resets a direct target by its PHYs, for a firmware without TARGET_RESET or a target without a handle, and waits until
 * commands drain and the disk is back. A wide port keeps the commands of the disk while one of its lanes works, so every
 * lane is reset.
 */
static int pm8011_reset_phy(struct pm8011_hba *hba, unsigned int id)
{
	unsigned long phys = READ_ONCE(hba->targets[id].parent_phy_mask) | BIT(id);
	DECLARE_BITMAP(mask, PM8011_MAX_TARGETS);
	unsigned int phy_id;
	int ret;

	for_each_set_bit(phy_id, &phys, PM8011_MAX_PHYS) {
		/* The port may have come apart since the last look, and the lane belong to another disk. */
		if (phy_id != id && smp_load_acquire(&hba->targets[phy_id].kind) != PM8011_TARGET_NONE)
			continue;
		ret = pm8011_phy_control(hba, phy_id, PM8011_PHY_HARD_RESET);
		if (ret)
			return ret;
	}
	if (!pm8011_wait_inflight_zero(&hba->targets[id]))
		return -ETIMEDOUT;
	bitmap_zero(mask, PM8011_MAX_TARGETS);
	__set_bit(id, mask);
	return pm8011_wait_disks(hba, mask) ? -ENOLINK : 0;
}

/*
 * Resets a single target via Protocol v1.3 OP_TARGET_RESET (SMP PHY CONTROL HARD RESET for expander targets,
 * or per-target reset for direct targets) without disturbing sibling drives behind the same expander.
 */
static int pm8011_reset_target(struct pm8011_hba *hba, unsigned int id, u16 handle)
{
	DECLARE_BITMAP(mask, PM8011_MAX_TARGETS);
	struct pm8011_cqe cqe;
	int ret;

	if (pm8011_valid_handle(handle)) {
		ret = pm8011_cmd_target_reset(hba, handle, PM8011_TARGET_HARD_RESET, &cqe);
		if (!ret)
			ret = pm8011_check_cqe(&hba->queues[0], PM8011_OP_TARGET_RESET, &cqe);
		if (ret == -ENOLINK) {
			/* Drive was already pulled before reset: wait for inflight to drain and offline cleanly. */
			return pm8011_wait_inflight_zero(&hba->targets[id]) ? -ENOLINK : -ETIMEDOUT;
		}
		if (ret)
			return ret;
	}
	if (!pm8011_wait_inflight_zero(&hba->targets[id]))
		return -ETIMEDOUT;
	bitmap_zero(mask, PM8011_MAX_TARGETS);
	__set_bit(id, mask);
	return pm8011_wait_disks(hba, mask) ? -ENOLINK : 0;
}

/* The handle the controller has for the target behind an expander now, or 0 when it does not have the target */
static u16 pm8011_current_handle(struct pm8011_hba *hba, unsigned int id)
{
	size_t buf_len = pm8011_target_list_len(hba);
	struct pm8011_target_list_header hdr;
	struct pm8011_target_entry entry;
	u16 count = 0, handle = 0;
	u8 *buf;

	buf = kmalloc(buf_len, GFP_NOIO);
	if (!buf)
		return 0;
	/* pm8011_check_cqe() has reported a failure; the caller then waits for the target without a reset of it. */
	if (!pm8011_read_target_list(hba, buf, buf_len, &hdr, &count) &&
	    pm8011_find_entry_for_target(&hba->targets[id], id, buf, count, &entry))
		handle = le16_to_cpu(entry.itct_handle);
	kfree(buf);
	return pm8011_valid_handle(handle) ? handle : 0;
}

/*
 * The handlers never remove a target, which would wait for the handlers themselves: they leave a disk that has changed
 * or has not come back to pm8011_link_work().
 */
static int pm8011_eh_device_reset(struct scsi_cmnd *scmd)
{
	struct pm8011_hba *hba = pm8011_shost_hba(scmd->device->host);
	unsigned int id = scmd_id(scmd);
	struct pm8011_target_state *target;
	bool use_target_reset;
	u16 handle;
	int ret;

	if (id >= PM8011_MAX_TARGETS || hba->targets[id].kind == PM8011_TARGET_NONE)
		return FAILED;
	target = &hba->targets[id];
	/* Capture handle BEFORE pm8011_reset_begin() clears target->handle to 0. */
	handle = READ_ONCE(target->handle);
	use_target_reset = target->behind_expander || (pm8011_has_expander(hba) && pm8011_valid_handle(handle));

	pm8011_reset_begin(hba, target);
	/* An earlier reset has taken the handle, and no rescan has found the disk since. */
	if (target->behind_expander && !pm8011_valid_handle(handle))
		handle = pm8011_current_handle(hba, id);
	if (use_target_reset)
		ret = pm8011_reset_target(hba, id, handle);
	else if (id < PM8011_MAX_PHYS)
		ret = pm8011_reset_phy(hba, id);
	else
		ret = -ENOLINK;
	/* A disk that has not come back must fail the check of SCSI at once. */
	pm8011_reset_end(target, false);
	pm8011_scsi_await_links(hba);
	sdev_printk(KERN_INFO, scmd->device, "reset of target %u: %d\n", id, ret);
	/*
	 * If reset succeeded (or the disk was already pulled) and all in-flight commands drained, return SUCCESS
	 * even when the disk did not return (-ENOLINK) so SCSI EH offlines only this device without escalating to
	 * eh_host_reset.
	 */
	if (!ret || (ret == -ENOLINK && !atomic_read(&target->inflight)))
		return SUCCESS;
	return FAILED;
}

static int pm8011_eh_host_reset(struct scsi_cmnd *scmd)
{
	struct pm8011_hba *hba = pm8011_shost_hba(scmd->device->host);
	DECLARE_BITMAP(mask, PM8011_MAX_TARGETS);
	unsigned int id;
	int ret;

	pm8011_scsi_reset_begin_all(hba);
	bitmap_zero(mask, PM8011_MAX_TARGETS);
	for (id = 0; id < PM8011_MAX_TARGETS; id++)
		if (hba->targets[id].kind != PM8011_TARGET_NONE)
			__set_bit(id, mask);
	ret = pm8011_reset_controller(hba);
	/* A disk that does not come back fails the check of its device by SCSI; the others go on. */
	if (!ret && !bitmap_empty(mask, PM8011_MAX_TARGETS)) {
		if (pm8011_wait_disks(hba, mask))
			dev_err(&hba->pdev->dev, "%u target(s) did not return after host reset\n",
				bitmap_weight(mask, PM8011_MAX_TARGETS));
	}
	for (id = 0; id < PM8011_MAX_TARGETS; id++)
		pm8011_reset_end(&hba->targets[id], false);
	pm8011_scsi_await_links(hba);
	/* The controller may have stopped again while the disks were on their way back. */
	return !ret && pm8011_is_live(hba) ? SUCCESS : FAILED;
}

/* The host */

static void pm8011_map_queues(struct Scsi_Host *shost)
{
	struct pm8011_hba *hba = pm8011_shost_hba(shost);

	if (hba->pdev->msix_enabled && hba->num_queues > 1) {
#if PM8011_HAS_BLK_MQ_PCI
		blk_mq_pci_map_queues(&shost->tag_set.map[HCTX_TYPE_DEFAULT], hba->pdev, 0);
#else
		blk_mq_map_hw_queues(&shost->tag_set.map[HCTX_TYPE_DEFAULT], &hba->pdev->dev, 0);
#endif
	}
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
static int pm8011_sdev_configure(struct scsi_device *sdev, struct queue_limits *lim)
#else
static int pm8011_slave_configure(struct scsi_device *sdev)
#endif
{
	struct pm8011_hba *hba = pm8011_shost_hba(sdev->host);
	const struct pm8011_target_state *target;

	if (sdev_id(sdev) >= PM8011_MAX_TARGETS)
		return -ENXIO;
	target = &hba->targets[sdev_id(sdev)];
	if (smp_load_acquire(&target->kind) == PM8011_TARGET_SATA) {
		scsi_change_queue_depth(sdev, target->ident.queue_depth);
		/* The translation has no WRITE SAME. */
		sdev->no_write_same = 1;
	}
	return 0;
}

static const struct scsi_host_template pm8011_sht = {
	.module = THIS_MODULE,
	.name = "pm8011_hba",
	.proc_name = "pm8011_hba",
	.queuecommand = pm8011_queuecommand,
	.eh_abort_handler = pm8011_eh_abort,
	.eh_device_reset_handler = pm8011_eh_device_reset,
	.eh_host_reset_handler = pm8011_eh_host_reset,
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
	.sdev_configure = pm8011_sdev_configure,
#else
	.slave_configure = pm8011_slave_configure,
#endif
	.map_queues = pm8011_map_queues,
	.this_id = -1,
	.sg_tablesize = PM8011_MAX_SGL_ENTRIES,
	.max_segment_size = PM8011_SGL_MAX_LEN,
	.cmd_per_lun = 32,
	.cmd_size = sizeof(struct pm8011_cmd_priv),
};

static void pm8011_remove_target(struct pm8011_hba *hba, unsigned int id)
{
	struct pm8011_target_state *target = &hba->targets[id];
	struct scsi_device *sdev;

	/* Fail any remaining commands (including SYNCHRONIZE CACHE on removal) fast with DID_NO_CONNECT. */
	WRITE_ONCE(target->return_deadline, 0);
	/* Pairs with pm8011_get_handle(): who sees no handle sees no deadline either. */
	smp_store_release(&target->handle, 0);
	pm8011_sync_queues(hba);
	/* A device of any LUN leads to the target: scsi_remove_target removes all LUNs cleanly. */
	shost_for_each_device(sdev, hba->shost) {
		if (sdev_channel(sdev) == 0 && sdev_id(sdev) == id) {
			/* Breaking out of shost_for_each_device leaves a reference on @sdev. */
			scsi_remove_target(&scsi_target(sdev)->dev);
			scsi_device_put(sdev);
			break;
		}
	}
	/* First, so that nobody takes the fields below for those of a disk */
	smp_store_release(&target->kind, PM8011_TARGET_NONE);
	target->in_use = false;
	target->behind_expander = false;
	target->port_id = PM8011_NO_PORT;
	target->parent_phy_mask = 0;
	target->expander_phy_id = 0;
	target->link_rate = 0;
	target->flags = 0;
	WRITE_ONCE(target->probe_retries, 0);
	target->parent_handle = 0;
	target->parent_sas_addr = 0;
	/* Keep sas_addr remembered on expander slots (8..247) so a replugged drive gets the same scsi_id. */
	if (id < PM8011_MAX_PHYS)
		target->sas_addr = 0;
	atomic64_andnot(PM8011_ATA_WANT_UNQUEUED, &target->ata_busy);
}

/* Whether a reset is in progress, or has ended since target->resets was @resets */
static bool pm8011_was_reset(const struct pm8011_target_state *target, int resets)
{
	/* Pairs with pm8011_reset_end(). */
	return atomic_read_acquire(&target->resetting) || atomic_read(&target->resets) != resets;
}

/*
 * Legacy PHY_INFO rescan of one direct PHY. @entry was read after target->resets, which was @resets. Sets
 * @probes_pending when the disk has not answered and another rescan is due.
 */
static void pm8011_rescan_phy(struct pm8011_hba *hba, unsigned int id, const struct pm8011_phy_info_entry *entry,
			      int resets, bool *probes_pending)
{
	struct pm8011_target_state *target = &hba->targets[id];

	/* Who resets the PHY calls for another rescan after it. */
	if (pm8011_was_reset(target, resets))
		return;
	if (target->kind != PM8011_TARGET_NONE) {
		int same;

		if (pm8011_phy_kind(hba, entry) == target->kind &&
		    le16_to_cpu(entry->itct_handle) == READ_ONCE(target->handle))
			return;
		/* The link is not up yet after a reset. */
		if (pm8011_phy_kind(hba, entry) == PM8011_TARGET_NONE &&
		    !pm8011_valid_handle(READ_ONCE(target->handle)) && pm8011_is_returning(hba, target))
			return;
		same = pm8011_is_same_phy_disk(hba, id, entry);
		/* An error does not mean another disk, but the target has no working handle until the check succeeds. */
		if (same < 0)
			*probes_pending = true;
		if (same || pm8011_was_reset(target, resets))
			return;
		dev_info(&hba->pdev->dev, "PHY %u: the disk is gone\n", id);
		pm8011_remove_target(hba, id);
	}
	if (pm8011_attach_phy(hba, id, entry) == -EAGAIN)
		*probes_pending = true;
	if (target->kind != PM8011_TARGET_NONE)
		scsi_scan_target(&hba->shost->shost_gendev, 0, id, SCAN_WILD_CARD, SCSI_SCAN_RESCAN);
}

static int pm8011_rescan_phys(struct pm8011_hba *hba)
{
	struct pm8011_phy_info_table *table;
	int resets[PM8011_MAX_PHYS];
	bool probes_pending = false;
	unsigned int id;
	int ret;

	table = kmalloc(sizeof(*table), GFP_KERNEL);
	if (!table)
		return -ENOMEM;

	mutex_lock(&hba->rescan_lock);
	for (id = 0; id < PM8011_MAX_PHYS; id++)
		resets[id] = atomic_read(&hba->targets[id].resets);
	ret = pm8011_read_phy_info(hba, table);
	for (id = 0; !ret && id < PM8011_MAX_PHYS; id++)
		pm8011_rescan_phy(hba, id, &table->entries[id], resets[id], &probes_pending);
	if (!ret) {
		probes_pending |= pm8011_has_returning(hba);
		WRITE_ONCE(hba->probes_pending, probes_pending);
	}
	mutex_unlock(&hba->rescan_lock);
	kfree(table);
	if (!ret && probes_pending && pm8011_disks_ready(hba))
		mod_delayed_work(system_wq, &hba->link_work, msecs_to_jiffies(PM8011_LINK_SCAN_MS));
	return ret;
}

/*
 * Hands a SATA disk that is attached to SCSI. When SCSI refuses it, the target is free again, so that the next rescan
 * starts from the beginning. Returns whether that rescan is due: after PM8011_PROBE_RETRIES refusals the disk is left
 * alone.
 */
static bool pm8011_add_sata_device(struct pm8011_hba *hba, unsigned int id, u16 handle)
{
	struct pm8011_target_state *target = &hba->targets[id];
	u8 failures;
	int ret;

	ret = scsi_add_device(hba->shost, 0, id, 0);
	if (!ret) {
		WRITE_ONCE(target->add_failures, 0);
		return false;
	}
	failures = target->refused_handle == handle ? READ_ONCE(target->add_failures) + 1 : 1;
	target->refused_handle = handle;
	WRITE_ONCE(target->add_failures, failures);
	dev_warn(&hba->pdev->dev, "target %u: scsi_add_device failed: %d (%u/%u)\n", id, ret, failures,
		 PM8011_PROBE_RETRIES);
	pm8011_remove_target(hba, id);
	return failures < PM8011_PROBE_RETRIES;
}

static void pm8011_reconcile_target(struct pm8011_hba *hba, unsigned int id, const struct pm8011_target_entry *entry,
				    int resets, bool *probes_pending)
{
	struct pm8011_target_state *target = &hba->targets[id];
	enum pm8011_target_kind kind = pm8011_proto_to_kind(hba, entry->protocol);
	bool behind_expander = (entry->flags & PM8011_TARGET_FLAG_BEHIND_EXPANDER) != 0;
	u16 handle = le16_to_cpu(entry->itct_handle);
	u64 sas_addr = le64_to_cpu(entry->sas_addr);

	if (pm8011_was_reset(target, resets))
		return;

	if (target->in_use && target->kind != PM8011_TARGET_NONE) {
		int same;

		/* Unchanged target: refresh metadata only, zero disruption to active I/O. */
		if (target->kind == kind && target->behind_expander == behind_expander &&
		    READ_ONCE(target->handle) == handle && (!sas_addr || target->sas_addr == sas_addr)) {
			pm8011_update_target_meta(target, entry);
			return;
		}
		/* Reconnected with new handle: pm8011_is_same_target() updates it. */
		same = pm8011_is_same_target(hba, id, entry);
		/* An error does not mean another disk, but the target has no working handle until the check succeeds. */
		if (same < 0)
			*probes_pending = true;
		if (same || pm8011_was_reset(target, resets))
			return;
		dev_info(&hba->pdev->dev, "target %u (SAS %016llx): the disk was replaced\n", id, target->sas_addr);
		pm8011_remove_target(hba, id);
	}

	if (pm8011_attach_target_entry(hba, id, entry) == -EAGAIN)
		*probes_pending = true;
	switch (target->kind) {
	case PM8011_TARGET_NONE:
		break;
	case PM8011_TARGET_SAS:
		scsi_scan_target(&hba->shost->shost_gendev, 0, id, SCAN_WILD_CARD, SCSI_SCAN_RESCAN);
		break;
	case PM8011_TARGET_SATA:
		if (pm8011_add_sata_device(hba, id, handle))
			*probes_pending = true;
		break;
	}
}

/* Protocol v1.3 rescan via OP_TARGET_LIST (handles direct-attach and expander-attached drives). */
static int pm8011_rescan_targets(struct pm8011_hba *hba)
{
	DECLARE_BITMAP(seen, PM8011_MAX_TARGETS);
	struct pm8011_target_list_header hdr;
	size_t buf_len = pm8011_target_list_len(hba);
	bool discovery_in_progress = false;
	bool probes_pending = false;
	u16 count = 0, i;
	unsigned int id;
	int *resets;
	u8 *buf;
	int ret;

	buf = kvmalloc(buf_len, GFP_KERNEL);
	resets = kcalloc(PM8011_MAX_TARGETS, sizeof(*resets), GFP_KERNEL);
	if (!buf || !resets) {
		kvfree(buf);
		kfree(resets);
		return -ENOMEM;
	}

	mutex_lock(&hba->rescan_lock);
	for (id = 0; id < PM8011_MAX_TARGETS; id++)
		resets[id] = atomic_read(&hba->targets[id].resets);

	ret = pm8011_read_target_list(hba, buf, buf_len, &hdr, &count);
	if (ret)
		goto unlock;

	discovery_in_progress = (le32_to_cpu(hdr.flags) & PM8011_TARGET_LIST_DISCOVERY_IN_PROGRESS) != 0;
	WRITE_ONCE(hba->discovery_in_progress, discovery_in_progress);
	bitmap_zero(seen, PM8011_MAX_TARGETS);

	for (i = 0; i < count; i++) {
		struct pm8011_target_entry entry;
		u16 handle;
		int slot_id;

		memcpy(&entry, buf + sizeof(hdr) + i * sizeof(entry), sizeof(entry));
		if (pm8011_proto_to_kind(hba, entry.protocol) == PM8011_TARGET_NONE)
			continue;
		handle = le16_to_cpu(entry.itct_handle);
		if (!pm8011_valid_handle(handle))
			continue;

		if (!(entry.flags & PM8011_TARGET_FLAG_BEHIND_EXPANDER)) {
			if (entry.expander_phy_id >= PM8011_MAX_PHYS) {
				dev_warn_ratelimited(&hba->pdev->dev, "direct target with invalid PHY %u\n",
						     entry.expander_phy_id);
				continue;
			}
			slot_id = entry.expander_phy_id;
			/* A second disk on the same PHY would throw the first one out, and the other way round next time. */
			if (test_bit(slot_id, seen)) {
				dev_warn_ratelimited(&hba->pdev->dev, "another direct target on PHY %d, handle %u ignored\n",
						     slot_id, handle);
				continue;
			}
		} else {
			slot_id = pm8011_assign_expander_id(hba, &entry, seen);
			if (slot_id < 0) {
				dev_warn_ratelimited(&hba->pdev->dev,
						     "no free target slot for SAS %016llx (handle %u)\n",
						     le64_to_cpu(entry.sas_addr), handle);
				continue;
			}
		}

		__set_bit(slot_id, seen);
		pm8011_reconcile_target(hba, slot_id, &entry, resets[slot_id], &probes_pending);
	}

	/*
	 * Remove missing targets only once firmware has finished walking all expanders and the response was not
	 * truncated.
	 */
	if (!discovery_in_progress && count >= le16_to_cpu(hdr.total_targets)) {
		for (id = 0; id < PM8011_MAX_TARGETS; id++) {
			struct pm8011_target_state *target = &hba->targets[id];

			if (test_bit(id, seen) || pm8011_was_reset(target, resets[id]))
				continue;
			WRITE_ONCE(target->probe_retries, 0);
			WRITE_ONCE(target->add_failures, 0);
			if (!target->in_use) {
				if (id < PM8011_MAX_PHYS)
					target->sas_addr = 0;
				continue;
			}
			/* The link is not up yet after a reset. */
			if (!pm8011_valid_handle(READ_ONCE(target->handle)) && pm8011_is_returning(hba, target))
				continue;
			dev_info(&hba->pdev->dev, "target %u (SAS %016llx): the disk is gone\n", id, target->sas_addr);
			pm8011_remove_target(hba, id);
		}
	}
	/* Look again until each disk is back or its time is over, and it is removed. */
	probes_pending |= pm8011_has_returning(hba);
	WRITE_ONCE(hba->probes_pending, probes_pending);

unlock:
	mutex_unlock(&hba->rescan_lock);
	kfree(resets);
	kvfree(buf);
	if (!ret && (discovery_in_progress || probes_pending) && pm8011_disks_ready(hba))
		mod_delayed_work(system_wq, &hba->link_work,
				 msecs_to_jiffies(discovery_in_progress ? PM8011_DISCOVERY_POLL_MS :
									  PM8011_LINK_SCAN_MS));
	return ret;
}

int pm8011_scsi_rescan(struct pm8011_hba *hba)
{
	if (pm8011_has_expander(hba))
		return pm8011_rescan_targets(hba);
	return pm8011_rescan_phys(hba);
}

bool pm8011_scsi_has_devices(struct pm8011_hba *hba)
{
	struct scsi_device *sdev;

	if (!hba->shost)
		return false;
	shost_for_each_device(sdev, hba->shost) {
		scsi_device_put(sdev);
		return true;
	}
	return false;
}

/*
 * Finds the targets that lose their commands in a reset of the PHY: the direct one, whether there is a disk or not, and
 * those behind an expander that has no other lane. Takes no lock: a rescan may wait for the very disk that is to be
 * reset, and a target that comes in between finds its stale handle at the next rescan.
 */
static void pm8011_targets_of_phy(const struct pm8011_hba *hba, u16 phy_id, unsigned long *targets)
{
	unsigned int id;

	bitmap_zero(targets, PM8011_MAX_TARGETS);
	__set_bit(phy_id, targets);
	for (id = PM8011_MAX_PHYS; id < PM8011_MAX_TARGETS; id++)
		if (smp_load_acquire(&hba->targets[id].kind) != PM8011_TARGET_NONE &&
		    READ_ONCE(hba->targets[id].parent_phy_mask) == BIT(phy_id))
			__set_bit(id, targets);
}

/*
 * Ends a reset of the administrator, which has begun for the @targets. When the firmware has @done it, waits until their
 * commands are completed and the disks are back. Returns -ETIMEDOUT when commands are left: the firmware completes them
 * before the reset, so their completions are lost.
 */
static int pm8011_finish_reset(struct pm8011_hba *hba, const unsigned long *targets, bool done)
{
	DECLARE_BITMAP(waiting, PM8011_MAX_TARGETS);
	bool has_waited = false;
	unsigned int id;
	int ret = 0;

	bitmap_zero(waiting, PM8011_MAX_TARGETS);
	for_each_set_bit(id, targets, PM8011_MAX_TARGETS) {
		if (!done)
			break;
		if (!pm8011_wait_inflight_zero(&hba->targets[id])) {
			dev_err(&hba->pdev->dev, "target %u: commands are left after the reset\n", id);
			ret = -ETIMEDOUT;
		} else if (hba->targets[id].kind != PM8011_TARGET_NONE) {
			__set_bit(id, waiting);
		}
	}
	if (done && !ret) {
		if (pm8011_wait_disks(hba, waiting))
			dev_warn(&hba->pdev->dev, "%u target(s) are not back after the reset\n",
				 bitmap_weight(waiting, PM8011_MAX_TARGETS));
		has_waited = true;
	}
	for_each_set_bit(id, targets, PM8011_MAX_TARGETS)
		pm8011_reset_end(&hba->targets[id], !has_waited);
	return ret;
}

int pm8011_scsi_phy_control(struct pm8011_hba *hba, u16 phy_id, u8 action, u8 rate_mask, struct pm8011_cqe *cqe)
{
	bool is_reset = action == PM8011_PHY_LINK_RESET || action == PM8011_PHY_HARD_RESET;
	DECLARE_BITMAP(targets, PM8011_MAX_TARGETS);
	unsigned int id;
	bool done;
	int ret;

	pm8011_targets_of_phy(hba, phy_id, targets);
	if (is_reset) {
		for_each_set_bit(id, targets, PM8011_MAX_TARGETS)
			pm8011_take_handle(&hba->targets[id]);
		pm8011_sync_queues(hba);
	}
	ret = pm8011_phy_control_cqe(hba, phy_id, action, rate_mask, cqe);
	done = !ret && pm8011_cqe_status(le16_to_cpu(cqe->status)) == PM8011_SC_OK;
	if (is_reset) {
		int error = pm8011_finish_reset(hba, targets, done);

		if (error)
			ret = error;
	}

	if ((done && action == PM8011_PHY_DISABLE) || is_reset) {
		int error = pm8011_scsi_rescan(hba);

		/* The action itself is done, and its status is what the caller has asked for. */
		if (error)
			dev_warn(&hba->pdev->dev, "no rescan after the control of PHY %u: %d\n", phy_id, error);
	}
	if ((done && action == PM8011_PHY_ENABLE) || is_reset)
		pm8011_scsi_await_links(hba);
	return ret;
}

int pm8011_scsi_target_reset(struct pm8011_hba *hba, u16 handle, u8 action, struct pm8011_cqe *cqe)
{
	int tid = pm8011_find_target_for_reset(hba, handle);
	DECLARE_BITMAP(targets, PM8011_MAX_TARGETS);
	bool done;
	int ret;

	bitmap_zero(targets, PM8011_MAX_TARGETS);
	if (tid >= 0) {
		__set_bit(tid, targets);
		pm8011_reset_begin(hba, &hba->targets[tid]);
	}
	ret = pm8011_cmd_target_reset(hba, handle, action, cqe);
	done = !ret && pm8011_cqe_status(le16_to_cpu(cqe->status)) == PM8011_SC_OK;
	if (tid >= 0) {
		int error = pm8011_finish_reset(hba, targets, done);

		if (error)
			ret = error;
	}

	if (!ret) {
		int error = pm8011_scsi_rescan(hba);

		if (error)
			dev_warn(&hba->pdev->dev, "no rescan after TARGET_RESET of handle %u: %d\n", handle, error);
	}
	/* Also after a failure: the target has lost its handle all the same. */
	pm8011_scsi_await_links(hba);
	return ret;
}

int pm8011_scsi_probe_disk(struct pm8011_hba *hba, u16 target_arg, enum pm8011_phy_protocol protocol, u8 *data,
			   u32 *resp_len, struct pm8011_cqe *cqe)
{
	bool is_sata = protocol == PM8011_PHY_PROTO_SATA;
	u32 len = is_sata ? PM8011_ATA_IDENT_SIZE : PM8011_INQUIRY_LEN;
	struct pm8011_target_state *target = NULL;
	struct device *dev = &hba->pdev->dev;
	struct pm8011_identify_dma *buf;
	dma_addr_t buf_dma;
	u16 handle, code;
	int ret;

	*resp_len = 0;
	if (target_arg < PM8011_MAX_PHYS) {
		target = &hba->targets[target_arg];
		handle = READ_ONCE(target->handle);
		if (!pm8011_valid_handle(handle))
			return -ENOLINK;
	} else if (pm8011_valid_handle(target_arg)) {
		int tid = pm8011_find_target_by_handle(hba, target_arg);

		handle = target_arg;
		if (tid >= 0)
			target = &hba->targets[tid];
	} else {
		return -EINVAL;
	}

	if (target) {
		enum pm8011_target_kind kind = smp_load_acquire(&target->kind);

		if ((is_sata && kind == PM8011_TARGET_SAS) || (!is_sata && kind == PM8011_TARGET_SATA))
			return -EINVAL;
	}

	buf = dma_alloc_coherent(dev, sizeof(*buf), &buf_dma, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = is_sata ? pm8011_exec_identify(hba, target, handle, buf_dma, cqe) :
			pm8011_exec_inquiry(hba, handle, buf_dma, cqe);
	if (ret)
		goto free;

	code = pm8011_cqe_status(le16_to_cpu(cqe->status));
	if (code == PM8011_SC_OK) {
		*resp_len = len - min_t(u32, le32_to_cpu(cqe->residual), len);
		memcpy(data, buf->data, *resp_len);
	} else if (code == PM8011_SC_DEVICE_ERROR && !is_sata &&
		   pm8011_ssp_datapres(le32_to_cpu(cqe->detail)) == PM8011_DATAPRES_SENSE) {
		*resp_len = min_t(u32, pm8011_ssp_sense_len(le32_to_cpu(cqe->detail)), sizeof(buf->aux));
		memcpy(data, buf->aux, *resp_len);
	}
free:
	dma_free_coherent(dev, sizeof(*buf), buf, buf_dma);
	return ret;
}

static const char *pm8011_link_name(u8 state)
{
	switch (state) {
	case PM8011_LINK_DISABLED:
		return "disabled";
	case PM8011_LINK_DOWN:
		return "down";
	case PM8011_LINK_UP:
		return "up";
	default:
		return "unknown";
	}
}

static const char *pm8011_rate_name(u8 rate)
{
	switch (rate) {
	case PM8011_RATE_1_5_GBPS:
		return "1.5G";
	case PM8011_RATE_3_0_GBPS:
		return "3.0G";
	case PM8011_RATE_6_0_GBPS:
		return "6.0G";
	default:
		return "-";
	}
}

static const char *pm8011_protocol_name(u8 protocol)
{
	switch (protocol) {
	case PM8011_PHY_PROTO_NONE:
		return "-";
	case PM8011_PHY_PROTO_SATA:
		return "sata";
	case PM8011_PHY_PROTO_SAS_SSP:
		return "sas";
	case PM8011_PHY_PROTO_SAS_EXPANDER:
		return "expander";
	default:
		return "unknown";
	}
}

static const char *pm8011_kind_proto_name(enum pm8011_target_kind kind)
{
	switch (kind) {
	case PM8011_TARGET_SATA:
		return "sata";
	case PM8011_TARGET_SAS:
		return "sas";
	case PM8011_TARGET_NONE:
		break;
	}
	return "-";
}

ssize_t pm8011_scsi_show_phys(struct pm8011_hba *hba, char *buf)
{
	struct pm8011_phy_info_table *table;
	bool has_expander = pm8011_has_expander(hba);
	unsigned int id;
	ssize_t len;
	int ret;

	table = kmalloc(sizeof(*table), GFP_KERNEL);
	if (!table)
		return -ENOMEM;
	ret = pm8011_read_phy_info(hba, table);
	if (ret) {
		kfree(table);
		return ret;
	}

	/*
	 * Keep columns 1..11 unchanged for tools/scripts/verify-disk.sh. Column 12 is the state of the DFE; its
	 * parameters, if any, follow as name=value.
	 */
	len = sysfs_emit(buf,
			 "phy link     rate protocol sas_address      invalid_dword disparity loss_of_sync reset_failed port port_mask dfe\n");
	for (id = 0; id < PM8011_MAX_PHYS; id++) {
		const struct pm8011_phy_info_entry *entry = &table->entries[id];
		char dfe[PM8011_DFE_TEXT_SIZE];
		char port_buf[8];

		if (entry->port_id == PM8011_NO_PORT || (!has_expander && !entry->port_phy_mask))
			strscpy(port_buf, "-", sizeof(port_buf));
		else
			snprintf(port_buf, sizeof(port_buf), "%u", entry->port_id);
		pm8011_format_dfe(dfe, entry, pm8011_has_cap(hba, PM8011_CAP_DFE));

		len += sysfs_emit_at(buf, len,
				     "%-3u %-8s %-4s %-8s %016llx %-13u %-9u %-12u %-12u %-4s 0x%02x      %s\n", id,
				     pm8011_link_name(entry->link_state), pm8011_rate_name(entry->link_rate),
				     pm8011_protocol_name(entry->protocol), le64_to_cpu(entry->attached_sas_addr),
				     le32_to_cpu(entry->invalid_dword_count),
				     le32_to_cpu(entry->running_disparity_count),
				     le32_to_cpu(entry->loss_of_sync_count),
				     le32_to_cpu(entry->phy_reset_failed_count), port_buf, entry->port_phy_mask, dfe);
	}
	kfree(table);
	return len;
}

ssize_t pm8011_scsi_show_targets(struct pm8011_hba *hba, char *buf)
{
	ssize_t len;

	len = sysfs_emit(buf, "id  handle proto    rate port mask exp_phy flags sas_addr         parent_sas_addr\n");

	if (pm8011_has_expander(hba)) {
		struct pm8011_target_list_header hdr;
		size_t buf_len = pm8011_target_list_len(hba);
		u16 count = 0, i;
		u8 *raw;
		int ret;

		raw = kvmalloc(buf_len, GFP_KERNEL);
		if (!raw)
			return -ENOMEM;
		ret = pm8011_read_target_list(hba, raw, buf_len, &hdr, &count);
		if (ret) {
			kvfree(raw);
			return ret;
		}
		for (i = 0; i < count; i++) {
			struct pm8011_target_entry entry;
			char id_buf[8], port_buf[8];
			u16 handle;
			int tid;

			if (len >= PAGE_SIZE - 128)
				break;
			memcpy(&entry, raw + sizeof(hdr) + i * sizeof(entry), sizeof(entry));
			handle = le16_to_cpu(entry.itct_handle);
			tid = pm8011_find_target_by_handle(hba, handle);
			if (tid >= 0)
				snprintf(id_buf, sizeof(id_buf), "%d", tid);
			else
				strscpy(id_buf, "-", sizeof(id_buf));
			if (entry.port_id == PM8011_NO_PORT)
				strscpy(port_buf, "-", sizeof(port_buf));
			else
				snprintf(port_buf, sizeof(port_buf), "%u", entry.port_id);

			len += sysfs_emit_at(buf, len,
					     "%-3s %-6u %-8s %-4s %-4s 0x%02x %-7u 0x%02x  %016llx %016llx\n",
					     id_buf, handle, pm8011_protocol_name(entry.protocol),
					     pm8011_rate_name(entry.link_rate), port_buf, entry.parent_phy_mask,
					     entry.expander_phy_id, entry.flags, le64_to_cpu(entry.sas_addr),
					     le64_to_cpu(entry.parent_sas_addr));
		}
		kvfree(raw);
		return len;
	}

	/* Legacy v1.0-1.2 firmware without CAP_EXPANDER: print active direct targets. */
	for (unsigned int id = 0; id < PM8011_MAX_PHYS; id++) {
		const struct pm8011_target_state *t = &hba->targets[id];
		enum pm8011_target_kind kind = smp_load_acquire(&t->kind);
		char port_buf[8];

		if (kind == PM8011_TARGET_NONE)
			continue;
		if (t->port_id == PM8011_NO_PORT || !t->parent_phy_mask)
			strscpy(port_buf, "-", sizeof(port_buf));
		else
			snprintf(port_buf, sizeof(port_buf), "%u", t->port_id);

		len += sysfs_emit_at(buf, len, "%-3u %-6u %-8s %-4s %-4s 0x%02x %-7u 0x%02x  %016llx %016llx\n", id,
				     READ_ONCE(t->handle), pm8011_kind_proto_name(kind),
				     pm8011_rate_name(t->link_rate), port_buf, t->parent_phy_mask, t->expander_phy_id,
				     t->flags, t->sas_addr, t->parent_sas_addr);
	}
	return len;
}

/* Looks for disks while PHYs spin up, SAS targets finish spinning up, or firmware is discovering expanders. */
void pm8011_link_work(struct work_struct *work)
{
	struct pm8011_hba *hba = container_of(to_delayed_work(work), struct pm8011_hba, link_work);

	if (!pm8011_disks_ready(hba))
		return;
	/* A reset of the controller fails one look at the targets and not the next one. */
	(void)pm8011_scsi_rescan(hba);
	if (READ_ONCE(hba->discovery_in_progress))
		schedule_delayed_work(&hba->link_work, msecs_to_jiffies(PM8011_DISCOVERY_POLL_MS));
	else if (READ_ONCE(hba->probes_pending) || time_before(jiffies, READ_ONCE(hba->link_deadline)))
		schedule_delayed_work(&hba->link_work, msecs_to_jiffies(PM8011_LINK_SCAN_MS));
}

static void pm8011_schedule_link_work(struct pm8011_hba *hba, unsigned int delay_ms)
{
	if (!pm8011_disks_ready(hba))
		return;
	WRITE_ONCE(hba->link_deadline, jiffies + msecs_to_jiffies(PM8011_LINK_WAIT_MS));
	if (delay_ms)
		schedule_delayed_work(&hba->link_work, msecs_to_jiffies(delay_ms));
	else
		mod_delayed_work(system_wq, &hba->link_work, 0);
}

void pm8011_scsi_await_links(struct pm8011_hba *hba)
{
	unsigned int delay_ms = READ_ONCE(hba->discovery_in_progress) ? PM8011_DISCOVERY_POLL_MS : PM8011_LINK_SCAN_MS;

	pm8011_schedule_link_work(hba, delay_ms);
}

void pm8011_scsi_await_links_now(struct pm8011_hba *hba)
{
	pm8011_schedule_link_work(hba, 0);
}

static int pm8011_init_targets_from_list(struct pm8011_hba *hba)
{
	DECLARE_BITMAP(seen, PM8011_MAX_TARGETS);
	struct pm8011_target_list_header hdr;
	size_t buf_len = pm8011_target_list_len(hba);
	bool probes_pending = false;
	u16 count = 0, i;
	u8 *buf;
	int ret;

	buf = kvmalloc(buf_len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = pm8011_read_target_list(hba, buf, buf_len, &hdr, &count);
	if (ret) {
		kvfree(buf);
		return ret;
	}

	WRITE_ONCE(hba->discovery_in_progress,
		   (le32_to_cpu(hdr.flags) & PM8011_TARGET_LIST_DISCOVERY_IN_PROGRESS) != 0);
	bitmap_zero(seen, PM8011_MAX_TARGETS);
	for (i = 0; i < count; i++) {
		struct pm8011_target_entry entry;
		int slot_id;

		memcpy(&entry, buf + sizeof(hdr) + i * sizeof(entry), sizeof(entry));
		if (pm8011_proto_to_kind(hba, entry.protocol) == PM8011_TARGET_NONE)
			continue;
		if (!pm8011_valid_handle(le16_to_cpu(entry.itct_handle)))
			continue;
		if (!(entry.flags & PM8011_TARGET_FLAG_BEHIND_EXPANDER)) {
			if (entry.expander_phy_id >= PM8011_MAX_PHYS || test_bit(entry.expander_phy_id, seen))
				continue;
			slot_id = entry.expander_phy_id;
		} else {
			slot_id = pm8011_assign_expander_id(hba, &entry, seen);
			if (slot_id < 0)
				continue;
		}
		__set_bit(slot_id, seen);
		if (pm8011_attach_target_entry(hba, slot_id, &entry) == -EAGAIN)
			probes_pending = true;
	}
	WRITE_ONCE(hba->probes_pending, probes_pending);
	kvfree(buf);
	return 0;
}

int pm8011_scsi_init(struct pm8011_hba *hba)
{
	unsigned int max_sgl = le16_to_cpu(hba->table.max_sgl_entries);
	struct device *dev = &hba->pdev->dev;
	struct pm8011_phy_info_table *table = NULL;
	bool probes_pending = false;
	struct Scsi_Host *shost;
	unsigned int id;
	int ret;

	if (!max_sgl) {
		dev_err(dev, "the firmware has disks and allows no scatter-gather list\n");
		return -EPROTO;
	}

	hba->phy_info = dma_alloc_coherent(dev, sizeof(*hba->phy_info), &hba->phy_info_dma, GFP_KERNEL);
	shost = scsi_host_alloc(&pm8011_sht, sizeof(hba));
	if (!hba->phy_info || !shost) {
		ret = -ENOMEM;
		goto free;
	}
	*(struct pm8011_hba **)shost_priv(shost) = hba;
	shost->max_channel = 0;
	shost->max_id = PM8011_MAX_TARGETS;
	shost->max_lun = 256;
	shost->max_cmd_len = PM8011_MAX_CDB_SIZE;
	shost->nr_hw_queues = hba->num_queues;
	shost->can_queue = hba->queues[0].num_slots - PM8011_SYNC_SLOTS;
	shost->sg_tablesize = min_t(unsigned int, max_sgl, PM8011_MAX_SGL_ENTRIES);
	shost->max_sectors = le32_to_cpu(hba->table.max_transfer_bytes) >> PM8011_SECTOR_SHIFT;

	if (pm8011_has_expander(hba)) {
		ret = pm8011_init_targets_from_list(hba);
		if (ret)
			goto free;
	} else {
		table = kmalloc(sizeof(*table), GFP_KERNEL);
		if (!table) {
			ret = -ENOMEM;
			goto free;
		}
		ret = pm8011_read_phy_info(hba, table);
		if (ret)
			goto free;
		for (id = 0; id < PM8011_MAX_PHYS; id++)
			if (pm8011_attach_phy(hba, id, &table->entries[id]) == -EAGAIN)
				probes_pending = true;
		WRITE_ONCE(hba->probes_pending, probes_pending);
		kfree(table);
		table = NULL;
	}

	ret = scsi_add_host(shost, dev);
	if (ret) {
		dev_err(dev, "no SCSI host: %d\n", ret);
		goto free;
	}
	hba->shost = shost;
	scsi_scan_host(shost);
	/* Pairs with pm8011_disks_ready(). */
	smp_store_release(&hba->scsi_ready, true);
	return 0;

free:
	/* Another try starts from targets without disks. */
	for (id = 0; id < PM8011_MAX_TARGETS; id++) {
		hba->targets[id].in_use = false;
		hba->targets[id].handle = 0;
		hba->targets[id].sas_addr = 0;
		hba->targets[id].probe_retries = 0;
		hba->targets[id].add_failures = 0;
		hba->targets[id].return_deadline = 0;
		hba->targets[id].kind = PM8011_TARGET_NONE;
	}
	WRITE_ONCE(hba->probes_pending, false);
	if (shost)
		scsi_host_put(shost);
	kfree(table);
	if (hba->phy_info)
		dma_free_coherent(dev, sizeof(*hba->phy_info), hba->phy_info, hba->phy_info_dma);
	hba->phy_info = NULL;
	return ret;
}

void pm8011_scsi_remove(struct pm8011_hba *hba)
{
	unsigned int id;

	WRITE_ONCE(hba->scsi_ready, false);
	/* The work adds disks to the host. */
	cancel_delayed_work_sync(&hba->link_work);
	cancel_delayed_work_sync(&hba->aen_work);
	/* Nobody looks for a lost disk any more, so the flush of its cache must not wait for it. */
	for (id = 0; id < PM8011_MAX_TARGETS; id++)
		WRITE_ONCE(hba->targets[id].return_deadline, 0);
	scsi_remove_host(hba->shost);
	/* The error handling may have started the work again before it saw the flag. */
	cancel_delayed_work_sync(&hba->link_work);
	cancel_delayed_work_sync(&hba->aen_work);
	scsi_host_put(hba->shost);
	hba->shost = NULL;
	dma_free_coherent(&hba->pdev->dev, sizeof(*hba->phy_info), hba->phy_info, hba->phy_info_dma);
	hba->phy_info = NULL;
}
