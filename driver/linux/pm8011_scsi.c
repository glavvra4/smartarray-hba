// SPDX-License-Identifier: GPL-2.0-only
/*
 * The disks: each PHY with a disk is a SCSI target of its number.
 *
 * A SAS disk gets the CDB as it is, a SATA disk gets what pm8011_satl.c makes of it. The data goes between the disk
 * and the pages of the request, without a copy. A command has a slot of the hardware queue of its CPU; its list and
 * the answer of the disk lie in the DMA memory of the slot.
 *
 * The protocol has two guarantees the error handling is built on: the commands that a reset of a PHY or a task
 * management function aborts are completed before the reset or the function itself is, and the controller does no DMA
 * for them any more.
 */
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

#define PM8011_POLL_MS			10
/* How long an aborted command may take to be completed */
#define PM8011_ABORT_WAIT_MS		2000
/* How long a disk may take to come back after a reset: it may have to spin up */
#define PM8011_LINK_WAIT_MS		15000
#define PM8011_LINK_POLL_MS		100
/* How often to look for disks while the PHYs start */
#define PM8011_LINK_SCAN_MS		1000
/* How long the commands of a SATA disk may take to make way for IDENTIFY DEVICE */
#define PM8011_IDLE_WAIT_MS		5000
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
	struct pm8011_phy_state *phy;
	struct pm8011_cmd_slot *slot;	/* NULL when the controller has not got the command */
	u32 tag;
	u32 data_len;			/* what the disk is to transfer from or to the buffer */
	bool is_sata;			/* the kind of the disk may change before the command is completed */
	bool scsi_mapped;		/* the buffer is mapped for the DMA */
	u64 ata_claim;		/* the bits of pm8011_phy_state.ata_busy that the command holds */
	struct pm8011_satl_task task;	/* SATA */
};

static struct pm8011_hba *pm8011_shost_hba(struct Scsi_Host *shost)
{
	return *(struct pm8011_hba **)shost_priv(shost);
}

/* PHYs */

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

/* Which kind of target the driver can make of the PHY as it is now */
static enum pm8011_target_kind pm8011_phy_kind(const struct pm8011_hba *hba, const struct pm8011_phy_info_entry *entry)
{
	if (entry->link_state != PM8011_LINK_UP)
		return PM8011_TARGET_NONE;
	switch (entry->protocol) {
	case PM8011_PHY_PROTO_SATA:
		return pm8011_has_cap(hba, PM8011_CAP_SAS_STP) ? PM8011_TARGET_SATA : PM8011_TARGET_NONE;
	case PM8011_PHY_PROTO_SAS_SSP:
		return pm8011_has_cap(hba, PM8011_CAP_SAS_SSP) ? PM8011_TARGET_SAS : PM8011_TARGET_NONE;
	default:
		return PM8011_TARGET_NONE;
	}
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
static u64 pm8011_claim_tag(struct pm8011_phy_state *phy)
{
	s64 busy = atomic64_read(&phy->ata_busy);
	int position;

	do {
		if (busy & (PM8011_ATA_UNQUEUED | PM8011_ATA_DRAIN_MASK))
			return 0;
		if (busy & PM8011_ATA_WANT_UNQUEUED) {
			unsigned long set_at, timeout;

			/* Pairs with smp_wmb() before setting WANT_UNQUEUED or releasing the last claim. */
			smp_rmb();
			set_at = READ_ONCE(phy->want_unqueued_at);
			timeout = (busy & PM8011_ATA_TAGS_MASK) ? msecs_to_jiffies(PM8011_WANT_UNQUEUED_HARD_MS) :
								  msecs_to_jiffies(PM8011_WANT_UNQUEUED_IDLE_MS);
			if (!time_after(jiffies, set_at + timeout))
				return 0;
			/* Stale WANT_UNQUEUED: clear it and continue claiming a tag. */
			if (!atomic64_try_cmpxchg(&phy->ata_busy, &busy, busy & ~PM8011_ATA_WANT_UNQUEUED))
				continue;
			busy &= ~PM8011_ATA_WANT_UNQUEUED;
		}
		position = ffs(~(u32)busy);
		if (!position || position > phy->ident.queue_depth)
			return 0;
	} while (!atomic64_try_cmpxchg(&phy->ata_busy, &busy, busy | BIT_ULL(position - 1)));
	return BIT_ULL(position - 1);
}

static u64 pm8011_claim_unqueued(struct pm8011_phy_state *phy)
{
	s64 busy = atomic64_read(&phy->ata_busy);

	do {
		if (busy & (PM8011_ATA_TAGS_MASK | PM8011_ATA_UNQUEUED))
			return 0;
	} while (!atomic64_try_cmpxchg(&phy->ata_busy, &busy,
				       (busy & ~PM8011_ATA_WANT_UNQUEUED) | PM8011_ATA_UNQUEUED));
	return PM8011_ATA_UNQUEUED;
}

static void pm8011_release_claim(struct pm8011_phy_state *phy, u64 claim)
{
	if (!claim)
		return;
	/*
	 * Refresh the idle timer before releasing the claim while an unqueued command is waiting, so the
	 * 500 ms idle window starts only after the final NCQ/unqueued command actually drains.
	 */
	if (atomic64_read(&phy->ata_busy) & PM8011_ATA_WANT_UNQUEUED) {
		WRITE_ONCE(phy->want_unqueued_at, jiffies);
		/* Pairs with smp_rmb() in pm8011_claim_tag(). */
		smp_wmb();
	}
	atomic64_andnot(claim, &phy->ata_busy);
}

static int pm8011_wait_claim_unqueued(struct pm8011_phy_state *phy)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PM8011_IDLE_WAIT_MS);
	int ret = 0;

	atomic64_add(PM8011_ATA_DRAIN_INC, &phy->ata_busy);
	while (!pm8011_claim_unqueued(phy)) {
		if (time_after(jiffies, deadline)) {
			ret = -EBUSY;
			break;
		}
		msleep(PM8011_POLL_MS);
	}
	atomic64_sub(PM8011_ATA_DRAIN_INC, &phy->ata_busy);
	return ret;
}

/* The disk of the PHY is going to lose its commands; a rescan leaves the PHY alone until pm8011_reset_end(). */
static void pm8011_reset_begin(struct pm8011_phy_state *phy)
{
	atomic_inc(&phy->resetting);
	/* Clear cached ITCT handle so an unrecovered/unplugged PHY can never alias another PHY later. */
	WRITE_ONCE(phy->handle, 0);
}

static void pm8011_reset_end(struct pm8011_phy_state *phy)
{
	/* The command that wanted the disk for itself may be among the aborted ones. */
	atomic64_andnot(PM8011_ATA_WANT_UNQUEUED, &phy->ata_busy);
	atomic_inc(&phy->resets);
	/* Who sees no reset in progress sees that one has ended. */
	atomic_dec_return_release(&phy->resetting);
}

void pm8011_scsi_reset_begin(struct pm8011_hba *hba, u16 phy_id)
{
	if (phy_id < PM8011_MAX_PHYS)
		pm8011_reset_begin(&hba->phys[phy_id]);
}

void pm8011_scsi_reset_end(struct pm8011_hba *hba, u16 phy_id)
{
	if (phy_id < PM8011_MAX_PHYS)
		pm8011_reset_end(&hba->phys[phy_id]);
}

/* Runs IDENTIFY DEVICE with the buffers at @buf_dma and leaves the status to the caller */
static int pm8011_exec_identify(struct pm8011_hba *hba, unsigned int id, dma_addr_t buf_dma, struct pm8011_cqe *cqe)
{
	static const struct pm8011_stp_exec_cmd cmd = {
		/* A Register H2D FIS with the bit C and the command 0xec */
		.fis = { PM8011_FIS_REG_H2D, 0x80, 0xec },
		.protocol = PM8011_STP_PIO,
		.aux_len = cpu_to_le16(PM8011_FIS_SIZE),
	};
	struct pm8011_phy_state *phy = &hba->phys[id];
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_STP_EXEC),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
		.target_id = cpu_to_le16(id),
		.data_len = cpu_to_le32(PM8011_ATA_IDENT_SIZE),
		.sgl_addr = cpu_to_le64(buf_dma + offsetof(struct pm8011_identify_dma, data)),
		.aux_addr = cpu_to_le64(buf_dma + offsetof(struct pm8011_identify_dma, aux)),
	};
	int ret;

	memcpy(sqe.cmd, &cmd, sizeof(cmd));
	ret = pm8011_wait_claim_unqueued(phy);
	if (ret)
		return ret;
	ret = pm8011_exec_cqe(&hba->queues[0], &sqe, cqe);
	pm8011_release_claim(phy, PM8011_ATA_UNQUEUED);
	return ret;
}

/* Reads who the disk is. GFP_NOIO: the error handling needs it while the writes of the system wait for the disk. */
static int pm8011_identify_disk(struct pm8011_hba *hba, unsigned int id, struct pm8011_ata_ident *ident)
{
	struct device *dev = &hba->pdev->dev;
	struct pm8011_identify_dma *buf;
	struct pm8011_cqe cqe;
	dma_addr_t buf_dma;
	int ret;

	buf = dma_alloc_coherent(dev, sizeof(*buf), &buf_dma, GFP_NOIO);
	if (!buf)
		return -ENOMEM;
	ret = pm8011_exec_identify(hba, id, buf_dma, &cqe);
	if (!ret)
		ret = pm8011_check_cqe(&hba->queues[0], PM8011_OP_STP_EXEC, &cqe);
	if (ret)
		goto free;
	if (cqe.residual || !pm8011_ata_ident_parse(ident, buf->data)) {
		dev_err(dev, "PHY %u: the device is not a disk the driver supports\n", id);
		ret = -ENODEV;
	}
free:
	dma_free_coherent(dev, sizeof(*buf), buf, buf_dma);
	return ret;
}

/* Makes a target of the disk on a PHY that has none. A disk that does not answer is reported and left out. */
static void pm8011_attach(struct pm8011_hba *hba, unsigned int id, const struct pm8011_phy_info_entry *entry)
{
	enum pm8011_target_kind kind = pm8011_phy_kind(hba, entry);
	struct pm8011_phy_state *phy = &hba->phys[id];
	struct device *dev = &hba->pdev->dev;

	if (entry->link_state == PM8011_LINK_UP && entry->protocol == PM8011_PHY_PROTO_SAS_EXPANDER)
		dev_warn(dev, "PHY %u: expanders are not supported\n", id);

	switch (kind) {
	case PM8011_TARGET_NONE:
		return;
	case PM8011_TARGET_SATA:
		if (pm8011_identify_disk(hba, id, &phy->ident))
			return;
		if (!pm8011_has_cap(hba, PM8011_CAP_NCQ) || !(le16_to_cpu(entry->flags) & PM8011_PHY_NCQ_CAPABLE))
			pm8011_ata_ident_disable_ncq(&phy->ident);
		dev_info(dev, "PHY %u: SATA disk %s, serial number %s, queue depth %u\n", id, phy->ident.model,
			 phy->ident.serial, phy->ident.queue_depth);
		break;
	case PM8011_TARGET_SAS:
		dev_info(dev, "PHY %u: SAS device %016llx\n", id, le64_to_cpu(entry->attached_sas_addr));
		break;
	}
	phy->sas_addr = le64_to_cpu(entry->attached_sas_addr);
	atomic64_andnot(PM8011_ATA_WANT_UNQUEUED, &phy->ata_busy);
	WRITE_ONCE(phy->handle, le16_to_cpu(entry->itct_handle));
	/* Pairs with pm8011_queuecommand(). */
	smp_store_release(&phy->kind, kind);
}

/*
 * Whether the PHY still has the disk of its target; then the target gets the new handle. After a reset the controller
 * may know the same disk by another handle.
 *
 * Returns 1 for the same disk, 0 for another one or none, and a negative error when it could not be found out: that
 * says nothing about the disk.
 */
static int pm8011_is_same_disk(struct pm8011_hba *hba, unsigned int id, const struct pm8011_phy_info_entry *entry)
{
	struct pm8011_phy_state *phy = &hba->phys[id];
	struct pm8011_ata_ident *ident;
	int ret = 0;

	if (phy->kind == PM8011_TARGET_NONE || pm8011_phy_kind(hba, entry) != phy->kind)
		return 0;
	if (phy->kind == PM8011_TARGET_SAS) {
		ret = le64_to_cpu(entry->attached_sas_addr) == phy->sas_addr;
	} else {
		ident = kmalloc(sizeof(*ident), GFP_NOIO);
		if (!ident)
			return -ENOMEM;
		ret = pm8011_identify_disk(hba, id, ident);
		if (!ret)
			ret = !strcmp(ident->serial, phy->ident.serial) && !strcmp(ident->model, phy->ident.model) &&
			      ident->sectors == phy->ident.sectors;
		else if (ret != -EBUSY && ret != -ENOMEM && ret != -ECANCELED && ret != -EAGAIN && pm8011_is_live(hba))
			ret = 0;	/* the disk itself does not answer as it did */
		/* A reset may bring the disk back with its own setting of the cache. */
		if (ret > 0)
			WRITE_ONCE(phy->ident.write_cache, ident->write_cache);
		kfree(ident);
	}
	if (ret > 0)
		WRITE_ONCE(phy->handle, le16_to_cpu(entry->itct_handle));
	return ret;
}

/*
 * Waits until the disks of the targets in the mask are back on their PHYs, all of them within one limit of time.
 * Returns the mask of those that are not.
 */
static unsigned long pm8011_wait_disks(struct pm8011_hba *hba, unsigned long mask)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PM8011_LINK_WAIT_MS);
	struct pm8011_phy_info_table *table;
	unsigned long lost = 0;
	unsigned int id;

	table = kmalloc(sizeof(*table), GFP_NOIO);
	if (!table)
		return mask;
	while (mask) {
		int err = pm8011_read_phy_info(hba, table);

		if (err) {
			if (!pm8011_is_live(hba) || time_after(jiffies, deadline))
				break;
			msleep(PM8011_LINK_POLL_MS);
			continue;
		}
		for_each_set_bit(id, &mask, PM8011_MAX_PHYS) {
			int same;

			if (pm8011_phy_kind(hba, &table->entries[id]) != hba->phys[id].kind)
				continue;
			same = pm8011_is_same_disk(hba, id, &table->entries[id]);
			if (same < 0)
				continue;
			if (!same)
				lost |= BIT(id);
			mask &= ~BIT(id);
		}
		if (!mask || time_after(jiffies, deadline))
			break;
		msleep(PM8011_LINK_POLL_MS);
	}
	kfree(table);
	return mask | lost;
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
	struct pm8011_phy_state *phy = priv->phy;
	u16 handle = READ_ONCE(phy->handle);
	int ret;

	/*
	 * Address the disk by its ITCT handle (>= PM8011_MAX_PHYS), never by bare PHY number: if a drive is swapped
	 * before a rescan, the firmware rejects the stale handle with LINK_DOWN instead of writing to the new disk.
	 */
	if (handle < PM8011_MAX_PHYS)
		return -ENODEV;
	if (priv->data_len) {
		ret = pm8011_map_data(q->hba, scmd, slot, sqe);
		if (ret)
			return ret;
	}
	sqe->target_id = cpu_to_le16(handle);
	sqe->aux_addr = cpu_to_le64(slot->dma_addr + offsetof(struct pm8011_slot_dma, aux));

	slot->scmd = scmd;
	priv->slot = slot;
	priv->tag = slot->tag;
	atomic_inc(&phy->inflight);
	ret = pm8011_slot_issue(q, slot, sqe);
	if (!ret)
		return 0;

	atomic_dec(&phy->inflight);
	priv->slot = NULL;
	slot->scmd = NULL;
	pm8011_unmap_data(scmd);
	return ret;
}

/* Turns the error of pm8011_send() into the return value of queuecommand */
static pm8011_qc_ret_t pm8011_refuse(struct scsi_cmnd *scmd, int error)
{
	switch (error) {
	case -ENODEV:
		return pm8011_finish_host(scmd, DID_NO_CONNECT);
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
		.stp_flags = cpu_to_le32((task->ck_cond ? PM8011_STP_RETURN_D2H_ALWAYS : 0) |
					 (queued ? PM8011_STP_READ_LOG_RECOVERY : 0)),
	};
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_STP_EXEC),
		.flags = cpu_to_le16(pm8011_sqe_dir(task->dir) | (queued ? PM8011_SQE_NCQ : 0)),
	};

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
	struct pm8011_phy_state *phy = priv->phy;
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
	if (pm8011_satl_is_queueable(&phy->ident, scmd->cmnd[0])) {
		claim = pm8011_claim_tag(phy);
		if (!claim) {
			pm8011_slot_put(q, slot);
			return SCSI_MLQUEUE_DEVICE_BUSY;
		}
		req.ncq_tag = __ffs64(claim);
	}
	if (has_param_list && req.dir == PM8011_SATL_DIR_TO_DEVICE) {
		param = kmalloc(PM8011_SATL_PARAM_SIZE, GFP_ATOMIC);
		if (!param) {
			pm8011_slot_put(q, slot);
			return SCSI_MLQUEUE_HOST_BUSY;
		}
		req.param_data = param;
		req.param_len = scsi_sg_copy_to_buffer(scmd, param, PM8011_SATL_PARAM_SIZE);
	}
	req.dsm_out = slot->dma->dsm;

	action = pm8011_satl_translate_cdb(&phy->ident, &req, &priv->task, &reply);
	kfree(param);
	if (action != PM8011_SATL_SEND) {
		pm8011_release_claim(phy, claim);
		pm8011_slot_put(q, slot);
		if (action == PM8011_SATL_EMULATE)
			return pm8011_emulate(scmd, &phy->ident, &req);
		/* An accepted parameter list is read whole. */
		return pm8011_finish_reply(scmd, &reply,
					   has_param_list && reply.status == SAM_STAT_GOOD ? scsi_bufflen(scmd) : 0);
	}
	if (!claim) {
		claim = pm8011_claim_unqueued(phy);
		if (!claim) {
			WRITE_ONCE(phy->want_unqueued_at, jiffies);
			/* Pairs with smp_rmb() in pm8011_claim_tag(). */
			smp_wmb();
			atomic64_or(PM8011_ATA_WANT_UNQUEUED, &phy->ata_busy);
			/* Re-check in case the last in-flight command finished before WANT_UNQUEUED was set. */
			claim = pm8011_claim_unqueued(phy);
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
	pm8011_release_claim(phy, claim);
	pm8011_slot_put(q, slot);
	return pm8011_refuse(scmd, ret);
}

static pm8011_qc_ret_t pm8011_queuecommand(struct Scsi_Host *shost, struct scsi_cmnd *scmd)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	struct pm8011_hba *hba = pm8011_shost_hba(shost);
	u16 hwq = blk_mq_unique_tag_to_hwq(blk_mq_unique_tag(scsi_cmd_to_rq(scmd)));
	struct pm8011_phy_state *phy;

	priv->slot = NULL;
	priv->ata_claim = 0;
	priv->data_len = 0;
	priv->is_sata = false;
	priv->scsi_mapped = false;
	if (scmd_id(scmd) >= PM8011_MAX_PHYS || hwq >= hba->num_queues)
		return pm8011_finish_host(scmd, DID_BAD_TARGET);
	phy = &hba->phys[scmd_id(scmd)];
	priv->phy = phy;

	/* Pairs with pm8011_attach(): the description of the disk is read after its kind. */
	switch (smp_load_acquire(&phy->kind)) {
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
		/* Another command of the disk has failed, or the PHY was reset: the command itself is not to blame. */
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

	pm8011_satl_complete(&priv->task, fis, &reply);
	pm8011_set_reply(scmd, &reply);
	/* The caller has asked for the registers, and zeros in their place would pass for the answer of the disk. */
	if (success && priv->task.ck_cond && fis[0] != PM8011_FIS_REG_D2H)
		scmd->result = DID_ERROR << 16;
	if (!success)
		return;
	switch (priv->task.update_write_cache) {
	case PM8011_SATL_WRITE_CACHE_KEEP:
		break;
	case PM8011_SATL_WRITE_CACHE_ON:
		WRITE_ONCE(priv->phy->ident.write_cache, true);
		break;
	case PM8011_SATL_WRITE_CACHE_OFF:
		WRITE_ONCE(priv->phy->ident.write_cache, false);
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
			dev_err_ratelimited(&hba->pdev->dev, "PHY %u: CDB %#04x failed with status %u, detail %#010x\n",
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

struct pm8011_phy_state *pm8011_scsi_complete(struct pm8011_hba *hba, struct pm8011_cmd_slot *slot)
{
	struct scsi_cmnd *scmd = slot->scmd;
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	struct pm8011_phy_state *phy = priv->phy;

	pm8011_unmap_data(scmd);
	if (slot->error) {
		scsi_set_resid(scmd, scsi_bufflen(scmd));
		scmd->result = (slot->error == -ECANCELED ? DID_RESET : DID_NO_CONNECT) << 16;
	} else {
		pm8011_decode(hba, scmd, slot);
	}
	pm8011_release_claim(phy, priv->ata_claim);

	scsi_done(scmd);
	return phy;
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

static void pm8011_abort_task(struct pm8011_hba *hba, struct scsi_cmnd *scmd)
{
	struct pm8011_cmd_priv *priv = scsi_cmd_priv(scmd);
	u16 hwq = blk_mq_unique_tag_to_hwq(blk_mq_unique_tag(scsi_cmd_to_rq(scmd)));
	u16 handle = READ_ONCE(hba->phys[scmd_id(scmd)].handle);
	struct pm8011_ssp_tmf_cmd cmd = {
		.function = PM8011_TMF_ABORT_TASK,
		.managed_tag = cpu_to_le32(priv->tag),
	};
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_SSP_TMF),
		.flags = cpu_to_le16(PM8011_SQE_DIR_NONE),
		.target_id = cpu_to_le16(handle >= PM8011_MAX_PHYS ? handle : scmd_id(scmd)),
	};
	struct scsi_lun lun;
	struct pm8011_cqe cqe;
	u8 response;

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

	if (!priv->slot || !pm8011_slot_holds(priv->slot, priv->tag))
		return SUCCESS;
	/*
	 * A SATA disk cannot abort one command, so the reset of the device follows at once. For a SAS disk the command
	 * itself shows whether the abort has worked.
	 */
	if (priv->is_sata)
		return FAILED;
	pm8011_abort_task(hba, scmd);
	return pm8011_wait_aborted(priv) ? SUCCESS : FAILED;
}

/* Resets the PHY and waits until its commands are completed and its disk is back */
static int pm8011_reset_phy(struct pm8011_hba *hba, unsigned int id)
{
	unsigned long deadline;
	int ret;

	ret = pm8011_phy_control(hba, id, PM8011_PHY_HARD_RESET);
	if (ret)
		return ret;
	deadline = jiffies + msecs_to_jiffies(PM8011_ABORT_WAIT_MS);
	while (atomic_read(&hba->phys[id].inflight)) {
		if (time_after(jiffies, deadline))
			return -ETIMEDOUT;
		msleep(PM8011_POLL_MS);
	}
	return pm8011_wait_disks(hba, BIT(id)) ? -ENOLINK : 0;
}

/*
 * The handlers never remove a target, which would wait for the handlers themselves: they leave a disk that has changed
 * or has not come back to pm8011_link_work().
 */
static int pm8011_eh_device_reset(struct scsi_cmnd *scmd)
{
	struct pm8011_hba *hba = pm8011_shost_hba(scmd->device->host);
	unsigned int id = scmd_id(scmd);
	int ret;

	if (id >= PM8011_MAX_PHYS || hba->phys[id].kind == PM8011_TARGET_NONE)
		return FAILED;
	pm8011_reset_begin(&hba->phys[id]);
	ret = pm8011_reset_phy(hba, id);
	pm8011_reset_end(&hba->phys[id]);
	pm8011_scsi_await_links(hba);
	sdev_printk(KERN_INFO, scmd->device, "reset of PHY %u: %d\n", id, ret);
	/*
	 * If PHY_HARD_RESET succeeded and all in-flight commands drained, return SUCCESS even when the disk
	 * is unplugged (-ENOLINK) so SCSI EH offlines only this device without escalating to eh_host_reset.
	 */
	if (!ret || (ret == -ENOLINK && !atomic_read(&hba->phys[id].inflight)))
		return SUCCESS;
	return FAILED;
}

static int pm8011_eh_host_reset(struct scsi_cmnd *scmd)
{
	struct pm8011_hba *hba = pm8011_shost_hba(scmd->device->host);
	unsigned long mask = 0;
	unsigned int id;
	int ret;

	for (id = 0; id < PM8011_MAX_PHYS; id++) {
		pm8011_reset_begin(&hba->phys[id]);
		if (hba->phys[id].kind != PM8011_TARGET_NONE)
			mask |= BIT(id);
	}
	ret = pm8011_reset_controller(hba);
	/* A disk that does not come back fails the check of its device by SCSI; the others go on. */
	if (!ret) {
		mask = pm8011_wait_disks(hba, mask);
		if (mask)
			dev_err(&hba->pdev->dev, "the disks of the PHYs %#lx are not back after the reset\n", mask);
	}
	for (id = 0; id < PM8011_MAX_PHYS; id++)
		pm8011_reset_end(&hba->phys[id]);
	pm8011_scsi_await_links(hba);
	return ret ? FAILED : SUCCESS;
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
	const struct pm8011_phy_state *phy = &pm8011_shost_hba(sdev->host)->phys[sdev_id(sdev)];

	if (phy->kind == PM8011_TARGET_SATA) {
		scsi_change_queue_depth(sdev, phy->ident.queue_depth);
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
	struct scsi_device *sdev;

	/* A device of any LUN leads to the target: a SAS device may have no LUN 0. */
	shost_for_each_device(sdev, hba->shost) {
		if (sdev_channel(sdev) == 0 && sdev_id(sdev) == id) {
			/* The end of the loop here leaves the reference to @sdev. */
			scsi_remove_target(&scsi_target(sdev)->dev);
			scsi_device_put(sdev);
			break;
		}
	}
	WRITE_ONCE(hba->phys[id].handle, 0);
	smp_store_release(&hba->phys[id].kind, PM8011_TARGET_NONE);
	atomic64_andnot(PM8011_ATA_WANT_UNQUEUED, &hba->phys[id].ata_busy);
}

/* Whether a reset is in progress, or has ended since phy->resets was @resets */
static bool pm8011_was_reset(const struct pm8011_phy_state *phy, int resets)
{
	/* Pairs with pm8011_reset_end(). */
	return atomic_read_acquire(&phy->resetting) || atomic_read(&phy->resets) != resets;
}

/* @entry was read after phy->resets, which was @resets. */
static void pm8011_rescan_phy(struct pm8011_hba *hba, unsigned int id, const struct pm8011_phy_info_entry *entry,
			      int resets)
{
	struct pm8011_phy_state *phy = &hba->phys[id];

	/* Who resets the PHY calls for another rescan after it. */
	if (pm8011_was_reset(phy, resets))
		return;
	if (phy->kind != PM8011_TARGET_NONE) {
		if (pm8011_phy_kind(hba, entry) == phy->kind &&
		    le16_to_cpu(entry->itct_handle) == READ_ONCE(phy->handle))
			return;
		/* An error does not mean another disk. */
		if (pm8011_is_same_disk(hba, id, entry) || pm8011_was_reset(phy, resets))
			return;
		dev_info(&hba->pdev->dev, "PHY %u: the disk is gone\n", id);
		pm8011_remove_target(hba, id);
	}
	pm8011_attach(hba, id, entry);
	if (phy->kind != PM8011_TARGET_NONE)
		scsi_scan_target(&hba->shost->shost_gendev, 0, id, SCAN_WILD_CARD, SCSI_SCAN_RESCAN);
}

int pm8011_scsi_rescan(struct pm8011_hba *hba)
{
	struct pm8011_phy_info_table *table;
	int resets[PM8011_MAX_PHYS];
	unsigned int id;
	int ret;

	table = kmalloc(sizeof(*table), GFP_KERNEL);
	if (!table)
		return -ENOMEM;

	mutex_lock(&hba->rescan_lock);
	for (id = 0; id < PM8011_MAX_PHYS; id++)
		resets[id] = atomic_read(&hba->phys[id].resets);
	ret = pm8011_read_phy_info(hba, table);
	for (id = 0; !ret && id < PM8011_MAX_PHYS; id++)
		pm8011_rescan_phy(hba, id, &table->entries[id], resets[id]);
	mutex_unlock(&hba->rescan_lock);
	kfree(table);
	return ret;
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

int pm8011_scsi_phy_control(struct pm8011_hba *hba, u16 phy_id, u8 action, u8 rate_mask, struct pm8011_cqe *cqe)
{
	bool is_reset = action == PM8011_PHY_LINK_RESET || action == PM8011_PHY_HARD_RESET;
	struct pm8011_phy_state *phy = &hba->phys[phy_id];
	bool done;
	int ret;

	if (is_reset)
		pm8011_reset_begin(phy);
	ret = pm8011_phy_control_cqe(hba, phy_id, action, rate_mask, cqe);
	done = !ret && pm8011_cqe_status(le16_to_cpu(cqe->status)) == PM8011_SC_OK;
	if (is_reset) {
		if (done && phy->kind != PM8011_TARGET_NONE && pm8011_wait_disks(hba, BIT(phy_id)))
			dev_warn(&hba->pdev->dev, "PHY %u: the disk is not back after the reset\n", phy_id);
		pm8011_reset_end(phy);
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

/* Runs INQUIRY with the buffers at @buf_dma and leaves the status to the caller */
static int pm8011_exec_inquiry(struct pm8011_hba *hba, u16 phy_id, dma_addr_t buf_dma, struct pm8011_cqe *cqe)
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
		.target_id = cpu_to_le16(phy_id),
		.data_len = cpu_to_le32(PM8011_INQUIRY_LEN),
		.sgl_addr = cpu_to_le64(buf_dma + offsetof(struct pm8011_identify_dma, data)),
		.aux_addr = cpu_to_le64(buf_dma + offsetof(struct pm8011_identify_dma, aux)),
	};

	memcpy(sqe.cmd, &cmd, sizeof(cmd));
	return pm8011_exec_cqe(&hba->queues[0], &sqe, cqe);
}

int pm8011_scsi_probe_disk(struct pm8011_hba *hba, u16 phy_id, enum pm8011_phy_protocol protocol, u8 *data,
			   u32 *resp_len, struct pm8011_cqe *cqe)
{
	bool is_sata = protocol == PM8011_PHY_PROTO_SATA;
	u32 len = is_sata ? PM8011_ATA_IDENT_SIZE : PM8011_INQUIRY_LEN;
	enum pm8011_target_kind kind = smp_load_acquire(&hba->phys[phy_id].kind);
	struct device *dev = &hba->pdev->dev;
	struct pm8011_identify_dma *buf;
	dma_addr_t buf_dma;
	u16 code;
	int ret;

	*resp_len = 0;
	if ((is_sata && kind == PM8011_TARGET_SAS) || (!is_sata && kind == PM8011_TARGET_SATA))
		return -EINVAL;
	buf = dma_alloc_coherent(dev, sizeof(*buf), &buf_dma, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = is_sata ? pm8011_exec_identify(hba, phy_id, buf_dma, cqe) :
			pm8011_exec_inquiry(hba, phy_id, buf_dma, cqe);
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

ssize_t pm8011_scsi_show_phys(struct pm8011_hba *hba, char *buf)
{
	struct pm8011_phy_info_table *table;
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

	len = sysfs_emit(buf, "phy link     rate protocol sas_address      invalid_dword disparity loss_of_sync reset_failed\n");
	for (id = 0; id < PM8011_MAX_PHYS; id++) {
		const struct pm8011_phy_info_entry *entry = &table->entries[id];

		len += sysfs_emit_at(buf, len, "%-3u %-8s %-4s %-8s %016llx %-13u %-9u %-12u %u\n", id,
				     pm8011_link_name(entry->link_state), pm8011_rate_name(entry->link_rate),
				     pm8011_protocol_name(entry->protocol), le64_to_cpu(entry->attached_sas_addr),
				     le32_to_cpu(entry->invalid_dword_count),
				     le32_to_cpu(entry->running_disparity_count),
				     le32_to_cpu(entry->loss_of_sync_count),
				     le32_to_cpu(entry->phy_reset_failed_count));
	}
	kfree(table);
	return len;
}

/* Nothing tells which PHYs have a disk, so the work looks at them until the time for a disk to spin up is over. */
void pm8011_link_work(struct work_struct *work)
{
	struct pm8011_hba *hba = container_of(to_delayed_work(work), struct pm8011_hba, link_work);

	if (!pm8011_disks_ready(hba))
		return;
	/* A reset of the controller fails one look at the PHYs and not the next one. */
	(void)pm8011_scsi_rescan(hba);
	if (time_before(jiffies, READ_ONCE(hba->link_deadline)))
		schedule_delayed_work(&hba->link_work, msecs_to_jiffies(PM8011_LINK_SCAN_MS));
}

void pm8011_scsi_await_links(struct pm8011_hba *hba)
{
	if (!pm8011_disks_ready(hba))
		return;
	WRITE_ONCE(hba->link_deadline, jiffies + msecs_to_jiffies(PM8011_LINK_WAIT_MS));
	schedule_delayed_work(&hba->link_work, msecs_to_jiffies(PM8011_LINK_SCAN_MS));
}

int pm8011_scsi_init(struct pm8011_hba *hba)
{
	unsigned int max_sgl = le16_to_cpu(hba->table.max_sgl_entries);
	struct device *dev = &hba->pdev->dev;
	struct pm8011_phy_info_table *table;
	struct Scsi_Host *shost;
	unsigned int id;
	int ret;

	if (!max_sgl) {
		dev_err(dev, "the firmware has disks and allows no scatter-gather list\n");
		return -EPROTO;
	}

	hba->phy_info = dma_alloc_coherent(dev, sizeof(*hba->phy_info), &hba->phy_info_dma, GFP_KERNEL);
	table = kmalloc(sizeof(*table), GFP_KERNEL);
	shost = scsi_host_alloc(&pm8011_sht, sizeof(hba));
	if (!hba->phy_info || !table || !shost) {
		ret = -ENOMEM;
		goto free;
	}
	*(struct pm8011_hba **)shost_priv(shost) = hba;
	shost->max_channel = 0;
	shost->max_id = PM8011_MAX_PHYS;
	shost->max_lun = 256;
	shost->max_cmd_len = PM8011_MAX_CDB_SIZE;
	shost->nr_hw_queues = hba->num_queues;
	shost->can_queue = hba->queues[0].num_slots - PM8011_SYNC_SLOTS;
	shost->sg_tablesize = min_t(unsigned int, max_sgl, PM8011_MAX_SGL_ENTRIES);
	shost->max_sectors = le32_to_cpu(hba->table.max_transfer_bytes) >> PM8011_SECTOR_SHIFT;

	ret = pm8011_read_phy_info(hba, table);
	if (ret)
		goto free;
	for (id = 0; id < PM8011_MAX_PHYS; id++)
		pm8011_attach(hba, id, &table->entries[id]);

	ret = scsi_add_host(shost, dev);
	if (ret) {
		dev_err(dev, "no SCSI host: %d\n", ret);
		goto free;
	}
	hba->shost = shost;
	kfree(table);
	scsi_scan_host(shost);
	/* Pairs with pm8011_disks_ready(). */
	smp_store_release(&hba->scsi_ready, true);
	return 0;

free:
	/* Another try starts from PHYs without targets. */
	for (id = 0; id < PM8011_MAX_PHYS; id++)
		hba->phys[id].kind = PM8011_TARGET_NONE;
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
	WRITE_ONCE(hba->scsi_ready, false);
	/* The work adds disks to the host. */
	cancel_delayed_work_sync(&hba->link_work);
	cancel_work_sync(&hba->aen_work);
	scsi_remove_host(hba->shost);
	/* The error handling may have started the work again before it saw the flag. */
	cancel_delayed_work_sync(&hba->link_work);
	cancel_work_sync(&hba->aen_work);
	scsi_host_put(hba->shost);
	hba->shost = NULL;
	dma_free_coherent(&hba->pdev->dev, sizeof(*hba->phy_info), hba->phy_info, hba->phy_info_dma);
	hba->phy_info = NULL;
}
