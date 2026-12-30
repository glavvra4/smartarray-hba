// SPDX-License-Identifier: GPL-2.0-only
/*
 * The character device /dev/pm8011_hba<N>: the commands of the administrator, pm8011_uapi.h.
 *
 * The caller chooses only an offset, a length, a PHY or a bank: the commands and the buffers of the DMA are made here.
 * What may be written, the firmware decides.
 *
 * A file may stay open after the controller is gone, so the device has its own lifetime: the controller holds one
 * reference and every open file another. The lock is held only while the controller works, never during an access to
 * the memory of the caller, whose page faults may take forever and would block the removal of the controller.
 */
#include <linux/align.h>
#include <linux/capability.h>
#include <linux/container_of.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/rwsem.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "pm8011_hba.h"
#include "pm8011_uapi.h"

static_assert(PM8011_UAPI_FLASH_INFO_SIZE == sizeof(struct pm8011_flash_info_data));
static_assert(PM8011_UAPI_FLASH_SWITCH_MAGIC_LEN == PM8011_FLASH_SWITCH_MAGIC_LEN);
static_assert(sizeof_field(struct pm8011_ioc_info, cfg_table) == sizeof(struct pm8011_cfg_table));
static_assert(sizeof_field(struct pm8011_ioc_identify, data) == sizeof(struct pm8011_identify_data));
static_assert(sizeof_field(struct pm8011_ioc_phy_info, table) == sizeof(struct pm8011_phy_info_table));
static_assert(sizeof_field(struct pm8011_ioc_phy_probe, data) == PM8011_ATA_IDENT_SIZE);
static_assert((int)PM8011_UAPI_STATE_LIVE == (int)PM8011_STATE_LIVE);
static_assert((int)PM8011_UAPI_STATE_FAULTED == (int)PM8011_STATE_FAULTED);
static_assert((int)PM8011_UAPI_STATE_DEGRADED == (int)PM8011_STATE_DEGRADED);
static_assert((int)PM8011_UAPI_STATE_REMOVED == (int)PM8011_STATE_REMOVED);

/* The most of the log one READ_LOG gives */
#define PM8011_LOG_READ_MAX		SZ_64K

struct pm8011_cdev {
	struct kref ref;
	struct rw_semaphore lock;	/* a command holds it for reading, the loss of @hba for writing */
	struct pm8011_hba *hba;		/* NULL after pm8011_cdev_remove() */
	bool registered;
	struct miscdevice misc;
	int id;
	char name[24];
};

/* The number is free again only after the last file is closed. */
static DEFINE_IDA(pm8011_cdev_ida);

static void pm8011_cdev_free(struct kref *ref)
{
	struct pm8011_cdev *cdev = container_of(ref, struct pm8011_cdev, ref);

	ida_free(&pm8011_cdev_ida, cdev->id);
	kfree(cdev);
}

/* Keeps the controller in place until pm8011_cdev_leave(). Returns it in any of its states, or an ERR_PTR(). */
static struct pm8011_hba *pm8011_cdev_enter(struct pm8011_cdev *cdev)
{
	if (down_read_interruptible(&cdev->lock))
		return ERR_PTR(-ERESTARTSYS);
	if (cdev->hba && pci_device_is_present(cdev->hba->pdev))
		return cdev->hba;
	up_read(&cdev->lock);
	return ERR_PTR(-ENODEV);
}

static void pm8011_cdev_leave(struct pm8011_cdev *cdev)
{
	up_read(&cdev->lock);
}

/* The same for a command that changes something: one at a time, until pm8011_cdev_leave_admin(). */
static struct pm8011_hba *pm8011_cdev_enter_admin(struct pm8011_cdev *cdev)
{
	struct pm8011_hba *hba = pm8011_cdev_enter(cdev);

	if (IS_ERR(hba) || !mutex_lock_interruptible(&hba->admin_lock))
		return hba;
	pm8011_cdev_leave(cdev);
	return ERR_PTR(-ERESTARTSYS);
}

static void pm8011_cdev_leave_admin(struct pm8011_cdev *cdev, struct pm8011_hba *hba)
{
	mutex_unlock(&hba->admin_lock);
	pm8011_cdev_leave(cdev);
}

/* Whether the queues take a command that needs one of the capabilities; 0 for a command every firmware has */
static int pm8011_cdev_check(const struct pm8011_hba *hba, u64 caps)
{
	if (!pm8011_is_live(hba))
		return -ENODEV;
	return caps && !pm8011_has_cap(hba, caps) ? -EOPNOTSUPP : 0;
}

static void pm8011_cdev_decode(const struct pm8011_cqe *cqe, u32 *fw_status, u32 *fw_detail)
{
	*fw_status = pm8011_cqe_status(le16_to_cpu(cqe->status));
	*fw_detail = le32_to_cpu(cqe->detail);
}

/*
 * Runs a command with a direct buffer of sqe->data_len bytes, or without one when it is 0. @buf is memory of the
 * kernel; the direction in the flags tells whether the controller reads or fills it. It is filled only when @fw_status
 * is PM8011_SC_OK. @caps is that of pm8011_cdev_check().
 *
 * Returns 0 when the controller has completed the command, whatever its status is.
 */
static int pm8011_cdev_exec(struct pm8011_cdev *cdev, u64 caps, struct pm8011_sqe *sqe, void *buf, u32 *fw_status,
			    u32 *fw_detail)
{
	const u16 direction = le16_to_cpu(sqe->flags);
	const u32 len = le32_to_cpu(sqe->data_len);
	struct pm8011_cqe cqe;
	struct pm8011_hba *hba;
	dma_addr_t dma = 0;
	void *dma_buf = NULL;
	int ret;

	hba = pm8011_cdev_enter_admin(cdev);
	if (IS_ERR(hba))
		return PTR_ERR(hba);
	ret = pm8011_cdev_check(hba, caps);
	if (ret)
		goto unlock;
	if (len > le32_to_cpu(hba->table.max_transfer_bytes)) {
		ret = -EINVAL;
		goto unlock;
	}

	if (len) {
		dma_buf = dma_alloc_coherent(&hba->pdev->dev, len, &dma, GFP_KERNEL);
		if (!dma_buf) {
			ret = -ENOMEM;
			goto unlock;
		}
		sqe->sgl_addr = cpu_to_le64(dma);
		if (direction == PM8011_SQE_DIR_TO_DEVICE)
			memcpy(dma_buf, buf, len);
	}

	ret = pm8011_exec_cqe(&hba->queues[0], sqe, &cqe);
	if (ret)
		goto free;
	pm8011_cdev_decode(&cqe, fw_status, fw_detail);
	if (*fw_status == PM8011_SC_OK && direction == PM8011_SQE_DIR_FROM_DEVICE) {
		if (cqe.residual)
			ret = -EIO;
		else
			memcpy(buf, dma_buf, len);
	}
free:
	if (dma_buf)
		dma_free_coherent(&hba->pdev->dev, len, dma_buf, dma);
unlock:
	pm8011_cdev_leave_admin(cdev, hba);
	return ret;
}

static long pm8011_ioctl_get_info(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_info resp = { .uapi_version = PM8011_UAPI_VERSION };
	struct pm8011_hba *hba = pm8011_cdev_enter(cdev);
	struct pci_dev *pdev;

	if (IS_ERR(hba))
		return PTR_ERR(hba);
	pdev = hba->pdev;
	resp.state = READ_ONCE(hba->state);
	if (pm8011_has_cap(hba, PM8011_CAP_LOG_RING) && hba->log)
		resp.flags |= PM8011_UAPI_INFO_HAS_LOG;
	if (READ_ONCE(hba->scsi_ready))
		resp.flags |= PM8011_UAPI_INFO_SCSI_READY;
	resp.dma_mask_bits = hba->dma_mask_bits;
	resp.scratchpad = pm8011_read_state(hba);
	resp.pci_domain = pci_domain_nr(pdev->bus);
	resp.pci_bus = pdev->bus->number;
	resp.pci_dev = PCI_SLOT(pdev->devfn);
	resp.pci_fn = PCI_FUNC(pdev->devfn);
	__ioread32_copy(resp.cfg_table, hba->cfg, sizeof(resp.cfg_table) / sizeof(u32));
	pm8011_cdev_leave(cdev);
	return copy_to_user(uarg, &resp, sizeof(resp)) ? -EFAULT : 0;
}

static long pm8011_ioctl_read_log(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_log_snapshot snapshot;
	struct pm8011_ioc_log req;
	struct pm8011_hba *hba;
	size_t len;
	long ret;
	u8 *text;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (!req.buf_ptr || !req.buf_len || req._pad || req._pad2)
		return -EINVAL;
	len = min_t(size_t, req.buf_len, PM8011_LOG_READ_MAX);
	text = kvmalloc(len, GFP_KERNEL);
	if (!text)
		return -ENOMEM;

	hba = pm8011_cdev_enter(cdev);
	if (IS_ERR(hba)) {
		ret = PTR_ERR(hba);
		goto free;
	}
	ret = pm8011_has_cap(hba, PM8011_CAP_LOG_RING) ? pm8011_read_log(hba, text, len, &snapshot) : -EOPNOTSUPP;
	pm8011_cdev_leave(cdev);
	if (ret < 0)
		goto free;

	req.flags = snapshot.flags;
	req.capacity = snapshot.capacity;
	req.write_pos = snapshot.write_pos;
	req.text_len = ret;
	req.overwritten = snapshot.overwritten;
	ret = 0;
	if (copy_to_user(u64_to_user_ptr(req.buf_ptr), text, req.text_len) || copy_to_user(uarg, &req, sizeof(req)))
		ret = -EFAULT;
free:
	kvfree(text);
	return ret;
}

static long pm8011_ioctl_identify(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_identify resp = { 0 };
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_IDENTIFY_CONTROLLER),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
		.data_len = cpu_to_le32(sizeof(resp.data)),
	};
	int ret;

	ret = pm8011_cdev_exec(cdev, 0, &sqe, resp.data, &resp.fw_status, &resp.fw_detail);
	if (ret)
		return ret;
	return copy_to_user(uarg, &resp, sizeof(resp)) ? -EFAULT : 0;
}

static long pm8011_ioctl_echo_dma(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_echo req;
	struct pm8011_hba *hba;
	struct pm8011_cqe cqe = { 0 };
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (!req.len || req._pad)
		return -EINVAL;
	hba = pm8011_cdev_enter_admin(cdev);
	if (IS_ERR(hba))
		return PTR_ERR(hba);
	ret = pm8011_cdev_check(hba, PM8011_CAP_ECHO_DMA);
	if (!ret && req.len > le32_to_cpu(hba->table.max_transfer_bytes))
		ret = -EINVAL;
	if (!ret)
		ret = pm8011_cmd_echo_dma(&hba->queues[0], req.len, req.seed, &cqe);
	pm8011_cdev_leave_admin(cdev, hba);
	if (ret && ret != -EIO)
		return ret;
	pm8011_cdev_decode(&cqe, &req.fw_status, &req.fw_detail);
	req.crc32 = le32_to_cpu(cqe.residual);
	if (copy_to_user(uarg, &req, sizeof(req)))
		return -EFAULT;
	return ret;
}

static long pm8011_ioctl_phy_info(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_phy_info resp = { 0 };
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_PHY_INFO),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
		.data_len = cpu_to_le32(sizeof(resp.table)),
	};
	int ret;

	ret = pm8011_cdev_exec(cdev, PM8011_CAP_SAS_STP | PM8011_CAP_SAS_SSP, &sqe, resp.table, &resp.fw_status,
			       &resp.fw_detail);
	if (ret)
		return ret;
	return copy_to_user(uarg, &resp, sizeof(resp)) ? -EFAULT : 0;
}

/* pm8011_cdev_check() for a command to a PHY, which the SCSI host must know about */
static int pm8011_cdev_check_disks(const struct pm8011_hba *hba)
{
	int ret = pm8011_cdev_check(hba, PM8011_CAP_SAS_STP | PM8011_CAP_SAS_SSP);

	if (ret)
		return ret;
	return pm8011_disks_ready(hba) ? 0 : -ENODEV;
}

static bool pm8011_is_phy_action(u32 action)
{
	switch (action) {
	case PM8011_PHY_LINK_RESET:
	case PM8011_PHY_HARD_RESET:
	case PM8011_PHY_DISABLE:
	case PM8011_PHY_ENABLE:
	case PM8011_PHY_CLEAR_COUNTERS:
		return true;
	default:
		return false;
	}
}

static long pm8011_ioctl_phy_control(struct pm8011_cdev *cdev, void __user *uarg)
{
	const u32 rates = PM8011_RATE_MASK_1_5_GBPS | PM8011_RATE_MASK_3_0_GBPS | PM8011_RATE_MASK_6_0_GBPS;
	struct pm8011_ioc_phy_control req;
	struct pm8011_hba *hba;
	struct pm8011_cqe cqe;
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (req.phy_id >= PM8011_MAX_PHYS || !pm8011_is_phy_action(req.action) || (req.rate_mask & ~rates) || req._pad)
		return -EINVAL;
	hba = pm8011_cdev_enter_admin(cdev);
	if (IS_ERR(hba))
		return PTR_ERR(hba);
	ret = pm8011_cdev_check_disks(hba);
	if (!ret)
		ret = pm8011_scsi_phy_control(hba, req.phy_id, req.action, req.rate_mask, &cqe);
	pm8011_cdev_leave_admin(cdev, hba);
	if (ret)
		return ret;
	pm8011_cdev_decode(&cqe, &req.fw_status, &req.fw_detail);
	return copy_to_user(uarg, &req, sizeof(req)) ? -EFAULT : 0;
}

static long pm8011_ioctl_probe_disk(struct pm8011_cdev *cdev, void __user *uarg)
{
	enum pm8011_phy_protocol protocol;
	struct pm8011_ioc_phy_probe req;
	struct pm8011_hba *hba;
	struct pm8011_cqe cqe;
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	switch (req.protocol) {
	case PM8011_UAPI_PROBE_SATA_IDENTIFY:
		protocol = PM8011_PHY_PROTO_SATA;
		break;
	case PM8011_UAPI_PROBE_SAS_INQUIRY:
		protocol = PM8011_PHY_PROTO_SAS_SSP;
		break;
	default:
		return -EINVAL;
	}
	if (req.phy_id > PM8011_MAX_HANDLE || req._pad)
		return -EINVAL;
	memset(req.data, 0, sizeof(req.data));

	hba = pm8011_cdev_enter_admin(cdev);
	if (IS_ERR(hba))
		return PTR_ERR(hba);
	ret = pm8011_cdev_check_disks(hba);
	if (!ret)
		ret = pm8011_scsi_probe_disk(hba, req.phy_id, protocol, req.data, &req.resp_len, &cqe);
	pm8011_cdev_leave_admin(cdev, hba);
	if (ret)
		return ret;
	pm8011_cdev_decode(&cqe, &req.fw_status, &req.fw_detail);
	return copy_to_user(uarg, &req, sizeof(req)) ? -EFAULT : 0;
}

static long pm8011_ioctl_target_list(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_target_list req;
	struct pm8011_hba *hba;
	struct pm8011_cqe cqe = { 0 };
	u32 written = 0;
	void *buf;
	long ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (!req.buf_ptr || req.buf_len < sizeof(struct pm8011_target_list_header) ||
	    req.buf_len > PM8011_TARGET_LIST_BUF_SIZE)
		return -EINVAL;

	buf = kvmalloc(req.buf_len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	hba = pm8011_cdev_enter_admin(cdev);
	if (IS_ERR(hba)) {
		ret = PTR_ERR(hba);
		goto free;
	}
	ret = pm8011_cdev_check(hba, PM8011_CAP_EXPANDER);
	if (!ret)
		ret = pm8011_cmd_target_list(hba, buf, req.buf_len, &cqe, &written);
	pm8011_cdev_leave_admin(cdev, hba);
	if (ret)
		goto free;

	pm8011_cdev_decode(&cqe, &req.fw_status, &req.fw_detail);
	req.written_len = req.fw_status == PM8011_SC_OK ? written : 0;
	if ((req.written_len && copy_to_user(u64_to_user_ptr(req.buf_ptr), buf, req.written_len)) ||
	    copy_to_user(uarg, &req, sizeof(req)))
		ret = -EFAULT;
free:
	kvfree(buf);
	return ret;
}

static long pm8011_ioctl_target_reset(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_target_reset req;
	struct pm8011_hba *hba;
	struct pm8011_cqe cqe = { 0 };
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (req.target_handle < PM8011_MIN_HANDLE || req.target_handle > PM8011_MAX_HANDLE)
		return -EINVAL;
	if (req.action != PM8011_TARGET_LINK_RESET && req.action != PM8011_TARGET_HARD_RESET)
		return -EINVAL;

	hba = pm8011_cdev_enter_admin(cdev);
	if (IS_ERR(hba))
		return PTR_ERR(hba);
	ret = pm8011_cdev_check(hba, PM8011_CAP_EXPANDER);
	if (!ret) {
		ret = pm8011_disks_ready(hba) ?
			      pm8011_scsi_target_reset(hba, req.target_handle, req.action, &cqe) :
			      pm8011_cmd_target_reset(hba, req.target_handle, req.action, &cqe);
	}
	pm8011_cdev_leave_admin(cdev, hba);
	if (ret)
		return ret;
	pm8011_cdev_decode(&cqe, &req.fw_status, &req.fw_detail);
	return copy_to_user(uarg, &req, sizeof(req)) ? -EFAULT : 0;
}

/* Loads the microcode and starts the disks it makes possible */
static int pm8011_cdev_load_wcs(struct pm8011_hba *hba, const u8 *microcode, struct pm8011_cqe *cqe)
{
	int ret;

	if (!pm8011_is_live(hba) || !hba->num_queues || !hba->queues)
		return -ENODEV;
	if (READ_ONCE(hba->scsi_ready))
		return -EBUSY;
	/* If WCS was already loaded on an earlier attempt whose start_disks failed, finish starting disks. */
	if (pm8011_has_disks(hba) && !hba->shost) {
		memset(cqe, 0, sizeof(*cqe));
		/* The answer is that of the attempt which has loaded it. */
		cqe->residual = cpu_to_le32(hba->wcs_crc32);
		return pm8011_start_disks(hba);
	}
	ret = pm8011_cdev_check(hba, PM8011_CAP_LOAD_WCS);
	if (ret)
		return ret;
	ret = pm8011_cmd_load_wcs(hba, microcode, cqe);
	if (ret || pm8011_cqe_status(le16_to_cpu(cqe->status)) != PM8011_SC_OK || !pm8011_has_disks(hba))
		return ret;
	return pm8011_start_disks(hba);
}

static long pm8011_ioctl_load_wcs(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_load_wcs req;
	struct pm8011_hba *hba;
	struct pm8011_cqe cqe;
	u8 *microcode;
	long ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (!req.buf_ptr || req.buf_len != PM8011_WCS_SIZE || req._pad)
		return -EINVAL;
	microcode = memdup_user(u64_to_user_ptr(req.buf_ptr), PM8011_WCS_SIZE);
	if (IS_ERR(microcode))
		return PTR_ERR(microcode);

	hba = pm8011_cdev_enter_admin(cdev);
	if (IS_ERR(hba)) {
		ret = PTR_ERR(hba);
		goto free;
	}
	ret = pm8011_cdev_load_wcs(hba, microcode, &cqe);
	req.capabilities = lower_32_bits((u64)atomic64_read(&hba->capabilities));
	pm8011_cdev_leave_admin(cdev, hba);
	if (ret)
		goto free;
	pm8011_cdev_decode(&cqe, &req.fw_status, &req.fw_detail);
	req.crc32 = le32_to_cpu(cqe.residual);
	if (copy_to_user(uarg, &req, sizeof(req)))
		ret = -EFAULT;
free:
	kfree(microcode);
	return ret;
}

static long pm8011_ioctl_emergency_switch(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_emergency_switch req;
	struct pm8011_hba *hba;
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if ((req.bank != 1 && req.bank != 2) || memcmp(req.magic, PM8011_FLASH_SWITCH_MAGIC, sizeof(req.magic)) ||
	    req._pad)
		return -EINVAL;
	hba = pm8011_cdev_enter_admin(cdev);
	if (IS_ERR(hba))
		return PTR_ERR(hba);
	ret = pm8011_emergency_switch(hba, req.bank, &req.last_error, &req.fw_state);
	pm8011_cdev_leave_admin(cdev, hba);
	if (ret)
		return ret;
	return copy_to_user(uarg, &req, sizeof(req)) ? -EFAULT : 0;
}

static long pm8011_ioctl_flash_info(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_flash_info resp = { 0 };
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_FLASH_INFO),
		.flags = cpu_to_le16(PM8011_SQE_DIR_FROM_DEVICE),
		.data_len = cpu_to_le32(sizeof(resp.data)),
	};
	int ret;

	ret = pm8011_cdev_exec(cdev, PM8011_CAP_FLASH_OPS, &sqe, resp.data, &resp.fw_status, &resp.fw_detail);
	if (ret)
		return ret;
	return copy_to_user(uarg, &resp, sizeof(resp)) ? -EFAULT : 0;
}

/* The commands of a read and of a write differ in the opcode and the direction. */
static int pm8011_cdev_flash_rw(struct pm8011_cdev *cdev, struct pm8011_ioc_flash_rw *req, u16 opcode, u16 direction,
				void *buf)
{
	const struct pm8011_flash_rw_params params = { .offset = cpu_to_le32(req->offset) };
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(opcode),
		.flags = cpu_to_le16(direction),
		.data_len = cpu_to_le32(req->len),
	};

	memcpy(sqe.cmd, &params, sizeof(params));
	return pm8011_cdev_exec(cdev, PM8011_CAP_FLASH_OPS, &sqe, buf, &req->fw_status, &req->fw_detail);
}

static long pm8011_ioctl_flash_read(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_flash_rw req = { 0 };
	long ret;
	void *buf;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (!req.len || req.len > PM8011_FLASH_SECTOR_SIZE || req.offset > PM8011_FLASH_SIZE ||
	    req.len > PM8011_FLASH_SIZE - req.offset || !req.buf_ptr)
		return -EINVAL;

	buf = kvmalloc(req.len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = pm8011_cdev_flash_rw(cdev, &req, PM8011_OP_FLASH_READ, PM8011_SQE_DIR_FROM_DEVICE, buf);
	if (ret)
		goto free;
	/* After a failure of the command the buffer has never been filled. */
	if ((req.fw_status == PM8011_SC_OK && copy_to_user(u64_to_user_ptr(req.buf_ptr), buf, req.len)) ||
	    copy_to_user(uarg, &req, sizeof(req)))
		ret = -EFAULT;
free:
	kvfree(buf);
	return ret;
}

static long pm8011_ioctl_flash_write_sector(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_flash_rw req = { 0 };
	long ret;
	void *buf;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if (req.len != PM8011_FLASH_SECTOR_SIZE || !IS_ALIGNED(req.offset, PM8011_FLASH_SECTOR_SIZE) ||
	    req.offset >= PM8011_FLASH_SIZE || !req.buf_ptr)
		return -EINVAL;

	buf = kvmalloc(req.len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (copy_from_user(buf, u64_to_user_ptr(req.buf_ptr), req.len)) {
		ret = -EFAULT;
		goto free;
	}
	ret = pm8011_cdev_flash_rw(cdev, &req, PM8011_OP_FLASH_WRITE_SECTOR, PM8011_SQE_DIR_TO_DEVICE, buf);
	if (!ret && copy_to_user(uarg, &req, sizeof(req)))
		ret = -EFAULT;
free:
	kvfree(buf);
	return ret;
}

static long pm8011_ioctl_flash_switch_bank(struct pm8011_cdev *cdev, void __user *uarg)
{
	struct pm8011_ioc_flash_switch req = { 0 };
	struct pm8011_flash_switch_params params = { 0 };
	struct pm8011_sqe sqe = {
		.opcode = cpu_to_le16(PM8011_OP_FLASH_SWITCH_BANK),
		.flags = cpu_to_le16(PM8011_SQE_DIR_NONE),
	};
	int ret;

	if (copy_from_user(&req, uarg, sizeof(req)))
		return -EFAULT;
	if ((req.target_bank != 1 && req.target_bank != 2) ||
	    memcmp(req.magic, PM8011_FLASH_SWITCH_MAGIC, PM8011_FLASH_SWITCH_MAGIC_LEN) ||
	    req.magic[PM8011_FLASH_SWITCH_MAGIC_LEN])
		return -EINVAL;

	params.target_bank = (u8)req.target_bank;
	memcpy(params.magic, req.magic, sizeof(params.magic));
	memcpy(sqe.cmd, &params, sizeof(params));
	ret = pm8011_cdev_exec(cdev, PM8011_CAP_FLASH_OPS, &sqe, NULL, &req.fw_status, &req.fw_detail);
	if (ret)
		return ret;
	return copy_to_user(uarg, &req, sizeof(req)) ? -EFAULT : 0;
}

static long pm8011_cdev_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct pm8011_cdev *cdev = file->private_data;
	void __user *uarg = (void __user *)arg;

	/* An open file can be passed to another process, SCM_RIGHTS of unix(7), so the check of open() is not enough. */
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;

	switch (cmd) {
	case PM8011_IOC_FLASH_INFO:
		return pm8011_ioctl_flash_info(cdev, uarg);
	case PM8011_IOC_FLASH_READ:
		return pm8011_ioctl_flash_read(cdev, uarg);
	case PM8011_IOC_FLASH_WRITE_SECTOR:
		return pm8011_ioctl_flash_write_sector(cdev, uarg);
	case PM8011_IOC_FLASH_SWITCH_BANK:
		return pm8011_ioctl_flash_switch_bank(cdev, uarg);
	case PM8011_IOC_GET_INFO:
		return pm8011_ioctl_get_info(cdev, uarg);
	case PM8011_IOC_READ_LOG:
		return pm8011_ioctl_read_log(cdev, uarg);
	case PM8011_IOC_IDENTIFY:
		return pm8011_ioctl_identify(cdev, uarg);
	case PM8011_IOC_ECHO_DMA:
		return pm8011_ioctl_echo_dma(cdev, uarg);
	case PM8011_IOC_PHY_INFO:
		return pm8011_ioctl_phy_info(cdev, uarg);
	case PM8011_IOC_PHY_CONTROL:
		return pm8011_ioctl_phy_control(cdev, uarg);
	case PM8011_IOC_LOAD_WCS:
		return pm8011_ioctl_load_wcs(cdev, uarg);
	case PM8011_IOC_PHY_PROBE_DISK:
		return pm8011_ioctl_probe_disk(cdev, uarg);
	case PM8011_IOC_EMERGENCY_SWITCH_BANK:
		return pm8011_ioctl_emergency_switch(cdev, uarg);
	case PM8011_IOC_TARGET_LIST:
		return pm8011_ioctl_target_list(cdev, uarg);
	case PM8011_IOC_TARGET_RESET:
		return pm8011_ioctl_target_reset(cdev, uarg);
	default:
		return -ENOTTY;
	}
}

/*
 * misc_open() calls this under the mutex that misc_deregister() takes, so the reference of the controller still holds
 * the device here. For the same reason the lock of the device must not be taken here.
 */
static int pm8011_cdev_open(struct inode *inode, struct file *file)
{
	struct pm8011_cdev *cdev = container_of(file->private_data, struct pm8011_cdev, misc);

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	kref_get(&cdev->ref);
	file->private_data = cdev;
	return nonseekable_open(inode, file);
}

static int pm8011_cdev_release(struct inode *inode, struct file *file)
{
	struct pm8011_cdev *cdev = file->private_data;

	kref_put(&cdev->ref, pm8011_cdev_free);
	return 0;
}

static const struct file_operations pm8011_cdev_fops = {
	.owner = THIS_MODULE,
	.open = pm8011_cdev_open,
	.release = pm8011_cdev_release,
	.unlocked_ioctl = pm8011_cdev_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

int pm8011_cdev_alloc(struct pm8011_hba *hba)
{
	struct pm8011_cdev *cdev;
	int ret;

	cdev = kzalloc(sizeof(*cdev), GFP_KERNEL);
	if (!cdev)
		return -ENOMEM;
	kref_init(&cdev->ref);
	init_rwsem(&cdev->lock);
	cdev->hba = hba;

	cdev->id = ida_alloc(&pm8011_cdev_ida, GFP_KERNEL);
	if (cdev->id < 0) {
		ret = cdev->id;
		kfree(cdev);
		return ret;
	}
	/* The buffer has room for every int. */
	snprintf(cdev->name, sizeof(cdev->name), "pm8011_hba%d", cdev->id);
	cdev->misc.minor = MISC_DYNAMIC_MINOR;
	cdev->misc.name = cdev->name;
	cdev->misc.fops = &pm8011_cdev_fops;
	cdev->misc.parent = &hba->pdev->dev;
	cdev->misc.mode = 0600;
	hba->cdev = cdev;
	hba->id = cdev->id;
	return 0;
}

int pm8011_cdev_register(struct pm8011_hba *hba)
{
	int ret = misc_register(&hba->cdev->misc);

	hba->cdev->registered = !ret;
	return ret;
}

void pm8011_cdev_remove(struct pm8011_hba *hba)
{
	struct pm8011_cdev *cdev = hba->cdev;

	if (!cdev)
		return;
	hba->cdev = NULL;
	/* After this nobody opens the device; the files that are open lose the controller below. */
	if (cdev->registered)
		misc_deregister(&cdev->misc);
	down_write(&cdev->lock);
	cdev->hba = NULL;
	up_write(&cdev->lock);
	kref_put(&cdev->ref, pm8011_cdev_free);
}

void pm8011_cdev_exit(void)
{
	ida_destroy(&pm8011_cdev_ida);
}
