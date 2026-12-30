/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The interface of the character device /dev/pm8011_hba<N>: the commands of the administrator.
 *
 * The Rust side is driver/vfio/src/sys.rs; a change of one changes the other. The header also builds in userspace, for
 * tests/test_proto_abi.c. The numbers are in the byte order of the CPU, except for the data of the controller: the
 * fields data, table and cfg_table are as pm8011_proto.h describes them. The fields _pad and reserved are 0 both ways.
 */
#ifndef PM8011_UAPI_H
#define PM8011_UAPI_H

#ifdef __KERNEL__
#include <linux/build_bug.h>
#include <linux/ioctl.h>
#include <linux/stddef.h>
#include <linux/types.h>
#else
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/ioctl.h>

typedef uint8_t __u8;
typedef uint32_t __u32;
typedef uint64_t __u64;
#endif

#define PM8011_IOC_MAGIC			'P'

/* The size of struct pm8011_flash_info_data */
#define PM8011_UAPI_FLASH_INFO_SIZE		64
/* The bytes "SWB" at the start of pm8011_ioc_flash_switch.magic */
#define PM8011_UAPI_FLASH_SWITCH_MAGIC_LEN	3

/*
 * An ioctl returns 0 when the controller has completed the command, even with a failure: fw_status is a value of enum
 * pm8011_status_code, fw_detail is pm8011_cqe.detail. After a negative error neither is valid.
 */

struct pm8011_ioc_flash_info {
	__u32 fw_status;
	__u32 fw_detail;
	__u8 data[PM8011_UAPI_FLASH_INFO_SIZE];	/* struct pm8011_flash_info_data; zeros after a failure */
};

/* A read of 1 to 65536 bytes inside of the flash, or a write of one whole sector */
struct pm8011_ioc_flash_rw {
	__u32 offset;
	__u32 len;
	__u64 buf_ptr;				/* the buffer of the caller */
	__u32 fw_status;
	__u32 fw_detail;
};

struct pm8011_ioc_flash_switch {
	__u32 target_bank;			/* 1 or 2 */
	__u8 magic[4];				/* "SWB"; the last byte is reserved and must be 0 */
	__u32 fw_status;
	__u32 fw_detail;
};

/* pm8011_ioc_info.uapi_version: 1 had only the commands of the flash, and no way to ask */
#define PM8011_UAPI_VERSION			2

/* pm8011_ioc_info.state */
enum pm8011_uapi_state {
	PM8011_UAPI_STATE_LIVE		= 0,
	PM8011_UAPI_STATE_FAULTED	= 1,	/* stopped after a failure; a reset of the host may start it */
	PM8011_UAPI_STATE_DEGRADED	= 2,	/* never started: only GET_INFO, READ_LOG and EMERGENCY_SWITCH_BANK */
	PM8011_UAPI_STATE_REMOVED	= 3,
};

/* pm8011_ioc_info.flags */
#define PM8011_UAPI_INFO_HAS_LOG		(1u << 0)
#define PM8011_UAPI_INFO_SCSI_READY		(1u << 1)

/* pm8011_ioc_phy_probe.protocol */
#define PM8011_UAPI_PROBE_SATA_IDENTIFY		1
#define PM8011_UAPI_PROBE_SAS_INQUIRY		2

/* Works in every state, as READ_LOG does */
struct pm8011_ioc_info {
	__u32 uapi_version;
	__u32 state;				/* enum pm8011_uapi_state */
	__u32 flags;
	__u32 dma_mask_bits;
	__u32 scratchpad;			/* the state of the firmware */
	__u32 pci_domain;
	__u8 pci_bus;
	__u8 pci_dev;
	__u8 pci_fn;
	__u8 _pad;
	__u32 reserved;
	__u8 cfg_table[256];			/* struct pm8011_cfg_table as it is now */
};

struct pm8011_ioc_log {
	__u64 buf_ptr;				/* gets the newest text, the oldest byte first */
	__u32 buf_len;
	__u32 _pad;
	__u32 flags;				/* PM8011_LOG_FLAG_* */
	__u32 capacity;
	__u32 write_pos;
	__u32 text_len;
	__u32 overwritten;			/* 1: the firmware has printed during the copy */
	__u32 _pad2;
};

struct pm8011_ioc_identify {
	__u32 fw_status;
	__u32 fw_detail;
	__u8 data[256];				/* struct pm8011_identify_data */
};

struct pm8011_ioc_echo {
	__u32 len;
	__u32 seed;
	__u32 fw_status;
	__u32 fw_detail;
	__u32 crc32;				/* the driver has compared it and the data */
	__u32 _pad;
};

struct pm8011_ioc_phy_info {
	__u32 fw_status;
	__u32 fw_detail;
	__u8 table[512];			/* struct pm8011_phy_info_table */
};

struct pm8011_ioc_phy_control {
	__u32 phy_id;
	__u32 action;				/* enum pm8011_phy_action */
	__u32 rate_mask;			/* PM8011_RATE_MASK_*; 0 keeps the present rates */
	__u32 fw_status;
	__u32 fw_detail;
	__u32 _pad;
};

/* -EBUSY when the controller has its disks already */
struct pm8011_ioc_load_wcs {
	__u64 buf_ptr;
	__u32 buf_len;				/* PM8011_WCS_SIZE */
	__u32 fw_status;
	__u32 fw_detail;
	__u32 crc32;
	__u32 capabilities;			/* the low half of the new ones */
	__u32 _pad;
};

struct pm8011_ioc_phy_probe {
	__u32 phy_id;
	__u32 protocol;				/* PM8011_UAPI_PROBE_* */
	__u32 fw_status;
	__u32 fw_detail;
	__u32 resp_len;
	__u32 _pad;
	__u8 data[512];				/* the answer, or the sense data after an error of a SAS disk */
};

/* -EBUSY when the controller has disks. Afterwards the queues are stopped, whatever the result. */
struct pm8011_ioc_emergency_switch {
	__u8 bank;				/* 1 or 2 */
	__u8 magic[3];				/* "SWB" */
	__u32 last_error;			/* 0 or enum pm8011_emergency_switch_error */
	__u32 fw_state;
	__u32 _pad;
};

struct pm8011_ioc_target_list {
	__u64 buf_ptr;				/* userspace buffer for pm8011_target_list_header + entries */
	__u32 buf_len;				/* >= 16, <= 8192 */
	__u32 written_len;			/* bytes copied to buf_ptr */
	__u32 fw_status;
	__u32 fw_detail;
};

struct pm8011_ioc_target_reset {
	__u32 target_handle;			/* ITCT handle (8..255) */
	__u32 action;				/* enum pm8011_target_reset_action (1=link, 2=hard) */
	__u32 fw_status;
	__u32 fw_detail;
};

#define PM8011_IOC_GET_INFO		_IOR(PM8011_IOC_MAGIC, 0x05, struct pm8011_ioc_info)
#define PM8011_IOC_READ_LOG		_IOWR(PM8011_IOC_MAGIC, 0x06, struct pm8011_ioc_log)
#define PM8011_IOC_IDENTIFY		_IOR(PM8011_IOC_MAGIC, 0x07, struct pm8011_ioc_identify)
#define PM8011_IOC_ECHO_DMA		_IOWR(PM8011_IOC_MAGIC, 0x08, struct pm8011_ioc_echo)
#define PM8011_IOC_PHY_INFO		_IOR(PM8011_IOC_MAGIC, 0x09, struct pm8011_ioc_phy_info)
#define PM8011_IOC_PHY_CONTROL		_IOWR(PM8011_IOC_MAGIC, 0x0a, struct pm8011_ioc_phy_control)
#define PM8011_IOC_LOAD_WCS		_IOWR(PM8011_IOC_MAGIC, 0x0b, struct pm8011_ioc_load_wcs)
#define PM8011_IOC_PHY_PROBE_DISK	_IOWR(PM8011_IOC_MAGIC, 0x0c, struct pm8011_ioc_phy_probe)
#define PM8011_IOC_EMERGENCY_SWITCH_BANK _IOWR(PM8011_IOC_MAGIC, 0x0d, struct pm8011_ioc_emergency_switch)
#define PM8011_IOC_TARGET_LIST		_IOWR(PM8011_IOC_MAGIC, 0x0e, struct pm8011_ioc_target_list)
#define PM8011_IOC_TARGET_RESET		_IOWR(PM8011_IOC_MAGIC, 0x0f, struct pm8011_ioc_target_reset)

#define PM8011_IOC_FLASH_INFO		_IOR(PM8011_IOC_MAGIC, 0x01, struct pm8011_ioc_flash_info)
#define PM8011_IOC_FLASH_READ		_IOWR(PM8011_IOC_MAGIC, 0x02, struct pm8011_ioc_flash_rw)
#define PM8011_IOC_FLASH_WRITE_SECTOR	_IOWR(PM8011_IOC_MAGIC, 0x03, struct pm8011_ioc_flash_rw)
#define PM8011_IOC_FLASH_SWITCH_BANK	_IOWR(PM8011_IOC_MAGIC, 0x04, struct pm8011_ioc_flash_switch)

#define PM8011_UAPI_ASSERT_SIZE(type, size) \
	static_assert(sizeof(struct type) == (size), "size of " #type)
#define PM8011_UAPI_ASSERT_OFFSET(type, field, offset) \
	static_assert(offsetof(struct type, field) == (offset), "offset of " #type "." #field)

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_flash_info, 72);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_info, fw_status, 0);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_info, fw_detail, 4);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_info, data, 8);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_flash_rw, 24);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_rw, offset, 0);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_rw, len, 4);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_rw, buf_ptr, 8);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_rw, fw_status, 16);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_rw, fw_detail, 20);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_flash_switch, 16);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_switch, target_bank, 0);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_switch, magic, 4);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_switch, fw_status, 8);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_flash_switch, fw_detail, 12);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_info, 288);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_info, scratchpad, 16);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_info, pci_bus, 24);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_info, reserved, 28);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_info, cfg_table, 32);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_log, 40);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_log, buf_len, 8);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_log, flags, 16);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_log, text_len, 28);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_log, overwritten, 32);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_identify, 264);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_identify, data, 8);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_echo, 24);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_echo, fw_status, 8);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_echo, crc32, 16);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_phy_info, 520);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_phy_info, table, 8);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_phy_control, 24);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_phy_control, rate_mask, 8);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_phy_control, fw_status, 12);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_load_wcs, 32);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_load_wcs, fw_status, 12);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_load_wcs, capabilities, 24);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_phy_probe, 536);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_phy_probe, resp_len, 16);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_phy_probe, data, 24);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_emergency_switch, 16);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_emergency_switch, magic, 1);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_emergency_switch, last_error, 4);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_emergency_switch, fw_state, 8);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_target_list, 24);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_list, buf_ptr, 0);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_list, buf_len, 8);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_list, written_len, 12);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_list, fw_status, 16);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_list, fw_detail, 20);

PM8011_UAPI_ASSERT_SIZE(pm8011_ioc_target_reset, 16);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_reset, target_handle, 0);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_reset, action, 4);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_reset, fw_status, 8);
PM8011_UAPI_ASSERT_OFFSET(pm8011_ioc_target_reset, fw_detail, 12);

#endif /* PM8011_UAPI_H */
