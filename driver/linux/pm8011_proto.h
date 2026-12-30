/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The protocol PM8011-HBA v1 between the host and the firmware of a controller on the PM8011.
 *
 * The specification is docs/protocol.md, the Rust side is driver/protocol/. A change of one of the three changes all
 * of them. The header also builds in userspace, for tests/test_proto_abi.c.
 */
#ifndef PM8011_PROTO_H
#define PM8011_PROTO_H

#ifdef __KERNEL__
#include <linux/build_bug.h>
#include <linux/kernel.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include <linux/types.h>
#else
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef int8_t s8;
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint16_t __le16;
typedef uint32_t __le32;
typedef uint64_t __le64;
#endif

#define PM8011_PROTO_MAJOR		1
#define PM8011_PROTO_MINOR		3

#define PM8011_MAX_QUEUES		16
#define PM8011_MIN_QUEUE_DEPTH		16
#define PM8011_MAX_QUEUE_DEPTH		1024
#define PM8011_MAX_SGL_ENTRIES		64
#define PM8011_MIN_MAX_TRANSFER		4096
#define PM8011_HOST_PAGE_SIZE		4096
#define PM8011_RING_ALIGN		64

/* Registers, offsets in BAR0: re/registers/pm8011-pcie-dma.md, section 1.1 */
#define PM8011_REG_INBOUND_DOORBELL	0x20
#define PM8011_REG_OUTBOUND_INTR_MASK	0x34
#define PM8011_REG_INBOUND_POST_Q	0x40
#define PM8011_REG_OUTDB_STATUS		0x9c
#define PM8011_REG_OUTDB_CLEAR		0xa0
#define PM8011_REG_SCRATCHPAD		0xb0
#define PM8011_REG_CTCFG_OFFSET		0xb4
#define PM8011_REG_CTMEM_OFFSET		0xb8
#define PM8011_REGS_SIZE		0x250

#define PM8011_CTCFG_MASK		0xffffu
#define PM8011_CTCFG_BAR0		0x10
#define PM8011_CFG_TABLE_ALIGN		0x1000

#define PM8011_DB_CFG_COMMIT		0x01u
#define PM8011_DB_SOFT_RESET		0x04u
/* Selects the bank of pm8011_cfg_table.emergency_bank in every state and without DMA. */
#define PM8011_DB_EMERGENCY_SWITCH_BANK	0x08u

#define PM8011_INTR_UNMASK		0x00u
#define PM8011_INTR_MASK		0x05u
#define PM8011_OUTDB_PENDING		0x01u

/* What the hardware queue 9 returns when it is empty; never a valid doorbell word */
#define PM8011_POST_Q_EMPTY		0xffffffffu

/* Scratchpad */
#define PM8011_FW_STATE_CODE_MASK	0x000000ffu
#define PM8011_FW_STATE_BOOT_FAULT_9F	0x009f0000u
#define PM8011_FW_STATE_BOOT_FAULT_C0	0x00c00000u
#define PM8011_FW_STATE_BOOTING		0x504d0001u
#define PM8011_FW_STATE_READY		0x504d0002u
#define PM8011_FW_STATE_RUNNING		0x504d0003u
#define PM8011_FW_STATE_FAULT		0x504de000u

/* pm8011_cfg_table.signature, 8 bytes with the NUL */
#define PM8011_SIGNATURE		"PM8011H"
#define PM8011_SIGNATURE_LEN		8

/* pm8011_cfg_table.capabilities */
#define PM8011_CAP_DMA_64BIT		(1ULL << 0)
#define PM8011_CAP_MSIX			(1ULL << 1)
#define PM8011_CAP_ECHO_DMA		(1ULL << 2)
#define PM8011_CAP_SAS_STP		(1ULL << 3)
#define PM8011_CAP_SAS_SSP		(1ULL << 4)
#define PM8011_CAP_NCQ			(1ULL << 5)
#define PM8011_CAP_SMP			(1ULL << 6)
#define PM8011_CAP_LOG_RING		(1ULL << 7)
#define PM8011_CAP_LOAD_WCS		(1ULL << 8)
#define PM8011_CAP_FLASH_OPS		(1ULL << 9)
#define PM8011_CAP_EMERGENCY_BANK_SWITCH	(1ULL << 10)
#define PM8011_CAP_AEN			(1ULL << 11)
#define PM8011_CAP_EXPANDER		(1ULL << 12)
#define PM8011_CAP_DFE			(1ULL << 13)

/* pm8011_cfg_table.host_features; neither bit: one vector, MSI or INTx */
#define PM8011_FEAT_MSIX		(1ULL << 0)
#define PM8011_FEAT_POLLING		(1ULL << 1)

/* The subsystem device ID of a board, with the subsystem vendor 0x103c: drivers/scsi/hpsa.c */
#define PM8011_SUBSYS_P212		0x3241
#define PM8011_SUBSYS_P410		0x3243
#define PM8011_SUBSYS_P410I		0x3245
#define PM8011_SUBSYS_P411		0x3247
#define PM8011_SUBSYS_P812		0x3249
#define PM8011_SUBSYS_P712M		0x324a
#define PM8011_SUBSYS_P711M		0x324b

/* The PCI device ID of the chip, whatever the firmware is */
#define PM8011_PCI_DEVICE		0x323a

/* The board whose profile the firmware works by, the field board_id */
enum pm8011_board_id {
	PM8011_BOARD_UNKNOWN		= 0,
	PM8011_BOARD_P212		= 1,
	PM8011_BOARD_P410		= 2,
	PM8011_BOARD_P410I		= 3,
	PM8011_BOARD_P411		= 4,
	PM8011_BOARD_P711M		= 5,
	PM8011_BOARD_P712M		= 6,
	PM8011_BOARD_P812		= 7,
};

/* pm8011_cfg_table.last_error after a refused commit */
enum pm8011_config_error {
	PM8011_CFG_ERR_NONE		= 0,
	PM8011_CFG_ERR_PROTO_VERSION	= 1,
	PM8011_CFG_ERR_FEATURES		= 2,
	PM8011_CFG_ERR_QUEUE_COUNT	= 3,
	PM8011_CFG_ERR_QUEUE_DEPTH	= 4,
	PM8011_CFG_ERR_PAGE_SIZE	= 5,
	PM8011_CFG_ERR_QUEUE_DESC	= 6,
	PM8011_CFG_ERR_QUEUE_DESC_DMA	= 7,
};

/*
 * pm8011_cfg_table.last_error after DB_EMERGENCY_SWITCH_BANK; 0 is success. The codes differ from those above and from
 * the codes of a fault, which are below 0x20.
 */
enum pm8011_emergency_switch_error {
	PM8011_EMERGENCY_BAD_MAGIC	= 0x20,
	PM8011_EMERGENCY_INVALID_BANK	= 0x21,
	PM8011_EMERGENCY_NO_IMAGE	= 0x22,
	PM8011_EMERGENCY_UNKNOWN_CHIP	= 0x23,
	PM8011_EMERGENCY_CHIP_TIMEOUT	= 0x24,
	PM8011_EMERGENCY_CHIP_FAILED	= 0x25,
	PM8011_EMERGENCY_CHIP_VERIFY	= 0x26,
};

/* pm8011_cfg_table.emergency_magic */
#define PM8011_EMERGENCY_SWITCH_MAGIC	0x504d5357u

/* The configuration table in the GSM. The host accesses it by aligned 32-bit words only. */
struct pm8011_cfg_table {
	/* Written by the firmware before READY */
	u8 signature[8];
	__le16 proto_major;
	__le16 proto_minor;
	__le32 fw_version;
	__le32 asic_rev;
	__le32 reserved0;
	__le64 capabilities;
	__le16 max_queues;
	__le16 max_queue_depth;
	__le16 max_sgl_entries;
	__le16 max_phys;
	__le32 max_transfer_bytes;
	__le32 heartbeat;
	__le32 active_state;
	__le32 last_error;
	__le64 sas_wwn;
	__le16 subsys_vendor;
	__le16 subsys_device;
	__le16 board_id;
	__le16 reserved1a;
	__le32 log_offset;
	__le32 log_size;
	u8 reserved1[48];
	/* Written by the host before DB_CFG_COMMIT */
	__le16 host_proto_major;
	__le16 host_proto_minor;
	__le32 reserved2;
	__le64 host_features;
	__le16 num_queues;
	__le16 queue_depth;
	__le32 reserved3;
	__le64 queue_desc_addr;
	__le32 host_page_size;
	__le32 cmd_timeout_ms;
	u8 reserved4[72];
	/* Written by the host before DB_EMERGENCY_SWITCH_BANK, otherwise 0 */
	__le32 emergency_magic;
	__le32 emergency_bank;
	u8 reserved5[8];
};

/* The offset of the half of the table that the host writes */
#define PM8011_CFG_HOST_OFFSET		0x80

/* Where the log ring lies in BAR0 when there is no valid table, and its size with the header */
#define PM8011_DEFAULT_LOG_OFFSET	0x2000
#define PM8011_DEFAULT_LOG_SIZE		0x2000

/* pm8011_log_ring_header.magic, the bytes "LOG1" */
#define PM8011_LOG_MAGIC		0x31474f4cu

/* pm8011_log_ring_header.flags: panic, CPU exception, or ring wrapped past capacity */
#define PM8011_LOG_FLAG_PANIC		(1u << 0)
#define PM8011_LOG_FLAG_EXCEPTION	(1u << 1)
#define PM8011_LOG_FLAG_WRAPPED		(1u << 2)

/* The start of the log ring; the text follows it. The host reads both by aligned 32-bit words only. */
struct pm8011_log_ring_header {
	__le32 magic;
	__le32 capacity;
	__le32 write_pos;
	__le32 flags;
};

/* pm8011_queue_desc.flags */
#define PM8011_QUEUE_ENABLE		(1u << 0)
#define PM8011_QUEUE_IRQ_ENABLE		(1u << 1)

struct pm8011_queue_desc {
	__le64 sq_dma_addr;
	__le64 cq_dma_addr;
	__le16 depth;
	__le16 msix_vector;
	__le32 flags;
	__le64 reserved;
};

/* pm8011_sgl_entry.len and .flags; only the firmware builds chains */
#define PM8011_SGL_MAX_LEN		0x00ffffffu
#define PM8011_SGL_LAST			(1u << 30)
#define PM8011_SGL_CHAIN		(1u << 31)

/* Bit for bit the entry of the hardware list: re/registers/pm8011-sas-phy.md, section 7.8 */
struct pm8011_sgl_entry {
	__le32 addr_lo;
	__le32 addr_hi;
	__le32 len;
	__le32 flags;
};

enum pm8011_opcode {
	PM8011_OP_NOP			= 0x0001,
	PM8011_OP_IDENTIFY_CONTROLLER	= 0x0002,
	PM8011_OP_ECHO_DMA		= 0x0003,
	PM8011_OP_LOAD_WCS		= 0x0004,
	PM8011_OP_ASYNC_EVENT		= 0x0005,
	PM8011_OP_PHY_INFO		= 0x0010,
	PM8011_OP_PHY_CONTROL		= 0x0011,
	PM8011_OP_TARGET_LIST		= 0x0012,
	PM8011_OP_TARGET_RESET		= 0x0013,
	PM8011_OP_STP_EXEC		= 0x0020,
	PM8011_OP_SSP_EXEC		= 0x0021,
	PM8011_OP_SSP_TMF		= 0x0022,
	PM8011_OP_SMP_EXEC		= 0x0023,
	PM8011_OP_FLASH_INFO		= 0x0030,
	PM8011_OP_FLASH_READ		= 0x0031,
	PM8011_OP_FLASH_WRITE_SECTOR	= 0x0032,
	PM8011_OP_FLASH_SWITCH_BANK	= 0x0033,
};

/* pm8011_sqe.flags: the direction in bits 1:0 */
#define PM8011_SQE_DIR_NONE		0x0000
#define PM8011_SQE_DIR_TO_DEVICE	0x0001
#define PM8011_SQE_DIR_FROM_DEVICE	0x0002
#define PM8011_SQE_DIR_BIDIR		0x0003
#define PM8011_SQE_SGL_INDIRECT		0x0004
#define PM8011_SQE_NCQ			0x0008

/* pm8011_sqe.cmd of ECHO_DMA */
struct pm8011_echo_params {
	__le32 seed;
	__le32 flags;
	u8 reserved[24];
};

/*
 * The ring gives an entry its 64-byte alignment; the type does not ask for it, so that an entry can be built on the
 * stack of the kernel.
 */
struct pm8011_sqe {
	__le16 opcode;
	__le16 flags;
	__le32 tag;
	__le16 target_id;
	__le16 sgl_count;
	__le32 data_len;
	__le64 sgl_addr;
	__le64 aux_addr;
	u8 cmd[32];
};

/* pm8011_cqe.status, bits 15:1 */
enum pm8011_status_code {
	PM8011_SC_OK			= 0,
	PM8011_SC_INVALID_OPCODE	= 1,
	PM8011_SC_INVALID_PARAM		= 2,
	PM8011_SC_DMA_ERROR		= 3,
	PM8011_SC_TIMEOUT		= 4,
	PM8011_SC_UNSUPPORTED		= 5,
	PM8011_SC_DEVICE_ERROR		= 6,
	PM8011_SC_LINK_DOWN		= 7,
	PM8011_SC_BUSY			= 8,
	PM8011_SC_ABORTED		= 9,
};

struct pm8011_cqe {
	__le32 tag;
	__le16 sq_head;
	__le16 status;
	__le32 residual;
	__le32 detail;
};

/* The data of IDENTIFY_CONTROLLER; the strings are padded with NUL and may lack one at the end */
struct pm8011_identify_data {
	__le16 proto_major;
	__le16 proto_minor;
	__le32 fw_version;
	__le32 asic_rev;
	__le32 ddr_size_mib;
	__le64 capabilities;
	__le64 sas_wwn;
	__le32 phy_present_mask;
	__le32 phy_enabled_mask;
	__le16 pci_vendor;
	__le16 pci_device;
	__le16 subsys_vendor;
	__le16 subsys_device;
	__le16 board_id;
	__le16 max_phys;
	u8 reserved0[12];
	char model[32];
	char fw_build[32];
	u8 reserved1[128];
};

/* The data of LOAD_WCS, the microcode of the SAS block */
#define PM8011_WCS_SIZE			2048

/* pm8011_cqe.detail of LOAD_WCS with PM8011_SC_INVALID_PARAM */
enum pm8011_wcs_refusal {
	PM8011_WCS_REVISION		= 1,
	PM8011_WCS_LENGTH		= 2,
	PM8011_WCS_EMPTY		= 3,
};

/* The commands of the flash: docs/protocol.md, sections 7.11 to 7.14. pm8011_cdev.c sends them for userspace. */
#define PM8011_FLASH_SIZE		0x800000
#define PM8011_FLASH_SECTOR_SIZE	0x10000
#define PM8011_FLASH_BANK_SIZE		0x400000

/* The high byte of pm8011_cqe.detail of a write; the offset lies in the bits below */
enum pm8011_flash_fault {
	PM8011_FLASH_TIMEOUT		= 1,
	PM8011_FLASH_FAILED		= 2,
	PM8011_FLASH_VERIFY		= 3,
};

/* The data of FLASH_INFO */
struct pm8011_flash_info_data {
	__le16 manuf_id;
	__le16 device_id;
	__le32 total_size;
	__le32 sector_size;
	__le32 bank_size;
	u8 active_bank;
	u8 booted_bank;
	u8 bank1_valid;
	u8 bank2_valid;
	u8 reserved[4];
	u8 bank1_header[20];
	u8 bank2_header[20];
};

/* pm8011_sqe.cmd of FLASH_READ and FLASH_WRITE_SECTOR */
struct pm8011_flash_rw_params {
	__le32 offset;
	__le32 flags;
	u8 reserved[24];
};

/* pm8011_flash_switch_params.magic, 3 bytes without a NUL */
#define PM8011_FLASH_SWITCH_MAGIC	"SWB"
#define PM8011_FLASH_SWITCH_MAGIC_LEN	3

/* pm8011_sqe.cmd of FLASH_SWITCH_BANK */
struct pm8011_flash_switch_params {
	u8 target_bank;
	u8 magic[PM8011_FLASH_SWITCH_MAGIC_LEN];
	u8 reserved[28];
};

/*
 * The commands of the disks: docs/protocol.md, sections 7.4 to 7.9. The parameters lie in pm8011_sqe.cmd, the answer of
 * the device in pm8011_cqe.detail and in the buffer at pm8011_sqe.aux_addr.
 */
#define PM8011_MAX_PHYS			8
/* pm8011_phy_info_entry.itct_handle of a PHY without a device */
#define PM8011_NO_HANDLE		0xffff

/* Register FIS */
#define PM8011_FIS_SIZE			20
#define PM8011_FIS_REG_H2D		0x27
#define PM8011_FIS_REG_D2H		0x34

/* pm8011_phy_info_entry.link_state */
enum pm8011_link_state {
	PM8011_LINK_DISABLED		= 0,
	PM8011_LINK_DOWN		= 1,
	PM8011_LINK_UP			= 2,
};

/* pm8011_phy_info_entry.link_rate, the codes of SAS */
enum pm8011_link_rate {
	PM8011_RATE_UNKNOWN		= 0x00,
	PM8011_RATE_1_5_GBPS		= 0x08,
	PM8011_RATE_3_0_GBPS		= 0x09,
	PM8011_RATE_6_0_GBPS		= 0x0a,
};

/* pm8011_phy_info_entry.protocol */
enum pm8011_phy_protocol {
	PM8011_PHY_PROTO_NONE		= 0,
	PM8011_PHY_PROTO_SATA		= 1,
	PM8011_PHY_PROTO_SAS_SSP	= 2,
	PM8011_PHY_PROTO_SAS_EXPANDER	= 3,
};

/* pm8011_phy_info_entry.flags */
#define PM8011_PHY_PRESENT		(1u << 0)
#define PM8011_PHY_ENABLED		(1u << 1)
#define PM8011_PHY_NCQ_CAPABLE		(1u << 2)
#define PM8011_PHY_DFE_ACTIVE		(1u << 3)
#define PM8011_PHY_DFE_ADAPTED		(1u << 4)

/* pm8011_phy_info_entry.dfe_state, how far the adaptation of the receiver to 6 Gbit/s is */
enum pm8011_dfe_state {
	PM8011_DFE_IDLE			= 0,
	PM8011_DFE_ARMED_6G		= 1,
	PM8011_DFE_CTLE_PHASE		= 2,
	PM8011_DFE_SAT_RECOVERY		= 3,
	PM8011_DFE_NORMAL_SETTLE	= 4,
	PM8011_DFE_DONE			= 5,
};

/* pm8011_phy_info_entry.dfe_dlev of a PHY whose amplitude is not measured */
#define PM8011_NO_DLEV			0xffu

#define PM8011_MAX_TARGETS		248
#define PM8011_NO_PORT			0xffu
#define PM8011_SMP_MIN_REQUEST_LEN	4
#define PM8011_SMP_MAX_INLINE_REQUEST	52
#define PM8011_SMP_MAX_REQUEST_LEN	1028
#define PM8011_SMP_MAX_RESPONSE_LEN	1028

struct pm8011_phy_info_entry {
	u8 phy_id;
	u8 link_state;
	u8 link_rate;
	u8 protocol;
	__le16 flags;
	__le16 itct_handle;
	__le64 attached_sas_addr;
	__le32 invalid_dword_count;
	__le32 running_disparity_count;
	__le32 loss_of_sync_count;
	__le32 phy_reset_failed_count;
	u8 sata_sig_fis[PM8011_FIS_SIZE];
	u8 port_id;
	u8 port_phy_mask;
	/* The fields dfe_* need PM8011_CAP_DFE. */
	u8 dfe_state;
	u8 dfe_ctle_gain;
	s8 dfe_pi_offset;		/* in 1/32 of the unit interval */
	u8 dfe_dlev;			/* 0 to 31, or PM8011_NO_DLEV */
	s8 dfe_h1;
	s8 dfe_h2;
	u8 reserved[4];
};

/* The data of PHY_INFO */
struct pm8011_phy_info_table {
	struct pm8011_phy_info_entry entries[PM8011_MAX_PHYS];
};

/* pm8011_phy_control_cmd.action: re/registers/pm8011-sas-phy.md, section 5.10 */
enum pm8011_phy_action {
	PM8011_PHY_LINK_RESET		= 0x01,
	PM8011_PHY_HARD_RESET		= 0x02,
	PM8011_PHY_DISABLE		= 0x03,
	PM8011_PHY_ENABLE		= 0x12,
	PM8011_PHY_CLEAR_COUNTERS	= 0x20,
};

/* pm8011_phy_control_cmd.rate_mask; 0 keeps the present rates */
#define PM8011_RATE_MASK_1_5_GBPS	(1u << 0)
#define PM8011_RATE_MASK_3_0_GBPS	(1u << 1)
#define PM8011_RATE_MASK_6_0_GBPS	(1u << 2)

/* pm8011_sqe.cmd of PHY_CONTROL */
struct pm8011_phy_control_cmd {
	u8 action;
	u8 rate_mask;
	u8 reserved[30];
};

/* pm8011_stp_exec_cmd.protocol: re/registers/pm8011-sas-phy.md, section 7.5 */
enum pm8011_stp_protocol {
	PM8011_STP_SRST_ASSERT		= 1,
	PM8011_STP_SRST_DEASSERT	= 2,
	PM8011_STP_NON_DATA		= 4,
	PM8011_STP_PIO			= 5,
	PM8011_STP_DMA			= 6,
	PM8011_STP_NCQ			= 7,
	PM8011_STP_DEVICE_RESET		= 8,
};

#define PM8011_MAX_NCQ_TAGS		32

/* pm8011_stp_exec_cmd.stp_flags */
#define PM8011_STP_RETURN_D2H_ALWAYS	(1u << 0)
#define PM8011_STP_READ_LOG_RECOVERY	(1u << 1)

/* pm8011_sqe.cmd of STP_EXEC */
struct pm8011_stp_exec_cmd {
	u8 fis[PM8011_FIS_SIZE];
	u8 protocol;
	u8 ncq_tag;
	__le16 aux_len;
	__le32 stp_flags;
	u8 reserved[4];
};

#define PM8011_MAX_CDB_SIZE		16
#define PM8011_MAX_SENSE_SIZE		256

/* pm8011_ssp_exec_cmd.task_attr */
enum pm8011_task_attr {
	PM8011_TASK_SIMPLE		= 0,
	PM8011_TASK_HEAD_OF_QUEUE	= 1,
	PM8011_TASK_ORDERED		= 2,
	PM8011_TASK_ACA			= 4,
};

/* pm8011_sqe.cmd of SSP_EXEC */
struct pm8011_ssp_exec_cmd {
	u8 lun[8];
	u8 cdb[PM8011_MAX_CDB_SIZE];
	u8 task_attr;
	u8 task_prio;
	__le16 aux_len;
	u8 cdb_len;
	u8 reserved[3];
};

/* The third byte of pm8011_cqe.detail of SSP_EXEC */
enum pm8011_data_present {
	PM8011_DATAPRES_NONE		= 0,
	PM8011_DATAPRES_RESPONSE	= 1,
	PM8011_DATAPRES_SENSE		= 2,
};

/* pm8011_ssp_tmf_cmd.function */
enum pm8011_tmf_function {
	PM8011_TMF_ABORT_TASK		= 0x01,
	PM8011_TMF_ABORT_TASK_SET	= 0x02,
	PM8011_TMF_CLEAR_TASK_SET	= 0x04,
	PM8011_TMF_LOGICAL_UNIT_RESET	= 0x08,
	PM8011_TMF_IT_NEXUS_RESET	= 0x10,
	PM8011_TMF_QUERY_TASK		= 0x80,
};

/* pm8011_sqe.cmd of SSP_TMF */
struct pm8011_ssp_tmf_cmd {
	u8 lun[8];
	u8 function;
	u8 reserved0[3];
	__le32 managed_tag;
	u8 reserved1[16];
};

/* The low byte of pm8011_cqe.detail of SSP_TMF */
enum pm8011_tmf_response {
	PM8011_TMF_RESP_COMPLETE	= 0x00,
	PM8011_TMF_RESP_INVALID_FRAME	= 0x02,
	PM8011_TMF_RESP_NOT_SUPPORTED	= 0x04,
	PM8011_TMF_RESP_FAILED		= 0x05,
	PM8011_TMF_RESP_SUCCEEDED	= 0x08,
	PM8011_TMF_RESP_INCORRECT_LUN	= 0x09,
};

/* pm8011_sqe.cmd of SMP_EXEC */
struct pm8011_smp_exec_cmd {
	__le32 resp_len;
	u8 reserved[28];
};

/* pm8011_target_list_header.flags */
#define PM8011_TARGET_LIST_DISCOVERY_IN_PROGRESS	(1u << 0)

/* Header of PM8011_OP_TARGET_LIST DMA response buffer */
struct pm8011_target_list_header {
	__le16 count;
	__le16 total_targets;
	__le32 generation;
	__le32 flags;
	__le32 reserved;
};

/* pm8011_target_entry.flags */
#define PM8011_TARGET_FLAG_BEHIND_EXPANDER	(1u << 0)
#define PM8011_TARGET_FLAG_NCQ_CAPABLE		(1u << 1)
#define PM8011_TARGET_FLAG_DIRECT_ATTACH	(1u << 2)

/* One target descriptor in PM8011_OP_TARGET_LIST */
struct pm8011_target_entry {
	__le16 itct_handle;
	u8 protocol;
	u8 link_rate;
	u8 port_id;
	u8 parent_phy_mask;
	u8 expander_phy_id;
	u8 flags;
	__le64 sas_addr;
	__le64 parent_sas_addr;
	__le16 parent_handle;
	u8 reserved[6];
};

/* pm8011_target_reset_cmd.action */
enum pm8011_target_reset_action {
	PM8011_TARGET_LINK_RESET	= 1,
	PM8011_TARGET_HARD_RESET	= 2,
};

/* pm8011_sqe.cmd of PM8011_OP_TARGET_RESET */
struct pm8011_target_reset_cmd {
	u8 action;
	u8 reserved[31];
};

#define PM8011_ASSERT_SIZE(type, size) \
	static_assert(sizeof(struct type) == (size), "size of " #type)
#define PM8011_ASSERT_OFFSET(type, field, offset) \
	static_assert(offsetof(struct type, field) == (offset), "offset of " #type "." #field)

PM8011_ASSERT_SIZE(pm8011_cfg_table, 256);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, signature, 0x00);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, proto_major, 0x08);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, proto_minor, 0x0a);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, fw_version, 0x0c);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, asic_rev, 0x10);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, reserved0, 0x14);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, capabilities, 0x18);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, max_queues, 0x20);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, max_queue_depth, 0x22);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, max_sgl_entries, 0x24);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, max_phys, 0x26);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, max_transfer_bytes, 0x28);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, heartbeat, 0x2c);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, active_state, 0x30);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, last_error, 0x34);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, sas_wwn, 0x38);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, subsys_vendor, 0x40);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, subsys_device, 0x42);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, board_id, 0x44);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, reserved1a, 0x46);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, log_offset, 0x48);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, log_size, 0x4c);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, reserved1, 0x50);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, host_proto_major, PM8011_CFG_HOST_OFFSET);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, host_proto_minor, 0x82);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, reserved2, 0x84);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, host_features, 0x88);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, num_queues, 0x90);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, queue_depth, 0x92);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, reserved3, 0x94);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, queue_desc_addr, 0x98);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, host_page_size, 0xa0);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, cmd_timeout_ms, 0xa4);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, reserved4, 0xa8);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, emergency_magic, 0xf0);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, emergency_bank, 0xf4);
PM8011_ASSERT_OFFSET(pm8011_cfg_table, reserved5, 0xf8);

PM8011_ASSERT_SIZE(pm8011_log_ring_header, 16);
PM8011_ASSERT_OFFSET(pm8011_log_ring_header, magic, 0x00);
PM8011_ASSERT_OFFSET(pm8011_log_ring_header, capacity, 0x04);
PM8011_ASSERT_OFFSET(pm8011_log_ring_header, write_pos, 0x08);
PM8011_ASSERT_OFFSET(pm8011_log_ring_header, flags, 0x0c);

PM8011_ASSERT_SIZE(pm8011_queue_desc, 32);
PM8011_ASSERT_OFFSET(pm8011_queue_desc, sq_dma_addr, 0x00);
PM8011_ASSERT_OFFSET(pm8011_queue_desc, cq_dma_addr, 0x08);
PM8011_ASSERT_OFFSET(pm8011_queue_desc, depth, 0x10);
PM8011_ASSERT_OFFSET(pm8011_queue_desc, msix_vector, 0x12);
PM8011_ASSERT_OFFSET(pm8011_queue_desc, flags, 0x14);
PM8011_ASSERT_OFFSET(pm8011_queue_desc, reserved, 0x18);

PM8011_ASSERT_SIZE(pm8011_sgl_entry, 16);
PM8011_ASSERT_OFFSET(pm8011_sgl_entry, addr_lo, 0x00);
PM8011_ASSERT_OFFSET(pm8011_sgl_entry, addr_hi, 0x04);
PM8011_ASSERT_OFFSET(pm8011_sgl_entry, len, 0x08);
PM8011_ASSERT_OFFSET(pm8011_sgl_entry, flags, 0x0c);

PM8011_ASSERT_SIZE(pm8011_echo_params, 32);
PM8011_ASSERT_OFFSET(pm8011_echo_params, seed, 0x00);
PM8011_ASSERT_OFFSET(pm8011_echo_params, flags, 0x04);
PM8011_ASSERT_OFFSET(pm8011_echo_params, reserved, 0x08);

PM8011_ASSERT_SIZE(pm8011_sqe, 64);
PM8011_ASSERT_OFFSET(pm8011_sqe, opcode, 0x00);
PM8011_ASSERT_OFFSET(pm8011_sqe, flags, 0x02);
PM8011_ASSERT_OFFSET(pm8011_sqe, tag, 0x04);
PM8011_ASSERT_OFFSET(pm8011_sqe, target_id, 0x08);
PM8011_ASSERT_OFFSET(pm8011_sqe, sgl_count, 0x0a);
PM8011_ASSERT_OFFSET(pm8011_sqe, data_len, 0x0c);
PM8011_ASSERT_OFFSET(pm8011_sqe, sgl_addr, 0x10);
PM8011_ASSERT_OFFSET(pm8011_sqe, aux_addr, 0x18);
PM8011_ASSERT_OFFSET(pm8011_sqe, cmd, 0x20);

PM8011_ASSERT_SIZE(pm8011_cqe, 16);
PM8011_ASSERT_OFFSET(pm8011_cqe, tag, 0x00);
PM8011_ASSERT_OFFSET(pm8011_cqe, sq_head, 0x04);
PM8011_ASSERT_OFFSET(pm8011_cqe, status, 0x06);
PM8011_ASSERT_OFFSET(pm8011_cqe, residual, 0x08);
PM8011_ASSERT_OFFSET(pm8011_cqe, detail, 0x0c);

PM8011_ASSERT_SIZE(pm8011_identify_data, 256);
PM8011_ASSERT_OFFSET(pm8011_identify_data, proto_major, 0x00);
PM8011_ASSERT_OFFSET(pm8011_identify_data, proto_minor, 0x02);
PM8011_ASSERT_OFFSET(pm8011_identify_data, fw_version, 0x04);
PM8011_ASSERT_OFFSET(pm8011_identify_data, asic_rev, 0x08);
PM8011_ASSERT_OFFSET(pm8011_identify_data, ddr_size_mib, 0x0c);
PM8011_ASSERT_OFFSET(pm8011_identify_data, capabilities, 0x10);
PM8011_ASSERT_OFFSET(pm8011_identify_data, sas_wwn, 0x18);
PM8011_ASSERT_OFFSET(pm8011_identify_data, phy_present_mask, 0x20);
PM8011_ASSERT_OFFSET(pm8011_identify_data, phy_enabled_mask, 0x24);
PM8011_ASSERT_OFFSET(pm8011_identify_data, pci_vendor, 0x28);
PM8011_ASSERT_OFFSET(pm8011_identify_data, pci_device, 0x2a);
PM8011_ASSERT_OFFSET(pm8011_identify_data, subsys_vendor, 0x2c);
PM8011_ASSERT_OFFSET(pm8011_identify_data, subsys_device, 0x2e);
PM8011_ASSERT_OFFSET(pm8011_identify_data, board_id, 0x30);
PM8011_ASSERT_OFFSET(pm8011_identify_data, max_phys, 0x32);
PM8011_ASSERT_OFFSET(pm8011_identify_data, reserved0, 0x34);
PM8011_ASSERT_OFFSET(pm8011_identify_data, model, 0x40);
PM8011_ASSERT_OFFSET(pm8011_identify_data, fw_build, 0x60);
PM8011_ASSERT_OFFSET(pm8011_identify_data, reserved1, 0x80);

PM8011_ASSERT_SIZE(pm8011_flash_info_data, 64);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, manuf_id, 0x00);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, device_id, 0x02);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, total_size, 0x04);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, sector_size, 0x08);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, bank_size, 0x0c);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, active_bank, 0x10);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, booted_bank, 0x11);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, bank1_valid, 0x12);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, bank2_valid, 0x13);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, reserved, 0x14);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, bank1_header, 0x18);
PM8011_ASSERT_OFFSET(pm8011_flash_info_data, bank2_header, 0x2c);

PM8011_ASSERT_SIZE(pm8011_flash_rw_params, 32);
PM8011_ASSERT_OFFSET(pm8011_flash_rw_params, offset, 0x00);
PM8011_ASSERT_OFFSET(pm8011_flash_rw_params, flags, 0x04);
PM8011_ASSERT_OFFSET(pm8011_flash_rw_params, reserved, 0x08);

PM8011_ASSERT_SIZE(pm8011_flash_switch_params, 32);
PM8011_ASSERT_OFFSET(pm8011_flash_switch_params, target_bank, 0x00);
PM8011_ASSERT_OFFSET(pm8011_flash_switch_params, magic, 0x01);
PM8011_ASSERT_OFFSET(pm8011_flash_switch_params, reserved, 0x04);

PM8011_ASSERT_SIZE(pm8011_phy_info_entry, 64);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, phy_id, 0x00);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, link_state, 0x01);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, link_rate, 0x02);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, protocol, 0x03);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, flags, 0x04);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, itct_handle, 0x06);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, attached_sas_addr, 0x08);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, invalid_dword_count, 0x10);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, running_disparity_count, 0x14);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, loss_of_sync_count, 0x18);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, phy_reset_failed_count, 0x1c);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, sata_sig_fis, 0x20);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, port_id, 0x34);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, port_phy_mask, 0x35);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, dfe_state, 0x36);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, dfe_ctle_gain, 0x37);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, dfe_pi_offset, 0x38);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, dfe_dlev, 0x39);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, dfe_h1, 0x3a);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, dfe_h2, 0x3b);
PM8011_ASSERT_OFFSET(pm8011_phy_info_entry, reserved, 0x3c);

PM8011_ASSERT_SIZE(pm8011_phy_info_table, 512);
PM8011_ASSERT_OFFSET(pm8011_phy_info_table, entries, 0x00);

PM8011_ASSERT_SIZE(pm8011_phy_control_cmd, 32);
PM8011_ASSERT_OFFSET(pm8011_phy_control_cmd, action, 0x00);
PM8011_ASSERT_OFFSET(pm8011_phy_control_cmd, rate_mask, 0x01);
PM8011_ASSERT_OFFSET(pm8011_phy_control_cmd, reserved, 0x02);

PM8011_ASSERT_SIZE(pm8011_stp_exec_cmd, 32);
PM8011_ASSERT_OFFSET(pm8011_stp_exec_cmd, fis, 0x00);
PM8011_ASSERT_OFFSET(pm8011_stp_exec_cmd, protocol, 0x14);
PM8011_ASSERT_OFFSET(pm8011_stp_exec_cmd, ncq_tag, 0x15);
PM8011_ASSERT_OFFSET(pm8011_stp_exec_cmd, aux_len, 0x16);
PM8011_ASSERT_OFFSET(pm8011_stp_exec_cmd, stp_flags, 0x18);
PM8011_ASSERT_OFFSET(pm8011_stp_exec_cmd, reserved, 0x1c);

PM8011_ASSERT_SIZE(pm8011_ssp_exec_cmd, 32);
PM8011_ASSERT_OFFSET(pm8011_ssp_exec_cmd, lun, 0x00);
PM8011_ASSERT_OFFSET(pm8011_ssp_exec_cmd, cdb, 0x08);
PM8011_ASSERT_OFFSET(pm8011_ssp_exec_cmd, task_attr, 0x18);
PM8011_ASSERT_OFFSET(pm8011_ssp_exec_cmd, task_prio, 0x19);
PM8011_ASSERT_OFFSET(pm8011_ssp_exec_cmd, aux_len, 0x1a);
PM8011_ASSERT_OFFSET(pm8011_ssp_exec_cmd, cdb_len, 0x1c);
PM8011_ASSERT_OFFSET(pm8011_ssp_exec_cmd, reserved, 0x1d);

PM8011_ASSERT_SIZE(pm8011_ssp_tmf_cmd, 32);
PM8011_ASSERT_OFFSET(pm8011_ssp_tmf_cmd, lun, 0x00);
PM8011_ASSERT_OFFSET(pm8011_ssp_tmf_cmd, function, 0x08);
PM8011_ASSERT_OFFSET(pm8011_ssp_tmf_cmd, reserved0, 0x09);
PM8011_ASSERT_OFFSET(pm8011_ssp_tmf_cmd, managed_tag, 0x0c);
PM8011_ASSERT_OFFSET(pm8011_ssp_tmf_cmd, reserved1, 0x10);

PM8011_ASSERT_SIZE(pm8011_smp_exec_cmd, 32);
PM8011_ASSERT_OFFSET(pm8011_smp_exec_cmd, resp_len, 0x00);
PM8011_ASSERT_OFFSET(pm8011_smp_exec_cmd, reserved, 0x04);

PM8011_ASSERT_SIZE(pm8011_target_list_header, 16);
PM8011_ASSERT_OFFSET(pm8011_target_list_header, count, 0x00);
PM8011_ASSERT_OFFSET(pm8011_target_list_header, total_targets, 0x02);
PM8011_ASSERT_OFFSET(pm8011_target_list_header, generation, 0x04);
PM8011_ASSERT_OFFSET(pm8011_target_list_header, flags, 0x08);
PM8011_ASSERT_OFFSET(pm8011_target_list_header, reserved, 0x0c);

PM8011_ASSERT_SIZE(pm8011_target_entry, 32);
PM8011_ASSERT_OFFSET(pm8011_target_entry, itct_handle, 0x00);
PM8011_ASSERT_OFFSET(pm8011_target_entry, protocol, 0x02);
PM8011_ASSERT_OFFSET(pm8011_target_entry, link_rate, 0x03);
PM8011_ASSERT_OFFSET(pm8011_target_entry, port_id, 0x04);
PM8011_ASSERT_OFFSET(pm8011_target_entry, parent_phy_mask, 0x05);
PM8011_ASSERT_OFFSET(pm8011_target_entry, expander_phy_id, 0x06);
PM8011_ASSERT_OFFSET(pm8011_target_entry, flags, 0x07);
PM8011_ASSERT_OFFSET(pm8011_target_entry, sas_addr, 0x08);
PM8011_ASSERT_OFFSET(pm8011_target_entry, parent_sas_addr, 0x10);
PM8011_ASSERT_OFFSET(pm8011_target_entry, parent_handle, 0x18);
PM8011_ASSERT_OFFSET(pm8011_target_entry, reserved, 0x1a);

PM8011_ASSERT_SIZE(pm8011_target_reset_cmd, 32);
PM8011_ASSERT_OFFSET(pm8011_target_reset_cmd, action, 0x00);
PM8011_ASSERT_OFFSET(pm8011_target_reset_cmd, reserved, 0x01);

/* The helpers below take and return values in the byte order of the CPU. */

/* The name of a value of enum pm8011_board_id; a board of a later protocol is "unknown" as well */
static inline const char *pm8011_board_name(u16 board_id)
{
	switch (board_id) {
	case PM8011_BOARD_P212:
		return "P212";
	case PM8011_BOARD_P410:
		return "P410";
	case PM8011_BOARD_P410I:
		return "P410i";
	case PM8011_BOARD_P411:
		return "P411";
	case PM8011_BOARD_P711M:
		return "P711m";
	case PM8011_BOARD_P712M:
		return "P712m";
	case PM8011_BOARD_P812:
		return "P812";
	default:
		return "unknown";
	}
}

/* The short name of a value of enum pm8011_dfe_state; pm8011-vfio prints the same ones */
static inline const char *pm8011_dfe_state_name(u8 state)
{
	switch (state) {
	case PM8011_DFE_IDLE:
		return "idle";
	case PM8011_DFE_ARMED_6G:
		return "armed";
	case PM8011_DFE_CTLE_PHASE:
		return "ctle";
	case PM8011_DFE_SAT_RECOVERY:
		return "sat";
	case PM8011_DFE_NORMAL_SETTLE:
		return "settle";
	case PM8011_DFE_DONE:
		return "done";
	default:
		return "unknown";
	}
}

/* Enough for pm8011_format_dfe() with any values */
#define PM8011_DFE_TEXT_SIZE		64

/**
 * pm8011_format_dfe - prints the adaptation of the receiver of a PHY
 * @text: where the text goes, with its NUL
 * @entry: the PHY
 * @has_dfe: whether the firmware has PM8011_CAP_DFE; without it the fields mean nothing, and the text is "-"
 *
 * The parameters follow the state when the firmware has any: all of them, as a tap of 0 is a value too. An idle receiver
 * has none: what is left in the fields is of an earlier adaptation.
 */
static inline void pm8011_format_dfe(char text[PM8011_DFE_TEXT_SIZE], const struct pm8011_phy_info_entry *entry,
				     bool has_dfe)
{
	const char *state = has_dfe ? pm8011_dfe_state_name(entry->dfe_state) : "-";
	bool measured = entry->dfe_dlev != PM8011_NO_DLEV;
	char dlev[4] = "-";

	if (!has_dfe || entry->dfe_state == PM8011_DFE_IDLE ||
	    !(entry->dfe_ctle_gain || entry->dfe_pi_offset || (measured && entry->dfe_dlev) || entry->dfe_h1 ||
	      entry->dfe_h2)) {
		snprintf(text, PM8011_DFE_TEXT_SIZE, "%s", state);
		return;
	}
	if (measured)
		snprintf(dlev, sizeof(dlev), "%u", entry->dfe_dlev);
	snprintf(text, PM8011_DFE_TEXT_SIZE, "%s ctle=0x%02x pi=%d dlev=%s h1=%d h2=%d", state, entry->dfe_ctle_gain,
		 entry->dfe_pi_offset, dlev, entry->dfe_h1, entry->dfe_h2);
}

/**
 * pm8011_doorbell_word() - the word of the inbound post queue
 * @queue_id: the queue, below PM8011_MAX_QUEUES
 * @sq_tail: the new tail of its submission ring, not 0xffff
 *
 * Return: the word, or PM8011_POST_Q_EMPTY, which must not be written, when an argument is out of range.
 */
static inline u32 pm8011_doorbell_word(u16 queue_id, u16 sq_tail)
{
	if (queue_id >= PM8011_MAX_QUEUES || sq_tail == 0xffff)
		return PM8011_POST_Q_EMPTY;
	return ((u32)queue_id << 16) | sq_tail;
}

static inline u16 pm8011_cqe_phase(u16 status)
{
	return status & 1;
}

/* Returns a value of enum pm8011_status_code, or a code unknown to this version of the protocol */
static inline u16 pm8011_cqe_status(u16 status)
{
	return status >> 1;
}

/* The fields of pm8011_cqe.detail, from the low byte: of STP_EXEC, then of SSP_EXEC */
static inline u8 pm8011_stp_ata_status(u32 detail)
{
	return detail & 0xff;
}

static inline u8 pm8011_stp_ata_error(u32 detail)
{
	return (detail >> 8) & 0xff;
}

static inline u8 pm8011_stp_fis_len(u32 detail)
{
	return (detail >> 16) & 0xff;
}

static inline u8 pm8011_ssp_scsi_status(u32 detail)
{
	return detail & 0xff;
}

static inline u8 pm8011_ssp_sense_len(u32 detail)
{
	return (detail >> 8) & 0xff;
}

static inline u8 pm8011_ssp_datapres(u32 detail)
{
	return (detail >> 16) & 0xff;
}

/* Returns a value of enum pm8011_tmf_response, or a code unknown to this version of the protocol */
static inline u8 pm8011_tmf_response(u32 detail)
{
	return detail & 0xff;
}

/* pm8011_cqe.detail of PM8011_OP_ASYNC_EVENT: bits 15:0 are the PHY mask, bits 23:16 are these flags */
#define PM8011_AEN_EVENT_PHY_CHANGE	(1u << 0)
#define PM8011_AEN_EVENT_BROADCAST	(1u << 1)

static inline u16 pm8011_aen_phy_mask(u32 detail)
{
	return (u16)(detail & 0xffffu);
}

static inline u8 pm8011_aen_event_flags(u32 detail)
{
	return (u8)((detail >> 16) & 0xffu);
}

static inline u16 pm8011_target_list_count(u32 detail)
{
	return (u16)(detail & 0xffffu);
}

static inline u16 pm8011_target_list_total(u32 detail)
{
	return (u16)((detail >> 16) & 0xffffu);
}

/* The slot after @index; @depth is a power of two here and below */
static inline u16 pm8011_ring_next(u16 index, u16 depth)
{
	return (u16)((index + 1u) & (depth - 1u));
}

/* The number of slots from @head on to @tail */
static inline u16 pm8011_ring_count(u16 head, u16 tail, u16 depth)
{
	return (u16)(((u32)tail - head) & (depth - 1u));
}

/* Whether the head reported by a completion lies between the known head and the tail */
static inline bool pm8011_ring_head_valid(u16 head, u16 tail, u16 new_head, u16 depth)
{
	return new_head < depth && pm8011_ring_count(head, new_head, depth) <= pm8011_ring_count(head, tail, depth);
}

/**
 * pm8011_extract_log() - copy the text of the log ring from the oldest byte to the newest one
 * @capacity: the size of @data, the field of the header
 * @write_pos: the number of bytes ever written, modulo 2^32, the field of the header
 * @flags: pm8011_log_ring_header.flags; PM8011_LOG_FLAG_WRAPPED keeps the ring full after a 32-bit wrap
 * @data: what follows the header
 * @out: the buffer of the text; a short one gets the newest bytes
 * @out_len: the size of @out
 *
 * Return: the length of the text.
 */
static inline size_t pm8011_extract_log(u32 capacity, u32 write_pos, u32 flags, const u8 *data, u8 *out, size_t out_len)
{
	bool is_full;
	size_t len, rem, start, until_end;

	if (!capacity)
		return 0;
	is_full = (flags & PM8011_LOG_FLAG_WRAPPED) || write_pos >= capacity;
	len = is_full ? capacity : write_pos;
	if (len > out_len)
		len = out_len;
	if (!len)
		return 0;
	/* Overflow-safe equivalent of ((write_pos % capacity) + (capacity - len)) % capacity. */
	rem = write_pos % capacity;
	start = rem >= len ? rem - len : rem + ((size_t)capacity - len);
	until_end = len < capacity - start ? len : capacity - start;
	memcpy(out, data + start, until_end);
	memcpy(out + until_end, data, len - until_end);
	return len;
}

#endif /* PM8011_PROTO_H */
