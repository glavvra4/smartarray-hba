/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Host unit tests (ASan/UBSan) for PM8011-HBA Legacy BIOS Option ROM.
 *
 * Verifies:
 *  1. Exact ABI parity with driver/linux/pm8011_proto.h (constants, struct
 *     sizes, field offsets, PM8011_MIN_QUEUE_DEPTH = 16).
 *  2. 64-byte DMA alignment of qdesc, sq, cq, aux, bounce and total state
 *     size <= 7168 bytes.
 *  3. CHS -> LBA conversion (255H/63S) and boundary checks.
 *  4. SATA IDENTIFY parsing (model byte-swap, LBA28, LBA48, 4Kn, ATAPI reject).
 *  5. SAS INQUIRY + READ CAPACITY(10 & 16) parsing (512B, 4Kn, >2 TiB, non-block reject).
 *  6. ATA Register H2D FIS and SCSI READ/WRITE(10 & 16) CDB builders.
 *  7. Full controller POST probe (stock firmware fast bail vs PM8011H init +
 *     BAR4 hot-path I/O + BCV hook).
 *  8. Complete INT 13h dispatch (00h, 01h, 02h, 03h, 04h, 08h, 15h, 41h,
 *     42h, 43h, 44h, 48h) including multi-chunk EDD transfers (> 8 sectors)
 *     and 4Kn sector transfers.
 *  9. The millisecond timer against a simulated wall clock where PIT channel 0
 *     and the BDA tick count run at the same time, and the 45 s spin-up budget.
 * 10. Enclosures next to disks, the firmware log tail, and which memory and bus
 *     rights are given back when init fails.
 * 11. The limit on probe timeouts in a row, in every phase of the disk scan.
 * 12. Which sector 0 counts as bootable, and the order of the drives after it.
 * 13. The move of the EBDA below the reserved block and back.
 * 14. A repeated BCV call, with and without a new IVT.
 * 15. The INT 12h and INT 15h hooks for a BIOS that answers from its own copy.
 * 16. Bounded retries of SATA and SAS commands, and the wait for a PHY whose
 *     receiver is being adapted.
 * 17. The identity of a disk, and the EDD 3.0 device path built from it.
 * 18. The recovery of a faulted controller by AH=00h and 0Dh: which disks get their
 *     new handle, which are lost, and what a failed attempt leaves behind.
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pm8011_proto.h"
#include "pm8011_bios.h"

/* =========================================================================
 * 1. Compile-time ABI parity assertions against driver/linux/pm8011_proto.h
 * ========================================================================= */

_Static_assert(PM8011_BIOS_PROTO_MAJOR == PM8011_PROTO_MAJOR, "PROTO_MAJOR");
_Static_assert(PM8011_BIOS_PROTO_MINOR == PM8011_PROTO_MINOR, "PROTO_MINOR");
_Static_assert(PM8011_BIOS_MIN_QUEUE_DEPTH == PM8011_MIN_QUEUE_DEPTH, "MIN_QUEUE_DEPTH");
_Static_assert(PM8011_BIOS_QUEUE_DEPTH == 16, "QUEUE_DEPTH must be >= 16");
_Static_assert(PM8011_BIOS_HOST_PAGE_SIZE == PM8011_HOST_PAGE_SIZE, "HOST_PAGE_SIZE");
_Static_assert(PM8011_BIOS_RING_ALIGN == PM8011_RING_ALIGN, "RING_ALIGN");
_Static_assert(PM8011_BIOS_MAX_PHYS == PM8011_MAX_PHYS, "MAX_PHYS");
_Static_assert(PM8011_BIOS_NO_HANDLE == PM8011_NO_HANDLE, "NO_HANDLE");

_Static_assert(PM8011_BIOS_REG_INBOUND_DB == PM8011_REG_INBOUND_DOORBELL, "REG_INBOUND_DB");
_Static_assert(PM8011_BIOS_REG_OUT_INTR_MASK == PM8011_REG_OUTBOUND_INTR_MASK, "REG_INTR_MASK");
_Static_assert(PM8011_BIOS_REG_INBOUND_POST_Q == PM8011_REG_INBOUND_POST_Q, "REG_POST_Q");
_Static_assert(PM8011_BIOS_REG_OUTDB_STATUS == PM8011_REG_OUTDB_STATUS, "REG_OUTDB_STATUS");
_Static_assert(PM8011_BIOS_REG_OUTDB_CLEAR == PM8011_REG_OUTDB_CLEAR, "REG_OUTDB_CLEAR");
_Static_assert(PM8011_BIOS_REG_SCRATCHPAD == PM8011_REG_SCRATCHPAD, "REG_SCRATCHPAD");
_Static_assert(PM8011_BIOS_REG_CTCFG_OFFSET == PM8011_REG_CTCFG_OFFSET, "REG_CTCFG");
_Static_assert(PM8011_BIOS_REG_CTMEM_OFFSET == PM8011_REG_CTMEM_OFFSET, "REG_CTMEM");
_Static_assert(PM8011_BIOS_REGS_SIZE == PM8011_REGS_SIZE, "REGS_SIZE");

_Static_assert(PM8011_BIOS_DB_CFG_COMMIT == PM8011_DB_CFG_COMMIT, "DB_CFG_COMMIT");
_Static_assert(PM8011_BIOS_DB_SOFT_RESET == PM8011_DB_SOFT_RESET, "DB_SOFT_RESET");
_Static_assert(PM8011_BIOS_INTR_MASK == PM8011_INTR_MASK, "INTR_MASK");
_Static_assert(PM8011_BIOS_FW_BOOTING == PM8011_FW_STATE_BOOTING, "FW_BOOTING");
_Static_assert(PM8011_BIOS_FW_READY == PM8011_FW_STATE_READY, "FW_READY");
_Static_assert(PM8011_BIOS_FW_RUNNING == PM8011_FW_STATE_RUNNING, "FW_RUNNING");

_Static_assert(PM8011_BIOS_CAP_SAS_STP == PM8011_CAP_SAS_STP, "CAP_SAS_STP");
_Static_assert(PM8011_BIOS_CAP_SAS_SSP == PM8011_CAP_SAS_SSP, "CAP_SAS_SSP");
_Static_assert(PM8011_BIOS_CAP_EXPANDER == PM8011_CAP_EXPANDER, "CAP_EXPANDER");
_Static_assert(PM8011_BIOS_FEAT_POLLING == PM8011_FEAT_POLLING, "FEAT_POLLING");
_Static_assert(PM8011_BIOS_QUEUE_ENABLE == PM8011_QUEUE_ENABLE, "QUEUE_ENABLE");

_Static_assert(PM8011_BIOS_OP_PHY_INFO == PM8011_OP_PHY_INFO, "OP_PHY_INFO");
_Static_assert(PM8011_BIOS_OP_TARGET_LIST == PM8011_OP_TARGET_LIST, "OP_TARGET_LIST");
_Static_assert(PM8011_BIOS_OP_STP_EXEC == PM8011_OP_STP_EXEC, "OP_STP_EXEC");
_Static_assert(PM8011_BIOS_OP_SSP_EXEC == PM8011_OP_SSP_EXEC, "OP_SSP_EXEC");

_Static_assert(PM8011_BIOS_SQE_DIR_NONE == PM8011_SQE_DIR_NONE, "DIR_NONE");
_Static_assert(PM8011_BIOS_SQE_DIR_TO_DEV == PM8011_SQE_DIR_TO_DEVICE, "DIR_TO_DEV");
_Static_assert(PM8011_BIOS_SQE_DIR_FROM_DEV == PM8011_SQE_DIR_FROM_DEVICE, "DIR_FROM_DEV");

_Static_assert(PM8011_BIOS_SC_OK == PM8011_SC_OK, "SC_OK");
_Static_assert(PM8011_BIOS_SC_INVALID == PM8011_SC_INVALID_PARAM, "SC_INVALID");
_Static_assert(PM8011_BIOS_SC_DMA_ERROR == PM8011_SC_DMA_ERROR, "SC_DMA_ERROR");
_Static_assert(PM8011_BIOS_SC_TIMEOUT == PM8011_SC_TIMEOUT, "SC_TIMEOUT");
_Static_assert(PM8011_BIOS_SC_DEVICE_ERROR == PM8011_SC_DEVICE_ERROR, "SC_DEVICE_ERROR");
_Static_assert(PM8011_BIOS_SC_LINK_DOWN == PM8011_SC_LINK_DOWN, "SC_LINK_DOWN");
_Static_assert(PM8011_BIOS_SC_BUSY == PM8011_SC_BUSY, "SC_BUSY");
_Static_assert(PM8011_BIOS_SC_ABORTED == PM8011_SC_ABORTED, "SC_ABORTED");

_Static_assert(PM8011_BIOS_LINK_UP == PM8011_LINK_UP, "LINK_UP");
_Static_assert(PM8011_BIOS_PROTO_NONE == PM8011_PHY_PROTO_NONE, "PROTO_NONE");
_Static_assert(PM8011_BIOS_PROTO_SATA == PM8011_PHY_PROTO_SATA, "PROTO_SATA");
_Static_assert(PM8011_BIOS_PROTO_SAS_SSP == PM8011_PHY_PROTO_SAS_SSP, "PROTO_SAS_SSP");
_Static_assert(PM8011_BIOS_PROTO_SAS_EXPANDER == PM8011_PHY_PROTO_SAS_EXPANDER, "PROTO_SAS_EXPANDER");
/* PhyInfoEntry::DFE_ACTIVE in driver/protocol/src/sas.rs; pm8011_proto.h does not have it */
_Static_assert(PM8011_BIOS_PHY_DFE_ACTIVE == (1u << 3), "PHY_DFE_ACTIVE");
_Static_assert(PM8011_BIOS_TL_DISCOVERY_IN_PROGRESS == PM8011_TARGET_LIST_DISCOVERY_IN_PROGRESS, "TL_DISCOVERY");
_Static_assert(PM8011_BIOS_TARGET_BEHIND_EXPANDER == PM8011_TARGET_FLAG_BEHIND_EXPANDER, "TGT_BEHIND_EXP");
_Static_assert(PM8011_BIOS_TARGET_NCQ_CAPABLE == PM8011_TARGET_FLAG_NCQ_CAPABLE, "TGT_NCQ");
_Static_assert(PM8011_BIOS_TARGET_DIRECT_ATTACH == PM8011_TARGET_FLAG_DIRECT_ATTACH, "TGT_DIRECT");
_Static_assert(PM8011_BIOS_STP_PIO == PM8011_STP_PIO, "STP_PIO");
_Static_assert(PM8011_BIOS_STP_DMA == PM8011_STP_DMA, "STP_DMA");
_Static_assert(PM8011_BIOS_TASK_SIMPLE == PM8011_TASK_SIMPLE, "TASK_SIMPLE");

/* CfgTable word offsets */
_Static_assert(PM8011_CFG_OFF_SIG_LO == offsetof(struct pm8011_cfg_table, signature), "cfg sig");
_Static_assert(PM8011_CFG_OFF_PROTO == offsetof(struct pm8011_cfg_table, proto_major), "cfg proto");
_Static_assert(PM8011_CFG_OFF_CAPS_LO == offsetof(struct pm8011_cfg_table, capabilities), "cfg caps");
_Static_assert(PM8011_CFG_OFF_MAX_Q == offsetof(struct pm8011_cfg_table, max_queues), "cfg max_q");
_Static_assert(PM8011_CFG_OFF_MAX_XFER == offsetof(struct pm8011_cfg_table, max_transfer_bytes), "cfg max_transfer");
_Static_assert(PM8011_CFG_OFF_LAST_ERROR == offsetof(struct pm8011_cfg_table, last_error), "cfg last_error");
_Static_assert(PM8011_CFG_OFF_LOG_OFFSET == offsetof(struct pm8011_cfg_table, log_offset), "cfg log_offset");
_Static_assert(PM8011_CFG_OFF_LOG_SIZE == offsetof(struct pm8011_cfg_table, log_size), "cfg log_size");
_Static_assert(PM8011_BIOS_LOG_OFFSET == PM8011_DEFAULT_LOG_OFFSET, "default log offset");
_Static_assert(PM8011_BIOS_LOG_SIZE == PM8011_DEFAULT_LOG_SIZE, "default log size");
_Static_assert(PM8011_CFG_OFF_HOST_PROTO == offsetof(struct pm8011_cfg_table, host_proto_major), "cfg host_proto");
_Static_assert(PM8011_CFG_OFF_HOST_FEAT_LO == offsetof(struct pm8011_cfg_table, host_features), "cfg host_feat");
_Static_assert(PM8011_CFG_OFF_NUM_Q_DEPTH == offsetof(struct pm8011_cfg_table, num_queues), "cfg num_q");
_Static_assert(PM8011_CFG_OFF_QDESC_LO == offsetof(struct pm8011_cfg_table, queue_desc_addr), "cfg qdesc");
_Static_assert(PM8011_CFG_OFF_PAGE_SIZE == offsetof(struct pm8011_cfg_table, host_page_size), "cfg page_size");
_Static_assert(PM8011_CFG_OFF_CMD_TIMEOUT == offsetof(struct pm8011_cfg_table, cmd_timeout_ms), "cfg timeout");
_Static_assert(PM8011_CFG_OFF_RESERVED4 == offsetof(struct pm8011_cfg_table, reserved4), "cfg reserved4");
_Static_assert(PM8011_CFG_OFF_RESERVED4_END - PM8011_CFG_OFF_RESERVED4 ==
	       sizeof(((struct pm8011_cfg_table *)0)->reserved4), "cfg reserved4 size");

/* IBM PC/AT BIOS data area: 40:74 is the fixed disk status, 40:41 the diskette status */
_Static_assert(BDA_HD_STATUS == 0x0074u, "BDA fixed disk status");

/* Wire structure sizes and field offsets */
_Static_assert(sizeof(struct pm8011_bios_qdesc) == sizeof(struct pm8011_queue_desc), "qdesc sizeof");
_Static_assert(offsetof(struct pm8011_bios_qdesc, sq_dma_addr) == offsetof(struct pm8011_queue_desc, sq_dma_addr), "qdesc.sq");
_Static_assert(offsetof(struct pm8011_bios_qdesc, cq_dma_addr) == offsetof(struct pm8011_queue_desc, cq_dma_addr), "qdesc.cq");
_Static_assert(offsetof(struct pm8011_bios_qdesc, depth) == offsetof(struct pm8011_queue_desc, depth), "qdesc.depth");
_Static_assert(offsetof(struct pm8011_bios_qdesc, flags) == offsetof(struct pm8011_queue_desc, flags), "qdesc.flags");

_Static_assert(sizeof(struct pm8011_bios_sqe) == sizeof(struct pm8011_sqe), "sqe sizeof");
_Static_assert(offsetof(struct pm8011_bios_sqe, opcode) == offsetof(struct pm8011_sqe, opcode), "sqe.opcode");
_Static_assert(offsetof(struct pm8011_bios_sqe, flags) == offsetof(struct pm8011_sqe, flags), "sqe.flags");
_Static_assert(offsetof(struct pm8011_bios_sqe, tag) == offsetof(struct pm8011_sqe, tag), "sqe.tag");
_Static_assert(offsetof(struct pm8011_bios_sqe, target_id) == offsetof(struct pm8011_sqe, target_id), "sqe.target_id");
_Static_assert(offsetof(struct pm8011_bios_sqe, data_len) == offsetof(struct pm8011_sqe, data_len), "sqe.data_len");
_Static_assert(offsetof(struct pm8011_bios_sqe, sgl_addr) == offsetof(struct pm8011_sqe, sgl_addr), "sqe.sgl_addr");
_Static_assert(offsetof(struct pm8011_bios_sqe, aux_addr) == offsetof(struct pm8011_sqe, aux_addr), "sqe.aux_addr");
_Static_assert(offsetof(struct pm8011_bios_sqe, cmd) == offsetof(struct pm8011_sqe, cmd), "sqe.cmd");

_Static_assert(sizeof(struct pm8011_bios_cqe) == sizeof(struct pm8011_cqe), "cqe sizeof");
_Static_assert(offsetof(struct pm8011_bios_cqe, tag) == offsetof(struct pm8011_cqe, tag), "cqe.tag");
_Static_assert(offsetof(struct pm8011_bios_cqe, sq_head) == offsetof(struct pm8011_cqe, sq_head), "cqe.sq_head");
_Static_assert(offsetof(struct pm8011_bios_cqe, status) == offsetof(struct pm8011_cqe, status), "cqe.status");
_Static_assert(offsetof(struct pm8011_bios_cqe, residual) == offsetof(struct pm8011_cqe, residual), "cqe.residual");
_Static_assert(offsetof(struct pm8011_bios_cqe, detail) == offsetof(struct pm8011_cqe, detail), "cqe.detail");

_Static_assert(sizeof(struct pm8011_bios_phy_entry) == sizeof(struct pm8011_phy_info_entry), "phy sizeof");
_Static_assert(offsetof(struct pm8011_bios_phy_entry, itct_handle) == offsetof(struct pm8011_phy_info_entry, itct_handle), "phy.handle");
_Static_assert(offsetof(struct pm8011_bios_phy_entry, protocol) == offsetof(struct pm8011_phy_info_entry, protocol), "phy.protocol");
_Static_assert(offsetof(struct pm8011_bios_phy_entry, attached_sas_addr) == offsetof(struct pm8011_phy_info_entry, attached_sas_addr), "phy.attached_sas_addr");
_Static_assert(offsetof(struct pm8011_bios_phy_entry, port_id) == offsetof(struct pm8011_phy_info_entry, port_id), "phy.port_id");
_Static_assert(offsetof(struct pm8011_bios_phy_entry, port_phy_mask) == offsetof(struct pm8011_phy_info_entry, port_phy_mask), "phy.port_phy_mask");

_Static_assert(sizeof(struct pm8011_bios_target_list_hdr) == sizeof(struct pm8011_target_list_header), "tl_hdr sizeof");
_Static_assert(offsetof(struct pm8011_bios_target_list_hdr, count) == offsetof(struct pm8011_target_list_header, count), "tl_hdr.count");
_Static_assert(offsetof(struct pm8011_bios_target_list_hdr, total_targets) == offsetof(struct pm8011_target_list_header, total_targets), "tl_hdr.total");
_Static_assert(offsetof(struct pm8011_bios_target_list_hdr, generation) == offsetof(struct pm8011_target_list_header, generation), "tl_hdr.gen");
_Static_assert(offsetof(struct pm8011_bios_target_list_hdr, flags) == offsetof(struct pm8011_target_list_header, flags), "tl_hdr.flags");

_Static_assert(sizeof(struct pm8011_bios_target_entry) == sizeof(struct pm8011_target_entry), "tl_entry sizeof");
_Static_assert(offsetof(struct pm8011_bios_target_entry, itct_handle) == offsetof(struct pm8011_target_entry, itct_handle), "tl_entry.handle");
_Static_assert(offsetof(struct pm8011_bios_target_entry, protocol) == offsetof(struct pm8011_target_entry, protocol), "tl_entry.protocol");
_Static_assert(offsetof(struct pm8011_bios_target_entry, link_rate) == offsetof(struct pm8011_target_entry, link_rate), "tl_entry.rate");
_Static_assert(offsetof(struct pm8011_bios_target_entry, port_id) == offsetof(struct pm8011_target_entry, port_id), "tl_entry.port");
_Static_assert(offsetof(struct pm8011_bios_target_entry, expander_phy_id) == offsetof(struct pm8011_target_entry, expander_phy_id), "tl_entry.exp_phy");
_Static_assert(offsetof(struct pm8011_bios_target_entry, flags) == offsetof(struct pm8011_target_entry, flags), "tl_entry.flags");
_Static_assert(offsetof(struct pm8011_bios_target_entry, sas_addr) == offsetof(struct pm8011_target_entry, sas_addr), "tl_entry.sas_addr");
_Static_assert(offsetof(struct pm8011_bios_target_entry, parent_handle) == offsetof(struct pm8011_target_entry, parent_handle), "tl_entry.parent_handle");

_Static_assert(sizeof(struct pm8011_bios_stp_cmd) == sizeof(struct pm8011_stp_exec_cmd), "stp sizeof");
_Static_assert(offsetof(struct pm8011_bios_stp_cmd, protocol) == offsetof(struct pm8011_stp_exec_cmd, protocol), "stp.proto");
_Static_assert(offsetof(struct pm8011_bios_stp_cmd, aux_len) == offsetof(struct pm8011_stp_exec_cmd, aux_len), "stp.aux_len");

_Static_assert(sizeof(struct pm8011_bios_ssp_cmd) == sizeof(struct pm8011_ssp_exec_cmd), "ssp sizeof");
_Static_assert(offsetof(struct pm8011_bios_ssp_cmd, cdb) == offsetof(struct pm8011_ssp_exec_cmd, cdb), "ssp.cdb");
_Static_assert(offsetof(struct pm8011_bios_ssp_cmd, aux_len) == offsetof(struct pm8011_ssp_exec_cmd, aux_len), "ssp.aux_len");
_Static_assert(offsetof(struct pm8011_bios_ssp_cmd, cdb_len) == offsetof(struct pm8011_ssp_exec_cmd, cdb_len), "ssp.cdb_len");

/* =========================================================================
 * Mock Hardware & Real-Mode BIOS Environment
 * ========================================================================= */

#define MOCK_RAM_SIZE		(1024u * 1024u)
#define MOCK_BAR0_BASE		0xfbf00000u
#define MOCK_CTMEM_OFF		0x1000u
#define MOCK_BAR4_BASE		0x3000u
#define MOCK_DISK_SECTORS_512	64u
#define MOCK_DISK_SECTORS_4K	16u
#define MOCK_LOG_CAP		0x1000u
#define MOCK_SES_FIRST		40u
#define MOCK_SES_COUNT		8u
#define MOCK_SES_DISK_FIRST	60u
#define MOCK_SES_DISK_COUNT	24u
#define MOCK_SES_HIDDEN		7u
#define MOCK_SCRIPT_FIRST	20u
#define MOCK_ROM_SEG		0xc800u
#define MOCK_INT12_OFF		0x0220u
#define MOCK_INT13_OFF		0x0240u
#define MOCK_INT15_OFF		0x0260u
#define MOCK_PHY2_SAS_ADDR	0x5000c50012345679ULL

/* A disk that TARGET_LIST reports while hw.topology is set */
struct mock_target {
	uint16_t handle;
	uint8_t protocol;
	uint8_t port_id;
	uint8_t phy;
	uint8_t flags;
	uint64_t sas_addr;
	const char *serial;	/* SATA only */
};

static uint8_t mock_ram[MOCK_RAM_SIZE];
static uint8_t mock_sata_media[MOCK_DISK_SECTORS_512 * 512u];
static uint8_t mock_sas_media[MOCK_DISK_SECTORS_4K * 4096u];

struct mock_hw {
	uint32_t bar0_cfg;
	uint32_t bar4_cfg;
	uint16_t pci_cmd;
	uint32_t scratchpad;
	uint32_t ctcfg;
	uint32_t ctmem;
	uint32_t doorbell;
	uint32_t intr_mask;
	struct pm8011_cfg_table cfg;
	uint16_t bda_ebda_seg;
	uint16_t bda_mem_kb;
	uint8_t bda_hd_status;
	uint8_t bda_hd_count;
	uint16_t bios_mem_kb;		/* the BIOS's own copy for INT 12h, 0 = it reads the BDA */
	uint16_t bios_ebda_seg;		/* the same for INT 15h AH=C1h */
	bool no_int15_c1;		/* INT 15h AH=C1h is not supported */
	uint32_t bda_ticks;
	uint32_t polls_per_tick;	/* PIT reads in one BDA tick, 0 = every BDA read is a new tick */
	bool bda_frozen;
	uint8_t pit_status;		/* what the read-back command returns */
	bool pit_by_two;		/* the count goes down by 2 per clock, as in mode 3 */
	uint32_t pit_reload;
	unsigned int pit_reads;
	uint16_t ivt_off[256];
	uint16_t ivt_seg[256];
	uint16_t state_seg;
	bool state_seg_readonly;
	bool bar4_broken;
	bool bar4_zero;
	bool empty_hba;
	bool slow_hdd_mode;
	bool puis_mode;
	bool expander_mode;
	bool expander_26_drives_mode;
	bool expander_truncate_tl;
	bool enterprise_sas_mode;
	bool diag_fail_tur_mode;
	bool ses_mode;
	bool never_ready_mode;
	const struct mock_target *topology;
	size_t topology_count;
	const char *script;		/* one target per character, see mock_script_sc() */
	unsigned int script_timeouts;
	unsigned int script_probed;	/* bit n: target n got a command */
	uint8_t boot_code[256];		/* by handle: first byte of an MBR that every read returns, 0 = none */
	uint16_t unreadable_handle;	/* reads of this target fail */
	bool reads_time_out;		/* reads end with a CQE that says SC_TIMEOUT */
	bool reads_get_no_cqe;
	bool identify_times_out;	/* IDENTIFY DEVICE ends with a CQE that says SC_TIMEOUT */
	uint16_t phy_handle_shift;	/* added to the handles 8 and 10 of the disks in PHY_INFO */
	uint16_t pci_cmd_at_reset;	/* PCI Command at the last DB_SOFT_RESET */
	uint16_t last_media_handle;	/* target of the last READ command */
	unsigned int media_reads;
	bool drop_completions;
	bool soft_reset_stuck;
	bool reject_commit;
	bool realtime;			/* now_us runs, otherwise the PIT count never changes */
	uint64_t now_us;
	uint32_t pit_read_us;		/* how long one PIT read takes */
	uint64_t pit_stops_at_us;	/* the PIT keeps its count from here on */
	uint64_t spin_up_us;		/* in never_ready_mode: ready so long after the first TUR, 0 = never */
	uint64_t first_tur_us;
	uint64_t last_tur_us;
	uint32_t log_off;		/* BAR0 offset of log_ring, 0 = no ring */
	uint8_t log_ring[PM8011_BIOS_LOG_HDR_SIZE + MOCK_LOG_CAP];
	size_t console_len_at_reset;
	uint16_t inject_sc;		/* status of the next CQE, then cleared */
	unsigned int inject_sc_more;	/* how many CQEs after the next one get inject_sc too */
	uint32_t inject_inquiry_residual;
	uint32_t inject_residual;
	uint32_t inject_stp_detail;
	unsigned int inject_sas_ua_io;
	unsigned int inject_sas_busy_io;
	unsigned int inject_sas_tsf_io;
	unsigned int inject_sas_not_ready_io;
	uint8_t not_ready_ascq;		/* 02/04/xx that inject_sas_not_ready_io returns */
	unsigned int dfe_polls;		/* PHY 5 is down and adapts its receiver in so many PHY_INFO answers */
	unsigned int phy_polls;
	unsigned int tl_polls;
	unsigned int tur_calls;
	unsigned int start_stop_calls;
	unsigned int per_handle_tur[256];
	unsigned int per_handle_ssu[256];
	unsigned int ssu_order_before_second_tur;
	unsigned int booting_reads_left;
	unsigned int soft_reset_count;
	unsigned int post_q_writes;
	uint8_t scratch[64];
	char console[4096];
	size_t console_len;
	unsigned int io_writes;
	unsigned int mmio_writes;
	struct pm8011_bios_state *active_state;
	uint16_t fw_sq_head;
	uint16_t fw_cq_tail;
	uint8_t fw_cq_phase;
	bool running;
	unsigned int commands_executed;
};

static struct mock_hw hw;

static void mock_reset(void)
{
	memset(&hw, 0, sizeof(hw));
	memset(mock_ram, 0, sizeof(mock_ram));
	hw.bar0_cfg = MOCK_BAR0_BASE;
	hw.bar4_cfg = MOCK_BAR4_BASE | 1u;
	hw.pci_cmd = 0x0003u;
	hw.scratchpad = PM8011_FW_STATE_READY;
	hw.ctcfg = PM8011_CTCFG_BAR0;
	hw.ctmem = MOCK_CTMEM_OFF;
	memcpy(hw.cfg.signature, PM8011_SIGNATURE, PM8011_SIGNATURE_LEN);
	hw.cfg.proto_major = PM8011_PROTO_MAJOR;
	hw.cfg.proto_minor = PM8011_PROTO_MINOR;
	hw.cfg.capabilities = PM8011_CAP_SAS_STP | PM8011_CAP_SAS_SSP;
	hw.cfg.max_queues = 4;
	hw.cfg.max_queue_depth = 64;
	hw.cfg.max_transfer_bytes = 0x100000u;
	hw.cfg.max_phys = 8;
	hw.bda_ebda_seg = 0x9fc0u; /* 639 KiB */
	hw.bda_mem_kb = 639;
	hw.bda_hd_status = 0;
	hw.bda_hd_count = 1;
	hw.ivt_off[0x13] = 0x1234;
	hw.ivt_seg[0x13] = 0xf000;
	hw.fw_cq_phase = 1;
	hw.pit_status = 0x34u;
	hw.pit_reload = 0x10000u;
	hw.pit_read_us = 3u;
	hw.pit_stops_at_us = UINT64_MAX;
}

static void put_le16_raw(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)(v >> 8);
}

static void make_sata_identify_buf(uint8_t id[512], const char *model,
				   uint64_t sectors, bool lba48,
				   uint32_t sector_size)
{
	unsigned int i;

	memset(id, 0, 512);
	put_le16_raw(id + 49 * 2, 0x0300u); /* LBA + DMA */
	if (lba48) {
		put_le16_raw(id + 83 * 2, 0x4400u); /* valid + LBA48 */
		put_le16_raw(id + 100 * 2, (uint16_t)(sectors & 0xffffu));
		put_le16_raw(id + 101 * 2, (uint16_t)((sectors >> 16) & 0xffffu));
		put_le16_raw(id + 102 * 2, (uint16_t)((sectors >> 32) & 0xffffu));
		put_le16_raw(id + 103 * 2, (uint16_t)((sectors >> 48) & 0xffffu));
	} else {
		put_le16_raw(id + 60 * 2, (uint16_t)(sectors & 0xffffu));
		put_le16_raw(id + 61 * 2, (uint16_t)((sectors >> 16) & 0xffffu));
	}
	if (sector_size != 512u) {
		uint32_t words = sector_size / 2u;

		put_le16_raw(id + 106 * 2, 0x5000u); /* valid + logical > 512 */
		put_le16_raw(id + 117 * 2, (uint16_t)(words & 0xffffu));
		put_le16_raw(id + 118 * 2, (uint16_t)(words >> 16));
	}
	/* ATA byte-swapped 40-char model string */
	for (i = 0; i < 40u; i++) {
		char c = (i < strlen(model)) ? model[i] : ' ';

		id[27 * 2 + (i ^ 1u)] = (uint8_t)c;
	}
}

/* Words 10..19 of IDENTIFY DEVICE data, padded with spaces */
static void put_sata_serial(uint8_t id[512], const char *serial)
{
	for (unsigned int i = 0; i < 20u; i++)
		id[10 * 2 + (i ^ 1u)] = (uint8_t)(i < strlen(serial) ? serial[i] : ' ');
}

/* A command to a handle that no target has means that the ROM uses a stale one */
static const struct mock_target *mock_find_target(uint16_t handle)
{
	for (size_t i = 0; i < hw.topology_count; i++) {
		if (hw.topology[i].handle == handle)
			return &hw.topology[i];
	}
	assert(false);
	return NULL;
}

static void make_scsi_inquiry_buf(uint8_t inq[36], uint8_t pdt,
				  const char *vendor, const char *product)
{
	memset(inq, ' ', 36);
	inq[0] = pdt;
	memcpy(inq + 8, vendor, strlen(vendor) < 8 ? strlen(vendor) : 8);
	memcpy(inq + 16, product, strlen(product) < 16 ? strlen(product) : 16);
}

static bool mock_is_enclosure(uint16_t handle)
{
	return hw.ses_mode && handle >= MOCK_SES_FIRST &&
	       handle < MOCK_SES_FIRST + MOCK_SES_COUNT;
}

/* CHECK CONDITION with fixed-format sense data */
static uint16_t mock_check_condition(struct pm8011_bios_state *st,
				     struct pm8011_bios_cqe *cqe,
				     uint8_t key, uint8_t asc, uint8_t ascq)
{
	memset(st->aux, 0, 18);
	st->aux[0] = 0x70;
	st->aux[2] = key;
	st->aux[12] = asc;
	st->aux[13] = ascq;
	cqe->detail = 0x02u | (18u << 8) | (2u << 16);
	return PM8011_SC_DEVICE_ERROR;
}

/*
 * Upper case is SAS, lower case is SATA: H healthy, D times out on every command,
 * E answers with an error, a ATAPI. T, U and C time out only on TEST UNIT READY,
 * START STOP UNIT and READ CAPACITY(10).
 */
static uint16_t mock_script_sc(struct pm8011_bios_state *st,
			       const struct pm8011_bios_sqe *sqe,
			       struct pm8011_bios_cqe *cqe, uint16_t sc)
{
	unsigned int idx = sqe->target_id - MOCK_SCRIPT_FIRST;
	uint8_t op = 0xec;
	bool times_out = false;

	assert(idx < strlen(hw.script));
	hw.script_probed |= 1u << idx;
	if (sqe->opcode == PM8011_OP_SSP_EXEC)
		op = ((const struct pm8011_bios_ssp_cmd *)sqe->cmd)->cdb[0];

	switch (hw.script[idx]) {
	case 'D':
	case 'd':
		times_out = true;
		break;
	case 'T':
		times_out = op == 0x00;
		break;
	case 'U':
		if (op == 0x00)
			return mock_check_condition(st, cqe, 0x02, 0x04, 0x02);
		times_out = op == 0x1b;
		break;
	case 'C':
		times_out = op == 0x25;
		break;
	case 'E':
	case 'e':
		return PM8011_SC_DEVICE_ERROR;
	case 'a':
		st->bounce[1] = 0x80;
		break;
	default:
		break;
	}
	if (!times_out)
		return sc;
	hw.script_timeouts++;
	return PM8011_SC_TIMEOUT;
}

static bool mock_is_media_read(const struct pm8011_bios_sqe *sqe)
{
	if (sqe->opcode == PM8011_OP_STP_EXEC)
		return ((const struct pm8011_bios_stp_cmd *)sqe->cmd)->fis[2] == 0x25;
	return sqe->opcode == PM8011_OP_SSP_EXEC &&
	       ((const struct pm8011_bios_ssp_cmd *)sqe->cmd)->cdb[0] == 0x28;
}

/* What the test asks of READ commands; returns the status of the CQE */
static uint16_t mock_media_read_sc(struct pm8011_bios_state *st,
				   const struct pm8011_bios_sqe *sqe, uint16_t sc)
{
	assert(sqe->target_id < sizeof(hw.boot_code));
	if (hw.reads_time_out)
		return PM8011_SC_TIMEOUT;
	if (hw.unreadable_handle != 0u && sqe->target_id == hw.unreadable_handle)
		return PM8011_SC_DEVICE_ERROR;
	if (hw.boot_code[sqe->target_id] != 0u) {
		st->bounce[0] = hw.boot_code[sqe->target_id];
		st->bounce[510] = 0x55u;
		st->bounce[511] = 0xaau;
	}
	return sc;
}

static void mock_complete_sqe(struct pm8011_bios_state *st,
			      const struct pm8011_bios_sqe *sqe)
{
	struct pm8011_bios_cqe *cqe = &st->cq[hw.fw_cq_tail];
	bool is_media_read = mock_is_media_read(sqe);
	uint16_t sc = PM8011_SC_OK;

	if (is_media_read) {
		hw.media_reads++;
		hw.last_media_handle = sqe->target_id;
		if (hw.reads_get_no_cqe)
			return;
	}
	hw.commands_executed++;
	memset(cqe, 0, sizeof(*cqe));
	cqe->tag = sqe->tag;
	cqe->sq_head = hw.fw_sq_head;
	cqe->residual = hw.inject_residual;

	if (sqe->opcode == PM8011_OP_PHY_INFO) {
		struct pm8011_bios_phy_entry *tbl =
			(struct pm8011_bios_phy_entry *)st->bounce;

		hw.phy_polls++;
		memset(tbl, 0, 8 * sizeof(*tbl));
		for (unsigned int i = 0; i < 8; i++) {
			tbl[i].phy_id = (uint8_t)i;
			tbl[i].link_state = PM8011_LINK_DOWN;
			tbl[i].itct_handle = PM8011_NO_HANDLE;
		}
		if (hw.phy_polls <= hw.dfe_polls)
			tbl[5].flags = PM8011_BIOS_PHY_DFE_ACTIVE;
		if (!hw.empty_hba) {
			/* PHY 0: SATA 512B disk, handle 8 */
			tbl[0].link_state = PM8011_LINK_UP;
			tbl[0].protocol = PM8011_PHY_PROTO_SATA;
			tbl[0].itct_handle = (uint16_t)(8u + hw.phy_handle_shift);
			/* PHY 2: SAS 4Kn disk, handle 10 (delayed in slow_hdd_mode) */
			if (!hw.slow_hdd_mode || hw.phy_polls >= 6u) {
				tbl[2].link_state = PM8011_LINK_UP;
				tbl[2].protocol = PM8011_PHY_PROTO_SAS_SSP;
				tbl[2].itct_handle = (uint16_t)(10u + hw.phy_handle_shift);
				tbl[2].attached_sas_addr = MOCK_PHY2_SAS_ADDR;
			} else if (hw.phy_polls >= 2u) {
				/* Transitional: Up with NO_HANDLE awaiting IDENTIFY */
				tbl[2].link_state = PM8011_LINK_UP;
				tbl[2].protocol = PM8011_PHY_PROTO_SAS_SSP;
				tbl[2].itct_handle = PM8011_NO_HANDLE;
			}
		}
	} else if (sqe->opcode == PM8011_OP_TARGET_LIST) {
		struct pm8011_bios_target_list_hdr *hdr =
			(struct pm8011_bios_target_list_hdr *)st->bounce;
		struct pm8011_bios_target_entry *ents =
			(struct pm8011_bios_target_entry *)(st->bounce + sizeof(*hdr));
		uint16_t cnt = 0;

		assert(sqe->target_id == 0);
		assert(sqe->data_len == PM8011_BIOS_BOUNCE_SIZE);
		hw.tl_polls++;
		memset(st->bounce, 0, sqe->data_len);

		if (hw.script != NULL) {
			for (; hw.script[cnt] != '\0'; cnt++) {
				ents[cnt].itct_handle = (uint16_t)(MOCK_SCRIPT_FIRST + cnt);
				ents[cnt].protocol = hw.script[cnt] >= 'a'
					? PM8011_PHY_PROTO_SATA
					: PM8011_PHY_PROTO_SAS_SSP;
				ents[cnt].flags = PM8011_TARGET_FLAG_BEHIND_EXPANDER;
			}
			hdr->count = cnt;
			hdr->total_targets = cnt;
			hdr->generation = 1;
		} else if (hw.topology != NULL) {
			for (; cnt < hw.topology_count; cnt++) {
				const struct mock_target *t = &hw.topology[cnt];

				ents[cnt].itct_handle = t->handle;
				ents[cnt].protocol = t->protocol;
				ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
				ents[cnt].port_id = t->port_id;
				ents[cnt].expander_phy_id = t->phy;
				ents[cnt].flags = t->flags;
				ents[cnt].sas_addr = t->sas_addr;
			}
			hdr->count = cnt;
			hdr->total_targets = cnt;
			hdr->generation = 1;
		} else if (hw.expander_26_drives_mode) {
			/* 1 expander + 26 SATA/SAS drives behind expander (tests 24-disk cap) */
			ents[cnt].itct_handle = 8;
			ents[cnt].protocol = PM8011_PHY_PROTO_SAS_EXPANDER;
			ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
			ents[cnt].port_id = 0;
			ents[cnt].expander_phy_id = 0;
			ents[cnt].flags = PM8011_TARGET_FLAG_DIRECT_ATTACH;
			cnt++;
			for (uint16_t d = 0; d < 26u; d++) {
				ents[cnt].itct_handle = (uint16_t)(16u + d);
				ents[cnt].protocol = (d % 2u == 0u)
					? PM8011_PHY_PROTO_SATA
					: PM8011_PHY_PROTO_SAS_SSP;
				ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
				ents[cnt].port_id = 0;
				ents[cnt].expander_phy_id = (uint8_t)d;
				ents[cnt].flags = PM8011_TARGET_FLAG_BEHIND_EXPANDER;
				ents[cnt].parent_handle = 8;
				cnt++;
			}
			hdr->count = cnt;
			hdr->total_targets = cnt;
			hdr->generation = 1;
			hdr->flags = 0;
		} else if (hw.ses_mode) {
			/* 1 expander, then enclosure services, then a full set of SAS disks */
			ents[cnt].itct_handle = 8;
			ents[cnt].protocol = PM8011_PHY_PROTO_SAS_EXPANDER;
			ents[cnt].flags = PM8011_TARGET_FLAG_DIRECT_ATTACH;
			cnt++;
			for (uint16_t s = 0; s < MOCK_SES_COUNT + MOCK_SES_DISK_COUNT; s++) {
				ents[cnt].itct_handle = (uint16_t)(s < MOCK_SES_COUNT
					? MOCK_SES_FIRST + s
					: MOCK_SES_DISK_FIRST + s - MOCK_SES_COUNT);
				ents[cnt].protocol = PM8011_PHY_PROTO_SAS_SSP;
				ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
				ents[cnt].expander_phy_id = (uint8_t)s;
				ents[cnt].flags = PM8011_TARGET_FLAG_BEHIND_EXPANDER;
				ents[cnt].parent_handle = 8;
				cnt++;
			}
			hdr->count = cnt;
			hdr->total_targets = (uint16_t)(cnt + MOCK_SES_HIDDEN);
			hdr->generation = 1;
			hdr->flags = 0;
		} else if (hw.diag_fail_tur_mode || hw.never_ready_mode) {
			/* 1 expander + 1 SAS drive that never becomes usable */
			ents[cnt].itct_handle = 8;
			ents[cnt].protocol = PM8011_PHY_PROTO_SAS_EXPANDER;
			ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
			ents[cnt].port_id = 0;
			ents[cnt].flags = PM8011_TARGET_FLAG_DIRECT_ATTACH;
			cnt++;
			ents[cnt].itct_handle = 20;
			ents[cnt].protocol = PM8011_PHY_PROTO_SAS_SSP;
			ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
			ents[cnt].port_id = 0;
			ents[cnt].expander_phy_id = 0;
			ents[cnt].flags = PM8011_TARGET_FLAG_BEHIND_EXPANDER;
			ents[cnt].parent_handle = 8;
			cnt++;
			hdr->count = cnt;
			hdr->total_targets = cnt;
			hdr->generation = 1;
			hdr->flags = 0;
		} else if (hw.enterprise_sas_mode) {
			/* 1 expander + 3 SAS drives exercising 02/04/{00,09,0b,0f,11} & TASK_SET_FULL */
			ents[cnt].itct_handle = 8;
			ents[cnt].protocol = PM8011_PHY_PROTO_SAS_EXPANDER;
			ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
			ents[cnt].port_id = 0;
			ents[cnt].flags = PM8011_TARGET_FLAG_DIRECT_ATTACH;
			cnt++;
			for (uint16_t s = 0; s < 3u; s++) {
				ents[cnt].itct_handle = (uint16_t)(20u + s);
				ents[cnt].protocol = PM8011_PHY_PROTO_SAS_SSP;
				ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
				ents[cnt].port_id = 0;
				ents[cnt].expander_phy_id = (uint8_t)s;
				ents[cnt].flags = PM8011_TARGET_FLAG_BEHIND_EXPANDER;
				ents[cnt].parent_handle = 8;
				cnt++;
			}
			hdr->count = cnt;
			hdr->total_targets = cnt;
			hdr->generation = 1;
			hdr->flags = 0;
		} else if (!hw.empty_hba) {
			/* 12-LFF ProLiant expander + 3 SAS + 2 SATA drives */
			if (hw.tl_polls <= 2u) {
				/* Still discovering: expander present, DISCOVERY_IN_PROGRESS=1 */
				ents[cnt].itct_handle = 8;
				ents[cnt].protocol = PM8011_PHY_PROTO_SAS_EXPANDER;
				ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
				ents[cnt].port_id = 0;
				ents[cnt].flags = PM8011_TARGET_FLAG_DIRECT_ATTACH;
				cnt++;
				hdr->count = cnt;
				hdr->total_targets = cnt;
				hdr->generation = 1;
				hdr->flags = PM8011_TARGET_LIST_DISCOVERY_IN_PROGRESS;
			} else {
				/* Expander (must be skipped as non-block!) */
				ents[cnt].itct_handle = 8;
				ents[cnt].protocol = PM8011_PHY_PROTO_SAS_EXPANDER;
				ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
				ents[cnt].port_id = 0;
				ents[cnt].flags = PM8011_TARGET_FLAG_DIRECT_ATTACH;
				cnt++;
				/* 3 SAS drives behind expander (handles 20, 21, 22; bays E0, E1, E2) */
				for (uint16_t s = 0; s < 3u; s++) {
					ents[cnt].itct_handle = (uint16_t)(20u + s);
					ents[cnt].protocol = PM8011_PHY_PROTO_SAS_SSP;
					ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
					ents[cnt].port_id = 0;
					ents[cnt].expander_phy_id = (uint8_t)s;
					ents[cnt].flags = PM8011_TARGET_FLAG_BEHIND_EXPANDER;
					ents[cnt].parent_handle = 8;
					cnt++;
				}
				/* 2 SATA drives appear staggered at poll 5 (gen 2 -> 3) during settle window */
				if (hw.tl_polls >= 5u) {
					for (uint16_t s = 0; s < 2u; s++) {
						ents[cnt].itct_handle = (uint16_t)(30u + s);
						ents[cnt].protocol = PM8011_PHY_PROTO_SATA;
						ents[cnt].link_rate = PM8011_RATE_6_0_GBPS;
						ents[cnt].port_id = 0;
						ents[cnt].expander_phy_id = (uint8_t)(10u + s);
						ents[cnt].flags = PM8011_TARGET_FLAG_BEHIND_EXPANDER;
						ents[cnt].parent_handle = 8;
						cnt++;
					}
					hdr->generation = 3;
				} else {
					hdr->generation = 2;
				}
				hdr->count = cnt;
				hdr->total_targets = cnt;
				hdr->flags = 0;
			}
		}

		uint32_t used = (uint32_t)sizeof(*hdr) +
				(uint32_t)hdr->count * (uint32_t)sizeof(*ents);
		if (hw.expander_truncate_tl)
			cqe->residual = sqe->data_len - (used - 16u);
		else
			cqe->residual = sqe->data_len - used;
	} else if (sqe->opcode == PM8011_OP_STP_EXEC) {
		const struct pm8011_bios_stp_cmd *stp =
			(const struct pm8011_bios_stp_cmd *)sqe->cmd;
		uint8_t ata_cmd = stp->fis[2];
		const char *serial = "MOCK-SERIAL";

		if (hw.topology != NULL) {
			const struct mock_target *t = mock_find_target(sqe->target_id);

			assert(t->protocol == PM8011_PHY_PROTO_SATA);
			serial = t->serial;
		} else if (!hw.expander_mode && !hw.expander_26_drives_mode) {
			assert(sqe->target_id == 8u + hw.phy_handle_shift);
		}
		cqe->detail = hw.inject_stp_detail != 0u ? hw.inject_stp_detail : 0x00140050u;
		if (ata_cmd == 0xec) {
			make_sata_identify_buf(st->bounce, "MOCK-SATA-512",
					       MOCK_DISK_SECTORS_512, true, 512u);
			put_sata_serial(st->bounce, serial);
			if (hw.identify_times_out)
				sc = PM8011_SC_TIMEOUT;
		} else if (ata_cmd == 0x25 || ata_cmd == 0x35) {
			uint64_t lba = (uint64_t)stp->fis[4] |
				       ((uint64_t)stp->fis[5] << 8) |
				       ((uint64_t)stp->fis[6] << 16) |
				       ((uint64_t)stp->fis[8] << 24) |
				       ((uint64_t)stp->fis[9] << 32) |
				       ((uint64_t)stp->fis[10] << 40);
			uint16_t cnt = (uint16_t)(stp->fis[12] | ((uint16_t)stp->fis[13] << 8));
			assert(lba + cnt <= MOCK_DISK_SECTORS_512);
			assert(sqe->data_len == (uint32_t)cnt * 512u);
			if (ata_cmd == 0x25)
				memcpy(st->bounce, mock_sata_media + lba * 512u, sqe->data_len);
			else
				memcpy(mock_sata_media + lba * 512u, st->bounce, sqe->data_len);
		} else {
			sc = PM8011_SC_INVALID_PARAM;
		}
	} else if (sqe->opcode == PM8011_OP_SSP_EXEC) {
		const struct pm8011_bios_ssp_cmd *ssp =
			(const struct pm8011_bios_ssp_cmd *)sqe->cmd;
		uint8_t op = ssp->cdb[0];

		if (hw.topology != NULL)
			assert(mock_find_target(sqe->target_id)->protocol == PM8011_PHY_PROTO_SAS_SSP);
		else if (!hw.expander_mode && !hw.expander_26_drives_mode &&
			 !hw.enterprise_sas_mode && !hw.diag_fail_tur_mode &&
			 !hw.ses_mode && !hw.never_ready_mode)
			assert(sqe->target_id == 10u + hw.phy_handle_shift);
		if (op == 0x00) {
			unsigned int h_tur;

			hw.tur_calls++;
			assert(sqe->target_id < 256u);
			h_tur = ++hw.per_handle_tur[sqe->target_id];
			if (hw.diag_fail_tur_mode) {
				/* Fatal 05/20/00 ILLEGAL REQUEST -> drive skipped */
				memset(st->aux, 0, 18);
				st->aux[0] = 0x70;
				st->aux[2] = 0x05;
				st->aux[12] = 0x20;
				st->aux[13] = 0x00;
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x02u | (18u << 8) | (2u << 16);
			} else if (hw.never_ready_mode) {
				/* 02/04/01 Becoming Ready, for spin_up_us or forever */
				if (h_tur == 1u)
					hw.first_tur_us = hw.now_us;
				hw.last_tur_us = hw.now_us;
				if (hw.spin_up_us == 0u ||
				    hw.now_us - hw.first_tur_us < hw.spin_up_us)
					sc = mock_check_condition(st, cqe, 0x02, 0x04, 0x01);
			} else if (hw.enterprise_sas_mode) {
				if (sqe->target_id == 20u) {
					/* 02/04/00 -> 02/04/09 -> 02/04/0f (SSU) -> 02/04/11 -> 02/04/0b -> TSF -> BUSY -> UA -> SC_BUSY -> OK */
					if (h_tur == 1u || h_tur == 2u || h_tur == 3u || h_tur == 4u || h_tur == 5u) {
						static const uint8_t ascqs[5] = { 0x00u, 0x09u, 0x0fu, 0x11u, 0x0bu };
						memset(st->aux, 0, 18);
						st->aux[0] = 0x70;
						st->aux[2] = 0x02;
						st->aux[12] = 0x04;
						st->aux[13] = ascqs[h_tur - 1u];
						sc = PM8011_SC_DEVICE_ERROR;
						cqe->detail = 0x02u | (18u << 8) | (2u << 16);
					} else if (h_tur == 6u) {
						/* SCSI TASK_SET_FULL (0x28) */
						sc = PM8011_SC_DEVICE_ERROR;
						cqe->detail = 0x28u;
					} else if (h_tur == 7u) {
						/* SCSI BUSY (0x08) */
						sc = PM8011_SC_DEVICE_ERROR;
						cqe->detail = 0x08u;
					} else if (h_tur == 8u) {
						/* Unit Attention (0x06) */
						memset(st->aux, 0, 18);
						st->aux[0] = 0x70;
						st->aux[2] = 0x06;
						sc = PM8011_SC_DEVICE_ERROR;
						cqe->detail = 0x02u | (18u << 8) | (2u << 16);
					} else if (h_tur == 9u) {
						/* Firmware SC_BUSY */
						sc = PM8011_SC_BUSY;
					}
				} else if (sqe->target_id == 21u && h_tur == 1u) {
					/* 02/04/11 Enable Spinup Required -> must trigger SSU once */
					memset(st->aux, 0, 18);
					st->aux[0] = 0x70;
					st->aux[2] = 0x02;
					st->aux[12] = 0x04;
					st->aux[13] = 0x11;
					sc = PM8011_SC_DEVICE_ERROR;
					cqe->detail = 0x02u | (18u << 8) | (2u << 16);
				} else if (sqe->target_id == 22u && h_tur == 1u) {
					/* 02/04/0b Standby -> must trigger SSU once */
					memset(st->aux, 0, 18);
					st->aux[0] = 0x70;
					st->aux[2] = 0x02;
					st->aux[12] = 0x04;
					st->aux[13] = 0x0b;
					sc = PM8011_SC_DEVICE_ERROR;
					cqe->detail = 0x02u | (18u << 8) | (2u << 16);
				}
			} else if (hw.puis_mode && h_tur == 1u) {
				/* Fixed sense 02/04/02 PUIS -> triggers START STOP UNIT IMMED=1 */
				memset(st->aux, 0, 18);
				st->aux[0] = 0x70;
				st->aux[2] = 0x02;
				st->aux[12] = 0x04;
				st->aux[13] = 0x02;
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x02u | (18u << 8) | (2u << 16);
			} else if (hw.puis_mode && h_tur == 2u) {
				/* Descriptor sense 02/04/01 Becoming Ready */
				memset(st->aux, 0, 8);
				st->aux[0] = 0x72;
				st->aux[1] = 0x02;
				st->aux[2] = 0x04;
				st->aux[3] = 0x01;
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x02u | (8u << 8) | (2u << 16);
			} else if (hw.puis_mode && !hw.expander_mode && h_tur == 3u) {
				/* SCSI BUSY (0x08) */
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x08u;
			} else if (hw.puis_mode && !hw.expander_mode && h_tur == 4u) {
				/* Firmware SC_BUSY */
				sc = PM8011_SC_BUSY;
			}
		} else if (op == 0x1b) {
			/* START STOP UNIT with IMMED=1 (1B 01 00 00 01 00) */
			assert(ssp->cdb[1] == 1 && ssp->cdb[2] == 0 &&
			       ssp->cdb[3] == 0 && ssp->cdb[4] == 1 && ssp->cdb[5] == 0);
			assert(sqe->target_id < 256u);
			hw.start_stop_calls++;
			hw.per_handle_ssu[sqe->target_id]++;
			/* Verify Pass 1 issues START STOP UNIT before ANY handle receives a 2nd TUR */
			bool any_second_tur = false;
			for (unsigned int h = 0; h < 256u; h++) {
				if (hw.per_handle_tur[h] >= 2u)
					any_second_tur = true;
			}
			if (!any_second_tur)
				hw.ssu_order_before_second_tur++;
		} else if (op == 0x12) {
			assert(sqe->target_id < 256u);
			if (mock_is_enclosure(sqe->target_id)) {
				/* Enclosure services, or qualifier 1: no device at this LUN */
				make_scsi_inquiry_buf(st->bounce,
						      (sqe->target_id & 1u) != 0u ? 0x20 : 0x0d,
						      "HP", "MSA70");
			} else if (hw.ses_mode && sqe->target_id == MOCK_SES_DISK_FIRST &&
				   hw.per_handle_tur[sqe->target_id] == 0u) {
				/* This disk answers INQUIRY only after a TUR */
				sc = mock_check_condition(st, cqe, 0x02, 0x04, 0x01);
			} else {
				make_scsi_inquiry_buf(st->bounce, 0x00, "MOCKSAS", "DRIVE-4KN");
			}
			if (hw.inject_inquiry_residual != 0u) {
				cqe->residual = hw.inject_inquiry_residual;
			} else if (hw.puis_mode) {
				/* Short INQUIRY (residual 4) must still succeed */
				cqe->residual = 4u;
			}
		} else if (op == 0x25) {
			uint32_t last = MOCK_DISK_SECTORS_4K - 1u;
			uint32_t blen = 4096u;
			st->bounce[0] = (uint8_t)(last >> 24);
			st->bounce[1] = (uint8_t)(last >> 16);
			st->bounce[2] = (uint8_t)(last >> 8);
			st->bounce[3] = (uint8_t)(last);
			st->bounce[4] = (uint8_t)(blen >> 24);
			st->bounce[5] = (uint8_t)(blen >> 16);
			st->bounce[6] = (uint8_t)(blen >> 8);
			st->bounce[7] = (uint8_t)(blen);
		} else if (op == 0x28 || op == 0x2a) {
			if (hw.inject_sas_ua_io > 0u) {
				hw.inject_sas_ua_io--;
				memset(st->aux, 0, 18);
				st->aux[0] = 0x70;
				st->aux[2] = 0x06; /* Unit Attention */
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x02u | (18u << 8) | (2u << 16);
			} else if (hw.inject_sas_busy_io > 0u) {
				hw.inject_sas_busy_io--;
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x08u; /* SCSI BUSY */
			} else if (hw.inject_sas_tsf_io > 0u) {
				hw.inject_sas_tsf_io--;
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x28u; /* SCSI TASK_SET_FULL */
			} else if (hw.inject_sas_not_ready_io > 0u) {
				hw.inject_sas_not_ready_io--;
				sc = mock_check_condition(st, cqe, 0x02, 0x04, hw.not_ready_ascq);
			} else {
				uint32_t lba = ((uint32_t)ssp->cdb[2] << 24) |
					       ((uint32_t)ssp->cdb[3] << 16) |
					       ((uint32_t)ssp->cdb[4] << 8) |
					       (uint32_t)ssp->cdb[5];
				uint16_t cnt = (uint16_t)(((uint16_t)ssp->cdb[7] << 8) | ssp->cdb[8]);
				assert(lba + cnt <= MOCK_DISK_SECTORS_4K);
				assert(sqe->data_len == (uint32_t)cnt * 4096u);
				if (op == 0x28)
					memcpy(st->bounce, mock_sas_media + (size_t)lba * 4096u, sqe->data_len);
				else
					memcpy(mock_sas_media + (size_t)lba * 4096u, st->bounce, sqe->data_len);
			}
		} else {
			sc = PM8011_SC_INVALID_PARAM;
		}
	}

	if (is_media_read)
		sc = mock_media_read_sc(st, sqe, sc);
	if (hw.script != NULL && (sqe->opcode == PM8011_OP_STP_EXEC ||
				  sqe->opcode == PM8011_OP_SSP_EXEC))
		sc = mock_script_sc(st, sqe, cqe, sc);
	if (hw.inject_sc != 0u) {
		sc = hw.inject_sc;
		if (hw.inject_sc_more > 0u)
			hw.inject_sc_more--;
		else
			hw.inject_sc = 0u;
	}
	cqe->status = (uint16_t)((sc << 1) | hw.fw_cq_phase);
	hw.fw_cq_tail = (uint16_t)((hw.fw_cq_tail + 1u) & (PM8011_BIOS_QUEUE_DEPTH - 1u));
	if (hw.fw_cq_tail == 0)
		hw.fw_cq_phase ^= 1u;
}

static bool mock_is_zero(const void *p, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		if (((const uint8_t *)p)[i] != 0u)
			return false;
	}
	return true;
}

static void mock_reg_write(uint16_t off, uint32_t val)
{
	if (off == PM8011_REG_OUTBOUND_INTR_MASK) {
		hw.intr_mask = val;
	} else if (off == PM8011_REG_INBOUND_DOORBELL) {
		if (val & PM8011_DB_SOFT_RESET) {
			hw.soft_reset_count++;
			hw.console_len_at_reset = hw.console_len;
			hw.pci_cmd_at_reset = hw.pci_cmd;
			if (hw.soft_reset_stuck) {
				/* The firmware never acknowledges and keeps its state */
				hw.doorbell = PM8011_DB_SOFT_RESET;
				return;
			}
			hw.running = false;
			hw.scratchpad = PM8011_FW_STATE_READY;
			hw.fw_sq_head = 0;
			hw.fw_cq_tail = 0;
			hw.fw_cq_phase = 1;
		}
		if (val & PM8011_DB_CFG_COMMIT) {
			assert(hw.cfg.host_proto_major == 1);
			assert(hw.cfg.host_features == PM8011_FEAT_POLLING);
			assert(hw.cfg.num_queues == 1);
			assert(hw.cfg.queue_depth == PM8011_MIN_QUEUE_DEPTH);
			assert(hw.cfg.host_page_size == 4096);
			assert(hw.cfg.cmd_timeout_ms == PM8011_BIOS_FW_CMD_TIMEOUT_MS);
			assert((hw.cfg.queue_desc_addr & 63u) == 0);
			for (size_t z = 0; z < sizeof(hw.cfg.reserved4); z++)
				assert(hw.cfg.reserved4[z] == 0u);
			/* The queues are empty and the controller may read them */
			assert(hw.scratchpad == PM8011_FW_STATE_READY);
			assert((hw.pci_cmd & 0x0004u) != 0u);
			assert(mock_is_zero(hw.active_state->sq, sizeof(hw.active_state->sq)));
			assert(mock_is_zero(hw.active_state->cq, sizeof(hw.active_state->cq)));
			if (hw.reject_commit) {
				hw.cfg.last_error = 5u;
			} else {
				hw.running = true;
				hw.scratchpad = PM8011_FW_STATE_RUNNING;
			}
		}
		hw.doorbell = 0;
	} else if (off == PM8011_REG_INBOUND_POST_Q) {
		uint16_t new_tail = (uint16_t)(val & 0xffffu);

		hw.post_q_writes++;
		if (hw.drop_completions)
			return;
		assert(hw.running && hw.active_state != NULL);
		while (hw.fw_sq_head != new_tail) {
			struct pm8011_bios_sqe sqe = hw.active_state->sq[hw.fw_sq_head];

			hw.fw_sq_head = (uint16_t)((hw.fw_sq_head + 1u) &
						   (PM8011_BIOS_QUEUE_DEPTH - 1u));
			mock_complete_sqe(hw.active_state, &sqe);
		}
	}
}

static uint32_t mock_reg_read(uint16_t off)
{
	switch (off) {
	case PM8011_REG_INBOUND_DOORBELL: return hw.doorbell;
	case PM8011_REG_OUTBOUND_INTR_MASK: return hw.intr_mask;
	case PM8011_REG_SCRATCHPAD:
		if (hw.booting_reads_left > 0u) {
			hw.booting_reads_left--;
			return PM8011_FW_STATE_BOOTING;
		}
		return hw.scratchpad;
	case PM8011_REG_CTCFG_OFFSET: return hw.ctcfg;
	case PM8011_REG_CTMEM_OFFSET: return hw.ctmem;
	default: return 0;
	}
}

/* Mock implementations of head.S primitives */
uint32_t pm8011_mmio_read32(uint32_t phys_addr)
{
	assert(phys_addr >= MOCK_BAR0_BASE && phys_addr < MOCK_BAR0_BASE + PM8011_BIOS_BAR0_SIZE);
	uint32_t off = phys_addr - MOCK_BAR0_BASE;

	if (off >= MOCK_CTMEM_OFF && off + 4 <= MOCK_CTMEM_OFF + sizeof(hw.cfg)) {
		uint32_t v;

		memcpy(&v, (const uint8_t *)&hw.cfg + (off - MOCK_CTMEM_OFF), 4);
		return v;
	}
	if (hw.log_off != 0u && off >= hw.log_off &&
	    off + 4u <= hw.log_off + sizeof(hw.log_ring)) {
		uint32_t v;

		memcpy(&v, hw.log_ring + (off - hw.log_off), 4);
		return v;
	}
	return mock_reg_read((uint16_t)off);
}

void pm8011_mmio_write32(uint32_t phys_addr, uint32_t val)
{
	assert(phys_addr >= MOCK_BAR0_BASE && phys_addr < MOCK_BAR0_BASE + PM8011_BIOS_BAR0_SIZE);
	uint32_t off = phys_addr - MOCK_BAR0_BASE;

	hw.mmio_writes++;
	if (off >= MOCK_CTMEM_OFF && off + 4 <= MOCK_CTMEM_OFF + sizeof(hw.cfg)) {
		memcpy((uint8_t *)&hw.cfg + (off - MOCK_CTMEM_OFF), &val, 4);
		return;
	}
	mock_reg_write((uint16_t)off, val);
}

uint16_t bios_pit0_read(void)
{
	uint64_t t, clocks;

	hw.pit_reads++;
	if (!hw.realtime)
		return 0u;
	hw.now_us += hw.pit_read_us;
	t = hw.now_us < hw.pit_stops_at_us ? hw.now_us : hw.pit_stops_at_us;
	clocks = t * 1193182u / 1000000u;
	/* A full count of 0x10000 reads as 0 */
	if (hw.pit_by_two)
		return (uint16_t)(hw.pit_reload - 2u * (clocks % (hw.pit_reload / 2u)));
	return (uint16_t)(hw.pit_reload - clocks % hw.pit_reload);
}

uint8_t bios_pit0_status(void)
{
	return hw.pit_status;
}

uint32_t bios_io_in32(uint16_t port)
{
	assert(port >= MOCK_BAR4_BASE && port < MOCK_BAR4_BASE + 0x100u);
	if (hw.bar4_broken)
		return 0xffffffffu;
	if (hw.bar4_zero)
		return 0x00000000u;
	return mock_reg_read((uint16_t)(port - MOCK_BAR4_BASE));
}

void bios_io_out32(uint16_t port, uint32_t val)
{
	assert(port >= MOCK_BAR4_BASE && port < MOCK_BAR4_BASE + 0x100u);
	hw.io_writes++;
	mock_reg_write((uint16_t)(port - MOCK_BAR4_BASE), val);
}

int bios_pci_read32(uint16_t bdf, uint16_t reg, uint32_t *out)
{
	(void)bdf;
	if (reg == 0x10u) { *out = hw.bar0_cfg; return 0; }
	if (reg == 0x14u) { *out = 0u; return 0; }
	if (reg == 0x20u) { *out = hw.bar4_cfg; return 0; }
	return -1;
}

int bios_pci_read16(uint16_t bdf, uint16_t reg, uint16_t *out)
{
	(void)bdf;
	if (reg == 0x04u) { *out = hw.pci_cmd; return 0; }
	return -1;
}

int bios_pci_write16(uint16_t bdf, uint16_t reg, uint16_t val)
{
	(void)bdf;
	if (reg == 0x04u) { hw.pci_cmd = val; return 0; }
	return -1;
}

void bios_putc(char c)
{
	if (hw.console_len + 1 < sizeof(hw.console))
		hw.console[hw.console_len++] = c;
}

void bios_puts_cs(const char *s)
{
	while (*s)
		bios_putc(*s++);
}

void bios_copy_from_far(void *dst, uint16_t src_seg, uint16_t src_off, uint16_t len)
{
	uint32_t lin = ((uint32_t)src_seg << 4) + src_off;

	/* Catch any 16-bit 64 KiB segment-wrap bug immediately */
	assert((uint32_t)src_off + len <= 0x10000u);
	assert(lin + len <= MOCK_RAM_SIZE);
	memcpy(dst, mock_ram + lin, len);
}

void bios_copy_to_far(uint16_t dst_seg, uint16_t dst_off, const void *src, uint16_t len)
{
	uint32_t lin = ((uint32_t)dst_seg << 4) + dst_off;

	/* Catch any 16-bit 64 KiB segment-wrap bug immediately */
	assert((uint32_t)dst_off + len <= 0x10000u);
	assert(lin + len <= MOCK_RAM_SIZE);
	memcpy(mock_ram + lin, src, len);
}

uint8_t bios_bda_read8(uint16_t off)
{
	if (off == BDA_HD_COUNT)
		return hw.bda_hd_count;
	if (off == BDA_HD_STATUS)
		return hw.bda_hd_status;
	assert(false);
	return 0;
}

void bios_bda_write8(uint16_t off, uint8_t val)
{
	if (off == BDA_HD_COUNT) {
		hw.bda_hd_count = val;
		return;
	}
	if (off == BDA_HD_STATUS) {
		hw.bda_hd_status = val;
		return;
	}
	assert(false);
}

uint16_t bios_bda_read16(uint16_t off)
{
	if (off == BDA_BASE_MEM_KB)
		return hw.bda_mem_kb;
	if (off == BDA_EBDA_SEG)
		return hw.bda_ebda_seg;
	assert(false);
	return 0;
}

void bios_bda_write16(uint16_t off, uint16_t val)
{
	if (off == BDA_EBDA_SEG) {
		hw.bda_ebda_seg = val;
		return;
	}
	assert(off == BDA_BASE_MEM_KB);
	hw.bda_mem_kb = val;
}

void bios_move_seg_kb(uint16_t dst_seg, uint16_t src_seg, uint8_t kb)
{
	uint32_t dst = (uint32_t)dst_seg << 4, src = (uint32_t)src_seg << 4;
	uint32_t len = (uint32_t)kb * 1024u;

	/* What head.S relies on */
	assert(kb >= 1u && dst % 1024u == 0u && src % 1024u == 0u);
	assert(dst + len <= MOCK_RAM_SIZE && src + len <= MOCK_RAM_SIZE);
	memmove(mock_ram + dst, mock_ram + src, len);
}

uint8_t bios_far_read8(uint16_t seg, uint16_t off)
{
	uint32_t lin = ((uint32_t)seg << 4) + off;

	assert(lin < MOCK_RAM_SIZE);
	return mock_ram[lin];
}

uint32_t bios_bda_ticks32(void)
{
	if (hw.bda_frozen)
		return hw.bda_ticks;
	if (hw.realtime)
		return (uint32_t)(hw.now_us / 54925u);	/* IRQ0 at 18.2065 Hz */
	if (hw.polls_per_tick != 0u)
		return hw.pit_reads / hw.polls_per_tick;
	return ++hw.bda_ticks;
}

void bios_ivt_read(uint8_t vec, uint16_t *off, uint16_t *seg)
{
	*off = hw.ivt_off[vec];
	*seg = hw.ivt_seg[vec];
}

void bios_ivt_write(uint8_t vec, uint16_t off, uint16_t seg)
{
	hw.ivt_off[vec] = off;
	hw.ivt_seg[vec] = seg;
}

void bios_scratch_write16(uint16_t off, uint16_t val)
{
	assert((size_t)off + 2u <= sizeof(hw.scratch));
	memcpy(hw.scratch + off, &val, 2);
}

void bios_scratch_write8(uint16_t off, uint8_t val)
{
	assert(off < sizeof(hw.scratch));
	hw.scratch[off] = val;
}

static bool mock_vector_is(uint8_t vec, uint16_t off)
{
	return hw.ivt_seg[vec] == MOCK_ROM_SEG && hw.ivt_off[vec] == off;
}

/* As int12_isr and int15_isr do: our handlers answer from the BDA */
uint16_t bios_int12_mem_kb(void)
{
	if (mock_vector_is(0x12u, MOCK_INT12_OFF) || hw.bios_mem_kb == 0u)
		return hw.bda_mem_kb;
	return hw.bios_mem_kb;
}

uint16_t bios_int15_ebda_seg(void)
{
	if (mock_vector_is(0x15u, MOCK_INT15_OFF))
		return hw.bda_ebda_seg;
	if (hw.no_int15_c1)
		return 0u;
	return hw.bios_ebda_seg != 0u ? hw.bios_ebda_seg : hw.bda_ebda_seg;
}

uint16_t bios_get_cs(void) { return MOCK_ROM_SEG; }
uint16_t bios_get_int12_isr_off(void) { return MOCK_INT12_OFF; }
uint16_t bios_get_int13_isr_off(void) { return MOCK_INT13_OFF; }
uint16_t bios_get_int15_isr_off(void) { return MOCK_INT15_OFF; }
uint16_t bios_get_state_seg(void) { return hw.state_seg; }
void bios_set_state_seg(uint16_t seg)
{
	if (!hw.state_seg_readonly)
		hw.state_seg = seg;
}

uint8_t bios_run_on_state_stack(uint16_t state_seg, uint16_t bdf,
				uint32_t bar0, uint32_t ctmem,
				uint16_t bar4, uint8_t has_bar4)
{
	uint32_t phys = ((uint32_t)state_seg << 4) + PM8011_BIOS_STATE_OFF;
	struct pm8011_bios_state *st = (struct pm8011_bios_state *)(mock_ram + phys);

	assert((phys & 63u) == 0);
	hw.active_state = st;
	return pm8011_init_controller(st, bdf, bar0, ctmem, bar4, has_bar4);
}

/* =========================================================================
 * Unit Tests
 * ========================================================================= */

static void test_chs_to_lba(void)
{
	uint64_t lba = 0;

	assert(pm8011_chs_to_lba(0, 0, 1, &lba) && lba == 0);
	assert(pm8011_chs_to_lba(0, 0, 63, &lba) && lba == 62);
	assert(pm8011_chs_to_lba(0, 1, 1, &lba) && lba == 63);
	assert(pm8011_chs_to_lba(1, 0, 1, &lba) && lba == 255u * 63u);
	assert(pm8011_chs_to_lba(1023, 254, 63, &lba) &&
	       lba == ((uint64_t)1023 * 255 + 254) * 63 + 62);
	/* Invalid sector 0, sector > 63, head >= 255 */
	assert(!pm8011_chs_to_lba(0, 0, 0, &lba));
	assert(!pm8011_chs_to_lba(0, 0, 64, &lba));
	assert(!pm8011_chs_to_lba(0, 255, 1, &lba));
}

static void test_ata_identify_parser(void)
{
	uint8_t id[512];
	struct pm8011_bios_disk d;

	/* LBA48 512B */
	memset(&d, 0, sizeof(d));
	make_sata_identify_buf(id, "ST4000NM0033-9ZM170", 7814037168ULL, true, 512u);
	assert(pm8011_parse_ata_identify(id, &d));
	assert(strcmp(d.model, "ST4000NM0033-9ZM170") == 0);
	assert(d.total_sectors == 7814037168ULL);
	assert(d.sector_size == 512u);
	assert((d.flags & PM8011_BIOS_DISK_LBA48) != 0u);

	/* 40-char model truncates cleanly at 27 chars + NUL (no buffer overflow) */
	memset(&d, 0, sizeof(d));
	make_sata_identify_buf(id, "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ1234", 1024ULL, true, 512u);
	assert(pm8011_parse_ata_identify(id, &d));
	assert(strlen(d.model) == 27u);
	assert(strcmp(d.model, "0123456789ABCDEFGHIJKLMNOPQ") == 0);

	/* LBA28 512B */
	memset(&d, 0, sizeof(d));
	make_sata_identify_buf(id, "LEGACY-ATA-40G", 78165360ULL, false, 512u);
	assert(pm8011_parse_ata_identify(id, &d));
	assert(strcmp(d.model, "LEGACY-ATA-40G") == 0);
	assert(d.total_sectors == 78165360ULL);
	assert((d.flags & PM8011_BIOS_DISK_LBA48) == 0u);

	/* 4Kn LBA48 */
	memset(&d, 0, sizeof(d));
	make_sata_identify_buf(id, "WDC-4KN-DRIVE", 1953506646ULL, true, 4096u);
	assert(pm8011_parse_ata_identify(id, &d));
	assert(d.sector_size == 4096u);
	assert(d.total_sectors == 1953506646ULL);

	/* ATAPI rejected */
	put_le16_raw(id + 0, 0x8580u);
	assert(!pm8011_parse_ata_identify(id, &d));
}

static void test_scsi_parsers(void)
{
	uint8_t inq[36];
	uint8_t rc10[8];
	uint8_t rc16[32];
	struct pm8011_bios_disk d;
	uint32_t last32 = 0, blen = 0;
	uint64_t last64 = 0;

	memset(&d, 0, sizeof(d));
	make_scsi_inquiry_buf(inq, 0x00, "HGST", "HUS726040AL5210");
	assert(pm8011_parse_scsi_inquiry(inq, &d));
	assert(strcmp(d.model, "HGST HUS726040AL5210") == 0);

	/* Reject enclosure (PDT 0x0D) */
	make_scsi_inquiry_buf(inq, 0x0d, "HP", "MSA70");
	assert(!pm8011_parse_scsi_inquiry(inq, &d));

	/* Reject a disk type with a non-zero peripheral qualifier: nothing is connected */
	make_scsi_inquiry_buf(inq, 0x20, "HP", "NO-LUN");
	assert(!pm8011_parse_scsi_inquiry(inq, &d));

	/* Accept a reduced block command device (PDT 0x0E) */
	make_scsi_inquiry_buf(inq, 0x0e, "HP", "RBC-DISK");
	assert(pm8011_parse_scsi_inquiry(inq, &d));

	/* READ CAPACITY(10): 512B */
	memset(rc10, 0, sizeof(rc10));
	rc10[3] = 99;
	rc10[6] = 0x02; /* 512 */
	assert(pm8011_parse_scsi_rc10(rc10, &last32, &blen));
	assert(last32 == 99u && blen == 512u);

	/* READ CAPACITY(16): >2 TiB, 4Kn */
	memset(rc16, 0, sizeof(rc16));
	rc16[3] = 0x01; /* 0x00000001_00000000 */
	rc16[10] = 0x10; /* 4096 */
	assert(pm8011_parse_scsi_rc16(rc16, &last64, &blen));
	assert(last64 == 0x100000000ULL && blen == 4096u);
}

static void test_fis_and_cdb_builders(void)
{
	uint8_t fis[20], cdb[16], cdb_len = 0;

	/* ATA LBA48 READ */
	pm8011_build_ata_rw_fis(fis, false, true, 0x112233445566ULL, 8);
	assert(fis[0] == 0x27 && fis[1] == 0x80 && fis[2] == 0x25);
	assert(fis[4] == 0x66 && fis[5] == 0x55 && fis[6] == 0x44);
	assert(fis[7] == 0x40);
	assert(fis[8] == 0x33 && fis[9] == 0x22 && fis[10] == 0x11);
	assert(fis[12] == 8 && fis[13] == 0);

	/* ATA LBA28 WRITE */
	pm8011_build_ata_rw_fis(fis, true, false, 0x0abcdef0ULL, 4);
	assert(fis[2] == 0xca && fis[7] == 0x4a && fis[12] == 4);

	/* SCSI READ(10) */
	pm8011_build_scsi_rw_cdb(cdb, &cdb_len, false, 0x12345678ULL, 8);
	assert(cdb_len == 10 && cdb[0] == 0x28);
	assert(cdb[2] == 0x12 && cdb[3] == 0x34 && cdb[4] == 0x56 && cdb[5] == 0x78);
	assert(cdb[7] == 0x00 && cdb[8] == 0x08);

	/* SCSI WRITE(16) */
	pm8011_build_scsi_rw_cdb(cdb, &cdb_len, true, 0x0000000512345678ULL, 2);
	assert(cdb_len == 16 && cdb[0] == 0x8a);
	assert(cdb[5] == 0x05 && cdb[6] == 0x12 && cdb[9] == 0x78 && cdb[13] == 2);

	/* 2 TiB boundary: lba + count > 0xFFFFFFFF MUST use READ/WRITE(16) */
	pm8011_build_scsi_rw_cdb(cdb, &cdb_len, false, 0xfffffffeULL, 2);
	assert(cdb_len == 16 && cdb[0] == 0x88);
	pm8011_build_scsi_rw_cdb(cdb, &cdb_len, true, 0xfffffffdULL, 2);
	assert(cdb_len == 10 && cdb[0] == 0x2a);
}

static void test_stock_firmware_fast_bail(void)
{
	uint8_t drives;

	mock_reset();
	/* Stock HPE Smart Array scratchpad */
	hw.scratchpad = 0xffff0000u;
	memcpy(hw.cfg.signature, "CISS\0\0\0\0", 8);

	drives = pm8011_rom_init(0x0100u);
	assert(drives == 0u);
	assert(pm8011_ddim_return(drives) == 0x0000u);

	/* Zero memory reserved, zero register writes, g_state_seg stays 0 */
	assert(hw.bda_mem_kb == 639);
	assert(hw.state_seg == 0);
	assert(hw.io_writes == 0 && hw.mmio_writes == 0);
	assert(hw.console_len == 0);
}

static void test_full_init_bcv_and_int13(void)
{
	struct pm8011_bios_state *st;
	struct bios_regs r;
	struct edd_dap dap;
	struct edd_drive_params edd;
	uint8_t pattern[12 * 512];
	uint8_t readback[12 * 512];
	uint8_t blk4k[4096], blk4k_rd[4096];
	unsigned int mmio_before_io;

	mock_reset();
	for (size_t i = 0; i < sizeof(mock_sata_media); i++)
		mock_sata_media[i] = (uint8_t)((i * 37u + 11u) & 0xffu);
	for (size_t i = 0; i < sizeof(mock_sas_media); i++)
		mock_sas_media[i] = (uint8_t)((i * 73u + 5u) & 0xffu);

	/* 1. POST init */
	uint8_t drives = pm8011_rom_init(0x0100u);
	assert(drives == 2u);
	assert(pm8011_ddim_return(drives) == 0x0120u);
	assert(hw.bda_mem_kb == 639 - PM8011_BIOS_RESERVE_KB);
	assert(hw.state_seg == hw.bda_mem_kb * 64u);
	st = hw.active_state;
	assert(st != NULL);
	assert(st->num_drives == 2);
	assert(st->disks[0].protocol == PM8011_PHY_PROTO_SATA && st->disks[0].itct_handle == 8);
	assert(st->disks[1].protocol == PM8011_PHY_PROTO_SAS_SSP && st->disks[1].itct_handle == 10);
	assert(st->disks[0].identity != 0u && st->disks[1].identity == MOCK_PHY2_SAS_ADDR);
	assert(strstr(hw.console, "PM8011 Open HBA BIOS v" PM8011_ROM_VERSION " - 2 drive(s) found") != NULL);
	assert(strstr(hw.console, "MOCK-SATA-512") != NULL);
	assert(strstr(hw.console, "MOCKSAS DRIVE-4KN") != NULL);

	/* 2. BCV hooks INT 13h */
	pm8011_rom_bcv(st);
	assert(st->first_drive == 0x81u); /* 1 existing drive (0x80) -> ours are 0x81, 0x82 */
	assert(hw.bda_hd_count == 3u);
	assert(hw.ivt_off[0x13] == 0x0240u && hw.ivt_seg[0x13] == 0xc800u);
	assert(st->orig_int13_off == 0x1234u && st->orig_int13_seg == 0xf000u);

	/* Verify BAR4 hot path: ZERO MMIO writes during INT 13h I/O! */
	mmio_before_io = hw.mmio_writes;

	/* 3. INT 13h AH=00h Reset */
	memset(&r, 0, sizeof(r));
	r.ax = 0x0000u; r.dx = 0x0081u; r.flags = 1u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0);

	/* 4. INT 13h AH=08h Get Drive Parameters */
	memset(&r, 0, sizeof(r));
	r.ax = 0x0800u; r.dx = 0x0081u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0);
	assert((r.dx >> 8) == 254u && (r.dx & 0xffu) == 3u);
	assert((r.cx & 0x3fu) == 63u);

	/* 5. INT 13h AH=15h Get Disk Type (AH=0x03 with CF=0!) */
	memset(&r, 0, sizeof(r));
	r.ax = 0x1500u; r.dx = 0x0081u; r.flags = 1u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0x03u);
	assert((((uint32_t)r.cx << 16) | r.dx) == MOCK_DISK_SECTORS_512);

	/* 6. INT 13h AH=41h Check Extensions Present (EDD 3.0) */
	memset(&r, 0, sizeof(r));
	r.ax = 0x4100u; r.bx = 0x55aau; r.dx = 0x0081u; r.flags = 1u;
	hw.bda_hd_status = 0xeeu;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0x30u);
	assert(r.bx == 0xaa55u && r.cx == 0x0005u);
	assert(hw.bda_hd_status == INT13_OK);

	/* 7. INT 13h AH=02h CHS Read (3 sectors at C=0, H=0, S=2 -> LBA 1) */
	memset(&r, 0, sizeof(r));
	r.ax = 0x0203u; r.cx = 0x0002u; r.dx = 0x0081u;
	r.es = 0x2000u; r.bx = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && r.ax == 0x0003u);
	assert(memcmp(mock_ram + 0x20000u, mock_sata_media + 512u, 3u * 512u) == 0);

	/* 8. INT 13h AH=03h CHS Write + AH=02h Readback */
	memset(mock_ram + 0x22000u, 0xa5, 2u * 512u);
	memset(&r, 0, sizeof(r));
	r.ax = 0x0302u; r.cx = 0x0005u; r.dx = 0x0081u; /* LBA 4 */
	r.es = 0x2200u; r.bx = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && r.ax == 0x0002u);
	assert(memcmp(mock_sata_media + 4u * 512u, mock_ram + 0x22000u, 2u * 512u) == 0);

	/* 9. INT 13h AH=43h / AH=42h Multi-chunk EDD Write + Read (12 sectors = 6 KiB > 4 KiB bounce!) */
	for (size_t i = 0; i < sizeof(pattern); i++)
		pattern[i] = (uint8_t)((i * 13u + 7u) & 0xffu);
	memcpy(mock_ram + 0x30000u, pattern, sizeof(pattern));

	memset(&dap, 0, sizeof(dap));
	dap.size = 16; dap.count = 12; dap.buf_seg = 0x3000u; dap.buf_off = 0x0000u; dap.lba = 10;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));

	memset(&r, 0, sizeof(r));
	r.ax = 0x4300u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0);

	/* Read back into 0x3400:0007 (non-zero offset testing seg:off normalization!) */
	dap.buf_seg = 0x3400u; dap.buf_off = 0x0007u; dap.count = 12; dap.lba = 10;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4200u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0);
	memcpy(readback, mock_ram + 0x34007u, sizeof(readback));
	assert(memcmp(pattern, readback, sizeof(pattern)) == 0);

	/* 10. INT 13h AH=42h/43h on 4Kn SAS drive (DL=0x82) */
	for (size_t i = 0; i < sizeof(blk4k); i++)
		blk4k[i] = (uint8_t)(0x5au ^ (i & 0xffu));
	memcpy(mock_ram + 0x40000u, blk4k, 4096u);
	dap.size = 16; dap.count = 1; dap.buf_seg = 0x4000u; dap.buf_off = 0; dap.lba = 3;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4300u; r.dx = 0x0082u; r.ds = 0x1000u; r.si = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0);

	dap.buf_seg = 0x4200u; dap.buf_off = 0; dap.count = 1; dap.lba = 3;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4200u; r.dx = 0x0082u; r.ds = 0x1000u; r.si = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0);
	memcpy(blk4k_rd, mock_ram + 0x42000u, 4096u);
	assert(memcmp(blk4k, blk4k_rd, 4096u) == 0);

	/* 11. INT 13h AH=48h Extended Get Drive Parameters (4Kn SAS drive) */
	memset(&edd, 0, sizeof(edd));
	edd.size = 30;
	memcpy(mock_ram + 0x10100u, &edd, sizeof(edd));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4800u; r.dx = 0x0082u; r.ds = 0x1000u; r.si = 0x0100u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0);
	memcpy(&edd, mock_ram + 0x10100u, sizeof(edd));
	assert(edd.size == 30u && edd.flags == 0x0003u);
	assert(edd.heads == 255u && edd.spt == 63u);
	assert(edd.total_sectors == MOCK_DISK_SECTORS_4K);
	assert(edd.bytes_per_sector == 4096u);

	/* 12. Out-of-range LBA sets CF=1, AH=0x04, updates BDA[0x40:0x74], and AH=01h reports 0x04 */
	dap.size = 16; dap.count = 1; dap.buf_seg = 0x4200u; dap.buf_off = 0; dap.lba = 9999;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4200u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 1u && (r.ax >> 8) == INT13_ERR_SECTOR_NOT_FOUND);
	assert(hw.bda_hd_status == INT13_ERR_SECTOR_NOT_FOUND);

	memset(&r, 0, sizeof(r));
	r.ax = 0x0100u; r.dx = 0x0081u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 1u && (r.ax >> 8) == INT13_ERR_SECTOR_NOT_FOUND);
	assert(hw.bda_hd_status == INT13_ERR_SECTOR_NOT_FOUND);

	/* Confirm BAR4 I/O handled 100% of INT 13h I/O with ZERO MMIO writes! */
	assert(hw.mmio_writes == mmio_before_io);
}

static void test_segment_wrap_and_memory_bounds(void)
{
	struct pm8011_bios_state *st;
	struct bios_regs r;
	struct edd_dap dap;
	uint8_t pattern[12 * 512];

	mock_reset();
	for (size_t i = 0; i < sizeof(pattern); i++)
		pattern[i] = (uint8_t)((i * 29u + 3u) & 0xffu);
	memcpy(mock_sata_media + 2u * 512u, pattern, sizeof(pattern));

	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;
	pm8011_rom_bcv(st);

	/* 1. Buffer at 0x3000:0xF800 (linear 0x3F800..0x41000) crosses 64 KiB boundary! */
	memset(&dap, 0, sizeof(dap));
	dap.size = 16; dap.count = 12; dap.buf_seg = 0x3000u; dap.buf_off = 0xf800u; dap.lba = 2;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4200u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == INT13_OK);
	assert(hw.bda_hd_status == INT13_OK);
	assert(memcmp(mock_ram + 0x3f800u, pattern, sizeof(pattern)) == 0);

	/* 2. A buffer that starts inside the reserved block and ends above 640 KiB is rejected */
	dap.buf_seg = 0x9f80u; dap.buf_off = 0x0000u; dap.count = 8; dap.lba = 0;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4200u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 1u && (r.ax >> 8) == INT13_ERR_DMA_BOUNDARY);
	assert(hw.bda_hd_status == INT13_ERR_DMA_BOUNDARY);

	/* 3. Buffer overlapping our reserved 12 KiB state/stack block must be rejected */
	dap.buf_seg = st->state_seg; dap.buf_off = 0x0000u; dap.count = 1; dap.lba = 0;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4200u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 1u && (r.ax >> 8) == INT13_ERR_DMA_BOUNDARY);
	assert(hw.bda_hd_status == INT13_ERR_DMA_BOUNDARY);

	/* 4. Above 640 KiB: a UMB, the last 4 KiB below 1 MiB, and one paragraph too far */
	static const struct {
		uint16_t seg;
		uint8_t status;
	} high[] = {
		{ 0xd000u, INT13_OK },
		{ 0xff00u, INT13_OK },
		{ 0xff01u, INT13_ERR_DMA_BOUNDARY },
	};

	for (size_t i = 0; i < sizeof(high) / sizeof(high[0]); i++) {
		dap.buf_seg = high[i].seg; dap.buf_off = 0x0000u; dap.count = 8; dap.lba = 2;
		memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
		memset(&r, 0, sizeof(r));
		r.ax = 0x4200u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0000u;
		int13_dispatch(st, &r);
		assert((r.ax >> 8) == high[i].status);
		assert(((r.flags & 1u) == 0u) == (high[i].status == INT13_OK));
		if (high[i].status == INT13_OK)
			assert(memcmp(mock_ram + ((size_t)high[i].seg << 4), pattern, 8u * 512u) == 0);
	}
}

static void test_ebda_multictrl_bar4_fallback_and_zero_drives(void)
{
	uint8_t drives;

	/* 1. EBDA below BDA_BASE_MEM_KB: clamp reservation below EBDA (0x9E00 = 632 KiB -> 620 KiB) */
	mock_reset();
	hw.bda_mem_kb = 639u;
	hw.bda_ebda_seg = 0x9e00u; /* 632 KiB */
	drives = pm8011_rom_init(0x0100u);
	assert(drives == 2u);
	assert(hw.bda_mem_kb == 632u - PM8011_BIOS_RESERVE_KB);
	assert(hw.state_seg == (uint16_t)(hw.bda_mem_kb * 64u));

	/* 2. Multi-controller guard: second controller skipped cleanly without leaking BDA RAM */
	uint16_t saved_mem = hw.bda_mem_kb;
	uint16_t saved_seg = hw.state_seg;
	assert(pm8011_rom_init(0x0200u) == 0u);
	assert(hw.bda_mem_kb == saved_mem);
	assert(hw.state_seg == saved_seg);
	assert(strstr(hw.console, "extra controller skipped") != NULL);

	/* 3. Write-protected shadow RAM (g_state_seg write doesn't stick): clean restore & 0 */
	mock_reset();
	hw.pci_cmd = 0x0000u;
	hw.state_seg_readonly = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(hw.bda_mem_kb == 639u);
	assert(hw.pci_cmd == 0x0000u);

	/* 4. BAR4 returns 0xFFFFFFFF -> falls back to BAR0 MMIO and succeeds */
	mock_reset();
	hw.bar4_broken = true;
	drives = pm8011_rom_init(0x0100u);
	assert(drives == 2u);
	assert(hw.active_state->has_bar4 == 0u);
	assert(hw.mmio_writes > 0u);

	/* 4b. BAR4 returns 0x00000000 (disabled bridge I/O) -> falls back to BAR0 MMIO and succeeds */
	mock_reset();
	hw.bar4_zero = true;
	drives = pm8011_rom_init(0x0100u);
	assert(drives == 2u);
	assert(hw.active_state->has_bar4 == 0u);
	assert(hw.mmio_writes > 0u);

	/* 5. Empty HBA (0 drives): exits promptly, releases BDA reservation & restores orig_cmd */
	mock_reset();
	hw.pci_cmd = 0x0000u;
	hw.empty_hba = true;
	drives = pm8011_rom_init(0x0100u);
	assert(drives == 0u);
	assert(pm8011_ddim_return(drives) == 0x0000u);
	assert(hw.bda_mem_kb == 639u);
	assert(hw.state_seg == 0u);
	assert(hw.pci_cmd == 0x0000u);
	assert(hw.phy_polls < 40u); /* prompt exit at ~2.5 s, not 15 s (150 polls) */
}

static void test_puis_slow_hdd_ua_residual_and_ata_err(void)
{
	struct pm8011_scsi_sense s;
	uint8_t fixed[18] = { 0 };
	uint8_t desc[8] = { 0x72, 0x02, 0x04, 0x01, 0, 0, 0, 0 };
	struct pm8011_bios_state *st;

	/* Direct sense parser tests */
	fixed[0] = 0x70; fixed[2] = 0x02; fixed[12] = 0x04; fixed[13] = 0x02;
	assert(pm8011_parse_scsi_sense(fixed, 18u, &s));
	assert(s.valid && s.key == 0x02u && s.asc == 0x04u && s.ascq == 0x02u);
	assert(pm8011_parse_scsi_sense(desc, 8u, &s));
	assert(s.valid && s.key == 0x02u && s.asc == 0x04u && s.ascq == 0x01u);
	assert(!pm8011_parse_scsi_sense(fixed, 2u, &s));

	/* Slow HDD transitional Up+NO_HANDLE + SAS PUIS (02/04/02 -> START STOP UNIT) + short INQUIRY */
	mock_reset();
	hw.slow_hdd_mode = true;
	hw.puis_mode = true;
	assert(pm8011_rom_init(0x0100u) == 2u);
	assert(hw.start_stop_calls == 1u);
	assert(hw.tur_calls == 5u);
	st = hw.active_state;

	/* SAS I/O retries on Unit Attention and SCSI BUSY */
	hw.inject_sas_ua_io = 1u;
	hw.inject_sas_busy_io = 1u;
	assert(pm8011_disk_rw_bounce(st, &st->disks[1], false, 0, 1) == INT13_OK);
	assert(hw.inject_sas_ua_io == 0u && hw.inject_sas_busy_io == 0u);

	/* Non-zero cqe.residual rejected on block R/W */
	hw.inject_residual = 512u;
	assert(pm8011_disk_rw_bounce(st, &st->disks[0], false, 0, 1) == INT13_ERR_CONTROLLER);
	assert(pm8011_disk_rw_bounce(st, &st->disks[1], false, 0, 1) == INT13_ERR_CONTROLLER);
	hw.inject_residual = 0u;

	/* ATA ERR (0x01) / DF (0x20) in cqe.detail rejected even when CQE status == SC_OK */
	hw.inject_stp_detail = 0x00140451u; /* status=0x51 (ERR set) */
	assert(pm8011_disk_rw_bounce(st, &st->disks[0], false, 0, 1) == INT13_ERR_SECTOR_NOT_FOUND);
	hw.inject_stp_detail = 0x00140060u; /* status=0x60 (DF set) */
	assert(pm8011_disk_rw_bounce(st, &st->disks[0], false, 0, 1) == INT13_ERR_SECTOR_NOT_FOUND);
	hw.inject_stp_detail = 0u;
}

static void test_if0_pit_timebase_and_timeout_fault_isolation(void)
{
	struct pm8011_bios_state *st;
	struct pm8011_bios_sqe sqe;
	unsigned int resets_before, posts_before;

	/* 1. IF=0 (frozen BDA ticks) and a running PIT: the delay lasts 5 ms, not one BDA tick */
	mock_reset();
	hw.bda_frozen = true;
	hw.realtime = true;
	hw.booting_reads_left = 4u;

	pm8011_delay_ms(5u);
	assert(hw.now_us >= 4990u && hw.now_us <= 5100u);

	/* A stopped PIT and a BDA tick per read make the scan fast */
	hw.bda_frozen = false;
	hw.realtime = false;
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;

	/* 2. Host poll timeout marks controller faulted, issues DB_SOFT_RESET, and blocks further SQEs */
	hw.bda_frozen = true;
	hw.realtime = true;
	hw.drop_completions = true;
	resets_before = hw.soft_reset_count;
	memset(&sqe, 0, sizeof(sqe));
	sqe.opcode = PM8011_BIOS_OP_PHY_INFO;
	assert(pm8011_submit_sync(st, &sqe, NULL, 2u) == (int)PM8011_BIOS_SC_TIMEOUT);
	assert(st->faulted == 1u);
	assert(hw.soft_reset_count == resets_before + 1u);

	/* Subsequent call must immediately return error without posting to INBOUND_POST_Q */
	hw.drop_completions = false;
	posts_before = hw.post_q_writes;
	assert(pm8011_submit_sync(st, &sqe, NULL, 2u) == (int)PM8011_BIOS_SC_DMA_ERROR);
	assert(hw.post_q_writes == posts_before);
}

static void test_expander_target_list_parallel_puis_24_disks_and_sas_class(void)
{
	struct pm8011_bios_state *st;
	struct bios_regs r;
	struct edd_drive_params edd;
	uint8_t drives;

	/* 1. 12-LFF expander + 3 SAS (all PUIS) + 2 SATA drives + DISCOVERY_IN_PROGRESS */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_mode = true;
	hw.puis_mode = true;

	drives = pm8011_rom_init(0x0100u);
	assert(drives == 5u);
	st = hw.active_state;
	assert(st != NULL);
	assert(st->num_drives == 5u);
	/* Must have polled past the 2 DISCOVERY_IN_PROGRESS iterations */
	assert(hw.tl_polls > 2u);
	/* All 3 SAS drives received START STOP UNIT IMMED=1 in Pass 1 BEFORE any 2nd TUR! */
	assert(hw.start_stop_calls == 3u);
	assert(hw.ssu_order_before_second_tur == 3u);
	assert(hw.per_handle_ssu[20] == 1u && hw.per_handle_ssu[21] == 1u && hw.per_handle_ssu[22] == 1u);
	/* Verify handles, protocols, flags, and banner P<port>:E<exp_phy> formatting */
	assert(st->disks[0].itct_handle == 20u && st->disks[0].protocol == PM8011_PHY_PROTO_SAS_SSP);
	assert(st->disks[0].port_id == 0u && st->disks[0].expander_phy_id == 0u);
	assert((st->disks[0].flags & PM8011_BIOS_DISK_BEHIND_EXP) != 0u);
	assert(st->disks[3].itct_handle == 30u && st->disks[3].protocol == PM8011_PHY_PROTO_SATA);
	assert(st->disks[3].port_id == 0u && st->disks[3].expander_phy_id == 10u);
	assert(st->disks[4].itct_handle == 31u && st->disks[4].expander_phy_id == 11u);
	assert(strstr(hw.console, "P0:E0: SAS ") != NULL);
	assert(strstr(hw.console, "P0:E10: SATA ") != NULL);
	assert(strstr(hw.console, "P0:E11: SATA ") != NULL);

	/* 2. Truncated TARGET_LIST (residual too large for count) rejected cleanly */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_mode = true;
	hw.expander_truncate_tl = true;
	assert(pm8011_rom_init(0x0100u) == 0u);

	/* 3. Empty HBA with CAP_EXPANDER fast-exits at ~8 s, not 20 s */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_mode = true;
	hw.empty_hba = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(hw.tl_polls >= 80u && hw.tl_polls < 95u);
	assert(strstr(hw.console,
		      "PM8011 Open HBA BIOS v" PM8011_ROM_VERSION " - 0 drive(s) found (PHY:0 EXP:0 TGT:0 ERR:0)") != NULL);

	/* 4. 24-disk capacity: 26 expander targets -> capped cleanly at 24 & INT 13h works on disk #24 */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_26_drives_mode = true;
	drives = pm8011_rom_init(0x0100u);
	assert(drives == PM8011_BIOS_MAX_DISKS);
	st = hw.active_state;
	assert(st->num_drives == 24u);
	pm8011_rom_bcv(st);
	assert(st->first_drive == 0x81u);
	assert(hw.bda_hd_count == 25u);
	/* Query EDD params on the 24th drive (DL = 0x81 + 23 = 0x98, index 23, SAS 4Kn) */
	memset(&edd, 0, sizeof(edd));
	edd.size = 30;
	memcpy(mock_ram + 0x10100u, &edd, sizeof(edd));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4800u; r.dx = (uint16_t)(0x81u + 23u); r.ds = 0x1000u; r.si = 0x0100u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0u && (r.ax >> 8) == INT13_OK);
	memcpy(&edd, mock_ram + 0x10100u, sizeof(edd));
	assert(edd.bytes_per_sector == 4096u && edd.total_sectors == MOCK_DISK_SECTORS_4K);

	/* 5. Verify built pm8011-legacy.rom (when present) has SAS class 01:07:00 and size <= 32 KiB */
	FILE *fp = fopen("pm8011-legacy.rom", "rb");
	if (fp != NULL) {
		static uint8_t rom[32768];
		size_t n = fread(rom, 1, sizeof(rom), fp);
		int extra = fgetc(fp);
		fclose(fp);
		assert(extra == EOF);
		assert(n >= 0x60u && n <= sizeof(rom) && (n % 512u) == 0u);
		uint16_t pcir_off = (uint16_t)(rom[0x18] | ((uint16_t)rom[0x19] << 8));
		uint16_t pnp_off = (uint16_t)(rom[0x1a] | ((uint16_t)rom[0x1b] << 8));
		assert(memcmp(rom + pcir_off, "PCIR", 4) == 0);
		assert(rom[pcir_off + 0x0d] == 0x00u &&
		       rom[pcir_off + 0x0e] == 0x07u &&
		       rom[pcir_off + 0x0f] == 0x01u);
		assert(memcmp(rom + pnp_off, "$PnP", 4) == 0);
		assert(rom[pnp_off + 0x0a] == 0x3au &&
		       rom[pnp_off + 0x0b] == 0x32u &&
		       rom[pnp_off + 0x0c] == 0x3cu &&
		       rom[pnp_off + 0x0d] == 0x10u);
		assert(rom[pnp_off + 0x12] == 0x01u &&
		       rom[pnp_off + 0x13] == 0x07u &&
		       rom[pnp_off + 0x14] == 0x00u);
	}
}

static void test_enterprise_sas_spinup_reserved4_and_diag_banner(void)
{
	struct pm8011_bios_state *st;
	uint8_t drives;

	/* 1. Pre-poison CfgTable.reserved4[72] (0xa8..0xef) + enterprise SAS spin-up sense codes & TASK_SET_FULL */
	mock_reset();
	memset(hw.cfg.reserved4, 0xa5, sizeof(hw.cfg.reserved4));
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.enterprise_sas_mode = true;

	drives = pm8011_rom_init(0x0100u);
	assert(drives == 3u);
	st = hw.active_state;
	assert(st != NULL);
	/* Each target must receive START STOP UNIT IMMED=1 exactly once (target 20 on 02/04/0f, 21 on 02/04/11, 22 on 02/04/0b) */
	assert(hw.per_handle_ssu[20] == 1u);
	assert(hw.per_handle_ssu[21] == 1u);
	assert(hw.per_handle_ssu[22] == 1u);
	assert(hw.per_handle_tur[20] == 10u);
	assert(hw.start_stop_calls == 3u);
	/* A disk that is still spinning up is not an error */
	assert(st->diag_last_err == 0u);
	/* Normal banner (num_drives > 0) must NOT include 0-drive diag suffix */
	assert(strstr(hw.console, " - 3 drive(s) found\r\n") != NULL);
	assert(strstr(hw.console, "(PHY:") == NULL);

	/* SAS block I/O also retries SCSI_STATUS_TASK_SET_FULL (0x28) */
	hw.inject_sas_tsf_io = 1u;
	assert(pm8011_disk_rw_bounce(st, &st->disks[0], false, 0, 1) == INT13_OK);
	assert(hw.inject_sas_tsf_io == 0u);

	/* 2. Diagnostic banner when PHYs are up, expander & raw target seen, but TUR fails (ERR:6 = SC_DEVICE_ERROR) */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.diag_fail_tur_mode = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console,
		      "PM8011 Open HBA BIOS v" PM8011_ROM_VERSION " - 0 drive(s) found (PHY:2 EXP:1 TGT:1 ERR:6)") != NULL);

	/* 3. Diagnostic banner on truncated TARGET_LIST (ERR:3 = SC_DMA_ERROR) */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_mode = true;
	hw.expander_truncate_tl = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console,
		      "PM8011 Open HBA BIOS v" PM8011_ROM_VERSION " - 0 drive(s) found (PHY:2 EXP:0 TGT:0 ERR:3)") != NULL);
}

/* Simulated microseconds that pm8011_delay_ms(1000) takes */
static uint64_t measure_1000_ms(uint64_t pit_stops_at_us)
{
	mock_reset();
	hw.realtime = true;
	hw.pit_stops_at_us = pit_stops_at_us;
	pm8011_delay_ms(1000u);
	return hw.now_us;
}

static void test_timer_matches_wall_clock(void)
{
	/* The PIT always runs, stops half-way, never runs; IRQ0 always ticks */
	const uint64_t pit_stops_at_us[] = { UINT64_MAX, 500000u, 0u };

	for (size_t i = 0; i < sizeof(pit_stops_at_us) / sizeof(pit_stops_at_us[0]); i++) {
		uint64_t us = measure_1000_ms(pit_stops_at_us[i]);

		assert(us >= 950000u && us <= 1050000u);
	}
}

static void test_timer_follows_the_pit_mode(void)
{
	/* real_ms: how long the wait lasts on a counter that runs as by_two says */
	static const struct {
		uint8_t status;
		bool by_two;
		uint32_t reload;
		uint16_t ms;
		uint32_t real_ms;
	} cases[] = {
		/* Mode 2, and its alias mode 6; from 55 ms on the count has wrapped */
		{ 0x34u, false, 0x10000u, 100u, 100u },
		{ 0x34u, false, 0x10000u, 500u, 500u },
		{ 0x3cu, false, 0x10000u, 100u, 100u },
		{ 0x3cu, false, 0x10000u, 500u, 500u },
		/* Mode 3 */
		{ 0x36u, true, 0x10000u, 100u, 100u },
		{ 0x36u, true, 0x10000u, 500u, 500u },
		/* No valid status, BCD, mode 0: right by two, and twice too long by one */
		{ 0xffu, true, 0x10000u, 100u, 100u },
		{ 0xffu, false, 0x10000u, 100u, 200u },
		{ 0x35u, false, 0x10000u, 100u, 200u },
		{ 0x30u, false, 0x10000u, 100u, 200u },
		/* A short period, where the count jumps from about 0 to 1190 every millisecond */
		{ 0x34u, false, 1190u, 100u, 100u },
		{ 0x36u, true, 1190u, 100u, 100u },
	};

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		uint64_t want_us = cases[i].real_ms * 1000ull;

		mock_reset();
		hw.realtime = true;
		hw.pit_status = cases[i].status;
		hw.pit_by_two = cases[i].by_two;
		hw.pit_reload = cases[i].reload;
		pm8011_delay_ms(cases[i].ms);
		/* 1193 ticks are 0.015 % short of a millisecond */
		assert(hw.now_us >= want_us - want_us / 5000u);
		assert(hw.now_us <= want_us + want_us / 50u);
	}
}

/* Polls that pm8011_delay_ms(ms) makes while the PIT is stopped */
static unsigned int measure_polls(uint16_t ms, uint32_t polls_per_tick, bool bda_frozen)
{
	mock_reset();
	hw.polls_per_tick = polls_per_tick;
	hw.bda_frozen = bda_frozen;
	pm8011_delay_ms(ms);
	return hw.pit_reads;
}

static void test_timer_with_a_stopped_pit(void)
{
	unsigned int polls;

	/* 1. Four BDA ticks, however many fast polls fit in between */
	polls = measure_polls(4u * 55u, 100000u, false);
	assert(polls >= 4u * 100000u && polls <= 4u * 100000u + 2u);

	/* 2. The BDA count is frozen too: the wait ends, but not before 55 ms of 0.3 us polls */
	polls = measure_polls(55u, 0u, true);
	assert(polls >= 183334u && polls <= 200000u);
}

static void test_sas_disk_gets_45_seconds_to_become_ready(void)
{
	/* TUR goes out every 500 ms, the last one 45 s after the first */
	static const struct {
		uint64_t spin_up_us;
		uint8_t drives;
		uint32_t last_tur_ms;
	} cases[] = {
		{ 24800000u, 1u, 25000u },
		{ 44800000u, 1u, 45000u },
		{ 45800000u, 0u, 45000u },
	};

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		uint64_t want_us = cases[i].last_tur_ms * 1000ull, waited_us;

		mock_reset();
		hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
		hw.never_ready_mode = true;
		hw.realtime = true;
		hw.pit_read_us = 100u;
		hw.spin_up_us = cases[i].spin_up_us;
		assert(pm8011_rom_init(0x0100u) == cases[i].drives);
		waited_us = hw.last_tur_us - hw.first_tur_us;
		assert(waited_us >= want_us - want_us / 5000u);
		assert(waited_us <= want_us + want_us / 200u);
	}
}

static void test_enclosures_do_not_displace_disks(void)
{
	struct pm8011_bios_state *st;

	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.ses_mode = true;
	assert(pm8011_rom_init(0x0100u) == MOCK_SES_DISK_COUNT);
	st = hw.active_state;

	assert(st->disks[0].itct_handle == MOCK_SES_DISK_FIRST);
	assert(st->disks[MOCK_SES_DISK_COUNT - 1u].itct_handle ==
	       MOCK_SES_DISK_FIRST + MOCK_SES_DISK_COUNT - 1u);
	for (unsigned int h = MOCK_SES_FIRST; h < MOCK_SES_FIRST + MOCK_SES_COUNT; h++)
		assert(hw.per_handle_tur[h] == 0u && hw.per_handle_ssu[h] == 0u);
	assert(st->diag_last_err == 0u);
	assert(strstr(hw.console, "  targets not listed: 7\r\n") != NULL);

	/* An INQUIRY response too short to hold its own header is no disk */
	mock_reset();
	hw.inject_inquiry_residual = 32u;
	assert(pm8011_rom_init(0x0100u) == 1u);
	assert(hw.active_state->disks[0].protocol == PM8011_PHY_PROTO_SATA);
	assert(hw.active_state->diag_last_err == PM8011_SC_DMA_ERROR);

	/* A disk that never becomes ready is reported when the spin-up budget runs out */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.never_ready_mode = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console, "TGT:1 ERR:6)") != NULL);
}

/* Write text so that its first byte is back bytes before the write position */
static void log_put(uint32_t wpos, uint32_t back, const char *text)
{
	for (size_t i = 0; text[i] != '\0'; i++)
		hw.log_ring[PM8011_BIOS_LOG_HDR_SIZE +
			    (wpos - back + i) % MOCK_LOG_CAP] = (uint8_t)text[i];
}

static void mock_log_ring(uint32_t bar0_off)
{
	const uint32_t wpos = MOCK_LOG_CAP + 700u; /* the tail crosses the end of the ring */
	const uint32_t hdr[4] = { PM8011_BIOS_LOG_MAGIC, MOCK_LOG_CAP, wpos,
				  PM8011_BIOS_LOG_FLAG_WRAPPED };

	hw.log_off = bar0_off;
	memset(hw.log_ring, '.', sizeof(hw.log_ring));
	memcpy(hw.log_ring, hdr, sizeof(hdr));
	log_put(wpos, 1500u, "\nlog-too-old\n");
	log_put(wpos, 900u, "\nlog-in-tail\n");
	log_put(wpos, 11u, "log-newest\n");
}

static void test_fw_log_tail(void)
{
	const char *newest;

	/* 1. The ring is where CfgTable says, and 1 KiB of it is shown */
	mock_reset();
	hw.empty_hba = true;
	hw.cfg.log_offset = 0x8000u;
	hw.cfg.log_size = sizeof(hw.log_ring);
	mock_log_ring(0x8000u);
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console, "log-too-old") == NULL);
	assert(strstr(hw.console, "log-in-tail\r\n") != NULL);
	newest = strstr(hw.console, "log-newest\r\n");
	assert(newest != NULL);

	/* The summary comes after the log, where it cannot scroll off the screen */
	assert(strstr(hw.console, "(PHY:") > newest);

	/* The scan result is on the screen before the reset adds to the log */
	assert(hw.soft_reset_count == 1u);
	assert(hw.console_len == hw.console_len_at_reset);

	/* 2. An offset outside BAR0 falls back to the protocol default */
	mock_reset();
	hw.empty_hba = true;
	hw.cfg.log_offset = 0xfffffff0u;
	hw.cfg.log_size = sizeof(hw.log_ring);
	mock_log_ring(PM8011_DEFAULT_LOG_OFFSET);
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console, "log-newest\r\n") != NULL);

	/* 3. A log that ends in the middle of a line does not run into the summary */
	mock_reset();
	hw.empty_hba = true;
	hw.cfg.log_offset = 0x8000u;
	hw.cfg.log_size = sizeof(hw.log_ring);
	mock_log_ring(0x8000u);
	log_put(MOCK_LOG_CAP + 700u, 1u, "~");
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console, "log-newest~\r\nPM8011 Open HBA BIOS v") != NULL);
}

static void test_failed_init_gives_back_only_what_is_safe(void)
{
	/* 1. The final reset is not confirmed: DMA memory stays reserved, the bus is taken away */
	mock_reset();
	hw.pci_cmd = 0x0007u;
	hw.empty_hba = true;
	hw.soft_reset_stuck = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(hw.bda_mem_kb == 639u - PM8011_BIOS_RESERVE_KB);
	assert(hw.pci_cmd == 0x0003u);
	assert(hw.state_seg == hw.bda_mem_kb * 64u);
	pm8011_rom_bcv(hw.active_state);
	assert(hw.ivt_off[0x13] == 0x1234u && hw.ivt_seg[0x13] == 0xf000u);
	assert(hw.bda_hd_count == 1u && hw.pci_cmd == 0x0003u);

	/* 2. Queues of a previous owner cannot be stopped */
	mock_reset();
	hw.scratchpad = PM8011_FW_STATE_RUNNING;
	hw.soft_reset_stuck = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console, ": soft reset failed, last_error 0\r\n") != NULL);
	assert(hw.soft_reset_count == 1u);
	assert(hw.bda_mem_kb == 639u - PM8011_BIOS_RESERVE_KB);

	/* 3. The firmware rejects the configuration: reset confirmed, memory released */
	mock_reset();
	hw.reject_commit = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console, ": config commit failed, last_error 5\r\n") != NULL);
	assert(hw.soft_reset_count == 1u);
	assert(hw.bda_mem_kb == 639u);

	/* 4. Firmware limits below the protocol minimum: the controller is not touched */
	mock_reset();
	hw.cfg.max_transfer_bytes = 2048u;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(strstr(hw.console, ": FW limits too low, last_error 0\r\n") != NULL);
	assert(hw.soft_reset_count == 0u);
	assert(hw.bda_mem_kb == 639u);

	/* 5. A command timeout during the scan has already reset the controller */
	mock_reset();
	hw.drop_completions = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(hw.soft_reset_count == 1u);
	assert(hw.bda_mem_kb == 639u);
}

static void test_firmware_timeout_cqe_is_not_a_fault(void)
{
	struct pm8011_bios_state *st;
	unsigned int resets_before;

	mock_reset();
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;
	resets_before = hw.soft_reset_count;

	hw.inject_sc = PM8011_SC_TIMEOUT;
	assert(pm8011_disk_rw_bounce(st, &st->disks[0], false, 0, 1) == INT13_ERR_TIMEOUT);
	assert(st->faulted == 0u);
	assert(hw.soft_reset_count == resets_before);
	assert(pm8011_disk_rw_bounce(st, &st->disks[0], false, 0, 1) == INT13_OK);
}

/* found and probed: bit n is target n of the script */
static void check_script(const char *script, unsigned int found,
			 unsigned int timeouts, unsigned int probed)
{
	unsigned int got = 0u;
	uint8_t drives;

	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_mode = true;
	hw.script = script;
	drives = pm8011_rom_init(0x0100u);
	for (uint8_t i = 0; i < drives; i++)
		got |= 1u << (hw.active_state->disks[i].itct_handle - MOCK_SCRIPT_FIRST);

	if (got != found || hw.script_timeouts != timeouts || hw.script_probed != probed)
		fprintf(stderr, "script %s: found %#x, timeouts %u, probed %#x\n",
			script, got, hw.script_timeouts, hw.script_probed);
	assert(got == found);
	assert(hw.script_timeouts == timeouts);
	assert(hw.script_probed == probed);
	assert(hw.active_state->diag_last_err == PM8011_SC_TIMEOUT);
}

static void test_three_timeouts_in_a_row_stop_probing(void)
{
	/* INQUIRY; IDENTIFY; INQUIRY then IDENTIFY; READ CAPACITY after a good INQUIRY */
	check_script("DDDDdd", 0x00u, 3u, 0x07u);
	check_script("dddd", 0x00u, 3u, 0x07u);
	check_script("DDdd", 0x00u, 3u, 0x07u);
	check_script("CCCh", 0x00u, 3u, 0x07u);
}

static void test_any_answer_but_a_timeout_restarts_the_count(void)
{
	check_script("DDHDDH", 0x24u, 4u, 0x3fu);
	check_script("ddhddh", 0x24u, 4u, 0x3fu);
	check_script("DDEDDH", 0x20u, 4u, 0x3fu);
	check_script("ddeddh", 0x20u, 4u, 0x3fu);
	check_script("ddaddh", 0x20u, 4u, 0x3fu);
}

static void test_disks_accepted_before_the_stop_are_kept(void)
{
	check_script("Hdddd", 0x01u, 3u, 0x0fu);
	check_script("HDDDH", 0x01u, 3u, 0x0fu);
	/* A SATA target gets no command during INQUIRY, so it does not restart the count there */
	check_script("DDhDH", 0x04u, 3u, 0x0fu);
	check_script("HTTTH", 0x01u, 3u, 0x1fu);
	check_script("HUUUH", 0x01u, 3u, 0x1fu);
	/* The SATA targets accepted before the stop get one more timeout, not three */
	check_script("ddDDD", 0x00u, 4u, 0x1du);
}

static void test_int13_faulted_status_and_wrapping_si(void)
{
	static const uint8_t status_fns[] = { 0x10u, 0x11u };
	struct pm8011_bios_state *st;
	struct bios_regs r;
	struct edd_dap dap;
	struct edd_drive_params edd;

	mock_reset();
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;
	pm8011_rom_bcv(st);

	/* 1. The DAP at 1000:FFF8 continues past the end of the segment */
	memset(&dap, 0, sizeof(dap));
	dap.size = 16; dap.count = 2; dap.buf_seg = 0x3000u; dap.lba = 1;
	memcpy(mock_ram + 0x1fff8u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4200u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0xfff8u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0u && (r.ax >> 8) == INT13_OK);
	assert(r.ds == 0x1000u && r.si == 0xfff8u);
	assert(memcmp(mock_ram + 0x30000u, mock_sata_media + 512u, 2u * 512u) == 0);

	/* The number of sectors done goes back to the same DAP */
	dap.count = 200;
	memcpy(mock_ram + 0x1fff8u, &dap, sizeof(dap));
	r.ax = 0x4200u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 1u && (r.ax >> 8) == INT13_ERR_SECTOR_NOT_FOUND);
	memcpy(&dap, mock_ram + 0x1fff8u, sizeof(dap));
	assert(dap.count == 0u);

	/* 2. So does the 30-byte drive parameter buffer at 1000:FFF0 */
	memset(&edd, 0, sizeof(edd));
	edd.size = 30;
	memcpy(mock_ram + 0x1fff0u, &edd, sizeof(edd));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4800u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0xfff0u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0u && (r.ax >> 8) == INT13_OK);
	assert(r.ds == 0x1000u && r.si == 0xfff0u);
	memcpy(&edd, mock_ram + 0x1fff0u, sizeof(edd));
	assert(edd.total_sectors == MOCK_DISK_SECTORS_512 && edd.bytes_per_sector == 512u);

	/* 3. Readiness calls do not report success on a faulted controller */
	st->faulted = 1u;
	for (size_t i = 0; i < sizeof(status_fns); i++) {
		memset(&r, 0, sizeof(r));
		r.ax = (uint16_t)(status_fns[i] << 8); r.dx = 0x0081u;
		int13_dispatch(st, &r);
		assert((r.flags & 1u) == 1u && (r.ax >> 8) == INT13_ERR_CONTROLLER);
	}
}

static void test_mbr_is_bootable(void)
{
	static const struct {
		uint8_t first, sig_lo, sig_hi;
		bool bootable;
	} cases[] = {
		{ 0xeb, 0x55, 0xaa, true },	/* GRUB */
		{ 0x33, 0x55, 0xaa, true },	/* Windows */
		{ 0xfa, 0x55, 0xaa, true },
		{ 0x00, 0x55, 0xaa, false },	/* GPT protective MBR, bare partition table */
		{ 0xff, 0x55, 0xaa, false },
		{ 0xeb, 0x00, 0xaa, false },
		{ 0xeb, 0x55, 0x00, false },
	};
	uint8_t sector[512] = { 0 };

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		sector[0] = cases[i].first;
		sector[510] = cases[i].sig_lo;
		sector[511] = cases[i].sig_hi;
		assert(pm8011_mbr_is_bootable(sector) == cases[i].bootable);
	}
}

static void test_bootable_disks_come_first_in_stable_order(void)
{
	static const uint16_t expected[] = { 21u, 31u, 20u, 22u, 30u };
	struct pm8011_bios_state *st;

	/* 1. SAS 20..22 and SATA 30..31: two have boot code, one is GPT, one cannot be read */
	mock_reset();
	memset(mock_sata_media, 0, 512u);
	memset(mock_sas_media, 0, 4096u);
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_mode = true;
	hw.boot_code[21] = 0xebu;
	hw.boot_code[31] = 0x33u;
	hw.unreadable_handle = 22u;
	assert(pm8011_rom_init(0x0100u) == 5u);
	st = hw.active_state;
	assert(hw.media_reads == 5u);
	for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
		assert(st->disks[i].itct_handle == expected[i]);
		assert(((st->disks[i].flags & PM8011_BIOS_DISK_BOOTABLE) != 0u) == (i < 2u));
		assert((st->disks[i].flags & PM8011_BIOS_DISK_PRESENT) != 0u);
	}
	assert(strstr(hw.console, "  P0:E1: SAS  MOCKSAS DRIVE-4KN (0 GiB) [BOOT]\r\n"
				  "  P0:E11: SATA MOCK-SATA-512 (0 GiB) [BOOT]\r\n"
				  "  P0:E0: SAS  MOCKSAS DRIVE-4KN (0 GiB)\r\n") != NULL);

	/* 2. Reads that time out cost no more than three timeouts, and no disk is lost */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.ses_mode = true;
	hw.reads_time_out = true;
	assert(pm8011_rom_init(0x0100u) == MOCK_SES_DISK_COUNT);
	assert(hw.media_reads == 3u);
	assert(hw.active_state->disks[0].itct_handle == MOCK_SES_DISK_FIRST);

	/* 3. A faulted controller gets no further reads */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_mode = true;
	hw.reads_get_no_cqe = true;
	assert(pm8011_rom_init(0x0100u) == 5u);
	assert(hw.active_state->faulted == 1u);
	assert(hw.media_reads == 1u);
}

/* An EBDA of kb KiB that ends at 640 KiB, right above the base memory */
static void mock_ebda(uint8_t kb)
{
	uint8_t *ebda;

	hw.bda_mem_kb = (uint16_t)(640u - kb);
	hw.bda_ebda_seg = (uint16_t)(hw.bda_mem_kb * 64u);
	ebda = mock_ram + hw.bda_mem_kb * 1024u;
	ebda[0] = kb;
	for (uint32_t i = 1u; i < kb * 1024u; i++)
		ebda[i] = (uint8_t)(i * 7u + (i >> 8) + 3u);
}

static void check_ebda(uint16_t start_kb, uint8_t kb)
{
	const uint8_t *ebda = mock_ram + start_kb * 1024u;

	assert(hw.bda_mem_kb == start_kb);
	assert(hw.bda_ebda_seg == (uint16_t)(start_kb * 64u));
	assert(ebda[0] == kb);
	for (uint32_t i = 1u; i < kb * 1024u; i++)
		assert(ebda[i] == (uint8_t)(i * 7u + (i >> 8) + 3u));
}

static void test_ebda_moves_below_the_reserved_block_and_back(void)
{
	/* From 13 KiB on the old and the new place overlap; 128 KiB is the limit */
	static const uint8_t sizes_kb[] = { 1u, 4u, 16u, 64u, 65u, 128u };

	for (size_t i = 0; i < sizeof(sizes_kb); i++) {
		const uint8_t kb = sizes_kb[i];
		const uint16_t orig_kb = (uint16_t)(640u - kb);
		const uint16_t new_kb = (uint16_t)(orig_kb - PM8011_BIOS_RESERVE_KB);

		/* Drives found: our block is between the moved EBDA and 640 KiB */
		mock_reset();
		mock_ebda(kb);
		assert(pm8011_rom_init(0x0100u) == 2u);
		check_ebda(new_kb, kb);
		assert(hw.state_seg == (uint16_t)((640u - PM8011_BIOS_RESERVE_KB) * 64u));
		assert(hw.state_seg == hw.active_state->state_seg);

		/* No drives */
		mock_reset();
		mock_ebda(kb);
		hw.empty_hba = true;
		assert(pm8011_rom_init(0x0100u) == 0u);
		check_ebda(orig_kb, kb);
		assert(hw.state_seg == 0u);

		/* Write-protected shadow RAM */
		mock_reset();
		mock_ebda(kb);
		hw.state_seg_readonly = true;
		assert(pm8011_rom_init(0x0100u) == 0u);
		check_ebda(orig_kb, kb);

		/* The controller may still write to the block: the EBDA must not return into it */
		mock_reset();
		mock_ebda(kb);
		hw.empty_hba = true;
		hw.soft_reset_stuck = true;
		assert(pm8011_rom_init(0x0100u) == 0u);
		check_ebda(new_kb, kb);
	}

	/* An implausible size byte: the EBDA stays, the block is the top of the base memory */
	mock_reset();
	mock_ebda(128u);
	mock_ram[512u * 1024u] = 129u;
	assert(pm8011_rom_init(0x0100u) == 2u);
	assert(hw.bda_ebda_seg == 512u * 64u);
	assert(hw.bda_mem_kb == 512u - PM8011_BIOS_RESERVE_KB);
	assert(hw.state_seg == hw.bda_mem_kb * 64u);

	mock_reset();
	mock_ram[639u * 1024u] = 2u;	/* would end above 640 KiB */
	assert(pm8011_rom_init(0x0100u) == 2u);
	assert(hw.bda_ebda_seg == 0x9fc0u);
	assert(hw.bda_mem_kb == 639u - PM8011_BIOS_RESERVE_KB);
	assert(hw.state_seg == hw.bda_mem_kb * 64u);
}

/* A BIOS with a 4 KiB EBDA that keeps its own copy of the base memory size and the EBDA segment */
static void mock_caching_bios(void)
{
	mock_reset();
	mock_ebda(4u);
	hw.bios_mem_kb = hw.bda_mem_kb;
	hw.bios_ebda_seg = hw.bda_ebda_seg;
	hw.ivt_off[0x12] = 0xf841u;
	hw.ivt_seg[0x12] = 0xf000u;
	hw.ivt_off[0x15] = 0xf859u;
	hw.ivt_seg[0x15] = 0xf000u;
}

static bool vectors_are_original(void)
{
	return hw.ivt_off[0x12] == 0xf841u && hw.ivt_seg[0x12] == 0xf000u &&
	       hw.ivt_off[0x15] == 0xf859u && hw.ivt_seg[0x15] == 0xf000u;
}

/* Both hooks are live, and the block holds the vectors that int15_isr chains to */
static void check_hooks_live(void)
{
	const uint8_t *block = mock_ram + ((size_t)hw.state_seg << 4);
	uint16_t orig[2];

	assert(hw.state_seg != 0u);
	assert(mock_vector_is(0x12u, MOCK_INT12_OFF) && mock_vector_is(0x15u, MOCK_INT15_OFF));
	assert(bios_int12_mem_kb() == hw.bda_mem_kb);
	assert(bios_int15_ebda_seg() == hw.bda_ebda_seg);
	memcpy(orig, block + PM8011_SCRATCH_ORIG_INT12, sizeof(orig));
	assert(orig[0] == 0xf841u && orig[1] == 0xf000u);
	memcpy(orig, block + PM8011_SCRATCH_ORIG_INT15, sizeof(orig));
	assert(orig[0] == 0xf859u && orig[1] == 0xf000u);
}

static void test_memory_size_hooks(void)
{
	/* 1. The BIOS answers from its own copy: hooked, and still so after the BCV */
	mock_caching_bios();
	assert(pm8011_rom_init(0x0100u) == 2u);
	check_hooks_live();
	pm8011_rom_bcv(hw.active_state);
	check_hooks_live();

	/* 2. The BIOS reads the BDA: nothing to hook */
	mock_caching_bios();
	hw.bios_mem_kb = 0u;
	hw.bios_ebda_seg = 0u;
	assert(pm8011_rom_init(0x0100u) == 2u);
	assert(vectors_are_original());

	/* 3. Without INT 15h AH=C1h only INT 12h is hooked */
	mock_caching_bios();
	hw.no_int15_c1 = true;
	assert(pm8011_rom_init(0x0100u) == 2u);
	assert(mock_vector_is(0x12u, MOCK_INT12_OFF));
	assert(hw.ivt_off[0x15] == 0xf859u && hw.ivt_seg[0x15] == 0xf000u);

	/* 4. No drives: the vectors go back together with the memory */
	mock_caching_bios();
	hw.empty_hba = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(vectors_are_original());
	assert(hw.state_seg == 0u);
	check_ebda(636u, 4u);

	/* 5. The controller may still write to the block: it stays, and so do the hooks and g_state_seg */
	mock_caching_bios();
	hw.empty_hba = true;
	hw.soft_reset_stuck = true;
	assert(pm8011_rom_init(0x0100u) == 0u);
	check_hooks_live();
	check_ebda(636u - PM8011_BIOS_RESERVE_KB, 4u);
	pm8011_rom_bcv(hw.active_state);
	assert(hw.ivt_off[0x13] == 0x1234u && hw.ivt_seg[0x13] == 0xf000u);
	assert(hw.bda_hd_count == 1u);
}

static void test_int13_io_restores_the_pci_command(void)
{
	static const uint8_t fns[] = { 0x02u, 0x03u, 0x42u, 0x43u };
	struct pm8011_bios_state *st;
	struct bios_regs r;
	struct edd_dap dap;

	mock_reset();
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;
	pm8011_rom_bcv(st);
	memset(&dap, 0, sizeof(dap));
	dap.size = 16; dap.count = 1; dap.buf_seg = 0x3000u; dap.lba = 1;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));

	/* The last round is on a faulted controller, which must not get the bus back */
	for (size_t i = 0; i <= sizeof(fns); i++) {
		bool faulted = i == sizeof(fns);

		st->faulted = faulted ? 1u : 0u;
		hw.pci_cmd = 0x0000u;
		memset(&r, 0, sizeof(r));
		r.ax = (uint16_t)((fns[faulted ? 0u : i] << 8) | 0x01u);
		r.cx = 0x0002u; r.dx = 0x0081u; r.es = 0x3000u; r.ds = 0x1000u;
		int13_dispatch(st, &r);
		assert(((r.flags & 1u) != 0u) == faulted);
		assert(hw.pci_cmd == (faulted ? 0x0000u : 0x0007u));
	}
}

/* Commands that one read of the disk takes when its first fails CQEs end with sc */
static unsigned int commands_for_read(const struct pm8011_bios_disk *disk, uint16_t sc,
				      unsigned int fails, uint8_t *status)
{
	unsigned int before = hw.commands_executed;

	hw.inject_sc = sc;
	hw.inject_sc_more = fails - 1u;
	*status = pm8011_disk_rw_bounce(hw.active_state, disk, false, 0, 1);
	hw.inject_sc = 0u;
	hw.inject_sc_more = 0u;
	return hw.commands_executed - before;
}

static void test_transient_errors_are_retried_three_times(void)
{
	static const uint16_t transient[] = { PM8011_SC_BUSY, PM8011_SC_ABORTED };
	struct pm8011_bios_state *st;
	unsigned int before;
	uint8_t status;

	mock_reset();
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;

	/* 1. SATA (disk 0) and SAS (disk 1) alike */
	for (size_t d = 0; d < 2u; d++) {
		for (size_t i = 0; i < sizeof(transient) / sizeof(transient[0]); i++) {
			assert(commands_for_read(&st->disks[d], transient[i], 3u, &status) == 4u);
			assert(status == INT13_OK);
			assert(commands_for_read(&st->disks[d], transient[i], 10u, &status) == 4u);
			assert(status != INT13_OK);
		}
		assert(commands_for_read(&st->disks[d], PM8011_SC_LINK_DOWN, 1u, &status) == 1u);
		assert(status != INT13_OK);
	}

	/* 2. SAS 02/04/01 (becoming ready) goes away; 02/04/02 needs a START STOP UNIT */
	before = hw.commands_executed;
	hw.not_ready_ascq = 0x01u;
	hw.inject_sas_not_ready_io = 3u;
	assert(pm8011_disk_rw_bounce(st, &st->disks[1], false, 0, 1) == INT13_OK);
	assert(hw.commands_executed == before + 4u);

	before = hw.commands_executed;
	hw.not_ready_ascq = 0x02u;
	hw.inject_sas_not_ready_io = 1u;
	assert(pm8011_disk_rw_bounce(st, &st->disks[1], false, 0, 1) != INT13_OK);
	assert(hw.commands_executed == before + 1u);
}

static void test_scan_waits_for_receiver_adaptation(void)
{
	/* 1. No disk yet: without the flag this scan ends after 2.5 s (26 polls) */
	mock_reset();
	hw.empty_hba = true;
	hw.dfe_polls = 40u;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(hw.phy_polls == 41u);

	/* 2. Two disks are ready and settled after 2 s, a third PHY is still adapting */
	mock_reset();
	hw.dfe_polls = 40u;
	assert(pm8011_rom_init(0x0100u) == 2u);
	assert(hw.phy_polls == 41u);

	/* 3. The same with TARGET_LIST: without the flag it ends after 8 s (81 polls) */
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.expander_mode = true;
	hw.empty_hba = true;
	hw.dfe_polls = 100u;
	assert(pm8011_rom_init(0x0100u) == 0u);
	assert(hw.phy_polls == 101u);

	/* 4. A flag that never clears does not hold the boot for more than 15 s */
	mock_reset();
	hw.dfe_polls = UINT32_MAX;
	assert(pm8011_rom_init(0x0100u) == 2u);
	assert(hw.phy_polls == 151u);
}

static void test_repeated_bcv(void)
{
	struct pm8011_bios_state *st;

	mock_reset();
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;

	/* The BIOS has turned bus mastering off after POST */
	hw.pci_cmd = 0x0003u;
	pm8011_rom_bcv(st);
	assert(hw.pci_cmd == 0x0007u);
	assert(st->first_drive == 0x81u && hw.bda_hd_count == 3u);

	/* The vector is still ours: nothing is hooked or counted twice */
	pm8011_rom_bcv(st);
	assert(st->first_drive == 0x81u && hw.bda_hd_count == 3u);
	assert(st->orig_int13_off == 0x1234u && st->orig_int13_seg == 0xf000u);

	/* The BIOS has rebuilt the IVT and found another disk of its own */
	hw.ivt_off[0x13] = 0x5678u;
	hw.ivt_seg[0x13] = 0xf000u;
	hw.bda_hd_count = 2u;
	pm8011_rom_bcv(st);
	assert(st->first_drive == 0x82u && hw.bda_hd_count == 4u);
	assert(hw.ivt_off[0x13] == 0x0240u && hw.ivt_seg[0x13] == 0xc800u);
	assert(st->orig_int13_off == 0x5678u && st->orig_int13_seg == 0xf000u);

	/* Without BAR4 the I/O decoder stays as it is */
	mock_reset();
	hw.bar4_zero = true;
	assert(pm8011_rom_init(0x0100u) == 2u);
	hw.pci_cmd = 0x0000u;
	pm8011_rom_bcv(hw.active_state);
	assert(hw.pci_cmd == 0x0006u);
}

static void test_edd_reserved_count_byte_and_chs_flag(void)
{
	static const struct {
		uint64_t sectors;
		uint16_t flags;
	} cases[] = {
		{ 16383ULL * 255u * 63u, 0x0003u },
		{ 16383ULL * 255u * 63u + 1u, 0x0001u },
	};
	struct pm8011_bios_state *st;
	struct edd_drive_params edd;
	struct edd_dap dap;
	struct bios_regs r;

	mock_reset();
	for (size_t i = 0; i < sizeof(mock_sata_media); i++)
		mock_sata_media[i] = (uint8_t)(i * 37u + 11u);
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;
	pm8011_rom_bcv(st);

	/* 1. Garbage in the reserved byte +0x03 does not enter the count and is cleared */
	memset(&dap, 0, sizeof(dap));
	dap.size = 16; dap.count = 0x5a02u; dap.buf_seg = 0x3000u; dap.lba = 1;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	memset(&r, 0, sizeof(r));
	r.ax = 0x4200u; r.dx = 0x0081u; r.ds = 0x1000u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0u && (r.ax >> 8) == INT13_OK);
	assert(memcmp(mock_ram + 0x30000u, mock_sata_media + 512u, 2u * 512u) == 0);
	memcpy(&dap, mock_ram + 0x10000u, sizeof(dap));
	assert(dap.count == 0x0002u);

	/* The same for verify, which would otherwise run past the end of the disk */
	dap.count = 0x5a02u;
	memcpy(mock_ram + 0x10000u, &dap, sizeof(dap));
	r.ax = 0x4400u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0u && (r.ax >> 8) == INT13_OK);

	/* 2. The CHS geometry is valid only while it covers the whole disk */
	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		st->disks[0].total_sectors = cases[i].sectors;
		memset(&edd, 0, sizeof(edd));
		edd.size = 30;
		memcpy(mock_ram + 0x10100u, &edd, sizeof(edd));
		memset(&r, 0, sizeof(r));
		r.ax = 0x4800u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0100u;
		int13_dispatch(st, &r);
		memcpy(&edd, mock_ram + 0x10100u, sizeof(edd));
		assert(edd.flags == cases[i].flags && edd.cyls == 16383u);
	}
}

static void test_sata_identity(void)
{
	/* Blank in every way that disks and bridges are known for */
	static const char *const blank[] = { "", "00000000000000000000", "   0" };
	uint8_t id[512];
	uint64_t base;

	make_sata_identify_buf(id, "MODEL-A", 1000u, true, 512u);
	assert(pm8011_sata_identity(id) == 0u);		/* NUL bytes */
	for (size_t i = 0; i < sizeof(blank) / sizeof(blank[0]); i++) {
		put_sata_serial(id, blank[i]);
		assert(pm8011_sata_identity(id) == 0u);
	}

	put_sata_serial(id, "SERIAL-1");
	base = pm8011_sata_identity(id);
	assert(base != 0u && pm8011_sata_identity(id) == base);

	/* The rest of the answer does not count: it holds settings that change */
	id[85 * 2] ^= 0x20u;
	assert(pm8011_sata_identity(id) == base);

	/* The last character of the serial number, the model and the size do */
	put_sata_serial(id, "SERIAL-2");
	assert(pm8011_sata_identity(id) != base);
	make_sata_identify_buf(id, "MODEL-B", 1000u, true, 512u);
	put_sata_serial(id, "SERIAL-1");
	assert(pm8011_sata_identity(id) != base);
	make_sata_identify_buf(id, "MODEL-A", 1001u, true, 512u);
	put_sata_serial(id, "SERIAL-1");
	assert(pm8011_sata_identity(id) != base);
	make_sata_identify_buf(id, "MODEL-A", 1000u, true, 512u);
	put_sata_serial(id, "SERIAL-1");
	assert(pm8011_sata_identity(id) == base);
}

#define EDD_BUF_SIZE	96u

/* AH=48h into a buffer filled with 0xee, whose first word is size */
static void edd_get_params(struct pm8011_bios_state *st, uint8_t dl, uint16_t size,
			   uint8_t out[EDD_BUF_SIZE])
{
	struct bios_regs r;

	memset(mock_ram + 0x10100u, 0xee, EDD_BUF_SIZE);
	put_le16_raw(mock_ram + 0x10100u, size);
	memset(&r, 0, sizeof(r));
	r.ax = 0x4800u; r.dx = dl; r.ds = 0x1000u; r.si = 0x0100u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0u && (r.ax >> 8) == INT13_OK);
	memcpy(out, mock_ram + 0x10100u, EDD_BUF_SIZE);
}

/* Bytes 30..73 as the EDD 3.0 specification and struct edd_device_params of Linux lay them out */
static void check_device_path(const uint8_t *p, const char *interface, const uint8_t path[8])
{
	static const uint8_t zero[8];
	uint8_t sum = 0u;

	assert(p[30] == 0xddu && p[31] == 0xbeu);
	assert(p[32] == 0x2cu && p[33] == 0u && p[34] == 0u && p[35] == 0u);
	assert(memcmp(p + 36, "PCI ", 4) == 0);
	assert(memcmp(p + 40, interface, 8) == 0);
	/* PCI address 02:03.2, channel 0 */
	assert(p[48] == 2u && p[49] == 3u && p[50] == 2u && p[51] == 0u);
	assert(memcmp(p + 52, zero, 4) == 0);
	assert(memcmp(p + 56, path, 8) == 0);
	assert(memcmp(p + 64, zero, 8) == 0 && p[72] == 0u);
	for (unsigned int i = 30u; i < 74u; i++)
		sum = (uint8_t)(sum + p[i]);
	assert(sum == 0u);
}

static void test_edd30_device_path(void)
{
	static const struct mock_target disks[] = {
		{ 20u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  0x5000c500a1b2c3d5ULL, NULL },
		/* The SAS address of a SATA target is that of the expander PHY */
		{ 30u, PM8011_PHY_PROTO_SATA, 1u, 10u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  0x5001438012345680ULL, "SERIAL-1" },
	};
	static const uint8_t sas_path[8] = { 0xd5, 0xc3, 0xb2, 0xa1, 0x00, 0xc5, 0x00, 0x50 };
	static const uint8_t sata_path[8] = { 1u, 10u };
	static const struct {
		uint16_t size, written;
	} sizes[] = {
		{ 26u, 26u }, { 29u, 26u }, { 30u, 30u }, { 73u, 30u }, { 74u, 74u }, { 80u, 74u },
	};
	uint8_t p[EDD_BUF_SIZE];
	struct pm8011_bios_state *st;
	struct bios_regs r;

	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.topology = disks;
	hw.topology_count = sizeof(disks) / sizeof(disks[0]);
	assert(pm8011_rom_init(0x021au) == 2u);
	st = hw.active_state;
	pm8011_rom_bcv(st);
	assert(st->disks[0].identity == disks[0].sas_addr);
	assert(st->disks[1].identity != 0u && st->disks[1].identity != disks[1].sas_addr);

	/* 1. The size of the answer depends on the buffer, and nothing is written behind it */
	for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
		edd_get_params(st, 0x81u, sizes[i].size, p);
		assert(p[0] == sizes[i].written && p[1] == 0u);
		assert(p[24] == 0x00u && p[25] == 0x10u);	/* 4096 bytes per sector */
		if (sizes[i].written >= 30u)
			assert(p[26] == 0xffu && p[27] == 0xffu && p[28] == 0xffu && p[29] == 0xffu);
		for (size_t n = sizes[i].written; n < sizeof(p); n++)
			assert(p[n] == 0xeeu);
	}

	/* 2. The device path of a SAS and of a SATA disk */
	edd_get_params(st, 0x81u, 74u, p);
	check_device_path(p, "SAS     ", sas_path);
	edd_get_params(st, 0x82u, 74u, p);
	check_device_path(p, "SATA    ", sata_path);

	/* 3. A buffer for less than EDD 1.x is refused */
	put_le16_raw(mock_ram + 0x10100u, 25u);
	memset(&r, 0, sizeof(r));
	r.ax = 0x4800u; r.dx = 0x0081u; r.ds = 0x1000u; r.si = 0x0100u;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 1u && (r.ax >> 8) == INT13_ERR_INVALID_PARAM);
}

#define EXPANDER_SAS_ADDR	0x5001438012345680ULL

/* Calls INT 13h for the first sector of drive dl with a buffer at 3000:0000; returns AH */
static uint8_t int13_call(struct pm8011_bios_state *st, uint16_t ax, uint8_t dl)
{
	struct bios_regs r;

	memset(&r, 0, sizeof(r));
	r.ax = ax; r.cx = 0x0001u; r.dx = dl; r.es = 0x3000u;
	int13_dispatch(st, &r);
	assert(((r.flags & 1u) != 0u) == ((r.ax >> 8) != INT13_OK));
	return (uint8_t)(r.ax >> 8);
}

/* POST and BCV with these targets; the drives start at 0x81 */
static struct pm8011_bios_state *start_with_targets(const struct mock_target *targets, size_t count)
{
	mock_reset();
	hw.cfg.capabilities |= PM8011_CAP_EXPANDER;
	hw.topology = targets;
	hw.topology_count = count;
	assert(pm8011_rom_init(0x0100u) == count);
	pm8011_rom_bcv(hw.active_state);
	assert(hw.active_state->first_drive == 0x81u);
	return hw.active_state;
}

/* A read that never completes */
static void fault_controller(struct pm8011_bios_state *st, uint8_t dl)
{
	hw.reads_get_no_cqe = true;
	assert(int13_call(st, 0x0201u, dl) == INT13_ERR_TIMEOUT);
	hw.reads_get_no_cqe = false;
	assert(st->faulted == 1u);
	assert(int13_call(st, 0x1000u, dl) == INT13_ERR_CONTROLLER);
}

static void test_recovery_gives_every_disk_its_new_handle(void)
{
	static const struct mock_target before[] = {
		{ 20u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  0x5000c500a1b2c3d5ULL, NULL },
		{ 21u, PM8011_PHY_PROTO_SAS_SSP, 1u, 4u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  0x5000c500a1b2c3d9ULL, NULL },
		/* Cascaded expanders: two disks on PHY 10 of the same port */
		{ 30u, PM8011_PHY_PROTO_SATA, 1u, 10u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  EXPANDER_SAS_ADDR, "SERIAL-1" },
		{ 31u, PM8011_PHY_PROTO_SATA, 1u, 10u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  EXPANDER_SAS_ADDR + 0x40u, "SERIAL-2" },
		{ 32u, PM8011_PHY_PROTO_SATA, 2u, 0u, PM8011_TARGET_FLAG_DIRECT_ATTACH, 0u, "SERIAL-3" },
	};
	/* Every old handle now belongs to another disk, and the first SAS disk is on another PHY */
	static const struct mock_target after[] = {
		{ 20u, PM8011_PHY_PROTO_SATA, 1u, 10u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  EXPANDER_SAS_ADDR + 0x40u, "SERIAL-2" },
		{ 30u, PM8011_PHY_PROTO_SAS_SSP, 1u, 5u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  0x5000c500a1b2c3d5ULL, NULL },
		{ 21u, PM8011_PHY_PROTO_SATA, 2u, 0u, PM8011_TARGET_FLAG_DIRECT_ATTACH, 0u, "SERIAL-3" },
		{ 32u, PM8011_PHY_PROTO_SATA, 1u, 10u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  EXPANDER_SAS_ADDR, "SERIAL-1" },
		{ 31u, PM8011_PHY_PROTO_SAS_SSP, 1u, 4u, PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		  0x5000c500a1b2c3d9ULL, NULL },
	};
	static const uint16_t new_handles[] = { 30u, 31u, 32u, 20u, 21u };
	static const uint16_t reset_fns[] = { 0x0000u, 0x0d00u };

	for (size_t f = 0; f < sizeof(reset_fns) / sizeof(reset_fns[0]); f++) {
		struct pm8011_bios_state *st = start_with_targets(before, 5u);
		struct pm8011_bios_disk expected[5];
		unsigned int resets;

		memcpy(expected, st->disks, sizeof(expected));
		for (size_t i = 0; i < 5u; i++) {
			assert(expected[i].itct_handle == before[i].handle);
			expected[i].itct_handle = new_handles[i];
		}

		/* 1. A working controller is not reset */
		resets = hw.soft_reset_count;
		assert(int13_call(st, reset_fns[f], 0x81u) == INT13_OK);
		assert(hw.soft_reset_count == resets);

		/* 2. The reset comes while the bus is taken away; only the handles change */
		fault_controller(st, 0x83u);
		resets = hw.soft_reset_count;
		hw.topology = after;
		assert(int13_call(st, reset_fns[f], 0x81u) == INT13_OK);
		assert(st->faulted == 0u && hw.soft_reset_count == resets + 1u);
		assert(hw.pci_cmd_at_reset == 0x0003u && hw.pci_cmd == 0x0007u);
		assert(st->num_drives == 5u && st->first_drive == 0x81u && hw.bda_hd_count == 6u);
		assert(memcmp(expected, st->disks, sizeof(expected)) == 0);

		/* 3. Every drive number still leads to the same disk */
		for (uint8_t i = 0; i < 5u; i++) {
			assert(int13_call(st, 0x0201u, (uint8_t)(0x81u + i)) == INT13_OK);
			assert(hw.last_media_handle == new_handles[i]);
		}
	}
}

static void test_recovery_never_takes_a_foreign_disk(void)
{
	static const struct {
		const char *serial;		/* of the SATA disk during POST */
		struct mock_target after[2];
		size_t count;
		uint8_t lost;			/* index of the disk that is gone */
	} cases[] = {
		/* Another SATA disk in the same bay, with the same SAS address of the expander PHY */
		{ "SERIAL-1", {
			{ 40u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, 1u, 0x5000c500a1b2c3d5ULL, NULL },
			{ 30u, PM8011_PHY_PROTO_SATA, 1u, 10u, 1u, EXPANDER_SAS_ADDR, "SERIAL-9" },
		}, 2u, 1u },
		/* The same serial number on another PHY, then on another port */
		{ "SERIAL-1", {
			{ 40u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, 1u, 0x5000c500a1b2c3d5ULL, NULL },
			{ 30u, PM8011_PHY_PROTO_SATA, 1u, 11u, 1u, EXPANDER_SAS_ADDR, "SERIAL-1" },
		}, 2u, 1u },
		{ "SERIAL-1", {
			{ 40u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, 1u, 0x5000c500a1b2c3d5ULL, NULL },
			{ 30u, PM8011_PHY_PROTO_SATA, 2u, 10u, 1u, EXPANDER_SAS_ADDR, "SERIAL-1" },
		}, 2u, 1u },
		/* A blank serial number: nothing tells whether it is the same disk */
		{ "", {
			{ 40u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, 1u, 0x5000c500a1b2c3d5ULL, NULL },
			{ 30u, PM8011_PHY_PROTO_SATA, 1u, 10u, 1u, EXPANDER_SAS_ADDR, "" },
		}, 2u, 1u },
		/* No disk in the bay */
		{ "SERIAL-1", {
			{ 40u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, 1u, 0x5000c500a1b2c3d5ULL, NULL },
			{ 0u, 0u, 0u, 0u, 0u, 0u, NULL },
		}, 1u, 1u },
		/* Another SAS disk on the same PHY */
		{ "SERIAL-1", {
			{ 20u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, 1u, 0x5000c500a1b2ffffULL, NULL },
			{ 41u, PM8011_PHY_PROTO_SATA, 1u, 10u, 1u, EXPANDER_SAS_ADDR, "SERIAL-1" },
		}, 2u, 0u },
	};

	for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		const struct mock_target before[2] = {
			{ 20u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, 1u, 0x5000c500a1b2c3d5ULL, NULL },
			{ 30u, PM8011_PHY_PROTO_SATA, 1u, 10u, 1u, EXPANDER_SAS_ADDR, cases[c].serial },
		};
		struct pm8011_bios_state *st = start_with_targets(before, 2u);
		uint8_t lost_dl = (uint8_t)(0x81u + cases[c].lost);
		uint8_t alive = cases[c].lost ^ 1u;
		uint8_t alive_dl = (uint8_t)(0x81u + alive);
		unsigned int resets, posts;

		/* 1. The caller learns that its disk is gone, but the controller works */
		fault_controller(st, lost_dl);
		hw.topology = cases[c].after;
		hw.topology_count = cases[c].count;
		assert(int13_call(st, 0x0000u, lost_dl) == INT13_ERR_CONTROLLER);
		assert(st->faulted == 0u && st->num_drives == 2u);
		assert((st->disks[cases[c].lost].flags & PM8011_BIOS_DISK_PRESENT) == 0u);

		/* 2. The other disk works through its new handle, without one more reset */
		resets = hw.soft_reset_count;
		assert(int13_call(st, 0x0000u, alive_dl) == INT13_OK);
		assert(int13_call(st, 0x0201u, alive_dl) == INT13_OK);
		assert(hw.last_media_handle == cases[c].after[alive].handle);

		/* 3. Nothing is sent for the lost disk */
		posts = hw.post_q_writes;
		assert(int13_call(st, 0x0000u, lost_dl) == INT13_ERR_CONTROLLER);
		assert(int13_call(st, 0x0201u, lost_dl) == INT13_ERR_CONTROLLER);
		assert(int13_call(st, 0x0301u, lost_dl) == INT13_ERR_CONTROLLER);
		assert(hw.post_q_writes == posts && hw.soft_reset_count == resets);

		/* 4. The next recovery finds the disk again, unless it has no identity */
		fault_controller(st, alive_dl);
		hw.topology = before;
		hw.topology_count = 2u;
		assert(int13_call(st, 0x0000u, alive_dl) == INT13_OK);
		assert(int13_call(st, 0x0201u, lost_dl) ==
		       (cases[c].serial[0] != '\0' ? INT13_OK : INT13_ERR_CONTROLLER));
	}
}

static void test_recovery_with_a_full_target_list(void)
{
	static struct mock_target targets[127];
	struct pm8011_bios_state *st;

	/* Every target needs an IDENTIFY, whose data overwrites the start of the list */
	for (uint16_t i = 0; i < 127u; i++) {
		const struct mock_target t = {
			(uint16_t)(100u + i), PM8011_PHY_PROTO_SATA, 1u, 10u, 1u, EXPANDER_SAS_ADDR,
			i == 126u ? "SERIAL-1" : "SERIAL-9"
		};

		targets[i] = t;
	}
	st = start_with_targets(&targets[126], 1u);
	st->disks[0].itct_handle = 100u;
	hw.topology = targets;
	hw.topology_count = 127u;
	fault_controller(st, 0x81u);
	assert(int13_call(st, 0x0000u, 0x81u) == INT13_OK);
	assert(st->disks[0].itct_handle == 226u);
}

enum recovery_failure {
	FAIL_SOFT_RESET,
	FAIL_COMMIT,
	FAIL_NO_CQE,
	FAIL_TARGET_LIST,
	FAIL_IDENTIFY_TIMEOUTS,
	FAIL_UNSETTLED,		/* one disk is not there yet, and a PHY is still adapting */
	RECOVERY_FAILURES,
};

static void mock_recovery_failure(enum recovery_failure failure, bool on, size_t targets)
{
	hw.soft_reset_stuck = on && failure == FAIL_SOFT_RESET;
	hw.reject_commit = on && failure == FAIL_COMMIT;
	hw.drop_completions = on && failure == FAIL_NO_CQE;
	hw.expander_truncate_tl = on && failure == FAIL_TARGET_LIST;
	hw.identify_times_out = on && failure == FAIL_IDENTIFY_TIMEOUTS;
	hw.dfe_polls = on && failure == FAIL_UNSETTLED ? UINT32_MAX : 0u;
	hw.topology_count = on && failure == FAIL_UNSETTLED ? targets - 1u : targets;
}

static void test_failed_recovery_can_be_repeated(void)
{
	static const struct mock_target disks[] = {
		{ 20u, PM8011_PHY_PROTO_SAS_SSP, 1u, 3u, 1u, 0x5000c500a1b2c3d5ULL, NULL },
		{ 30u, PM8011_PHY_PROTO_SATA, 1u, 10u, 1u, EXPANDER_SAS_ADDR, "SERIAL-1" },
		{ 31u, PM8011_PHY_PROTO_SATA, 1u, 11u, 1u, EXPANDER_SAS_ADDR + 1u, "SERIAL-2" },
		{ 32u, PM8011_PHY_PROTO_SATA, 1u, 12u, 1u, EXPANDER_SAS_ADDR + 2u, "SERIAL-3" },
	};

	for (int f = 0; f < RECOVERY_FAILURES; f++) {
		struct pm8011_bios_state *st = start_with_targets(disks, 4u);
		unsigned int posts;

		fault_controller(st, 0x81u);
		mock_recovery_failure((enum recovery_failure)f, true, 4u);
		for (unsigned int attempt = 0; attempt < 2u; attempt++) {
			assert(int13_call(st, 0x0000u, 0x81u) == INT13_ERR_CONTROLLER);
			assert(st->faulted == 1u && hw.pci_cmd == 0x0003u);
			for (size_t i = 0; i < 4u; i++)
				assert((st->disks[i].flags & PM8011_BIOS_DISK_PRESENT) != 0u);
			posts = hw.post_q_writes;
			assert(int13_call(st, 0x0201u, 0x81u) != INT13_OK);
			assert(hw.post_q_writes == posts && hw.pci_cmd == 0x0003u);
		}

		mock_recovery_failure((enum recovery_failure)f, false, 4u);
		assert(int13_call(st, 0x0000u, 0x81u) == INT13_OK);
		assert(st->faulted == 0u && hw.pci_cmd == 0x0007u);
		for (uint8_t i = 0; i < 4u; i++)
			assert(int13_call(st, 0x0201u, (uint8_t)(0x81u + i)) == INT13_OK);
	}
}

static void test_recovery_without_expander_support(void)
{
	struct pm8011_bios_state *st;

	/* 1. PHY_INFO instead of TARGET_LIST: a SATA disk on PHY 0, a SAS disk on PHY 2 */
	mock_reset();
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;
	pm8011_rom_bcv(st);
	fault_controller(st, 0x82u);
	hw.phy_handle_shift = 4u;
	assert(int13_call(st, 0x0d00u, 0x82u) == INT13_OK);
	assert(st->disks[0].itct_handle == 12u && st->disks[1].itct_handle == 14u);
	assert(int13_call(st, 0x0201u, 0x81u) == INT13_OK && hw.last_media_handle == 12u);
	assert(int13_call(st, 0x0201u, 0x82u) == INT13_OK && hw.last_media_handle == 14u);

	/* 2. A PHY that adapts forever does not matter once every disk is back */
	fault_controller(st, 0x81u);
	hw.dfe_polls = UINT32_MAX;
	assert(int13_call(st, 0x0000u, 0x81u) == INT13_OK);

	/* 3. It does while disks are missing: they may still appear */
	fault_controller(st, 0x81u);
	hw.empty_hba = true;
	assert(int13_call(st, 0x0000u, 0x81u) == INT13_ERR_CONTROLLER);
	assert(st->faulted == 1u && (st->disks[0].flags & PM8011_BIOS_DISK_PRESENT) != 0u);

	/* 4. Without such a PHY they are lost */
	hw.dfe_polls = 0u;
	assert(int13_call(st, 0x0000u, 0x81u) == INT13_ERR_CONTROLLER);
	assert(st->faulted == 0u);
	for (size_t i = 0; i < 2u; i++)
		assert((st->disks[i].flags & PM8011_BIOS_DISK_PRESENT) == 0u);
}

int main(void)
{
	printf("sizeof(struct pm8011_bios_disk) = %zu B, sizeof(struct pm8011_bios_state) = %zu B (limit %u B, stack = %zu B)\n",
	       sizeof(struct pm8011_bios_disk),
	       sizeof(struct pm8011_bios_state), PM8011_BIOS_MAX_STATE_SIZE,
	       (size_t)(PM8011_BIOS_STACK_TOP - PM8011_BIOS_STATE_OFF -
			sizeof(struct pm8011_bios_state)));
	test_chs_to_lba();
	test_ata_identify_parser();
	test_scsi_parsers();
	test_fis_and_cdb_builders();
	test_stock_firmware_fast_bail();
	test_full_init_bcv_and_int13();
	test_segment_wrap_and_memory_bounds();
	test_ebda_multictrl_bar4_fallback_and_zero_drives();
	test_puis_slow_hdd_ua_residual_and_ata_err();
	test_if0_pit_timebase_and_timeout_fault_isolation();
	test_expander_target_list_parallel_puis_24_disks_and_sas_class();
	test_enterprise_sas_spinup_reserved4_and_diag_banner();
	test_timer_matches_wall_clock();
	test_timer_follows_the_pit_mode();
	test_timer_with_a_stopped_pit();
	test_sas_disk_gets_45_seconds_to_become_ready();
	test_enclosures_do_not_displace_disks();
	test_fw_log_tail();
	test_failed_init_gives_back_only_what_is_safe();
	test_firmware_timeout_cqe_is_not_a_fault();
	test_three_timeouts_in_a_row_stop_probing();
	test_any_answer_but_a_timeout_restarts_the_count();
	test_disks_accepted_before_the_stop_are_kept();
	test_int13_faulted_status_and_wrapping_si();
	test_mbr_is_bootable();
	test_bootable_disks_come_first_in_stable_order();
	test_ebda_moves_below_the_reserved_block_and_back();
	test_memory_size_hooks();
	test_int13_io_restores_the_pci_command();
	test_transient_errors_are_retried_three_times();
	test_scan_waits_for_receiver_adaptation();
	test_repeated_bcv();
	test_edd_reserved_count_byte_and_chs_flag();
	test_sata_identity();
	test_edd30_device_path();
	test_recovery_gives_every_disk_its_new_handle();
	test_recovery_never_takes_a_foreign_disk();
	test_recovery_with_a_full_target_list();
	test_failed_recovery_can_be_repeated();
	test_recovery_without_expander_support();
	printf("ALL LEGACY OPTION ROM TESTS PASSED\n");
	return 0;
}
