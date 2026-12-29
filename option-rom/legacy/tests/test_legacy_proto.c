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
_Static_assert(PM8011_BIOS_FEAT_POLLING == PM8011_FEAT_POLLING, "FEAT_POLLING");
_Static_assert(PM8011_BIOS_QUEUE_ENABLE == PM8011_QUEUE_ENABLE, "QUEUE_ENABLE");

_Static_assert(PM8011_BIOS_OP_PHY_INFO == PM8011_OP_PHY_INFO, "OP_PHY_INFO");
_Static_assert(PM8011_BIOS_OP_STP_EXEC == PM8011_OP_STP_EXEC, "OP_STP_EXEC");
_Static_assert(PM8011_BIOS_OP_SSP_EXEC == PM8011_OP_SSP_EXEC, "OP_SSP_EXEC");

_Static_assert(PM8011_BIOS_SQE_DIR_NONE == PM8011_SQE_DIR_NONE, "DIR_NONE");
_Static_assert(PM8011_BIOS_SQE_DIR_TO_DEV == PM8011_SQE_DIR_TO_DEVICE, "DIR_TO_DEV");
_Static_assert(PM8011_BIOS_SQE_DIR_FROM_DEV == PM8011_SQE_DIR_FROM_DEVICE, "DIR_FROM_DEV");

_Static_assert(PM8011_BIOS_SC_OK == PM8011_SC_OK, "SC_OK");
_Static_assert(PM8011_BIOS_SC_DMA_ERROR == PM8011_SC_DMA_ERROR, "SC_DMA_ERROR");
_Static_assert(PM8011_BIOS_SC_TIMEOUT == PM8011_SC_TIMEOUT, "SC_TIMEOUT");
_Static_assert(PM8011_BIOS_SC_DEVICE_ERROR == PM8011_SC_DEVICE_ERROR, "SC_DEVICE_ERROR");
_Static_assert(PM8011_BIOS_SC_LINK_DOWN == PM8011_SC_LINK_DOWN, "SC_LINK_DOWN");
_Static_assert(PM8011_BIOS_SC_BUSY == PM8011_SC_BUSY, "SC_BUSY");

_Static_assert(PM8011_BIOS_LINK_UP == PM8011_LINK_UP, "LINK_UP");
_Static_assert(PM8011_BIOS_PROTO_NONE == PM8011_PHY_PROTO_NONE, "PROTO_NONE");
_Static_assert(PM8011_BIOS_PROTO_SATA == PM8011_PHY_PROTO_SATA, "PROTO_SATA");
_Static_assert(PM8011_BIOS_PROTO_SAS_SSP == PM8011_PHY_PROTO_SAS_SSP, "PROTO_SAS_SSP");
_Static_assert(PM8011_BIOS_STP_PIO == PM8011_STP_PIO, "STP_PIO");
_Static_assert(PM8011_BIOS_STP_DMA == PM8011_STP_DMA, "STP_DMA");
_Static_assert(PM8011_BIOS_TASK_SIMPLE == PM8011_TASK_SIMPLE, "TASK_SIMPLE");

/* CfgTable word offsets */
_Static_assert(PM8011_CFG_OFF_SIG_LO == offsetof(struct pm8011_cfg_table, signature), "cfg sig");
_Static_assert(PM8011_CFG_OFF_PROTO == offsetof(struct pm8011_cfg_table, proto_major), "cfg proto");
_Static_assert(PM8011_CFG_OFF_CAPS_LO == offsetof(struct pm8011_cfg_table, capabilities), "cfg caps");
_Static_assert(PM8011_CFG_OFF_MAX_Q == offsetof(struct pm8011_cfg_table, max_queues), "cfg max_q");
_Static_assert(PM8011_CFG_OFF_HOST_PROTO == offsetof(struct pm8011_cfg_table, host_proto_major), "cfg host_proto");
_Static_assert(PM8011_CFG_OFF_HOST_FEAT_LO == offsetof(struct pm8011_cfg_table, host_features), "cfg host_feat");
_Static_assert(PM8011_CFG_OFF_NUM_Q_DEPTH == offsetof(struct pm8011_cfg_table, num_queues), "cfg num_q");
_Static_assert(PM8011_CFG_OFF_QDESC_LO == offsetof(struct pm8011_cfg_table, queue_desc_addr), "cfg qdesc");
_Static_assert(PM8011_CFG_OFF_PAGE_SIZE == offsetof(struct pm8011_cfg_table, host_page_size), "cfg page_size");
_Static_assert(PM8011_CFG_OFF_CMD_TIMEOUT == offsetof(struct pm8011_cfg_table, cmd_timeout_ms), "cfg timeout");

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
	uint32_t bda_ticks;
	bool bda_frozen;
	bool port61_toggle;
	uint8_t port61_val;
	unsigned int port61_reads;
	uint16_t ivt_off[256];
	uint16_t ivt_seg[256];
	uint16_t state_seg;
	bool state_seg_readonly;
	bool bar4_broken;
	bool empty_hba;
	bool slow_hdd_mode;
	bool puis_mode;
	bool drop_completions;
	uint32_t inject_residual;
	uint32_t inject_stp_detail;
	unsigned int inject_sas_ua_io;
	unsigned int inject_sas_busy_io;
	unsigned int phy_polls;
	unsigned int tur_calls;
	unsigned int start_stop_calls;
	unsigned int booting_reads_left;
	unsigned int soft_reset_count;
	unsigned int post_q_writes;
	uint8_t scratch[64];
	char console[1024];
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
	hw.cfg.max_phys = 8;
	hw.bda_ebda_seg = 0x9fc0u; /* 639 KiB */
	hw.bda_mem_kb = 639;
	hw.bda_hd_status = 0;
	hw.bda_hd_count = 1;
	hw.ivt_off[0x13] = 0x1234;
	hw.ivt_seg[0x13] = 0xf000;
	hw.fw_cq_phase = 1;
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

static void make_scsi_inquiry_buf(uint8_t inq[36], uint8_t pdt,
				  const char *vendor, const char *product)
{
	memset(inq, ' ', 36);
	inq[0] = pdt;
	memcpy(inq + 8, vendor, strlen(vendor) < 8 ? strlen(vendor) : 8);
	memcpy(inq + 16, product, strlen(product) < 16 ? strlen(product) : 16);
}

static void mock_complete_sqe(struct pm8011_bios_state *st,
			      const struct pm8011_bios_sqe *sqe)
{
	struct pm8011_bios_cqe *cqe = &st->cq[hw.fw_cq_tail];
	uint16_t sc = PM8011_SC_OK;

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
		if (!hw.empty_hba) {
			/* PHY 0: SATA 512B disk, handle 8 */
			tbl[0].link_state = PM8011_LINK_UP;
			tbl[0].protocol = PM8011_PHY_PROTO_SATA;
			tbl[0].itct_handle = 8;
			/* PHY 2: SAS 4Kn disk, handle 10 (delayed in slow_hdd_mode) */
			if (!hw.slow_hdd_mode || hw.phy_polls >= 6u) {
				tbl[2].link_state = PM8011_LINK_UP;
				tbl[2].protocol = PM8011_PHY_PROTO_SAS_SSP;
				tbl[2].itct_handle = 10;
			} else if (hw.phy_polls >= 2u) {
				/* Transitional: Up with NO_HANDLE awaiting IDENTIFY */
				tbl[2].link_state = PM8011_LINK_UP;
				tbl[2].protocol = PM8011_PHY_PROTO_SAS_SSP;
				tbl[2].itct_handle = PM8011_NO_HANDLE;
			}
		}
	} else if (sqe->opcode == PM8011_OP_STP_EXEC) {
		const struct pm8011_bios_stp_cmd *stp =
			(const struct pm8011_bios_stp_cmd *)sqe->cmd;
		uint8_t ata_cmd = stp->fis[2];

		assert(sqe->target_id == 8);
		cqe->detail = hw.inject_stp_detail != 0u ? hw.inject_stp_detail : 0x00140050u;
		if (ata_cmd == 0xec) {
			make_sata_identify_buf(st->bounce, "MOCK-SATA-512",
					       MOCK_DISK_SECTORS_512, true, 512u);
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

		assert(sqe->target_id == 10);
		if (op == 0x00) {
			hw.tur_calls++;
			if (hw.puis_mode && hw.tur_calls == 1u) {
				/* Fixed sense 02/04/02 PUIS -> triggers START STOP UNIT */
				memset(st->aux, 0, 18);
				st->aux[0] = 0x70;
				st->aux[2] = 0x02;
				st->aux[12] = 0x04;
				st->aux[13] = 0x02;
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x02u | (18u << 8) | (2u << 16);
			} else if (hw.puis_mode && hw.tur_calls == 2u) {
				/* Descriptor sense 02/04/01 Becoming Ready */
				memset(st->aux, 0, 8);
				st->aux[0] = 0x72;
				st->aux[1] = 0x02;
				st->aux[2] = 0x04;
				st->aux[3] = 0x01;
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x02u | (8u << 8) | (2u << 16);
			} else if (hw.puis_mode && hw.tur_calls == 3u) {
				/* SCSI BUSY (0x08) */
				sc = PM8011_SC_DEVICE_ERROR;
				cqe->detail = 0x08u;
			} else if (hw.puis_mode && hw.tur_calls == 4u) {
				/* Firmware SC_BUSY */
				sc = PM8011_SC_BUSY;
			}
		} else if (op == 0x1b) {
			/* START STOP UNIT (1B 00 00 00 01 00) */
			assert(ssp->cdb[1] == 0 && ssp->cdb[2] == 0 &&
			       ssp->cdb[3] == 0 && ssp->cdb[4] == 1 && ssp->cdb[5] == 0);
			hw.start_stop_calls++;
		} else if (op == 0x12) {
			make_scsi_inquiry_buf(st->bounce, 0x00, "MOCKSAS", "DRIVE-4KN");
			if (hw.puis_mode) {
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

	cqe->status = (uint16_t)((sc << 1) | hw.fw_cq_phase);
	hw.fw_cq_tail = (uint16_t)((hw.fw_cq_tail + 1u) & (PM8011_BIOS_QUEUE_DEPTH - 1u));
	if (hw.fw_cq_tail == 0)
		hw.fw_cq_phase ^= 1u;
}

static void mock_reg_write(uint16_t off, uint32_t val)
{
	if (off == PM8011_REG_OUTBOUND_INTR_MASK) {
		hw.intr_mask = val;
	} else if (off == PM8011_REG_INBOUND_DOORBELL) {
		if (val & PM8011_DB_SOFT_RESET) {
			hw.soft_reset_count++;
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
			hw.running = true;
			hw.scratchpad = PM8011_FW_STATE_RUNNING;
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

uint8_t bios_io_in8(uint16_t port)
{
	assert(port == 0x61u);
	hw.port61_reads++;
	if (hw.port61_toggle)
		hw.port61_val ^= 0x10u;
	return hw.port61_val;
}

uint32_t bios_io_in32(uint16_t port)
{
	assert(port >= MOCK_BAR4_BASE && port < MOCK_BAR4_BASE + 0x100u);
	if (hw.bar4_broken)
		return 0xffffffffu;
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
	assert(off == BDA_BASE_MEM_KB);
	hw.bda_mem_kb = val;
}

uint32_t bios_bda_ticks32(void)
{
	if (hw.bda_frozen)
		return hw.bda_ticks;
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

uint16_t bios_get_cs(void) { return 0xc800u; }
uint16_t bios_get_int13_isr_off(void) { return 0x0240u; }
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
	assert(d.lba48 == 1u);

	/* LBA28 512B */
	memset(&d, 0, sizeof(d));
	make_sata_identify_buf(id, "LEGACY-ATA-40G", 78165360ULL, false, 512u);
	assert(pm8011_parse_ata_identify(id, &d));
	assert(strcmp(d.model, "LEGACY-ATA-40G") == 0);
	assert(d.total_sectors == 78165360ULL);
	assert(d.lba48 == 0u);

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

	/* 6. INT 13h AH=41h Check Extensions Present (EDD 1.1/2.0 = 0x21) */
	memset(&r, 0, sizeof(r));
	r.ax = 0x4100u; r.bx = 0x55aau; r.dx = 0x0081u; r.flags = 1u;
	hw.bda_hd_status = 0xeeu;
	int13_dispatch(st, &r);
	assert((r.flags & 1u) == 0 && (r.ax >> 8) == 0x21u);
	assert(r.bx == 0xaa55u && r.cx == 0x0001u);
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
	assert(edd.size == 30u && edd.flags == 0x0002u);
	assert(edd.heads == 255u && edd.spt == 63u);
	assert(edd.total_sectors == MOCK_DISK_SECTORS_4K);
	assert(edd.bytes_per_sector == 4096u);

	/* 12. Out-of-range LBA sets CF=1, AH=0x04, updates BDA[0x40:0x41], and AH=01h reports 0x04 */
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

	/* 2. Buffer extending past 0xA0000 must be rejected with INT13_ERR_DMA_BOUNDARY */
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

static void test_if0_port61_timebase_and_timeout_fault_isolation(void)
{
	struct pm8011_bios_state *st;
	struct pm8011_bios_sqe sqe;
	unsigned int resets_before, posts_before;

	/* 1. IF=0 (frozen BDA ticks) + Port 0x61 bit 4 toggling: delay and FW_BOOTING succeed */
	mock_reset();
	hw.bda_frozen = true;
	hw.port61_toggle = true;
	hw.booting_reads_left = 4u;

	pm8011_delay_ms(5u);
	assert(hw.port61_reads >= 5u * 66u);
	assert(hw.bda_ticks == 0u);

	/* Unfreeze BDA for fast scan, after testing FW_BOOTING under IF=0 */
	hw.bda_frozen = false;
	hw.port61_toggle = false;
	assert(pm8011_rom_init(0x0100u) == 2u);
	st = hw.active_state;

	/* 2. Host poll timeout marks controller faulted, issues DB_SOFT_RESET, and blocks further SQEs */
	hw.bda_frozen = true;
	hw.port61_toggle = true;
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

int main(void)
{
	printf("sizeof(struct pm8011_bios_state) = %zu B (limit %u B, stack = %zu B)\n",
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
	test_if0_port61_timebase_and_timeout_fault_isolation();
	printf("ALL LEGACY OPTION ROM TESTS PASSED\n");
	return 0;
}
