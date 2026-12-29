/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PM8011-HBA Legacy BIOS Option ROM: PHY discovery, SATA/SAS identify & I/O.
 */
#include "pm8011_bios.h"

/* ATA opcodes */
#define ATA_CMD_READ_DMA		0xc8u
#define ATA_CMD_WRITE_DMA		0xcau
#define ATA_CMD_READ_DMA_EXT		0x25u
#define ATA_CMD_WRITE_DMA_EXT		0x35u
#define ATA_CMD_IDENTIFY_DEVICE		0xecu

/* SCSI opcodes */
#define SCSI_OP_TUR			0x00u
#define SCSI_OP_INQUIRY			0x12u
#define SCSI_OP_START_STOP_UNIT		0x1bu
#define SCSI_OP_READ_CAPACITY_10	0x25u
#define SCSI_OP_READ_10			0x28u
#define SCSI_OP_WRITE_10		0x2au
#define SCSI_OP_READ_16			0x88u
#define SCSI_OP_WRITE_16		0x8au
#define SCSI_OP_SERVICE_ACTION_IN_16	0x9eu
#define SCSI_SA_READ_CAPACITY_16	0x10u

/* SAM-4 status & SPC sense codes */
#define SCSI_STATUS_CHECK_CONDITION	0x02u
#define SCSI_STATUS_BUSY		0x08u
#define SCSI_DATAPRES_SENSE		2u
#define SCSI_SENSE_NOT_READY		0x02u
#define SCSI_SENSE_UNIT_ATTENTION	0x06u
#define SCSI_ASC_NOT_READY		0x04u
#define SCSI_ASCQ_BECOMING_READY	0x01u
#define SCSI_ASCQ_INIT_CMD_REQUIRED	0x02u

/* ATA status register error bits (ERR | DF) */
#define ATA_STATUS_ERR_DF_MASK		0x21u

#define IO_TIMEOUT_MS			PM8011_BIOS_HOST_IO_TIMEOUT_MS
#define PROBE_TIMEOUT_MS		15000u

#define PHY_SCAN_MAX_WAIT_MS		15000u
#define PHY_SCAN_POLL_MS		100u
#define PHY_SCAN_SETTLE_MS		2000u
#define PHY_SCAN_EMPTY_WAIT_MS		2500u

#define TUR_MAX_WAIT_MS			20000u
#define TUR_POLL_MS			500u
#define SAS_UA_BUSY_RETRIES		3u

struct phy_snapshot {
	uint16_t itct_handle;
	uint8_t phy_id;
	uint8_t link_state;
	uint8_t protocol;
};

static uint16_t get_le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_be32(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
	       ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static uint64_t get_be64(const uint8_t *p)
{
	return ((uint64_t)get_be32(p) << 32) | (uint64_t)get_be32(p + 4);
}

static void put_be16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)(v & 0xffu);
}

static void put_be32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)(v & 0xffu);
}

static void put_be64(uint8_t *p, uint64_t v)
{
	put_be32(p, (uint32_t)(v >> 32));
	put_be32(p + 4, (uint32_t)(v & 0xffffffffu));
}

static char sanitize_ascii(uint8_t c)
{
	return (c >= 0x20u && c < 0x7fu) ? (char)c : ' ';
}

/* -------------------------------------------------------------------------
 * Pure parsers and command builders (unit-tested on host under ASan/UBSan)
 * ------------------------------------------------------------------------- */

bool pm8011_parse_ata_identify(const uint8_t id[512], struct pm8011_bios_disk *disk)
{
	uint16_t w0 = get_le16(id + 0u * 2u);
	uint16_t w49 = get_le16(id + 49u * 2u);
	uint16_t w83 = get_le16(id + 83u * 2u);
	uint16_t w106 = get_le16(id + 106u * 2u);
	uint32_t sector_size = 512u;
	uint64_t sectors;
	bool lba48;
	unsigned int i, len;

	/* Reject ATAPI (bit 15 of word 0) and non-LBA/non-DMA drives (word 49 bits 9:8) */
	if ((w0 & 0x8000u) != 0u || (w49 & 0x0300u) != 0x0300u)
		return false;

	/* Logical sector size: word 106 valid (bits 15:14 == 01) & bit 12 set */
	if ((w106 & 0xc000u) == 0x4000u && (w106 & (1u << 12)) != 0u) {
		uint32_t words = (uint32_t)get_le16(id + 117u * 2u) |
				 ((uint32_t)get_le16(id + 118u * 2u) << 16);

		if (words > 2048u)
			return false;
		sector_size = words * 2u;
	}
	if (sector_size != 512u && sector_size != 4096u)
		return false;

	/* LBA48 supported when word 83 valid (bits 15:14 == 01) & bit 10 set */
	lba48 = ((w83 & 0xc000u) == 0x4000u) && ((w83 & (1u << 10)) != 0u);
	if (lba48) {
		sectors = (uint64_t)get_le16(id + 100u * 2u) |
			  ((uint64_t)get_le16(id + 101u * 2u) << 16) |
			  ((uint64_t)get_le16(id + 102u * 2u) << 32) |
			  ((uint64_t)get_le16(id + 103u * 2u) << 48);
		if (sectors == 0u || (sectors >> 48) != 0u)
			return false;
	} else {
		sectors = (uint64_t)get_le16(id + 60u * 2u) |
			  ((uint64_t)get_le16(id + 61u * 2u) << 16);
		if (sectors == 0u)
			return false;
	}

	/* Words 27..46: 40-char model string, big-endian within each 16-bit word */
	len = 40u;
	for (i = 0; i < len; i++)
		disk->model[i] = sanitize_ascii(id[27u * 2u + (i ^ 1u)]);
	while (len > 0 && disk->model[len - 1u] == ' ')
		len--;
	disk->model[len] = '\0';

	disk->total_sectors = sectors;
	disk->sector_size = sector_size;
	disk->lba48 = lba48 ? 1u : 0u;
	return true;
}

bool pm8011_parse_scsi_inquiry(const uint8_t inq[36], struct pm8011_bios_disk *disk)
{
	uint8_t pdt = inq[0] & 0x1fu;
	unsigned int i, vlen = 8u, plen = 16u, pos = 0;

	/* Accept only direct-access block devices (SBC: 0x00, RBC: 0x0E) */
	if (pdt != 0x00u && pdt != 0x0eu)
		return false;

	while (vlen > 0 && inq[8u + vlen - 1u] == ' ')
		vlen--;
	while (plen > 0 && inq[16u + plen - 1u] == ' ')
		plen--;

	for (i = 0; i < vlen && pos < sizeof(disk->model) - 1u; i++)
		disk->model[pos++] = sanitize_ascii(inq[8u + i]);
	if (pos > 0 && plen > 0 && pos < sizeof(disk->model) - 1u)
		disk->model[pos++] = ' ';
	for (i = 0; i < plen && pos < sizeof(disk->model) - 1u; i++)
		disk->model[pos++] = sanitize_ascii(inq[16u + i]);
	while (pos > 0 && disk->model[pos - 1u] == ' ')
		pos--;
	disk->model[pos] = '\0';

	return true;
}

bool pm8011_parse_scsi_rc10(const uint8_t buf[8], uint32_t *last_lba,
			    uint32_t *block_len)
{
	*last_lba = get_be32(buf);
	*block_len = get_be32(buf + 4);
	return (*block_len == 512u || *block_len == 4096u);
}

bool pm8011_parse_scsi_rc16(const uint8_t buf[32], uint64_t *last_lba,
			    uint32_t *block_len)
{
	*last_lba = get_be64(buf);
	*block_len = get_be32(buf + 8);
	return (*block_len == 512u || *block_len == 4096u);
}

void pm8011_build_ata_rw_fis(uint8_t fis[20], bool is_write, bool lba48,
			     uint64_t lba, uint16_t count)
{
	rom_memzero(fis, 20u);
	fis[0] = PM8011_BIOS_FIS_REG_H2D;
	fis[1] = 0x80u;		/* Command bit */

	if (lba48 || lba >= (1ULL << 28) || count > 256u) {
		fis[2] = is_write ? ATA_CMD_WRITE_DMA_EXT : ATA_CMD_READ_DMA_EXT;
		fis[4] = (uint8_t)(lba & 0xffu);
		fis[5] = (uint8_t)((lba >> 8) & 0xffu);
		fis[6] = (uint8_t)((lba >> 16) & 0xffu);
		fis[7] = 0x40u;	/* LBA mode */
		fis[8] = (uint8_t)((lba >> 24) & 0xffu);
		fis[9] = (uint8_t)((lba >> 32) & 0xffu);
		fis[10] = (uint8_t)((lba >> 40) & 0xffu);
		fis[12] = (uint8_t)(count & 0xffu);
		fis[13] = (uint8_t)((count >> 8) & 0xffu);
	} else {
		fis[2] = is_write ? ATA_CMD_WRITE_DMA : ATA_CMD_READ_DMA;
		fis[4] = (uint8_t)(lba & 0xffu);
		fis[5] = (uint8_t)((lba >> 8) & 0xffu);
		fis[6] = (uint8_t)((lba >> 16) & 0xffu);
		fis[7] = (uint8_t)(0x40u | ((lba >> 24) & 0x0fu));
		fis[12] = (uint8_t)(count & 0xffu);	/* 256 encodes as 0 */
	}
}

bool pm8011_parse_scsi_sense(const uint8_t *sense, uint16_t len,
			     struct pm8011_scsi_sense *out)
{
	uint8_t code;

	out->valid = 0u;
	out->key = 0u;
	out->asc = 0u;
	out->ascq = 0u;
	if (!sense || len == 0u)
		return false;

	code = (uint8_t)(sense[0] & 0x7fu);
	if (code == 0x70u || code == 0x71u) {
		if (len < 3u)
			return false;
		out->key = (uint8_t)(sense[2] & 0x0fu);
		out->asc = len > 12u ? sense[12] : 0u;
		out->ascq = len > 13u ? sense[13] : 0u;
		out->valid = 1u;
		return true;
	}
	if (code == 0x72u || code == 0x73u) {
		if (len < 2u)
			return false;
		out->key = (uint8_t)(sense[1] & 0x0fu);
		out->asc = len > 2u ? sense[2] : 0u;
		out->ascq = len > 3u ? sense[3] : 0u;
		out->valid = 1u;
		return true;
	}
	return false;
}

void pm8011_build_scsi_rw_cdb(uint8_t cdb[16], uint8_t *cdb_len,
			      bool is_write, uint64_t lba, uint16_t count)
{
	rom_memzero(cdb, 16u);
	if (lba <= 0xffffffffULL && (uint64_t)count <= 0xffffffffULL - lba) {
		cdb[0] = is_write ? SCSI_OP_WRITE_10 : SCSI_OP_READ_10;
		put_be32(cdb + 2, (uint32_t)lba);
		put_be16(cdb + 7, count);
		*cdb_len = 10u;
	} else {
		cdb[0] = is_write ? SCSI_OP_WRITE_16 : SCSI_OP_READ_16;
		put_be64(cdb + 2, lba);
		put_be32(cdb + 10, (uint32_t)count);
		*cdb_len = 16u;
	}
}

/* -------------------------------------------------------------------------
 * Hardware command helpers (using st->bounce and st->aux)
 * ------------------------------------------------------------------------- */

static uint32_t bounce_phys(const struct pm8011_bios_state *st)
{
	return st->state_phys + (uint32_t)offsetof(struct pm8011_bios_state, bounce);
}

static uint32_t aux_phys(const struct pm8011_bios_state *st)
{
	return st->state_phys + (uint32_t)offsetof(struct pm8011_bios_state, aux);
}

static int exec_phy_info(struct pm8011_bios_state *st)
{
	struct pm8011_bios_sqe sqe;
	struct pm8011_bios_cqe cqe;
	int sc;

	rom_memzero(&sqe, sizeof(sqe));
	sqe.opcode = PM8011_BIOS_OP_PHY_INFO;
	sqe.flags = PM8011_BIOS_SQE_DIR_FROM_DEV;
	sqe.data_len = (uint32_t)(PM8011_BIOS_MAX_PHYS * sizeof(struct pm8011_bios_phy_entry));
	sqe.sgl_addr = bounce_phys(st);
	sc = pm8011_submit_sync(st, &sqe, &cqe, PROBE_TIMEOUT_MS);
	if (sc == (int)PM8011_BIOS_SC_OK && cqe.residual != 0u)
		return (int)PM8011_BIOS_SC_DMA_ERROR;
	return sc;
}

static int exec_stp(struct pm8011_bios_state *st, uint16_t handle,
		    const uint8_t fis[20], uint8_t stp_proto, uint16_t dir,
		    uint32_t data_len, uint16_t timeout_ms)
{
	struct pm8011_bios_sqe sqe;
	struct pm8011_bios_cqe cqe;
	struct pm8011_bios_stp_cmd *stp = (struct pm8011_bios_stp_cmd *)sqe.cmd;
	int sc;

	rom_memzero(&sqe, sizeof(sqe));
	sqe.opcode = PM8011_BIOS_OP_STP_EXEC;
	sqe.flags = dir;
	sqe.target_id = handle;
	sqe.data_len = data_len;
	if (data_len > 0u)
		sqe.sgl_addr = bounce_phys(st);
	sqe.aux_addr = aux_phys(st);

	rom_memcpy(stp->fis, fis, PM8011_BIOS_FIS_SIZE);
	stp->protocol = stp_proto;
	stp->aux_len = PM8011_BIOS_FIS_SIZE;

	sc = pm8011_submit_sync(st, &sqe, &cqe, timeout_ms);
	if (sc == (int)PM8011_BIOS_SC_OK) {
		if ((cqe.detail & ATA_STATUS_ERR_DF_MASK) != 0u)
			return (int)PM8011_BIOS_SC_DEVICE_ERROR;
		if (cqe.residual != 0u)
			return (int)PM8011_BIOS_SC_DMA_ERROR;
	}
	return sc;
}

static int exec_ssp(struct pm8011_bios_state *st, uint16_t handle,
		    const uint8_t *cdb, uint8_t cdb_len, uint16_t dir,
		    uint32_t data_len, uint16_t timeout_ms,
		    bool allow_residual,
		    uint8_t *out_scsi_status,
		    struct pm8011_scsi_sense *out_sense)
{
	struct pm8011_bios_sqe sqe;
	struct pm8011_bios_cqe cqe;
	struct pm8011_bios_ssp_cmd *ssp = (struct pm8011_bios_ssp_cmd *)sqe.cmd;
	int sc;

	if (out_scsi_status)
		*out_scsi_status = 0u;
	if (out_sense)
		rom_memzero(out_sense, sizeof(*out_sense));

	rom_memzero(st->aux, PM8011_BIOS_AUX_SIZE);
	rom_memzero(&sqe, sizeof(sqe));
	sqe.opcode = PM8011_BIOS_OP_SSP_EXEC;
	sqe.flags = dir;
	sqe.target_id = handle;
	sqe.data_len = data_len;
	if (data_len > 0u)
		sqe.sgl_addr = bounce_phys(st);
	sqe.aux_addr = aux_phys(st);

	rom_memcpy(ssp->cdb, cdb, cdb_len);
	ssp->task_attr = PM8011_BIOS_TASK_SIMPLE;
	ssp->aux_len = PM8011_BIOS_AUX_SIZE;
	ssp->cdb_len = cdb_len;

	sc = pm8011_submit_sync(st, &sqe, &cqe, timeout_ms);
	if (sc == (int)PM8011_BIOS_SC_OK) {
		if (!allow_residual && cqe.residual != 0u)
			return (int)PM8011_BIOS_SC_DMA_ERROR;
		if (allow_residual && data_len > 0u && cqe.residual > data_len - 5u)
			return (int)PM8011_BIOS_SC_DMA_ERROR;
		return sc;
	}

	if (sc == (int)PM8011_BIOS_SC_DEVICE_ERROR) {
		uint8_t scsi_status = (uint8_t)(cqe.detail & 0xffu);
		uint8_t sense_len = (uint8_t)((cqe.detail >> 8) & 0xffu);
		uint8_t data_pres = (uint8_t)((cqe.detail >> 16) & 0xffu);

		if (out_scsi_status)
			*out_scsi_status = scsi_status;
		if (out_sense && data_pres == SCSI_DATAPRES_SENSE && sense_len > 0u)
			(void)pm8011_parse_scsi_sense(st->aux, sense_len, out_sense);
	}
	return sc;
}

static int exec_ssp_retry(struct pm8011_bios_state *st, uint16_t handle,
			  const uint8_t *cdb, uint8_t cdb_len, uint16_t dir,
			  uint32_t data_len, uint16_t timeout_ms,
			  bool allow_residual)
{
	unsigned int attempt;
	int sc = (int)PM8011_BIOS_SC_DEVICE_ERROR;

	for (attempt = 0u; attempt <= SAS_UA_BUSY_RETRIES; attempt++) {
		uint8_t scsi_status = 0u;
		struct pm8011_scsi_sense sense;

		sc = exec_ssp(st, handle, cdb, cdb_len, dir, data_len,
			      timeout_ms, allow_residual, &scsi_status, &sense);
		if (sc == (int)PM8011_BIOS_SC_OK)
			return sc;
		if (attempt < SAS_UA_BUSY_RETRIES) {
			if (sc == (int)PM8011_BIOS_SC_DEVICE_ERROR &&
			    scsi_status == SCSI_STATUS_CHECK_CONDITION &&
			    sense.valid &&
			    sense.key == SCSI_SENSE_UNIT_ATTENTION) {
				pm8011_delay_ms(10u);
				continue;
			}
			if (sc == (int)PM8011_BIOS_SC_BUSY ||
			    (sc == (int)PM8011_BIOS_SC_DEVICE_ERROR &&
			     scsi_status == SCSI_STATUS_BUSY)) {
				pm8011_delay_ms(50u);
				continue;
			}
		}
		return sc;
	}
	return sc;
}

static bool probe_sata_disk(struct pm8011_bios_state *st,
			    const struct phy_snapshot *phy,
			    struct pm8011_bios_disk *disk)
{
	uint8_t fis[20];
	int sc;

	rom_memzero(fis, sizeof(fis));
	fis[0] = PM8011_BIOS_FIS_REG_H2D;
	fis[1] = 0x80u;
	fis[2] = ATA_CMD_IDENTIFY_DEVICE;

	sc = exec_stp(st, phy->itct_handle, fis, PM8011_BIOS_STP_PIO,
		      PM8011_BIOS_SQE_DIR_FROM_DEV, 512u, PROBE_TIMEOUT_MS);
	if (sc != (int)PM8011_BIOS_SC_OK)
		return false;

	if (!pm8011_parse_ata_identify(st->bounce, disk))
		return false;

	disk->phy_id = phy->phy_id;
	disk->itct_handle = phy->itct_handle;
	disk->protocol = PM8011_BIOS_PROTO_SATA;
	disk->present = 1u;
	return true;
}

static bool wait_sas_tur_ready(struct pm8011_bios_state *st, uint16_t handle)
{
	uint8_t cdb[16];
	uint16_t waited_ms = 0u;
	unsigned int ua_busy_retries = 0u;
	bool start_sent = false;

	for (;;) {
		uint8_t scsi_status = 0u;
		struct pm8011_scsi_sense sense;
		int sc;

		rom_memzero(cdb, sizeof(cdb));
		cdb[0] = SCSI_OP_TUR;
		sc = exec_ssp(st, handle, cdb, 6u, PM8011_BIOS_SQE_DIR_NONE, 0u,
			      PROBE_TIMEOUT_MS, false, &scsi_status, &sense);
		if (sc == (int)PM8011_BIOS_SC_OK)
			return true;

		if (sc == (int)PM8011_BIOS_SC_BUSY ||
		    (sc == (int)PM8011_BIOS_SC_DEVICE_ERROR &&
		     scsi_status == SCSI_STATUS_BUSY)) {
			if (ua_busy_retries >= SAS_UA_BUSY_RETRIES)
				return false;
			ua_busy_retries++;
			pm8011_delay_ms(50u);
			continue;
		}

		if (sc != (int)PM8011_BIOS_SC_DEVICE_ERROR ||
		    scsi_status != SCSI_STATUS_CHECK_CONDITION ||
		    !sense.valid)
			return false;

		if (sense.key == SCSI_SENSE_UNIT_ATTENTION) {
			if (ua_busy_retries >= SAS_UA_BUSY_RETRIES)
				return false;
			ua_busy_retries++;
			pm8011_delay_ms(10u);
			continue;
		}

		if (sense.key == SCSI_SENSE_NOT_READY &&
		    sense.asc == SCSI_ASC_NOT_READY &&
		    sense.ascq == SCSI_ASCQ_INIT_CMD_REQUIRED) {
			if (!start_sent) {
				rom_memzero(cdb, sizeof(cdb));
				cdb[0] = SCSI_OP_START_STOP_UNIT;
				cdb[4] = 0x01u; /* START=1 */
				(void)exec_ssp(st, handle, cdb, 6u,
					       PM8011_BIOS_SQE_DIR_NONE, 0u,
					       PROBE_TIMEOUT_MS, false,
					       NULL, NULL);
				start_sent = true;
			}
			if (waited_ms >= TUR_MAX_WAIT_MS)
				return false;
			pm8011_delay_ms(TUR_POLL_MS);
			waited_ms = (uint16_t)(waited_ms + TUR_POLL_MS);
			continue;
		}

		if (sense.key == SCSI_SENSE_NOT_READY &&
		    sense.asc == SCSI_ASC_NOT_READY &&
		    sense.ascq == SCSI_ASCQ_BECOMING_READY) {
			if (waited_ms >= TUR_MAX_WAIT_MS)
				return false;
			pm8011_delay_ms(TUR_POLL_MS);
			waited_ms = (uint16_t)(waited_ms + TUR_POLL_MS);
			continue;
		}

		return false;
	}
}

static bool probe_sas_disk(struct pm8011_bios_state *st,
			   const struct phy_snapshot *phy,
			   struct pm8011_bios_disk *disk)
{
	uint8_t cdb[16];
	uint32_t last_lba32 = 0, blk_len = 0;
	uint64_t last_lba64 = 0;
	int sc;

	if (!wait_sas_tur_ready(st, phy->itct_handle))
		return false;

	/* INQUIRY (36 bytes): zero bounce first so short INQUIRY transfers stay clean */
	rom_memzero(st->bounce, 36u);
	rom_memzero(cdb, sizeof(cdb));
	cdb[0] = SCSI_OP_INQUIRY;
	cdb[4] = 36u;
	sc = exec_ssp_retry(st, phy->itct_handle, cdb, 6u,
			    PM8011_BIOS_SQE_DIR_FROM_DEV, 36u,
			    PROBE_TIMEOUT_MS, true);
	if (sc != (int)PM8011_BIOS_SC_OK)
		return false;
	if (!pm8011_parse_scsi_inquiry(st->bounce, disk))
		return false;

	/* READ CAPACITY(10) */
	rom_memzero(cdb, sizeof(cdb));
	cdb[0] = SCSI_OP_READ_CAPACITY_10;
	sc = exec_ssp_retry(st, phy->itct_handle, cdb, 10u,
			    PM8011_BIOS_SQE_DIR_FROM_DEV, 8u,
			    PROBE_TIMEOUT_MS, false);
	if (sc != (int)PM8011_BIOS_SC_OK)
		return false;
	if (!pm8011_parse_scsi_rc10(st->bounce, &last_lba32, &blk_len))
		return false;

	if (last_lba32 == 0xffffffffu) {
		/* Disk >= 2 TiB: fallback to READ CAPACITY(16) */
		rom_memzero(cdb, sizeof(cdb));
		cdb[0] = SCSI_OP_SERVICE_ACTION_IN_16;
		cdb[1] = SCSI_SA_READ_CAPACITY_16;
		cdb[13] = 32u;
		sc = exec_ssp_retry(st, phy->itct_handle, cdb, 16u,
				    PM8011_BIOS_SQE_DIR_FROM_DEV, 32u,
				    PROBE_TIMEOUT_MS, false);
		if (sc != (int)PM8011_BIOS_SC_OK)
			return false;
		if (!pm8011_parse_scsi_rc16(st->bounce, &last_lba64, &blk_len))
			return false;
		if (last_lba64 == 0xffffffffffffffffULL)
			return false;
		disk->total_sectors = last_lba64 + 1ULL;
	} else {
		disk->total_sectors = (uint64_t)last_lba32 + 1ULL;
	}

	disk->sector_size = blk_len;
	disk->phy_id = phy->phy_id;
	disk->itct_handle = phy->itct_handle;
	disk->protocol = PM8011_BIOS_PROTO_SAS_SSP;
	disk->lba48 = 1u;
	disk->present = 1u;
	return true;
}

static uint8_t snapshot_phys(struct pm8011_bios_state *st,
			     struct phy_snapshot snaps[PM8011_BIOS_MAX_PHYS],
			     unsigned int *ready_count,
			     unsigned int *trans_count)
{
	const struct pm8011_bios_phy_entry *entries =
		(const struct pm8011_bios_phy_entry *)st->bounce;
	unsigned int i, ready = 0u, trans = 0u;
	uint8_t ready_mask = 0u;

	for (i = 0u; i < PM8011_BIOS_MAX_PHYS; i++) {
		snaps[i].phy_id = entries[i].phy_id;
		snaps[i].link_state = entries[i].link_state;
		snaps[i].protocol = entries[i].protocol;
		snaps[i].itct_handle = entries[i].itct_handle;
		if (entries[i].link_state == PM8011_BIOS_LINK_UP) {
			if (entries[i].itct_handle != PM8011_BIOS_NO_HANDLE &&
			    entries[i].itct_handle >= PM8011_BIOS_MAX_PHYS) {
				ready++;
				ready_mask |= (uint8_t)(1u << i);
			} else if (entries[i].itct_handle == PM8011_BIOS_NO_HANDLE) {
				trans++;
			}
		}
	}
	*ready_count = ready;
	*trans_count = trans;
	return ready_mask;
}

uint8_t pm8011_scan_disks(struct pm8011_bios_state *st, bool did_reset)
{
	struct phy_snapshot snaps[PM8011_BIOS_MAX_PHYS];
	unsigned int ready_count = 0u, trans_count = 0u, i;
	uint16_t elapsed_ms = 0u, last_discovery_ms = 0u;
	uint8_t prev_ready_mask = 0u;
	bool had_ready = false;
	uint8_t found = 0u;

	(void)did_reset;

	for (;;) {
		uint8_t ready_mask;

		if (exec_phy_info(st) != (int)PM8011_BIOS_SC_OK)
			return 0;

		ready_mask = snapshot_phys(st, snaps, &ready_count, &trans_count);
		if (ready_count > 0u) {
			if (!had_ready || ready_mask != prev_ready_mask) {
				prev_ready_mask = ready_mask;
				last_discovery_ms = elapsed_ms;
				had_ready = true;
			}
			if (trans_count == 0u) {
				if (ready_count == PM8011_BIOS_MAX_PHYS)
					break;
				if ((uint16_t)(elapsed_ms - last_discovery_ms) >=
				    PHY_SCAN_SETTLE_MS)
					break;
			}
		} else if (trans_count == 0u &&
			   elapsed_ms >= PHY_SCAN_EMPTY_WAIT_MS) {
			/* All 8 PHYs stayed down on an empty HBA: exit promptly */
			break;
		}

		if (elapsed_ms >= PHY_SCAN_MAX_WAIT_MS)
			break;

		pm8011_delay_ms(PHY_SCAN_POLL_MS);
		elapsed_ms = (uint16_t)(elapsed_ms + PHY_SCAN_POLL_MS);
	}

	if (ready_count == 0u)
		return 0;

	for (i = 0u; i < PM8011_BIOS_MAX_PHYS && found < PM8011_BIOS_MAX_PHYS; i++) {
		struct pm8011_bios_disk *disk = &st->disks[found];

		if (snaps[i].link_state != PM8011_BIOS_LINK_UP ||
		    snaps[i].itct_handle == PM8011_BIOS_NO_HANDLE ||
		    snaps[i].itct_handle < PM8011_BIOS_MAX_PHYS)
			continue;

		rom_memzero(disk, sizeof(*disk));
		if (snaps[i].protocol == PM8011_BIOS_PROTO_SATA &&
		    (st->capabilities & PM8011_BIOS_CAP_SAS_STP) != 0u) {
			if (probe_sata_disk(st, &snaps[i], disk))
				found++;
		} else if (snaps[i].protocol == PM8011_BIOS_PROTO_SAS_SSP &&
			   (st->capabilities & PM8011_BIOS_CAP_SAS_SSP) != 0u) {
			if (probe_sas_disk(st, &snaps[i], disk))
				found++;
		}
	}

	return found;
}

/* -------------------------------------------------------------------------
 * Bounce-buffer sector I/O (count * disk->sector_size <= PM8011_BIOS_BOUNCE_SIZE)
 * ------------------------------------------------------------------------- */

uint8_t pm8011_disk_rw_bounce(struct pm8011_bios_state *st,
			      const struct pm8011_bios_disk *disk,
			      bool is_write, uint64_t lba, uint16_t count)
{
	uint32_t bytes = (uint32_t)count * disk->sector_size;
	uint16_t dir = is_write ? PM8011_BIOS_SQE_DIR_TO_DEV
				: PM8011_BIOS_SQE_DIR_FROM_DEV;
	int sc;

	if (count == 0u || bytes > PM8011_BIOS_BOUNCE_SIZE)
		return INT13_ERR_INVALID_PARAM;

	if (disk->protocol == PM8011_BIOS_PROTO_SATA) {
		uint8_t fis[20];

		pm8011_build_ata_rw_fis(fis, is_write, disk->lba48 != 0u,
					lba, count);
		sc = exec_stp(st, disk->itct_handle, fis, PM8011_BIOS_STP_DMA,
			      dir, bytes, IO_TIMEOUT_MS);
	} else if (disk->protocol == PM8011_BIOS_PROTO_SAS_SSP) {
		uint8_t cdb[16];
		uint8_t cdb_len = 0;

		pm8011_build_scsi_rw_cdb(cdb, &cdb_len, is_write, lba, count);
		sc = exec_ssp_retry(st, disk->itct_handle, cdb, cdb_len,
				    dir, bytes, IO_TIMEOUT_MS, false);
	} else {
		return INT13_ERR_CONTROLLER;
	}

	if (sc == (int)PM8011_BIOS_SC_OK)
		return INT13_OK;
	if (sc == (int)PM8011_BIOS_SC_TIMEOUT)
		return INT13_ERR_TIMEOUT;
	if (sc == (int)PM8011_BIOS_SC_DEVICE_ERROR)
		return INT13_ERR_SECTOR_NOT_FOUND;
	return INT13_ERR_CONTROLLER;
}
