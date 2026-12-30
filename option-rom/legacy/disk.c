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
#define SCSI_STATUS_TASK_SET_FULL	0x28u
#define SCSI_DATAPRES_SENSE		2u
#define SCSI_SENSE_NOT_READY		0x02u
#define SCSI_SENSE_UNIT_ATTENTION	0x06u
#define SCSI_ASC_NOT_READY		0x04u
#define SCSI_ASCQ_CAUSE_NOT_REPORTABLE	0x00u
#define SCSI_ASCQ_BECOMING_READY	0x01u
#define SCSI_ASCQ_INIT_CMD_REQUIRED	0x02u
#define SCSI_ASCQ_SELF_TEST_IN_PROGRESS	0x09u
#define SCSI_ASCQ_STANDBY		0x0bu
#define SCSI_ASCQ_NOTIFY_REQUIRED	0x0fu
#define SCSI_ASCQ_ENABLE_SPINUP		0x11u

#define SCSI_INQUIRY_LEN		36u
/* Shortest standard INQUIRY response that carries its own length (bytes 0..4) */
#define SCSI_MIN_RESPONSE_LEN		5u
#define SCSI_PDT_DIRECT_ACCESS		0x00u
#define SCSI_PDT_RBC			0x0eu

#define ATA_IDENTIFY_SIZE		512u

/* ATA status register error bits (ERR | DF) */
#define ATA_STATUS_ERR_DF_MASK		0x21u

#define IO_TIMEOUT_MS			PM8011_BIOS_HOST_IO_TIMEOUT_MS
#define PROBE_TIMEOUT_MS		15000u

#define PHY_SCAN_MAX_WAIT_MS		15000u
#define PHY_SCAN_POLL_MS		100u
#define PHY_SCAN_SETTLE_MS		2000u
#define PHY_SCAN_EMPTY_WAIT_MS		2500u

#define EXP_SCAN_MAX_WAIT_MS		20000u
#define EXP_SCAN_POLL_MS		100u
#define EXP_SCAN_SETTLE_MS		3000u
#define EXP_SCAN_EMPTY_WAIT_MS		8000u

/* As long as the stock firmware waits: enough for several disks with staggered spin-up */
#define TUR_MAX_WAIT_MS			45000u
#define TUR_POLL_MS			500u
#define IO_RETRIES			3u
#define IO_RETRY_BUSY_MS		50u
#define IO_RETRY_UA_MS			10u

/* Every timeout costs PM8011_BIOS_FW_CMD_TIMEOUT_MS, so a dead transport must not cost one per target */
#define PROBE_MAX_CONSECUTIVE_TIMEOUTS	3u

#define TARGET_LIST_MAX_ENTRIES \
	((PM8011_BIOS_BOUNCE_SIZE - sizeof(struct pm8011_bios_target_list_hdr)) / \
	 sizeof(struct pm8011_bios_target_entry))

_Static_assert(TUR_MAX_WAIT_MS + TUR_POLL_MS <= UINT16_MAX, "the spin-up wait is counted in 16 bits");
_Static_assert(TARGET_LIST_MAX_ENTRIES <= 255u, "target counts are 8-bit");
_Static_assert(TARGET_LIST_MAX_ENTRIES >= PM8011_BIOS_MAX_PHYS,
	       "PHY_INFO targets must fit in the candidate table");

/* FNV-1a, 64 bits */
#define FNV64_OFFSET_BASIS		0xcbf29ce484222325ULL
#define FNV64_PRIME			0x00000100000001b3ULL

/* target_snapshot.state */
#define SAS_STATE_SKIP			0u
#define SAS_STATE_READY			1u
#define SAS_STATE_WAIT			2u
#define SAS_STATE_WAIT_STARTED		3u

struct target_snapshot {
	uint64_t sas_addr;
	uint16_t itct_handle;
	uint8_t protocol;
	uint8_t link_rate;
	uint8_t port_id;
	uint8_t expander_phy_id;
	uint8_t flags;
	uint8_t state;
};

_Static_assert(sizeof(struct target_snapshot) == 16, "the candidate table is on the stack");

/* Where a target is and how to address it */
struct target_ref {
	uint16_t itct_handle;
	uint8_t port_id;
	uint8_t expander_phy_id;
};

_Static_assert(TARGET_LIST_MAX_ENTRIES * sizeof(struct target_ref) <= ATA_IDENTIFY_SIZE &&
	       2u * ATA_IDENTIFY_SIZE <= PM8011_BIOS_BOUNCE_SIZE,
	       "pm8011_rematch_disks() keeps every target behind the IDENTIFY DEVICE data");
_Static_assert(PM8011_BIOS_MAX_DISKS <= 32u, "pm8011_rematch_disks() has one bit per disk");

/* How the wait for the targets of the controller has ended */
enum discovery {
	DISCOVERY_FAILED,	/* PHY_INFO or TARGET_LIST failed */
	DISCOVERY_UNSETTLED,	/* time ran out while a device could still appear */
	DISCOVERY_SETTLED,
};

/* What the result of an SSP command means for the caller */
enum ssp_outcome {
	SSP_GOOD,
	SSP_UNIT_ATTENTION,
	SSP_BUSY,
	SSP_NOT_READY,
	SSP_FAILED,
};

static uint16_t get_le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static PM8011_INIT uint32_t get_be32(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
	       ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static PM8011_INIT uint64_t get_be64(const uint8_t *p)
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

/*
 * A GPT protective MBR and a disk that only has a partition table carry the
 * signature too, but start with 00 (add [bx+si], al): the CPU would run through
 * zeros. FF is an erased sector. Boot code starts with a jump, CLI, XOR and so on.
 */
PM8011_INIT bool pm8011_mbr_is_bootable(const uint8_t sector[512])
{
	return sector[510] == 0x55u && sector[511] == 0xaau &&
	       sector[0] != 0x00u && sector[0] != 0xffu;
}

/* The capacity in IDENTIFY DEVICE data; *lba48 tells whether the 48-bit field holds it */
static uint64_t ata_sector_count(const uint8_t id[512], bool *lba48)
{
	uint16_t w83 = get_le16(id + 83u * 2u);
	uint64_t sectors = 0u;

	/* LBA48 supported when word 83 valid (bits 15:14 == 01) & bit 10 set */
	*lba48 = ((w83 & 0xc000u) == 0x4000u) && ((w83 & (1u << 10)) != 0u);
	/* Words 100..103 or 60..61 are one little-endian number, the byte order of x86 */
	if (*lba48)
		rom_memcpy(&sectors, id + 100u * 2u, 8u);
	else
		rom_memcpy(&sectors, id + 60u * 2u, 4u);
	return sectors;
}

static uint64_t fnv1a(uint64_t hash, uint8_t byte)
{
	return (hash ^ byte) * FNV64_PRIME;
}

uint64_t pm8011_sata_identity(const uint8_t id[512])
{
	uint64_t hash = FNV64_OFFSET_BASIS, sectors;
	bool blank = true, lba48;
	unsigned int i;

	/* Words 10..19: serial number. Some disks and bridges fill it with NUL or '0' */
	for (i = 10u * 2u; i < 20u * 2u; i++) {
		char c = sanitize_ascii(id[i]);

		if (c != ' ' && c != '0')
			blank = false;
		hash = fnv1a(hash, (uint8_t)c);
	}
	if (blank)
		return 0u;

	/* Words 27..46: model */
	for (i = 27u * 2u; i < 47u * 2u; i++)
		hash = fnv1a(hash, (uint8_t)sanitize_ascii(id[i]));

	sectors = ata_sector_count(id, &lba48);
	for (i = 0u; i < sizeof(sectors); i++) {
		hash = fnv1a(hash, (uint8_t)(sectors & 0xffu));
		sectors >>= 8;
	}
	return hash;
}

PM8011_INIT bool pm8011_parse_ata_identify(const uint8_t id[512],
					   struct pm8011_bios_disk *disk)
{
	uint16_t w0 = get_le16(id + 0u * 2u);
	uint16_t w49 = get_le16(id + 49u * 2u);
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

	sectors = ata_sector_count(id, &lba48);
	if (sectors == 0u || (sectors >> 48) != 0u)
		return false;

	/* Words 27..46: 40-char model string, big-endian within each 16-bit word */
	len = sizeof(disk->model) - 1u;
	for (i = 0; i < len; i++)
		disk->model[i] = sanitize_ascii(id[27u * 2u + (i ^ 1u)]);
	while (len > 0 && disk->model[len - 1u] == ' ')
		len--;
	disk->model[len] = '\0';

	disk->total_sectors = sectors;
	disk->sector_size = sector_size;
	if (lba48)
		disk->flags |= PM8011_BIOS_DISK_LBA48;
	else
		disk->flags &= (uint8_t)~PM8011_BIOS_DISK_LBA48;
	return true;
}

/*
 * Byte 0 holds the peripheral qualifier (bits 7:5) and the device type (4:0).
 * Qualifier 0 means the device is connected to this LUN, so the whole byte
 * equals the type of a direct-access (SBC) or reduced block (RBC) device.
 */
static PM8011_INIT bool inquiry_is_disk(const uint8_t inq[36])
{
	return inq[0] == SCSI_PDT_DIRECT_ACCESS || inq[0] == SCSI_PDT_RBC;
}

PM8011_INIT bool pm8011_parse_scsi_inquiry(const uint8_t inq[36],
					   struct pm8011_bios_disk *disk)
{
	unsigned int i, vlen = 8u, plen = 16u, pos = 0;

	if (!inquiry_is_disk(inq))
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

PM8011_INIT bool pm8011_parse_scsi_rc10(const uint8_t buf[8], uint32_t *last_lba,
					uint32_t *block_len)
{
	*last_lba = get_be32(buf);
	*block_len = get_be32(buf + 4);
	return (*block_len == 512u || *block_len == 4096u);
}

PM8011_INIT bool pm8011_parse_scsi_rc16(const uint8_t buf[32], uint64_t *last_lba,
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
	fis[4] = (uint8_t)(lba & 0xffu);
	fis[5] = (uint8_t)((lba >> 8) & 0xffu);
	fis[6] = (uint8_t)((lba >> 16) & 0xffu);
	fis[7] = 0x40u;		/* LBA mode */
	fis[12] = (uint8_t)(count & 0xffu);	/* in the 28-bit commands 256 encodes as 0 */

	if (lba48 || lba >= (1ULL << 28) || count > 256u) {
		fis[2] = is_write ? ATA_CMD_WRITE_DMA_EXT : ATA_CMD_READ_DMA_EXT;
		fis[8] = (uint8_t)((lba >> 24) & 0xffu);
		fis[9] = (uint8_t)((lba >> 32) & 0xffu);
		fis[10] = (uint8_t)((lba >> 40) & 0xffu);
		fis[13] = (uint8_t)((count >> 8) & 0xffu);
	} else {
		fis[2] = is_write ? ATA_CMD_WRITE_DMA : ATA_CMD_READ_DMA;
		fis[7] |= (uint8_t)((lba >> 24) & 0x0fu);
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

/* Sends a query to the controller itself; up to len bytes of the answer go to st->bounce */
static PM8011_NOINLINE int exec_query(struct pm8011_bios_state *st, uint16_t opcode,
				      uint32_t len, struct pm8011_bios_cqe *cqe)
{
	struct pm8011_bios_sqe sqe;

	rom_memzero(&sqe, sizeof(sqe));
	sqe.opcode = opcode;
	sqe.flags = PM8011_BIOS_SQE_DIR_FROM_DEV;
	sqe.data_len = len;
	sqe.sgl_addr = bounce_phys(st);
	return pm8011_submit_sync(st, &sqe, cqe, PROBE_TIMEOUT_MS);
}

static PM8011_NOINLINE int exec_phy_info(struct pm8011_bios_state *st)
{
	struct pm8011_bios_cqe cqe;
	int sc = exec_query(st, PM8011_BIOS_OP_PHY_INFO,
			    (uint32_t)(PM8011_BIOS_MAX_PHYS * sizeof(struct pm8011_bios_phy_entry)),
			    &cqe);

	if (sc == (int)PM8011_BIOS_SC_OK && cqe.residual != 0u)
		return (int)PM8011_BIOS_SC_DMA_ERROR;
	return sc;
}

static int exec_target_list(struct pm8011_bios_state *st,
			    struct pm8011_bios_target_list_hdr *hdr_out)
{
	struct pm8011_bios_cqe cqe;
	uint32_t transferred, needed;
	int sc = exec_query(st, PM8011_BIOS_OP_TARGET_LIST, PM8011_BIOS_BOUNCE_SIZE, &cqe);

	if (sc != (int)PM8011_BIOS_SC_OK)
		return sc;
	if (cqe.residual > PM8011_BIOS_BOUNCE_SIZE)
		return (int)PM8011_BIOS_SC_DMA_ERROR;

	transferred = PM8011_BIOS_BOUNCE_SIZE - cqe.residual;
	if (transferred < sizeof(*hdr_out))
		return (int)PM8011_BIOS_SC_DMA_ERROR;

	rom_memcpy(hdr_out, st->bounce, sizeof(*hdr_out));
	if (hdr_out->count > TARGET_LIST_MAX_ENTRIES)
		return (int)PM8011_BIOS_SC_DMA_ERROR;

	needed = (uint32_t)sizeof(*hdr_out) +
		 (uint32_t)hdr_out->count * (uint32_t)sizeof(struct pm8011_bios_target_entry);
	if (transferred < needed)
		return (int)PM8011_BIOS_SC_DMA_ERROR;

	return sc;
}

/*
 * The firmware had no room for the command, or a recovery of the link has ended it:
 * the same command may succeed a little later. SC_LINK_DOWN is not one of these: the
 * handle is stale, and a returned device gets another one.
 */
static bool sc_is_transient(int sc)
{
	return sc == (int)PM8011_BIOS_SC_BUSY || sc == (int)PM8011_BIOS_SC_ABORTED;
}

static PM8011_NOINLINE int exec_stp(struct pm8011_bios_state *st, uint16_t handle,
				    const uint8_t fis[20], uint8_t stp_proto,
				    uint16_t dir, uint32_t data_len, uint16_t timeout_ms)
{
	struct pm8011_bios_sqe sqe;
	struct pm8011_bios_cqe cqe;
	struct pm8011_bios_stp_cmd *stp = (struct pm8011_bios_stp_cmd *)sqe.cmd;
	unsigned int attempt;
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

	for (attempt = 0u;; attempt++) {
		sc = pm8011_submit_sync(st, &sqe, &cqe, timeout_ms);
		if (!sc_is_transient(sc) || attempt >= IO_RETRIES)
			break;
		pm8011_delay_ms(IO_RETRY_BUSY_MS);
	}
	if (sc == (int)PM8011_BIOS_SC_OK) {
		if ((cqe.detail & ATA_STATUS_ERR_DF_MASK) != 0u)
			return (int)PM8011_BIOS_SC_DEVICE_ERROR;
		if (cqe.residual != 0u)
			return (int)PM8011_BIOS_SC_DMA_ERROR;
	}
	return sc;
}

/* Reads the 512 bytes of IDENTIFY DEVICE data into st->bounce */
static PM8011_NOINLINE int exec_identify(struct pm8011_bios_state *st, uint16_t handle)
{
	uint8_t fis[PM8011_BIOS_FIS_SIZE];

	rom_memzero(fis, sizeof(fis));
	fis[0] = PM8011_BIOS_FIS_REG_H2D;
	fis[1] = 0x80u;		/* Command bit */
	fis[2] = ATA_CMD_IDENTIFY_DEVICE;
	return exec_stp(st, handle, fis, PM8011_BIOS_STP_PIO, PM8011_BIOS_SQE_DIR_FROM_DEV,
			ATA_IDENTIFY_SIZE, PROBE_TIMEOUT_MS);
}

static PM8011_NOINLINE int exec_ssp(struct pm8011_bios_state *st, uint16_t handle,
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
	if (cdb_len > PM8011_BIOS_MAX_CDB)
		return (int)PM8011_BIOS_SC_INVALID;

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
		if (allow_residual && data_len >= SCSI_MIN_RESPONSE_LEN &&
		    cqe.residual > data_len - SCSI_MIN_RESPONSE_LEN)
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

static enum ssp_outcome classify_ssp(int sc, uint8_t scsi_status,
				     const struct pm8011_scsi_sense *sense)
{
	if (sc == (int)PM8011_BIOS_SC_OK)
		return SSP_GOOD;
	if (sc_is_transient(sc))
		return SSP_BUSY;
	if (sc != (int)PM8011_BIOS_SC_DEVICE_ERROR)
		return SSP_FAILED;
	if (scsi_status == SCSI_STATUS_BUSY ||
	    scsi_status == SCSI_STATUS_TASK_SET_FULL)
		return SSP_BUSY;
	if (scsi_status != SCSI_STATUS_CHECK_CONDITION || !sense->valid)
		return SSP_FAILED;
	if (sense->key == SCSI_SENSE_UNIT_ATTENTION)
		return SSP_UNIT_ATTENTION;
	if (sense->key == SCSI_SENSE_NOT_READY)
		return SSP_NOT_READY;
	return SSP_FAILED;
}

/* Of the NOT READY answers only 02/04/01 (becoming ready) goes away without a command */
static bool ssp_is_worth_retrying(enum ssp_outcome outcome,
				  const struct pm8011_scsi_sense *sense)
{
	return outcome == SSP_UNIT_ATTENTION || outcome == SSP_BUSY ||
	       (outcome == SSP_NOT_READY && sense->asc == SCSI_ASC_NOT_READY &&
		sense->ascq == SCSI_ASCQ_BECOMING_READY);
}

/* out_outcome, when not NULL, receives the outcome of the last attempt */
static int exec_ssp_retry(struct pm8011_bios_state *st, uint16_t handle,
			  const uint8_t *cdb, uint8_t cdb_len, uint16_t dir,
			  uint32_t data_len, uint16_t timeout_ms,
			  bool allow_residual, enum ssp_outcome *out_outcome)
{
	unsigned int attempt;

	for (attempt = 0u;; attempt++) {
		uint8_t scsi_status = 0u;
		struct pm8011_scsi_sense sense;
		enum ssp_outcome outcome;
		int sc;

		sc = exec_ssp(st, handle, cdb, cdb_len, dir, data_len,
			      timeout_ms, allow_residual, &scsi_status, &sense);
		outcome = classify_ssp(sc, scsi_status, &sense);
		if (out_outcome)
			*out_outcome = outcome;
		if (!ssp_is_worth_retrying(outcome, &sense) || attempt >= IO_RETRIES)
			return sc;
		pm8011_delay_ms(outcome == SSP_UNIT_ATTENTION ? IO_RETRY_UA_MS
							      : IO_RETRY_BUSY_MS);
	}
}

/* Reads the standard INQUIRY data into st->bounce, zeroed first for short transfers */
static PM8011_INIT int exec_inquiry(struct pm8011_bios_state *st, uint16_t handle,
				    enum ssp_outcome *out_outcome)
{
	uint8_t cdb[16];

	rom_memzero(st->bounce, SCSI_INQUIRY_LEN);
	rom_memzero(cdb, sizeof(cdb));
	cdb[0] = SCSI_OP_INQUIRY;
	cdb[4] = SCSI_INQUIRY_LEN;
	return exec_ssp_retry(st, handle, cdb, 6u, PM8011_BIOS_SQE_DIR_FROM_DEV,
			      SCSI_INQUIRY_LEN, PROBE_TIMEOUT_MS, true, out_outcome);
}

/* Any answer other than a timeout shows that the transport works */
static void record_probe_sc(uint8_t *timeouts, int sc)
{
	*timeouts = (uint8_t)(sc == (int)PM8011_BIOS_SC_TIMEOUT ? *timeouts + 1u : 0u);
}

static bool probe_must_stop(const struct pm8011_bios_state *st, uint8_t timeouts)
{
	return st->faulted != 0u || timeouts >= PROBE_MAX_CONSECUTIVE_TIMEOUTS;
}

/* Lets the next phase try the targets that a stopped one kept, up to the first timeout */
static PM8011_INIT void rearm_probe(uint8_t *timeouts)
{
	if (*timeouts >= PROBE_MAX_CONSECUTIVE_TIMEOUTS)
		*timeouts = PROBE_MAX_CONSECUTIVE_TIMEOUTS - 1u;
}

static PM8011_INIT void fill_disk_target_meta(struct pm8011_bios_disk *disk,
					      const struct target_snapshot *tgt,
					      uint8_t protocol)
{
	disk->itct_handle = tgt->itct_handle;
	disk->port_id = tgt->port_id;
	disk->expander_phy_id = tgt->expander_phy_id;
	disk->protocol = protocol;
	disk->link_rate = tgt->link_rate;
	disk->flags |= PM8011_BIOS_DISK_PRESENT;
	if ((tgt->flags & PM8011_BIOS_TARGET_BEHIND_EXPANDER) != 0u)
		disk->flags |= PM8011_BIOS_DISK_BEHIND_EXP;
}

/* Returns PM8011_BIOS_SC_OK for a usable disk, PM8011_BIOS_SC_INVALID for an unusable answer */
static PM8011_INIT PM8011_NOINLINE int probe_sata_disk(struct pm8011_bios_state *st,
						       const struct target_snapshot *tgt,
						       struct pm8011_bios_disk *disk)
{
	int sc = exec_identify(st, tgt->itct_handle);

	if (sc != (int)PM8011_BIOS_SC_OK) {
		st->diag_last_err = (uint8_t)sc;
		return sc;
	}

	if (!pm8011_parse_ata_identify(st->bounce, disk))
		return (int)PM8011_BIOS_SC_INVALID;

	disk->identity = pm8011_sata_identity(st->bounce);
	fill_disk_target_meta(disk, tgt, PM8011_BIOS_PROTO_SATA);
	return sc;
}

/* out_sc receives the status of the last command sent, TUR or START STOP UNIT */
static PM8011_INIT uint8_t step_sas_tur(struct pm8011_bios_state *st, uint16_t handle,
					uint8_t cur_state, int *out_sc)
{
	uint8_t cdb[16];
	uint8_t scsi_status = 0u;
	struct pm8011_scsi_sense sense;
	enum ssp_outcome outcome;
	int sc;

	rom_memzero(cdb, sizeof(cdb));
	cdb[0] = SCSI_OP_TUR;
	sc = exec_ssp(st, handle, cdb, 6u, PM8011_BIOS_SQE_DIR_NONE, 0u,
		      PROBE_TIMEOUT_MS, false, &scsi_status, &sense);
	*out_sc = sc;
	outcome = classify_ssp(sc, scsi_status, &sense);
	if (outcome == SSP_GOOD)
		return SAS_STATE_READY;
	if (outcome == SSP_UNIT_ATTENTION || outcome == SSP_BUSY)
		return cur_state;

	if (outcome == SSP_NOT_READY && sense.asc == SCSI_ASC_NOT_READY) {
		if (sense.ascq == SCSI_ASCQ_INIT_CMD_REQUIRED ||
		    sense.ascq == SCSI_ASCQ_STANDBY ||
		    sense.ascq == SCSI_ASCQ_NOTIFY_REQUIRED ||
		    sense.ascq == SCSI_ASCQ_ENABLE_SPINUP) {
			if (cur_state != SAS_STATE_WAIT_STARTED) {
				/* Non-blocking spin-up: START STOP UNIT IMMED=1, START=1 */
				rom_memzero(cdb, sizeof(cdb));
				cdb[0] = SCSI_OP_START_STOP_UNIT;
				cdb[1] = 0x01u; /* IMMED=1 */
				cdb[4] = 0x01u; /* START=1 */
				sc = exec_ssp(st, handle, cdb, 6u,
					      PM8011_BIOS_SQE_DIR_NONE, 0u,
					      PROBE_TIMEOUT_MS, false, NULL, NULL);
				*out_sc = sc;
				/* Other failures show up in the next TUR */
				if (sc == (int)PM8011_BIOS_SC_TIMEOUT)
					st->diag_last_err = (uint8_t)sc;
			}
			return SAS_STATE_WAIT_STARTED;
		}
		if (sense.ascq == SCSI_ASCQ_CAUSE_NOT_REPORTABLE ||
		    sense.ascq == SCSI_ASCQ_BECOMING_READY ||
		    sense.ascq == SCSI_ASCQ_SELF_TEST_IN_PROGRESS)
			return cur_state;
	}

	st->diag_last_err = (uint8_t)sc;
	return SAS_STATE_SKIP;
}

static PM8011_INIT bool sas_state_is_waiting(uint8_t state)
{
	return state == SAS_STATE_WAIT || state == SAS_STATE_WAIT_STARTED;
}

/*
 * Bring every waiting target to READY or SKIP. The first round sends one TUR to
 * each of them, with IMMED=1 START STOP UNIT where the disk asks for it, so all
 * disks spin up at once; later rounds poll the rest under one shared 45 s budget.
 * Too many timeouts in a row end it early: READY targets stay READY.
 */
static PM8011_INIT PM8011_NOINLINE void
spin_up_sas_targets_parallel(struct pm8011_bios_state *st, struct target_snapshot *targets,
			     uint8_t target_count, uint8_t *consecutive_timeouts)
{
	uint16_t waited_ms = 0u;

	for (;;) {
		uint8_t i, pending = 0u;

		for (i = 0u; i < target_count; i++) {
			struct target_snapshot *t = &targets[i];
			int sc;

			if (!sas_state_is_waiting(t->state))
				continue;
			if (probe_must_stop(st, *consecutive_timeouts))
				return;
			t->state = step_sas_tur(st, t->itct_handle, t->state, &sc);
			record_probe_sc(consecutive_timeouts, sc);
			if (sas_state_is_waiting(t->state))
				pending++;
		}
		if (pending == 0u || probe_must_stop(st, *consecutive_timeouts))
			return;
		if (waited_ms >= TUR_MAX_WAIT_MS) {
			/* Waiting is not an error until the budget runs out */
			st->diag_last_err = PM8011_BIOS_SC_DEVICE_ERROR;
			return;
		}
		pm8011_delay_ms(TUR_POLL_MS);
		waited_ms = (uint16_t)(waited_ms + TUR_POLL_MS);
	}
}

/*
 * INQUIRY works on a stopped disk, so it tells disks from enclosures before any
 * TUR or START STOP UNIT. A target that is not ready to answer stays a candidate.
 */
static PM8011_INIT uint8_t inquire_sas_target(struct pm8011_bios_state *st, uint16_t handle,
					      uint8_t *consecutive_timeouts)
{
	enum ssp_outcome outcome;
	int sc = exec_inquiry(st, handle, &outcome);

	record_probe_sc(consecutive_timeouts, sc);
	if (outcome == SSP_GOOD)
		return inquiry_is_disk(st->bounce) ? SAS_STATE_WAIT : SAS_STATE_SKIP;
	if (outcome == SSP_FAILED) {
		st->diag_last_err = (uint8_t)sc;
		return SAS_STATE_SKIP;
	}
	return SAS_STATE_WAIT;
}

/*
 * Compact targets[] in place to the first PM8011_BIOS_MAX_DISKS possible disks
 * and return their number, so enclosures take no disk slots. SATA targets get no
 * command here and leave *consecutive_timeouts alone.
 */
static PM8011_INIT PM8011_NOINLINE uint8_t
select_disk_targets(struct pm8011_bios_state *st, struct target_snapshot *targets,
		    uint8_t target_count, uint8_t *consecutive_timeouts)
{
	uint8_t i, kept = 0u;

	for (i = 0u; i < target_count && kept < PM8011_BIOS_MAX_DISKS; i++) {
		uint8_t state = SAS_STATE_SKIP;

		if (probe_must_stop(st, *consecutive_timeouts))
			break;
		if (targets[i].protocol == PM8011_BIOS_PROTO_SATA) {
			if ((st->capabilities & PM8011_BIOS_CAP_SAS_STP) != 0u)
				state = SAS_STATE_READY;
		} else if ((st->capabilities & PM8011_BIOS_CAP_SAS_SSP) != 0u) {
			state = inquire_sas_target(st, targets[i].itct_handle,
						   consecutive_timeouts);
		}
		if (state == SAS_STATE_SKIP)
			continue;
		targets[kept] = targets[i];
		targets[kept].state = state;
		kept++;
	}
	return kept;
}

/* Returns the same codes as probe_sata_disk() */
static PM8011_INIT PM8011_NOINLINE int probe_sas_disk(struct pm8011_bios_state *st,
						      const struct target_snapshot *tgt,
						      struct pm8011_bios_disk *disk)
{
	uint8_t cdb[16];
	uint32_t last_lba32 = 0, blk_len = 0;
	uint64_t last_lba64 = 0;
	int sc;

	/* Repeated for the model string: a disk that was not ready had none to give earlier */
	sc = exec_inquiry(st, tgt->itct_handle, NULL);
	if (sc != (int)PM8011_BIOS_SC_OK) {
		st->diag_last_err = (uint8_t)sc;
		return sc;
	}
	if (!pm8011_parse_scsi_inquiry(st->bounce, disk))
		return (int)PM8011_BIOS_SC_INVALID;

	/* READ CAPACITY(10) */
	rom_memzero(cdb, sizeof(cdb));
	cdb[0] = SCSI_OP_READ_CAPACITY_10;
	sc = exec_ssp_retry(st, tgt->itct_handle, cdb, 10u,
			    PM8011_BIOS_SQE_DIR_FROM_DEV, 8u,
			    PROBE_TIMEOUT_MS, false, NULL);
	if (sc != (int)PM8011_BIOS_SC_OK) {
		st->diag_last_err = (uint8_t)sc;
		return sc;
	}
	if (!pm8011_parse_scsi_rc10(st->bounce, &last_lba32, &blk_len))
		return (int)PM8011_BIOS_SC_INVALID;

	if (last_lba32 == 0xffffffffu) {
		/* Disk >= 2 TiB: fallback to READ CAPACITY(16) */
		rom_memzero(cdb, sizeof(cdb));
		cdb[0] = SCSI_OP_SERVICE_ACTION_IN_16;
		cdb[1] = SCSI_SA_READ_CAPACITY_16;
		cdb[13] = 32u;
		sc = exec_ssp_retry(st, tgt->itct_handle, cdb, 16u,
				    PM8011_BIOS_SQE_DIR_FROM_DEV, 32u,
				    PROBE_TIMEOUT_MS, false, NULL);
		if (sc != (int)PM8011_BIOS_SC_OK) {
			st->diag_last_err = (uint8_t)sc;
			return sc;
		}
		if (!pm8011_parse_scsi_rc16(st->bounce, &last_lba64, &blk_len) ||
		    last_lba64 == 0xffffffffffffffffULL)
			return (int)PM8011_BIOS_SC_INVALID;
		disk->total_sectors = last_lba64 + 1ULL;
	} else {
		disk->total_sectors = (uint64_t)last_lba32 + 1ULL;
	}

	disk->sector_size = blk_len;
	disk->flags |= PM8011_BIOS_DISK_LBA48;
	disk->identity = tgt->sas_addr;
	fill_disk_target_meta(disk, tgt, PM8011_BIOS_PROTO_SAS_SSP);
	return sc;
}

/*
 * A device may still appear on this PHY: the link is up without a handle, or the
 * receiver is being adapted, which also happens while the link is not up yet. An
 * empty PHY has no signal to adapt to, so an empty HBA does not wait for it.
 */
static bool phy_is_transitional(const struct pm8011_bios_phy_entry *entry)
{
	return (entry->flags & PM8011_BIOS_PHY_DFE_ACTIVE) != 0u ||
	       (entry->link_state == PM8011_BIOS_LINK_UP &&
		entry->itct_handle == PM8011_BIOS_NO_HANDLE);
}

static unsigned int inspect_phy_info(const struct pm8011_bios_state *st,
				     uint8_t *out_phys_up)
{
	const struct pm8011_bios_phy_entry *entries =
		(const struct pm8011_bios_phy_entry *)st->bounce;
	unsigned int i, trans = 0u;
	uint8_t phys_up = 0u;

	for (i = 0u; i < PM8011_BIOS_MAX_PHYS; i++) {
		if (entries[i].link_state == PM8011_BIOS_LINK_UP)
			phys_up++;
		if (phy_is_transitional(&entries[i]))
			trans++;
	}
	*out_phys_up = phys_up;
	return trans;
}

/* Handles below PM8011_BIOS_MAX_PHYS name PHYs, not targets */
static bool is_disk_target(uint16_t handle, uint8_t protocol)
{
	return handle != PM8011_BIOS_NO_HANDLE && handle >= PM8011_BIOS_MAX_PHYS &&
	       (protocol == PM8011_BIOS_PROTO_SATA ||
		protocol == PM8011_BIOS_PROTO_SAS_SSP);
}

/* Waits for the disks on the PHYs and leaves the last PHY_INFO answer in st->bounce */
static PM8011_NOINLINE enum discovery wait_phy_info(struct pm8011_bios_state *st)
{
	const struct pm8011_bios_phy_entry *entries =
		(const struct pm8011_bios_phy_entry *)st->bounce;
	unsigned int ready_count = 0u, trans_count = 0u, i;
	uint16_t elapsed_ms = 0u, last_discovery_ms = 0u;
	uint8_t prev_ready_mask = 0u;
	bool had_ready = false;

	for (;;) {
		uint8_t ready_mask = 0u, phys_up = 0u, exp_count = 0u;
		int sc;

		sc = exec_phy_info(st);
		if (sc != (int)PM8011_BIOS_SC_OK) {
			st->diag_last_err = (uint8_t)sc;
			return DISCOVERY_FAILED;
		}

		ready_count = 0u;
		trans_count = 0u;
		for (i = 0u; i < PM8011_BIOS_MAX_PHYS; i++) {
			if (phy_is_transitional(&entries[i]))
				trans_count++;
			if (entries[i].link_state != PM8011_BIOS_LINK_UP)
				continue;
			phys_up++;
			if (entries[i].protocol == PM8011_BIOS_PROTO_SAS_EXPANDER)
				exp_count++;
			if (entries[i].itct_handle != PM8011_BIOS_NO_HANDLE &&
			    entries[i].itct_handle >= PM8011_BIOS_MAX_PHYS) {
				ready_count++;
				ready_mask |= (uint8_t)(1u << i);
			}
		}
		st->diag_phys_up = phys_up;
		st->diag_exp_count = exp_count;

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

	return trans_count == 0u ? DISCOVERY_SETTLED : DISCOVERY_UNSETTLED;
}

/* The bounce buffer is 64-byte aligned, so the entries behind the header are aligned too */
static const struct pm8011_bios_target_entry *
target_list_entries(const struct pm8011_bios_state *st)
{
	return (const struct pm8011_bios_target_entry *)
		(st->bounce + sizeof(struct pm8011_bios_target_list_hdr));
}

/*
 * The same for controllers with expanders: leaves the last TARGET_LIST answer in
 * st->bounce and the number of its entries, at most TARGET_LIST_MAX_ENTRIES, in *count.
 */
static PM8011_NOINLINE enum discovery wait_target_list(struct pm8011_bios_state *st,
						       uint16_t *count)
{
	const struct pm8011_bios_target_entry *entries = target_list_entries(st);
	struct pm8011_bios_target_list_hdr hdr;
	uint16_t elapsed_ms = 0u, last_change_ms = 0u;
	uint32_t prev_gen = 0u;
	uint16_t prev_disks = 0u, prev_exps = 0u;
	bool seen_any = false, busy;
	uint16_t i;

	for (;;) {
		unsigned int trans_count = 0u;
		uint16_t disk_targets = 0u, exp_count = 0u;
		uint8_t phys_up = 0u;
		int sc;

		sc = exec_phy_info(st);
		if (sc == (int)PM8011_BIOS_SC_OK) {
			trans_count = inspect_phy_info(st, &phys_up);
			st->diag_phys_up = phys_up;
		} else {
			st->diag_last_err = (uint8_t)sc;
			if (st->faulted != 0u)
				return DISCOVERY_FAILED;
		}

		sc = exec_target_list(st, &hdr);
		if (sc != (int)PM8011_BIOS_SC_OK) {
			st->diag_last_err = (uint8_t)sc;
			return DISCOVERY_FAILED;
		}

		busy = trans_count != 0u ||
		       (hdr.flags & PM8011_BIOS_TL_DISCOVERY_IN_PROGRESS) != 0u;
		for (i = 0u; i < hdr.count; i++) {
			if (entries[i].protocol == PM8011_BIOS_PROTO_SAS_EXPANDER)
				exp_count++;
			else if (is_disk_target(entries[i].itct_handle, entries[i].protocol))
				disk_targets++;
		}
		st->diag_exp_count = exp_count > 255u ? 255u : (uint8_t)exp_count;

		if (!seen_any || hdr.generation != prev_gen ||
		    disk_targets != prev_disks || exp_count != prev_exps) {
			prev_gen = hdr.generation;
			prev_disks = disk_targets;
			prev_exps = exp_count;
			last_change_ms = elapsed_ms;
			seen_any = true;
		}

		if (!busy) {
			if (disk_targets > 0u) {
				if ((uint16_t)(elapsed_ms - last_change_ms) >=
				    EXP_SCAN_SETTLE_MS)
					break;
			} else if (exp_count == 0u &&
				   elapsed_ms >= EXP_SCAN_EMPTY_WAIT_MS) {
				/* 0 targets and no expanders/activity: fast boot */
				break;
			}
		}

		if (elapsed_ms >= EXP_SCAN_MAX_WAIT_MS)
			break;

		pm8011_delay_ms(EXP_SCAN_POLL_MS);
		elapsed_ms = (uint16_t)(elapsed_ms + EXP_SCAN_POLL_MS);
	}

	/* TARGET_LIST has no paging: what exceeds the bounce buffer can only be reported */
	if (hdr.total_targets > hdr.count)
		st->diag_hidden_targets = (uint16_t)(hdr.total_targets - hdr.count);

	/* exec_target_list() bounds hdr.count by TARGET_LIST_MAX_ENTRIES */
	*count = hdr.count;
	return busy ? DISCOVERY_UNSETTLED : DISCOVERY_SETTLED;
}

/* Waits for the disks to appear; read_target() then reads *count entries of the answer */
static enum discovery wait_for_targets(struct pm8011_bios_state *st, uint16_t *count)
{
	if ((st->capabilities & PM8011_BIOS_CAP_EXPANDER) != 0u)
		return wait_target_list(st, count);
	*count = PM8011_BIOS_MAX_PHYS;
	return wait_phy_info(st);
}

/*
 * Copies one entry of the answer that wait_for_targets() has left in st->bounce.
 * Returns false when it is not a disk; *t is undefined then.
 */
static PM8011_NOINLINE bool read_target(const struct pm8011_bios_state *st, uint16_t index,
					struct target_snapshot *t)
{
	t->state = SAS_STATE_SKIP;
	if ((st->capabilities & PM8011_BIOS_CAP_EXPANDER) != 0u) {
		const struct pm8011_bios_target_entry *ent = target_list_entries(st) + index;

		t->sas_addr = ent->sas_addr;
		t->itct_handle = ent->itct_handle;
		t->protocol = ent->protocol;
		t->link_rate = ent->link_rate;
		t->port_id = ent->port_id;
		t->expander_phy_id = ent->expander_phy_id;
		t->flags = ent->flags;
	} else {
		const struct pm8011_bios_phy_entry *ent =
			(const struct pm8011_bios_phy_entry *)st->bounce + index;

		if (ent->link_state != PM8011_BIOS_LINK_UP)
			return false;
		t->sas_addr = ent->attached_sas_addr;
		t->itct_handle = ent->itct_handle;
		t->protocol = ent->protocol;
		t->link_rate = ent->link_rate;
		t->port_id = 0u;
		t->expander_phy_id = ent->phy_id;
		t->flags = 0u;
	}
	return is_disk_target(t->itct_handle, t->protocol);
}

/* Returns the number of disks and enclosures stored in targets[] */
static PM8011_INIT uint8_t discover_targets(struct pm8011_bios_state *st,
					    struct target_snapshot targets[TARGET_LIST_MAX_ENTRIES])
{
	uint16_t count = 0u, i;
	uint8_t target_count = 0u;

	if (wait_for_targets(st, &count) == DISCOVERY_FAILED)
		return 0u;
	for (i = 0u; i < count; i++) {
		if (read_target(st, i, &targets[target_count]))
			target_count++;
	}
	return target_count;
}

/*
 * Read LBA 0 of every disk, mark those with boot code and move them in front of the
 * others: the BIOS boots from the first drive of a controller only. Both groups
 * keep their order. A disk whose LBA 0 cannot be read stays in the list, unmarked;
 * a faulted controller or too many timeouts in a row end the reading early.
 */
static PM8011_INIT PM8011_NOINLINE void move_bootable_first(struct pm8011_bios_state *st, uint8_t count)
{
	uint8_t i, j, bootable = 0u, timeouts = 0u;

	for (i = 0u; i < count && !probe_must_stop(st, timeouts); i++) {
		struct pm8011_bios_disk disk;
		uint8_t rc = pm8011_disk_rw_bounce(st, &st->disks[i], false, 0u, 1u);

		timeouts = (uint8_t)(rc == INT13_ERR_TIMEOUT ? timeouts + 1u : 0u);
		if (rc != INT13_OK || !pm8011_mbr_is_bootable(st->bounce))
			continue;

		disk = st->disks[i];
		disk.flags |= PM8011_BIOS_DISK_BOOTABLE;
		for (j = i; j > bootable; j--)
			st->disks[j] = st->disks[j - 1u];
		st->disks[bootable++] = disk;
	}
}

PM8011_INIT PM8011_NOINLINE uint8_t pm8011_scan_disks(struct pm8011_bios_state *st, bool did_reset)
{
	/*
	 * ~2 KiB of the 5 KiB private stack; no INT 10h output runs below this frame.
	 * Inlined by LTO it would stay on the stack while the caller prints the banner.
	 */
	struct target_snapshot targets[TARGET_LIST_MAX_ENTRIES];
	uint8_t target_count, i, found = 0u;
	uint8_t consecutive_timeouts = 0u;

	(void)did_reset;

	target_count = discover_targets(st, targets);
	st->diag_raw_targets = target_count;

	target_count = select_disk_targets(st, targets, target_count, &consecutive_timeouts);
	rearm_probe(&consecutive_timeouts);
	spin_up_sas_targets_parallel(st, targets, target_count, &consecutive_timeouts);
	rearm_probe(&consecutive_timeouts);

	/* select_disk_targets() bounds target_count by PM8011_BIOS_MAX_DISKS */
	for (i = 0u; i < target_count; i++) {
		struct pm8011_bios_disk *disk = &st->disks[found];
		int sc;

		if (probe_must_stop(st, consecutive_timeouts))
			break;
		if (targets[i].state != SAS_STATE_READY)
			continue;
		rom_memzero(disk, sizeof(*disk));
		if (targets[i].protocol == PM8011_BIOS_PROTO_SATA)
			sc = probe_sata_disk(st, &targets[i], disk);
		else
			sc = probe_sas_disk(st, &targets[i], disk);
		record_probe_sc(&consecutive_timeouts, sc);
		if (sc == (int)PM8011_BIOS_SC_OK)
			found++;
	}

	move_bootable_first(st, found);
	return found;
}

/* -------------------------------------------------------------------------
 * Disks after a controller reset (runtime code)
 * ------------------------------------------------------------------------- */

static bool is_same_place(const struct pm8011_bios_disk *disk, const struct target_ref *ref)
{
	return disk->port_id == ref->port_id && disk->expander_phy_id == ref->expander_phy_id;
}

/* Whether a SATA disk that can be recognized was at this place: others need no IDENTIFY DEVICE */
static bool is_known_sata_place(const struct pm8011_bios_state *st, const struct target_ref *ref)
{
	uint8_t i;

	for (i = 0u; i < st->num_drives; i++) {
		const struct pm8011_bios_disk *disk = &st->disks[i];

		if (disk->protocol == PM8011_BIOS_PROTO_SATA && disk->identity != 0u &&
		    is_same_place(disk, ref))
			return true;
	}
	return false;
}

/*
 * Gives the handle of a target to every disk that it certainly is, and returns them as
 * a bit mask. A wrong match would send writes to a foreign disk, so a SATA disk must
 * also be at its old place, and a disk without an identity never matches.
 */
static PM8011_NOINLINE uint32_t match_disks(struct pm8011_bios_state *st,
					    const struct target_ref *ref, uint8_t protocol,
					    uint64_t identity)
{
	uint32_t matched = 0u;
	uint8_t i;

	if (identity == 0u)
		return 0u;
	for (i = 0u; i < st->num_drives; i++) {
		struct pm8011_bios_disk *disk = &st->disks[i];

		if (disk->protocol != protocol || disk->identity != identity ||
		    (protocol == PM8011_BIOS_PROTO_SATA && !is_same_place(disk, ref)))
			continue;
		disk->itct_handle = ref->itct_handle;
		matched |= 1u << i;
	}
	return matched;
}

PM8011_NOINLINE bool pm8011_rematch_disks(struct pm8011_bios_state *st)
{
	/*
	 * IDENTIFY DEVICE data overwrites the first 512 bytes of the target list, so the SATA
	 * targets are packed at the start of the bounce buffer, which never overtakes the
	 * entry being read, and then moved behind these 512 bytes.
	 */
	struct target_ref *packed = (struct target_ref *)st->bounce;
	const struct target_ref *sata =
		(const struct target_ref *)(st->bounce + ATA_IDENTIFY_SIZE);
	uint8_t sata_count = 0u, timeouts = 0u;
	uint16_t count = 0u, i;
	uint32_t found = 0u;
	enum discovery discovery = wait_for_targets(st, &count);

	if (discovery == DISCOVERY_FAILED)
		return false;

	for (i = 0u; i < count; i++) {
		struct target_snapshot t;
		struct target_ref ref;

		if (!read_target(st, i, &t))
			continue;
		ref.itct_handle = t.itct_handle;
		ref.port_id = t.port_id;
		ref.expander_phy_id = t.expander_phy_id;
		if (t.protocol == PM8011_BIOS_PROTO_SAS_SSP)
			found |= match_disks(st, &ref, t.protocol, t.sas_addr);
		else if (is_known_sata_place(st, &ref))
			packed[sata_count++] = ref;
	}
	rom_memcpy(st->bounce + ATA_IDENTIFY_SIZE, packed, sata_count * sizeof(*packed));

	for (i = 0u; i < sata_count && !probe_must_stop(st, timeouts); i++) {
		int sc = exec_identify(st, sata[i].itct_handle);

		record_probe_sc(&timeouts, sc);
		if (sc == (int)PM8011_BIOS_SC_OK)
			found |= match_disks(st, &sata[i], PM8011_BIOS_PROTO_SATA,
					     pm8011_sata_identity(st->bounce));
	}
	if (probe_must_stop(st, timeouts))
		return false;

	/* A disk may still appear while the links are not settled: it is not lost yet */
	for (i = 0u; i < st->num_drives && discovery == DISCOVERY_UNSETTLED; i++) {
		if ((found & (1u << i)) == 0u && st->disks[i].identity != 0u &&
		    (st->disks[i].flags & PM8011_BIOS_DISK_PRESENT) != 0u)
			return false;
	}

	/* The drive numbers stay as they are: a lost disk only stops answering */
	for (i = 0u; i < st->num_drives; i++) {
		if ((found & (1u << i)) != 0u)
			st->disks[i].flags |= PM8011_BIOS_DISK_PRESENT;
		else
			st->disks[i].flags &= (uint8_t)~PM8011_BIOS_DISK_PRESENT;
	}
	return true;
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

		pm8011_build_ata_rw_fis(fis, is_write,
					(disk->flags & PM8011_BIOS_DISK_LBA48) != 0u,
					lba, count);
		sc = exec_stp(st, disk->itct_handle, fis, PM8011_BIOS_STP_DMA,
			      dir, bytes, IO_TIMEOUT_MS);
	} else if (disk->protocol == PM8011_BIOS_PROTO_SAS_SSP) {
		uint8_t cdb[16];
		uint8_t cdb_len = 0;

		pm8011_build_scsi_rw_cdb(cdb, &cdb_len, is_write, lba, count);
		sc = exec_ssp_retry(st, disk->itct_handle, cdb, cdb_len,
				    dir, bytes, IO_TIMEOUT_MS, false, NULL);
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
