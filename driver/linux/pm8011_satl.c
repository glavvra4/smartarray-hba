// SPDX-License-Identifier: GPL-2.0-only
/* SCSI to ATA translation. The interface is described in pm8011_satl.h. */
#ifdef __KERNEL__
#include <linux/compiler.h>
#include <linux/string.h>
#else
#include <string.h>

/* The test has one thread. */
#define WRITE_ONCE(var, value)		((var) = (value))
#endif

#include "pm8011_satl.h"

/* SCSI operation codes: SPC-4, SBC-3, SAT-3 */
enum {
	SCSI_TEST_UNIT_READY		= 0x00,
	SCSI_REQUEST_SENSE		= 0x03,
	SCSI_READ_6			= 0x08,
	SCSI_WRITE_6			= 0x0a,
	SCSI_INQUIRY			= 0x12,
	SCSI_MODE_SELECT_6		= 0x15,
	SCSI_MODE_SENSE_6		= 0x1a,
	SCSI_START_STOP_UNIT		= 0x1b,
	SCSI_READ_CAPACITY_10		= 0x25,
	SCSI_READ_10			= 0x28,
	SCSI_WRITE_10			= 0x2a,
	SCSI_VERIFY_10			= 0x2f,
	SCSI_SYNCHRONIZE_CACHE_10	= 0x35,
	SCSI_UNMAP			= 0x42,
	SCSI_MODE_SELECT_10		= 0x55,
	SCSI_MODE_SENSE_10		= 0x5a,
	SCSI_ATA_PASS_THROUGH_16	= 0x85,
	SCSI_READ_16			= 0x88,
	SCSI_WRITE_16			= 0x8a,
	SCSI_VERIFY_16			= 0x8f,
	SCSI_SYNCHRONIZE_CACHE_16	= 0x91,
	SCSI_SERVICE_ACTION_IN_16	= 0x9e,
	SCSI_REPORT_LUNS		= 0xa0,
	SCSI_ATA_PASS_THROUGH_12	= 0xa1,
	SCSI_READ_12			= 0xa8,
	SCSI_WRITE_12			= 0xaa,
};

#define SCSI_SA_READ_CAPACITY_16	0x10

#define SCSI_GOOD			0x00
#define SCSI_CHECK_CONDITION		0x02

enum {
	KEY_NO_SENSE			= 0x0,
	KEY_RECOVERED_ERROR		= 0x1,
	KEY_NOT_READY			= 0x2,
	KEY_MEDIUM_ERROR		= 0x3,
	KEY_HARDWARE_ERROR		= 0x4,
	KEY_ILLEGAL_REQUEST		= 0x5,
	KEY_UNIT_ATTENTION		= 0x6,
	KEY_ABORTED_COMMAND		= 0xb,
};

/* The additional sense code in the high byte, its qualifier in the low one */
enum {
	ASC_NONE			= 0x0000,
	ASC_ATA_REGISTERS_AVAILABLE	= 0x001d,
	ASC_UNRECOVERED_READ_ERROR	= 0x1100,
	ASC_READ_REALLOCATE_FAILED	= 0x1104,
	ASC_NO_ADDRESS_MARK		= 0x1300,
	ASC_INVALID_OPCODE		= 0x2000,
	ASC_LBA_OUT_OF_RANGE		= 0x2100,
	ASC_INVALID_FIELD_IN_CDB	= 0x2400,
	ASC_INVALID_FIELD_IN_PARAM_LIST	= 0x2600,
	ASC_MEDIUM_MAY_HAVE_CHANGED	= 0x2800,
	ASC_SAVING_NOT_SUPPORTED	= 0x3900,
	ASC_MEDIUM_NOT_PRESENT		= 0x3a00,
	ASC_INTERNAL_TARGET_FAILURE	= 0x4400,
	ASC_ICRC_ERROR			= 0x4703,
	ASC_OPERATOR_MEDIUM_REMOVAL	= 0x5a01,
};

/* ATA commands: ACS-3 */
enum {
	ATA_DATA_SET_MANAGEMENT		= 0x06,
	ATA_READ_DMA_EXT		= 0x25,
	ATA_WRITE_DMA_EXT		= 0x35,
	ATA_WRITE_DMA_FUA_EXT		= 0x3d,
	ATA_READ_VERIFY			= 0x40,
	ATA_READ_VERIFY_EXT		= 0x42,
	ATA_READ_FPDMA_QUEUED		= 0x60,
	ATA_WRITE_FPDMA_QUEUED		= 0x61,
	ATA_STANDBY_IMMEDIATE		= 0xe0,
	ATA_CHECK_POWER_MODE		= 0xe5,
	ATA_FLUSH_CACHE			= 0xe7,
	ATA_FLUSH_CACHE_EXT		= 0xea,
	ATA_IDENTIFY_DEVICE		= 0xec,
	ATA_SET_FEATURES		= 0xef,
};

/* FEATURES of SET FEATURES and of DATA SET MANAGEMENT */
#define ATA_FEATURE_WRITE_CACHE_ON	0x02
#define ATA_FEATURE_WRITE_CACHE_OFF	0x82
#define ATA_DSM_TRIM			0x01

/* The bytes of IDENTIFY DEVICE that change with the cache: the bit of word 85, and word 255 with the sum of all bytes */
#define ATA_IDENT_ENABLED_BYTE		(85 * 2)
#define ATA_IDENT_WRITE_CACHE		0x20
#define ATA_IDENT_SUM_MARK_BYTE		(255 * 2)
#define ATA_IDENT_SUM_BYTE		(255 * 2 + 1)
#define ATA_IDENT_SUM_MARK		0xa5

/* A physical sector of 2^12 logical ones is 2 MiB already; no disk has more */
#define MAX_PHYS_SECTOR_SHIFT		12

/* An entry of DATA SET MANAGEMENT: the LBA in 48 bits, the number of sectors in the 16 above them */
#define ATA_DSM_ENTRY_SIZE		8
#define ATA_DSM_ENTRIES			(PM8011_SATL_DSM_SIZE / ATA_DSM_ENTRY_SIZE)
#define ATA_DSM_ENTRY_SECTORS		65535u

/* The bytes of a Register FIS; FEATURES of H2D and the status of D2H share their places */
enum {
	FIS_TYPE			= 0,
	FIS_FLAGS			= 1,
	FIS_COMMAND			= 2,
	FIS_STATUS			= 2,
	FIS_FEATURES			= 3,
	FIS_ERROR			= 3,
	FIS_LBA_0			= 4,
	FIS_LBA_8			= 5,
	FIS_LBA_16			= 6,
	FIS_DEVICE			= 7,
	FIS_LBA_24			= 8,
	FIS_LBA_32			= 9,
	FIS_LBA_40			= 10,
	FIS_FEATURES_EXP		= 11,
	FIS_COUNT			= 12,
	FIS_COUNT_EXP			= 13,
};

#define FIS_FLAG_COMMAND		0x80
#define FIS_DEVICE_LBA			0x40
#define FIS_DEVICE_FUA			0x80
/* The bit that chose the second disk of a parallel cable */
#define FIS_DEVICE_DEV1			0x10

#define ATA_STATUS_ERR			0x01
#define ATA_STATUS_DF			0x20

/* The bits of the error register. Bit 7 is BBK of old disks as well, bit 1 is EOM as well. */
#define ATA_ERROR_AMNF			0x01
#define ATA_ERROR_NM			0x02
#define ATA_ERROR_ABRT			0x04
#define ATA_ERROR_MCR			0x08
#define ATA_ERROR_IDNF			0x10
#define ATA_ERROR_MC			0x20
#define ATA_ERROR_UNC			0x40
#define ATA_ERROR_ICRC			0x80
#define ATA_ERROR_BBK			0x80

/* The length of one command of 48-bit LBA, in sectors; the register holds 0 for it */
#define ATA_MAX_SECTORS			65536

/* The protocols of ATA PASS-THROUGH the driver carries out: SAT-3, table 107 */
enum {
	PASS_NON_DATA			= 3,
	PASS_PIO_IN			= 4,
	PASS_PIO_OUT			= 5,
	PASS_DMA			= 6,
	PASS_UDMA_IN			= 10,
	PASS_UDMA_OUT			= 11,
};

/* The parameter list of UNMAP: the header, then the descriptors */
#define UNMAP_HEADER_SIZE		8
#define UNMAP_DESC_SIZE			16

#define MODE_PAGE_CACHING		0x08
#define MODE_PAGE_CACHING_SIZE		20
#define MODE_CACHING_WCE		0x04
#define MODE_PAGE_CONTROL		0x0a
#define MODE_PAGE_CONTROL_SIZE		12
#define MODE_PAGE_EXCEPTIONS		0x1c
#define MODE_PAGE_EXCEPTIONS_SIZE	12
#define MODE_PAGE_ALL			0x3f
#define MODE_BLOCK_DESC_SIZE		8
#define MODE_DPOFUA			0x10

#define INQUIRY_SIZE			96

static u16 get_be16_at(const u8 *p)
{
	return (u16)(p[0] << 8 | p[1]);
}

static u32 get_be32_at(const u8 *p)
{
	return (u32)get_be16_at(p) << 16 | get_be16_at(p + 2);
}

static u64 get_be64_at(const u8 *p)
{
	return (u64)get_be32_at(p) << 32 | get_be32_at(p + 4);
}

static void put_be16_at(u8 *p, u16 value)
{
	p[0] = value >> 8;
	p[1] = value & 0xff;
}

static void put_be32_at(u8 *p, u32 value)
{
	put_be16_at(p, value >> 16);
	put_be16_at(p + 2, value & 0xffff);
}

static void put_be64_at(u8 *p, u64 value)
{
	put_be32_at(p, value >> 32);
	put_be32_at(p + 4, value & 0xffffffff);
}

static void put_le64_at(u8 *p, u64 value)
{
	size_t i;

	for (i = 0; i < sizeof(value); i++)
		p[i] = (value >> (i * 8)) & 0xff;
}

static u32 min_len(u32 a, u32 b)
{
	return a < b ? a : b;
}

/* Copies a string and fills the rest of @len with spaces, as the fields of SCSI want it */
static void put_padded(u8 *dst, const char *src, size_t len)
{
	size_t i;

	for (i = 0; i < len && src[i]; i++)
		dst[i] = src[i];
	for (; i < len; i++)
		dst[i] = ' ';
}

static u16 ident_word(const u8 *data, unsigned int word)
{
	return (u16)(data[word * 2] | data[word * 2 + 1] << 8);
}

/* A word of feature bits is valid when its bits 15:14 are 01 */
static u16 ident_feature_word(const u8 *data, unsigned int word)
{
	u16 value = ident_word(data, word);

	return (value & 0xc000) == 0x4000 ? value : 0;
}

/* The first character of each word is in its high byte. @dst has @len + 1 bytes, @len is even. */
static void ident_string(char *dst, const u8 *data, unsigned int word, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++) {
		u8 c = data[word * 2 + (i ^ 1)];

		/* The string goes to logs and to the host: only what can be printed. */
		dst[i] = c >= 0x20 && c < 0x7f ? c : ' ';
	}
	while (len && dst[len - 1] == ' ')
		len--;
	dst[len] = '\0';
}

/* Reads words 106, 117, 118 and 209 */
static bool ident_sector_size(struct pm8011_ata_ident *ident, const u8 *data)
{
	u16 layout = ident_feature_word(data, 106);
	u16 alignment = ident_feature_word(data, 209);
	u32 size = 512;

	if (layout & (1u << 12)) {
		u32 words = ident_word(data, 117) | (u32)ident_word(data, 118) << 16;

		if (words > 2048)
			return false;
		size = words * 2;
	}
	if (size < 512 || size > 4096 || (size & (size - 1)))
		return false;
	ident->sector_size = size;

	if (layout & (1u << 13)) {
		u16 per_physical, offset;

		ident->phys_sector_shift = (u8)min_len(layout & 0xf, MAX_PHYS_SECTOR_SHIFT);
		per_physical = (u16)(1u << ident->phys_sector_shift);
		offset = (alignment & 0x3fff) % per_physical;
		ident->lowest_aligned_lba = (u16)((per_physical - offset) % per_physical);
	}
	return true;
}

bool pm8011_ata_ident_parse(struct pm8011_ata_ident *ident, const u8 data[PM8011_ATA_IDENT_SIZE])
{
	u16 supported = ident_word(data, 82);
	u16 supported_ext = ident_feature_word(data, 83);
	u16 supported_more = ident_feature_word(data, 84);
	u16 enabled = ident_word(data, 85);
	u16 default_word = ident_feature_word(data, 87);
	u16 sata = ident_word(data, 76);
	u16 additional = ident_word(data, 69);
	unsigned int i;

	memset(ident, 0, sizeof(*ident));
	memcpy(ident->raw, data, PM8011_ATA_IDENT_SIZE);

	/* Bit 15 of word 0 is of ATAPI, bits 9:8 of word 49 are LBA and DMA, bit 10 of word 83 is the 48-bit LBA. */
	if ((ident_word(data, 0) & 0x8000) || (ident_word(data, 49) & 0x0300) != 0x0300 ||
	    !(supported_ext & (1u << 10)))
		return false;
	if (!ident_sector_size(ident, data))
		return false;
	for (i = 4; i--;)
		ident->sectors = ident->sectors << 16 | ident_word(data, 100 + i);
	if (!ident->sectors || ident->sectors >> 48)
		return false;

	ident_string(ident->serial, data, 10, sizeof(ident->serial) - 1);
	ident_string(ident->fw_rev, data, 23, sizeof(ident->fw_rev) - 1);
	ident_string(ident->model, data, 27, sizeof(ident->model) - 1);

	ident->fua = supported_more & (1u << 6);
	ident->flush_ext = supported_ext & (1u << 13);
	ident->write_cache_supported = supported & (1u << 5);
	ident->smart_supported = supported & (1u << 0);
	/* Words 85 to 87 say what is on, and the marks of word 87 are of all three. */
	if (default_word) {
		ident->smart_enabled = enabled & (1u << 0);
		ident->write_cache = ident->write_cache_supported && (enabled & (1u << 5));
		if (default_word & (1u << 8))
			for (i = 0; i < 4; i++)
				ident->wwn = ident->wwn << 16 | ident_word(data, 108 + i);
	}

	ident->rotation_rate = ident_word(data, 217);
	ident->trim_supported = ident_word(data, 169) & (1u << 0);
	ident->max_dsm_blocks = ident_word(data, 105);
	if (!ident->max_dsm_blocks)
		ident->max_dsm_blocks = 1;
	ident->drat = additional & (1u << 14);
	ident->rzat = additional & (1u << 5);

	ident->queue_depth = 1;
	if (sata != 0xffff && (sata & (1u << 8))) {
		ident->ncq = true;
		ident->queue_depth = (ident_word(data, 75) & 0x1f) + 1;
	}
	return true;
}

void pm8011_ata_ident_disable_ncq(struct pm8011_ata_ident *ident)
{
	ident->ncq = false;
	ident->queue_depth = 1;
}

void pm8011_ata_ident_set_write_cache(struct pm8011_ata_ident *ident, bool on)
{
	u8 old = ident->raw[ATA_IDENT_ENABLED_BYTE];
	u8 enabled = on ? old | ATA_IDENT_WRITE_CACHE : old & (u8)~ATA_IDENT_WRITE_CACHE;

	WRITE_ONCE(ident->write_cache, on);
	WRITE_ONCE(ident->raw[ATA_IDENT_ENABLED_BYTE], enabled);
	/* The sum of all 512 bytes is 0 for a disk that has the mark. */
	if (ident->raw[ATA_IDENT_SUM_MARK_BYTE] == ATA_IDENT_SUM_MARK)
		WRITE_ONCE(ident->raw[ATA_IDENT_SUM_BYTE], (u8)(ident->raw[ATA_IDENT_SUM_BYTE] + old - enabled));
}

static void set_good(struct pm8011_satl_reply *reply)
{
	memset(reply, 0, sizeof(*reply));
	reply->status = SCSI_GOOD;
}

/* Sense data of the fixed format */
static void set_sense(struct pm8011_satl_reply *reply, u8 key, u16 asc)
{
	memset(reply, 0, sizeof(*reply));
	reply->status = SCSI_CHECK_CONDITION;
	reply->sense_len = 18;
	reply->sense[0] = 0x70;
	reply->sense[2] = key;
	reply->sense[7] = 18 - 8;
	put_be16_at(&reply->sense[12], asc);
}

/* Sense data of the descriptor format; the caller appends @desc_len bytes of descriptors at offset 8 */
static void set_descriptor_sense(struct pm8011_satl_reply *reply, u8 key, u16 asc, u8 desc_len)
{
	memset(reply, 0, sizeof(*reply));
	reply->status = SCSI_CHECK_CONDITION;
	reply->sense_len = 8 + desc_len;
	reply->sense[0] = 0x72;
	reply->sense[1] = key;
	put_be16_at(&reply->sense[2], asc);
	reply->sense[7] = desc_len;
}

static enum pm8011_satl_action refuse(struct pm8011_satl_reply *reply, u16 asc)
{
	set_sense(reply, KEY_ILLEGAL_REQUEST, asc);
	return PM8011_SATL_DONE;
}

/* The length a CDB must have for its operation code; 0 for a group without a fixed length */
static size_t cdb_size(u8 opcode)
{
	switch (opcode >> 5) {
	case 0:
		return 6;
	case 1:
	case 2:
		return 10;
	case 4:
		return 16;
	case 5:
		return 12;
	default:
		return 0;
	}
}

bool pm8011_satl_is_queueable(const struct pm8011_ata_ident *ident, u8 opcode)
{
	switch (opcode) {
	case SCSI_READ_6:
	case SCSI_WRITE_6:
	case SCSI_READ_10:
	case SCSI_WRITE_10:
	case SCSI_READ_12:
	case SCSI_WRITE_12:
	case SCSI_READ_16:
	case SCSI_WRITE_16:
		return ident->ncq;
	default:
		return false;
	}
}

bool pm8011_satl_has_param_list(u8 opcode)
{
	return opcode == SCSI_UNMAP || opcode == SCSI_MODE_SELECT_6 || opcode == SCSI_MODE_SELECT_10;
}

static void start_task(struct pm8011_satl_task *task, u8 command, u8 protocol)
{
	memset(task, 0, sizeof(*task));
	task->fis[FIS_TYPE] = PM8011_FIS_REG_H2D;
	task->fis[FIS_FLAGS] = FIS_FLAG_COMMAND;
	task->fis[FIS_COMMAND] = command;
	task->protocol = protocol;
	task->dir = PM8011_SATL_DIR_NONE;
}

static void set_lba(u8 *fis, u64 lba)
{
	fis[FIS_LBA_0] = lba & 0xff;
	fis[FIS_LBA_8] = (lba >> 8) & 0xff;
	fis[FIS_LBA_16] = (lba >> 16) & 0xff;
	fis[FIS_LBA_24] = (lba >> 24) & 0xff;
	fis[FIS_LBA_32] = (lba >> 32) & 0xff;
	fis[FIS_LBA_40] = (lba >> 40) & 0xff;
}

static u64 get_lba(const u8 *fis)
{
	return (u64)fis[FIS_LBA_40] << 40 | (u64)fis[FIS_LBA_32] << 32 | (u64)fis[FIS_LBA_24] << 24 |
	       (u64)fis[FIS_LBA_16] << 16 | (u64)fis[FIS_LBA_8] << 8 | fis[FIS_LBA_0];
}

static enum pm8011_satl_action finish_good(struct pm8011_satl_reply *reply)
{
	set_good(reply);
	return PM8011_SATL_DONE;
}

/* The sectors a CDB is about */
struct sector_range {
	u64 lba;
	u32 count;
};

/* Reads the range of READ, WRITE and VERIFY, whose place depends only on the length of the CDB */
static struct sector_range get_sector_range(const u8 *cdb)
{
	struct sector_range range;

	switch (cdb_size(cdb[0])) {
	case 6:
		range.lba = (u64)(cdb[1] & 0x1f) << 16 | get_be16_at(&cdb[2]);
		/* Only here 0 stands for the longest command. */
		range.count = cdb[4] ? cdb[4] : 256;
		break;
	case 10:
		range.lba = get_be32_at(&cdb[2]);
		range.count = get_be16_at(&cdb[7]);
		break;
	case 12:
		range.lba = get_be32_at(&cdb[2]);
		range.count = get_be32_at(&cdb[6]);
		break;
	default:
		range.lba = get_be64_at(&cdb[2]);
		range.count = get_be32_at(&cdb[10]);
		break;
	}
	return range;
}

static bool is_inside(const struct pm8011_ata_ident *ident, u64 lba, u32 count)
{
	/* Per SBC-3, valid LBAs are strictly below capacity (0 .. sectors - 1), even when count == 0. */
	return lba < ident->sectors && count <= ident->sectors - lba;
}

static enum pm8011_satl_action translate_rw(const struct pm8011_ata_ident *ident,
					    const struct pm8011_satl_request *req, struct pm8011_satl_task *task,
					    struct pm8011_satl_reply *reply)
{
	const u8 *cdb = req->cdb;
	bool write = cdb[0] == SCSI_WRITE_6 || cdb[0] == SCSI_WRITE_10 || cdb[0] == SCSI_WRITE_12 ||
		     cdb[0] == SCSI_WRITE_16;
	bool queued = ident->ncq && req->ncq_tag < PM8011_MAX_NCQ_TAGS;
	struct sector_range range = get_sector_range(cdb);
	/* The CDB of 6 bytes has a bit of the LBA there. */
	bool fua = cdb_size(cdb[0]) != 6 && (cdb[1] & 0x08);
	u32 count = range.count;
	u64 lba = range.lba;
	u8 command;

	/* Protection information, bits 7:5, is not of ATA. */
	if ((cdb[1] & 0xe0) || count > ATA_MAX_SECTORS)
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	if (!is_inside(ident, lba, count))
		return refuse(reply, ASC_LBA_OUT_OF_RANGE);
	if (!count)
		return finish_good(reply);

	if (queued) {
		command = write ? ATA_WRITE_FPDMA_QUEUED : ATA_READ_FPDMA_QUEUED;
	} else if (write && fua) {
		/* Without a queue, WRITE DMA FUA EXT requires FUA support; FUA on reads is ignored (per libata). */
		if (!ident->fua)
			return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
		command = ATA_WRITE_DMA_FUA_EXT;
	} else {
		command = write ? ATA_WRITE_DMA_EXT : ATA_READ_DMA_EXT;
	}

	start_task(task, command, queued ? PM8011_STP_NCQ : PM8011_STP_DMA);
	task->dir = write ? PM8011_SATL_DIR_TO_DEVICE : PM8011_SATL_DIR_FROM_DEVICE;
	/* At most 65536 sectors of 4096 bytes: no overflow. */
	task->data_len = count * ident->sector_size;
	set_lba(task->fis, lba);
	task->fis[FIS_DEVICE] = FIS_DEVICE_LBA;
	if (queued) {
		/* A queued command has the count in FEATURES and the tag in COUNT. */
		task->ncq_tag = req->ncq_tag;
		task->fis[FIS_FEATURES] = count & 0xff;
		task->fis[FIS_FEATURES_EXP] = (count >> 8) & 0xff;
		task->fis[FIS_COUNT] = (u8)(req->ncq_tag << 3);
		/* ACS-3: bit 7 of DEVICE is reserved on READ FPDMA QUEUED; set FUA only on WRITE FPDMA QUEUED. */
		if (write && fua && ident->fua)
			task->fis[FIS_DEVICE] |= FIS_DEVICE_FUA;
	} else {
		task->fis[FIS_COUNT] = count & 0xff;
		task->fis[FIS_COUNT_EXP] = (count >> 8) & 0xff;
	}
	return PM8011_SATL_SEND;
}

static enum pm8011_satl_action translate_verify(const struct pm8011_ata_ident *ident, const u8 *cdb,
						struct pm8011_satl_task *task, struct pm8011_satl_reply *reply)
{
	struct sector_range range = get_sector_range(cdb);

	/* Bits 2:1 ask for a comparison with the data of the host, which ATA does not have; bits 7:5 are protection. */
	if ((cdb[1] & 0xe6) || range.count > ATA_MAX_SECTORS)
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	if (!is_inside(ident, range.lba, range.count))
		return refuse(reply, ASC_LBA_OUT_OF_RANGE);
	if (!range.count)
		return finish_good(reply);

	start_task(task, ATA_READ_VERIFY_EXT, PM8011_STP_NON_DATA);
	set_lba(task->fis, range.lba);
	task->fis[FIS_DEVICE] = FIS_DEVICE_LBA;
	task->fis[FIS_COUNT] = range.count & 0xff;
	task->fis[FIS_COUNT_EXP] = (range.count >> 8) & 0xff;
	return PM8011_SATL_SEND;
}

/* Adds a range to the block of DATA SET MANAGEMENT. Returns false when it does not fit. */
static bool put_dsm_range(u8 *block, size_t *entries, u64 lba, u32 count)
{
	while (count) {
		u32 part = min_len(count, ATA_DSM_ENTRY_SECTORS);

		if (*entries == ATA_DSM_ENTRIES)
			return false;
		put_le64_at(&block[*entries * ATA_DSM_ENTRY_SIZE], lba | (u64)part << 48);
		(*entries)++;
		lba += part;
		count -= part;
	}
	return true;
}

static enum pm8011_satl_action translate_unmap(const struct pm8011_ata_ident *ident,
					       const struct pm8011_satl_request *req, struct pm8011_satl_task *task,
					       struct pm8011_satl_reply *reply)
{
	const u8 *param = req->param_data;
	u32 list_len = get_be16_at(&req->cdb[7]);
	u32 desc_len, offset;
	size_t entries = 0;

	if (!ident->trim_supported)
		return refuse(reply, ASC_INVALID_OPCODE);
	/* The bit ANCHOR: ATA has no such state of a sector. */
	if (req->cdb[1] & 0x01)
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	if (!list_len)
		return finish_good(reply);
	if (list_len < UNMAP_HEADER_SIZE || list_len > req->param_len)
		return refuse(reply, ASC_INVALID_FIELD_IN_PARAM_LIST);
	/* The first length counts what follows it, the second one the descriptors. */
	desc_len = get_be16_at(&param[2]);
	if (desc_len % UNMAP_DESC_SIZE || desc_len > list_len - UNMAP_HEADER_SIZE ||
	    desc_len > ATA_DSM_ENTRIES * UNMAP_DESC_SIZE || get_be16_at(&param[0]) + 2u < UNMAP_HEADER_SIZE + desc_len)
		return refuse(reply, ASC_INVALID_FIELD_IN_PARAM_LIST);

	memset(req->dsm_out, 0, PM8011_SATL_DSM_SIZE);
	for (offset = UNMAP_HEADER_SIZE; offset < UNMAP_HEADER_SIZE + desc_len; offset += UNMAP_DESC_SIZE) {
		u64 lba = get_be64_at(&param[offset]);
		u32 count = get_be32_at(&param[offset + 8]);

		if (!is_inside(ident, lba, count))
			return refuse(reply, ASC_LBA_OUT_OF_RANGE);
		if (!put_dsm_range(req->dsm_out, &entries, lba, count))
			return refuse(reply, ASC_INVALID_FIELD_IN_PARAM_LIST);
	}
	if (!entries)
		return finish_good(reply);

	start_task(task, ATA_DATA_SET_MANAGEMENT, PM8011_STP_DMA);
	task->dir = PM8011_SATL_DIR_TO_DEVICE;
	task->data_len = PM8011_SATL_DSM_SIZE;
	task->use_dsm_buf = true;
	task->fis[FIS_FEATURES] = ATA_DSM_TRIM;
	task->fis[FIS_DEVICE] = FIS_DEVICE_LBA;
	task->fis[FIS_COUNT] = 1;
	return PM8011_SATL_SEND;
}

/*
 * Writes a mode page to zeroed memory: its present values, or the mask of those that may change. Returns its length, 0
 * for a page the disk does not have.
 */
static u32 put_mode_page(const struct pm8011_ata_ident *ident, u8 page, bool changeable, u8 *p)
{
	u32 len;

	switch (page) {
	case MODE_PAGE_CACHING:
		len = MODE_PAGE_CACHING_SIZE;
		if (changeable ? ident->write_cache_supported : ident->write_cache)
			p[2] = MODE_CACHING_WCE;
		break;
	case MODE_PAGE_CONTROL:
		len = MODE_PAGE_CONTROL_SIZE;
		if (!changeable) {
			p[2] = 0x02;			/* GLTSD: the log parameters are not saved */
			put_be16_at(&p[8], 0xffff);	/* no limit for the time in the state busy */
		}
		break;
	case MODE_PAGE_EXCEPTIONS:
		len = MODE_PAGE_EXCEPTIONS_SIZE;
		if (!changeable)
			p[2] = 0x08;			/* DEXCPT: the disk reports nothing by itself */
		break;
	default:
		return 0;
	}
	p[0] = page;
	p[1] = (u8)(len - 2);
	return len;
}

/*
 * Checks a page of MODE SELECT: nothing but WCE may differ from the present values. Returns its length, 0 for a page
 * that is refused.
 */
static u32 check_mode_page(const struct pm8011_ata_ident *ident, const u8 *page, u32 left,
			   enum pm8011_satl_write_cache *write_cache)
{
	u8 current_page[MODE_PAGE_CACHING_SIZE] = { 0 };
	u8 code;
	u32 len, i;

	if (left < 2)
		return 0;
	code = page[0] & 0x3f;
	len = put_mode_page(ident, code, false, current_page);
	/* Bit 6 is of a subpage. Bit 7, PS, is reserved here: only MODE SENSE has it. */
	if (!len || len > left || (page[0] & 0xc0) || page[1] != current_page[1])
		return 0;
	for (i = 2; i < len; i++) {
		u8 difference = page[i] ^ current_page[i];

		if (code == MODE_PAGE_CACHING && i == 2 && ident->write_cache_supported)
			difference &= (u8)~MODE_CACHING_WCE;
		if (difference)
			return 0;
	}
	if (code == MODE_PAGE_CACHING && ident->write_cache_supported)
		*write_cache = page[2] & MODE_CACHING_WCE ? PM8011_SATL_WRITE_CACHE_ON : PM8011_SATL_WRITE_CACHE_OFF;
	return len;
}

static enum pm8011_satl_action translate_mode_select(const struct pm8011_ata_ident *ident,
						     const struct pm8011_satl_request *req,
						     struct pm8011_satl_task *task, struct pm8011_satl_reply *reply)
{
	enum pm8011_satl_write_cache write_cache = PM8011_SATL_WRITE_CACHE_KEEP;
	const u8 *cdb = req->cdb;
	const u8 *param = req->param_data;
	bool is_long = cdb[0] == SCSI_MODE_SELECT_10;
	u32 list_len = is_long ? get_be16_at(&cdb[7]) : cdb[4];
	u32 header_len = is_long ? 8 : 4;
	u32 block_desc_len, offset, page_len;

	/* The pages have the format of the standard, bit 4. Bit 1 reverts to the defaults, the others are reserved. */
	if ((cdb[1] & 0xee) || !(cdb[1] & 0x10))
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	/* Bit 0 saves the pages. */
	if (cdb[1] & 0x01)
		return refuse(reply, ASC_SAVING_NOT_SUPPORTED);
	if (!list_len)
		return finish_good(reply);
	if (list_len < header_len || list_len > req->param_len)
		return refuse(reply, ASC_INVALID_FIELD_IN_PARAM_LIST);

	block_desc_len = is_long ? get_be16_at(&param[6]) : param[3];
	if ((block_desc_len && block_desc_len != MODE_BLOCK_DESC_SIZE) || block_desc_len > list_len - header_len)
		return refuse(reply, ASC_INVALID_FIELD_IN_PARAM_LIST);
	if (block_desc_len) {
		u32 sector_size = get_be32_at(&param[header_len + 4]) & 0xffffff;

		if (sector_size && sector_size != ident->sector_size)
			return refuse(reply, ASC_INVALID_FIELD_IN_PARAM_LIST);
	}

	for (offset = header_len + block_desc_len; offset < list_len; offset += page_len) {
		page_len = check_mode_page(ident, &param[offset], list_len - offset, &write_cache);
		if (!page_len)
			return refuse(reply, ASC_INVALID_FIELD_IN_PARAM_LIST);
	}
	if (write_cache == PM8011_SATL_WRITE_CACHE_KEEP)
		return finish_good(reply);

	start_task(task, ATA_SET_FEATURES, PM8011_STP_NON_DATA);
	task->fis[FIS_FEATURES] = write_cache == PM8011_SATL_WRITE_CACHE_ON ? ATA_FEATURE_WRITE_CACHE_ON :
									     ATA_FEATURE_WRITE_CACHE_OFF;
	task->update_write_cache = write_cache;
	return PM8011_SATL_SEND;
}

static enum pm8011_satl_action translate_start_stop(const u8 *cdb, struct pm8011_satl_task *task,
						    struct pm8011_satl_reply *reply)
{
	/* Byte 1 bits 7:1 are reserved (bit 0 is IMMED); byte 4 bits 7:4 are power condition, bit 1 is LOEJ. */
	if ((cdb[1] & 0xfe) || (cdb[4] & 0xf2))
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	if (!(cdb[4] & 0x01)) {
		start_task(task, ATA_STANDBY_IMMEDIATE, PM8011_STP_NON_DATA);
		return PM8011_SATL_SEND;
	}
	/* ATA has no command to spin up; READ VERIFY SECTOR(S) EXT accesses LBA 0 to bring the medium online. */
	start_task(task, ATA_READ_VERIFY_EXT, PM8011_STP_NON_DATA);
	task->fis[FIS_DEVICE] = FIS_DEVICE_LBA;
	task->fis[FIS_COUNT] = 1;
	return PM8011_SATL_SEND;
}

static enum pm8011_satl_action translate_sync_cache(const struct pm8011_ata_ident *ident, const u8 *cdb,
						    struct pm8011_satl_task *task, struct pm8011_satl_reply *reply)
{
	struct sector_range range = get_sector_range(cdb);

	/* Bit 1 is IMMED; bits 7:2 and bit 0 are reserved or obsolete (SYNC_NV). */
	if (cdb[1] & 0xfd)
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	/* A count of 0 goes to the last sector. */
	if ((range.lba || range.count) && !is_inside(ident, range.lba, range.count))
		return refuse(reply, ASC_LBA_OUT_OF_RANGE);
	/* ATA flushes the whole cache, whatever the range. */
	start_task(task, ident->flush_ext ? ATA_FLUSH_CACHE_EXT : ATA_FLUSH_CACHE, PM8011_STP_NON_DATA);
	return PM8011_SATL_SEND;
}

/* The registers of ATA PASS-THROUGH(12) and (16) as a FIS of the task */
static void set_passthrough_fis(const u8 *cdb, struct pm8011_satl_task *task)
{
	u8 *fis = task->fis;

	if (cdb[0] == SCSI_ATA_PASS_THROUGH_12) {
		fis[FIS_FEATURES] = cdb[3];
		fis[FIS_COUNT] = cdb[4];
		fis[FIS_LBA_0] = cdb[5];
		fis[FIS_LBA_8] = cdb[6];
		fis[FIS_LBA_16] = cdb[7];
		fis[FIS_DEVICE] = cdb[8];
	} else {
		fis[FIS_FEATURES] = cdb[4];
		fis[FIS_COUNT] = cdb[6];
		fis[FIS_LBA_0] = cdb[8];
		fis[FIS_LBA_8] = cdb[10];
		fis[FIS_LBA_16] = cdb[12];
		fis[FIS_DEVICE] = cdb[13];
		if (task->extend) {
			fis[FIS_FEATURES_EXP] = cdb[3];
			fis[FIS_COUNT_EXP] = cdb[5];
			fis[FIS_LBA_24] = cdb[7];
			fis[FIS_LBA_32] = cdb[9];
			fis[FIS_LBA_40] = cdb[11];
		}
	}
	fis[FIS_DEVICE] &= (u8)~FIS_DEVICE_DEV1;
}

/* What the registers of ATA PASS-THROUGH do to the cache: hdparm and smartctl switch it past MODE SELECT */
static enum pm8011_satl_write_cache passthrough_write_cache(const u8 *fis)
{
	if (fis[FIS_COMMAND] != ATA_SET_FEATURES)
		return PM8011_SATL_WRITE_CACHE_KEEP;
	switch (fis[FIS_FEATURES]) {
	case ATA_FEATURE_WRITE_CACHE_ON:
		return PM8011_SATL_WRITE_CACHE_ON;
	case ATA_FEATURE_WRITE_CACHE_OFF:
		return PM8011_SATL_WRITE_CACHE_OFF;
	default:
		return PM8011_SATL_WRITE_CACHE_KEEP;
	}
}

/* The length of the data of ATA PASS-THROUGH by its byte 2; 0 when the CDB names none */
static u64 passthrough_len(const struct pm8011_ata_ident *ident, const struct pm8011_satl_request *req,
			   const struct pm8011_satl_task *task)
{
	const u8 *fis = task->fis;
	u8 how = req->cdb[2];
	u32 units;

	switch (how & 0x03) {
	case 1:
		units = fis[FIS_FEATURES] | (u32)fis[FIS_FEATURES_EXP] << 8;
		break;
	case 2:
		units = fis[FIS_COUNT] | (u32)fis[FIS_COUNT_EXP] << 8;
		/* In sector/block mode (BYTE_BLOCK=1), ATA COUNT=0 encodes 256 (28-bit) or 65536 (48-bit) sectors. */
		if (!units && (how & 0x04))
			units = task->extend ? ATA_MAX_SECTORS : 256;
		break;
	case 3:
		/* The length is that of the buffer. */
		return req->buf_len;
	default:
		return 0;
	}
	if (!(how & 0x04))
		return units;
	return (u64)units * (how & 0x10 ? ident->sector_size : 512);
}

static enum pm8011_satl_action translate_passthrough(const struct pm8011_ata_ident *ident,
						     const struct pm8011_satl_request *req,
						     struct pm8011_satl_task *task, struct pm8011_satl_reply *reply)
{
	const u8 *cdb = req->cdb;
	bool is_long = cdb[0] == SCSI_ATA_PASS_THROUGH_16;
	bool from_device = cdb[2] & 0x08;
	u8 protocol;
	u64 len;

	/* MULTIPLE_COUNT (bits 7:5 of byte 1): READ/WRITE MULTIPLE are not supported. */
	if (cdb[1] & 0xe0)
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);

	switch ((cdb[1] >> 1) & 0x0f) {
	case PASS_NON_DATA:
		protocol = PM8011_STP_NON_DATA;
		break;
	case PASS_PIO_IN:
		protocol = PM8011_STP_PIO;
		from_device = true;
		break;
	case PASS_PIO_OUT:
		protocol = PM8011_STP_PIO;
		from_device = false;
		break;
	case PASS_DMA:
		protocol = PM8011_STP_DMA;
		break;
	case PASS_UDMA_IN:
		protocol = PM8011_STP_DMA;
		from_device = true;
		break;
	case PASS_UDMA_OUT:
		protocol = PM8011_STP_DMA;
		from_device = false;
		break;
	default:
		/* Resets are for the error handling, and the tags of NCQ are given out by the driver. */
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	}

	start_task(task, is_long ? cdb[14] : cdb[9], protocol);
	task->passthrough = true;
	task->extend = is_long && (cdb[1] & 0x01);
	task->ck_cond = cdb[2] & 0x20;
	set_passthrough_fis(cdb, task);
	task->update_write_cache = passthrough_write_cache(task->fis);
	if (protocol == PM8011_STP_NON_DATA)
		return PM8011_SATL_SEND;

	len = passthrough_len(ident, req, task);
	if (!len || len > req->buf_len)
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	task->data_len = (u32)len;
	task->dir = from_device ? PM8011_SATL_DIR_FROM_DEVICE : PM8011_SATL_DIR_TO_DEVICE;
	return PM8011_SATL_SEND;
}

static enum pm8011_satl_action translate(const struct pm8011_ata_ident *ident, const struct pm8011_satl_request *req,
					 struct pm8011_satl_task *task, struct pm8011_satl_reply *reply)
{
	switch (req->cdb[0]) {
	case SCSI_INQUIRY:
	case SCSI_REQUEST_SENSE:
	case SCSI_MODE_SENSE_6:
	case SCSI_MODE_SENSE_10:
	case SCSI_READ_CAPACITY_10:
	case SCSI_SERVICE_ACTION_IN_16:
	case SCSI_REPORT_LUNS:
		return PM8011_SATL_EMULATE;
	case SCSI_READ_6:
	case SCSI_READ_10:
	case SCSI_READ_12:
	case SCSI_READ_16:
	case SCSI_WRITE_6:
	case SCSI_WRITE_10:
	case SCSI_WRITE_12:
	case SCSI_WRITE_16:
		return translate_rw(ident, req, task, reply);
	case SCSI_VERIFY_10:
	case SCSI_VERIFY_16:
		return translate_verify(ident, req->cdb, task, reply);
	case SCSI_UNMAP:
		return translate_unmap(ident, req, task, reply);
	case SCSI_MODE_SELECT_6:
	case SCSI_MODE_SELECT_10:
		return translate_mode_select(ident, req, task, reply);
	case SCSI_TEST_UNIT_READY:
		/* The disk answers in standby as well, and a disk that is gone does not. */
		start_task(task, ATA_CHECK_POWER_MODE, PM8011_STP_NON_DATA);
		return PM8011_SATL_SEND;
	case SCSI_SYNCHRONIZE_CACHE_10:
	case SCSI_SYNCHRONIZE_CACHE_16:
		return translate_sync_cache(ident, req->cdb, task, reply);
	case SCSI_START_STOP_UNIT:
		return translate_start_stop(req->cdb, task, reply);
	case SCSI_ATA_PASS_THROUGH_12:
	case SCSI_ATA_PASS_THROUGH_16:
		return translate_passthrough(ident, req, task, reply);
	default:
		return refuse(reply, ASC_INVALID_OPCODE);
	}
}

enum pm8011_satl_action pm8011_satl_translate_cdb(const struct pm8011_ata_ident *ident,
						  const struct pm8011_satl_request *req,
						  struct pm8011_satl_task *task, struct pm8011_satl_reply *reply)
{
	enum pm8011_satl_action action;

	if (!req->cdb_len)
		return refuse(reply, ASC_INVALID_OPCODE);
	if (req->cdb_len < cdb_size(req->cdb[0]))
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);

	action = translate(ident, req, task, reply);
	/* The disk must not move more than the buffer holds, nor the other way than it is mapped. */
	if (action == PM8011_SATL_SEND && task->data_len && !task->use_dsm_buf &&
	    (task->data_len > req->buf_len || task->dir != req->dir))
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	/* Every emulated command answers with data, which must not go to a buffer that the host has filled. */
	if (action == PM8011_SATL_EMULATE && req->buf_len && req->dir != PM8011_SATL_DIR_FROM_DEVICE)
		return refuse(reply, ASC_INVALID_FIELD_IN_CDB);
	return action;
}

static u32 emulate_standard_inquiry(const struct pm8011_ata_ident *ident, u8 *resp)
{
	char revision[9];

	/* A disk that may be removed says so in bit 7 of word 0. */
	resp[1] = ident->raw[0] & 0x80;
	resp[2] = 0x05;				/* SPC-3 */
	resp[3] = 0x02;				/* the format of the data */
	resp[4] = INQUIRY_SIZE - 5;
	resp[7] = 0x02;				/* CMDQUE */
	put_padded(&resp[8], "ATA", 8);
	put_padded(&resp[16], ident->model, 16);
	/* SAT: the last four characters of the revision, or the first four when the last ones are spaces */
	put_padded((u8 *)revision, ident->fw_rev, 8);
	memcpy(&resp[32], memcmp(&revision[4], "    ", 4) ? &revision[4] : revision, 4);
	put_be16_at(&resp[58], 0x0060);		/* SAM-3 */
	put_be16_at(&resp[60], 0x0320);		/* SBC-2 */
	put_be16_at(&resp[62], 0x0300);		/* SPC-3 */
	return INQUIRY_SIZE;
}

/* Whether a sector reads zeros after TRIM for certain */
static bool trim_reads_zeros(const struct pm8011_ata_ident *ident)
{
	return ident->trim_supported && ident->drat && ident->rzat;
}

/* Returns 0 for a page that is not in the list. */
static u32 emulate_vpd(const struct pm8011_ata_ident *ident, u8 page, u8 *resp)
{
	static const u8 pages[] = { 0x00, 0x80, 0x83, 0x89, 0xb0, 0xb1, 0xb2 };
	u32 len;

	resp[1] = page;
	switch (page) {
	case 0x00:
		memcpy(&resp[4], pages, sizeof(pages));
		len = 4 + sizeof(pages);
		break;
	case 0x80:
		put_padded(&resp[4], ident->serial, 20);
		len = 4 + 20;
		break;
	case 0x83:
		/* The identification by the T10 vendor in ASCII: the vendor, the model and the serial number */
		resp[4] = 0x02;
		resp[5] = 0x01;
		resp[7] = 8 + 40 + 20;
		put_padded(&resp[8], "ATA", 8);
		put_padded(&resp[16], ident->model, 40);
		put_padded(&resp[56], ident->serial, 20);
		len = 8 + 68;
		if (ident->wwn) {
			/* NAA in binary */
			resp[len] = 0x01;
			resp[len + 1] = 0x03;
			resp[len + 3] = 8;
			put_be64_at(&resp[len + 4], ident->wwn);
			len += 4 + 8;
		}
		break;
	case 0x89:
		put_padded(&resp[8], "PM8011", 8);
		put_padded(&resp[16], "PM8011-HBA SATL", 16);
		put_padded(&resp[32], "1.0", 4);
		/* The signature of an ATA disk: status 0x50, error, LBA and count 1 */
		resp[36 + FIS_TYPE] = PM8011_FIS_REG_D2H;
		resp[36 + FIS_STATUS] = 0x50;
		resp[36 + FIS_ERROR] = 0x01;
		resp[36 + FIS_LBA_0] = 0x01;
		resp[36 + FIS_COUNT] = 0x01;
		resp[56] = ATA_IDENTIFY_DEVICE;
		memcpy(&resp[60], ident->raw, PM8011_ATA_IDENT_SIZE);
		len = 60 + PM8011_ATA_IDENT_SIZE;
		break;
	case 0xb0:
		/*
		 * Block Limits: physical sector granularity, and 1 UNMAP block descriptor of up to 64 * 65535
		 * sectors (matching libata-scsi.c so sd never overflows 64 ATA DSM entries).
		 */
		put_be16_at(&resp[6], (u16)(1u << ident->phys_sector_shift));
		if (ident->trim_supported) {
			put_be32_at(&resp[20], ATA_DSM_ENTRIES * ATA_DSM_ENTRY_SECTORS);
			put_be32_at(&resp[24], 1);
			put_be32_at(&resp[28], 1);
		}
		len = 64;
		break;
	case 0xb1:
		/* Block Device Characteristics; the codes of the rate are those of ATA */
		put_be16_at(&resp[4], ident->rotation_rate);
		len = 64;
		break;
	case 0xb2:
		/* Logical Block Provisioning: LBPU and LBPRZ */
		if (ident->trim_supported)
			resp[5] = 0x80 | (trim_reads_zeros(ident) ? 0x04 : 0x00);
		len = 8;
		break;
	default:
		return 0;
	}
	put_be16_at(&resp[2], (u16)(len - 4));
	return len;
}

static u32 emulate_inquiry(const struct pm8011_ata_ident *ident, const u8 *cdb, u8 *resp,
			   struct pm8011_satl_reply *reply)
{
	bool vpd = cdb[1] & 0x01;
	u32 len = 0;

	/* Bit 1 asked for the data of commands in SPC-2, the bits above are reserved. */
	if (cdb[1] & 0xfe)
		len = 0;
	else if (vpd)
		len = emulate_vpd(ident, cdb[2], resp);
	else if (!cdb[2])
		len = emulate_standard_inquiry(ident, resp);
	if (!len) {
		refuse(reply, ASC_INVALID_FIELD_IN_CDB);
		return 0;
	}
	return min_len(len, get_be16_at(&cdb[3]));
}

static u32 emulate_request_sense(const u8 *cdb, u8 *resp)
{
	struct pm8011_satl_reply none;

	/* Each command returns its sense data itself, so there is none to report. */
	if (cdb[1] & 0x01)
		set_descriptor_sense(&none, KEY_NO_SENSE, ASC_NONE, 0);
	else
		set_sense(&none, KEY_NO_SENSE, ASC_NONE);
	memcpy(resp, none.sense, none.sense_len);
	return min_len(none.sense_len, cdb[4]);
}

static u32 emulate_read_capacity_10(const struct pm8011_ata_ident *ident, const u8 *cdb, u8 *resp,
				    struct pm8011_satl_reply *reply)
{
	u64 last = ident->sectors - 1;

	/* Reserved bits in byte 1 and 8 (other than PMI), or nonzero LBA when PMI=0, are invalid per SBC. */
	if (cdb[1] || (cdb[8] & ~0x01) || (!(cdb[8] & 0x01) && get_be32_at(&cdb[2]))) {
		refuse(reply, ASC_INVALID_FIELD_IN_CDB);
		return 0;
	}
	/* All ones send the host to READ CAPACITY(16). */
	put_be32_at(&resp[0], last > 0xffffffff ? 0xffffffff : (u32)last);
	put_be32_at(&resp[4], ident->sector_size);
	return 8;
}

static u32 emulate_read_capacity_16(const struct pm8011_ata_ident *ident, const u8 *cdb, u8 *resp,
				    struct pm8011_satl_reply *reply)
{
	/* Service action must be READ CAPACITY(16); reserved bits in byte 14 or nonzero LBA with PMI=0 are invalid. */
	if ((cdb[1] & 0x1f) != SCSI_SA_READ_CAPACITY_16 || (cdb[14] & ~0x01) ||
	    (!(cdb[14] & 0x01) && get_be64_at(&cdb[2]))) {
		refuse(reply, ASC_INVALID_FIELD_IN_CDB);
		return 0;
	}
	put_be64_at(&resp[0], ident->sectors - 1);
	put_be32_at(&resp[8], ident->sector_size);
	resp[13] = ident->phys_sector_shift;
	put_be16_at(&resp[14], ident->lowest_aligned_lba & 0x3fff);
	if (ident->trim_supported)
		resp[14] |= 0x80;			/* LBPME */
	if (trim_reads_zeros(ident))
		resp[14] |= 0x40;			/* LBPRZ */
	return min_len(32, get_be32_at(&cdb[10]));
}

static u32 emulate_report_luns(const u8 *cdb, u8 *resp, struct pm8011_satl_reply *reply)
{
	u32 len = 8;

	switch (cdb[2]) {
	case 0x00:
	case 0x02:
		/* The only logical unit is 0. */
		put_be32_at(&resp[0], 8);
		len += 8;
		break;
	case 0x01:
		/* There are no well known logical units. */
		break;
	default:
		refuse(reply, ASC_INVALID_FIELD_IN_CDB);
		return 0;
	}
	return min_len(len, get_be32_at(&cdb[6]));
}

static u32 emulate_mode_sense(const struct pm8011_ata_ident *ident, const u8 *cdb, u8 *resp,
			      struct pm8011_satl_reply *reply)
{
	static const u8 pages[] = { MODE_PAGE_CACHING, MODE_PAGE_CONTROL, MODE_PAGE_EXCEPTIONS };
	bool is_long = cdb[0] == SCSI_MODE_SENSE_10;
	u8 control = cdb[2] >> 6;
	u8 page = cdb[2] & 0x3f;
	u8 block_desc_len = cdb[1] & 0x08 ? 0 : MODE_BLOCK_DESC_SIZE;
	u8 dpofua = ident->ncq && ident->fua ? MODE_DPOFUA : 0;
	u32 len = is_long ? 8 : 4;
	bool is_known = false;
	size_t i;

	for (i = 0; i < sizeof(pages); i++)
		is_known |= page == MODE_PAGE_ALL || page == pages[i];
	if (!is_known || (cdb[3] && !(page == MODE_PAGE_ALL && cdb[3] == 0xff))) {
		refuse(reply, ASC_INVALID_FIELD_IN_CDB);
		return 0;
	}
	if (control == 3) {
		refuse(reply, ASC_SAVING_NOT_SUPPORTED);
		return 0;
	}

	if (block_desc_len) {
		put_be32_at(&resp[len], ident->sectors > 0xffffffff ? 0xffffffff : (u32)ident->sectors);
		/* The size takes three bytes, and the reserved one before them is the high one. */
		put_be32_at(&resp[len + 4], ident->sector_size);
		len += block_desc_len;
	}
	/* The control 1 asks for what may change, 0 and 2 for the present values and the default ones. */
	for (i = 0; i < sizeof(pages); i++)
		if (page == MODE_PAGE_ALL || page == pages[i])
			len += put_mode_page(ident, pages[i], control == 1, &resp[len]);

	if (is_long) {
		put_be16_at(&resp[0], (u16)(len - 2));
		resp[3] = dpofua;
		put_be16_at(&resp[6], block_desc_len);
		return min_len(len, get_be16_at(&cdb[7]));
	}
	resp[0] = (u8)(len - 1);
	resp[2] = dpofua;
	resp[3] = block_desc_len;
	return min_len(len, cdb[4]);
}

u32 pm8011_satl_emulate(const struct pm8011_ata_ident *ident, const struct pm8011_satl_request *req,
			u8 resp[PM8011_SATL_RESP_SIZE], struct pm8011_satl_reply *reply)
{
	const u8 *cdb = req->cdb;

	memset(resp, 0, PM8011_SATL_RESP_SIZE);
	set_good(reply);
	switch (cdb[0]) {
	case SCSI_INQUIRY:
		return emulate_inquiry(ident, cdb, resp, reply);
	case SCSI_REQUEST_SENSE:
		return emulate_request_sense(cdb, resp);
	case SCSI_MODE_SENSE_6:
	case SCSI_MODE_SENSE_10:
		return emulate_mode_sense(ident, cdb, resp, reply);
	case SCSI_READ_CAPACITY_10:
		return emulate_read_capacity_10(ident, cdb, resp, reply);
	case SCSI_SERVICE_ACTION_IN_16:
		return emulate_read_capacity_16(ident, cdb, resp, reply);
	case SCSI_REPORT_LUNS:
		return emulate_report_luns(cdb, resp, reply);
	default:
		refuse(reply, ASC_INVALID_OPCODE);
		return 0;
	}
}

/* The sense key and the code for the registers of a failed command: SAT-3, table 11 */
static void map_ata_error(u8 status, u8 error, u8 *key, u16 *asc)
{
	static const struct {
		u8 bits;
		u8 key;
		u16 asc;
	} map[] = {
		/* A disk may set ABRT along with the cause, and bit 7 is ICRC only together with ABRT. */
		{ ATA_ERROR_ICRC | ATA_ERROR_ABRT, KEY_ABORTED_COMMAND, ASC_ICRC_ERROR },
		{ ATA_ERROR_UNC, KEY_MEDIUM_ERROR, ASC_UNRECOVERED_READ_ERROR },
		{ ATA_ERROR_BBK, KEY_MEDIUM_ERROR, ASC_READ_REALLOCATE_FAILED },
		{ ATA_ERROR_IDNF, KEY_ILLEGAL_REQUEST, ASC_LBA_OUT_OF_RANGE },
		{ ATA_ERROR_NM, KEY_NOT_READY, ASC_MEDIUM_NOT_PRESENT },
		{ ATA_ERROR_MC, KEY_UNIT_ATTENTION, ASC_MEDIUM_MAY_HAVE_CHANGED },
		{ ATA_ERROR_MCR, KEY_UNIT_ATTENTION, ASC_OPERATOR_MEDIUM_REMOVAL },
		{ ATA_ERROR_AMNF, KEY_MEDIUM_ERROR, ASC_NO_ADDRESS_MARK },
	};
	size_t i;

	if (status & ATA_STATUS_DF) {
		*key = KEY_HARDWARE_ERROR;
		*asc = ASC_INTERNAL_TARGET_FAILURE;
		return;
	}
	for (i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
		if ((error & map[i].bits) == map[i].bits) {
			*key = map[i].key;
			*asc = map[i].asc;
			return;
		}
	}
	/* ABRT alone, or no cause at all */
	*key = KEY_ABORTED_COMMAND;
	*asc = ASC_NONE;
}

void pm8011_satl_make_fis(u8 fis[PM8011_FIS_SIZE], u8 status, u8 error)
{
	memset(fis, 0, PM8011_FIS_SIZE);
	fis[FIS_STATUS] = status;
	fis[FIS_ERROR] = error;
}

void pm8011_satl_ata_error_to_sense(const u8 fis[PM8011_FIS_SIZE], struct pm8011_satl_reply *reply)
{
	u64 lba = get_lba(fis);
	bool has_lba;
	u8 key;
	u16 asc;

	map_ata_error(fis[FIS_STATUS], fis[FIS_ERROR], &key, &asc);
	/* The LBA is that of the first bad sector, and only an error of the medium has one. */
	has_lba = fis[FIS_TYPE] == PM8011_FIS_REG_D2H && key == KEY_MEDIUM_ERROR;
	if (has_lba && lba > 0xffffffff) {
		/* The fixed format has 32 bits for the LBA. */
		set_descriptor_sense(reply, key, asc, 12);
		reply->sense[8] = 0x00;		/* the descriptor Information */
		reply->sense[9] = 0x0a;
		reply->sense[10] = 0x80;	/* VALID */
		put_be64_at(&reply->sense[12], lba);
		return;
	}
	set_sense(reply, key, asc);
	if (has_lba) {
		reply->sense[0] |= 0x80;	/* VALID */
		put_be32_at(&reply->sense[3], (u32)lba);
	}
}

/* Sense data with the descriptor ATA Status Return: SAT-3, 12.2.2.6 */
static void set_ata_return_sense(const struct pm8011_satl_task *task, const u8 *fis, u8 key, u16 asc,
				 struct pm8011_satl_reply *reply)
{
	u8 *desc = &reply->sense[8];

	set_descriptor_sense(reply, key, asc, 14);
	desc[0] = 0x09;
	desc[1] = 0x0c;
	desc[2] = task->extend ? 0x01 : 0x00;
	desc[3] = fis[FIS_ERROR];
	desc[5] = fis[FIS_COUNT];
	desc[7] = fis[FIS_LBA_0];
	desc[9] = fis[FIS_LBA_8];
	desc[11] = fis[FIS_LBA_16];
	desc[12] = fis[FIS_DEVICE];
	desc[13] = fis[FIS_STATUS];
	if (task->extend) {
		desc[4] = fis[FIS_COUNT_EXP];
		desc[6] = fis[FIS_LBA_24];
		desc[8] = fis[FIS_LBA_32];
		desc[10] = fis[FIS_LBA_40];
	}
}

void pm8011_satl_complete(const struct pm8011_satl_task *task, const u8 fis[PM8011_FIS_SIZE],
			  struct pm8011_satl_reply *reply)
{
	bool failed = fis[FIS_STATUS] & (ATA_STATUS_ERR | ATA_STATUS_DF);
	u8 key;
	u16 asc;

	if (failed && task->passthrough) {
		map_ata_error(fis[FIS_STATUS], fis[FIS_ERROR], &key, &asc);
		set_ata_return_sense(task, fis, key, asc, reply);
	} else if (failed) {
		pm8011_satl_ata_error_to_sense(fis, reply);
	} else if (task->ck_cond) {
		set_ata_return_sense(task, fis, KEY_RECOVERED_ERROR, ASC_ATA_REGISTERS_AVAILABLE, reply);
	} else {
		set_good(reply);
	}
}
