/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SCSI to ATA translation for the SATA disks of a PM8011-HBA controller, after the standard SAT.
 *
 * The library does no input or output and allocates nothing: it turns a CDB into a FIS or into an answer, and the FIS
 * of the disk into sense data. It also builds in userspace, for tests/test_satl.c. Every function may be called in any
 * context.
 */
#ifndef PM8011_SATL_H
#define PM8011_SATL_H

#include "pm8011_proto.h"

#define PM8011_ATA_IDENT_SIZE		512

/* pm8011_satl_request.ncq_tag of a command without a tag */
#define PM8011_SATL_NO_TAG		0xff

/* The longest answer of pm8011_satl_emulate(): the VPD page ATA Information */
#define PM8011_SATL_RESP_SIZE		572
/* The longest sense data: 22 bytes with the ATA registers */
#define PM8011_SATL_SENSE_SIZE		32
/* The block of LBA ranges of ATA DATA SET MANAGEMENT */
#define PM8011_SATL_DSM_SIZE		512
/* The longest parameter list the translation accepts: that of UNMAP with 64 descriptors */
#define PM8011_SATL_PARAM_SIZE		1032

/* What the driver has to know from IDENTIFY DEVICE; the strings end with NUL and have no trailing spaces */
struct pm8011_ata_ident {
	u8 raw[PM8011_ATA_IDENT_SIZE];
	char model[41];
	char serial[21];
	char fw_rev[9];
	u64 sectors;			/* logical ones */
	u64 wwn;			/* 0: the disk has none */
	u32 sector_size;		/* logical, in bytes */
	u16 lowest_aligned_lba;
	u8 phys_sector_shift;		/* a physical sector is 1 << shift logical ones */
	u8 queue_depth;			/* 1 to 32; 1 without NCQ */
	bool ncq;
	bool fua;
	bool flush_ext;			/* FLUSH CACHE EXT supported (word 83 bit 13) */
	bool write_cache_supported;	/* volatile write cache supported (word 82 bit 5) */
	bool write_cache;		/* on now */
	bool smart_supported;
	bool smart_enabled;
	u16 rotation_rate;		/* 1: no rotation, an SSD; 0: not reported */
	bool trim_supported;
	u16 max_dsm_blocks;		/* the blocks of 512 bytes one TRIM may have, at least 1 */
	bool drat;			/* a trimmed sector always reads the same, */
	bool rzat;			/* and it reads zeros */
};

/* The direction of the data, as the host sees it */
enum pm8011_satl_dir {
	PM8011_SATL_DIR_NONE,
	PM8011_SATL_DIR_TO_DEVICE,
	PM8011_SATL_DIR_FROM_DEVICE,
};

struct pm8011_satl_request {
	const u8 *cdb;
	size_t cdb_len;
	u32 buf_len;			/* the length of the data buffer of the command */
	enum pm8011_satl_dir dir;	/* the direction the buffer is mapped for */
	u8 ncq_tag;			/* PM8011_SATL_NO_TAG when there is none */
	/* For the commands of pm8011_satl_has_param_list(): a copy of the buffer, up to PM8011_SATL_PARAM_SIZE bytes */
	const u8 *param_data;
	size_t param_len;
	u8 *dsm_out;			/* PM8011_SATL_DSM_SIZE bytes, filled for a task with use_dsm_buf */
};

/* What the success of a task makes of pm8011_ata_ident.write_cache */
enum pm8011_satl_write_cache {
	PM8011_SATL_WRITE_CACHE_KEEP,
	PM8011_SATL_WRITE_CACHE_ON,
	PM8011_SATL_WRITE_CACHE_OFF,
};

/* A command for the disk */
struct pm8011_satl_task {
	u8 fis[PM8011_FIS_SIZE];
	u8 protocol;			/* enum pm8011_stp_protocol */
	u8 ncq_tag;			/* 0 for a command that is not queued */
	enum pm8011_satl_dir dir;
	u32 data_len;			/* not above the length of the buffer, unless use_dsm_buf */
	bool use_dsm_buf;		/* the data is pm8011_satl_request.dsm_out, not the buffer of the command */
	enum pm8011_satl_write_cache update_write_cache;
	bool passthrough;		/* ATA PASS-THROUGH: an error returns the registers */
	bool extend;			/* the registers have 48-bit values */
	bool ck_cond;			/* success returns the registers as well, so the FIS of the disk is needed */
};

/* The SCSI status and the sense data of a finished command */
struct pm8011_satl_reply {
	u8 status;
	u8 sense_len;
	u8 sense[PM8011_SATL_SENSE_SIZE];
};

enum pm8011_satl_action {
	PM8011_SATL_SEND,		/* the task goes to the disk */
	PM8011_SATL_EMULATE,		/* pm8011_satl_emulate() has the answer */
	PM8011_SATL_DONE,		/* the reply is final, there is no data */
};

/**
 * pm8011_ata_ident_parse() - reads the data of IDENTIFY DEVICE
 * @ident: is filled; undefined after a failure
 * @data: the words as the disk sends them, little-endian
 *
 * Return: false for what the driver cannot serve: a device that is not an ATA disk, has no 48-bit LBA and no DMA, or
 * has a capacity of 0 or a sector size other than a power of two from 512 to 4096.
 */
bool pm8011_ata_ident_parse(struct pm8011_ata_ident *ident, const u8 data[PM8011_ATA_IDENT_SIZE]);

/* Makes the translation send no queued commands: for a controller that cannot */
void pm8011_ata_ident_disable_ncq(struct pm8011_ata_ident *ident);

/*
 * Records that the write cache is on or off now, also in ident->raw, which the VPD page ATA Information shows. One caller
 * at a time; the commands may read @ident meanwhile.
 */
void pm8011_ata_ident_set_write_cache(struct pm8011_ata_ident *ident, bool on);

/* Whether the CDB becomes a queued command when the disk has NCQ, so that a tag is to be taken for it */
bool pm8011_satl_is_queueable(const struct pm8011_ata_ident *ident, u8 opcode);

/* Whether the translation reads the buffer of the command itself, as pm8011_satl_request.param_data */
bool pm8011_satl_has_param_list(u8 opcode);

/**
 * pm8011_satl_translate_cdb() - decides what to do with a command
 * @ident: the disk
 * @req: the command
 * @task: is filled for PM8011_SATL_SEND
 * @reply: is filled for PM8011_SATL_DONE
 */
enum pm8011_satl_action pm8011_satl_translate_cdb(const struct pm8011_ata_ident *ident,
						  const struct pm8011_satl_request *req,
						  struct pm8011_satl_task *task, struct pm8011_satl_reply *reply);

/**
 * pm8011_satl_emulate() - answers a command for which the translation has returned PM8011_SATL_EMULATE
 * @ident: the disk
 * @req: the command
 * @resp: the data for the host
 * @reply: the status
 *
 * Return: the length of the data, not above the allocation length of the CDB; it may be above the buffer of the
 * command.
 */
u32 pm8011_satl_emulate(const struct pm8011_ata_ident *ident, const struct pm8011_satl_request *req,
			u8 resp[PM8011_SATL_RESP_SIZE], struct pm8011_satl_reply *reply);

/* Builds a stand-in for the D2H FIS when only the status and the error are known: its type, byte 0, is 0 */
void pm8011_satl_make_fis(u8 fis[PM8011_FIS_SIZE], u8 status, u8 error);

/**
 * pm8011_satl_complete() - turns the answer of the disk into a status
 * @task: the command
 * @fis: the D2H FIS of the disk, or that of pm8011_satl_make_fis()
 * @reply: is filled
 */
void pm8011_satl_complete(const struct pm8011_satl_task *task, const u8 fis[PM8011_FIS_SIZE],
			  struct pm8011_satl_reply *reply);

/* Builds the sense data for the status and the error of a D2H FIS. The FIS is as for pm8011_satl_complete(). */
void pm8011_satl_ata_error_to_sense(const u8 fis[PM8011_FIS_SIZE], struct pm8011_satl_reply *reply);

#endif /* PM8011_SATL_H */
