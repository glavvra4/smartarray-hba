// SPDX-License-Identifier: GPL-2.0-only
/*
 * The userspace test of pm8011_satl.c: `make test-satl`.
 *
 * The expected FIS, answers and sense data are written out from the tables of SAT, SBC and SPC, not calculated by the
 * code under test.
 */
#include "../pm8011_satl.h"

#include <stdio.h>
#include <string.h>

#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))

#define GOOD			0x00
#define CHECK_CONDITION		0x02

/* The disk of the tests: 7814037168 sectors, 512 bytes logical and 4096 physical */
#define DISK_SECTORS		0x1d1c0beb0ULL

static unsigned int failures;

static void check(bool ok, const char *what, int line)
{
	if (ok)
		return;
	fprintf(stderr, "%s:%d: %s\n", __FILE__, line, what);
	failures++;
}

#define CHECK(expr) check((expr), #expr, __LINE__)

static void set_word(u8 *data, unsigned int word, u16 value)
{
	data[word * 2] = value & 0xff;
	data[word * 2 + 1] = value >> 8;
}

/* Writes a string the way a disk does: the first character of each pair goes to the high byte of the word */
static void set_string(u8 *data, unsigned int word, size_t len, const char *text)
{
	size_t text_len = strlen(text);
	size_t i;

	for (i = 0; i < len; i++)
		data[word * 2 + (i ^ 1)] = i < text_len ? (u8)text[i] : ' ';
}

static void fill_ident(u8 data[PM8011_ATA_IDENT_SIZE])
{
	memset(data, 0, PM8011_ATA_IDENT_SIZE);
	set_word(data, 0, 0x0040);
	set_string(data, 10, 20, "WD-WCC4E0123456");
	set_string(data, 23, 8, "82.00A82");
	set_string(data, 27, 40, "WDC WD40EFRX-68WT0N0");
	set_word(data, 49, 0x2f00);
	set_word(data, 75, 0x001f);
	set_word(data, 76, 0x170e);
	set_word(data, 82, 0x746b);
	set_word(data, 83, 0x7d69);
	set_word(data, 84, 0x4163);
	set_word(data, 85, 0x7469);
	set_word(data, 87, 0x4163);
	set_word(data, 100, 0xbeb0);
	set_word(data, 101, 0xd1c0);
	set_word(data, 102, 0x0001);
	set_word(data, 106, 0x6003);
	set_word(data, 108, 0x5001);
	set_word(data, 109, 0x4ee2);
	set_word(data, 110, 0xb123);
	set_word(data, 111, 0x4567);
}

static struct pm8011_ata_ident disk(void)
{
	struct pm8011_ata_ident ident;
	u8 data[PM8011_ATA_IDENT_SIZE];

	fill_ident(data);
	CHECK(pm8011_ata_ident_parse(&ident, data));
	return ident;
}

/* The same disk as an SSD with TRIM, whose trimmed sectors read zeros */
static struct pm8011_ata_ident ssd(void)
{
	struct pm8011_ata_ident ident;
	u8 data[PM8011_ATA_IDENT_SIZE];

	fill_ident(data);
	set_word(data, 69, 0x4020);
	set_word(data, 105, 8);
	set_word(data, 169, 0x0001);
	set_word(data, 217, 0x0001);
	CHECK(pm8011_ata_ident_parse(&ident, data));
	return ident;
}

/* What a command has become */
struct outcome {
	enum pm8011_satl_action action;
	struct pm8011_satl_task task;
	struct pm8011_satl_reply reply;
};

static struct outcome translate(const struct pm8011_ata_ident *ident, const u8 *cdb, size_t cdb_len, u32 buf_len,
				enum pm8011_satl_dir dir, u8 tag)
{
	const struct pm8011_satl_request req = {
		.cdb = cdb,
		.cdb_len = cdb_len,
		.buf_len = buf_len,
		.dir = dir,
		.ncq_tag = tag,
	};
	struct outcome out;

	memset(&out, 0, sizeof(out));
	out.action = pm8011_satl_translate_cdb(ident, &req, &out.task, &out.reply);
	return out;
}

#define NO_DATA(ident, cdb) \
	translate((ident), (cdb), sizeof(cdb), 0, PM8011_SATL_DIR_NONE, PM8011_SATL_NO_TAG)

/* Translates a command with a parameter list; @dsm gets the block of DATA SET MANAGEMENT */
static struct outcome translate_param(const struct pm8011_ata_ident *ident, const u8 *cdb, size_t cdb_len,
				      const u8 *param, size_t param_len, u8 dsm[PM8011_SATL_DSM_SIZE])
{
	const struct pm8011_satl_request req = {
		.cdb = cdb,
		.cdb_len = cdb_len,
		.buf_len = (u32)param_len,
		.dir = PM8011_SATL_DIR_TO_DEVICE,
		.ncq_tag = PM8011_SATL_NO_TAG,
		.param_data = param,
		.param_len = param_len,
		.dsm_out = dsm,
	};
	struct outcome out;

	CHECK(pm8011_satl_has_param_list(cdb[0]));
	memset(&out, 0, sizeof(out));
	/* What is not written shows in the block. */
	memset(dsm, 0xa5, PM8011_SATL_DSM_SIZE);
	out.action = pm8011_satl_translate_cdb(ident, &req, &out.task, &out.reply);
	return out;
}

static bool is_good(const struct outcome *out)
{
	return out->action == PM8011_SATL_DONE && out->reply.status == GOOD && out->reply.sense_len == 0;
}

/* Runs an emulated command. The answer lies in a buffer of its own size, so that ASan sees a write past it. */
static u32 emulate(const struct pm8011_ata_ident *ident, const u8 *cdb, size_t cdb_len, u8 *resp,
		   struct pm8011_satl_reply *reply)
{
	const struct pm8011_satl_request req = {
		.cdb = cdb,
		.cdb_len = cdb_len,
		.ncq_tag = PM8011_SATL_NO_TAG,
	};
	struct pm8011_satl_task task;

	CHECK(pm8011_satl_translate_cdb(ident, &req, &task, reply) == PM8011_SATL_EMULATE);
	return pm8011_satl_emulate(ident, &req, resp, reply);
}

static bool has_sense(const struct pm8011_satl_reply *reply, u8 key, u8 asc, u8 ascq)
{
	return reply->status == CHECK_CONDITION && reply->sense_len == 18 && (reply->sense[0] & 0x7f) == 0x70 &&
	       reply->sense[2] == key && reply->sense[7] == 10 && reply->sense[12] == asc && reply->sense[13] == ascq;
}

static bool is_refused(const struct outcome *out, u8 asc)
{
	return out->action == PM8011_SATL_DONE && has_sense(&out->reply, 0x05, asc, 0x00);
}

static void test_ident(void)
{
	struct pm8011_ata_ident ident = disk();

	CHECK(ident.raw[54] == 'D' && ident.raw[55] == 'W' && ident.model[0] == 'W' && ident.model[1] == 'D');
	CHECK(strcmp(ident.model, "WDC WD40EFRX-68WT0N0") == 0);
	CHECK(strcmp(ident.serial, "WD-WCC4E0123456") == 0);
	CHECK(strcmp(ident.fw_rev, "82.00A82") == 0);
	CHECK(ident.sectors == DISK_SECTORS);
	CHECK(ident.wwn == 0x50014ee2b1234567ULL);
	CHECK(ident.sector_size == 512 && ident.phys_sector_shift == 3 && ident.lowest_aligned_lba == 0);
	CHECK(ident.ncq && ident.queue_depth == 32);
	CHECK(ident.fua && ident.flush_ext && ident.write_cache_supported && ident.write_cache &&
	      ident.smart_supported && ident.smart_enabled);

	CHECK(!ident.trim_supported && !ident.drat && !ident.rzat);
	CHECK(ident.max_dsm_blocks == 1 && ident.rotation_rate == 0);

	pm8011_ata_ident_disable_ncq(&ident);
	CHECK(!ident.ncq && ident.queue_depth == 1);

	ident = ssd();
	CHECK(ident.trim_supported && ident.drat && ident.rzat);
	CHECK(ident.max_dsm_blocks == 8 && ident.rotation_rate == 1);
}

static void test_ident_variants(void)
{
	struct pm8011_ata_ident ident;
	u8 data[PM8011_ATA_IDENT_SIZE];

	/* A disk of 4096-byte sectors, without NCQ, with the cache off, no WWN and a control character in the model */
	fill_ident(data);
	set_word(data, 76, 0x0006);
	set_word(data, 85, 0x0001);
	set_word(data, 87, 0x4063);
	set_word(data, 106, 0x5000);
	set_word(data, 117, 2048);
	set_string(data, 27, 40, "A\nB");
	CHECK(pm8011_ata_ident_parse(&ident, data));
	CHECK(ident.sector_size == 4096 && ident.phys_sector_shift == 0);
	CHECK(!ident.ncq && ident.queue_depth == 1);
	CHECK(!ident.write_cache && ident.smart_enabled && ident.wwn == 0);
	CHECK(strcmp(ident.model, "A B") == 0);

	/* Physical sectors that begin at the logical sector 7, the depth 1 and words 85 to 87 without their mark */
	fill_ident(data);
	set_word(data, 75, 0);
	set_word(data, 87, 0x0163);
	set_word(data, 209, 0x4001);
	CHECK(pm8011_ata_ident_parse(&ident, data));
	CHECK(ident.lowest_aligned_lba == 7);
	CHECK(ident.ncq && ident.queue_depth == 1);
	CHECK(!ident.write_cache && !ident.smart_enabled && ident.wwn == 0);

	/* A disk without SATA capabilities, without FLUSH CACHE EXT, and without write cache support */
	fill_ident(data);
	set_word(data, 76, 0xffff);
	set_word(data, 82, 0x744b);
	set_word(data, 83, 0x5d69);
	CHECK(pm8011_ata_ident_parse(&ident, data) && !ident.ncq);
	CHECK(!ident.flush_ext && !ident.write_cache_supported && !ident.write_cache);

	/* The largest exponent of the word is more than any physical sector has. */
	fill_ident(data);
	set_word(data, 106, 0x600f);
	set_word(data, 209, 0x4001);
	CHECK(pm8011_ata_ident_parse(&ident, data));
	CHECK(ident.phys_sector_shift == 12 && ident.lowest_aligned_lba == 4095);
}

static u8 sum_of(const u8 *data, size_t len)
{
	u8 sum = 0;

	while (len--)
		sum += *data++;
	return sum;
}

/* The page ATA Information shows the cache as it is now, and stays valid for who checks its sum. */
static void test_write_cache_state(void)
{
	static const u8 page_89[] = { 0x12, 1, 0x89, 0x02, 0x3c, 0 };
	struct pm8011_ata_ident ident = disk();
	struct pm8011_satl_reply reply;
	u8 resp[PM8011_SATL_RESP_SIZE];
	u8 data[PM8011_ATA_IDENT_SIZE];

	pm8011_ata_ident_set_write_cache(&ident, false);
	CHECK(!ident.write_cache);
	emulate(&ident, page_89, sizeof(page_89), resp, &reply);
	/* Word 85 was 0x7469. A disk without the mark of the sum keeps its word 255. */
	CHECK(resp[60 + 170] == 0x49 && resp[60 + 171] == 0x74 && resp[60 + 510] == 0 && resp[60 + 511] == 0);
	pm8011_ata_ident_set_write_cache(&ident, true);
	CHECK(ident.write_cache && ident.raw[170] == 0x69);

	fill_ident(data);
	data[510] = 0xa5;
	data[511] = (u8)-sum_of(data, 511);
	CHECK(pm8011_ata_ident_parse(&ident, data));
	pm8011_ata_ident_set_write_cache(&ident, false);
	CHECK(ident.raw[170] == 0x49 && sum_of(ident.raw, sizeof(ident.raw)) == 0);
	pm8011_ata_ident_set_write_cache(&ident, true);
	CHECK(memcmp(ident.raw, data, sizeof(data)) == 0);
}

static void test_ident_refusals(void)
{
	static const struct {
		unsigned int word;
		u16 value;
	} wrong[] = {
		{ 0, 0x8580 },		/* ATAPI */
		{ 49, 0x0200 },		/* no DMA */
		{ 49, 0x0100 },		/* no LBA */
		{ 83, 0x4000 },		/* no 48-bit LBA */
		{ 83, 0xffff },		/* the word is not valid */
		{ 103, 0x0001 },	/* more than 48 bits */
		{ 106, 0x5000 },	/* a logical sector of 0 words */
	};
	struct pm8011_ata_ident ident;
	u8 data[PM8011_ATA_IDENT_SIZE];
	size_t i;

	for (i = 0; i < ARRAY_SIZE(wrong); i++) {
		fill_ident(data);
		set_word(data, wrong[i].word, wrong[i].value);
		check(!pm8011_ata_ident_parse(&ident, data), "a wrong word is refused", (int)wrong[i].word);
	}

	fill_ident(data);
	set_word(data, 100, 0);
	set_word(data, 101, 0);
	set_word(data, 102, 0);
	CHECK(!pm8011_ata_ident_parse(&ident, data));

	/* 520 bytes, then 8192 */
	fill_ident(data);
	set_word(data, 106, 0x5000);
	set_word(data, 117, 260);
	CHECK(!pm8011_ata_ident_parse(&ident, data));
	set_word(data, 117, 4096);
	CHECK(!pm8011_ata_ident_parse(&ident, data));

	memset(data, 0xff, sizeof(data));
	CHECK(!pm8011_ata_ident_parse(&ident, data));
	memset(data, 0, sizeof(data));
	CHECK(!pm8011_ata_ident_parse(&ident, data));
}

static void test_standard_inquiry(void)
{
	static const u8 cdb[] = { 0x12, 0, 0, 0, 96, 0 };
	static const u8 short_cdb[] = { 0x12, 0, 0, 0, 36, 0 };
	static const u8 with_page[] = { 0x12, 0, 0x80, 0, 96, 0 };
	static const u8 command_data[] = { 0x12, 2, 0, 0, 96, 0 };
	static const u8 reserved_bit[] = { 0x12, 0x81, 0x80, 0, 96, 0 };
	static const u8 head[] = { 0x00, 0x00, 0x05, 0x02, 0x5b, 0x00, 0x00, 0x02 };
	struct pm8011_ata_ident ident = disk();
	struct pm8011_satl_reply reply;
	u8 resp[PM8011_SATL_RESP_SIZE];

	CHECK(emulate(&ident, cdb, sizeof(cdb), resp, &reply) == 96);
	CHECK(reply.status == GOOD && reply.sense_len == 0);
	CHECK(memcmp(resp, head, sizeof(head)) == 0);
	CHECK(memcmp(&resp[8], "ATA     WDC WD40EFRX-68W0A82", 28) == 0);
	CHECK(emulate(&ident, short_cdb, sizeof(short_cdb), resp, &reply) == 36);

	/* A revision of four characters */
	memcpy(ident.fw_rev, "1.0A", 5);
	emulate(&ident, cdb, sizeof(cdb), resp, &reply);
	CHECK(memcmp(&resp[32], "1.0A", 4) == 0);

	CHECK(emulate(&ident, with_page, sizeof(with_page), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x24, 0x00));
	CHECK(emulate(&ident, command_data, sizeof(command_data), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x24, 0x00));
	CHECK(emulate(&ident, reserved_bit, sizeof(reserved_bit), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x24, 0x00));
}

static void test_vpd_pages(void)
{
	static const u8 page_00[] = { 0x12, 1, 0x00, 0, 255, 0 };
	static const u8 page_80[] = { 0x12, 1, 0x80, 0, 255, 0 };
	static const u8 page_83[] = { 0x12, 1, 0x83, 0, 255, 0 };
	static const u8 page_89[] = { 0x12, 1, 0x89, 0x02, 0x3c, 0 };
	static const u8 page_89_short[] = { 0x12, 1, 0x89, 0, 60, 0 };
	static const u8 page_b3[] = { 0x12, 1, 0xb3, 0, 255, 0 };
	static const u8 pages[] = { 0x00, 0x00, 0x00, 0x07, 0x00, 0x80, 0x83, 0x89, 0xb0, 0xb1, 0xb2 };
	static const u8 t10_head[] = { 0x00, 0x83, 0x00, 0x54, 0x02, 0x01, 0x00, 0x44 };
	static const u8 naa[] = { 0x01, 0x03, 0x00, 0x08, 0x50, 0x01, 0x4e, 0xe2, 0xb1, 0x23, 0x45, 0x67 };
	static const u8 signature[] = {
		0x34, 0x00, 0x50, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
	};
	struct pm8011_ata_ident ident = disk();
	struct pm8011_satl_reply reply;
	u8 resp[PM8011_SATL_RESP_SIZE];

	CHECK(emulate(&ident, page_00, sizeof(page_00), resp, &reply) == sizeof(pages));
	CHECK(memcmp(resp, pages, sizeof(pages)) == 0);

	CHECK(emulate(&ident, page_80, sizeof(page_80), resp, &reply) == 24);
	CHECK(memcmp(resp, "\x00\x80\x00\x14" "WD-WCC4E0123456     ", 24) == 0);

	CHECK(emulate(&ident, page_83, sizeof(page_83), resp, &reply) == 88);
	CHECK(memcmp(resp, t10_head, sizeof(t10_head)) == 0);
	CHECK(memcmp(&resp[8], "ATA     WDC WD40EFRX-68WT0N0                    WD-WCC4E0123456     ", 68) == 0);
	CHECK(memcmp(&resp[76], naa, sizeof(naa)) == 0);
	ident.wwn = 0;
	CHECK(emulate(&ident, page_83, sizeof(page_83), resp, &reply) == 76 && resp[3] == 72);

	CHECK(emulate(&ident, page_89, sizeof(page_89), resp, &reply) == 572);
	CHECK(resp[1] == 0x89 && resp[2] == 0x02 && resp[3] == 0x38);
	CHECK(memcmp(&resp[8], "PM8011  PM8011-HBA SATL 1.0 ", 28) == 0);
	CHECK(memcmp(&resp[36], signature, sizeof(signature)) == 0);
	CHECK(resp[56] == 0xec && memcmp(&resp[60], ident.raw, sizeof(ident.raw)) == 0);
	CHECK(emulate(&ident, page_89_short, sizeof(page_89_short), resp, &reply) == 60);

	CHECK(emulate(&ident, page_b3, sizeof(page_b3), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x24, 0x00));
}

static void test_block_vpd_pages(void)
{
	static const u8 page_b0[] = { 0x12, 1, 0xb0, 0, 255, 0 };
	static const u8 page_b1[] = { 0x12, 1, 0xb1, 0, 255, 0 };
	static const u8 page_b2[] = { 0x12, 1, 0xb2, 0, 255, 0 };
	/* 64 ranges of 65535 sectors are 0x3fffc0; 1 UNMAP descriptor; granularity 8 (phys_sector_shift=3) */
	static const u8 ssd_b0[64] = {
		0x00, 0xb0, 0x00, 0x3c, 0, 0, 0, 0x08, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
		0x00, 0x3f, 0xff, 0xc0, 0, 0, 0, 0x01, 0, 0, 0, 0x01,
	};
	static const u8 ssd_b1[64] = { 0x00, 0xb1, 0x00, 0x3c, 0x00, 0x01 };
	static const u8 ssd_b2[8] = { 0x00, 0xb2, 0x00, 0x04, 0x00, 0x84 };
	static const u8 disk_b0[64] = { 0x00, 0xb0, 0x00, 0x3c, 0, 0, 0, 0x08 };
	static const u8 disk_b1[64] = { 0x00, 0xb1, 0x00, 0x3c, 0x1c, 0x20 };
	static const u8 disk_b2[8] = { 0x00, 0xb2, 0x00, 0x04 };
	static const u8 disk_4kn_b0[64] = { 0x00, 0xb0, 0x00, 0x3c, 0, 0, 0, 0x01 };
	struct pm8011_ata_ident ident = ssd();
	struct pm8011_satl_reply reply;
	u8 resp[PM8011_SATL_RESP_SIZE];

	CHECK(emulate(&ident, page_b0, sizeof(page_b0), resp, &reply) == 64);
	CHECK(memcmp(resp, ssd_b0, sizeof(ssd_b0)) == 0);
	CHECK(emulate(&ident, page_b1, sizeof(page_b1), resp, &reply) == 64);
	CHECK(memcmp(resp, ssd_b1, sizeof(ssd_b1)) == 0);
	CHECK(emulate(&ident, page_b2, sizeof(page_b2), resp, &reply) == 8);
	CHECK(memcmp(resp, ssd_b2, sizeof(ssd_b2)) == 0);
	/* Zeros that are not certain are not promised. */
	ident.drat = false;
	emulate(&ident, page_b2, sizeof(page_b2), resp, &reply);
	CHECK(resp[5] == 0x80);

	/* A disk of 7200 revolutions a minute */
	ident = disk();
	ident.rotation_rate = 7200;
	CHECK(emulate(&ident, page_b0, sizeof(page_b0), resp, &reply) == 64);
	CHECK(memcmp(resp, disk_b0, sizeof(disk_b0)) == 0);
	CHECK(emulate(&ident, page_b1, sizeof(page_b1), resp, &reply) == 64);
	CHECK(memcmp(resp, disk_b1, sizeof(disk_b1)) == 0);
	CHECK(emulate(&ident, page_b2, sizeof(page_b2), resp, &reply) == 8);
	CHECK(memcmp(resp, disk_b2, sizeof(disk_b2)) == 0);

	/* A 4Kn disk (phys_sector_shift == 0) has optimal transfer length granularity 1. */
	ident.sector_size = 4096;
	ident.phys_sector_shift = 0;
	CHECK(emulate(&ident, page_b0, sizeof(page_b0), resp, &reply) == 64);
	CHECK(memcmp(resp, disk_4kn_b0, sizeof(disk_4kn_b0)) == 0);
}

static void test_read_write(void)
{
	static const u8 read_10_fua[] = { 0x28, 0x08, 0x01, 0x02, 0x03, 0x04, 0, 0x01, 0x08, 0 };
	static const u8 write_16[] = { 0x8a, 0, 0, 0, 0, 1, 0x23, 0x45, 0x67, 0x89, 0, 0, 0x01, 0x02, 0, 0 };
	static const u8 write_16_fua[] = { 0x8a, 0x08, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0 };
	static const u8 read_16_max[] = { 0x88, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0 };
	/* The bit of FUA in the other CDBs is here one of the LBA. */
	static const u8 read_6[] = { 0x08, 0x1f, 0x02, 0x03, 0, 0 };
	static const u8 write_6[] = { 0x0a, 0x08, 0x02, 0x03, 5, 0 };
	static const u8 read_12[] = { 0xa8, 0, 0x01, 0x02, 0x03, 0x04, 0, 0, 0x01, 0x08, 0, 0 };
	static const u8 write_12_fua[] = { 0xaa, 0x08, 0x01, 0x02, 0x03, 0x04, 0, 0, 0, 1, 0, 0 };
	static const struct {
		const u8 *cdb;
		size_t cdb_len;
		u8 tag;
		enum pm8011_satl_dir dir;
		u32 data_len;
		u8 protocol;
		u8 fis[PM8011_FIS_SIZE];
	} cases[] = {
		/* READ FPDMA QUEUED with FUA: bit 7 is reserved on reads in ACS-3, so DEVICE stays 0x40 */
		{ read_10_fua, 10, 5, PM8011_SATL_DIR_FROM_DEVICE, 0x108 * 512, 7,
		  { 0x27, 0x80, 0x60, 0x08, 0x04, 0x03, 0x02, 0x40, 0x01, 0, 0, 0x01, 0x28 } },
		/* WRITE FPDMA QUEUED, the tag 31, an LBA above 32 bits */
		{ write_16, 16, 31, PM8011_SATL_DIR_TO_DEVICE, 0x102 * 512, 7,
		  { 0x27, 0x80, 0x61, 0x02, 0x89, 0x67, 0x45, 0x40, 0x23, 0x01, 0, 0x01, 0xf8 } },
		/* The same without a tag: WRITE DMA EXT */
		{ write_16, 16, PM8011_SATL_NO_TAG, PM8011_SATL_DIR_TO_DEVICE, 0x102 * 512, 6,
		  { 0x27, 0x80, 0x35, 0, 0x89, 0x67, 0x45, 0x40, 0x23, 0x01, 0, 0, 0x02, 0x01 } },
		/* WRITE DMA FUA EXT */
		{ write_16_fua, 16, PM8011_SATL_NO_TAG, PM8011_SATL_DIR_TO_DEVICE, 512, 6,
		  { 0x27, 0x80, 0x3d, 0, 0, 0, 0, 0x40, 0, 0, 0, 0, 0x01 } },
		/* READ DMA EXT of 65536 sectors: the count is 0 */
		{ read_16_max, 16, PM8011_SATL_NO_TAG, PM8011_SATL_DIR_FROM_DEVICE, 65536 * 512, 6,
		  { 0x27, 0x80, 0x25, 0, 0, 0, 0, 0x40 } },
		/* READ(6) with the count 0, which is 256 sectors */
		{ read_6, 6, PM8011_SATL_NO_TAG, PM8011_SATL_DIR_FROM_DEVICE, 256 * 512, 6,
		  { 0x27, 0x80, 0x25, 0, 0x03, 0x02, 0x1f, 0x40, 0, 0, 0, 0, 0, 0x01 } },
		{ write_6, 6, 1, PM8011_SATL_DIR_TO_DEVICE, 5 * 512, 7,
		  { 0x27, 0x80, 0x61, 0x05, 0x03, 0x02, 0x08, 0x40, 0, 0, 0, 0, 0x08 } },
		{ read_12, 12, PM8011_SATL_NO_TAG, PM8011_SATL_DIR_FROM_DEVICE, 0x108 * 512, 6,
		  { 0x27, 0x80, 0x25, 0, 0x04, 0x03, 0x02, 0x40, 0x01, 0, 0, 0, 0x08, 0x01 } },
		{ write_12_fua, 12, 0, PM8011_SATL_DIR_TO_DEVICE, 512, 7,
		  { 0x27, 0x80, 0x61, 0x01, 0x04, 0x03, 0x02, 0xc0, 0x01 } },
	};
	struct pm8011_ata_ident ident = disk();
	struct outcome out;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		u8 tag = cases[i].protocol == 7 ? cases[i].tag : 0;

		out = translate(&ident, cases[i].cdb, cases[i].cdb_len, cases[i].data_len, cases[i].dir, cases[i].tag);
		check(out.action == PM8011_SATL_SEND, "the command goes to the disk", (int)i);
		check(memcmp(out.task.fis, cases[i].fis, PM8011_FIS_SIZE) == 0, "the FIS", (int)i);
		check(out.task.protocol == cases[i].protocol && out.task.ncq_tag == tag, "the protocol", (int)i);
		check(out.task.data_len == cases[i].data_len && out.task.dir == cases[i].dir, "the data", (int)i);
		check(!out.task.passthrough && !out.task.ck_cond, "no registers are returned", (int)i);
	}

	/* WRITE FPDMA QUEUED with FUA does not set bit 7 when the disk does not advertise FUA. */
	ident.fua = false;
	out = translate(&ident, write_12_fua, 12, 512, PM8011_SATL_DIR_TO_DEVICE, 0);
	CHECK(out.action == PM8011_SATL_SEND && out.task.fis[2] == 0x61 && out.task.fis[7] == 0x40);
	ident.fua = true;

	/* 4Kn disk scales transfer length by 4096 bytes per logical sector. */
	ident.sector_size = 4096;
	out = translate(&ident, write_16, 16, 0x102 * 4096, PM8011_SATL_DIR_TO_DEVICE, 31);
	CHECK(out.action == PM8011_SATL_SEND && out.task.data_len == 0x102 * 4096);
	ident.sector_size = 512;

	/* A disk without NCQ ignores a tag. */
	pm8011_ata_ident_disable_ncq(&ident);
	out = translate(&ident, write_16, 16, 0x102 * 512, PM8011_SATL_DIR_TO_DEVICE, 31);
	CHECK(out.action == PM8011_SATL_SEND && out.task.fis[2] == 0x35 && out.task.ncq_tag == 0);
}

static void test_read_write_limits(void)
{
	/* The last sector is 0x1d1c0beaf */
	static const u8 last[] = { 0x88, 0, 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xaf, 0, 0, 0, 1, 0, 0 };
	static const u8 past_last[] = { 0x88, 0, 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xaf, 0, 0, 0, 2, 0, 0 };
	static const u8 highest_lba[] = { 0x88, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0, 0, 0, 1, 0, 0 };
	static const u8 too_long[] = { 0x88, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0 };
	static const u8 protected[] = { 0x28, 0x20, 0, 0, 0, 0, 0, 0, 1, 0 };
	static const u8 nothing[] = { 0x28, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 last_zero[] = { 0x88, 0, 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xaf, 0, 0, 0, 0, 0, 0 };
	static const u8 at_end_zero[] = { 0x88, 0, 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xb0, 0, 0, 0, 0, 0, 0 };
	static const u8 one[] = { 0x28, 0, 0, 0, 0, 0, 0, 0, 1, 0 };
	static const u8 one_fua[] = { 0x28, 0x08, 0, 0, 0, 0, 0, 0, 1, 0 };
	static const u8 write_one_fua[] = { 0x2a, 0x08, 0, 0, 0, 0, 0, 0, 1, 0 };
	const enum pm8011_satl_dir from = PM8011_SATL_DIR_FROM_DEVICE;
	struct pm8011_ata_ident ident = disk();
	struct outcome out;

	out = translate(&ident, last, sizeof(last), 512, from, 0);
	CHECK(out.action == PM8011_SATL_SEND);
	out = translate(&ident, last_zero, sizeof(last_zero), 0, PM8011_SATL_DIR_NONE, 0);
	CHECK(is_good(&out));
	out = translate(&ident, at_end_zero, sizeof(at_end_zero), 0, PM8011_SATL_DIR_NONE, 0);
	CHECK(is_refused(&out, 0x21));
	out = translate(&ident, past_last, sizeof(past_last), 1024, from, 0);
	CHECK(is_refused(&out, 0x21));
	out = translate(&ident, highest_lba, sizeof(highest_lba), 512, from, 0);
	CHECK(is_refused(&out, 0x21));
	out = translate(&ident, too_long, sizeof(too_long), 65537 * 512, from, 0);
	CHECK(is_refused(&out, 0x24));
	out = translate(&ident, protected, sizeof(protected), 512, from, 0);
	CHECK(is_refused(&out, 0x24));
	out = translate(&ident, nothing, sizeof(nothing), 0, PM8011_SATL_DIR_NONE, 0);
	CHECK(out.action == PM8011_SATL_DONE && out.reply.status == GOOD && out.reply.sense_len == 0);

	/* The buffer is short, longer, and mapped the other way. */
	out = translate(&ident, one, sizeof(one), 511, from, 0);
	CHECK(is_refused(&out, 0x24));
	out = translate(&ident, one, sizeof(one), 4096, from, 0);
	CHECK(out.action == PM8011_SATL_SEND && out.task.data_len == 512);
	out = translate(&ident, one, sizeof(one), 512, PM8011_SATL_DIR_TO_DEVICE, 0);
	CHECK(is_refused(&out, 0x24));

	/* FUA on reads is ignored (matching libata-scsi.c), including without NCQ. */
	out = translate(&ident, one_fua, sizeof(one_fua), 512, from, PM8011_SATL_NO_TAG);
	CHECK(out.action == PM8011_SATL_SEND && out.task.fis[2] == 0x25 && out.task.fis[7] == 0x40);
	/* Non-NCQ write with FUA is refused when the disk does not advertise FUA. */
	ident.fua = false;
	out = translate(&ident, write_one_fua, sizeof(write_one_fua), 512, PM8011_SATL_DIR_TO_DEVICE,
			PM8011_SATL_NO_TAG);
	CHECK(is_refused(&out, 0x24));
}

static void test_queueable(void)
{
	struct pm8011_ata_ident ident = disk();

	CHECK(pm8011_satl_is_queueable(&ident, 0x28) && pm8011_satl_is_queueable(&ident, 0x2a));
	CHECK(pm8011_satl_is_queueable(&ident, 0x88) && pm8011_satl_is_queueable(&ident, 0x8a));
	CHECK(pm8011_satl_is_queueable(&ident, 0x08) && pm8011_satl_is_queueable(&ident, 0x0a));
	CHECK(pm8011_satl_is_queueable(&ident, 0xa8) && pm8011_satl_is_queueable(&ident, 0xaa));
	CHECK(!pm8011_satl_is_queueable(&ident, 0x35) && !pm8011_satl_is_queueable(&ident, 0x85));
	CHECK(!pm8011_satl_is_queueable(&ident, 0x42) && !pm8011_satl_is_queueable(&ident, 0x8f));
	pm8011_ata_ident_disable_ncq(&ident);
	CHECK(!pm8011_satl_is_queueable(&ident, 0x28));
}

static void test_read_capacity(void)
{
	static const u8 cdb_10[] = { 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 cdb_16[] = { 0x9e, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32, 0, 0 };
	static const u8 other_action[] = { 0x9e, 0x12, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32, 0, 0 };
	static const u8 large[] = { 0xff, 0xff, 0xff, 0xff, 0, 0, 0x02, 0 };
	static const u8 small[] = { 0x3b, 0x9a, 0xca, 0x2f, 0, 0, 0x02, 0 };
	static const u8 long_answer[32] = { 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xaf, 0, 0, 0x02, 0, 0, 0x03, 0, 0x07 };
	struct pm8011_ata_ident ident = disk();
	struct pm8011_satl_reply reply;
	u8 resp[PM8011_SATL_RESP_SIZE];

	CHECK(emulate(&ident, cdb_10, sizeof(cdb_10), resp, &reply) == 8);
	CHECK(memcmp(resp, large, sizeof(large)) == 0);
	ident.lowest_aligned_lba = 7;
	CHECK(emulate(&ident, cdb_16, sizeof(cdb_16), resp, &reply) == 32);
	CHECK(memcmp(resp, long_answer, sizeof(long_answer)) == 0);
	CHECK(emulate(&ident, other_action, sizeof(other_action), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x24, 0x00));
	/* Nonzero LBA with PMI=0 or reserved bits in byte 14 of READ CAPACITY(16) are refused; PMI=1 is allowed. */
	{
		static const u8 rc16_bad_lba[] = { 0x9e, 0x10, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 32, 0x00, 0 };
		static const u8 rc16_bad_res[] = { 0x9e, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32, 0x02, 0 };
		static const u8 rc16_pmi_ok[] = { 0x9e, 0x10, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 32, 0x01, 0 };

		CHECK(emulate(&ident, rc16_bad_lba, sizeof(rc16_bad_lba), resp, &reply) == 0 &&
		      has_sense(&reply, 0x05, 0x24, 0x00));
		CHECK(emulate(&ident, rc16_bad_res, sizeof(rc16_bad_res), resp, &reply) == 0 &&
		      has_sense(&reply, 0x05, 0x24, 0x00));
		CHECK(emulate(&ident, rc16_pmi_ok, sizeof(rc16_pmi_ok), resp, &reply) == 32 &&
		      reply.status == GOOD);
	}
	/* 4Kn disk reports 4096-byte logical sectors and phys_sector_shift == 0. */
	ident.sector_size = 4096;
	ident.phys_sector_shift = 0;
	ident.lowest_aligned_lba = 0;
	CHECK(emulate(&ident, cdb_16, sizeof(cdb_16), resp, &reply) == 32);
	CHECK(resp[8] == 0 && resp[9] == 0 && resp[10] == 0x10 && resp[11] == 0 && resp[13] == 0);

	/* LBPME and LBPRZ stand above the alignment. */
	ident = ssd();
	ident.lowest_aligned_lba = 7;
	emulate(&ident, cdb_16, sizeof(cdb_16), resp, &reply);
	CHECK(resp[14] == 0xc0 && resp[15] == 0x07);
	ident.rzat = false;
	emulate(&ident, cdb_16, sizeof(cdb_16), resp, &reply);
	CHECK(resp[14] == 0x80);

	ident.sectors = 1000000048;
	CHECK(emulate(&ident, cdb_10, sizeof(cdb_10), resp, &reply) == 8);
	CHECK(memcmp(resp, small, sizeof(small)) == 0);
	/* 2 TiB exactly is the largest disk READ CAPACITY(10) cannot tell from a larger one. */
	ident.sectors = 0x100000000ULL;
	emulate(&ident, cdb_10, sizeof(cdb_10), resp, &reply);
	CHECK(memcmp(resp, large, sizeof(large)) == 0);
	/* Nonzero LBA with PMI=0 or reserved bits in READ CAPACITY(10) are refused. */
	{
		static const u8 bad_lba[] = { 0x25, 0, 0, 0, 0, 1, 0, 0, 0, 0 };
		static const u8 bad_res[] = { 0x25, 1, 0, 0, 0, 0, 0, 0, 0, 0 };

		CHECK(emulate(&ident, bad_lba, sizeof(bad_lba), resp, &reply) == 0 && has_sense(&reply, 0x05, 0x24, 0x00));
		CHECK(emulate(&ident, bad_res, sizeof(bad_res), resp, &reply) == 0 && has_sense(&reply, 0x05, 0x24, 0x00));
	}
	ident.sectors = 0xffffffffULL;
	emulate(&ident, cdb_10, sizeof(cdb_10), resp, &reply);
	CHECK(resp[0] == 0xff && resp[3] == 0xfe);
}

static void test_commands_without_data(void)
{
	static const u8 test_unit_ready[] = { 0x00, 0, 0, 0, 0, 0 };
	static const u8 sync_10[] = { 0x35, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 sync_16[] = { 0x91, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 stop[] = { 0x1b, 0, 0, 0, 0, 0 };
	static const u8 start[] = { 0x1b, 0, 0, 0, 1, 0 };
	/* DPO, bit 4, changes nothing. */
	static const u8 verify_10[] = { 0x2f, 0x10, 0x01, 0x02, 0x03, 0x04, 0, 0x01, 0x08, 0 };
	static const u8 verify_16[] = { 0x8f, 0, 0, 0, 0, 1, 0x23, 0x45, 0x67, 0x89, 0, 1, 0, 0, 0, 0 };
	static const struct {
		const u8 *cdb;
		size_t cdb_len;
		u8 fis[PM8011_FIS_SIZE];
	} cases[] = {
		{ test_unit_ready, 6, { 0x27, 0x80, 0xe5 } },
		{ sync_10, 10, { 0x27, 0x80, 0xea } },
		{ sync_16, 16, { 0x27, 0x80, 0xea } },
		{ stop, 6, { 0x27, 0x80, 0xe0 } },
		{ start, 6, { 0x27, 0x80, 0x42, 0, 0, 0, 0, 0x40, 0, 0, 0, 0, 1 } },
		{ verify_10, 10, { 0x27, 0x80, 0x42, 0, 0x04, 0x03, 0x02, 0x40, 0x01, 0, 0, 0, 0x08, 0x01 } },
		/* 65536 sectors: the count is 0 */
		{ verify_16, 16, { 0x27, 0x80, 0x42, 0, 0x89, 0x67, 0x45, 0x40, 0x23, 0x01 } },
	};
	static const u8 verify_compare[] = { 0x2f, 0x02, 0, 0, 0, 0, 0, 0, 1, 0 };
	static const u8 verify_nothing[] = { 0x2f, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 verify_past_last[] = { 0x8f, 0, 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xaf, 0, 0, 0, 2, 0, 0 };
	static const u8 verify_too_long[] = { 0x8f, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0 };
	static const u8 eject[] = { 0x1b, 0, 0, 0, 2, 0 };
	static const u8 power_condition[] = { 0x1b, 0, 0, 0, 0x30, 0 };
	static const u8 start_immed[] = { 0x1b, 0x01, 0, 0, 1, 0 };
	static const u8 start_bad_res[] = { 0x1b, 0x02, 0, 0, 1, 0 };
	static const u8 sync_10_immed[] = { 0x35, 0x02, 0, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 sync_10_sync_nv[] = { 0x35, 0x04, 0, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 sync_16_bad_res[] = { 0x91, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	/* The last sector, a sector more, and from the first sector past the end to the end */
	static const u8 sync_16_last[] = { 0x91, 0, 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xaf, 0, 0, 0, 1, 0, 0 };
	static const u8 sync_16_past_last[] = { 0x91, 0, 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xaf, 0, 0, 0, 2, 0, 0 };
	static const u8 sync_16_outside[] = { 0x91, 0, 0, 0, 0, 1, 0xd1, 0xc0, 0xbe, 0xb0, 0, 0, 0, 0, 0, 0 };
	struct pm8011_ata_ident ident = disk();
	struct outcome out;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		out = translate(&ident, cases[i].cdb, cases[i].cdb_len, 0, PM8011_SATL_DIR_NONE, PM8011_SATL_NO_TAG);
		check(out.action == PM8011_SATL_SEND, "the command goes to the disk", (int)i);
		check(memcmp(out.task.fis, cases[i].fis, PM8011_FIS_SIZE) == 0, "the FIS", (int)i);
		check(out.task.protocol == 4 && out.task.data_len == 0, "there is no data", (int)i);
	}
	out = NO_DATA(&ident, eject);
	CHECK(is_refused(&out, 0x24));
	out = NO_DATA(&ident, power_condition);
	CHECK(is_refused(&out, 0x24));
	out = NO_DATA(&ident, start_immed);
	CHECK(out.action == PM8011_SATL_SEND && out.task.fis[2] == 0x42);
	out = NO_DATA(&ident, start_bad_res);
	CHECK(is_refused(&out, 0x24));
	out = NO_DATA(&ident, sync_10_immed);
	CHECK(out.action == PM8011_SATL_SEND && out.task.fis[2] == 0xea);
	out = NO_DATA(&ident, sync_10_sync_nv);
	CHECK(is_refused(&out, 0x24));
	out = NO_DATA(&ident, sync_16_bad_res);
	CHECK(is_refused(&out, 0x24));
	out = NO_DATA(&ident, sync_16_last);
	CHECK(out.action == PM8011_SATL_SEND && out.task.fis[2] == 0xea);
	out = NO_DATA(&ident, sync_16_past_last);
	CHECK(is_refused(&out, 0x21));
	out = NO_DATA(&ident, sync_16_outside);
	CHECK(is_refused(&out, 0x21));
	/* Without FLUSH CACHE EXT (word 83 bit 13), SYNCHRONIZE CACHE falls back to ATA FLUSH CACHE (0xe7). */
	ident.flush_ext = false;
	out = NO_DATA(&ident, sync_10);
	CHECK(out.action == PM8011_SATL_SEND && out.task.fis[2] == 0xe7);
	out = NO_DATA(&ident, sync_16);
	CHECK(out.action == PM8011_SATL_SEND && out.task.fis[2] == 0xe7);
	ident.flush_ext = true;

	out = NO_DATA(&ident, verify_compare);
	CHECK(is_refused(&out, 0x24));
	out = NO_DATA(&ident, verify_too_long);
	CHECK(is_refused(&out, 0x24));
	out = NO_DATA(&ident, verify_past_last);
	CHECK(is_refused(&out, 0x21));
	out = NO_DATA(&ident, verify_nothing);
	CHECK(is_good(&out));
}

/* Writes the header and one descriptor of a parameter list of UNMAP */
static void fill_unmap(u8 param[24], u8 lba, u32 count)
{
	static const u8 header[8] = { 0, 22, 0, 16 };

	memset(param, 0, 24);
	memcpy(param, header, sizeof(header));
	param[15] = lba;
	param[16] = count >> 24;
	param[17] = (count >> 16) & 0xff;
	param[18] = (count >> 8) & 0xff;
	param[19] = count & 0xff;
}

static void test_unmap(void)
{
	static const u8 cdb[] = { 0x42, 0, 0, 0, 0, 0, 0, 0, 40, 0 };
	/* 8 sectors at 0x123456789 and 65536 sectors at 0x10, which take two entries */
	static const u8 param[40] = {
		0, 38, 0, 32, 0, 0, 0, 0,
		0, 0, 0, 1, 0x23, 0x45, 0x67, 0x89, 0, 0, 0, 8, 0, 0, 0, 0,
		0, 0, 0, 0, 0, 0, 0, 0x10, 0, 1, 0, 0, 0, 0, 0, 0,
	};
	static const u8 expected[PM8011_SATL_DSM_SIZE] = {
		0x89, 0x67, 0x45, 0x23, 0x01, 0, 0x08, 0,
		0x10, 0, 0, 0, 0, 0, 0xff, 0xff,
		0x0f, 0x00, 0x01, 0, 0, 0, 0x01, 0,
	};
	static const u8 fis[PM8011_FIS_SIZE] = { 0x27, 0x80, 0x06, 0x01, 0, 0, 0, 0x40, 0, 0, 0, 0, 1 };
	static const u8 cdb_one[] = { 0x42, 0, 0, 0, 0, 0, 0, 0, 24, 0 };
	struct pm8011_ata_ident ident = ssd();
	u8 dsm[PM8011_SATL_DSM_SIZE], one[24];
	struct outcome out;

	out = translate_param(&ident, cdb, sizeof(cdb), param, sizeof(param), dsm);
	CHECK(out.action == PM8011_SATL_SEND && out.task.protocol == 6);
	CHECK(memcmp(out.task.fis, fis, sizeof(fis)) == 0);
	CHECK(out.task.use_dsm_buf && out.task.data_len == 512 && out.task.dir == PM8011_SATL_DIR_TO_DEVICE);
	CHECK(memcmp(dsm, expected, sizeof(expected)) == 0);

	/* The longest range fills the block, a sector more does not fit. */
	fill_unmap(one, 0, 64 * 65535);
	out = translate_param(&ident, cdb_one, sizeof(cdb_one), one, sizeof(one), dsm);
	CHECK(out.action == PM8011_SATL_SEND && dsm[510] == 0xff && dsm[511] == 0xff);
	fill_unmap(one, 0, 64 * 65535 + 1);
	out = translate_param(&ident, cdb_one, sizeof(cdb_one), one, sizeof(one), dsm);
	CHECK(is_refused(&out, 0x26));

	fill_unmap(one, 0, 0);
	out = translate_param(&ident, cdb_one, sizeof(cdb_one), one, sizeof(one), dsm);
	CHECK(is_good(&out));
	fill_unmap(one, 0, 9);
	ident.sectors = 8;
	out = translate_param(&ident, cdb_one, sizeof(cdb_one), one, sizeof(one), dsm);
	CHECK(is_refused(&out, 0x21));

	ident = disk();
	out = translate_param(&ident, cdb, sizeof(cdb), param, sizeof(param), dsm);
	CHECK(is_refused(&out, 0x20));
}

static void test_unmap_lists(void)
{
	/* The length in the CDB and both lengths of the header; the buffer has 24 bytes. */
	static const struct {
		u8 list_len;
		u8 data_len;
		u8 desc_len;
		u8 asc;		/* 0: success without a command */
	} cases[] = {
		{ 0, 22, 16, 0 },		/* no list */
		{ 8, 6, 0, 0 },			/* no descriptors */
		{ 7, 22, 16, 0x26 },		/* a part of the header */
		{ 25, 22, 16, 0x26 },		/* a short buffer */
		{ 24, 22, 15, 0x26 },		/* a part of a descriptor */
		{ 24, 38, 32, 0x26 },		/* more descriptors than the list has */
		{ 24, 21, 16, 0x26 },		/* the two lengths do not agree */
	};
	static const u8 anchor[] = { 0x42, 1, 0, 0, 0, 0, 0, 0, 24, 0 };
	static const u8 many[] = { 0x42, 0, 0, 0, 0, 0, 0, 0x04, 0x18, 0 };
	/* 65 empty descriptors */
	static const u8 many_param[0x418] = { 0x04, 0x16, 0x04, 0x10 };
	struct pm8011_ata_ident ident = ssd();
	u8 dsm[PM8011_SATL_DSM_SIZE], param[24];
	struct outcome out;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		const u8 cdb[10] = { 0x42, 0, 0, 0, 0, 0, 0, 0, cases[i].list_len };

		fill_unmap(param, 0, 1);
		param[1] = cases[i].data_len;
		param[3] = cases[i].desc_len;
		out = translate_param(&ident, cdb, sizeof(cdb), param, sizeof(param), dsm);
		check(cases[i].asc ? is_refused(&out, cases[i].asc) : is_good(&out), "the parameter list", (int)i);
	}
	fill_unmap(param, 0, 1);
	out = translate_param(&ident, anchor, sizeof(anchor), param, sizeof(param), dsm);
	CHECK(is_refused(&out, 0x24));
	out = translate_param(&ident, many, sizeof(many), many_param, sizeof(many_param), dsm);
	CHECK(is_refused(&out, 0x26));
}

static void test_mode_sense(void)
{
	static const u8 caching_6[] = { 0x1a, 0, 0x08, 0, 255, 0 };
	static const u8 all_10[] = { 0x5a, 0x08, 0x3f, 0, 0, 0, 0, 0, 255, 0 };
	static const u8 header_only[] = { 0x1a, 0, 0x3f, 0, 4, 0 };
	static const u8 changeable[] = { 0x1a, 0x08, 0x48, 0, 255, 0 };
	static const u8 saved[] = { 0x1a, 0, 0xc8, 0, 255, 0 };
	static const u8 unknown_page[] = { 0x1a, 0, 0x02, 0, 255, 0 };
	static const u8 unknown_subpage[] = { 0x1a, 0, 0x08, 1, 255, 0 };
	static const u8 control_6[] = { 0x1a, 0x08, 0x0a, 0, 255, 0 };
	static const u8 exceptions_6[] = { 0x1a, 0x08, 0x1c, 0, 255, 0 };
	static const u8 all_changeable[] = { 0x1a, 0x08, 0x7f, 0, 255, 0 };
	/* The disk has more than 32 bits of sectors, so the descriptor has all ones. */
	static const u8 answer_6[32] = { 31, 0, 0x10, 8, 0xff, 0xff, 0xff, 0xff, 0, 0, 0x02, 0, 0x08, 0x12, 0x04 };
	static const u8 answer_10[52] = {
		0, 50, 0, 0x10, 0, 0, 0, 0,
		0x08, 0x12, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
		0x0a, 0x0a, 0x02, 0, 0, 0, 0, 0, 0xff, 0xff, 0, 0,
		0x1c, 0x0a, 0x08,
	};
	static const u8 answer_changeable[24] = { 23, 0, 0x10, 0, 0x08, 0x12, 0x04 };
	static const u8 answer_control[16] = { 15, 0, 0x10, 0, 0x0a, 0x0a, 0x02, 0, 0, 0, 0, 0, 0xff, 0xff };
	static const u8 answer_exceptions[16] = { 15, 0, 0x10, 0, 0x1c, 0x0a, 0x08 };
	struct pm8011_ata_ident ident = disk();
	struct pm8011_satl_reply reply;
	u8 resp[PM8011_SATL_RESP_SIZE];

	CHECK(emulate(&ident, caching_6, sizeof(caching_6), resp, &reply) == sizeof(answer_6));
	CHECK(memcmp(resp, answer_6, sizeof(answer_6)) == 0);
	CHECK(emulate(&ident, all_10, sizeof(all_10), resp, &reply) == sizeof(answer_10));
	CHECK(memcmp(resp, answer_10, sizeof(answer_10)) == 0);
	CHECK(emulate(&ident, header_only, sizeof(header_only), resp, &reply) == 4);
	CHECK(emulate(&ident, changeable, sizeof(changeable), resp, &reply) == sizeof(answer_changeable));
	CHECK(memcmp(resp, answer_changeable, sizeof(answer_changeable)) == 0);
	CHECK(emulate(&ident, control_6, sizeof(control_6), resp, &reply) == sizeof(answer_control));
	CHECK(memcmp(resp, answer_control, sizeof(answer_control)) == 0);
	CHECK(emulate(&ident, exceptions_6, sizeof(exceptions_6), resp, &reply) == sizeof(answer_exceptions));
	CHECK(memcmp(resp, answer_exceptions, sizeof(answer_exceptions)) == 0);
	/* Nothing but WCE may change. */
	CHECK(emulate(&ident, all_changeable, sizeof(all_changeable), resp, &reply) == 48);
	CHECK(resp[6] == 0x04 && resp[24] == 0x0a && resp[26] == 0 && resp[32] == 0 && resp[36] == 0x1c && resp[38] == 0);

	CHECK(emulate(&ident, saved, sizeof(saved), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x39, 0x00));
	CHECK(emulate(&ident, unknown_page, sizeof(unknown_page), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x24, 0x00));
	CHECK(emulate(&ident, unknown_subpage, sizeof(unknown_subpage), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x24, 0x00));

	/* Without the cache and without the queue there is neither WCE nor DPOFUA. */
	ident.write_cache = false;
	pm8011_ata_ident_disable_ncq(&ident);
	emulate(&ident, caching_6, sizeof(caching_6), resp, &reply);
	CHECK(resp[2] == 0x00 && resp[14] == 0x00);
	/* Without write_cache_supported, WCE is not reported as changeable. */
	ident.write_cache_supported = false;
	CHECK(emulate(&ident, changeable, sizeof(changeable), resp, &reply) == sizeof(answer_changeable));
	CHECK(resp[6] == 0x00);
}

static void test_mode_select(void)
{
	static const u8 cdb_6[] = { 0x15, 0x10, 0, 0, 32, 0 };
	static const u8 cdb_10[] = { 0x55, 0x10, 0, 0, 0, 0, 0, 0, 28, 0 };
	/* A block descriptor of 512-byte sectors and the page with WCE, then the header of 8 bytes and the page without */
	static const u8 param_on[32] = { 0, 0, 0, 8, 0, 0, 0, 0, 0, 0, 0x02, 0, 0x08, 0x12, 0x04 };
	static const u8 param_off[28] = { 0, 0, 0, 0, 0, 0, 0, 0, 0x08, 0x12 };
	static const u8 fis_on[PM8011_FIS_SIZE] = { 0x27, 0x80, 0xef, 0x02 };
	static const u8 fis_off[PM8011_FIS_SIZE] = { 0x27, 0x80, 0xef, 0x82 };
	/* The present values of the page Control, so there is nothing to do */
	static const u8 cdb_control[] = { 0x15, 0x10, 0, 0, 16, 0 };
	static const u8 param_control[16] = { 0, 0, 0, 0, 0x0a, 0x0a, 0x02, 0, 0, 0, 0, 0, 0xff, 0xff };
	static const u8 no_list[] = { 0x15, 0x10, 0, 0, 0, 0 };
	static const u8 save[] = { 0x15, 0x11, 0, 0, 32, 0 };
	static const u8 other_format[] = { 0x15, 0x00, 0, 0, 32, 0 };
	static const u8 revert[] = { 0x15, 0x12, 0, 0, 32, 0 };
	static const u8 reserved_bit[] = { 0x15, 0x30, 0, 0, 32, 0 };
	/* A byte of param_on that makes the list wrong */
	static const struct {
		u8 at;
		u8 value;
	} wrong[] = {
		{ 3, 7 },		/* the length of the block descriptor */
		{ 10, 0x10 },		/* sectors of 4096 bytes */
		{ 12, 0x02 },		/* a page the disk does not have */
		{ 12, 0x48 },		/* a subpage */
		{ 12, 0x88 },		/* PS, which only MODE SENSE has */
		{ 13, 0x11 },		/* the length of the page */
		{ 14, 0x05 },		/* RCD, which does not change */
		{ 31, 0x01 },		/* the last byte of the page */
	};
	static const u8 cut[] = { 0x15, 0x10, 0, 0, 31, 0 };
	static const u8 cut_header[] = { 0x15, 0x10, 0, 0, 3, 0 };
	static const u8 past_buffer[] = { 0x15, 0x10, 0, 0, 33, 0 };
	struct pm8011_ata_ident ident = disk();
	u8 dsm[PM8011_SATL_DSM_SIZE], param[32];
	struct outcome out;
	size_t i;

	out = translate_param(&ident, cdb_6, sizeof(cdb_6), param_on, sizeof(param_on), dsm);
	CHECK(out.action == PM8011_SATL_SEND && out.task.protocol == 4 && out.task.data_len == 0);
	CHECK(memcmp(out.task.fis, fis_on, sizeof(fis_on)) == 0);
	CHECK(out.task.update_write_cache == PM8011_SATL_WRITE_CACHE_ON && !out.task.use_dsm_buf);
	out = translate_param(&ident, cdb_10, sizeof(cdb_10), param_off, sizeof(param_off), dsm);
	CHECK(out.action == PM8011_SATL_SEND && memcmp(out.task.fis, fis_off, sizeof(fis_off)) == 0);
	CHECK(out.task.update_write_cache == PM8011_SATL_WRITE_CACHE_OFF);

	out = translate_param(&ident, cdb_control, sizeof(cdb_control), param_control, sizeof(param_control), dsm);
	CHECK(is_good(&out));
	out = translate_param(&ident, no_list, sizeof(no_list), param_on, 0, dsm);
	CHECK(is_good(&out));

	out = translate_param(&ident, save, sizeof(save), param_on, sizeof(param_on), dsm);
	CHECK(is_refused(&out, 0x39));
	out = translate_param(&ident, revert, sizeof(revert), param_on, sizeof(param_on), dsm);
	CHECK(is_refused(&out, 0x24));
	out = translate_param(&ident, reserved_bit, sizeof(reserved_bit), param_on, sizeof(param_on), dsm);
	CHECK(is_refused(&out, 0x24));
	out = translate_param(&ident, other_format, sizeof(other_format), param_on, sizeof(param_on), dsm);
	CHECK(is_refused(&out, 0x24));
	out = translate_param(&ident, cut, sizeof(cut), param_on, sizeof(param_on), dsm);
	CHECK(is_refused(&out, 0x26));
	out = translate_param(&ident, cut_header, sizeof(cut_header), param_on, sizeof(param_on), dsm);
	CHECK(is_refused(&out, 0x26));
	out = translate_param(&ident, past_buffer, sizeof(past_buffer), param_on, sizeof(param_on), dsm);
	CHECK(is_refused(&out, 0x26));
	for (i = 0; i < ARRAY_SIZE(wrong); i++) {
		memcpy(param, param_on, sizeof(param));
		param[wrong[i].at] = wrong[i].value;
		out = translate_param(&ident, cdb_6, sizeof(cdb_6), param, sizeof(param), dsm);
		check(is_refused(&out, 0x26), "a wrong list is refused", (int)i);
	}
	/* Without write_cache_supported, enabling WCE is refused and keeping WCE=0 is a no-op. */
	ident.write_cache_supported = false;
	ident.write_cache = false;
	out = translate_param(&ident, cdb_6, sizeof(cdb_6), param_on, sizeof(param_on), dsm);
	CHECK(is_refused(&out, 0x26));
	out = translate_param(&ident, cdb_10, sizeof(cdb_10), param_off, sizeof(param_off), dsm);
	CHECK(is_good(&out));
}

static void test_report_luns_and_request_sense(void)
{
	static const u8 luns[] = { 0xa0, 0, 0, 0, 0, 0, 0, 0, 0, 16, 0, 0 };
	static const u8 well_known[] = { 0xa0, 0, 1, 0, 0, 0, 0, 0, 0, 16, 0, 0 };
	static const u8 unknown[] = { 0xa0, 0, 3, 0, 0, 0, 0, 0, 0, 16, 0, 0 };
	static const u8 lun_0[16] = { 0, 0, 0, 8 };
	static const u8 fixed[] = { 0x03, 0, 0, 0, 252, 0 };
	static const u8 descriptor[] = { 0x03, 1, 0, 0, 252, 0 };
	static const u8 no_sense[18] = { 0x70, 0, 0, 0, 0, 0, 0, 10 };
	struct pm8011_ata_ident ident = disk();
	struct pm8011_satl_reply reply;
	u8 resp[PM8011_SATL_RESP_SIZE];

	CHECK(emulate(&ident, luns, sizeof(luns), resp, &reply) == 16);
	CHECK(reply.status == GOOD && memcmp(resp, lun_0, sizeof(lun_0)) == 0);
	CHECK(emulate(&ident, well_known, sizeof(well_known), resp, &reply) == 8 && resp[3] == 0);
	CHECK(emulate(&ident, unknown, sizeof(unknown), resp, &reply) == 0);
	CHECK(has_sense(&reply, 0x05, 0x24, 0x00));

	CHECK(emulate(&ident, fixed, sizeof(fixed), resp, &reply) == 18);
	CHECK(reply.status == GOOD && memcmp(resp, no_sense, sizeof(no_sense)) == 0);
	CHECK(emulate(&ident, descriptor, sizeof(descriptor), resp, &reply) == 8 && resp[0] == 0x72);
}

/* The commands of `smartctl -a` */
static void test_passthrough(void)
{
	/* SMART READ DATA: PIO in, one block by the count */
	static const u8 smart_read[] = { 0x85, 0x08, 0x0e, 0, 0xd0, 0, 1, 0, 0, 0, 0x4f, 0, 0xc2, 0, 0xb0, 0 };
	static const u8 smart_read_12[] = { 0xa1, 0x08, 0x0e, 0xd0, 1, 0, 0x4f, 0xc2, 0, 0xb0, 0, 0 };
	/* SMART RETURN STATUS: no data, CK_COND */
	static const u8 smart_status[] = { 0x85, 0x06, 0x20, 0, 0xda, 0, 0, 0, 0, 0, 0x4f, 0, 0xc2, 0x10, 0xb0, 0 };
	/* READ LOG DMA EXT of 2 sectors: DMA by T_DIR, 48 bits */
	static const u8 read_log[] = {
		0x85, 0x0d, 0x0e, 0x12, 0x34, 0x00, 0x02, 0x24, 0x04, 0x35, 0x15, 0x46, 0x26, 0x40, 0x47, 0,
	};
	/* The same registers without EXTEND: the high halves are not taken */
	static const u8 not_extended[] = {
		0x85, 0x0c, 0x0e, 0x12, 0x34, 0x01, 0x02, 0x24, 0x04, 0x35, 0x15, 0x46, 0x26, 0x40, 0xc8, 0,
	};
	static const u8 smart_read_fis[PM8011_FIS_SIZE] = { 0x27, 0x80, 0xb0, 0xd0, 0, 0x4f, 0xc2, 0, 0, 0, 0, 0, 1 };
	static const u8 smart_status_fis[PM8011_FIS_SIZE] = { 0x27, 0x80, 0xb0, 0xda, 0, 0x4f, 0xc2 };
	static const u8 read_log_fis[PM8011_FIS_SIZE] = {
		0x27, 0x80, 0x47, 0x34, 0x04, 0x15, 0x26, 0x40, 0x24, 0x35, 0x46, 0x12, 0x02,
	};
	static const u8 not_extended_fis[PM8011_FIS_SIZE] = {
		0x27, 0x80, 0xc8, 0x34, 0x04, 0x15, 0x26, 0x40, 0, 0, 0, 0, 0x02,
	};
	const enum pm8011_satl_dir from = PM8011_SATL_DIR_FROM_DEVICE;
	struct pm8011_ata_ident ident = disk();
	struct outcome out;

	out = translate(&ident, smart_read, sizeof(smart_read), 512, from, PM8011_SATL_NO_TAG);
	CHECK(out.action == PM8011_SATL_SEND && out.task.protocol == 5);
	CHECK(memcmp(out.task.fis, smart_read_fis, PM8011_FIS_SIZE) == 0);
	CHECK(out.task.data_len == 512 && out.task.dir == from);
	CHECK(out.task.passthrough && !out.task.ck_cond && !out.task.extend);

	out = translate(&ident, smart_read_12, sizeof(smart_read_12), 512, from, PM8011_SATL_NO_TAG);
	CHECK(out.action == PM8011_SATL_SEND && out.task.protocol == 5 && out.task.data_len == 512);
	CHECK(memcmp(out.task.fis, smart_read_fis, PM8011_FIS_SIZE) == 0);

	out = NO_DATA(&ident, smart_status);
	CHECK(out.action == PM8011_SATL_SEND && out.task.protocol == 4 && out.task.ck_cond);
	CHECK(memcmp(out.task.fis, smart_status_fis, PM8011_FIS_SIZE) == 0);

	out = translate(&ident, read_log, sizeof(read_log), 1024, from, PM8011_SATL_NO_TAG);
	CHECK(out.action == PM8011_SATL_SEND && out.task.protocol == 6 && out.task.extend);
	CHECK(memcmp(out.task.fis, read_log_fis, PM8011_FIS_SIZE) == 0);
	CHECK(out.task.data_len == 1024 && out.task.dir == from);

	out = translate(&ident, not_extended, sizeof(not_extended), 1024, from, PM8011_SATL_NO_TAG);
	CHECK(out.action == PM8011_SATL_SEND && !out.task.extend && out.task.data_len == 1024);
	CHECK(memcmp(out.task.fis, not_extended_fis, PM8011_FIS_SIZE) == 0);
}

/* SET FEATURES of `hdparm -W` changes the cache without MODE SELECT. */
static void test_passthrough_write_cache(void)
{
	static const struct {
		u8 command;
		u8 feature;
		enum pm8011_satl_write_cache expected;
	} cases[] = {
		{ 0xef, 0x02, PM8011_SATL_WRITE_CACHE_ON },
		{ 0xef, 0x82, PM8011_SATL_WRITE_CACHE_OFF },
		{ 0xef, 0xaa, PM8011_SATL_WRITE_CACHE_KEEP },	/* the read look-ahead */
		{ 0xb0, 0x02, PM8011_SATL_WRITE_CACHE_KEEP },	/* another command */
	};
	struct pm8011_ata_ident ident = disk();
	struct outcome out;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		const u8 cdb_16[16] = { 0x85, 3 << 1, 0, 0, cases[i].feature, [14] = cases[i].command };
		const u8 cdb_12[12] = { 0xa1, 3 << 1, 0, cases[i].feature, [9] = cases[i].command };

		out = NO_DATA(&ident, cdb_16);
		check(out.action == PM8011_SATL_SEND && out.task.update_write_cache == cases[i].expected,
		      "the cache after the command of 16 bytes", (int)i);
		out = NO_DATA(&ident, cdb_12);
		check(out.action == PM8011_SATL_SEND && out.task.update_write_cache == cases[i].expected,
		      "the cache after the command of 12 bytes", (int)i);
	}
}

/* An answer goes only to a buffer that is mapped for it. */
static void test_emulated_direction(void)
{
	static const u8 cdbs[][16] = {
		{ 0x12, 0, 0, 0, 96 },				/* INQUIRY */
		{ 0x03, 0, 0, 0, 18 },				/* REQUEST SENSE */
		{ 0x1a, 0, 0x08, 0, 255 },			/* MODE SENSE(6) */
		{ 0x5a, 0, 0x08, 0, 0, 0, 0, 0, 255 },		/* MODE SENSE(10) */
		{ 0x25 },					/* READ CAPACITY(10) */
		{ 0x9e, 0x10, [13] = 32 },			/* READ CAPACITY(16) */
		{ 0xa0, 0, 0, 0, 0, 0, 0, 0, 0, 16 },		/* REPORT LUNS */
	};
	struct pm8011_ata_ident ident = disk();
	struct outcome out;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(cdbs); i++) {
		out = translate(&ident, cdbs[i], sizeof(cdbs[i]), 255, PM8011_SATL_DIR_TO_DEVICE, PM8011_SATL_NO_TAG);
		check(is_refused(&out, 0x24), "a buffer to the device is refused", (int)i);
		out = translate(&ident, cdbs[i], sizeof(cdbs[i]), 255, PM8011_SATL_DIR_NONE, PM8011_SATL_NO_TAG);
		check(is_refused(&out, 0x24), "a buffer without a direction is refused", (int)i);
		out = translate(&ident, cdbs[i], sizeof(cdbs[i]), 255, PM8011_SATL_DIR_FROM_DEVICE, PM8011_SATL_NO_TAG);
		check(out.action == PM8011_SATL_EMULATE, "a buffer from the device is accepted", (int)i);
		out = translate(&ident, cdbs[i], sizeof(cdbs[i]), 0, PM8011_SATL_DIR_NONE, PM8011_SATL_NO_TAG);
		check(out.action == PM8011_SATL_EMULATE, "no buffer is accepted", (int)i);
	}
}

static void test_passthrough_lengths(void)
{
	/* Byte 1 is the protocol << 1, byte 2 how to find the length; FEATURES is 3 and COUNT is 2. */
	static const struct {
		u8 protocol;
		u8 how;
		u32 buf_len;
		u32 data_len;	/* 0: the command is refused */
		enum pm8011_satl_dir dir;
	} cases[] = {
		{ 4 << 1, 0x02, 4096, 2, PM8011_SATL_DIR_FROM_DEVICE },		/* bytes by COUNT */
		{ 4 << 1, 0x05, 4096, 1536, PM8011_SATL_DIR_FROM_DEVICE },	/* blocks by FEATURES */
		{ 4 << 1, 0x16, 8192, 8192, PM8011_SATL_DIR_FROM_DEVICE },	/* logical sectors by COUNT */
		{ 4 << 1, 0x03, 700, 700, PM8011_SATL_DIR_FROM_DEVICE },	/* the length of the buffer */
		{ 5 << 1, 0x06, 1024, 1024, PM8011_SATL_DIR_TO_DEVICE },	/* PIO out */
		{ 6 << 1, 0x06, 1024, 1024, PM8011_SATL_DIR_TO_DEVICE },	/* DMA by T_DIR */
		{ 11 << 1, 0x06, 1024, 1024, PM8011_SATL_DIR_TO_DEVICE },	/* UDMA out */
		{ 10 << 1, 0x06, 1024, 1024, PM8011_SATL_DIR_FROM_DEVICE },	/* UDMA in */
		{ 4 << 1, 0x06, 1023, 0, PM8011_SATL_DIR_FROM_DEVICE },		/* a short buffer */
		{ 4 << 1, 0x00, 1024, 0, PM8011_SATL_DIR_FROM_DEVICE },		/* no length */
		{ 5 << 1, 0x06, 1024, 0, PM8011_SATL_DIR_FROM_DEVICE },		/* the other direction */
		{ 0 << 1, 0x00, 1024, 0, PM8011_SATL_DIR_FROM_DEVICE },		/* hard reset */
		{ 12 << 1, 0x06, 1024, 0, PM8011_SATL_DIR_FROM_DEVICE },	/* FPDMA */
	};
	struct pm8011_ata_ident ident = disk();
	struct outcome out;
	size_t i;

	ident.sector_size = 4096;
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		const u8 cdb[16] = { 0x85, cases[i].protocol, cases[i].how, 0, 3, 0, 2 };

		out = translate(&ident, cdb, sizeof(cdb), cases[i].buf_len, cases[i].dir, PM8011_SATL_NO_TAG);
		if (cases[i].data_len)
			check(out.action == PM8011_SATL_SEND && out.task.data_len == cases[i].data_len,
			      "the length", (int)i);
		else
			check(is_refused(&out, 0x24), "the command is refused", (int)i);
	}

	/* T_LENGTH=2, BYTE_BLOCK=1, COUNT=0: 256 sectors in 28-bit, 65536 sectors in 48-bit (EXTEND=1). */
	{
		static const u8 cnt0_28[] = { 0x85, 4 << 1, 0x0e, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x20, 0 };
		static const u8 cnt0_28_log[] = { 0x85, 4 << 1, 0x1e, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x20, 0 };
		static const u8 cnt0_48[] = { 0x85, (4 << 1) | 1, 0x0e, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x24, 0 };
		static const u8 cnt0_bytes[] = { 0x85, 4 << 1, 0x0a, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x20, 0 };
		static const u8 multi_16[] = { 0x85, 0x20 | (4 << 1), 0x0e, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0xc4, 0 };
		static const u8 multi_12[] = { 0xa1, 0x40 | (4 << 1), 0x0e, 0, 1, 0, 0, 0, 0, 0xc4, 0, 0 };
		const enum pm8011_satl_dir from = PM8011_SATL_DIR_FROM_DEVICE;

		out = translate(&ident, cnt0_28, sizeof(cnt0_28), 256 * 512, from, PM8011_SATL_NO_TAG);
		CHECK(out.action == PM8011_SATL_SEND && out.task.data_len == 256 * 512);
		out = translate(&ident, cnt0_28_log, sizeof(cnt0_28_log), 256 * 4096, from, PM8011_SATL_NO_TAG);
		CHECK(out.action == PM8011_SATL_SEND && out.task.data_len == 256 * 4096);
		out = translate(&ident, cnt0_48, sizeof(cnt0_48), 65536 * 512, from, PM8011_SATL_NO_TAG);
		CHECK(out.action == PM8011_SATL_SEND && out.task.data_len == 65536 * 512);
		out = translate(&ident, cnt0_bytes, sizeof(cnt0_bytes), 512, from, PM8011_SATL_NO_TAG);
		CHECK(is_refused(&out, 0x24));
		/* Non-zero MULTIPLE_COUNT is refused on both 12-byte and 16-byte pass-through. */
		out = translate(&ident, multi_16, sizeof(multi_16), 512, from, PM8011_SATL_NO_TAG);
		CHECK(is_refused(&out, 0x24));
		out = translate(&ident, multi_12, sizeof(multi_12), 512, from, PM8011_SATL_NO_TAG);
		CHECK(is_refused(&out, 0x24));
	}
}

static void test_passthrough_sense(void)
{
	static const u8 fis[PM8011_FIS_SIZE] = {
		0x34, 0x40, 0x50, 0x00, 0x01, 0xf4, 0x2c, 0xa0, 0x02, 0x03, 0x04, 0x00, 0x05, 0x06,
	};
	static const u8 status_sense[] = {
		0x72, 0x01, 0x00, 0x1d, 0, 0, 0, 14,
		0x09, 0x0c, 0x00, 0x00, 0x00, 0x05, 0x00, 0x01, 0x00, 0xf4, 0x00, 0x2c, 0xa0, 0x50,
	};
	static const u8 extended_sense[] = {
		0x72, 0x01, 0x00, 0x1d, 0, 0, 0, 14,
		0x09, 0x0c, 0x01, 0x00, 0x06, 0x05, 0x02, 0x01, 0x03, 0xf4, 0x04, 0x2c, 0xa0, 0x50,
	};
	static const u8 aborted_sense[] = {
		0x72, 0x0b, 0x00, 0x00, 0, 0, 0, 14,
		0x09, 0x0c, 0x00, 0x04, 0x00, 0x05, 0x00, 0x01, 0x00, 0xf4, 0x00, 0x2c, 0xa0, 0x51,
	};
	struct pm8011_satl_task task = { .passthrough = true, .ck_cond = true };
	struct pm8011_satl_reply reply;
	u8 failed[PM8011_FIS_SIZE];

	pm8011_satl_complete(&task, fis, &reply);
	CHECK(reply.status == CHECK_CONDITION && reply.sense_len == 22);
	CHECK(memcmp(reply.sense, status_sense, sizeof(status_sense)) == 0);

	task.extend = true;
	pm8011_satl_complete(&task, fis, &reply);
	CHECK(memcmp(reply.sense, extended_sense, sizeof(extended_sense)) == 0);

	/* An error returns the registers without CK_COND, success does not. */
	task.extend = false;
	task.ck_cond = false;
	memcpy(failed, fis, sizeof(failed));
	failed[2] = 0x51;
	failed[3] = 0x04;
	pm8011_satl_complete(&task, failed, &reply);
	CHECK(reply.status == CHECK_CONDITION && reply.sense_len == 22);
	CHECK(memcmp(reply.sense, aborted_sense, sizeof(aborted_sense)) == 0);
	pm8011_satl_complete(&task, fis, &reply);
	CHECK(reply.status == GOOD && reply.sense_len == 0);

	/* PIO Data-In with CK_COND has no trailing D2H FIS on SATA: synthesized DRDY|DSC (0x50) yields valid return sense. */
	{
		static const u8 pio_in_sense[] = {
			0x72, 0x01, 0x00, 0x1d, 0, 0, 0, 14,
			0x09, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50,
		};
		struct pm8011_satl_task pio_task = {
			.protocol = PM8011_STP_PIO,
			.dir = PM8011_SATL_DIR_FROM_DEVICE,
			.passthrough = true,
			.ck_cond = true,
		};
		u8 synth[PM8011_FIS_SIZE];

		pm8011_satl_make_fis(synth, 0x50, 0x00);
		pm8011_satl_complete(&pio_task, synth, &reply);
		CHECK(reply.status == CHECK_CONDITION && reply.sense_len == 22);
		CHECK(memcmp(reply.sense, pio_in_sense, sizeof(pio_in_sense)) == 0);
	}
}

static void test_ata_errors(void)
{
	static const struct {
		u8 status;
		u8 error;
		u8 key;
		u8 asc;
		u8 ascq;
	} cases[] = {
		{ 0x51, 0x04, 0x0b, 0x00, 0x00 },	/* ABRT */
		{ 0x51, 0x10, 0x05, 0x21, 0x00 },	/* IDNF */
		{ 0x51, 0x14, 0x05, 0x21, 0x00 },	/* IDNF with ABRT */
		{ 0x51, 0x40, 0x03, 0x11, 0x00 },	/* UNC */
		{ 0x51, 0x80, 0x03, 0x11, 0x04 },	/* BBK */
		{ 0x51, 0x84, 0x0b, 0x47, 0x03 },	/* ICRC */
		{ 0x51, 0x01, 0x03, 0x13, 0x00 },	/* AMNF */
		{ 0x51, 0x20, 0x06, 0x28, 0x00 },	/* MC */
		{ 0x51, 0x08, 0x06, 0x5a, 0x01 },	/* MCR */
		{ 0x51, 0x02, 0x02, 0x3a, 0x00 },	/* NM */
		{ 0x51, 0x00, 0x0b, 0x00, 0x00 },	/* no cause */
		{ 0x71, 0x04, 0x04, 0x44, 0x00 },	/* device fault */
	};
	const struct pm8011_satl_task task = { .passthrough = false };
	struct pm8011_satl_reply reply;
	u8 fis[PM8011_FIS_SIZE];
	size_t i;

	/* The disk has sent no FIS: the LBA is not known. */
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		pm8011_satl_make_fis(fis, cases[i].status, cases[i].error);
		pm8011_satl_complete(&task, fis, &reply);
		check(has_sense(&reply, cases[i].key, cases[i].asc, cases[i].ascq), "the sense data", (int)i);
		check(reply.sense[0] == 0x70, "there is no LBA", (int)i);
	}
}

static void test_ata_error_with_lba(void)
{
	static const u8 near[PM8011_FIS_SIZE] = { 0x34, 0x40, 0x51, 0x40, 0x04, 0x03, 0x02, 0x40, 0x01 };
	static const u8 far[PM8011_FIS_SIZE] = { 0x34, 0x40, 0x51, 0x40, 0x04, 0x03, 0x02, 0x40, 0x01, 0x05, 0x06 };
	static const u8 aborted[PM8011_FIS_SIZE] = { 0x34, 0x40, 0x51, 0x04, 0x04, 0x03, 0x02, 0x40, 0x01 };
	static const u8 near_sense[18] = { 0xf0, 0, 0x03, 0x01, 0x02, 0x03, 0x04, 10, 0, 0, 0, 0, 0x11 };
	static const u8 far_sense[] = {
		0x72, 0x03, 0x11, 0x00, 0, 0, 0, 12, 0x00, 0x0a, 0x80, 0, 0, 0, 0x06, 0x05, 0x01, 0x02, 0x03, 0x04,
	};
	struct pm8011_satl_reply reply;

	pm8011_satl_ata_error_to_sense(near, &reply);
	CHECK(reply.sense_len == 18 && memcmp(reply.sense, near_sense, sizeof(near_sense)) == 0);
	pm8011_satl_ata_error_to_sense(far, &reply);
	CHECK(reply.sense_len == 20 && memcmp(reply.sense, far_sense, sizeof(far_sense)) == 0);
	pm8011_satl_ata_error_to_sense(aborted, &reply);
	CHECK(has_sense(&reply, 0x0b, 0x00, 0x00) && reply.sense[0] == 0x70);
}

static void test_wrong_cdbs(void)
{
	static const u8 unknown[] = { 0xa3, 0x0c, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	static const u8 cut[] = { 0x88, 0, 0, 0, 0, 0 };
	struct pm8011_ata_ident ident = disk();
	struct outcome out;

	out = NO_DATA(&ident, unknown);
	CHECK(is_refused(&out, 0x20));
	out = NO_DATA(&ident, cut);
	CHECK(is_refused(&out, 0x24));
	out = translate(&ident, cut, 0, 0, PM8011_SATL_DIR_NONE, PM8011_SATL_NO_TAG);
	CHECK(is_refused(&out, 0x20));
}

int main(void)
{
	test_ident();
	test_ident_variants();
	test_ident_refusals();
	test_write_cache_state();
	test_standard_inquiry();
	test_vpd_pages();
	test_block_vpd_pages();
	test_read_write();
	test_read_write_limits();
	test_queueable();
	test_read_capacity();
	test_commands_without_data();
	test_unmap();
	test_unmap_lists();
	test_mode_sense();
	test_mode_select();
	test_report_luns_and_request_sense();
	test_passthrough();
	test_passthrough_write_cache();
	test_emulated_direction();
	test_passthrough_lengths();
	test_passthrough_sense();
	test_ata_errors();
	test_ata_error_with_lba();
	test_wrong_cdbs();

	if (failures) {
		fprintf(stderr, "test_satl: %u checks failed\n", failures);
		return 1;
	}
	puts("test_satl: ok");
	return 0;
}
