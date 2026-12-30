// SPDX-License-Identifier: GPL-2.0-only
/*
 * The userspace test of pm8011_proto.h and pm8011_uapi.h: `make test-abi`.
 *
 * The header itself asserts every size and offset at build time. The test compares the bytes of filled structures with
 * the images of the Rust tests in driver/protocol/src/{cfg,flash,log,queue,sas}.rs: a pair of fields swapped on one side
 * only, which no assertion of one language sees, fails here or there.
 */
#include "../pm8011_proto.h"
#include "../pm8011_uapi.h"

#include <endian.h>
#include <stdio.h>
#include <string.h>

#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))

static unsigned int failures;

static void check(bool ok, const char *what, int line)
{
	if (ok)
		return;
	fprintf(stderr, "%s:%d: %s\n", __FILE__, line, what);
	failures++;
}

#define CHECK(expr) check((expr), #expr, __LINE__)

/* A part of the image of a structure; what no part covers is zero. */
struct part {
	size_t offset;
	size_t len;
	const char *bytes;
};

#define PART(offset, literal) { (offset), sizeof(literal) - 1, (literal) }

static bool has_image(const void *object, size_t size, const struct part *parts, size_t count)
{
	unsigned char image[512] = { 0 };
	size_t i;

	if (size > sizeof(image))
		return false;
	for (i = 0; i < count; i++) {
		if (parts[i].offset > size || parts[i].len > size - parts[i].offset)
			return false;
		memcpy(image + parts[i].offset, parts[i].bytes, parts[i].len);
	}
	return memcmp(object, image, size) == 0;
}

static void test_cfg_table_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "PM8011H\0"),
		PART(0x08, "\x02\x01\x04\x03\x08\x07\x06\x05"),
		PART(0x10, "\x0c\x0b\x0a\x09"),
		PART(0x18, "\x18\x17\x16\x15\x14\x13\x12\x11"),
		PART(0x20, "\x22\x21\x24\x23\x26\x25\x28\x27"),
		PART(0x28, "\x2c\x2b\x2a\x29\x34\x33\x32\x31"),
		PART(0x30, "\x38\x37\x36\x35\x3c\x3b\x3a\x39"),
		PART(0x38, "\x48\x47\x46\x45\x44\x43\x42\x41"),
		PART(0x40, "\x4a\x49\x4c\x4b\x4e\x4d"),
		PART(0x48, "\x52\x51\x50\x4f\x56\x55\x54\x53"),
		PART(0x80, "\x52\x51\x54\x53"),
		PART(0x88, "\x68\x67\x66\x65\x64\x63\x62\x61"),
		PART(0x90, "\x72\x71\x74\x73"),
		PART(0x98, "\x88\x87\x86\x85\x84\x83\x82\x81"),
		PART(0xa0, "\x94\x93\x92\x91\x98\x97\x96\x95"),
		PART(0xf0, "\xa4\xa3\xa2\xa1\xa8\xa7\xa6\xa5"),
	};
	struct pm8011_cfg_table table = {
		.proto_major = htole16(0x0102),
		.proto_minor = htole16(0x0304),
		.fw_version = htole32(0x05060708),
		.asic_rev = htole32(0x090a0b0c),
		.capabilities = htole64(0x1112131415161718),
		.max_queues = htole16(0x2122),
		.max_queue_depth = htole16(0x2324),
		.max_sgl_entries = htole16(0x2526),
		.max_phys = htole16(0x2728),
		.max_transfer_bytes = htole32(0x292a2b2c),
		.heartbeat = htole32(0x31323334),
		.active_state = htole32(0x35363738),
		.last_error = htole32(0x393a3b3c),
		.sas_wwn = htole64(0x4142434445464748),
		.subsys_vendor = htole16(0x494a),
		.subsys_device = htole16(0x4b4c),
		.board_id = htole16(0x4d4e),
		.log_offset = htole32(0x4f505152),
		.log_size = htole32(0x53545556),
		.host_proto_major = htole16(0x5152),
		.host_proto_minor = htole16(0x5354),
		.host_features = htole64(0x6162636465666768),
		.num_queues = htole16(0x7172),
		.queue_depth = htole16(0x7374),
		.queue_desc_addr = htole64(0x8182838485868788),
		.host_page_size = htole32(0x91929394),
		.cmd_timeout_ms = htole32(0x95969798),
		.emergency_magic = htole32(0xa1a2a3a4),
		.emergency_bank = htole32(0xa5a6a7a8),
	};

	CHECK(sizeof(PM8011_SIGNATURE) == PM8011_SIGNATURE_LEN);
	memcpy(table.signature, PM8011_SIGNATURE, PM8011_SIGNATURE_LEN);
	CHECK(has_image(&table, sizeof(table), parts, ARRAY_SIZE(parts)));
}

static void test_queue_desc_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x08\x07\x06\x05\x04\x03\x02\x01"),
		PART(0x08, "\x18\x17\x16\x15\x14\x13\x12\x11"),
		PART(0x10, "\x22\x21\x24\x23\x34\x33\x32\x31"),
	};
	const struct pm8011_queue_desc desc = {
		.sq_dma_addr = htole64(0x0102030405060708),
		.cq_dma_addr = htole64(0x1112131415161718),
		.depth = htole16(0x2122),
		.msix_vector = htole16(0x2324),
		.flags = htole32(0x31323334),
	};

	CHECK(has_image(&desc, sizeof(desc), parts, ARRAY_SIZE(parts)));
}

static void test_identify_data_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x02\x01\x04\x03\x08\x07\x06\x05"),
		PART(0x08, "\x0c\x0b\x0a\x09\x10\x0f\x0e\x0d"),
		PART(0x10, "\x18\x17\x16\x15\x14\x13\x12\x11"),
		PART(0x18, "\x48\x47\x46\x45\x44\x43\x42\x41"),
		PART(0x20, "\x54\x53\x52\x51\x58\x57\x56\x55"),
		PART(0x28, "\x62\x61\x64\x63\x66\x65\x68\x67"),
		PART(0x30, "\x6a\x69\x6c\x6b"),
		PART(0x40, "P410i"),
		PART(0x7f, "x"),
	};
	struct pm8011_identify_data data = {
		.proto_major = htole16(0x0102),
		.proto_minor = htole16(0x0304),
		.fw_version = htole32(0x05060708),
		.asic_rev = htole32(0x090a0b0c),
		.ddr_size_mib = htole32(0x0d0e0f10),
		.capabilities = htole64(0x1112131415161718),
		.sas_wwn = htole64(0x4142434445464748),
		.phy_present_mask = htole32(0x51525354),
		.phy_enabled_mask = htole32(0x55565758),
		.pci_vendor = htole16(0x6162),
		.pci_device = htole16(0x6364),
		.subsys_vendor = htole16(0x6566),
		.subsys_device = htole16(0x6768),
		.board_id = htole16(0x696a),
		.max_phys = htole16(0x6b6c),
		.model = "P410i",
	};

	data.fw_build[31] = 'x';
	CHECK(has_image(&data, sizeof(data), parts, ARRAY_SIZE(parts)));
}

static void test_sqe_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x03\x00\x03\x00\x04\x03\x02\x01"),
		PART(0x08, "\x06\x05\x08\x07\x00\x10\x00\x00"),
		PART(0x10, "\x88\x77\x66\x55\x44\x33\x22\x11"),
		PART(0x18, "\x00\xff\xee\xdd\xcc\xbb\xaa\x99"),
		PART(0x3f, "\x5a"),
	};
	struct pm8011_sqe sqe = {
		.opcode = htole16(PM8011_OP_ECHO_DMA),
		.flags = htole16(PM8011_SQE_DIR_BIDIR),
		.tag = htole32(0x01020304),
		.target_id = htole16(0x0506),
		.sgl_count = htole16(0x0708),
		.data_len = htole32(0x1000),
		.sgl_addr = htole64(0x1122334455667788),
		.aux_addr = htole64(0x99aabbccddeeff00),
	};

	sqe.cmd[31] = 0x5a;
	CHECK(has_image(&sqe, sizeof(sqe), parts, ARRAY_SIZE(parts)));
}

static void test_echo_params_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x10\x0f\x0e\x0d\x04\x03\x02\x01"),
	};
	const struct pm8011_echo_params params = {
		.seed = htole32(0x0d0e0f10),
		.flags = htole32(0x01020304),
	};

	CHECK(has_image(&params, sizeof(params), parts, ARRAY_SIZE(parts)));
}

static void test_cqe_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x04\x03\x02\x01\x06\x05\x13\x00"),
		PART(0x08, "\x26\x39\xf4\xcb\x0a\x09\x08\x07"),
	};
	const struct pm8011_cqe cqe = {
		.tag = htole32(0x01020304),
		.sq_head = htole16(0x0506),
		.status = htole16(0x0013),
		.residual = htole32(0xcbf43926),
		.detail = htole32(0x0708090a),
	};

	CHECK(has_image(&cqe, sizeof(cqe), parts, ARRAY_SIZE(parts)));
	CHECK(pm8011_cqe_status(le16toh(cqe.status)) == PM8011_SC_ABORTED);
	CHECK(pm8011_cqe_phase(le16toh(cqe.status)) == 1);
}

static void test_sgl_entry_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x88\x77\x66\x55\x44\x33\x22\x11"),
		PART(0x08, "\xff\xff\xff\x00\x00\x00\x00\x40"),
	};
	const struct pm8011_sgl_entry entry = {
		.addr_lo = htole32(0x55667788),
		.addr_hi = htole32(0x11223344),
		.len = htole32(PM8011_SGL_MAX_LEN),
		.flags = htole32(PM8011_SGL_LAST),
	};

	CHECK(has_image(&entry, sizeof(entry), parts, ARRAY_SIZE(parts)));
	CHECK(PM8011_SGL_CHAIN == 0x80000000u);
}

static void test_phy_info_image(void)
{
	static const struct part entry_parts[] = {
		PART(0x00, "\x03\x02\x0a\x01\x02\x01\x04\x03"),
		PART(0x08, "\x18\x17\x16\x15\x14\x13\x12\x11"),
		PART(0x10, "\x24\x23\x22\x21\x28\x27\x26\x25"),
		PART(0x18, "\x2c\x2b\x2a\x29\x30\x2f\x2e\x2d"),
		PART(0x20, "\x34"),
		PART(0x33, "\x5a\x02\x0f"),
		PART(0x36, "\x05\x1d\xff\x1f\xe0\x0f"),
	};
	static const struct part table_parts[] = {
		PART(0x040, "\x01"),
		PART(0x1c0, "\x07"),
		PART(0x1c6, "\xff\xff"),
	};
	struct pm8011_phy_info_entry entry = {
		.phy_id = 3,
		.link_state = PM8011_LINK_UP,
		.link_rate = PM8011_RATE_6_0_GBPS,
		.protocol = PM8011_PHY_PROTO_SATA,
		.flags = htole16(0x0102),
		.itct_handle = htole16(0x0304),
		.attached_sas_addr = htole64(0x1112131415161718),
		.invalid_dword_count = htole32(0x21222324),
		.running_disparity_count = htole32(0x25262728),
		.loss_of_sync_count = htole32(0x292a2b2c),
		.phy_reset_failed_count = htole32(0x2d2e2f30),
		.port_id = 2,
		.port_phy_mask = 0x0f,
		.dfe_state = PM8011_DFE_DONE,
		.dfe_ctle_gain = 0x1d,
		.dfe_pi_offset = -1,
		.dfe_dlev = 31,
		.dfe_h1 = -32,
		.dfe_h2 = 15,
	};
	struct pm8011_phy_info_table table;

	entry.sata_sig_fis[0] = PM8011_FIS_REG_D2H;
	entry.sata_sig_fis[19] = 0x5a;
	CHECK(has_image(&entry, sizeof(entry), entry_parts, ARRAY_SIZE(entry_parts)));

	memset(&table, 0, sizeof(table));
	table.entries[1].phy_id = 1;
	table.entries[7].phy_id = 7;
	table.entries[7].itct_handle = htole16(PM8011_NO_HANDLE);
	CHECK(has_image(&table, sizeof(table), table_parts, ARRAY_SIZE(table_parts)));
}

/* The column dfe of phy_info in sysfs */
static void test_format_dfe(void)
{
	static const struct {
		struct pm8011_phy_info_entry entry;
		bool has_dfe;
		const char *text;
	} cases[] = {
		{ { .dfe_state = PM8011_DFE_IDLE }, true, "idle" },
		{ { .dfe_state = PM8011_DFE_ARMED_6G }, true, "armed" },
		{ { .dfe_state = PM8011_DFE_CTLE_PHASE }, true, "ctle" },
		{ { .dfe_state = PM8011_DFE_SAT_RECOVERY }, true, "sat" },
		{ { .dfe_state = PM8011_DFE_NORMAL_SETTLE }, true, "settle" },
		{ { .dfe_state = PM8011_DFE_DONE }, true, "done" },
		{ { .dfe_state = 6 }, true, "unknown" },
		/* An amplitude that is not measured is no parameter. */
		{ { .dfe_dlev = PM8011_NO_DLEV }, true, "idle" },
		{ { .dfe_state = PM8011_DFE_ARMED_6G, .dfe_dlev = PM8011_NO_DLEV }, true, "armed" },
		{ { .dfe_state = PM8011_DFE_DONE, .dfe_ctle_gain = 0x0a, .dfe_dlev = PM8011_NO_DLEV }, true,
		  "done ctle=0x0a pi=0 dlev=- h1=0 h2=0" },
		{ { .dfe_state = PM8011_DFE_DONE, .dfe_ctle_gain = 0x1d, .dfe_pi_offset = -1, .dfe_dlev = 31,
		    .dfe_h1 = -32, .dfe_h2 = 15 }, true, "done ctle=0x1d pi=-1 dlev=31 h1=-32 h2=15" },
		/* Each parameter alone brings all of them. */
		{ { .dfe_state = PM8011_DFE_ARMED_6G, .dfe_dlev = 7 }, true, "armed ctle=0x00 pi=0 dlev=7 h1=0 h2=0" },
		{ { .dfe_state = PM8011_DFE_ARMED_6G, .dfe_pi_offset = -1 }, true,
		  "armed ctle=0x00 pi=-1 dlev=0 h1=0 h2=0" },
		{ { .dfe_state = PM8011_DFE_ARMED_6G, .dfe_h1 = -32 }, true,
		  "armed ctle=0x00 pi=0 dlev=0 h1=-32 h2=0" },
		{ { .dfe_state = PM8011_DFE_ARMED_6G, .dfe_h2 = 15 }, true,
		  "armed ctle=0x00 pi=0 dlev=0 h1=0 h2=15" },
		/* An idle receiver has no parameters, whatever an old firmware has left in the fields. */
		{ { .dfe_state = PM8011_DFE_IDLE, .dfe_pi_offset = -7 }, true, "idle" },
		{ { .dfe_state = PM8011_DFE_IDLE, .dfe_ctle_gain = 0x1d, .dfe_pi_offset = -7, .dfe_dlev = 31,
		    .dfe_h1 = -32, .dfe_h2 = 15 }, true, "idle" },
		/* The longest text */
		{ { .dfe_state = 0xff, .dfe_ctle_gain = 0xff, .dfe_pi_offset = -128, .dfe_dlev = 254, .dfe_h1 = -128,
		    .dfe_h2 = -128 }, true, "unknown ctle=0xff pi=-128 dlev=254 h1=-128 h2=-128" },
		/* Without the capability the bytes mean nothing. */
		{ { .dfe_state = PM8011_DFE_DONE, .dfe_ctle_gain = 0x1d, .dfe_h1 = 3 }, false, "-" },
	};
	char text[PM8011_DFE_TEXT_SIZE];
	size_t i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		pm8011_format_dfe(text, &cases[i].entry, cases[i].has_dfe);
		check(strcmp(text, cases[i].text) == 0, cases[i].text, (int)i);
	}
}

static void test_phy_control_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x12\x05"),
	};
	const struct pm8011_phy_control_cmd cmd = {
		.action = PM8011_PHY_ENABLE,
		.rate_mask = PM8011_RATE_MASK_1_5_GBPS | PM8011_RATE_MASK_6_0_GBPS,
	};

	CHECK(has_image(&cmd, sizeof(cmd), parts, ARRAY_SIZE(parts)));
}

static void test_stp_exec_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x27\x80\x60"),
		PART(0x13, "\x5a\x07\x1f\x02\x01"),
		PART(0x18, "\x06\x05\x04\x03"),
	};
	struct pm8011_stp_exec_cmd cmd = {
		.fis = { PM8011_FIS_REG_H2D, 0x80, 0x60 },
		.protocol = PM8011_STP_NCQ,
		.ncq_tag = PM8011_MAX_NCQ_TAGS - 1,
		.aux_len = htole16(0x0102),
		.stp_flags = htole32(0x03040506),
	};

	cmd.fis[19] = 0x5a;
	CHECK(has_image(&cmd, sizeof(cmd), parts, ARRAY_SIZE(parts)));
}

static void test_ssp_exec_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x01"),
		PART(0x07, "\x08\x28"),
		PART(0x17, "\x5a\x04\x0f\x02\x01\x10"),
	};
	struct pm8011_ssp_exec_cmd cmd = {
		.task_attr = PM8011_TASK_ACA,
		.task_prio = 0x0f,
		.aux_len = htole16(0x0102),
		.cdb_len = PM8011_MAX_CDB_SIZE,
	};

	cmd.lun[0] = 0x01;
	cmd.lun[7] = 0x08;
	cmd.cdb[0] = 0x28;
	cmd.cdb[15] = 0x5a;
	CHECK(has_image(&cmd, sizeof(cmd), parts, ARRAY_SIZE(parts)));
}

static void test_ssp_tmf_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x01"),
		PART(0x07, "\x08\x80"),
		PART(0x0c, "\x04\x03\x02\x01"),
	};
	struct pm8011_ssp_tmf_cmd cmd = {
		.function = PM8011_TMF_QUERY_TASK,
		.managed_tag = htole32(0x01020304),
	};

	cmd.lun[0] = 0x01;
	cmd.lun[7] = 0x08;
	CHECK(has_image(&cmd, sizeof(cmd), parts, ARRAY_SIZE(parts)));
}

static void test_smp_exec_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\x04\x03\x02\x01"),
	};
	const struct pm8011_smp_exec_cmd cmd = {
		.resp_len = htole32(0x01020304),
	};

	CHECK(has_image(&cmd, sizeof(cmd), parts, ARRAY_SIZE(parts)));
}

static void test_log_ring_header_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "LOG1\xf0\x1f\x00\x00"),
		PART(0x08, "\x04\x03\x02\x01\x08\x07\x06\x05"),
	};
	const struct pm8011_log_ring_header header = {
		.magic = htole32(PM8011_LOG_MAGIC),
		.capacity = htole32(PM8011_DEFAULT_LOG_SIZE - sizeof(struct pm8011_log_ring_header)),
		.write_pos = htole32(0x01020304),
		.flags = htole32(0x05060708),
	};

	CHECK(has_image(&header, sizeof(header), parts, ARRAY_SIZE(parts)));
	CHECK(PM8011_DEFAULT_LOG_OFFSET == 0x2000);
	CHECK(PM8011_LOG_FLAG_PANIC == 1 && PM8011_LOG_FLAG_EXCEPTION == 2);
}

/* The cases are those of the Rust tests in driver/protocol/src/log.rs. */
static void test_extract_log(void)
{
	static const struct {
		u32 write_pos;
		u32 flags;
		size_t out_len;
		const char *data;
		const char *text;
	} cases[] = {
		{ 0, 0, 8, "........", "" },
		{ 3, 0, 8, "abc.....", "abc" },
		{ 8, 0, 8, "abcdefgh", "abcdefgh" },
		{ 11, 0, 8, "ijkdefgh", "defghijk" },
		{ 16, 0, 8, "ijklmnop", "ijklmnop" },
		{ 11, 0, 4, "ijkdefgh", "hijk" },
		{ 3, 0, 2, "abc.....", "bc" },
		/* Wrapped past 2^32: write_pos < capacity, but LOG_FLAG_WRAPPED keeps all 8 bytes. */
		{ 3, PM8011_LOG_FLAG_WRAPPED, 8, "ijkdefgh", "defghijk" },
		{ 0, PM8011_LOG_FLAG_WRAPPED, 8, "abcdefgh", "abcdefgh" },
		{ 0xffffffffu, PM8011_LOG_FLAG_WRAPPED, 8, "abcdefgh", "habcdefg" },
		{ 0xffffffffu, PM8011_LOG_FLAG_WRAPPED, 3, "abcdefgh", "efg" },
	};
	u8 out[8];
	size_t i, len;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		len = pm8011_extract_log(8, cases[i].write_pos, cases[i].flags, (const u8 *)cases[i].data, out,
					 cases[i].out_len);
		CHECK(len == strlen(cases[i].text) && memcmp(out, cases[i].text, len) == 0);
	}
	/* Non-power-of-two capacity with write_pos = UINT32_MAX (0xffffffff % 7 == 3). */
	len = pm8011_extract_log(7, 0xffffffffu, PM8011_LOG_FLAG_WRAPPED, (const u8 *)"0123456", out, 7);
	CHECK(len == 7 && memcmp(out, "3456012", 7) == 0);
	len = pm8011_extract_log(7, 0xffffffffu, PM8011_LOG_FLAG_WRAPPED, (const u8 *)"0123456", out, 2);
	CHECK(len == 2 && memcmp(out, "12", 2) == 0);
	CHECK(pm8011_extract_log(0, 5, 0, (const u8 *)"", out, sizeof(out)) == 0);
}

static void test_flash_info_image(void)
{
	static const struct part parts[] = {
		PART(0x00, "\xc2\x00\xcb\x22\x00\x00\x80\x00"),
		PART(0x08, "\x00\x00\x01\x00\x00\x00\x40\x00"),
		PART(0x10, "\x02\x01\x03\x04"),
		PART(0x18, "SANDMAN"),
		PART(0x3f, "\x5a"),
	};
	struct pm8011_flash_info_data info = {
		.manuf_id = htole16(0x00c2),
		.device_id = htole16(0x22cb),
		.total_size = htole32(PM8011_FLASH_SIZE),
		.sector_size = htole32(PM8011_FLASH_SECTOR_SIZE),
		.bank_size = htole32(PM8011_FLASH_BANK_SIZE),
		.active_bank = 2,
		.booted_bank = 1,
		.bank1_valid = 3,
		.bank2_valid = 4,
		.bank1_header = "SANDMAN",
	};

	info.bank2_header[19] = 0x5a;
	CHECK(has_image(&info, sizeof(info), parts, ARRAY_SIZE(parts)));
}

static void test_flash_params_images(void)
{
	static const struct part rw_parts[] = {
		PART(0x00, "\x00\x00\x41\x00\x04\x03\x02\x01"),
	};
	static const struct part switch_parts[] = {
		PART(0x00, "\x02SWB"),
	};
	const struct pm8011_flash_rw_params rw = {
		.offset = htole32(0x00410000),
		.flags = htole32(0x01020304),
	};
	struct pm8011_flash_switch_params switch_params = {
		.target_bank = 2,
	};

	CHECK(has_image(&rw, sizeof(rw), rw_parts, ARRAY_SIZE(rw_parts)));
	memcpy(switch_params.magic, PM8011_FLASH_SWITCH_MAGIC, PM8011_FLASH_SWITCH_MAGIC_LEN);
	CHECK(has_image(&switch_params, sizeof(switch_params), switch_parts, ARRAY_SIZE(switch_parts)));
}

/* The sizes, the offsets and the numbers are those of driver/vfio/src/sys.rs. */
static void test_flash_ioctls(void)
{
	CHECK(sizeof(struct pm8011_ioc_flash_info) == 72);
	CHECK(offsetof(struct pm8011_ioc_flash_info, fw_status) == 0);
	CHECK(offsetof(struct pm8011_ioc_flash_info, fw_detail) == 4);
	CHECK(offsetof(struct pm8011_ioc_flash_info, data) == 8);

	CHECK(sizeof(struct pm8011_ioc_flash_rw) == 24);
	CHECK(offsetof(struct pm8011_ioc_flash_rw, offset) == 0 && offsetof(struct pm8011_ioc_flash_rw, len) == 4);
	CHECK(offsetof(struct pm8011_ioc_flash_rw, buf_ptr) == 8);
	CHECK(offsetof(struct pm8011_ioc_flash_rw, fw_status) == 16);
	CHECK(offsetof(struct pm8011_ioc_flash_rw, fw_detail) == 20);

	CHECK(sizeof(struct pm8011_ioc_flash_switch) == 16);
	CHECK(offsetof(struct pm8011_ioc_flash_switch, target_bank) == 0);
	CHECK(offsetof(struct pm8011_ioc_flash_switch, magic) == 4);
	CHECK(offsetof(struct pm8011_ioc_flash_switch, fw_status) == 8);
	CHECK(offsetof(struct pm8011_ioc_flash_switch, fw_detail) == 12);

	CHECK(PM8011_IOC_FLASH_INFO == 0x80485001u);
	CHECK(PM8011_IOC_FLASH_READ == 0xc0185002u);
	CHECK(PM8011_IOC_FLASH_WRITE_SECTOR == 0xc0185003u);
	CHECK(PM8011_IOC_FLASH_SWITCH_BANK == 0xc0105004u);

	CHECK(PM8011_UAPI_FLASH_INFO_SIZE == sizeof(struct pm8011_flash_info_data));
	CHECK(PM8011_UAPI_FLASH_SWITCH_MAGIC_LEN == PM8011_FLASH_SWITCH_MAGIC_LEN);
}

/* The values are those of driver/protocol/src/{cfg,flash,regs}.rs. */
static void test_emergency_switch(void)
{
	CHECK(sizeof(struct pm8011_cfg_table) == 256);
	CHECK(offsetof(struct pm8011_cfg_table, emergency_magic) == 0xf0);
	CHECK(offsetof(struct pm8011_cfg_table, emergency_bank) == 0xf4);
	CHECK(PM8011_CAP_EMERGENCY_BANK_SWITCH == 0x400 && PM8011_DB_EMERGENCY_SWITCH_BANK == 0x08);
	CHECK(PM8011_EMERGENCY_SWITCH_MAGIC == 0x504d5357);
	CHECK(PM8011_EMERGENCY_BAD_MAGIC == 0x20 && PM8011_EMERGENCY_INVALID_BANK == 0x21);
	CHECK(PM8011_EMERGENCY_NO_IMAGE == 0x22 && PM8011_EMERGENCY_UNKNOWN_CHIP == 0x23);
	CHECK(PM8011_EMERGENCY_CHIP_TIMEOUT == 0x24 && PM8011_EMERGENCY_CHIP_FAILED == 0x25);
	CHECK(PM8011_EMERGENCY_CHIP_VERIFY == 0x26);
}

/* The values are those of the enums and the constants in driver/protocol/src/{cfg,flash,queue,sas}.rs. */
static void test_codes_of_version_1_2(void)
{
	CHECK(PM8011_PROTO_MAJOR == 1 && PM8011_PROTO_MINOR == 3);
	CHECK(PM8011_CAP_LOG_RING == 0x80 && PM8011_CAP_LOAD_WCS == 0x100 && PM8011_CAP_FLASH_OPS == 0x200);
	CHECK(PM8011_CAP_AEN == 0x800 && PM8011_OP_ASYNC_EVENT == 0x05);
	CHECK(PM8011_CAP_EXPANDER == 0x1000 && PM8011_OP_TARGET_LIST == 0x12 && PM8011_OP_TARGET_RESET == 0x13);
	CHECK(PM8011_CAP_DFE == 0x2000);
	CHECK(PM8011_MAX_TARGETS == 248 && PM8011_NO_PORT == 0xffu);
	CHECK(PM8011_LOG_FLAG_WRAPPED == 0x04);
	CHECK(PM8011_AEN_EVENT_PHY_CHANGE == 0x01 && PM8011_AEN_EVENT_BROADCAST == 0x02);
	CHECK(pm8011_aen_phy_mask(0x000300a5u) == 0x00a5u && pm8011_aen_event_flags(0x000300a5u) == 0x03u);
	CHECK(PM8011_OP_LOAD_WCS == 0x04 && PM8011_OP_FLASH_INFO == 0x30 && PM8011_OP_FLASH_READ == 0x31);
	CHECK(PM8011_OP_FLASH_WRITE_SECTOR == 0x32 && PM8011_OP_FLASH_SWITCH_BANK == 0x33);
	CHECK(PM8011_WCS_REVISION == 1 && PM8011_WCS_LENGTH == 2 && PM8011_WCS_EMPTY == 3);
	CHECK(PM8011_FLASH_TIMEOUT == 1 && PM8011_FLASH_FAILED == 2 && PM8011_FLASH_VERIFY == 3);
	CHECK(PM8011_WCS_SIZE == 2048);
	CHECK(PM8011_OP_NOP == 0x01 && PM8011_OP_IDENTIFY_CONTROLLER == 0x02 && PM8011_OP_ECHO_DMA == 0x03);
	CHECK(PM8011_OP_PHY_INFO == 0x10 && PM8011_OP_PHY_CONTROL == 0x11 && PM8011_OP_STP_EXEC == 0x20);
	CHECK(PM8011_OP_SSP_EXEC == 0x21 && PM8011_OP_SSP_TMF == 0x22 && PM8011_OP_SMP_EXEC == 0x23);
	CHECK(PM8011_SC_OK == 0 && PM8011_SC_INVALID_OPCODE == 1 && PM8011_SC_INVALID_PARAM == 2);
	CHECK(PM8011_SC_DMA_ERROR == 3 && PM8011_SC_TIMEOUT == 4 && PM8011_SC_UNSUPPORTED == 5);
	CHECK(PM8011_SC_DEVICE_ERROR == 6 && PM8011_SC_LINK_DOWN == 7 && PM8011_SC_BUSY == 8 && PM8011_SC_ABORTED == 9);
	CHECK(PM8011_CFG_ERR_NONE == 0 && PM8011_CFG_ERR_PROTO_VERSION == 1 && PM8011_CFG_ERR_FEATURES == 2);
	CHECK(PM8011_CFG_ERR_QUEUE_COUNT == 3 && PM8011_CFG_ERR_QUEUE_DEPTH == 4 && PM8011_CFG_ERR_PAGE_SIZE == 5);
	CHECK(PM8011_CFG_ERR_QUEUE_DESC == 6 && PM8011_CFG_ERR_QUEUE_DESC_DMA == 7);
	CHECK(PM8011_CAP_DMA_64BIT == 0x01 && PM8011_CAP_MSIX == 0x02 && PM8011_CAP_ECHO_DMA == 0x04);
	CHECK(PM8011_CAP_SAS_STP == 0x08 && PM8011_CAP_SAS_SSP == 0x10 && PM8011_CAP_NCQ == 0x20 && PM8011_CAP_SMP == 0x40);
	CHECK(PM8011_REG_INBOUND_DOORBELL == 0x20 && PM8011_REG_OUTBOUND_INTR_MASK == 0x34);
	CHECK(PM8011_REG_INBOUND_POST_Q == 0x40 && PM8011_REG_OUTDB_STATUS == 0x9c && PM8011_REG_OUTDB_CLEAR == 0xa0);
	CHECK(PM8011_REG_SCRATCHPAD == 0xb0 && PM8011_REG_CTCFG_OFFSET == 0xb4 && PM8011_REG_CTMEM_OFFSET == 0xb8);
	CHECK(PM8011_FW_STATE_BOOTING == 0x504d0001 && PM8011_FW_STATE_READY == 0x504d0002);
	CHECK(PM8011_FW_STATE_RUNNING == 0x504d0003 && PM8011_FW_STATE_FAULT == 0x504de000);
	CHECK(PM8011_FW_STATE_BOOT_FAULT_9F == 0x009f0000 && PM8011_FW_STATE_BOOT_FAULT_C0 == 0x00c00000);
	CHECK(PM8011_PCI_DEVICE == 0x323a && PM8011_CFG_HOST_OFFSET == 0x80 && PM8011_MIN_MAX_TRANSFER == 4096);
	/* The numbers of the requests, which driver/vfio/src/sys.rs checks on the side of Rust */
	CHECK(PM8011_IOC_GET_INFO == 0x81205005 && PM8011_IOC_READ_LOG == 0xc0285006);
	CHECK(PM8011_IOC_IDENTIFY == 0x81085007 && PM8011_IOC_ECHO_DMA == 0xc0185008);
	CHECK(PM8011_IOC_PHY_INFO == 0x82085009 && PM8011_IOC_PHY_CONTROL == 0xc018500a);
	CHECK(PM8011_IOC_LOAD_WCS == 0xc020500b && PM8011_IOC_PHY_PROBE_DISK == 0xc218500c);
	CHECK(PM8011_IOC_EMERGENCY_SWITCH_BANK == 0xc010500d);

	/* Complete size and field-offset checks for all 9 UAPI v2 structs */
	CHECK(sizeof(struct pm8011_ioc_info) == 288);
	CHECK(offsetof(struct pm8011_ioc_info, uapi_version) == 0 && offsetof(struct pm8011_ioc_info, state) == 4);
	CHECK(offsetof(struct pm8011_ioc_info, flags) == 8 && offsetof(struct pm8011_ioc_info, dma_mask_bits) == 12);
	CHECK(offsetof(struct pm8011_ioc_info, scratchpad) == 16 && offsetof(struct pm8011_ioc_info, pci_domain) == 20);
	CHECK(offsetof(struct pm8011_ioc_info, pci_bus) == 24 && offsetof(struct pm8011_ioc_info, pci_dev) == 25);
	CHECK(offsetof(struct pm8011_ioc_info, pci_fn) == 26 && offsetof(struct pm8011_ioc_info, reserved) == 28);
	CHECK(offsetof(struct pm8011_ioc_info, cfg_table) == 32);

	CHECK(sizeof(struct pm8011_ioc_log) == 40);
	CHECK(offsetof(struct pm8011_ioc_log, buf_ptr) == 0 && offsetof(struct pm8011_ioc_log, buf_len) == 8);
	CHECK(offsetof(struct pm8011_ioc_log, flags) == 16 && offsetof(struct pm8011_ioc_log, capacity) == 20);
	CHECK(offsetof(struct pm8011_ioc_log, write_pos) == 24 && offsetof(struct pm8011_ioc_log, text_len) == 28);
	CHECK(offsetof(struct pm8011_ioc_log, overwritten) == 32);

	CHECK(sizeof(struct pm8011_ioc_identify) == 264);
	CHECK(offsetof(struct pm8011_ioc_identify, fw_status) == 0 && offsetof(struct pm8011_ioc_identify, fw_detail) == 4);
	CHECK(offsetof(struct pm8011_ioc_identify, data) == 8);

	CHECK(sizeof(struct pm8011_ioc_echo) == 24);
	CHECK(offsetof(struct pm8011_ioc_echo, len) == 0 && offsetof(struct pm8011_ioc_echo, seed) == 4);
	CHECK(offsetof(struct pm8011_ioc_echo, fw_status) == 8 && offsetof(struct pm8011_ioc_echo, fw_detail) == 12);
	CHECK(offsetof(struct pm8011_ioc_echo, crc32) == 16);

	CHECK(sizeof(struct pm8011_ioc_phy_info) == 520);
	CHECK(offsetof(struct pm8011_ioc_phy_info, fw_status) == 0 && offsetof(struct pm8011_ioc_phy_info, fw_detail) == 4);
	CHECK(offsetof(struct pm8011_ioc_phy_info, table) == 8);

	CHECK(sizeof(struct pm8011_ioc_phy_control) == 24);
	CHECK(offsetof(struct pm8011_ioc_phy_control, phy_id) == 0 && offsetof(struct pm8011_ioc_phy_control, action) == 4);
	CHECK(offsetof(struct pm8011_ioc_phy_control, rate_mask) == 8 && offsetof(struct pm8011_ioc_phy_control, fw_status) == 12);
	CHECK(offsetof(struct pm8011_ioc_phy_control, fw_detail) == 16);

	CHECK(sizeof(struct pm8011_ioc_load_wcs) == 32);
	CHECK(offsetof(struct pm8011_ioc_load_wcs, buf_ptr) == 0 && offsetof(struct pm8011_ioc_load_wcs, buf_len) == 8);
	CHECK(offsetof(struct pm8011_ioc_load_wcs, fw_status) == 12 && offsetof(struct pm8011_ioc_load_wcs, fw_detail) == 16);
	CHECK(offsetof(struct pm8011_ioc_load_wcs, crc32) == 20 && offsetof(struct pm8011_ioc_load_wcs, capabilities) == 24);

	CHECK(sizeof(struct pm8011_ioc_phy_probe) == 536);
	CHECK(offsetof(struct pm8011_ioc_phy_probe, phy_id) == 0 && offsetof(struct pm8011_ioc_phy_probe, protocol) == 4);
	CHECK(offsetof(struct pm8011_ioc_phy_probe, fw_status) == 8 && offsetof(struct pm8011_ioc_phy_probe, fw_detail) == 12);
	CHECK(offsetof(struct pm8011_ioc_phy_probe, resp_len) == 16 && offsetof(struct pm8011_ioc_phy_probe, data) == 24);

	CHECK(sizeof(struct pm8011_ioc_emergency_switch) == 16);
	CHECK(offsetof(struct pm8011_ioc_emergency_switch, bank) == 0 && offsetof(struct pm8011_ioc_emergency_switch, magic) == 1);
	CHECK(offsetof(struct pm8011_ioc_emergency_switch, last_error) == 4 && offsetof(struct pm8011_ioc_emergency_switch, fw_state) == 8);
}

/* The values are those of driver/protocol/src/sas.rs, where a test pins each of them. */
static void test_sas_codes(void)
{
	CHECK(PM8011_LINK_DISABLED == 0 && PM8011_LINK_DOWN == 1 && PM8011_LINK_UP == 2);
	CHECK(PM8011_RATE_1_5_GBPS == 8 && PM8011_RATE_3_0_GBPS == 9 && PM8011_RATE_6_0_GBPS == 10);
	CHECK(PM8011_PHY_PROTO_SATA == 1 && PM8011_PHY_PROTO_SAS_SSP == 2 && PM8011_PHY_PROTO_SAS_EXPANDER == 3);
	CHECK(PM8011_PHY_PRESENT == 1 && PM8011_PHY_ENABLED == 2 && PM8011_PHY_NCQ_CAPABLE == 4);
	CHECK(PM8011_PHY_DFE_ACTIVE == 8 && PM8011_PHY_DFE_ADAPTED == 0x10);
	CHECK(PM8011_DFE_IDLE == 0 && PM8011_DFE_ARMED_6G == 1 && PM8011_DFE_CTLE_PHASE == 2);
	CHECK(PM8011_DFE_SAT_RECOVERY == 3 && PM8011_DFE_NORMAL_SETTLE == 4 && PM8011_DFE_DONE == 5);
	CHECK(PM8011_NO_DLEV == 0xff);
	CHECK(PM8011_PHY_LINK_RESET == 1 && PM8011_PHY_HARD_RESET == 2 && PM8011_PHY_DISABLE == 3);
	CHECK(PM8011_PHY_ENABLE == 0x12 && PM8011_PHY_CLEAR_COUNTERS == 0x20);
	CHECK(PM8011_STP_SRST_ASSERT == 1 && PM8011_STP_SRST_DEASSERT == 2 && PM8011_STP_NON_DATA == 4);
	CHECK(PM8011_STP_PIO == 5 && PM8011_STP_DMA == 6 && PM8011_STP_NCQ == 7 && PM8011_STP_DEVICE_RESET == 8);
	CHECK(PM8011_STP_RETURN_D2H_ALWAYS == 1 && PM8011_STP_READ_LOG_RECOVERY == 2);
	CHECK(PM8011_TASK_SIMPLE == 0 && PM8011_TASK_HEAD_OF_QUEUE == 1 && PM8011_TASK_ORDERED == 2);
	CHECK(PM8011_DATAPRES_NONE == 0 && PM8011_DATAPRES_RESPONSE == 1 && PM8011_DATAPRES_SENSE == 2);
	CHECK(PM8011_TMF_ABORT_TASK == 1 && PM8011_TMF_ABORT_TASK_SET == 2 && PM8011_TMF_CLEAR_TASK_SET == 4);
	CHECK(PM8011_TMF_LOGICAL_UNIT_RESET == 8 && PM8011_TMF_IT_NEXUS_RESET == 0x10);
	CHECK(PM8011_TMF_RESP_COMPLETE == 0 && PM8011_TMF_RESP_INVALID_FRAME == 2);
	CHECK(PM8011_TMF_RESP_NOT_SUPPORTED == 4 && PM8011_TMF_RESP_FAILED == 5);
	CHECK(PM8011_TMF_RESP_SUCCEEDED == 8 && PM8011_TMF_RESP_INCORRECT_LUN == 9);
}

/* The values are those of the Rust test the_answer_of_a_device_is_packed_from_the_low_byte. */
static void test_detail(void)
{
	CHECK(pm8011_stp_ata_status(0xff144051) == 0x51);
	CHECK(pm8011_stp_ata_error(0xff144051) == 0x40);
	CHECK(pm8011_stp_fis_len(0xff144051) == PM8011_FIS_SIZE);
	CHECK(pm8011_ssp_scsi_status(0xff021202) == 0x02);
	CHECK(pm8011_ssp_sense_len(0xff021202) == 18);
	CHECK(pm8011_ssp_datapres(0xff021202) == PM8011_DATAPRES_SENSE);
	CHECK(pm8011_tmf_response(0xffffff08) == PM8011_TMF_RESP_SUCCEEDED);
}

static void test_doorbell_word(void)
{
	unsigned int refused = 0;
	u32 sq_tail;
	u16 queue_id;

	CHECK(pm8011_doorbell_word(0, 0) == 0);
	CHECK(pm8011_doorbell_word(0x000a, 0x0123) == 0x000a0123);
	CHECK(pm8011_doorbell_word(15, 0xfffe) == 0x000ffffe);
	CHECK(pm8011_doorbell_word(15, 0xffff) == PM8011_POST_Q_EMPTY);
	CHECK(pm8011_doorbell_word(16, 0) == PM8011_POST_Q_EMPTY);
	CHECK(pm8011_doorbell_word(0xffff, 0xffff) == PM8011_POST_Q_EMPTY);

	for (queue_id = 0; queue_id < PM8011_MAX_QUEUES; queue_id++)
		for (sq_tail = 0; sq_tail < PM8011_MAX_QUEUE_DEPTH; sq_tail++)
			refused += pm8011_doorbell_word(queue_id, (u16)sq_tail) == PM8011_POST_Q_EMPTY;
	CHECK(refused == 0);
}

static void test_cqe_status(void)
{
	CHECK(pm8011_cqe_phase(0x0000) == 0 && pm8011_cqe_status(0x0000) == PM8011_SC_OK);
	CHECK(pm8011_cqe_phase(0x0001) == 1 && pm8011_cqe_status(0x0001) == PM8011_SC_OK);
	CHECK(pm8011_cqe_phase(0x0002) == 0 && pm8011_cqe_status(0x0002) == PM8011_SC_INVALID_OPCODE);
	CHECK(pm8011_cqe_phase(0xffff) == 1 && pm8011_cqe_status(0xffff) == 0x7fff);
}

/* The numbers and the names are those of BoardId in driver/protocol/src/board.rs. */
static void test_board_name(void)
{
	static const char *const names[] = { "unknown", "P212", "P410", "P410i", "P411", "P711m", "P712m", "P812" };
	u16 id;

	for (id = 0; id < ARRAY_SIZE(names); id++)
		CHECK(strcmp(pm8011_board_name(id), names[id]) == 0);
	CHECK(strcmp(pm8011_board_name(8), "unknown") == 0);
	CHECK(strcmp(pm8011_board_name(0xffff), "unknown") == 0);
}

static void test_ring(void)
{
	CHECK(pm8011_ring_next(0, 16) == 1);
	CHECK(pm8011_ring_next(15, 16) == 0);
	CHECK(pm8011_ring_next(1023, 1024) == 0);

	CHECK(pm8011_ring_count(5, 5, 16) == 0);
	CHECK(pm8011_ring_count(0, 15, 16) == 15);
	CHECK(pm8011_ring_count(14, 2, 16) == 4);

	/* Written slots are 14, 15, 0 and 1. */
	CHECK(pm8011_ring_head_valid(14, 2, 14, 16));
	CHECK(pm8011_ring_head_valid(14, 2, 0, 16));
	CHECK(pm8011_ring_head_valid(14, 2, 2, 16));
	CHECK(!pm8011_ring_head_valid(14, 2, 3, 16));
	CHECK(!pm8011_ring_head_valid(14, 2, 13, 16));
	CHECK(!pm8011_ring_head_valid(14, 2, 16, 16));
	CHECK(!pm8011_ring_head_valid(14, 2, 0xffff, 16));
}

static void test_target_list_and_reset_images(void)
{
	static const struct part hdr_parts[] = {
		PART(0x00, "\x0c\x00\x0f\x00\x44\x33\x22\x11\x01\x00\x00\x00"),
	};
	const struct pm8011_target_list_header hdr = {
		.count = htole16(0x000c),
		.total_targets = htole16(0x000f),
		.generation = htole32(0x11223344),
		.flags = htole32(PM8011_TARGET_LIST_DISCOVERY_IN_PROGRESS),
	};
	static const struct part entry_parts[] = {
		PART(0x00, "\x12\x00\x02\x09\x00\x0f\x07\x01"),
		PART(0x08, "\x78\x56\x34\x12\x00\xc5\x00\x50"),
		PART(0x10, "\xbb\xbb\xaa\xaa\x80\x43\x01\x50"),
		PART(0x18, "\x08\x00"),
	};
	const struct pm8011_target_entry entry = {
		.itct_handle = htole16(0x0012),
		.protocol = PM8011_PHY_PROTO_SAS_SSP,
		.link_rate = PM8011_RATE_3_0_GBPS,
		.port_id = 0,
		.parent_phy_mask = 0x0f,
		.expander_phy_id = 7,
		.flags = PM8011_TARGET_FLAG_BEHIND_EXPANDER,
		.sas_addr = htole64(0x5000c50012345678ULL),
		.parent_sas_addr = htole64(0x50014380aaaabbbbULL),
		.parent_handle = htole16(8),
	};
	static const struct part reset_parts[] = {
		PART(0x00, "\x02"),
	};
	const struct pm8011_target_reset_cmd reset = {
		.action = PM8011_TARGET_HARD_RESET,
	};

	CHECK(has_image(&hdr, sizeof(hdr), hdr_parts, ARRAY_SIZE(hdr_parts)));
	CHECK(has_image(&entry, sizeof(entry), entry_parts, ARRAY_SIZE(entry_parts)));
	CHECK(has_image(&reset, sizeof(reset), reset_parts, ARRAY_SIZE(reset_parts)));
	CHECK(pm8011_target_list_count(0x000f000cu) == 12);
	CHECK(pm8011_target_list_total(0x000f000cu) == 15);
	CHECK(PM8011_IOC_TARGET_LIST == 0xc018500eu);
	CHECK(PM8011_IOC_TARGET_RESET == 0xc010500fu);
}

int main(void)
{
	test_cfg_table_image();
	test_queue_desc_image();
	test_identify_data_image();
	test_sqe_image();
	test_echo_params_image();
	test_cqe_image();
	test_sgl_entry_image();
	test_phy_info_image();
	test_format_dfe();
	test_phy_control_image();
	test_stp_exec_image();
	test_ssp_exec_image();
	test_ssp_tmf_image();
	test_smp_exec_image();
	test_target_list_and_reset_images();
	test_log_ring_header_image();
	test_extract_log();
	test_flash_info_image();
	test_flash_params_images();
	test_flash_ioctls();
	test_emergency_switch();
	test_codes_of_version_1_2();
	test_sas_codes();
	test_detail();
	test_doorbell_word();
	test_cqe_status();
	test_board_name();
	test_ring();

	if (failures) {
		fprintf(stderr, "test_proto_abi: %u checks failed\n", failures);
		return 1;
	}
	puts("test_proto_abi: ok");
	return 0;
}
