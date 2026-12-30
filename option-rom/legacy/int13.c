/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PM8011-HBA Legacy BIOS Option ROM: complete INT 13h disk service handler.
 *
 * Supported functions:
 *  00h Reset Disk System (recovers a faulted controller, like 0Dh)
 *  01h Get Status of Last Operation
 *  02h Read Sectors (CHS)
 *  03h Write Sectors (CHS)
 *  04h Verify Sectors (CHS)
 *  08h Get Drive Parameters
 *  0Dh Alternate Hard Disk Reset
 *  10h Test Drive Ready
 *  11h Recalibrate
 *  15h Get Disk Type
 *  41h Check Extensions Present (EDD 3.0)
 *  42h Extended Read Sectors (EDD)
 *  43h Extended Write Sectors (EDD)
 *  44h Extended Verify Sectors (EDD)
 *  48h Extended Get Drive Parameters (EDD 1.x, 2.x and 3.0 by buffer size)
 */
#include "pm8011_bios.h"

#define EFLAGS_CF	0x0001u
#define REAL_MODE_LIMIT	0x00100000u

static void set_result(struct pm8011_bios_state *st, struct bios_regs *r,
		       uint8_t status, bool record_status)
{
	r->ax = (uint16_t)((r->ax & 0x00ffu) | ((uint16_t)status << 8));
	if (status != INT13_OK)
		r->flags |= EFLAGS_CF;
	else
		r->flags &= (uint16_t)~EFLAGS_CF;
	if (record_status) {
		st->last_status = status;
		bios_bda_write8(BDA_HD_STATUS, status);
	}
}

bool pm8011_chs_to_lba(uint16_t cyl, uint8_t head, uint8_t sec, uint64_t *out_lba)
{
	if (sec == 0u || sec > BIOS_CHS_SPT || head >= BIOS_CHS_HEADS)
		return false;
	*out_lba = ((uint64_t)cyl * BIOS_CHS_HEADS + (uint64_t)head) * BIOS_CHS_SPT +
		   (uint64_t)(sec - 1u);
	return true;
}

static bool lba_range_valid(const struct pm8011_bios_disk *disk,
			    uint64_t lba, uint32_t count)
{
	if (lba >= disk->total_sectors)
		return false;
	if ((uint64_t)count > disk->total_sectors - lba)
		return false;
	return true;
}

static void advance_seg_off(uint16_t *seg, uint16_t *off, uint32_t bytes)
{
	uint32_t linear = ((uint32_t)(*seg) << 4) + (uint32_t)(*off) + bytes;

	*seg = (uint16_t)(linear >> 4);
	*off = (uint16_t)(linear & 0x000fu);
}

/*
 * String instructions wrap at the end of a 64 KiB segment. Rebase a pointer whose
 * len bytes would cross it; segments whose range reaches the HMA have no
 * rebased form below 1 MiB and stay as they are.
 */
static void unwrap_far(uint16_t *seg, uint16_t *off, uint16_t len)
{
	if ((uint32_t)*off + len > 0x10000u && *seg < 0xf000u)
		advance_seg_off(seg, off, 0u);
}

static uint8_t transfer_sectors(struct pm8011_bios_state *st,
				const struct pm8011_bios_disk *disk,
				bool is_write, uint64_t lba,
				uint16_t total_count,
				uint16_t buf_seg, uint16_t buf_off,
				uint16_t *done_out)
{
	uint16_t max_chunk = (uint16_t)(PM8011_BIOS_BOUNCE_SIZE / disk->sector_size);
	uint16_t done = 0;
	uint32_t total_bytes, linear_start, linear_end, state_linear, state_end;

	*done_out = 0u;
	if (max_chunk == 0u)
		return INT13_ERR_CONTROLLER;

	if (total_count == 0u)
		return INT13_OK;

	if (!lba_range_valid(disk, lba, total_count))
		return INT13_ERR_SECTOR_NOT_FOUND;

	/*
	 * The caller's buffer must end within the first 1 MiB and must not overlap our
	 * reserved low-memory state/stack block. Loaders also read into UMBs and shadow
	 * RAM above 640 KiB; the CPU copies the data there, not the controller.
	 */
	total_bytes = (uint32_t)total_count * disk->sector_size;
	linear_start = ((uint32_t)buf_seg << 4) + (uint32_t)buf_off;
	linear_end = linear_start + total_bytes;
	state_linear = (uint32_t)st->state_seg << 4;
	state_end = state_linear + PM8011_BIOS_RESERVE_BYTES;
	if (linear_end < linear_start || linear_end > REAL_MODE_LIMIT ||
	    (state_linear != 0u && linear_start < state_end && linear_end > state_linear))
		return INT13_ERR_DMA_BOUNDARY;

	/* Normalize buf_seg:buf_off so buf_off <= 0x0F (eliminating 64 KiB segment wrap) */
	advance_seg_off(&buf_seg, &buf_off, 0u);

	/* The BIOS or another option ROM may have turned the decoders or bus mastering off */
	pm8011_enable_pci_command(st);

	while (done < total_count) {
		uint16_t rem = (uint16_t)(total_count - done);
		uint16_t chunk = rem < max_chunk ? rem : max_chunk;
		uint16_t chunk_bytes = (uint16_t)(chunk * disk->sector_size);
		uint8_t rc;

		if (is_write)
			bios_copy_from_far(st->bounce, buf_seg, buf_off,
					   chunk_bytes);
		rc = pm8011_disk_rw_bounce(st, disk, is_write, lba + done, chunk);
		if (rc != INT13_OK)
			return rc;
		if (!is_write)
			bios_copy_to_far(buf_seg, buf_off, st->bounce,
					 chunk_bytes);

		done = (uint16_t)(done + chunk);
		*done_out = done;
		advance_seg_off(&buf_seg, &buf_off, chunk_bytes);
	}

	return INT13_OK;
}

static void handle_chs_rw(struct pm8011_bios_state *st,
			  const struct pm8011_bios_disk *disk,
			  struct bios_regs *r, bool is_write, bool verify_only)
{
	uint8_t count = (uint8_t)(r->ax & 0xffu);
	uint16_t cyl = (uint16_t)((r->cx >> 8) | ((r->cx & 0x00c0u) << 2));
	uint8_t sec = (uint8_t)(r->cx & 0x3fu);
	uint8_t head = (uint8_t)(r->dx >> 8);
	uint64_t lba = 0;
	uint16_t done = 0;
	uint8_t rc;

	if (count == 0u || !pm8011_chs_to_lba(cyl, head, sec, &lba)) {
		r->ax &= 0xff00u;
		set_result(st, r, INT13_ERR_INVALID_PARAM, true);
		return;
	}

	if (verify_only) {
		if (!lba_range_valid(disk, lba, count)) {
			r->ax &= 0xff00u;
			set_result(st, r, INT13_ERR_SECTOR_NOT_FOUND, true);
			return;
		}
		set_result(st, r, INT13_OK, true);
		return;
	}

	rc = transfer_sectors(st, disk, is_write, lba, count, r->es, r->bx, &done);
	r->ax = (uint16_t)((r->ax & 0xff00u) | (done & 0xffu));
	set_result(st, r, rc, true);
}

/* Cylinders in the 255 x 63 translation geometry: at least 1, at most max_cyls */
static uint32_t cylinder_count(const struct pm8011_bios_disk *disk, uint32_t max_cyls)
{
	uint32_t cyls;

	if (disk->total_sectors >= (uint64_t)max_cyls * BIOS_CHS_SPC)
		return max_cyls;
	cyls = (uint32_t)disk->total_sectors / BIOS_CHS_SPC;
	return cyls != 0u ? cyls : 1u;
}

static void handle_get_params(struct pm8011_bios_state *st,
			      const struct pm8011_bios_disk *disk,
			      struct bios_regs *r)
{
	uint16_t max_cyl = (uint16_t)(cylinder_count(disk, BIOS_CHS_MAX_CYLS) - 1u);

	r->ax = 0x0000u;
	r->bx = (uint16_t)(r->bx & 0xff00u);	/* BL = 0 for hard disk */
	r->cx = (uint16_t)(((max_cyl & 0xffu) << 8) |
			   ((max_cyl >> 2) & 0xc0u) |
			   BIOS_CHS_SPT);
	r->dx = (uint16_t)(((uint16_t)(BIOS_CHS_HEADS - 1u) << 8) |
			   bios_bda_read8(BDA_HD_COUNT));
	set_result(st, r, INT13_OK, true);
}

static void handle_get_disk_type(struct pm8011_bios_state *st,
				 const struct pm8011_bios_disk *disk,
				 struct bios_regs *r)
{
	uint32_t total32 = disk->total_sectors > 0xffffffffULL
				   ? 0xffffffffu
				   : (uint32_t)disk->total_sectors;

	r->cx = (uint16_t)(total32 >> 16);
	r->dx = (uint16_t)(total32 & 0xffffu);
	set_result(st, r, INT13_OK, true);
	r->ax |= 0x0300u;	/* AH = 0x03 (hard disk) with CF = 0 */
}

static void handle_edd_check(struct pm8011_bios_state *st, struct bios_regs *r)
{
	if (r->bx != 0x55aau) {
		set_result(st, r, INT13_ERR_INVALID_PARAM, true);
		return;
	}
	/* AH = EDD version with CF = 0 */
	set_result(st, r, INT13_OK, true);
	r->ax |= (uint16_t)(EDD_VERSION_30 << 8);
	r->bx = 0xaa55u;
	r->cx = EDD_SUPPORT_FIXED_DISK | EDD_SUPPORT_DEVICE_PARAMS;
}

static void handle_edd_rw(struct pm8011_bios_state *st,
			  const struct pm8011_bios_disk *disk,
			  struct bios_regs *r, bool is_write, bool verify_only)
{
	struct edd_dap dap;
	uint16_t dap_seg = r->ds, dap_off = r->si;
	uint16_t req_count, done = 0;
	uint8_t rc;

	unwrap_far(&dap_seg, &dap_off, (uint16_t)sizeof(dap));
	bios_copy_from_far(&dap, dap_seg, dap_off, (uint16_t)sizeof(dap));

	if (dap.size < 16u) {
		set_result(st, r, INT13_ERR_INVALID_PARAM, true);
		return;
	}

	/* EDD 3.0: the count is the byte at +0x02; +0x03 is reserved and may hold anything */
	req_count = (uint8_t)(dap.count & 0xffu);

	if (verify_only) {
		if (req_count > 0u && !lba_range_valid(disk, dap.lba, req_count)) {
			set_result(st, r, INT13_ERR_SECTOR_NOT_FOUND, true);
			return;
		}
		set_result(st, r, INT13_OK, true);
		return;
	}

	/* 64-bit flat buffer pointers (0xFFFF:0xFFFF) are not valid in 16-bit mode */
	if (req_count > 0u && dap.buf_seg == 0xffffu && dap.buf_off == 0xffffu) {
		set_result(st, r, INT13_ERR_INVALID_PARAM, true);
		return;
	}

	rc = transfer_sectors(st, disk, is_write, dap.lba, req_count,
			      dap.buf_seg, dap.buf_off, &done);

	/* EDD requires updating dap.count with actual sectors transferred */
	dap.count = done;
	bios_copy_to_far(dap_seg, (uint16_t)(dap_off + offsetof(struct edd_dap, count)),
			 &dap.count, (uint16_t)sizeof(dap.count));

	set_result(st, r, rc, true);
}

/* Fills everything behind p->base; the rest of *p is zero */
static void fill_device_path(const struct pm8011_bios_state *st,
			     const struct pm8011_bios_disk *disk, struct edd30_params *p)
{
	const uint8_t *bytes = (const uint8_t *)p;
	uint8_t sum = 0u;
	size_t i;

	p->key = EDD_DEVICE_PATH_KEY;
	p->dpi_len = (uint8_t)(sizeof(*p) - offsetof(struct edd30_params, key));
	p->host_bus = EDD_ASCII_PCI;
	p->interface_type[1] = EDD_ASCII_BLANK;
	p->pci_bus = (uint8_t)(st->bdf >> 8);
	p->pci_slot = (uint8_t)((st->bdf >> 3) & 0x1fu);
	p->pci_func = (uint8_t)(st->bdf & 0x07u);
	if (disk->protocol == PM8011_BIOS_PROTO_SATA) {
		p->interface_type[0] = EDD_ASCII_SATA;
		p->device_path = (uint32_t)disk->port_id | ((uint32_t)disk->expander_phy_id << 8);
	} else {
		p->interface_type[0] = EDD_ASCII_SAS;
		p->device_path = disk->identity;
	}

	for (i = offsetof(struct edd30_params, key); i < offsetof(struct edd30_params, checksum); i++)
		sum = (uint8_t)(sum + bytes[i]);
	p->checksum = (uint8_t)(0u - sum);
}

static void handle_edd_get_params(struct pm8011_bios_state *st,
				  const struct pm8011_bios_disk *disk,
				  struct bios_regs *r)
{
	struct edd30_params p;
	uint16_t buf_seg = r->ds, buf_off = r->si;
	uint16_t caller_size = 0;
	uint16_t write_len;

	unwrap_far(&buf_seg, &buf_off, (uint16_t)sizeof(p));
	bios_copy_from_far(&caller_size, buf_seg, buf_off,
			   (uint16_t)sizeof(caller_size));

	if (caller_size < EDD_PARAMS_SIZE_V1) {
		set_result(st, r, INT13_ERR_INVALID_PARAM, true);
		return;
	}

	if (caller_size >= sizeof(p))
		write_len = (uint16_t)sizeof(p);
	else if (caller_size >= sizeof(p.base))
		write_len = (uint16_t)sizeof(p.base);
	else
		write_len = EDD_PARAMS_SIZE_V1;

	rom_memzero(&p, sizeof(p));
	p.base.size = write_len;
	p.base.flags = EDD_FLAG_DMA_BOUNDARY;
	if (disk->total_sectors <= (uint64_t)BIOS_EDD_MAX_CYLS * BIOS_CHS_SPC)
		p.base.flags |= EDD_FLAG_CHS_VALID;
	p.base.cyls = cylinder_count(disk, BIOS_EDD_MAX_CYLS);
	p.base.heads = BIOS_CHS_HEADS;
	p.base.spt = BIOS_CHS_SPT;
	p.base.total_sectors = disk->total_sectors;
	p.base.bytes_per_sector = (uint16_t)disk->sector_size;
	p.base.edd_cfg_ptr = 0xffffffffu;	/* no configuration parameters */
	fill_device_path(st, disk, &p);

	bios_copy_to_far(buf_seg, buf_off, &p, write_len);
	set_result(st, r, INT13_OK, true);
}

/*
 * AH=00h and 0Dh: what callers do after a failed transfer. With a working controller there
 * is nothing to reset, and a faulted one gets its recovery here, for all disks at once.
 */
static uint8_t reset_disk(struct pm8011_bios_state *st, const struct pm8011_bios_disk *disk)
{
	if (st->faulted != 0u && !pm8011_recover_controller(st))
		return INT13_ERR_CONTROLLER;
	return (disk->flags & PM8011_BIOS_DISK_PRESENT) != 0u ? INT13_OK : INT13_ERR_CONTROLLER;
}

void int13_dispatch(struct pm8011_bios_state *st, struct bios_regs *r)
{
	uint8_t fn = (uint8_t)(r->ax >> 8);
	uint8_t dl = (uint8_t)(r->dx & 0xffu);
	uint8_t idx;
	const struct pm8011_bios_disk *disk;

	if (dl < st->first_drive ||
	    (uint8_t)(dl - st->first_drive) >= st->num_drives) {
		set_result(st, r, INT13_ERR_INVALID_PARAM, true);
		return;
	}

	idx = (uint8_t)(dl - st->first_drive);
	disk = &st->disks[idx];

	/* Before the check below: a recovery may find a lost disk again */
	if (fn == 0x00u || fn == 0x0du) {
		set_result(st, r, reset_disk(st, disk), true);
		return;
	}
	if ((disk->flags & PM8011_BIOS_DISK_PRESENT) == 0u) {
		set_result(st, r, INT13_ERR_CONTROLLER, true);
		return;
	}

	switch (fn) {
	case 0x10u:	/* Test Drive Ready */
	case 0x11u:	/* Recalibrate */
		/* A faulted controller takes no commands until AH=00h or 0Dh recovers it */
		set_result(st, r, st->faulted != 0u ? INT13_ERR_CONTROLLER : INT13_OK, true);
		break;

	case 0x01u:	/* Get Status of Last Operation (preserve last_status) */
		set_result(st, r, st->last_status, false);
		break;

	case 0x02u:	/* Read Sectors (CHS) */
		handle_chs_rw(st, disk, r, false, false);
		break;

	case 0x03u:	/* Write Sectors (CHS) */
		handle_chs_rw(st, disk, r, true, false);
		break;

	case 0x04u:	/* Verify Sectors (CHS) */
		handle_chs_rw(st, disk, r, false, true);
		break;

	case 0x08u:	/* Get Drive Parameters */
		handle_get_params(st, disk, r);
		break;

	case 0x15u:	/* Get Disk Type */
		handle_get_disk_type(st, disk, r);
		break;

	case 0x41u:	/* Check Extensions Present */
		handle_edd_check(st, r);
		break;

	case 0x42u:	/* Extended Read Sectors (EDD) */
		handle_edd_rw(st, disk, r, false, false);
		break;

	case 0x43u:	/* Extended Write Sectors (EDD) */
		handle_edd_rw(st, disk, r, true, false);
		break;

	case 0x44u:	/* Extended Verify Sectors (EDD) */
		handle_edd_rw(st, disk, r, false, true);
		break;

	case 0x48u:	/* Extended Get Drive Parameters (EDD) */
		handle_edd_get_params(st, disk, r);
		break;

	default:
		set_result(st, r, INT13_ERR_INVALID_PARAM, true);
		break;
	}
}
