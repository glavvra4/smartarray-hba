/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PM8011-HBA Legacy BIOS Option ROM: hardware, queue engine, POST init & BCV.
 */
#include "pm8011_bios.h"

#define BDA_TICKS_PER_SEC	18u
#define POLL_SPIN_LIMIT		0x10000000u

/* -------------------------------------------------------------------------
 * Freestanding memory & console helpers
 * ------------------------------------------------------------------------- */

void rom_memzero(void *dst, size_t len)
{
	volatile uint8_t *p = (volatile uint8_t *)dst;

	while (len--)
		*p++ = 0;
}

void rom_memcpy(void *dst, const void *src, size_t len)
{
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;

	while (len--)
		*d++ = *s++;
}

#ifndef PM8011_BIOS_HOST_TEST
/* Provide freestanding symbols in case GCC emits implicit calls */
void *memset(void *dst, int c, size_t len)
{
	uint8_t *p = (uint8_t *)dst;

	while (len--)
		*p++ = (uint8_t)c;
	return dst;
}

void *memcpy(void *dst, const void *src, size_t len)
{
	rom_memcpy(dst, src, len);
	return dst;
}
#endif

void rom_puts_ds(const char *s)
{
	while (*s)
		bios_putc(*s++);
}

void rom_print_u32(uint32_t val)
{
	char buf[12];
	unsigned int n = 0;

	if (val == 0) {
		bios_putc('0');
		return;
	}
	while (val > 0 && n < sizeof(buf)) {
		buf[n++] = (char)('0' + (val % 10u));
		val /= 10u;
	}
	while (n--)
		bios_putc(buf[n]);
}

/* -------------------------------------------------------------------------
 * Register & CfgTable accessors
 * ------------------------------------------------------------------------- */

static uint32_t raw_reg_read32(uint32_t bar0, uint16_t bar4, uint8_t has_bar4,
			       uint16_t off)
{
	if (has_bar4 && off < 0x100u)
		return bios_io_in32((uint16_t)(bar4 + off));
	return pm8011_mmio_read32(bar0 + off);
}

static void raw_reg_write32(uint32_t bar0, uint16_t bar4, uint8_t has_bar4,
			    uint16_t off, uint32_t val)
{
	if (has_bar4 && off < 0x100u)
		bios_io_out32((uint16_t)(bar4 + off), val);
	else
		pm8011_mmio_write32(bar0 + off, val);
}

uint32_t pm8011_reg_read32(const struct pm8011_bios_state *st, uint16_t off)
{
	return raw_reg_read32(st->bar0_base, st->bar4_base, st->has_bar4, off);
}

void pm8011_reg_write32(const struct pm8011_bios_state *st, uint16_t off,
			uint32_t val)
{
	raw_reg_write32(st->bar0_base, st->bar4_base, st->has_bar4, off, val);
}

uint32_t pm8011_cfg_read32(const struct pm8011_bios_state *st, uint16_t off)
{
	return pm8011_mmio_read32(st->bar0_base + st->ctmem_offset + off);
}

void pm8011_cfg_write32(const struct pm8011_bios_state *st, uint16_t off,
			uint32_t val)
{
	pm8011_mmio_write32(st->bar0_base + st->ctmem_offset + off, val);
}

/* -------------------------------------------------------------------------
 * Rollover-safe BDA 18.2 Hz timer helpers
 * ------------------------------------------------------------------------- */

void pm8011_delay_ticks(uint16_t ticks)
{
	uint32_t prev = bios_bda_ticks32();
	uint32_t elapsed = 0;
	uint32_t spins = 0;

	while (elapsed < ticks && spins < POLL_SPIN_LIMIT) {
		uint32_t cur = bios_bda_ticks32();

		if (cur != prev) {
			prev = cur;
			elapsed++;
		}
		spins++;
	}
}

static bool wait_doorbell_clear(const struct pm8011_bios_state *st,
				uint32_t bit, uint16_t timeout_ticks)
{
	uint32_t prev = bios_bda_ticks32();
	uint32_t elapsed = 0;
	uint32_t spins = 0;

	for (;;) {
		if ((pm8011_reg_read32(st, PM8011_BIOS_REG_INBOUND_DB) & bit) == 0)
			return true;
		if (elapsed >= timeout_ticks || spins >= POLL_SPIN_LIMIT)
			return false;
		{
			uint32_t cur = bios_bda_ticks32();

			if (cur != prev) {
				prev = cur;
				elapsed++;
			}
		}
		spins++;
	}
}

/* -------------------------------------------------------------------------
 * Synchronous polling command submission (Queue 0)
 * ------------------------------------------------------------------------- */

int pm8011_submit_sync(struct pm8011_bios_state *st,
		       const struct pm8011_bios_sqe *sqe,
		       struct pm8011_bios_cqe *out_cqe,
		       uint16_t timeout_ticks)
{
	uint32_t tag = st->next_tag++;
	uint16_t slot = st->sq_tail;
	uint32_t prev;
	uint32_t elapsed = 0;
	uint32_t spins = 0;

	if (tag == 0)
		tag = st->next_tag++;

	rom_memcpy(&st->sq[slot], sqe, sizeof(*sqe));
	st->sq[slot].tag = tag;

	st->sq_tail = (uint16_t)((slot + 1u) & (PM8011_BIOS_QUEUE_DEPTH - 1u));

	/* Ensure SQE writes are visible before ringing INBOUND_POST_Q */
	__asm__ volatile("" ::: "memory");
	pm8011_reg_write32(st, PM8011_BIOS_REG_INBOUND_POST_Q,
			   (uint32_t)st->sq_tail);

	prev = bios_bda_ticks32();
	for (;;) {
		volatile struct pm8011_bios_cqe *cqe = &st->cq[st->cq_head];
		uint16_t status = cqe->status;

		if ((status & 1u) == st->cq_phase) {
			struct pm8011_bios_cqe copy;

			__asm__ volatile("" ::: "memory");
			copy.tag = cqe->tag;
			copy.sq_head = cqe->sq_head;
			copy.status = status;
			copy.residual = cqe->residual;
			copy.detail = cqe->detail;

			st->cq_head = (uint16_t)((st->cq_head + 1u) &
						 (PM8011_BIOS_QUEUE_DEPTH - 1u));
			if (st->cq_head == 0)
				st->cq_phase ^= 1u;

			if (copy.tag == tag) {
				if (out_cqe)
					*out_cqe = copy;
				return (int)(copy.status >> 1);
			}
		}

		if (elapsed >= timeout_ticks || spins >= POLL_SPIN_LIMIT)
			return (int)PM8011_BIOS_SC_TIMEOUT;

		{
			uint32_t cur = bios_bda_ticks32();

			if (cur != prev) {
				prev = cur;
				elapsed++;
			}
		}
		spins++;
	}
}

/* -------------------------------------------------------------------------
 * Banner printing
 * ------------------------------------------------------------------------- */

static uint32_t disk_size_gib(const struct pm8011_bios_disk *d)
{
	/* Avoid 64-bit division (no libgcc): 1 GiB = 2^21 * 512 B = 2^18 * 4096 B */
	if (d->sector_size == 4096u)
		return (uint32_t)(d->total_sectors >> 18);
	return (uint32_t)(d->total_sectors >> 21);
}

static void print_post_banner(const struct pm8011_bios_state *st)
{
	uint8_t i;

	bios_puts_cs(CS_STR("PM8011 Open HBA BIOS v0.2.0 - "));
	rom_print_u32(st->num_drives);
	bios_puts_cs(CS_STR(" drive(s) found\r\n"));

	for (i = 0; i < st->num_drives; i++) {
		const struct pm8011_bios_disk *d = &st->disks[i];

		bios_puts_cs(CS_STR("  PHY "));
		rom_print_u32(d->phy_id);
		if (d->protocol == PM8011_BIOS_PROTO_SATA)
			bios_puts_cs(CS_STR(": SATA "));
		else
			bios_puts_cs(CS_STR(": SAS  "));
		rom_puts_ds(d->model);
		bios_puts_cs(CS_STR(" ("));
		rom_print_u32(disk_size_gib(d));
		bios_puts_cs(CS_STR(" GiB)\r\n"));
	}
}

/* -------------------------------------------------------------------------
 * Controller init (runs on reserved private stack in state_seg)
 * ------------------------------------------------------------------------- */

static void soft_reset_controller(const struct pm8011_bios_state *st)
{
	pm8011_reg_write32(st, PM8011_BIOS_REG_OUT_INTR_MASK, PM8011_BIOS_INTR_MASK);
	pm8011_reg_write32(st, PM8011_BIOS_REG_INBOUND_DB, PM8011_BIOS_DB_SOFT_RESET);
	(void)wait_doorbell_clear(st, PM8011_BIOS_DB_SOFT_RESET,
				  (uint16_t)(5u * BDA_TICKS_PER_SEC));
}

uint8_t pm8011_init_controller(struct pm8011_bios_state *st, uint16_t bdf,
			       uint32_t bar0, uint32_t ctmem,
			       uint16_t bar4, uint8_t has_bar4)
{
	uint32_t proto_word, max_q_word, scratch;
	uint16_t max_queues, max_depth, host_minor, pci_cmd = 0;
	uint64_t caps;
	bool did_reset = false;
	uint32_t qdesc_phys, sq_phys, cq_phys;

	rom_memzero(st, sizeof(*st));
	st->bar0_base = bar0;
	st->ctmem_offset = ctmem;
	st->bar4_base = bar4;
	st->has_bar4 = has_bar4;
	st->bdf = bdf;
	/* state_seg was stored in g_state_seg before switching stack */
	st->state_seg = (uint16_t)(bios_bda_read16(BDA_BASE_MEM_KB) * 64u);
	st->state_phys = ((uint32_t)st->state_seg << 4) + PM8011_BIOS_STATE_OFF;

	proto_word = pm8011_cfg_read32(st, PM8011_CFG_OFF_PROTO);
	st->fw_proto_minor = (uint16_t)(proto_word >> 16);

	caps = (uint64_t)pm8011_cfg_read32(st, PM8011_CFG_OFF_CAPS_LO) |
	       ((uint64_t)pm8011_cfg_read32(st, PM8011_CFG_OFF_CAPS_HI) << 32);
	st->capabilities = caps;

	max_q_word = pm8011_cfg_read32(st, PM8011_CFG_OFF_MAX_Q);
	max_queues = (uint16_t)(max_q_word & 0xffffu);
	max_depth = (uint16_t)(max_q_word >> 16);

	if (max_queues < 1u || max_depth < PM8011_BIOS_QUEUE_DEPTH)
		return 0;

	if ((caps & (PM8011_BIOS_CAP_SAS_STP | PM8011_BIOS_CAP_SAS_SSP)) == 0) {
		print_post_banner(st);
		return 0;
	}

	/* Mask interrupts: Option ROM operates strictly in polling mode */
	pm8011_reg_write32(st, PM8011_BIOS_REG_OUT_INTR_MASK, PM8011_BIOS_INTR_MASK);

	scratch = pm8011_reg_read32(st, PM8011_BIOS_REG_SCRATCHPAD);
	if (scratch != PM8011_BIOS_FW_READY) {
		soft_reset_controller(st);
		did_reset = true;
		if (pm8011_reg_read32(st, PM8011_BIOS_REG_SCRATCHPAD) !=
		    PM8011_BIOS_FW_READY)
			return 0;
	}

	/* Enable PCI Bus Master (bit 2) now that PM8011H firmware is verified */
	if (bios_pci_read16(bdf, 0x04u, &pci_cmd) == 0) {
		uint16_t want = (uint16_t)(pci_cmd | 0x0006u | (has_bar4 ? 0x0001u : 0u));

		if (want != pci_cmd)
			(void)bios_pci_write16(bdf, 0x04u, want);
	}

	/* Populate QueueDesc (64-byte aligned at st->qdesc) */
	qdesc_phys = st->state_phys + (uint32_t)offsetof(struct pm8011_bios_state, qdesc);
	sq_phys = st->state_phys + (uint32_t)offsetof(struct pm8011_bios_state, sq);
	cq_phys = st->state_phys + (uint32_t)offsetof(struct pm8011_bios_state, cq);

	st->qdesc.sq_dma_addr = sq_phys;
	st->qdesc.cq_dma_addr = cq_phys;
	st->qdesc.depth = PM8011_BIOS_QUEUE_DEPTH;
	st->qdesc.msix_vector = 0;
	st->qdesc.flags = PM8011_BIOS_QUEUE_ENABLE;
	st->qdesc.reserved = 0;

	st->sq_tail = 0;
	st->cq_head = 0;
	st->cq_phase = 1;
	st->next_tag = 1;

	/* Program host half of CfgTable (32-bit aligned words) */
	host_minor = st->fw_proto_minor < PM8011_BIOS_PROTO_MINOR
			     ? st->fw_proto_minor
			     : PM8011_BIOS_PROTO_MINOR;
	pm8011_cfg_write32(st, PM8011_CFG_OFF_HOST_PROTO,
			   ((uint32_t)host_minor << 16) | PM8011_BIOS_PROTO_MAJOR);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_RESERVED2, 0u);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_HOST_FEAT_LO, PM8011_BIOS_FEAT_POLLING);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_HOST_FEAT_HI, 0u);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_NUM_Q_DEPTH,
			   ((uint32_t)PM8011_BIOS_QUEUE_DEPTH << 16) | 1u);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_RESERVED3, 0u);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_QDESC_LO, qdesc_phys);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_QDESC_HI, 0u);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_PAGE_SIZE, PM8011_BIOS_HOST_PAGE_SIZE);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_CMD_TIMEOUT, 0u);

	__asm__ volatile("" ::: "memory");
	pm8011_reg_write32(st, PM8011_BIOS_REG_INBOUND_DB, PM8011_BIOS_DB_CFG_COMMIT);
	if (!wait_doorbell_clear(st, PM8011_BIOS_DB_CFG_COMMIT,
				 (uint16_t)(5u * BDA_TICKS_PER_SEC)))
		return 0;

	if (pm8011_reg_read32(st, PM8011_BIOS_REG_SCRATCHPAD) !=
	    PM8011_BIOS_FW_RUNNING)
		return 0;

	st->num_drives = pm8011_scan_disks(st, did_reset);
	print_post_banner(st);

	if (st->num_drives == 0) {
		/* Stop queues cleanly before caller frees our 8 KiB BDA block */
		soft_reset_controller(st);
		return 0;
	}

	bios_scratch_write8(PM8011_SCRATCH_NUM_DRV, st->num_drives);
	return st->num_drives;
}

/* -------------------------------------------------------------------------
 * Early POST probe (runs on caller stack before any BDA memory allocation)
 * ------------------------------------------------------------------------- */

void pm8011_rom_init(uint16_t bdf)
{
	uint32_t bar0 = 0, bar1 = 0, bar4 = 0;
	uint32_t bar0_base, scratch, ctcfg, ctmem, sig_lo, sig_hi, proto_w;
	uint16_t orig_cmd = 0, want_cmd, bar4_base = 0, mem_kb, state_seg;
	uint8_t has_bar4 = 0, num_drives;
	bool cmd_modified = false;

	if (bios_pci_read32(bdf, 0x10u, &bar0) != 0)
		return;
	/* BAR0 must be memory space (bit 0 == 0) */
	if (bar0 & 1u)
		return;
	/* If 64-bit BAR (bits 2:1 == 2), upper 32 bits must be 0 (< 4 GiB) */
	if ((bar0 & 0x6u) == 0x4u) {
		if (bios_pci_read32(bdf, 0x14u, &bar1) != 0 || bar1 != 0u)
			return;
	}
	bar0_base = bar0 & ~0xfu;
	if (bar0_base == 0u || bar0_base == 0xfffffff0u)
		return;

	/* Check optional BAR4 I/O mirror (config 0x20, 256 B I/O ports) */
	if (bios_pci_read32(bdf, 0x20u, &bar4) == 0 && (bar4 & 1u) != 0u) {
		uint32_t io_base = bar4 & ~3u;

		if (io_base != 0u && io_base < 0x10000u) {
			bar4_base = (uint16_t)io_base;
			has_bar4 = 1u;
		}
	}

	/* Ensure Memory (and BAR4 I/O) decoding is enabled; do NOT set BusMaster yet */
	if (bios_pci_read16(bdf, 0x04u, &orig_cmd) != 0)
		return;
	want_cmd = (uint16_t)(orig_cmd | 0x0002u | (has_bar4 ? 0x0001u : 0u));
	if (want_cmd != orig_cmd) {
		if (bios_pci_write16(bdf, 0x04u, want_cmd) != 0)
			return;
		cmd_modified = true;
	}

	/* Fast check SCRATCHPAD: stock HPE firmware fails immediately (< 1 ms) */
	scratch = raw_reg_read32(bar0_base, bar4_base, has_bar4,
				 PM8011_BIOS_REG_SCRATCHPAD);
	if (scratch == PM8011_BIOS_FW_BOOTING) {
		uint32_t prev = bios_bda_ticks32();
		uint32_t elapsed = 0;
		uint32_t spins = 0;

		while (scratch == PM8011_BIOS_FW_BOOTING &&
		       elapsed < (uint32_t)(5u * BDA_TICKS_PER_SEC) &&
		       spins < POLL_SPIN_LIMIT) {
			uint32_t cur = bios_bda_ticks32();

			if (cur != prev) {
				prev = cur;
				elapsed++;
			}
			scratch = raw_reg_read32(bar0_base, bar4_base, has_bar4,
						 PM8011_BIOS_REG_SCRATCHPAD);
			spins++;
		}
	}

	if (scratch != PM8011_BIOS_FW_READY && scratch != PM8011_BIOS_FW_RUNNING)
		goto bail_restore;

	/* Verify CTCFG and CTMEM per protocol section 10.2 */
	ctcfg = raw_reg_read32(bar0_base, bar4_base, has_bar4,
			       PM8011_BIOS_REG_CTCFG_OFFSET);
	ctmem = raw_reg_read32(bar0_base, bar4_base, has_bar4,
			       PM8011_BIOS_REG_CTMEM_OFFSET);
	if ((ctcfg & PM8011_BIOS_CTCFG_MASK) != PM8011_BIOS_CTCFG_BAR0)
		goto bail_restore;
	if (ctmem < PM8011_BIOS_REGS_SIZE ||
	    (ctmem & (PM8011_BIOS_CFG_TABLE_ALIGN - 1u)) != 0u ||
	    ctmem > PM8011_BIOS_BAR0_SIZE - 256u)
		goto bail_restore;

	/* Verify CfgTable signature "PM8011H\0" and proto_major == 1 */
	sig_lo = pm8011_mmio_read32(bar0_base + ctmem + PM8011_CFG_OFF_SIG_LO);
	sig_hi = pm8011_mmio_read32(bar0_base + ctmem + PM8011_CFG_OFF_SIG_HI);
	proto_w = pm8011_mmio_read32(bar0_base + ctmem + PM8011_CFG_OFF_PROTO);
	if (sig_lo != PM8011_BIOS_SIG_LO || sig_hi != PM8011_BIOS_SIG_HI ||
	    (proto_w & 0xffffu) != PM8011_BIOS_PROTO_MAJOR)
		goto bail_restore;

	/* Reserve 8 KiB below EBDA via BDA 0x0040:0x0013 */
	mem_kb = bios_bda_read16(BDA_BASE_MEM_KB);
	if (mem_kb < 128u)
		goto bail_restore;
	mem_kb = (uint16_t)(mem_kb - PM8011_BIOS_RESERVE_KB);
	bios_bda_write16(BDA_BASE_MEM_KB, mem_kb);

	state_seg = (uint16_t)(mem_kb * 64u);
	bios_set_state_seg(state_seg);

	num_drives = bios_run_on_state_stack(state_seg, bdf, bar0_base, ctmem,
					     bar4_base, has_bar4);
	if (num_drives == 0) {
		/* Release reservation cleanly if no drives or init failed */
		bios_set_state_seg(0u);
		bios_bda_write16(BDA_BASE_MEM_KB,
				 (uint16_t)(mem_kb + PM8011_BIOS_RESERVE_KB));
	}
	return;

bail_restore:
	if (cmd_modified)
		(void)bios_pci_write16(bdf, 0x04u, orig_cmd);
}

/* -------------------------------------------------------------------------
 * BBS Boot Connection Vector (BCV): hook IVT INT 13h and BDA hd_count
 * ------------------------------------------------------------------------- */

void pm8011_rom_bcv(struct pm8011_bios_state *st)
{
	uint8_t hd_count;

	if (st->num_drives == 0 || st->first_drive != 0)
		return;

	bios_ivt_read(0x13u, &st->orig_int13_off, &st->orig_int13_seg);
	hd_count = bios_bda_read8(BDA_HD_COUNT);

	st->first_drive = (uint8_t)(0x80u + hd_count);
	st->last_status = INT13_OK;

	/* Mirror chain/dispatch fields into ASM trampoline scratch */
	bios_scratch_write16(PM8011_SCRATCH_ORIG_OFF, st->orig_int13_off);
	bios_scratch_write16(PM8011_SCRATCH_ORIG_SEG, st->orig_int13_seg);
	bios_scratch_write8(PM8011_SCRATCH_FIRST_DRV, st->first_drive);
	bios_scratch_write8(PM8011_SCRATCH_NUM_DRV, st->num_drives);

	bios_bda_write8(BDA_HD_COUNT, (uint8_t)(hd_count + st->num_drives));
	bios_ivt_write(0x13u, bios_get_int13_isr_off(), bios_get_cs());
}
