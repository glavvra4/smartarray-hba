/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PM8011-HBA Legacy BIOS Option ROM: hardware, queue engine, POST init & BCV.
 */
#include "pm8011_bios.h"

#define PORT61_ADDR		0x0061u
#define PORT61_REFRESH_BIT	0x10u
#define PORT61_EDGES_PER_MS	66u	/* 66 * 15.085 us ~= 996 us */
#define BDA_TICK_MS		55u	/* 1000 / 18.2065 ~= 54.9 ms */
#define FALLBACK_SPINS_PER_MS	65536u	/* safety bound if neither port 0x61 nor BDA ticks */
#define DOORBELL_TIMEOUT_MS	5000u
#define FAULT_RESET_TIMEOUT_MS	500u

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
 * IF=0-safe monotonic millisecond timer (Port 0x61 bit 4 + BDA tick fallback)
 * ------------------------------------------------------------------------- */

struct pm8011_timer {
	uint32_t last_bda;
	uint32_t elapsed_ms;
	uint32_t spins;
	uint8_t last_p61;
	uint8_t edges;
};

static void timer_init(struct pm8011_timer *t)
{
	t->last_bda = bios_bda_ticks32();
	t->last_p61 = (uint8_t)(bios_io_in8(PORT61_ADDR) & PORT61_REFRESH_BIT);
	t->elapsed_ms = 0u;
	t->spins = 0u;
	t->edges = 0u;
}

static uint32_t timer_step(struct pm8011_timer *t)
{
	uint8_t p61 = (uint8_t)(bios_io_in8(PORT61_ADDR) & PORT61_REFRESH_BIT);

	if (p61 != t->last_p61) {
		t->last_p61 = p61;
		t->spins = 0u;
		t->last_bda = bios_bda_ticks32();
		if (++t->edges >= PORT61_EDGES_PER_MS) {
			t->edges = 0u;
			t->elapsed_ms++;
		}
	} else {
		uint32_t cur = bios_bda_ticks32();

		if (cur != t->last_bda) {
			t->last_bda = cur;
			t->edges = 0u;
			t->spins = 0u;
			t->elapsed_ms += BDA_TICK_MS;
		} else if (++t->spins >= FALLBACK_SPINS_PER_MS) {
			t->spins = 0u;
			t->elapsed_ms++;
		}
	}
	return t->elapsed_ms;
}

void pm8011_delay_ms(uint16_t ms)
{
	struct pm8011_timer t;

	if (ms == 0u)
		return;
	timer_init(&t);
	while (timer_step(&t) < ms)
		;
}

static bool wait_doorbell_clear(const struct pm8011_bios_state *st,
				uint32_t bit, uint16_t timeout_ms)
{
	struct pm8011_timer t;

	timer_init(&t);
	for (;;) {
		if ((pm8011_reg_read32(st, PM8011_BIOS_REG_INBOUND_DB) & bit) == 0u)
			return true;
		if (timer_step(&t) >= timeout_ms)
			return false;
	}
}

static void soft_reset_controller(const struct pm8011_bios_state *st,
				  uint16_t timeout_ms)
{
	pm8011_reg_write32(st, PM8011_BIOS_REG_OUT_INTR_MASK, PM8011_BIOS_INTR_MASK);
	pm8011_reg_write32(st, PM8011_BIOS_REG_INBOUND_DB, PM8011_BIOS_DB_SOFT_RESET);
	(void)wait_doorbell_clear(st, PM8011_BIOS_DB_SOFT_RESET, timeout_ms);
}

/* -------------------------------------------------------------------------
 * Synchronous polling command submission (Queue 0)
 * ------------------------------------------------------------------------- */

int pm8011_submit_sync(struct pm8011_bios_state *st,
		       const struct pm8011_bios_sqe *sqe,
		       struct pm8011_bios_cqe *out_cqe,
		       uint16_t timeout_ms)
{
	struct pm8011_timer t;
	uint32_t tag;
	uint16_t slot;

	if (st->faulted != 0u)
		return (int)PM8011_BIOS_SC_DMA_ERROR;

	tag = st->next_tag++;
	if (tag == 0u)
		tag = st->next_tag++;
	slot = st->sq_tail;

	rom_memcpy(&st->sq[slot], sqe, sizeof(*sqe));
	st->sq[slot].tag = tag;

	st->sq_tail = (uint16_t)((slot + 1u) & (PM8011_BIOS_QUEUE_DEPTH - 1u));

	/* Ensure SQE writes are visible before ringing INBOUND_POST_Q */
	__asm__ volatile("" ::: "memory");
	pm8011_reg_write32(st, PM8011_BIOS_REG_INBOUND_POST_Q,
			   (uint32_t)st->sq_tail);

	timer_init(&t);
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
			if (st->cq_head == 0u)
				st->cq_phase ^= 1u;

			if (copy.tag == tag) {
				if (out_cqe)
					*out_cqe = copy;
				return (int)(copy.status >> 1);
			}
		}

		if (timer_step(&t) >= timeout_ms) {
			/*
			 * Firmware did not complete before the host deadline: mark
			 * faulted and quiesce DMA so subsequent calls cannot suffer
			 * CQ desync or concurrent bounce DMA corruption.
			 */
			st->faulted = 1u;
			soft_reset_controller(st, FAULT_RESET_TIMEOUT_MS);
			return (int)PM8011_BIOS_SC_TIMEOUT;
		}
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

	bios_puts_cs(CS_STR("PM8011 Open HBA BIOS v" PM8011_ROM_VERSION " - "));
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
	st->state_seg = bios_get_state_seg();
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
		soft_reset_controller(st, DOORBELL_TIMEOUT_MS);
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
	pm8011_cfg_write32(st, PM8011_CFG_OFF_CMD_TIMEOUT, PM8011_BIOS_FW_CMD_TIMEOUT_MS);

	__asm__ volatile("" ::: "memory");
	pm8011_reg_write32(st, PM8011_BIOS_REG_INBOUND_DB, PM8011_BIOS_DB_CFG_COMMIT);
	if (!wait_doorbell_clear(st, PM8011_BIOS_DB_CFG_COMMIT, DOORBELL_TIMEOUT_MS))
		return 0;

	if (pm8011_reg_read32(st, PM8011_BIOS_REG_SCRATCHPAD) !=
	    PM8011_BIOS_FW_RUNNING)
		return 0;

	st->num_drives = pm8011_scan_disks(st, did_reset);
	print_post_banner(st);

	if (st->num_drives == 0u) {
		/* Stop queues cleanly before caller frees our 12 KiB BDA block */
		soft_reset_controller(st, DOORBELL_TIMEOUT_MS);
		return 0;
	}

	bios_scratch_write8(PM8011_SCRATCH_NUM_DRV, st->num_drives);
	return st->num_drives;
}

/* -------------------------------------------------------------------------
 * Early POST probe (runs on caller stack before any BDA memory allocation)
 * ------------------------------------------------------------------------- */

uint8_t pm8011_rom_init(uint16_t bdf)
{
	uint32_t bar0 = 0, bar1 = 0, bar4 = 0;
	uint32_t bar0_base, scratch, ctcfg, ctmem, sig_lo, sig_hi, proto_w;
	uint16_t orig_cmd = 0, want_cmd, bar4_base = 0;
	uint16_t orig_mem_kb, ebda_seg, top_kb, new_mem_kb, state_seg;
	uint8_t has_bar4 = 0, num_drives;
	bool cmd_modified = false;

	/* Multi-controller guard: never clobber an already initialized instance */
	if (bios_get_state_seg() != 0u) {
		bios_puts_cs(CS_STR("PM8011 Open HBA BIOS: extra controller skipped\r\n"));
		return 0;
	}

	if (bios_pci_read32(bdf, 0x10u, &bar0) != 0)
		return 0;
	/* BAR0 must be memory space (bit 0 == 0) */
	if (bar0 & 1u)
		return 0;
	/* If 64-bit BAR (bits 2:1 == 2), upper 32 bits must be 0 (< 4 GiB) */
	if ((bar0 & 0x6u) == 0x4u) {
		if (bios_pci_read32(bdf, 0x14u, &bar1) != 0 || bar1 != 0u)
			return 0;
	}
	bar0_base = bar0 & ~0xfu;
	if (bar0_base == 0u || bar0_base == 0xfffffff0u)
		return 0;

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
		return 0;
	want_cmd = (uint16_t)(orig_cmd | 0x0002u | (has_bar4 ? 0x0001u : 0u));
	if (want_cmd != orig_cmd) {
		if (bios_pci_write16(bdf, 0x04u, want_cmd) != 0)
			return 0;
		cmd_modified = true;
	}

	/* Fast check SCRATCHPAD: fall back to BAR0 MMIO if BAR4 I/O reads 0xFFFFFFFF */
	scratch = raw_reg_read32(bar0_base, bar4_base, has_bar4,
				 PM8011_BIOS_REG_SCRATCHPAD);
	if (has_bar4 && scratch == 0xffffffffu) {
		has_bar4 = 0u;
		scratch = raw_reg_read32(bar0_base, bar4_base, has_bar4,
					 PM8011_BIOS_REG_SCRATCHPAD);
	}

	if (scratch == PM8011_BIOS_FW_BOOTING) {
		struct pm8011_timer t;

		timer_init(&t);
		while (scratch == PM8011_BIOS_FW_BOOTING &&
		       timer_step(&t) < PM8011_BIOS_BOOT_WAIT_MS) {
			scratch = raw_reg_read32(bar0_base, bar4_base, has_bar4,
						 PM8011_BIOS_REG_SCRATCHPAD);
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

	/* Reserve 12 KiB below both BDA base memory and EBDA (BDA 0x40:0x0E) */
	orig_mem_kb = bios_bda_read16(BDA_BASE_MEM_KB);
	ebda_seg = bios_bda_read16(BDA_EBDA_SEG);
	top_kb = orig_mem_kb;
	if (ebda_seg >= 0x8000u && ebda_seg < 0xa000u) {
		uint16_t ebda_kb = (uint16_t)(ebda_seg >> 6);

		if (ebda_kb < top_kb)
			top_kb = ebda_kb;
	}
	if (top_kb < 128u + PM8011_BIOS_RESERVE_KB)
		goto bail_restore;

	new_mem_kb = (uint16_t)(top_kb - PM8011_BIOS_RESERVE_KB);
	bios_bda_write16(BDA_BASE_MEM_KB, new_mem_kb);

	state_seg = (uint16_t)(new_mem_kb * 64u);
	bios_set_state_seg(state_seg);
	if (bios_get_state_seg() != state_seg) {
		/* Shadow RAM is write-protected: cannot persist g_state_seg */
		bios_bda_write16(BDA_BASE_MEM_KB, orig_mem_kb);
		goto bail_restore;
	}

	num_drives = bios_run_on_state_stack(state_seg, bdf, bar0_base, ctmem,
					     bar4_base, has_bar4);
	if (num_drives == 0u) {
		/* Release reservation and restore PCI Command cleanly on 0 drives / failure */
		bios_set_state_seg(0u);
		bios_bda_write16(BDA_BASE_MEM_KB, orig_mem_kb);
		(void)bios_pci_write16(bdf, 0x04u, orig_cmd);
		return 0;
	}
	return num_drives;

bail_restore:
	if (cmd_modified)
		(void)bios_pci_write16(bdf, 0x04u, orig_cmd);
	return 0;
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
