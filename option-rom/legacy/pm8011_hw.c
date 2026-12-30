/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PM8011-HBA Legacy BIOS Option ROM: hardware, queue engine, POST init & BCV.
 */
#include "pm8011_bios.h"

#define PORT61_ADDR		0x0061u
#define PORT61_REFRESH_BIT	0x10u
#define PORT61_EDGES_PER_MS	66u	/* 66 * 15.085 us ~= 996 us */
#define BDA_TICK_MS		55u	/* 1000 / 18.2065 ~= 54.9 ms */
#define FALLBACK_SPINS_PER_MS	1024u	/* ~1 us per port 0x61 read when the refresh bit is stuck */
#define DOORBELL_TIMEOUT_MS	5000u
#define FAULT_RESET_TIMEOUT_MS	500u
#define LOG_TAIL_BYTES		1024u
#define MIN_MAX_TRANSFER	4096u	/* protocol minimum of CfgTable.max_transfer_bytes */
#define PCI_REG_COMMAND		0x04u
#define PCI_CMD_IO		0x0001u
#define PCI_CMD_MEMORY		0x0002u
#define PCI_CMD_BUS_MASTER	0x0004u
#define EBDA_MAX_KB		64u
#define BASE_MEM_TOP_KB		640u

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

/*
 * Turn on bus mastering and the decoders that the driver uses. A failure is not
 * reported here: the next command to the controller times out instead.
 */
static void enable_pci_command(const struct pm8011_bios_state *st)
{
	uint16_t cmd = 0, want;

	if (bios_pci_read16(st->bdf, PCI_REG_COMMAND, &cmd) != 0)
		return;
	want = (uint16_t)(cmd | PCI_CMD_MEMORY | PCI_CMD_BUS_MASTER |
			  (st->has_bar4 ? PCI_CMD_IO : 0u));
	if (want != cmd)
		(void)bios_pci_write16(st->bdf, PCI_REG_COMMAND, want);
}

/* -------------------------------------------------------------------------
 * IF=0-safe monotonic millisecond timer
 *
 * With IF=1 the port 0x61 refresh bit and the BDA tick count run at the same
 * time and measure the same interval, so only one of them is counted: port
 * 0x61 while it toggles, otherwise BDA ticks with polls filling the gaps.
 * ------------------------------------------------------------------------- */

struct pm8011_timer {
	uint32_t last_bda;
	uint32_t elapsed_ms;
	uint16_t spins;
	uint8_t last_p61;
	uint8_t edges;
	uint8_t spin_ms;	/* ms counted by polls since the last BDA tick */
	bool p61_active;
};

static void timer_init(struct pm8011_timer *t)
{
	t->last_bda = bios_bda_ticks32();
	t->last_p61 = (uint8_t)(bios_io_in8(PORT61_ADDR) & PORT61_REFRESH_BIT);
	t->elapsed_ms = 0u;
	t->spins = 0u;
	t->edges = 0u;
	t->spin_ms = 0u;
	t->p61_active = false;
}

static uint32_t timer_step(struct pm8011_timer *t)
{
	uint8_t p61 = (uint8_t)(bios_io_in8(PORT61_ADDR) & PORT61_REFRESH_BIT);
	uint32_t cur;

	if (p61 != t->last_p61) {
		t->last_p61 = p61;
		t->p61_active = true;
		t->spins = 0u;
		if (++t->edges >= PORT61_EDGES_PER_MS) {
			t->edges = 0u;
			t->elapsed_ms++;
		}
		return t->elapsed_ms;
	}

	cur = bios_bda_ticks32();
	if (!t->p61_active && cur != t->last_bda) {
		t->last_bda = cur;
		t->spins = 0u;
		/* The polls have already counted a part of this tick */
		if (t->spin_ms < BDA_TICK_MS)
			t->elapsed_ms += BDA_TICK_MS - t->spin_ms;
		t->spin_ms = 0u;
	} else if (++t->spins >= FALLBACK_SPINS_PER_MS) {
		t->spins = 0u;
		t->elapsed_ms++;
		if (t->p61_active) {
			/* The refresh bit is stuck: BDA ticks count from here on */
			t->p61_active = false;
			t->last_bda = cur;
			t->spin_ms = 0u;
		} else if (t->spin_ms < BDA_TICK_MS) {
			t->spin_ms++;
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

/* Returns true, and clears st->dma_live, once the firmware confirms that DMA has stopped */
static bool soft_reset_controller(struct pm8011_bios_state *st, uint16_t timeout_ms)
{
	pm8011_reg_write32(st, PM8011_BIOS_REG_OUT_INTR_MASK, PM8011_BIOS_INTR_MASK);
	pm8011_reg_write32(st, PM8011_BIOS_REG_INBOUND_DB, PM8011_BIOS_DB_SOFT_RESET);
	if (!wait_doorbell_clear(st, PM8011_BIOS_DB_SOFT_RESET, timeout_ms))
		return false;
	st->dma_live = 0u;
	return true;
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
			 * No CQE at all before the host deadline (a firmware
			 * SC_TIMEOUT arrives as a CQE above and is not a fault): mark
			 * faulted and quiesce DMA so subsequent calls cannot suffer
			 * CQ desync or concurrent bounce DMA corruption. A failed
			 * reset stays visible in st->dma_live.
			 */
			st->faulted = 1u;
			(void)soft_reset_controller(st, FAULT_RESET_TIMEOUT_MS);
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

static uint8_t read_bar0_byte(const struct pm8011_bios_state *st, uint32_t off)
{
	uint32_t word = pm8011_mmio_read32(st->bar0_base + (off & ~3u));

	return (uint8_t)(word >> ((off & 3u) * 8u));
}

static void print_crlf(void)
{
	bios_putc('\r');
	bios_putc('\n');
}

static void print_rom_name(void)
{
	bios_puts_cs(CS_STR("PM8011 Open HBA BIOS"));
}

/*
 * Print the newest tail of the firmware GSM log ring when 0 drives are found
 * so hardware/expander diagnostics are visible on the POST screen without a
 * UART or OS.
 */
static PM8011_NOINLINE void print_fw_log_tail(const struct pm8011_bios_state *st)
{
	uint32_t base = pm8011_cfg_read32(st, PM8011_CFG_OFF_LOG_OFFSET);
	uint32_t size = pm8011_cfg_read32(st, PM8011_CFG_OFF_LOG_SIZE);
	uint32_t ring, magic, cap, wpos, flags;
	uint32_t avail, show, start, i;
	uint32_t data_off;
	bool skip_partial = false;

	if (base == 0u || (base & 3u) != 0u || size <= PM8011_BIOS_LOG_HDR_SIZE ||
	    size > PM8011_BIOS_BAR0_SIZE || base > PM8011_BIOS_BAR0_SIZE - size) {
		base = PM8011_BIOS_LOG_OFFSET;
		size = PM8011_BIOS_LOG_SIZE;
	}
	ring = st->bar0_base + base;
	magic = pm8011_mmio_read32(ring);
	cap = pm8011_mmio_read32(ring + 4u);
	wpos = pm8011_mmio_read32(ring + 8u);
	flags = pm8011_mmio_read32(ring + 12u);
	data_off = base + PM8011_BIOS_LOG_HDR_SIZE;

	if (magic != PM8011_BIOS_LOG_MAGIC || cap == 0u ||
	    cap > size - PM8011_BIOS_LOG_HDR_SIZE)
		return;

	avail = ((flags & PM8011_BIOS_LOG_FLAG_WRAPPED) != 0u || wpos >= cap)
			? cap
			: wpos;
	if (avail == 0u)
		return;

	show = avail > LOG_TAIL_BYTES ? LOG_TAIL_BYTES : avail;
	if (show < avail)
		skip_partial = true;
	start = ((wpos % cap) + (cap - show)) % cap;

	for (i = 0u; i < show; i++) {
		uint32_t idx = start + i;
		uint8_t c;

		if (idx >= cap)
			idx -= cap;
		c = read_bar0_byte(st, data_off + idx);
		if (skip_partial) {
			if (c == '\n')
				skip_partial = false;
			continue;
		}
		if (c == '\n') {
			print_crlf();
		} else if (c >= 0x20u && c < 0x7fu) {
			bios_putc((char)c);
		}
	}
}

static void print_post_banner(const struct pm8011_bios_state *st)
{
	uint8_t i;

	print_rom_name();
	bios_puts_cs(CS_STR(" v" PM8011_ROM_VERSION " - "));
	rom_print_u32(st->num_drives);
	bios_puts_cs(CS_STR(" drive(s) found"));
	if (st->num_drives == 0u) {
		bios_puts_cs(CS_STR(" (PHY:"));
		rom_print_u32(st->diag_phys_up);
		bios_puts_cs(CS_STR(" EXP:"));
		rom_print_u32(st->diag_exp_count);
		bios_puts_cs(CS_STR(" TGT:"));
		rom_print_u32(st->diag_raw_targets);
		bios_puts_cs(CS_STR(" ERR:"));
		rom_print_u32(st->diag_last_err);
		bios_putc(')');
	}
	print_crlf();
	if (st->diag_hidden_targets != 0u) {
		bios_puts_cs(CS_STR("  targets not listed: "));
		rom_print_u32(st->diag_hidden_targets);
		print_crlf();
	}
	if (st->num_drives == 0u)
		print_fw_log_tail(st);

	for (i = 0; i < st->num_drives; i++) {
		const struct pm8011_bios_disk *d = &st->disks[i];

		if ((d->flags & PM8011_BIOS_DISK_BEHIND_EXP) != 0u) {
			bios_puts_cs(CS_STR("  P"));
			rom_print_u32(d->port_id);
			bios_puts_cs(CS_STR(":E"));
			rom_print_u32(d->expander_phy_id);
		} else {
			bios_puts_cs(CS_STR("  PHY "));
			rom_print_u32(d->expander_phy_id);
		}
		if (d->protocol == PM8011_BIOS_PROTO_SATA)
			bios_puts_cs(CS_STR(": SATA "));
		else
			bios_puts_cs(CS_STR(": SAS  "));
		rom_puts_ds(d->model);
		bios_puts_cs(CS_STR(" ("));
		rom_print_u32(disk_size_gib(d));
		bios_puts_cs(CS_STR(" GiB)"));
		if ((d->flags & PM8011_BIOS_DISK_BOOTABLE) != 0u)
			bios_puts_cs(CS_STR(" [BOOT]"));
		print_crlf();
	}
}

/* -------------------------------------------------------------------------
 * Controller init (runs on reserved private stack in state_seg)
 * ------------------------------------------------------------------------- */

/*
 * Stop the controller before its queue memory goes back to the BIOS. A faulted
 * controller has had its reset already; repeating it would only add delay.
 */
static uint8_t release_controller(struct pm8011_bios_state *st)
{
	if (st->dma_live != 0u && st->faulted == 0u)
		(void)soft_reset_controller(st, DOORBELL_TIMEOUT_MS);
	return st->dma_live != 0u ? PM8011_BIOS_INIT_DMA_LIVE : 0u;
}

/* The reason is printed first: the reset adds its own lines to the firmware log */
static uint8_t init_abort(struct pm8011_bios_state *st, const char *cs_reason)
{
	print_rom_name();
	bios_puts_cs(cs_reason);
	bios_puts_cs(CS_STR(", last_error "));
	rom_print_u32(pm8011_cfg_read32(st, PM8011_CFG_OFF_LAST_ERROR));
	print_crlf();
	return release_controller(st);
}

/*
 * Returns the number of INT 13h drives, 0 when there are none and the caller
 * may reuse the reserved block, or PM8011_BIOS_INIT_DMA_LIVE when it may not.
 */
uint8_t pm8011_init_controller(struct pm8011_bios_state *st, uint16_t bdf,
			       uint32_t bar0, uint32_t ctmem,
			       uint16_t bar4, uint8_t has_bar4)
{
	uint32_t proto_word, max_q_word, scratch;
	uint16_t max_queues, max_depth, host_minor;
	uint64_t caps;
	bool did_reset = false;
	uint32_t qdesc_phys, sq_phys, cq_phys;
	uint16_t cfg_off;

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

	if (max_queues < 1u || max_depth < PM8011_BIOS_QUEUE_DEPTH ||
	    pm8011_cfg_read32(st, PM8011_CFG_OFF_MAX_XFER) < MIN_MAX_TRANSFER)
		return init_abort(st, CS_STR(": FW limits too low"));

	if ((caps & (PM8011_BIOS_CAP_SAS_STP | PM8011_BIOS_CAP_SAS_SSP)) == 0) {
		print_post_banner(st);
		return 0;
	}

	/* Mask interrupts: Option ROM operates strictly in polling mode */
	pm8011_reg_write32(st, PM8011_BIOS_REG_OUT_INTR_MASK, PM8011_BIOS_INTR_MASK);

	scratch = pm8011_reg_read32(st, PM8011_BIOS_REG_SCRATCHPAD);
	if (scratch != PM8011_BIOS_FW_READY) {
		/* A previous owner's queues may still be live, possibly in this very block */
		st->dma_live = 1u;
		if (!soft_reset_controller(st, DOORBELL_TIMEOUT_MS))
			st->faulted = 1u;
		did_reset = true;
		if (st->faulted != 0u ||
		    pm8011_reg_read32(st, PM8011_BIOS_REG_SCRATCHPAD) !=
		    PM8011_BIOS_FW_READY)
			return init_abort(st, CS_STR(": soft reset failed"));
	}

	/* Enable PCI Bus Master (bit 2) now that PM8011H firmware is verified */
	enable_pci_command(st);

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

	/* Program host half of CfgTable (32-bit aligned words): zero it, then the fields in use */
	for (cfg_off = PM8011_CFG_OFF_HOST_PROTO;
	     cfg_off < PM8011_CFG_OFF_RESERVED4_END;
	     cfg_off = (uint16_t)(cfg_off + 4u))
		pm8011_cfg_write32(st, cfg_off, 0u);
	host_minor = st->fw_proto_minor < PM8011_BIOS_PROTO_MINOR
			     ? st->fw_proto_minor
			     : PM8011_BIOS_PROTO_MINOR;
	pm8011_cfg_write32(st, PM8011_CFG_OFF_HOST_PROTO,
			   ((uint32_t)host_minor << 16) | PM8011_BIOS_PROTO_MAJOR);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_HOST_FEAT_LO, PM8011_BIOS_FEAT_POLLING);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_NUM_Q_DEPTH,
			   ((uint32_t)PM8011_BIOS_QUEUE_DEPTH << 16) | 1u);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_QDESC_LO, qdesc_phys);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_PAGE_SIZE, PM8011_BIOS_HOST_PAGE_SIZE);
	pm8011_cfg_write32(st, PM8011_CFG_OFF_CMD_TIMEOUT, PM8011_BIOS_FW_CMD_TIMEOUT_MS);

	st->dma_live = 1u;
	__asm__ volatile("" ::: "memory");
	pm8011_reg_write32(st, PM8011_BIOS_REG_INBOUND_DB, PM8011_BIOS_DB_CFG_COMMIT);
	if (!wait_doorbell_clear(st, PM8011_BIOS_DB_CFG_COMMIT, DOORBELL_TIMEOUT_MS) ||
	    pm8011_reg_read32(st, PM8011_BIOS_REG_SCRATCHPAD) !=
	    PM8011_BIOS_FW_RUNNING)
		return init_abort(st, CS_STR(": config commit failed"));

	st->num_drives = pm8011_scan_disks(st, did_reset);
	/* Before the final reset: its "PHY n: down" lines would push the scan out of the log tail */
	print_post_banner(st);

	if (st->num_drives == 0u)
		return release_controller(st);

	bios_scratch_write8(PM8011_SCRATCH_NUM_DRV, st->num_drives);
	return st->num_drives;
}

/* -------------------------------------------------------------------------
 * Low-memory reservation
 *
 * The BIOS keeps BASE_MEM_KB * 64 == EBDA_SEG, and an EBDA that grows later is
 * copied down by its own size (its first byte, in KiB). So the EBDA moves down by
 * 12 KiB and our block takes the place between it and its old end: nothing that
 * the BIOS moves afterwards contains the DMA rings.
 *
 *   before:  | conventional memory          | EBDA        |
 *   after:   | conventional memory | EBDA   | our 12 KiB  |
 *
 * Without an EBDA right above the base memory the block is the top 12 KiB of
 * the base memory.
 * ------------------------------------------------------------------------- */

struct low_mem {
	uint16_t orig_mem_kb;
	uint16_t orig_ebda_seg;
	uint16_t new_ebda_seg;
	uint16_t state_seg;
	uint8_t ebda_kb;	/* size of the EBDA that was moved, 0 when it stays in place */
};

static bool reserve_low_mem(struct low_mem *m)
{
	uint16_t top_kb, new_mem_kb;

	m->orig_mem_kb = bios_bda_read16(BDA_BASE_MEM_KB);
	m->orig_ebda_seg = bios_bda_read16(BDA_EBDA_SEG);
	m->ebda_kb = 0u;
	top_kb = m->orig_mem_kb;
	if (m->orig_ebda_seg >= 0x8000u && m->orig_ebda_seg < 0xa000u) {
		uint16_t ebda_start_kb = (uint16_t)(m->orig_ebda_seg >> 6);

		if (ebda_start_kb < top_kb) {
			top_kb = ebda_start_kb;
		} else if (ebda_start_kb == top_kb && (m->orig_ebda_seg & 0x3fu) == 0u) {
			uint8_t kb = bios_far_read8(m->orig_ebda_seg, 0u);

			if (kb >= 1u && kb <= EBDA_MAX_KB &&
			    (uint32_t)top_kb + kb <= BASE_MEM_TOP_KB)
				m->ebda_kb = kb;
		}
	}
	if (top_kb < 128u + PM8011_BIOS_RESERVE_KB)
		return false;

	new_mem_kb = (uint16_t)(top_kb - PM8011_BIOS_RESERVE_KB);
	m->new_ebda_seg = (uint16_t)(new_mem_kb * 64u);
	m->state_seg = (uint16_t)((new_mem_kb + m->ebda_kb) * 64u);
	if (m->ebda_kb != 0u) {
		bios_move_seg_kb(m->new_ebda_seg, m->orig_ebda_seg, m->ebda_kb);
		bios_bda_write16(BDA_EBDA_SEG, m->new_ebda_seg);
	}
	bios_bda_write16(BDA_BASE_MEM_KB, new_mem_kb);
	return true;
}

/* Only while nothing, the controller included, uses the block any more */
static void release_low_mem(const struct low_mem *m)
{
	if (m->ebda_kb != 0u) {
		bios_move_seg_kb(m->orig_ebda_seg, m->new_ebda_seg, m->ebda_kb);
		bios_bda_write16(BDA_EBDA_SEG, m->orig_ebda_seg);
	}
	bios_bda_write16(BDA_BASE_MEM_KB, m->orig_mem_kb);
}

/* -------------------------------------------------------------------------
 * Early POST probe (runs on caller stack before any BDA memory allocation)
 * ------------------------------------------------------------------------- */

uint8_t pm8011_rom_init(uint16_t bdf)
{
	uint32_t bar0 = 0, bar1 = 0, bar4 = 0;
	uint32_t bar0_base, scratch, ctcfg, ctmem, sig_lo, sig_hi, proto_w;
	uint16_t orig_cmd = 0, want_cmd, bar4_base = 0;
	struct low_mem mem;
	uint8_t has_bar4 = 0, num_drives;
	bool cmd_modified = false;

	/* Multi-controller guard: never clobber an already initialized instance */
	if (bios_get_state_seg() != 0u) {
		print_rom_name();
		bios_puts_cs(CS_STR(": extra controller skipped\r\n"));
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
	if (bios_pci_read16(bdf, PCI_REG_COMMAND, &orig_cmd) != 0)
		return 0;
	want_cmd = (uint16_t)(orig_cmd | PCI_CMD_MEMORY | (has_bar4 ? PCI_CMD_IO : 0u));
	if (want_cmd != orig_cmd) {
		if (bios_pci_write16(bdf, PCI_REG_COMMAND, want_cmd) != 0)
			return 0;
		cmd_modified = true;
	}

	/* Fast check SCRATCHPAD: fall back to BAR0 MMIO if BAR4 I/O does not return a valid PM8011 FW state */
	scratch = raw_reg_read32(bar0_base, bar4_base, has_bar4,
				 PM8011_BIOS_REG_SCRATCHPAD);
	if (has_bar4 &&
	    scratch != PM8011_BIOS_FW_BOOTING &&
	    scratch != PM8011_BIOS_FW_READY &&
	    scratch != PM8011_BIOS_FW_RUNNING) {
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

	if (!reserve_low_mem(&mem))
		goto bail_restore;

	bios_set_state_seg(mem.state_seg);
	if (bios_get_state_seg() != mem.state_seg) {
		/* Shadow RAM is write-protected: cannot persist g_state_seg */
		release_low_mem(&mem);
		goto bail_restore;
	}

	num_drives = bios_run_on_state_stack(mem.state_seg, bdf, bar0_base, ctmem,
					     bar4_base, has_bar4);
	if (num_drives == 0u || num_drives == PM8011_BIOS_INIT_DMA_LIVE) {
		bios_set_state_seg(0u);
		if (num_drives == 0u)
			release_low_mem(&mem);
		else	/* the block stays reserved and the card loses the bus */
			orig_cmd = (uint16_t)(orig_cmd & ~PCI_CMD_BUS_MASTER);
		(void)bios_pci_write16(bdf, PCI_REG_COMMAND, orig_cmd);
		return 0;
	}
	return num_drives;

bail_restore:
	if (cmd_modified)
		(void)bios_pci_write16(bdf, PCI_REG_COMMAND, orig_cmd);
	return 0;
}

/* -------------------------------------------------------------------------
 * BBS Boot Connection Vector (BCV): hook IVT INT 13h and BDA hd_count
 * ------------------------------------------------------------------------- */

void pm8011_rom_bcv(struct pm8011_bios_state *st)
{
	uint16_t cur_off, cur_seg;
	uint8_t hd_count;

	if (st->num_drives == 0u)
		return;

	/* The BIOS may have turned bus mastering off since POST */
	enable_pci_command(st);

	/*
	 * Do nothing while our ISR is at the head of INT 13h, or while our drives
	 * are still counted in BDA (another ROM chained on top of us). Only hook
	 * on the first call or after the BIOS has wiped IVT 13h and BDA_HD_COUNT.
	 */
	bios_ivt_read(0x13u, &cur_off, &cur_seg);
	if (cur_off == bios_get_int13_isr_off() && cur_seg == bios_get_cs())
		return;
	hd_count = bios_bda_read8(BDA_HD_COUNT);
	if (st->first_drive != 0u &&
	    hd_count >= (uint8_t)((st->first_drive - 0x80u) + st->num_drives))
		return;

	st->orig_int13_off = cur_off;
	st->orig_int13_seg = cur_seg;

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
