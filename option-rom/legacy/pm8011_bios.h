/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PM8011-HBA 16-bit Legacy BIOS Option ROM (INT 13h + $PnP/BCV).
 *
 * Shared declarations for the freestanding -m16 Option ROM and the host
 * ASan/UBSan unit test suite. Protocol definitions mirror
 * driver/linux/pm8011_proto.h and docs/protocol.md (verified by static
 * assertions in tests/test_legacy_proto.c).
 */
#ifndef PM8011_BIOS_H
#define PM8011_BIOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* -------------------------------------------------------------------------
 * PM8011-HBA v1 protocol constants and wire structures
 * (mirrors driver/linux/pm8011_proto.h; cross-checked in host tests)
 * ------------------------------------------------------------------------- */

#define PM8011_BIOS_PROTO_MAJOR		1u
#define PM8011_BIOS_PROTO_MINOR		3u

#define PM8011_BIOS_MIN_QUEUE_DEPTH	16u
#define PM8011_BIOS_QUEUE_DEPTH		16u
#define PM8011_BIOS_HOST_PAGE_SIZE	4096u
#define PM8011_BIOS_RING_ALIGN		64u
#define PM8011_BIOS_MAX_PHYS		8u
#define PM8011_BIOS_MAX_DISKS		24u
#define PM8011_BIOS_NO_HANDLE		0xffffu

/* BAR0 / BAR4 register offsets (0x00..0xff are mirrored in BAR4 I/O space) */
#define PM8011_BIOS_REG_INBOUND_DB	0x20u
#define PM8011_BIOS_REG_OUT_INTR_MASK	0x34u
#define PM8011_BIOS_REG_INBOUND_POST_Q	0x40u
#define PM8011_BIOS_REG_OUTDB_STATUS	0x9cu
#define PM8011_BIOS_REG_OUTDB_CLEAR	0xa0u
#define PM8011_BIOS_REG_SCRATCHPAD	0xb0u
#define PM8011_BIOS_REG_CTCFG_OFFSET	0xb4u
#define PM8011_BIOS_REG_CTMEM_OFFSET	0xb8u
#define PM8011_BIOS_REGS_SIZE		0x250u

#define PM8011_BIOS_CTCFG_MASK		0xffffu
#define PM8011_BIOS_CTCFG_BAR0		0x10u
#define PM8011_BIOS_CFG_TABLE_ALIGN	0x1000u
#define PM8011_BIOS_BAR0_SIZE		(2u * 1024u * 1024u)

/*
 * Firmware log ring in BAR0 (driver/protocol/src/log.rs). The offset and size
 * are the defaults for a CfgTable that holds no usable log_offset/log_size.
 */
#define PM8011_BIOS_LOG_OFFSET		0x2000u
#define PM8011_BIOS_LOG_SIZE		0x2000u
#define PM8011_BIOS_LOG_HDR_SIZE	16u
#define PM8011_BIOS_LOG_MAGIC		0x31474f4cu	/* "LOG1" */
#define PM8011_BIOS_LOG_FLAG_WRAPPED	(1u << 2)

#define PM8011_BIOS_DB_CFG_COMMIT	0x01u
#define PM8011_BIOS_DB_SOFT_RESET	0x04u
#define PM8011_BIOS_INTR_MASK		0x05u

#define PM8011_BIOS_FW_BOOTING		0x504d0001u
#define PM8011_BIOS_FW_READY		0x504d0002u
#define PM8011_BIOS_FW_RUNNING		0x504d0003u

/* CfgTable.signature = "PM8011H\0" in little-endian 32-bit words */
#define PM8011_BIOS_SIG_LO		0x30384d50u	/* "PM80" */
#define PM8011_BIOS_SIG_HI		0x00483131u	/* "11H\0" */

/* CfgTable word offsets (32-bit aligned MMIO at BAR0 + ctmem_offset) */
#define PM8011_CFG_OFF_SIG_LO		0x00u
#define PM8011_CFG_OFF_SIG_HI		0x04u
#define PM8011_CFG_OFF_PROTO		0x08u
#define PM8011_CFG_OFF_CAPS_LO		0x18u
#define PM8011_CFG_OFF_CAPS_HI		0x1cu
#define PM8011_CFG_OFF_MAX_Q		0x20u
#define PM8011_CFG_OFF_MAX_XFER		0x28u
#define PM8011_CFG_OFF_LAST_ERROR	0x34u
#define PM8011_CFG_OFF_LOG_OFFSET	0x48u
#define PM8011_CFG_OFF_LOG_SIZE		0x4cu
#define PM8011_CFG_OFF_HOST_PROTO	0x80u
#define PM8011_CFG_OFF_RESERVED2	0x84u
#define PM8011_CFG_OFF_HOST_FEAT_LO	0x88u
#define PM8011_CFG_OFF_HOST_FEAT_HI	0x8cu
#define PM8011_CFG_OFF_NUM_Q_DEPTH	0x90u
#define PM8011_CFG_OFF_RESERVED3	0x94u
#define PM8011_CFG_OFF_QDESC_LO		0x98u
#define PM8011_CFG_OFF_QDESC_HI		0x9cu
#define PM8011_CFG_OFF_PAGE_SIZE	0xa0u
#define PM8011_CFG_OFF_CMD_TIMEOUT	0xa4u
#define PM8011_CFG_OFF_RESERVED4	0xa8u
#define PM8011_CFG_OFF_RESERVED4_END	0xf0u

/* Capabilities */
#define PM8011_BIOS_CAP_SAS_STP		(1ULL << 3)
#define PM8011_BIOS_CAP_SAS_SSP		(1ULL << 4)
#define PM8011_BIOS_CAP_EXPANDER	(1ULL << 12)

/* Host features */
#define PM8011_BIOS_FEAT_POLLING	(1u << 1)

/* QueueDesc flags */
#define PM8011_BIOS_QUEUE_ENABLE	(1u << 0)

/* Opcodes */
#define PM8011_BIOS_OP_PHY_INFO		0x0010u
#define PM8011_BIOS_OP_TARGET_LIST	0x0012u
#define PM8011_BIOS_OP_STP_EXEC		0x0020u
#define PM8011_BIOS_OP_SSP_EXEC		0x0021u

/* SQE flags */
#define PM8011_BIOS_SQE_DIR_NONE	0x0000u
#define PM8011_BIOS_SQE_DIR_TO_DEV	0x0001u
#define PM8011_BIOS_SQE_DIR_FROM_DEV	0x0002u

#ifndef PM8011_ROM_VERSION
#define PM8011_ROM_VERSION		"0.3.1"
#endif

/* CQE status codes (bits 15:1) */
#define PM8011_BIOS_SC_OK		0u
#define PM8011_BIOS_SC_INVALID		2u
#define PM8011_BIOS_SC_DMA_ERROR	3u
#define PM8011_BIOS_SC_TIMEOUT		4u
#define PM8011_BIOS_SC_DEVICE_ERROR	6u
#define PM8011_BIOS_SC_LINK_DOWN	7u
#define PM8011_BIOS_SC_BUSY		8u
#define PM8011_BIOS_SC_ABORTED		9u

/* Command / boot timeouts (firmware timeout strictly < host poll timeout) */
#define PM8011_BIOS_FW_CMD_TIMEOUT_MS	10000u
#define PM8011_BIOS_HOST_IO_TIMEOUT_MS	15000u
#define PM8011_BIOS_BOOT_WAIT_MS	20000u

_Static_assert(PM8011_BIOS_FW_CMD_TIMEOUT_MS < PM8011_BIOS_HOST_IO_TIMEOUT_MS,
	       "firmware cmd timeout must be strictly below host poll timeout");

/* BBS 1.01 DDIM return value in AX when >= 1 INT 13h IPL drive is attached */
#define PM8011_BIOS_DDIM_IPL_INT13	0x0120u

static inline uint16_t pm8011_ddim_return(uint8_t num_drives)
{
	return num_drives > 0u ? PM8011_BIOS_DDIM_IPL_INT13 : 0x0000u;
}

/* PHY / target info */
#define PM8011_BIOS_LINK_UP		2u
#define PM8011_BIOS_PROTO_NONE		0u
#define PM8011_BIOS_PROTO_SATA		1u
#define PM8011_BIOS_PROTO_SAS_SSP	2u
#define PM8011_BIOS_PROTO_SAS_EXPANDER	3u
#define PM8011_BIOS_PHY_DFE_ACTIVE	(1u << 3)	/* the receiver is being adapted to 6 Gbit/s */

/* TargetList header & entry flags */
#define PM8011_BIOS_TL_DISCOVERY_IN_PROGRESS	(1u << 0)
#define PM8011_BIOS_TARGET_BEHIND_EXPANDER	(1u << 0)
#define PM8011_BIOS_TARGET_NCQ_CAPABLE		(1u << 1)
#define PM8011_BIOS_TARGET_DIRECT_ATTACH	(1u << 2)

/* STP / FIS */
#define PM8011_BIOS_FIS_SIZE		20u
#define PM8011_BIOS_FIS_REG_H2D		0x27u
#define PM8011_BIOS_STP_PIO		5u
#define PM8011_BIOS_STP_DMA		6u

/* SSP */
#define PM8011_BIOS_TASK_SIMPLE		0u
#define PM8011_BIOS_MAX_CDB		16u

struct pm8011_bios_qdesc {
	uint64_t sq_dma_addr;
	uint64_t cq_dma_addr;
	uint16_t depth;
	uint16_t msix_vector;
	uint32_t flags;
	uint64_t reserved;
};

struct pm8011_bios_sqe {
	uint16_t opcode;
	uint16_t flags;
	uint32_t tag;
	uint16_t target_id;
	uint16_t sgl_count;
	uint32_t data_len;
	uint64_t sgl_addr;
	uint64_t aux_addr;
	uint8_t cmd[32];
};

struct pm8011_bios_cqe {
	uint32_t tag;
	uint16_t sq_head;
	uint16_t status;
	uint32_t residual;
	uint32_t detail;
};

struct pm8011_bios_phy_entry {
	uint8_t phy_id;
	uint8_t link_state;
	uint8_t link_rate;
	uint8_t protocol;
	uint16_t flags;
	uint16_t itct_handle;
	uint64_t attached_sas_addr;
	uint32_t invalid_dword_count;
	uint32_t running_disparity_count;
	uint32_t loss_of_sync_count;
	uint32_t phy_reset_failed_count;
	uint8_t sata_sig_fis[20];
	uint8_t port_id;
	uint8_t port_phy_mask;
	uint8_t reserved[10];
};

struct pm8011_bios_target_list_hdr {
	uint16_t count;
	uint16_t total_targets;
	uint32_t generation;
	uint32_t flags;
	uint32_t reserved;
};

struct pm8011_bios_target_entry {
	uint16_t itct_handle;
	uint8_t protocol;
	uint8_t link_rate;
	uint8_t port_id;
	uint8_t parent_phy_mask;
	uint8_t expander_phy_id;
	uint8_t flags;
	uint64_t sas_addr;
	uint64_t parent_sas_addr;
	uint16_t parent_handle;
	uint8_t reserved[6];
};

struct pm8011_bios_stp_cmd {
	uint8_t fis[20];
	uint8_t protocol;
	uint8_t ncq_tag;
	uint16_t aux_len;
	uint32_t stp_flags;
	uint8_t reserved[4];
};

struct pm8011_bios_ssp_cmd {
	uint8_t lun[8];
	uint8_t cdb[16];
	uint8_t task_attr;
	uint8_t task_prio;
	uint16_t aux_len;
	uint8_t cdb_len;
	uint8_t reserved[3];
};

_Static_assert(sizeof(struct pm8011_bios_qdesc) == 32, "qdesc size");
_Static_assert(sizeof(struct pm8011_bios_sqe) == 64, "sqe size");
_Static_assert(sizeof(struct pm8011_bios_cqe) == 16, "cqe size");
_Static_assert(sizeof(struct pm8011_bios_phy_entry) == 64, "phy_entry size");
_Static_assert(sizeof(struct pm8011_bios_target_list_hdr) == 16, "target_list_hdr size");
_Static_assert(sizeof(struct pm8011_bios_target_entry) == 32, "target_entry size");
_Static_assert(sizeof(struct pm8011_bios_stp_cmd) == 32, "stp_cmd size");
_Static_assert(sizeof(struct pm8011_bios_ssp_cmd) == 32, "ssp_cmd size");

/* -------------------------------------------------------------------------
 * Reserved low-memory layout (12 KiB at state_seg:0000..2FFF)
 *   0x0000..0x003F: ASM trampoline scratch (64 B, keeps state ptr non-NULL)
 *   0x0040..0x1BF7: struct pm8011_bios_state (7096 B, limit 7168 B, 64 B aligned)
 *   0x1BF8..0x3000: private 16-bit/32-bit stack (~5 KiB, safe under iLO INT 10h)
 * ------------------------------------------------------------------------- */

#define PM8011_BIOS_RESERVE_KB		12u
#define PM8011_BIOS_RESERVE_BYTES	(PM8011_BIOS_RESERVE_KB * 1024u)
#define PM8011_BIOS_STATE_OFF		0x0040u
#define PM8011_BIOS_STACK_TOP		0x3000u
#define PM8011_BIOS_AUX_SIZE		256u
#define PM8011_BIOS_BOUNCE_SIZE		4096u
#define PM8011_BIOS_MAX_STATE_SIZE	7168u

/*
 * pm8011_init_controller() result: no drives, and the controller did not
 * confirm the reset, so it may still write to the reserved block.
 */
#define PM8011_BIOS_INIT_DMA_LIVE	0xffu
_Static_assert(PM8011_BIOS_MAX_DISKS < PM8011_BIOS_INIT_DMA_LIVE,
	       "drive count must not reach PM8011_BIOS_INIT_DMA_LIVE");

/* ASM trampoline scratch offsets in state_seg:0x0000..0x003F */
#define PM8011_SCRATCH_CALLER_SP	0x00u
#define PM8011_SCRATCH_CALLER_SS	0x02u
#define PM8011_SCRATCH_ORIG_OFF		0x04u
#define PM8011_SCRATCH_ORIG_SEG		0x06u
#define PM8011_SCRATCH_FIRST_DRV	0x08u
#define PM8011_SCRATCH_NUM_DRV		0x09u
/* Vectors replaced by hook_vector() (offset, segment): they outlive the zeroing of pm8011_bios_state */
#define PM8011_SCRATCH_ORIG_INT12	0x0cu
#define PM8011_SCRATCH_ORIG_INT15	0x10u

/* struct pm8011_bios_disk.flags */
#define PM8011_BIOS_DISK_BEHIND_EXP	(1u << 0)
#define PM8011_BIOS_DISK_LBA48		(1u << 1)
#define PM8011_BIOS_DISK_PRESENT	(1u << 2)
#define PM8011_BIOS_DISK_BOOTABLE	(1u << 3)	/* LBA 0 holds an MBR with boot code */

struct pm8011_bios_disk {
	uint64_t total_sectors;
	/*
	 * SAS: the SAS address of the disk. SATA: pm8011_sata_identity(), because behind an
	 * expander the SAS address belongs to the expander PHY. 0 = the disk has no identity.
	 */
	uint64_t identity;
	uint32_t sector_size;
	uint16_t itct_handle;
	uint8_t port_id;
	uint8_t expander_phy_id;
	uint8_t protocol;
	uint8_t link_rate;
	uint8_t flags;
	uint8_t reserved;
	char model[28];
};

_Static_assert(sizeof(struct pm8011_bios_disk) == 56, "bios_disk size");

struct pm8011_bios_state {
	/* 0x0000: 64-byte aligned QueueDesc (32 B + 32 B pad) */
	struct pm8011_bios_qdesc qdesc;
	uint8_t qdesc_pad[32];
	/* 0x0040: 64-byte aligned Submission Queue (16 * 64 = 1024 B) */
	struct pm8011_bios_sqe sq[PM8011_BIOS_QUEUE_DEPTH];
	/* 0x0440: 64-byte aligned Completion Queue (16 * 16 = 256 B) */
	struct pm8011_bios_cqe cq[PM8011_BIOS_QUEUE_DEPTH];
	/* 0x0540: 64-byte aligned auxiliary buffer (256 B: FIS D2H / SCSI sense) */
	uint8_t aux[PM8011_BIOS_AUX_SIZE];
	/* 0x0640: 64-byte aligned bounce buffer (4096 B: up to 8x512 or 1x4096) */
	uint8_t bounce[PM8011_BIOS_BOUNCE_SIZE];
	/* 0x1640: discovered disks (24 * 56 = 1344 B) */
	struct pm8011_bios_disk disks[PM8011_BIOS_MAX_DISKS];
	/* 0x1B80: controller & BIOS runtime fields */
	uint32_t bar0_base;
	uint32_t ctmem_offset;
	uint32_t state_phys;	/* physical address of &st->qdesc (64 B aligned) */
	uint32_t next_tag;
	uint64_t capabilities;
	uint16_t state_seg;
	uint16_t bdf;
	uint16_t bar4_base;
	uint16_t orig_int13_off;
	uint16_t orig_int13_seg;
	uint16_t sq_tail;
	uint16_t cq_head;
	uint16_t fw_proto_minor;
	uint16_t diag_hidden_targets;	/* targets that did not fit in the TARGET_LIST buffer */
	uint8_t has_bar4;
	uint8_t first_drive;
	uint8_t num_drives;
	uint8_t last_status;
	uint8_t cq_phase;
	uint8_t faulted;
	uint8_t diag_phys_up;
	uint8_t diag_exp_count;
	uint8_t diag_raw_targets;
	uint8_t diag_last_err;
	uint8_t dma_live;	/* queues handed to the firmware and no reset confirmed since */
	uint8_t pad[3];
};

_Static_assert(offsetof(struct pm8011_bios_state, qdesc) % 64 == 0, "qdesc align");
_Static_assert(offsetof(struct pm8011_bios_state, sq) % 64 == 0, "sq align");
_Static_assert(offsetof(struct pm8011_bios_state, cq) % 64 == 0, "cq align");
_Static_assert(offsetof(struct pm8011_bios_state, aux) % 64 == 0, "aux align");
_Static_assert(offsetof(struct pm8011_bios_state, bounce) % 64 == 0, "bounce align");
_Static_assert(sizeof(struct pm8011_bios_state) <= PM8011_BIOS_MAX_STATE_SIZE,
	       "pm8011_bios_state exceeds 7168 B");
_Static_assert(PM8011_BIOS_STATE_OFF + sizeof(struct pm8011_bios_state) + 5000u <=
	       PM8011_BIOS_STACK_TOP, "insufficient private stack");

/* -------------------------------------------------------------------------
 * INT 13h register frame and EDD structures
 * ------------------------------------------------------------------------- */

/* Must match the stack layout built in head.S int13_isr */
struct bios_regs {
	uint16_t ax;
	uint16_t bx;
	uint16_t cx;
	uint16_t dx;
	uint16_t si;
	uint16_t di;
	uint16_t bp;
	uint16_t ds;
	uint16_t es;
	uint16_t flags;		/* caller's IRET flags; bit 0 = CF */
};

_Static_assert(sizeof(struct bios_regs) == 20, "bios_regs size");

struct __attribute__((packed)) edd_dap {
	uint8_t size;
	uint8_t reserved;
	uint16_t count;
	uint16_t buf_off;
	uint16_t buf_seg;
	uint64_t lba;
};

struct __attribute__((packed)) edd_drive_params {
	uint16_t size;
	uint16_t flags;
	uint32_t cyls;
	uint32_t heads;
	uint32_t spt;
	uint64_t total_sectors;
	uint16_t bytes_per_sector;
	uint32_t edd_cfg_ptr;
};

/* AH=48h result with the device path information of EDD 3.0 (struct edd_device_params in Linux) */
struct __attribute__((packed)) edd30_params {
	struct edd_drive_params base;
	uint16_t key;			/* EDD_DEVICE_PATH_KEY */
	uint8_t dpi_len;		/* bytes from key to the end */
	uint8_t reserved1;
	uint16_t reserved2;
	uint32_t host_bus;		/* ASCII, like interface_type */
	uint32_t interface_type[2];
	uint8_t pci_bus;
	uint8_t pci_slot;
	uint8_t pci_func;
	uint8_t pci_channel;
	uint32_t interface_reserved;
	uint64_t device_path;		/* SAS: the SAS address; SATA: byte 0 = port, byte 1 = PHY */
	uint64_t device_path_reserved;	/* SAS: the LUN, always 0 */
	uint8_t reserved3;
	uint8_t checksum;		/* makes the sum of the bytes from key on zero */
};

_Static_assert(sizeof(struct edd_dap) == 16, "edd_dap size");
_Static_assert(sizeof(struct edd_drive_params) == 30, "edd_drive_params size");
_Static_assert(sizeof(struct edd30_params) == 74, "edd30_params size");
_Static_assert(offsetof(struct edd30_params, key) == 30, "edd30_params.key");
_Static_assert(offsetof(struct edd30_params, checksum) == 73, "edd30_params.checksum");

#define EDD_PARAMS_SIZE_V1		26u	/* edd_drive_params without edd_cfg_ptr */
#define EDD_DEVICE_PATH_KEY		0xbeddu
/* ASCII in memory order: a string literal would be DS-relative .rodata */
#define EDD_ASCII_PCI			0x20494350u	/* "PCI " */
#define EDD_ASCII_SAS			0x20534153u	/* "SAS " */
#define EDD_ASCII_SATA			0x41544153u	/* "SATA" */
#define EDD_ASCII_BLANK			0x20202020u	/* "    " */

/* INT 13h AH=41h */
#define EDD_VERSION_30			0x30u
#define EDD_SUPPORT_FIXED_DISK		0x0001u	/* AH=42h..44h, 47h, 48h */
#define EDD_SUPPORT_DEVICE_PARAMS	0x0004u	/* AH=48h returns the enhanced drive parameters */

/* INT 13h BIOS error codes */
#define INT13_OK			0x00u
#define INT13_ERR_INVALID_PARAM		0x01u
#define INT13_ERR_SECTOR_NOT_FOUND	0x04u
#define INT13_ERR_DMA_BOUNDARY		0x09u
#define INT13_ERR_CONTROLLER		0x20u
#define INT13_ERR_TIMEOUT		0x80u
#define INT13_ERR_UNDEFINED		0xbbu

/* Standard CHS translation geometry (LBA assist) */
#define BIOS_CHS_HEADS			255u
#define BIOS_CHS_SPT			63u
#define BIOS_CHS_SPC			(BIOS_CHS_HEADS * BIOS_CHS_SPT)	/* 16065 */
#define BIOS_CHS_MAX_CYLS		1024u
#define BIOS_EDD_MAX_CYLS		16383u

/* Information flags of INT 13h AH=48h (EDD 3.0) */
#define EDD_FLAG_DMA_BOUNDARY		0x0001u	/* DMA boundary errors handled transparently */
#define EDD_FLAG_CHS_VALID		0x0002u	/* cylinders, heads and sectors per track are valid */

/* BDA 0x0040 offsets */
#define BDA_EBDA_SEG			0x000eu
#define BDA_BASE_MEM_KB			0x0013u
#define BDA_TIMER_TICKS			0x006cu
#define BDA_HD_STATUS			0x0074u	/* 0x0041 is the diskette status */
#define BDA_HD_COUNT			0x0075u

/*
 * PM8011_INIT marks a function that runs only inside pm8011_rom_init(): the ROM gives
 * up .init.text and .init.rodata after POST (rom.ld), and the linker refuses calls
 * from runtime code. CS_STR() stores a ROM string literal, read via the CS segment;
 * only PM8011_INIT functions may use it.
 */
#ifdef PM8011_BIOS_HOST_TEST
#define PM8011_INIT
#define CS_STR(s) (s)
#else
#define PM8011_INIT			__attribute__((section(".init.text")))
#define CS_STR(s)							\
	({								\
		static const char __cs_s[]				\
			__attribute__((section(".init.rodata"), aligned(1))) = (s); \
		__cs_s;							\
	})
#endif

/* For large or cold functions: GCC would inline them into a caller with a big stack frame */
#define PM8011_NOINLINE			__attribute__((noinline))

/* -------------------------------------------------------------------------
 * Low-level hardware / BIOS primitives (head.S in ROM, mocked in host tests)
 * ------------------------------------------------------------------------- */

uint32_t pm8011_mmio_read32(uint32_t phys_addr);
void pm8011_mmio_write32(uint32_t phys_addr, uint32_t val);

/* PIT channel 0: the current count, and the status byte of the read-back command */
uint16_t bios_pit0_read(void);
uint8_t bios_pit0_status(void);

uint32_t bios_io_in32(uint16_t port);
void bios_io_out32(uint16_t port, uint32_t val);

int bios_pci_read32(uint16_t bdf, uint16_t reg, uint32_t *out);
int bios_pci_read16(uint16_t bdf, uint16_t reg, uint16_t *out);
int bios_pci_write16(uint16_t bdf, uint16_t reg, uint16_t val);

void bios_putc(char c);
void bios_puts_cs(const char *cs_str);

void bios_copy_from_far(void *dst, uint16_t src_seg, uint16_t src_off,
			uint16_t len);
void bios_copy_to_far(uint16_t dst_seg, uint16_t dst_off, const void *src,
		      uint16_t len);
/* Moves kb (>= 1) KiB between segments that are multiples of 1 KiB; they may overlap */
void bios_move_seg_kb(uint16_t dst_seg, uint16_t src_seg, uint8_t kb);
uint8_t bios_far_read8(uint16_t seg, uint16_t off);

uint8_t bios_bda_read8(uint16_t off);
void bios_bda_write8(uint16_t off, uint8_t val);
uint16_t bios_bda_read16(uint16_t off);
void bios_bda_write16(uint16_t off, uint16_t val);
uint32_t bios_bda_ticks32(void);

void bios_ivt_read(uint8_t vec, uint16_t *off, uint16_t *seg);
void bios_ivt_write(uint8_t vec, uint16_t off, uint16_t seg);

/* What the BIOS itself reports: INT 12h, and INT 15h AH=C1h (0 when it is not supported) */
uint16_t bios_int12_mem_kb(void);
uint16_t bios_int15_ebda_seg(void);

void bios_scratch_write16(uint16_t off, uint16_t val);
void bios_scratch_write8(uint16_t off, uint8_t val);

uint16_t bios_get_cs(void);
uint16_t bios_get_int12_isr_off(void);
uint16_t bios_get_int13_isr_off(void);
uint16_t bios_get_int15_isr_off(void);
uint16_t bios_get_state_seg(void);
void bios_set_state_seg(uint16_t seg);

uint8_t bios_run_on_state_stack(uint16_t state_seg, uint16_t bdf,
				uint32_t bar0, uint32_t ctmem,
				uint16_t bar4, uint8_t has_bar4);

/* -------------------------------------------------------------------------
 * Freestanding utilities (pm8011_hw.c)
 * ------------------------------------------------------------------------- */

void rom_memzero(void *dst, size_t len);
void rom_memcpy(void *dst, const void *src, size_t len);
void rom_print_u32(uint32_t val);
void rom_puts_ds(const char *s);

/* -------------------------------------------------------------------------
 * Controller / HW engine (pm8011_hw.c)
 * ------------------------------------------------------------------------- */

uint32_t pm8011_reg_read32(const struct pm8011_bios_state *st, uint16_t off);
void pm8011_reg_write32(const struct pm8011_bios_state *st, uint16_t off, uint32_t val);
uint32_t pm8011_cfg_read32(const struct pm8011_bios_state *st, uint16_t off);
void pm8011_cfg_write32(const struct pm8011_bios_state *st, uint16_t off, uint32_t val);

int pm8011_submit_sync(struct pm8011_bios_state *st,
		       const struct pm8011_bios_sqe *sqe,
		       struct pm8011_bios_cqe *out_cqe,
		       uint16_t timeout_ms);

/*
 * Turns on bus mastering and the decoders that the driver uses, unless the
 * controller is faulted. A failure is not reported here: the next command to the
 * controller times out instead.
 */
void pm8011_enable_pci_command(const struct pm8011_bios_state *st);

void pm8011_delay_ms(uint16_t ms);
uint8_t pm8011_rom_init(uint16_t bdf);
uint8_t pm8011_init_controller(struct pm8011_bios_state *st, uint16_t bdf,
			       uint32_t bar0, uint32_t ctmem,
			       uint16_t bar4, uint8_t has_bar4);
/*
 * Resets a faulted controller, starts its queues again and finds the disks anew. On
 * success st->faulted is 0, and a disk that is gone has lost PM8011_BIOS_DISK_PRESENT.
 * On failure (false) the controller stays faulted, without bus mastering, and the
 * disks keep their state, so a later call may try again. May take over 30 seconds.
 */
bool pm8011_recover_controller(struct pm8011_bios_state *st);
void pm8011_rom_bcv(struct pm8011_bios_state *st);

/* -------------------------------------------------------------------------
 * Disk discovery & I/O (disk.c)
 * ------------------------------------------------------------------------- */

struct pm8011_scsi_sense {
	uint8_t valid;
	uint8_t key;
	uint8_t asc;
	uint8_t ascq;
};

bool pm8011_parse_scsi_sense(const uint8_t *sense, uint16_t len,
			     struct pm8011_scsi_sense *out);

/* Returns whether a sector 0 has the MBR signature and boot code, unlike a GPT protective MBR */
bool pm8011_mbr_is_bootable(const uint8_t sector[512]);

bool pm8011_parse_ata_identify(const uint8_t id[512], struct pm8011_bios_disk *disk);
/*
 * 64-bit fingerprint of the serial number, model and size in IDENTIFY DEVICE data, or
 * 0 for a blank serial number: such a disk cannot be told from another one.
 */
uint64_t pm8011_sata_identity(const uint8_t id[512]);
bool pm8011_parse_scsi_inquiry(const uint8_t inq[36], struct pm8011_bios_disk *disk);
bool pm8011_parse_scsi_rc10(const uint8_t buf[8], uint32_t *last_lba, uint32_t *block_len);
bool pm8011_parse_scsi_rc16(const uint8_t buf[32], uint64_t *last_lba, uint32_t *block_len);

void pm8011_build_ata_rw_fis(uint8_t fis[20], bool is_write, bool lba48,
			     uint64_t lba, uint16_t count);
void pm8011_build_scsi_rw_cdb(uint8_t cdb[16], uint8_t *cdb_len,
			      bool is_write, uint64_t lba, uint16_t count);

uint8_t pm8011_scan_disks(struct pm8011_bios_state *st, bool did_reset);
/*
 * After a controller reset: waits for the disks, gives those of st->disks[] that are back
 * their new handles and marks the others as not present. Returns false, with every
 * disk still in its old state, when the controller does not tell which disks it has.
 */
bool pm8011_rematch_disks(struct pm8011_bios_state *st);
uint8_t pm8011_disk_rw_bounce(struct pm8011_bios_state *st,
			      const struct pm8011_bios_disk *disk,
			      bool is_write, uint64_t lba, uint16_t count);

/* -------------------------------------------------------------------------
 * INT 13h dispatcher (int13.c)
 * ------------------------------------------------------------------------- */

bool pm8011_chs_to_lba(uint16_t cyl, uint8_t head, uint8_t sec, uint64_t *out_lba);
void int13_dispatch(struct pm8011_bios_state *st, struct bios_regs *r);

#endif /* PM8011_BIOS_H */
