/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The inside of the driver: pm8011_main.c owns the controller, its queues and slots; pm8011_scsi.c owns the PHYs and
 * the SCSI host; pm8011_cdev.c owns the character device.
 *
 * The locks are taken in the order: the one of the character device, admin_lock, rescan_lock, stop_lock.
 */
#ifndef PM8011_HBA_H
#define PM8011_HBA_H

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "pm8011_proto.h"
#include "pm8011_satl.h"

struct Scsi_Host;
struct dma_pool;
struct pm8011_cdev;
struct pm8011_hba;
struct scsi_cmnd;

/* Valid ITCT handle range assigned by firmware (8..255). */
#define PM8011_MIN_HANDLE		PM8011_MAX_PHYS
#define PM8011_MAX_HANDLE		255

/* Coherent DMA buffer size for PM8011_OP_TARGET_LIST (16 + 248 * 32 = 7952 B). */
#define PM8011_TARGET_LIST_BUF_SIZE	8192

/* The slots of a queue that the SCSI host leaves for commands with a waiting caller, the error handling among them */
#define PM8011_SYNC_SLOTS		8

/* pm8011_cmd_slot.tag of a free slot: no slot has the number 0xffff */
#define PM8011_TAG_NONE			0xffffffffu

/* What the controller reads and writes for a command of a disk besides the data */
struct pm8011_slot_dma {
	struct pm8011_sgl_entry sgl[PM8011_MAX_SGL_ENTRIES];
	u8 aux[PM8011_MAX_SENSE_SIZE];	/* the D2H FIS or the sense data */
	u8 dsm[PM8011_SATL_DSM_SIZE] __aligned(64);	/* the data of DATA SET MANAGEMENT */
};

enum pm8011_slot_state {
	PM8011_SLOT_IDLE,		/* free, or taken and not in the ring yet */
	PM8011_SLOT_INFLIGHT,
	PM8011_SLOT_DONE,
	PM8011_SLOT_ABANDONED,		/* in flight, but the caller has stopped waiting: nobody uses the result */
};

/*
 * A command. The slot belongs to who has taken it with pm8011_slot_get(). While it is in flight, it belongs to the
 * lock of the queue, and then to the waiting caller, to the AEN worker, or to the completion of @scmd. The slot of an
 * abandoned command is freed by its late completion or by the end of all commands, never by the caller.
 */
struct pm8011_cmd_slot {
	u32 tag;			/* PM8011_TAG_NONE while the slot is free */
	enum pm8011_slot_state state;	/* written under the lock of the queue */
	bool is_aen;			/* asynchronous event request: completed on hba->aen_work */
	int error;			/* the command has ended without the controller, @cqe is not valid */
	struct pm8011_cqe cqe;
	struct scsi_cmnd *scmd;		/* NULL: a caller waits for @completion (or @is_aen is set) */
	struct completion completion;
	struct list_head done_node;
	struct pm8011_slot_dma *dma;
	dma_addr_t dma_addr;
};

enum pm8011_queue_state {
	PM8011_QUEUE_LIVE,
	PM8011_QUEUE_RESETTING,		/* accepts commands again soon */
	PM8011_QUEUE_DEAD,		/* accepts no commands any more */
};

struct pm8011_queue {
	struct pm8011_hba *hba;
	spinlock_t lock;		/* the rings, the states of the slots and @state */
	struct pm8011_sqe *sq;
	struct pm8011_cqe *cq;
	dma_addr_t sq_dma;
	dma_addr_t cq_dma;
	enum pm8011_queue_state state;
	u16 id;
	u16 depth;
	u16 sq_tail;
	u16 sq_head;
	u16 cq_head;
	u16 phase;
	atomic_t sequence;
	char irq_name[40];		/* the interrupt in /proc/interrupts */
	/*
	 * One slot less than the ring has entries. A slot is busy until its completion is read, so neither ring can
	 * overflow, although the firmware does not know how far the host has read.
	 */
	u16 num_slots;
	struct pm8011_cmd_slot *slots;
	DECLARE_BITMAP(busy, PM8011_MAX_QUEUE_DEPTH);	/* changed by atomic operations, without the lock */
};

enum pm8011_target_kind {
	PM8011_TARGET_NONE,
	PM8011_TARGET_SATA,
	PM8011_TARGET_SAS,
};

/*
 * The bits of pm8011_target_state.ata_busy: the tags of NCQ, a command that is not queued, a SCSI command that waits
 * for the queued ones to end, and the number of callers in pm8011_wait_claim_unqueued(). While somebody waits, no new
 * queued command starts, or a busy disk would never get to the one that is not queued.
 */
#define PM8011_ATA_TAGS_MASK		0xffffffffULL
#define PM8011_ATA_DRAIN_SHIFT		32
#define PM8011_ATA_DRAIN_MASK		(0xffffULL << PM8011_ATA_DRAIN_SHIFT)
#define PM8011_ATA_DRAIN_INC		(1ULL << PM8011_ATA_DRAIN_SHIFT)
#define PM8011_ATA_WANT_UNQUEUED	BIT_ULL(62)
#define PM8011_ATA_UNQUEUED		BIT_ULL(63)

/*
 * A SCSI target (direct-attach on scsi_id 0..7, or behind a SAS expander on scsi_id 8..247).
 *
 * @kind is read without a lock by queuecommand(), so it is written last with smp_store_release(). Other fields
 * change only while @kind is PM8011_TARGET_NONE, except @handle, @probing_handle, @return_deadline, @ident.write_cache,
 * topology metadata and atomics.
 *
 * A reset takes @handle away, and the disk gets another one when it is found again. Until then its commands have to wait
 * and not to fail: while @resetting is not 0, or before @return_deadline.
 */
struct pm8011_target_state {
	bool in_use;
	bool behind_expander;
	u8 port_id;
	u8 parent_phy_mask;
	u8 expander_phy_id;
	u8 link_rate;
	u8 flags;
	u8 probe_retries;		/* consecutive probes of a new disk with a transient error */
	/* How often SCSI has refused the disk with @refused_handle in a row; pm8011_remove_target() keeps both. */
	u8 add_failures;
	u16 refused_handle;
	enum pm8011_target_kind kind;
	u16 handle;			/* ITCT handle (8..255), or 0 when reset/removed */
	/*
	 * The handle IDENTIFY DEVICE goes to now, or 0: @handle may not have it yet, see pm8011_target_phy() and
	 * pm8011_find_target_for_reset().
	 */
	u16 probing_handle;
	u16 parent_handle;
	u64 sas_addr;
	u64 parent_sas_addr;
	struct pm8011_ata_ident ident;	/* SATA/STP (direct or behind expander) */
	atomic64_t ata_busy;		/* a SATA disk takes either queued commands or a single other one */
	unsigned long want_unqueued_at;	/* jiffies when PM8011_ATA_WANT_UNQUEUED was set, to avoid stale lock */
	atomic_t inflight;		/* SCSI commands the controller has */
	atomic_t resetting;		/* resets waiting for the disk to come back: rescan leaves the target alone */
	atomic_t resets;		/* resets that have ended: a snapshot from before one is out of date */
	unsigned long return_deadline;	/* jiffies until which link_work may bring the disk back after a reset, or 0 */
};

/* The values are those of enum pm8011_uapi_state. */
enum pm8011_state {
	PM8011_STATE_LIVE	= 0,	/* the queues work */
	/* The queues and the DMA are stopped; pm8011_reset_controller() may start them again. */
	PM8011_STATE_FAULTED	= 1,
	/* The controller has never started: no queues, only the registers, the table and the log. */
	PM8011_STATE_DEGRADED	= 2,
	PM8011_STATE_REMOVED	= 3,	/* stopped for good */
};

/* What a copy of the log is of */
struct pm8011_log_snapshot {
	u32 flags;
	u32 capacity;
	u32 write_pos;
	bool overwritten;		/* the firmware has printed during the copy */
};

struct pm8011_hba {
	struct pci_dev *pdev;
	void __iomem *regs;
	void __iomem *cfg;
	void __iomem *log;		/* the log ring; NULL when BAR0 has no place for it */
	u32 log_size;			/* with the header */
	int id;				/* the number in the names of the device and of the interrupts */
	u32 dma_mask_bits;
	struct pm8011_cfg_table table;	/* what the firmware offered at probe; LOAD_WCS changes the capabilities */
	atomic64_t capabilities;	/* host-endian snapshot of table.capabilities, updated atomically on LOAD_WCS */
	u32 wcs_crc32;			/* what LOAD_WCS has answered; 0 when the driver has loaded no microcode */
	struct pm8011_queue_desc *queue_descs;
	dma_addr_t queue_descs_dma;
	struct dma_pool *slot_pool;
	struct pm8011_queue *queues;
	unsigned int num_queues;
	u16 depth;
	struct mutex stop_lock;		/* serializes a stop and a reset of the controller */
	enum pm8011_state state;	/* written under @stop_lock */
	atomic_t missed_irqs;		/* completions found by a timeout and not by an interrupt */
	struct mutex admin_lock;	/* serializes the commands of the administrator */
	struct pm8011_cdev *cdev;	/* pm8011_cdev.c */

	/* Asynchronous Event Notification (protocol v1.2+, CAP_AEN) */
	struct mutex aen_lock;		/* serializes arming and handling @aen_slot */
	struct pm8011_cmd_slot *aen_slot;
	struct delayed_work aen_work;	/* at once for a completion, later for another try to arm */
	atomic_t aen_events;		/* completed AEN notifications */

	/* pm8011_scsi.c; NULL and zeros when the firmware has no SAS */
	struct Scsi_Host *shost;
	bool scsi_ready;		/* the fields below are valid; read by pm8011_disks_ready() */
	bool discovery_in_progress;	/* last TARGET_LIST reported expander discovery in progress */
	bool probes_pending;		/* a disk waits for another probe, or is not back after a reset yet */
	struct mutex rescan_lock;	/* taken before SCSI commands: never by the error handling */
	struct mutex phy_info_lock;	/* @phy_info */
	struct pm8011_phy_info_table *phy_info;
	dma_addr_t phy_info_dma;
	struct mutex target_list_lock;	/* @target_list_buf */
	void *target_list_buf;
	dma_addr_t target_list_dma;
	struct pm8011_target_state *targets;	/* PM8011_MAX_TARGETS entries */
	struct delayed_work link_work;	/* looks for disks until @link_deadline */
	unsigned long link_deadline;
};

/* Whether the firmware has one of the capabilities */
static inline bool pm8011_has_cap(const struct pm8011_hba *hba, u64 caps)
{
	return (u64)atomic64_read(&hba->capabilities) & caps;
}

static inline bool pm8011_has_disks(const struct pm8011_hba *hba)
{
	return pm8011_has_cap(hba, PM8011_CAP_SAS_STP | PM8011_CAP_SAS_SSP);
}

static inline bool pm8011_has_expander(const struct pm8011_hba *hba)
{
	return pm8011_has_cap(hba, PM8011_CAP_EXPANDER);
}

static inline bool pm8011_is_live(const struct pm8011_hba *hba)
{
	return READ_ONCE(hba->state) == PM8011_STATE_LIVE;
}

/* Whether the PHYs can be asked: the queues work, and the SCSI host is registered */
static inline bool pm8011_disks_ready(const struct pm8011_hba *hba)
{
	/* Pairs with the end of pm8011_scsi_init(). */
	return smp_load_acquire(&hba->scsi_ready) && pm8011_is_live(hba);
}

/* pm8011_main.c */

/* The register with the state of the firmware */
u32 pm8011_read_state(struct pm8011_hba *hba);

/*
 * Copies the newest text of the log to @text, the oldest byte first. Only reads the card, in any state. May sleep.
 *
 * Returns the length of the text, -ENODATA when there is no ring.
 */
ssize_t pm8011_read_log(struct pm8011_hba *hba, u8 *text, size_t text_len, struct pm8011_log_snapshot *snapshot);

/* Takes a free slot and gives it a tag; NULL when there is none. Any context. */
struct pm8011_cmd_slot *pm8011_slot_get(struct pm8011_queue *q);

/* Frees a slot that is not in flight. Any context. */
void pm8011_slot_put(struct pm8011_queue *q, struct pm8011_cmd_slot *slot);

/* Whether the slot still belongs to the command with the tag. It does until the command is completed to SCSI. */
bool pm8011_slot_holds(const struct pm8011_cmd_slot *slot, u32 tag);

/**
 * pm8011_slot_issue() - hands a command to the controller
 * @q: the queue
 * @slot: a slot from pm8011_slot_get(); after success it may be complete, and another command may have it
 * @sqe: the command; the function fills in the tag
 *
 * Any context.
 *
 * Return: 0; -EAGAIN during a reset of the controller, -ENODEV after its stop, -EBUSY when the ring is full. After an
 * error the slot still belongs to the caller.
 */
int pm8011_slot_issue(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, const struct pm8011_sqe *sqe);

/*
 * pm8011_slot_issue() for a command of a SCSI target, whose handle is in the target_id of @sqe. Also returns -ENOLINK
 * when the target has lost this handle or is being reset; the check and the issue are one step for
 * pm8011_sync_queues(). The caller has counted the command in target->inflight already.
 */
int pm8011_slot_issue_target(struct pm8011_queue *q, struct pm8011_cmd_slot *slot, const struct pm8011_sqe *sqe,
			     const struct pm8011_target_state *target);

/*
 * After a target has lost its handle: every command with the old one is in the ring and in target->inflight when this
 * returns, and pm8011_slot_issue_target() refuses the later ones. Any context.
 */
void pm8011_sync_queues(struct pm8011_hba *hba);

/*
 * Reads the ring for a command whose interrupt may be lost. Returns whether the controller has completed the command
 * with the tag; its completion to SCSI may still be under way on another CPU. Any context, no locks.
 */
bool pm8011_poll_completion(struct pm8011_queue *q, const struct pm8011_cmd_slot *slot, u32 tag);

/**
 * pm8011_exec_cqe() - runs a command, waits for it and leaves its status to the caller
 * @q: the queue
 * @sqe: the command, without a tag
 * @cqe: the completion; zeros after an error
 *
 * May sleep. Whatever the result, the controller does not use the buffers of the command after the return.
 *
 * Return: 0 when the controller has completed the command, even with a failure in the status of @cqe; a negative error
 * when it has not.
 */
int pm8011_exec_cqe(struct pm8011_queue *q, const struct pm8011_sqe *sqe, struct pm8011_cqe *cqe);

/*
 * pm8011_exec_cqe() for STP_EXEC, SSP_EXEC and SMP_EXEC with another limit of time than that of a disk that spins up.
 * After @timeout_ms the target is reset, and the command usually ends with PM8011_SC_ABORTED in @cqe.
 */
int pm8011_exec_disk_cqe(struct pm8011_queue *q, const struct pm8011_sqe *sqe, unsigned int timeout_ms,
			 struct pm8011_cqe *cqe);

/**
 * pm8011_exec() - runs a command and waits for its success
 * @q: the queue
 * @sqe: the command, without a tag
 * @cqe: the completion, as pm8011_exec_cqe() leaves it
 *
 * May sleep. Whatever the result, the controller does not use the buffers of the command after the return. The failure
 * is reported here, not by the callers.
 *
 * Return: 0 or a negative error, that of the status among them.
 */
int pm8011_exec(struct pm8011_queue *q, const struct pm8011_sqe *sqe, struct pm8011_cqe *cqe);

/* Turns the status of a completed command into 0 or a negative error, and reports a failure. */
int pm8011_check_cqe(struct pm8011_queue *q, u16 opcode, const struct pm8011_cqe *cqe);

/* Runs an action of enum pm8011_phy_action. After a reset no command of the PHY is in flight. May sleep. */
int pm8011_phy_control(struct pm8011_hba *hba, u16 phy_id, u8 action);

/* The same with the rates to allow; the status is left to the caller, as pm8011_exec_cqe() does. */
int pm8011_phy_control_cqe(struct pm8011_hba *hba, u16 phy_id, u8 action, u8 rate_mask, struct pm8011_cqe *cqe);

/*
 * Reads PM8011_OP_TARGET_LIST into @buf (@len in 16..8192 bytes) using an 8192 B coherent DMA buffer.
 * Leaves the completion status to the caller; on PM8011_SC_OK sets *@written (when non-NULL) to bytes copied.
 * May sleep.
 */
int pm8011_cmd_target_list(struct pm8011_hba *hba, void *buf, size_t len, struct pm8011_cqe *cqe, u32 *written);

/*
 * Issues PM8011_OP_TARGET_RESET for ITCT @handle with @action (enum pm8011_target_reset_action).
 * Leaves the completion status to the caller. May sleep.
 */
int pm8011_cmd_target_reset(struct pm8011_hba *hba, u16 handle, u8 action, struct pm8011_cqe *cqe);

/*
 * Sends @len bytes to the controller and back. When the status of @cqe is a success, checks every byte and the CRC-32
 * the controller has counted from @seed, the CRC-32 of the data before; returns -EIO for a difference. May sleep.
 */
int pm8011_cmd_echo_dma(struct pm8011_queue *q, size_t len, u32 seed, struct pm8011_cqe *cqe);

/*
 * Runs LOAD_WCS with PM8011_WCS_SIZE bytes. When the status of @cqe is a success, takes over the new capabilities and
 * restarts the queues for the disks. May sleep.
 */
int pm8011_cmd_load_wcs(struct pm8011_hba *hba, const u8 *microcode, struct pm8011_cqe *cqe);

/* Registers the SCSI host and waits for the links in the background; reports a failure. May sleep. */
int pm8011_start_disks(struct pm8011_hba *hba);

/* Arms a pending OP_ASYNC_EVENT on queue 0 when the firmware supports CAP_AEN. May sleep. */
void pm8011_aen_arm(struct pm8011_hba *hba);

/**
 * pm8011_reset_controller() - ends every command with -ECANCELED and starts the queues again
 * @hba: the controller, LIVE or FAULTED
 *
 * May sleep. After a failure the controller is FAULTED, and another reset may be tried. After success the commands of the
 * disks wait until pm8011_link_work() finds the disks again or their time is over.
 */
int pm8011_reset_controller(struct pm8011_hba *hba);

/**
 * pm8011_emergency_switch() - makes the firmware start from another bank without the queues
 * @hba: the controller in any state but REMOVED
 * @bank: 1 or 2; the firmware checks it
 * @last_error: 0 or a value of enum pm8011_emergency_switch_error
 * @fw_state: the register of the state after the switch
 *
 * May sleep. The controller must have no disks. Afterwards its queues do not work, whatever the result.
 *
 * Return: 0 when the firmware has answered, even with a failure in @last_error; otherwise a negative error.
 */
int pm8011_emergency_switch(struct pm8011_hba *hba, u8 bank, u32 *last_error, u32 *fw_state);

/* pm8011_cdev.c */

/* Allocates the device and takes its number, hba->id. May sleep. */
int pm8011_cdev_alloc(struct pm8011_hba *hba);

/* Registers /dev/pm8011_hba<N>, whose commands may come at once: the last step of the probe. May sleep. */
int pm8011_cdev_register(struct pm8011_hba *hba);

/*
 * Takes the device away and waits for its command in flight; a file that is still open gets -ENODEV from then on. Does
 * nothing without a device. Before the queues are freed. May sleep.
 */
void pm8011_cdev_remove(struct pm8011_hba *hba);

/* Frees what the module keeps for all devices, when none is left. */
void pm8011_cdev_exit(void);

/* pm8011_scsi.c */

/* The SCSI target with the ITCT handle, or -1. A disk that is still being attached is no target. Any context. */
int pm8011_find_target_by_handle(const struct pm8011_hba *hba, u16 handle);

/*
 * The SCSI target that loses its commands in a reset of the ITCT handle, or -1: also one whose disk is asked with
 * IDENTIFY DEVICE and has not given the target its handle yet. Any context.
 */
int pm8011_find_target_for_reset(const struct pm8011_hba *hba, u16 handle);

/* Finds the disks and registers the SCSI host. May sleep. */
int pm8011_scsi_init(struct pm8011_hba *hba);

/* The function of pm8011_hba.link_work */
void pm8011_link_work(struct work_struct *work);

/* Follows the links for some time in the background. Does nothing without a SCSI host. Any process context. */
void pm8011_scsi_await_links(struct pm8011_hba *hba);

/* Refreshes links immediately via link_work and keeps polling until the deadline. Any process context. */
void pm8011_scsi_await_links_now(struct pm8011_hba *hba);

/* Whether SCSI has any device of the controller. May sleep. */
bool pm8011_scsi_has_devices(struct pm8011_hba *hba);

/*
 * pm8011_phy_control_cqe() for the administrator: waits for the disk after a reset and lets SCSI know what has changed.
 * May sleep.
 */
int pm8011_scsi_phy_control(struct pm8011_hba *hba, u16 phy_id, u8 action, u8 rate_mask, struct pm8011_cqe *cqe);

/*
 * pm8011_cmd_target_reset() for the administrator: synchronizes with rescan, waits for the target after reset and
 * rescans if needed. May sleep.
 */
int pm8011_scsi_target_reset(struct pm8011_hba *hba, u16 handle, u8 action, struct pm8011_cqe *cqe);

/*
 * Asks the disk on a direct PHY (0..7) or ITCT handle (8..255) who it is: IDENTIFY DEVICE for PM8011_PHY_PROTO_SATA,
 * INQUIRY for PM8011_PHY_PROTO_SAS_SSP. @data has PM8011_ATA_IDENT_SIZE bytes and gets @resp_len of them; after an
 * error of a SAS disk they are its sense data. The status is left to the caller. May sleep.
 */
int pm8011_scsi_probe_disk(struct pm8011_hba *hba, u16 target_arg, enum pm8011_phy_protocol protocol, u8 *data,
			   u32 *resp_len, struct pm8011_cqe *cqe);

/* Takes the disks away; the queues must still work, so that the caches of the disks are flushed. May sleep. */
void pm8011_scsi_remove(struct pm8011_hba *hba);

/*
 * Completes the command of a slot in the state PM8011_SLOT_DONE and returns its target; the caller frees the slot and
 * then decrements target->inflight. Any context, no locks.
 */
struct pm8011_target_state *pm8011_scsi_complete(struct pm8011_hba *hba, struct pm8011_cmd_slot *slot);

/* Compares the disks with what the controller reports now, removes lost ones and adds new ones. May sleep. */
int pm8011_scsi_rescan(struct pm8011_hba *hba);

/*
 * Synchronizes a reset issued outside pm8011_scsi.c with rescan. In between, and with @is_returning for some time after,
 * the commands of the target wait for its new handle; the caller then calls pm8011_scsi_await_links(). Any context.
 */
void pm8011_scsi_reset_begin(struct pm8011_hba *hba, u16 target_id);
/* The same for every target, before a reset of the controller; pm8011_scsi_reset_end() follows for each of them. */
void pm8011_scsi_reset_begin_all(struct pm8011_hba *hba);
void pm8011_scsi_reset_end(struct pm8011_hba *hba, u16 target_id, bool is_returning);

/* Prints the table of the PHYs to a page of sysfs. May sleep. */
ssize_t pm8011_scsi_show_phys(struct pm8011_hba *hba, char *buf);

/* Prints the table of known targets to a page of sysfs. May sleep. */
ssize_t pm8011_scsi_show_targets(struct pm8011_hba *hba, char *buf);

#endif /* PM8011_HBA_H */
