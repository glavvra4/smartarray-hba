//! Hardware-abstracted PM8011-HBA v1 controller engine.
//!
//! All BAR0 register accesses and DMA buffer accesses go through [`MmioReader`] and [`ControllerBus`], keeping the
//! firmware handshake, ring management, command execution, and soft reset completely testable on the host without UEFI
//! firmware or physical hardware.

use core::fmt;
use core::sync::atomic::{Ordering, fence};

use pm8011_proto::cfg::{CFG_HOST_OFFSET, Capabilities, CfgTable, HOST_PAGE_SIZE, Notification, QueueDesc, SIGNATURE};
use pm8011_proto::queue::{CqCursor, Cqe, QueueDepth, RingState, Sqe, StatusCode};
use pm8011_proto::regs::{
    CFG_TABLE_ALIGN, CTCFG_BAR0, CTCFG_MASK, CTCFG_OFFSET, CTMEM_OFFSET, DB_CFG_COMMIT, DB_SOFT_RESET, DoorbellWord,
    FwState, INBOUND_DOORBELL, INBOUND_POST_Q, INTR_MASK, OUTBOUND_INTR_MASK, REGS_SIZE, SCRATCHPAD,
};
use pm8011_proto::{MIN_MAX_TRANSFER, MIN_QUEUE_DEPTH, PROTO_MAJOR, PROTO_MINOR};

/// Default BAR0 window size of the PM8011 (2 MiB).
pub const DEFAULT_BAR0_SIZE: u32 = 0x0020_0000;
/// Single polled queue depth (`MIN_QUEUE_DEPTH = 16`).
pub const QUEUE_DEPTH: u16 = MIN_QUEUE_DEPTH;

/// Total size of the contiguous 4 KiB-aligned common DMA buffer (72 KiB = 18 pages).
pub const DMA_REGION_SIZE: usize = 72 * 1024;
/// Number of 4 KiB UEFI pages required for the common DMA buffer.
pub const DMA_REGION_PAGES: usize = DMA_REGION_SIZE / 4096;

/// Byte offset of the 16-entry Submission Queue ring (`16 * 64 = 1024 B`, 64 B aligned).
pub const SQ_OFFSET: usize = 0x0000;
/// Byte offset of the 16-entry Completion Queue ring (`16 * 16 = 256 B`, 64 B aligned).
pub const CQ_OFFSET: usize = 0x0400;
/// Byte offset of the `QueueDesc` array (`1 * 32 = 32 B`, 64 B aligned).
pub const QUEUE_DESC_OFFSET: usize = 0x0500;
/// Byte offset of the reserved 16-entry SGL table (`16 * 16 = 256 B`, 64 B aligned).
pub const SGL_OFFSET: usize = 0x0600;
/// Byte offset of the auxiliary response buffer (`256 B`, 64 B aligned) for D2H FIS or SSP sense data.
pub const AUX_OFFSET: usize = 0x0700;
/// Size of the auxiliary response buffer in bytes.
pub const AUX_SIZE: usize = 256;
/// Byte offset of the 64 KiB bounce data buffer (4 KiB aligned).
pub const BOUNCE_OFFSET: usize = 0x1000;
/// Size of the bounce data buffer in bytes (64 KiB).
pub const BOUNCE_SIZE: usize = 64 * 1024;

/// Maximum time to wait for firmware to leave [`FwState::Booting`] during `Start()`.
pub const BOOT_WAIT_MS: u32 = 15_000;
/// Maximum time to wait for a doorbell bit (`DB_CFG_COMMIT` or `DB_SOFT_RESET`) to clear.
pub const DOORBELL_TIMEOUT_MS: u32 = 5_000;
/// Default firmware command timeout configured in `CfgTable::cmd_timeout_ms` (strictly below host `CMD_TIMEOUT_MS`).
pub const DEFAULT_CMD_TIMEOUT_MS: u32 = 10_000;

/// End of the bus addresses the PM8011 can master; its internal windows start here.
const DMA_LIMIT_40BIT: u64 = 1 << 40;
const DMA_LIMIT_32BIT: u64 = 1 << 32;

const POLL_BOOT_STEP_US: u64 = 10_000;
const POLL_DOORBELL_STEP_US: u64 = 1_000;
const POLL_CQ_STEP_US: u64 = 50;

/// Errors returned by [`probe_firmware_readonly`] and [`Pm8011Controller`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControllerError {
    /// Underlying PCI MMIO access failed.
    MmioFailure,
    /// `SCRATCHPAD` holds a non-PM8011-HBA value (such as stock HPE `0xffff_0000`).
    ForeignFirmware(u32),
    /// Firmware reported a boot or POST fault in `SCRATCHPAD`.
    BootFault(u32),
    /// `CTCFG_OFFSET` or `CTMEM_OFFSET` points outside BAR0 or is misaligned.
    InvalidCfgLocation,
    /// `CfgTable::signature` is not `PM8011H\0`.
    BadSignature,
    /// `CfgTable::proto_major` is not supported by this driver.
    UnsupportedProtocol(u16),
    /// Firmware limits (`max_queues`, `max_queue_depth`, `max_transfer_bytes`) are below protocol minimums.
    UnsupportedLimits,
    /// Host DMA buffer is missing, misaligned, or too small.
    InvalidDmaBuffer,
    /// Host DMA buffer ends above the addresses the controller can reach: 40 bits with `DMA_64BIT`, 32 bits without.
    DmaOutOfRange,
    /// Firmware rejected `DB_CFG_COMMIT` with `CfgTable::last_error`.
    ConfigRejected(u32),
    /// Firmware failed to enter the expected state after soft reset.
    ResetFailed(u32),
    /// Submission queue has no free slot.
    QueueFull,
    /// Data or aux buffer exceeds the bounce/aux buffer or controller `max_transfer_bytes`.
    TransferTooLarge,
    /// Operation timed out waiting for firmware response.
    Timeout,
    /// Controller was faulted by a host command timeout or a protocol violation.
    Faulted,
    /// Completion tag, `sq_head`, or status word violated the protocol.
    ProtocolViolation,
}

impl fmt::Display for ControllerError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MmioFailure => f.write_str("PCI BAR0 MMIO access failed"),
            Self::ForeignFirmware(raw) => write!(f, "foreign firmware scratchpad value {raw:#010x}"),
            Self::BootFault(raw) => write!(f, "firmware boot fault {raw:#010x}"),
            Self::InvalidCfgLocation => f.write_str("invalid CfgTable BAR0 location"),
            Self::BadSignature => f.write_str("CfgTable signature is not PM8011H"),
            Self::UnsupportedProtocol(major) => write!(f, "unsupported protocol major version {major}"),
            Self::UnsupportedLimits => f.write_str("firmware queue or transfer limits are too small"),
            Self::InvalidDmaBuffer => f.write_str("DMA buffer does not satisfy alignment or size constraints"),
            Self::DmaOutOfRange => f.write_str("DMA buffer is above the controller address limit"),
            Self::ConfigRejected(err) => write!(f, "firmware rejected host configuration (error {err})"),
            Self::ResetFailed(raw) => write!(f, "firmware did not reach Ready after soft reset ({raw:#010x})"),
            Self::QueueFull => f.write_str("submission queue is full"),
            Self::TransferTooLarge => f.write_str("transfer exceeds bounce buffer or controller limit"),
            Self::Timeout => f.write_str("timed out waiting for firmware"),
            Self::Faulted => f.write_str("controller is faulted after a timeout or protocol violation"),
            Self::ProtocolViolation => f.write_str("invalid completion entry from firmware"),
        }
    }
}

impl core::error::Error for ControllerError {}

/// Read-only BAR0 MMIO interface used to identify PM8011-HBA firmware without modifying hardware state.
pub trait MmioReader {
    /// Reads an aligned 32-bit word from BAR0 at byte `offset`.
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError::MmioFailure`] if the PCI read fails.
    fn read_reg32(&mut self, offset: u32) -> Result<u32, ControllerError>;

    /// Returns the size of BAR0 in bytes.
    fn bar0_size(&self) -> u32 {
        DEFAULT_BAR0_SIZE
    }

    /// Stalls execution for `us` microseconds.
    fn stall_us(&mut self, us: u64);

    /// Reads an aligned byte range from BAR0 using 32-bit word reads.
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError::MmioFailure`] on misaligned arguments or PCI read failure.
    fn read_cfg_bytes(&mut self, base_offset: u32, out: &mut [u8]) -> Result<(), ControllerError> {
        if !base_offset.is_multiple_of(4) || !out.len().is_multiple_of(4) {
            return Err(ControllerError::MmioFailure);
        }
        for (idx, chunk) in out.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            let word_offset = base_offset.checked_add((idx * 4) as u32).ok_or(ControllerError::MmioFailure)?;
            let word = self.read_reg32(word_offset)?;
            *chunk = word.to_le_bytes();
        }
        Ok(())
    }
}

/// Full BAR0 MMIO and common-buffer DMA interface for [`Pm8011Controller`].
pub trait ControllerBus: MmioReader {
    /// Writes an aligned 32-bit word to BAR0 at byte `offset`.
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError::MmioFailure`] if the PCI write fails.
    fn write_reg32(&mut self, offset: u32, value: u32) -> Result<(), ControllerError>;

    /// Returns the device-visible physical/DMA base address of the common DMA region.
    fn dma_base_phys(&self) -> u64;

    /// Returns a shared slice over the common DMA region.
    fn dma_slice(&self) -> &[u8];

    /// Returns a mutable slice over the common DMA region.
    fn dma_slice_mut(&mut self) -> &mut [u8];

    /// Writes an aligned byte range to BAR0 using 32-bit word writes.
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError::MmioFailure`] on misaligned arguments or PCI write failure.
    fn write_cfg_bytes(&mut self, base_offset: u32, data: &[u8]) -> Result<(), ControllerError> {
        if !base_offset.is_multiple_of(4) || !data.len().is_multiple_of(4) {
            return Err(ControllerError::MmioFailure);
        }
        for (idx, chunk) in data.as_chunks::<4>().0.iter().enumerate() {
            let word_offset = base_offset.checked_add((idx * 4) as u32).ok_or(ControllerError::MmioFailure)?;
            let word = u32::from_le_bytes(*chunk);
            self.write_reg32(word_offset, word)?;
        }
        Ok(())
    }
}

/// Result of a read-only firmware probe via [`probe_firmware_readonly`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProbedFirmware {
    /// Observed firmware state in `SCRATCHPAD`.
    pub state: FwState,
    /// Byte offset of `CfgTable` within BAR0.
    pub ctmem_offset: u32,
    /// Parsed `CfgTable`.
    pub cfg: CfgTable,
}

/// Probes BAR0 strictly read-only to confirm open-source PM8011-HBA v1 firmware is running.
///
/// Rejects stock HPE firmware (`0xffff_0000` / `CISS`) without performing any MMIO writes. If the firmware is in
/// [`FwState::Booting`], polls up to `wait_booting_ms` milliseconds for it to finish booting.
///
/// # Errors
///
/// Returns a [`ControllerError`] describing why the controller is unsupported or not ready.
pub fn probe_firmware_readonly(
    reader: &mut impl MmioReader,
    wait_booting_ms: u32,
) -> Result<ProbedFirmware, ControllerError> {
    let mut waited_us = 0u64;
    let max_wait_us = u64::from(wait_booting_ms) * 1000;

    let state = loop {
        let raw = reader.read_reg32(SCRATCHPAD)?;
        match FwState::from_raw(raw) {
            None => return Err(ControllerError::ForeignFirmware(raw)),
            Some(FwState::BootFault9f(_) | FwState::BootFaultC0(_)) => return Err(ControllerError::BootFault(raw)),
            Some(FwState::Booting) => {
                if waited_us >= max_wait_us {
                    return Err(ControllerError::Timeout);
                }
                reader.stall_us(POLL_BOOT_STEP_US);
                waited_us = waited_us.saturating_add(POLL_BOOT_STEP_US);
            }
            Some(other @ (FwState::Ready | FwState::Running | FwState::Fault(_))) => break other,
        }
    };

    let ctcfg = reader.read_reg32(CTCFG_OFFSET)?;
    if (ctcfg & CTCFG_MASK) != CTCFG_BAR0 {
        return Err(ControllerError::InvalidCfgLocation);
    }

    let ctmem = reader.read_reg32(CTMEM_OFFSET)?;
    let bar0_size = reader.bar0_size();
    let cfg_end = ctmem.checked_add(CfgTable::SIZE as u32).ok_or(ControllerError::InvalidCfgLocation)?;
    if ctmem < REGS_SIZE || !ctmem.is_multiple_of(CFG_TABLE_ALIGN) || cfg_end > bar0_size {
        return Err(ControllerError::InvalidCfgLocation);
    }

    let mut raw_cfg = [0u8; CfgTable::SIZE];
    reader.read_cfg_bytes(ctmem, &mut raw_cfg)?;
    let cfg = CfgTable::from_bytes(&raw_cfg);
    if cfg.signature != SIGNATURE {
        return Err(ControllerError::BadSignature);
    }
    if cfg.proto_major != PROTO_MAJOR {
        return Err(ControllerError::UnsupportedProtocol(cfg.proto_major));
    }

    Ok(ProbedFirmware { state, ctmem_offset: ctmem, cfg })
}

/// Active PM8011-HBA controller operating a single polled submission/completion queue pair.
pub struct Pm8011Controller<B: ControllerBus> {
    bus: B,
    ctmem_offset: u32,
    cfg: CfgTable,
    sq_ring: RingState,
    cq_cursor: CqCursor,
    next_tag: u32,
    faulted: bool,
}

impl<B: ControllerBus> Pm8011Controller<B> {
    /// Probes the firmware and initializes the controller.
    #[cfg(test)]
    pub(crate) fn init(mut bus: B) -> Result<Self, ControllerError> {
        let probed = probe_firmware_readonly(&mut bus, BOOT_WAIT_MS)?;
        Self::init_probed(bus, probed)
    }

    /// Initializes the controller that [`probe_firmware_readonly`] has identified, performing soft reset if needed and
    /// committing a single polled queue pair.
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError`] if soft reset, DMA validation, or `DB_CFG_COMMIT` fails. After a failed commit the
    /// controller has been sent `DB_SOFT_RESET`, but the reset itself may have failed: the caller must turn off bus
    /// mastering before it frees the DMA buffer.
    pub fn init_probed(mut bus: B, mut probed: ProbedFirmware) -> Result<Self, ControllerError> {
        // Always keep controller interrupts masked: the UEFI driver runs in pure polling mode.
        bus.write_reg32(OUTBOUND_INTR_MASK, INTR_MASK)?;

        if probed.state != FwState::Ready {
            probed.cfg = reset_to_ready(&mut bus, probed.ctmem_offset)?;
        }

        let depth = QueueDepth::new(QUEUE_DEPTH).ok_or(ControllerError::UnsupportedLimits)?;
        let mut ctrl = Self {
            bus,
            ctmem_offset: probed.ctmem_offset,
            cfg: probed.cfg,
            sq_ring: RingState::new(depth),
            cq_cursor: CqCursor::new(depth),
            next_tag: 1,
            faulted: true,
        };
        ctrl.start_rings()?;
        Ok(ctrl)
    }

    /// Checks the limits of the firmware and the DMA buffer, clears both rings, and commits the single polled queue
    /// pair. The controller accepts commands only after a success.
    ///
    /// The firmware must be in [`FwState::Ready`], which also means that it does not touch the DMA buffer.
    fn start_rings(&mut self) -> Result<(), ControllerError> {
        self.faulted = true;
        if self.cfg.max_queues < 1
            || self.cfg.max_queue_depth < QUEUE_DEPTH
            || self.cfg.max_transfer_bytes < MIN_MAX_TRANSFER
        {
            return Err(ControllerError::UnsupportedLimits);
        }

        let dma_base = self.bus.dma_base_phys();
        let caps = self.capabilities();
        let dma_end = dma_base.checked_add(DMA_REGION_SIZE as u64).ok_or(ControllerError::InvalidDmaBuffer)?;
        if dma_base == 0
            || !dma_base.is_multiple_of(u64::from(HOST_PAGE_SIZE))
            || self.bus.dma_slice().len() < DMA_REGION_SIZE
        {
            return Err(ControllerError::InvalidDmaBuffer);
        }
        let dma_limit = if caps.contains(Capabilities::DMA_64BIT) { DMA_LIMIT_40BIT } else { DMA_LIMIT_32BIT };
        if dma_end > dma_limit {
            return Err(ControllerError::DmaOutOfRange);
        }

        // Zero rings, queue descriptor, SGL, and aux buffer before committing configuration. A completion left from
        // before a reset could otherwise carry the phase that the new cursor expects.
        self.bus.dma_slice_mut()[..BOUNCE_OFFSET].fill(0);
        let depth = QueueDepth::new(QUEUE_DEPTH).ok_or(ControllerError::UnsupportedLimits)?;
        self.sq_ring = RingState::new(depth);
        self.cq_cursor = CqCursor::new(depth);

        let qdesc = QueueDesc {
            sq_dma_addr: dma_base + SQ_OFFSET as u64,
            cq_dma_addr: dma_base + CQ_OFFSET as u64,
            depth: QUEUE_DEPTH,
            msix_vector: 0,
            flags: QueueDesc::ENABLE,
            reserved: 0,
        };
        self.bus.dma_slice_mut()[QUEUE_DESC_OFFSET..QUEUE_DESC_OFFSET + QueueDesc::SIZE]
            .copy_from_slice(&qdesc.to_bytes());

        let host_cfg = CfgTable {
            host_proto_major: PROTO_MAJOR,
            host_proto_minor: self.cfg.proto_minor.min(PROTO_MINOR),
            host_features: Notification::FEAT_POLLING,
            num_queues: 1,
            queue_depth: QUEUE_DEPTH,
            queue_desc_addr: dma_base + QUEUE_DESC_OFFSET as u64,
            host_page_size: HOST_PAGE_SIZE,
            cmd_timeout_ms: DEFAULT_CMD_TIMEOUT_MS,
            ..CfgTable::zeroed()
        };
        let host_bytes = host_cfg.to_bytes();
        self.bus.write_cfg_bytes(self.ctmem_offset + CFG_HOST_OFFSET as u32, &host_bytes[CFG_HOST_OFFSET..])?;

        fence(Ordering::SeqCst);
        if let Err(err) = commit_config(&mut self.bus, self.ctmem_offset) {
            // The firmware may already use the rings, or may take the commit late, and the caller may free them next.
            // The commit failure is the error to report, so a failed reset is not.
            let _ = ring_doorbell_and_wait(&mut self.bus, DB_SOFT_RESET, DOORBELL_TIMEOUT_MS);
            return Err(err);
        }
        self.faulted = false;
        Ok(())
    }

    /// Resets the firmware and starts the queue pair from scratch. The ITCT handles known before are stale afterwards.
    ///
    /// The rings are touched only after the firmware has confirmed `DB_SOFT_RESET`: until then it may still write to
    /// them.
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError`] if the reset is not confirmed, or if the firmware refuses the configuration. The
    /// controller then stays faulted.
    pub fn reinit_rings(&mut self) -> Result<(), ControllerError> {
        self.faulted = true;
        self.bus.write_reg32(OUTBOUND_INTR_MASK, INTR_MASK)?;
        self.cfg = reset_to_ready(&mut self.bus, self.ctmem_offset)?;
        self.start_rings()
    }

    /// Brings a faulted controller back with [`Pm8011Controller::reinit_rings`]; does nothing to a working one.
    ///
    /// # Errors
    ///
    /// The same as of [`Pm8011Controller::reinit_rings`].
    pub fn recover_faulted(&mut self) -> Result<(), ControllerError> {
        if self.faulted { self.reinit_rings() } else { Ok(()) }
    }

    /// Makes the controller refuse commands until [`Pm8011Controller::recover_faulted`] succeeds.
    pub const fn mark_faulted(&mut self) {
        self.faulted = true;
    }

    /// Returns whether a command timeout or a protocol violation has made the controller refuse further commands.
    pub const fn is_faulted(&self) -> bool {
        self.faulted
    }

    /// Returns the parsed firmware configuration table.
    pub const fn cfg(&self) -> &CfgTable {
        &self.cfg
    }

    /// Returns the firmware capability bitset.
    pub const fn capabilities(&self) -> Capabilities {
        Capabilities::from_raw(self.cfg.capabilities)
    }

    /// Returns the effective maximum single-command bounce transfer length in bytes.
    pub fn max_transfer_bytes(&self) -> usize {
        BOUNCE_SIZE.min(self.cfg.max_transfer_bytes as usize)
    }

    /// Returns the `CfgTable` offset in BAR0.
    pub const fn ctmem_offset(&self) -> u32 {
        self.ctmem_offset
    }

    /// Returns a shared reference to the underlying bus.
    pub const fn bus(&self) -> &B {
        &self.bus
    }

    /// Returns a mutable reference to the underlying bus.
    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.bus
    }

    /// Stalls execution for `us` microseconds via the underlying bus.
    pub fn stall_us(&mut self, us: u64) {
        self.bus.stall_us(us);
    }

    /// Submits a single command synchronously using the internal bounce and aux DMA buffers.
    ///
    /// The caller populates `sqe.opcode`, `sqe.flags`, `sqe.target_id`, and `sqe.cmd`. This method assigns `tag`,
    /// `sgl_count = 0`, `data_len`, `sgl_addr`, and `aux_addr`, rings `INBOUND_POST_Q`, and polls the completion ring
    /// until the phase bit flips or `timeout_ms` elapses.
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError`] on queue full, oversized transfer, MMIO error, timeout, or protocol violation.
    pub fn exec(
        &mut self,
        mut sqe: Sqe,
        data_out: Option<&[u8]>,
        data_in: Option<&mut [u8]>,
        aux_out: Option<&mut [u8]>,
        timeout_ms: u32,
    ) -> Result<Cqe, ControllerError> {
        if self.faulted {
            return Err(ControllerError::Faulted);
        }
        let dma_base = self.bus.dma_base_phys();
        let max_xfer = self.max_transfer_bytes();

        sqe.sgl_count = 0;
        match (data_out, &data_in) {
            (Some(src), None) => {
                if src.len() > max_xfer {
                    return Err(ControllerError::TransferTooLarge);
                }
                self.bus.dma_slice_mut()[BOUNCE_OFFSET..BOUNCE_OFFSET + src.len()].copy_from_slice(src);
                sqe.data_len = src.len() as u32;
                sqe.sgl_addr = if src.is_empty() { 0 } else { dma_base + BOUNCE_OFFSET as u64 };
            }
            (None, Some(dst)) => {
                if dst.len() > max_xfer {
                    return Err(ControllerError::TransferTooLarge);
                }
                sqe.data_len = dst.len() as u32;
                sqe.sgl_addr = if dst.is_empty() { 0 } else { dma_base + BOUNCE_OFFSET as u64 };
            }
            (None, None) => {
                sqe.data_len = 0;
                sqe.sgl_addr = 0;
            }
            (Some(_), Some(_)) => return Err(ControllerError::ProtocolViolation),
        }

        if let Some(aux) = &aux_out {
            if aux.len() > AUX_SIZE {
                return Err(ControllerError::TransferTooLarge);
            }
            self.bus.dma_slice_mut()[AUX_OFFSET..AUX_OFFSET + aux.len()].fill(0);
            sqe.aux_addr = dma_base + AUX_OFFSET as u64;
        } else {
            sqe.aux_addr = 0;
        }

        let slot = self.sq_ring.push().ok_or(ControllerError::QueueFull)?;
        let tag = self.next_tag;
        self.next_tag = self.next_tag.wrapping_add(1);
        if self.next_tag == 0 {
            self.next_tag = 1;
        }
        sqe.tag = tag;

        let sq_off = SQ_OFFSET + usize::from(slot) * Sqe::SIZE;
        self.bus.dma_slice_mut()[sq_off..sq_off + Sqe::SIZE].copy_from_slice(&sqe.to_bytes());
        fence(Ordering::SeqCst);

        let doorbell = DoorbellWord::encode(0, self.sq_ring.tail()).ok_or(ControllerError::ProtocolViolation)?;
        self.bus.write_reg32(INBOUND_POST_Q, doorbell.raw())?;

        let cq_off = CQ_OFFSET + usize::from(self.cq_cursor.index()) * Cqe::SIZE;
        let expected_phase = self.cq_cursor.phase();
        let max_wait_us = u64::from(timeout_ms) * 1000;
        let mut waited_us = 0u64;

        let cqe = loop {
            let status = read_u16_volatile(&self.bus.dma_slice()[cq_off + 6..cq_off + 8]);
            if (status & 1 == 1) == (expected_phase as u16 == 1) {
                fence(Ordering::Acquire);
                break read_cqe_volatile(&self.bus.dma_slice()[cq_off..cq_off + Cqe::SIZE]);
            }
            if waited_us >= max_wait_us {
                // Firmware did not complete before the host deadline: mark faulted and quiesce DMA immediately so
                // subsequent calls can never read stale CQEs or race with in-flight bounce buffer DMA.
                self.faulted = true;
                let _ = self.soft_reset_nosleep();
                return Err(ControllerError::Timeout);
            }
            self.bus.stall_us(POLL_CQ_STEP_US);
            waited_us = waited_us.saturating_add(POLL_CQ_STEP_US);
        };

        self.cq_cursor.advance();
        if self.sq_ring.set_head(cqe.sq_head).is_err() || cqe.tag != tag {
            // The rings no longer agree, so the command may still own the bounce buffer: stop DMA and refuse the rest.
            self.faulted = true;
            // The violation is the error to report; a failed reset changes nothing for a controller already faulted.
            let _ = self.soft_reset_nosleep();
            return Err(ControllerError::ProtocolViolation);
        }

        if let Some(aux_dst) = aux_out {
            aux_dst.copy_from_slice(&self.bus.dma_slice()[AUX_OFFSET..AUX_OFFSET + aux_dst.len()]);
        }
        if let Some(dst) = data_in
            && cqe.code() == Some(StatusCode::Ok)
        {
            let transferred = dst.len().saturating_sub(cqe.residual as usize);
            dst[..transferred].copy_from_slice(&self.bus.dma_slice()[BOUNCE_OFFSET..BOUNCE_OFFSET + transferred]);
            dst[transferred..].fill(0);
        }

        Ok(cqe)
    }

    /// Quiesces DMA and returns the controller firmware to [`FwState::Ready`] via `DB_SOFT_RESET`.
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError`] if MMIO fails or the doorbell does not clear before timeout.
    pub fn soft_reset(&mut self) -> Result<(), ControllerError> {
        self.bus.write_reg32(OUTBOUND_INTR_MASK, INTR_MASK)?;
        ring_doorbell_and_wait(&mut self.bus, DB_SOFT_RESET, DOORBELL_TIMEOUT_MS)?;
        let depth = QueueDepth::new(QUEUE_DEPTH).ok_or(ControllerError::UnsupportedLimits)?;
        self.sq_ring = RingState::new(depth);
        self.cq_cursor = CqCursor::new(depth);
        Ok(())
    }

    /// Quiesces DMA via `DB_SOFT_RESET` without calling `stall_us` (safe inside `EVT_SIGNAL_EXIT_BOOT_SERVICES`).
    ///
    /// # Errors
    ///
    /// Returns [`ControllerError`] if MMIO fails or the doorbell does not clear within the bounded spin count.
    pub fn soft_reset_nosleep(&mut self) -> Result<(), ControllerError> {
        const MAX_SPINS: u32 = 1_000_000;
        self.bus.write_reg32(OUTBOUND_INTR_MASK, INTR_MASK)?;
        self.bus.write_reg32(INBOUND_DOORBELL, DB_SOFT_RESET)?;
        for _ in 0..MAX_SPINS {
            let pending = self.bus.read_reg32(INBOUND_DOORBELL)?;
            if (pending & DB_SOFT_RESET) == 0 {
                let depth = QueueDepth::new(QUEUE_DEPTH).ok_or(ControllerError::UnsupportedLimits)?;
                self.sq_ring = RingState::new(depth);
                self.cq_cursor = CqCursor::new(depth);
                return Ok(());
            }
            core::hint::spin_loop();
        }
        Err(ControllerError::Timeout)
    }
}

/// Rings `DB_SOFT_RESET`, checks that the firmware has confirmed it and is ready, and returns its `CfgTable`.
fn reset_to_ready(bus: &mut impl ControllerBus, ctmem_offset: u32) -> Result<CfgTable, ControllerError> {
    ring_doorbell_and_wait(bus, DB_SOFT_RESET, DOORBELL_TIMEOUT_MS)?;
    let post_reset = bus.read_reg32(SCRATCHPAD)?;
    if FwState::from_raw(post_reset) != Some(FwState::Ready) {
        return Err(ControllerError::ResetFailed(post_reset));
    }
    let mut raw_cfg = [0u8; CfgTable::SIZE];
    bus.read_cfg_bytes(ctmem_offset, &mut raw_cfg)?;
    Ok(CfgTable::from_bytes(&raw_cfg))
}

/// Rings `DB_CFG_COMMIT` and checks that the firmware has started the queues.
fn commit_config(bus: &mut impl ControllerBus, ctmem_offset: u32) -> Result<(), ControllerError> {
    ring_doorbell_and_wait(bus, DB_CFG_COMMIT, DOORBELL_TIMEOUT_MS)?;
    let post_commit = bus.read_reg32(SCRATCHPAD)?;
    if FwState::from_raw(post_commit) != Some(FwState::Running) {
        // Read here, because `DB_SOFT_RESET` clears `CfgTable::last_error`.
        let last_error = bus.read_reg32(ctmem_offset + 0x34).unwrap_or(0);
        return Err(ControllerError::ConfigRejected(last_error));
    }
    Ok(())
}

fn ring_doorbell_and_wait(bus: &mut impl ControllerBus, bit: u32, timeout_ms: u32) -> Result<(), ControllerError> {
    bus.write_reg32(INBOUND_DOORBELL, bit)?;
    let max_wait_us = u64::from(timeout_ms) * 1000;
    let mut waited_us = 0u64;
    loop {
        let pending = bus.read_reg32(INBOUND_DOORBELL)?;
        if (pending & bit) == 0 {
            return Ok(());
        }
        if waited_us >= max_wait_us {
            return Err(ControllerError::Timeout);
        }
        bus.stall_us(POLL_DOORBELL_STEP_US);
        waited_us = waited_us.saturating_add(POLL_DOORBELL_STEP_US);
    }
}

#[allow(unsafe_code)]
fn read_u16_volatile(bytes: &[u8]) -> u16 {
    debug_assert_eq!(bytes.len(), 2);
    // SAFETY: Caller passes a 2-byte slice inside the aligned DMA buffer; byte-wise volatile reads require no alignment.
    let lo = unsafe { core::ptr::read_volatile(bytes.as_ptr()) };
    let hi = unsafe { core::ptr::read_volatile(bytes.as_ptr().add(1)) };
    u16::from_le_bytes([lo, hi])
}

#[allow(unsafe_code)]
fn read_cqe_volatile(bytes: &[u8]) -> Cqe {
    debug_assert_eq!(bytes.len(), Cqe::SIZE);
    let mut raw = [0u8; Cqe::SIZE];
    for (idx, dst) in raw.iter_mut().enumerate() {
        // SAFETY: `idx < Cqe::SIZE == bytes.len()`.
        *dst = unsafe { core::ptr::read_volatile(bytes.as_ptr().add(idx)) };
    }
    Cqe::from_bytes(&raw)
}

#[cfg(test)]
pub(crate) mod test_support {
    extern crate alloc;
    use alloc::boxed::Box;
    use alloc::vec;
    use alloc::vec::Vec;

    use pm8011_proto::cfg::{Capabilities, CfgTable, QueueDesc, SIGNATURE};
    use pm8011_proto::queue::{CqCursor, Cqe, PhaseBit, QueueDepth, Sqe, StatusCode};
    use pm8011_proto::regs::{
        CTCFG_BAR0, CTCFG_OFFSET, CTMEM_OFFSET, DB_CFG_COMMIT, DB_SOFT_RESET, DoorbellWord, FwState, INBOUND_DOORBELL,
        INBOUND_POST_Q, OUTBOUND_INTR_MASK, SCRATCHPAD,
    };
    use pm8011_proto::{PROTO_MAJOR, PROTO_MINOR};

    use super::*;

    pub(crate) const MOCK_DMA_PHYS: u64 = 0x0010_0000;
    pub(crate) const MOCK_CTMEM: u32 = 0x1000;

    pub(crate) struct MockCommandResult {
        pub(crate) status: StatusCode,
        pub(crate) residual: u32,
        pub(crate) detail: u32,
        pub(crate) data_in: Vec<u8>,
        pub(crate) aux_in: Vec<u8>,
    }

    impl MockCommandResult {
        pub(crate) fn ok() -> Self {
            Self { status: StatusCode::Ok, residual: 0, detail: 0, data_in: Vec::new(), aux_in: Vec::new() }
        }
    }

    pub(crate) type CmdHandler = Box<dyn FnMut(&Sqe, &[u8]) -> MockCommandResult>;

    pub(crate) struct MockBus {
        pub(crate) scratchpad: u32,
        pub(crate) booting_polls_left: u32,
        pub(crate) ctcfg: u32,
        pub(crate) ctmem: u32,
        pub(crate) intr_mask: u32,
        pub(crate) doorbell: u32,
        pub(crate) cfg_mem: [u8; CfgTable::SIZE],
        pub(crate) dma_phys: u64,
        pub(crate) dma: Vec<u8>,
        pub(crate) stalled_us: u64,
        pub(crate) soft_reset_count: u32,
        pub(crate) cfg_commit_count: u32,
        pub(crate) reject_cfg_with: Option<u32>,
        /// State after a commit that `reject_cfg_with` refuses.
        pub(crate) rejected_state: FwState,
        /// Doorbell bits that the firmware never clears.
        pub(crate) stuck_doorbell_bits: u32,
        pub(crate) drop_completions: bool,
        pub(crate) corrupt_tag: bool,
        pub(crate) corrupt_sq_head: bool,
        pub(crate) fw_sq_head: u16,
        pub(crate) fw_cq_cursor: CqCursor,
        pub(crate) handler: Option<CmdHandler>,
        pub(crate) recorded_writes: Vec<(u32, u32)>,
    }

    impl MockBus {
        pub(crate) fn new_ready(caps: Capabilities) -> Self {
            let cfg = CfgTable {
                signature: SIGNATURE,
                proto_major: PROTO_MAJOR,
                proto_minor: PROTO_MINOR,
                capabilities: caps.raw(),
                max_queues: 4,
                max_queue_depth: 64,
                max_sgl_entries: 64,
                max_phys: 8,
                max_transfer_bytes: 0x0010_0000,
                active_state: FwState::Ready.to_raw(),
                ..CfgTable::zeroed()
            };
            Self {
                scratchpad: FwState::Ready.to_raw(),
                booting_polls_left: 0,
                ctcfg: CTCFG_BAR0,
                ctmem: MOCK_CTMEM,
                intr_mask: 0,
                doorbell: 0,
                cfg_mem: cfg.to_bytes(),
                dma_phys: MOCK_DMA_PHYS,
                dma: vec![0u8; DMA_REGION_SIZE],
                stalled_us: 0,
                soft_reset_count: 0,
                cfg_commit_count: 0,
                reject_cfg_with: None,
                rejected_state: FwState::Ready,
                stuck_doorbell_bits: 0,
                drop_completions: false,
                corrupt_tag: false,
                corrupt_sq_head: false,
                fw_sq_head: 0,
                fw_cq_cursor: CqCursor::new(QueueDepth::new(QUEUE_DEPTH).unwrap()),
                handler: None,
                recorded_writes: Vec::new(),
            }
        }

        pub(crate) fn with_handler(mut self, f: impl FnMut(&Sqe, &[u8]) -> MockCommandResult + 'static) -> Self {
            self.handler = Some(Box::new(f));
            self
        }

        fn process_doorbell_post(&mut self, raw: u32) {
            if self.drop_completions {
                return;
            }
            let word = DoorbellWord::decode(raw).expect("valid doorbell word");
            assert_eq!(word.queue_id(), 0);
            while self.fw_sq_head != word.sq_tail() {
                let slot = usize::from(self.fw_sq_head);
                let sq_off = SQ_OFFSET + slot * Sqe::SIZE;
                let mut sq_raw = [0u8; Sqe::SIZE];
                sq_raw.copy_from_slice(&self.dma[sq_off..sq_off + Sqe::SIZE]);
                let sqe = Sqe::from_bytes(&sq_raw);
                self.fw_sq_head = (self.fw_sq_head + 1) % QUEUE_DEPTH;

                let dir = pm8011_proto::queue::SqeFlags::from_raw(sqe.flags)
                    .map(pm8011_proto::queue::SqeFlags::direction)
                    .unwrap_or(pm8011_proto::queue::Direction::None);
                let has_data_out = matches!(
                    dir,
                    pm8011_proto::queue::Direction::ToDevice | pm8011_proto::queue::Direction::Bidirectional
                );
                let data_out = if has_data_out && sqe.sgl_addr != 0 && sqe.data_len > 0 {
                    let off = (sqe.sgl_addr - self.dma_phys) as usize;
                    self.dma[off..off + sqe.data_len as usize].to_vec()
                } else {
                    Vec::new()
                };

                let res = if let Some(handler) = self.handler.as_mut() {
                    handler(&sqe, &data_out)
                } else {
                    MockCommandResult::ok()
                };

                if !res.data_in.is_empty() && sqe.sgl_addr != 0 {
                    let off = (sqe.sgl_addr - self.dma_phys) as usize;
                    self.dma[off..off + res.data_in.len()].copy_from_slice(&res.data_in);
                }
                if !res.aux_in.is_empty() && sqe.aux_addr != 0 {
                    let off = (sqe.aux_addr - self.dma_phys) as usize;
                    self.dma[off..off + res.aux_in.len()].copy_from_slice(&res.aux_in);
                }

                let cqe = Cqe {
                    tag: if self.corrupt_tag { !sqe.tag } else { sqe.tag },
                    sq_head: if self.corrupt_sq_head { QUEUE_DEPTH } else { self.fw_sq_head },
                    status: Cqe::encode_status(res.status, self.fw_cq_cursor.phase()),
                    residual: res.residual,
                    detail: res.detail,
                };
                let cq_off = CQ_OFFSET + usize::from(self.fw_cq_cursor.index()) * Cqe::SIZE;
                self.dma[cq_off..cq_off + Cqe::SIZE].copy_from_slice(&cqe.to_bytes());
                self.fw_cq_cursor.advance();
            }
        }
    }

    impl MmioReader for MockBus {
        fn read_reg32(&mut self, offset: u32) -> Result<u32, ControllerError> {
            match offset {
                SCRATCHPAD => {
                    if self.booting_polls_left > 0 {
                        self.booting_polls_left -= 1;
                        return Ok(FwState::Booting.to_raw());
                    }
                    Ok(self.scratchpad)
                }
                CTCFG_OFFSET => Ok(self.ctcfg),
                CTMEM_OFFSET => Ok(self.ctmem),
                INBOUND_DOORBELL => Ok(self.doorbell),
                OUTBOUND_INTR_MASK => Ok(self.intr_mask),
                off if off >= self.ctmem && off < self.ctmem + CfgTable::SIZE as u32 => {
                    let rel = (off - self.ctmem) as usize;
                    Ok(u32::from_le_bytes([
                        self.cfg_mem[rel],
                        self.cfg_mem[rel + 1],
                        self.cfg_mem[rel + 2],
                        self.cfg_mem[rel + 3],
                    ]))
                }
                _ => Ok(0),
            }
        }

        fn stall_us(&mut self, us: u64) {
            self.stalled_us = self.stalled_us.saturating_add(us);
        }
    }

    impl ControllerBus for MockBus {
        fn write_reg32(&mut self, offset: u32, value: u32) -> Result<(), ControllerError> {
            self.recorded_writes.push((offset, value));
            match offset {
                OUTBOUND_INTR_MASK => self.intr_mask = value,
                INBOUND_DOORBELL => {
                    if value & DB_SOFT_RESET != 0 {
                        self.soft_reset_count += 1;
                        self.cfg_mem[0x34..0x38].fill(0);
                        self.scratchpad = FwState::Ready.to_raw();
                        self.fw_sq_head = 0;
                        self.fw_cq_cursor = CqCursor::new(QueueDepth::new(QUEUE_DEPTH).unwrap());
                    }
                    if value & DB_CFG_COMMIT != 0 {
                        self.cfg_commit_count += 1;
                        let cfg = CfgTable::from_bytes(&self.cfg_mem);
                        if let Some(err) = self.reject_cfg_with {
                            self.cfg_mem[0x34..0x38].copy_from_slice(&err.to_le_bytes());
                            self.scratchpad = self.rejected_state.to_raw();
                        } else {
                            let host = cfg.host_config().expect("mock host_config must be valid");
                            let q_off = (host.queue_desc_addr() - self.dma_phys) as usize;
                            let mut q_raw = [0u8; QueueDesc::SIZE];
                            q_raw.copy_from_slice(&self.dma[q_off..q_off + QueueDesc::SIZE]);
                            let qdesc = QueueDesc::from_bytes(&q_raw);
                            host.check_queue(&qdesc).expect("mock QueueDesc must be valid");
                            self.scratchpad = FwState::Running.to_raw();
                        }
                    }
                    self.doorbell = value & self.stuck_doorbell_bits;
                }
                INBOUND_POST_Q => self.process_doorbell_post(value),
                off if off >= self.ctmem && off < self.ctmem + CfgTable::SIZE as u32 => {
                    let rel = (off - self.ctmem) as usize;
                    self.cfg_mem[rel..rel + 4].copy_from_slice(&value.to_le_bytes());
                }
                _ => {}
            }
            Ok(())
        }

        fn dma_base_phys(&self) -> u64 {
            self.dma_phys
        }

        fn dma_slice(&self) -> &[u8] {
            &self.dma
        }

        fn dma_slice_mut(&mut self) -> &mut [u8] {
            &mut self.dma
        }
    }

    /// Lets a test look at the bus after `init` has failed and dropped its own.
    impl MmioReader for &mut MockBus {
        fn read_reg32(&mut self, offset: u32) -> Result<u32, ControllerError> {
            MockBus::read_reg32(self, offset)
        }

        fn stall_us(&mut self, us: u64) {
            MockBus::stall_us(self, us);
        }
    }

    impl ControllerBus for &mut MockBus {
        fn write_reg32(&mut self, offset: u32, value: u32) -> Result<(), ControllerError> {
            MockBus::write_reg32(self, offset, value)
        }

        fn dma_base_phys(&self) -> u64 {
            self.dma_phys
        }

        fn dma_slice(&self) -> &[u8] {
            &self.dma
        }

        fn dma_slice_mut(&mut self) -> &mut [u8] {
            &mut self.dma
        }
    }

    pub(crate) fn _phase_bit_unused() -> PhaseBit {
        PhaseBit::One
    }
}

#[cfg(test)]
mod tests {
    use pm8011_proto::cfg::Capabilities;
    use pm8011_proto::queue::{Direction, Opcode, SqeFlags};

    use super::test_support::{MockBus, MockCommandResult};
    use super::*;

    #[test]
    fn stock_hpe_firmware_is_rejected_without_any_mmio_writes() {
        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        bus.scratchpad = 0xffff_0000;
        let err = probe_firmware_readonly(&mut bus, 100).unwrap_err();
        assert_eq!(err, ControllerError::ForeignFirmware(0xffff_0000));
        assert!(bus.recorded_writes.is_empty());
    }

    #[test]
    fn bad_signature_or_major_version_is_rejected_readonly() {
        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        bus.cfg_mem[..4].copy_from_slice(b"CISS");
        assert_eq!(probe_firmware_readonly(&mut bus, 0), Err(ControllerError::BadSignature));

        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        bus.cfg_mem[8..10].copy_from_slice(&2u16.to_le_bytes());
        assert_eq!(probe_firmware_readonly(&mut bus, 0), Err(ControllerError::UnsupportedProtocol(2)));
    }

    #[test]
    fn booting_firmware_is_polled_until_ready_and_committed_in_polling_mode() {
        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_STP));
        bus.booting_polls_left = 3;

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        assert_eq!(BOOT_WAIT_MS, 15_000);
        assert_eq!(ctrl.bus().soft_reset_count, 0);
        assert_eq!(ctrl.bus().cfg_commit_count, 1);
        assert_eq!(ctrl.bus().intr_mask, INTR_MASK);
        assert_eq!(ctrl.bus().stalled_us, 3 * POLL_BOOT_STEP_US);

        // Execute 20 NOPs to exercise ring wrap and CQ phase bit flip (depth = 16).
        for _ in 0..20 {
            let sqe = Sqe { opcode: Opcode::Nop as u16, flags: SqeFlags::new(Direction::None).raw(), ..Sqe::zeroed() };
            let cqe = ctrl.exec(sqe, None, None, None, 1000).unwrap();
            assert_eq!(cqe.code(), Some(StatusCode::Ok));
        }
    }

    #[test]
    fn already_running_or_faulted_firmware_is_soft_reset_before_commit() {
        for initial in [FwState::Running, FwState::Fault(0x42)] {
            let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
            bus.scratchpad = initial.to_raw();
            let mut ctrl = Pm8011Controller::init(bus).unwrap();
            assert_eq!(ctrl.bus().soft_reset_count, 1);
            assert_eq!(ctrl.bus().cfg_commit_count, 1);

            ctrl.soft_reset().unwrap();
            assert_eq!(ctrl.bus().soft_reset_count, 2);
            assert_eq!(ctrl.bus().scratchpad, FwState::Ready.to_raw());
        }
    }

    #[test]
    fn config_rejection_surfaces_firmware_last_error() {
        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        bus.reject_cfg_with = Some(6);
        assert_eq!(Pm8011Controller::init(bus).err(), Some(ControllerError::ConfigRejected(6)));
    }

    #[test]
    fn dma_above_4gib_is_refused_without_dma_64bit_capability() {
        let mut bus = MockBus::new_ready(Capabilities::SAS_STP);
        bus.dma_phys = 0x1_0000_0000;
        assert_eq!(Pm8011Controller::init(bus).err(), Some(ControllerError::DmaOutOfRange));
    }

    fn doorbell_writes(bus: &MockBus) -> std::vec::Vec<u32> {
        bus.recorded_writes.iter().filter(|(offset, _)| *offset == INBOUND_DOORBELL).map(|&(_, value)| value).collect()
    }

    #[test]
    fn failed_commit_soft_resets_the_controller_and_keeps_the_commit_error() {
        let cases = [
            ("commit never acknowledged", None, FwState::Ready, DB_CFG_COMMIT, ControllerError::Timeout),
            ("neither bit acknowledged", None, FwState::Ready, DB_CFG_COMMIT | DB_SOFT_RESET, ControllerError::Timeout),
            ("rejected in Ready", Some(6), FwState::Ready, 0, ControllerError::ConfigRejected(6)),
            ("faulted", Some(0x42), FwState::Fault(0x42), 0, ControllerError::ConfigRejected(0x42)),
            ("rejected, reset stuck", Some(6), FwState::Ready, DB_SOFT_RESET, ControllerError::ConfigRejected(6)),
        ];
        for (case, reject_cfg_with, rejected_state, stuck_doorbell_bits, expected) in cases {
            let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
            bus.reject_cfg_with = reject_cfg_with;
            bus.rejected_state = rejected_state;
            bus.stuck_doorbell_bits = stuck_doorbell_bits;
            assert_eq!(Pm8011Controller::init(&mut bus).err(), Some(expected), "{case}");
            assert_eq!(doorbell_writes(&bus), [DB_CFG_COMMIT, DB_SOFT_RESET], "{case}");
        }
    }

    #[test]
    fn failure_before_the_commit_rings_no_doorbell_on_a_ready_controller() {
        let mut small_queues = MockBus::new_ready(Capabilities::DMA_64BIT);
        let mut cfg = CfgTable::from_bytes(&small_queues.cfg_mem);
        cfg.max_queue_depth = QUEUE_DEPTH - 1;
        small_queues.cfg_mem = cfg.to_bytes();
        let mut misaligned = MockBus::new_ready(Capabilities::DMA_64BIT);
        misaligned.dma_phys += 64;
        let mut out_of_range = MockBus::new_ready(Capabilities::SAS_STP);
        out_of_range.dma_phys = 0x1_0000_0000;

        for (mut bus, expected) in [
            (small_queues, ControllerError::UnsupportedLimits),
            (misaligned, ControllerError::InvalidDmaBuffer),
            (out_of_range, ControllerError::DmaOutOfRange),
        ] {
            assert_eq!(Pm8011Controller::init(&mut bus).err(), Some(expected));
            assert_eq!(doorbell_writes(&bus), [0u32; 0], "{expected}");
        }
    }

    #[test]
    fn dma_buffer_must_end_within_40_bits_with_dma_64bit_capability() {
        let last_valid_base = (1u64 << 40) - DMA_REGION_SIZE as u64;
        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        bus.dma_phys = last_valid_base;
        assert!(Pm8011Controller::init(bus).is_ok());

        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        bus.dma_phys = last_valid_base + u64::from(HOST_PAGE_SIZE);
        assert_eq!(Pm8011Controller::init(bus).err(), Some(ControllerError::DmaOutOfRange));
    }

    #[test]
    fn completion_with_wrong_tag_or_sq_head_faults_and_resets_the_controller() {
        for (corrupt_tag, corrupt_sq_head) in [(true, false), (false, true)] {
            let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
            bus.corrupt_tag = corrupt_tag;
            bus.corrupt_sq_head = corrupt_sq_head;
            let mut ctrl = Pm8011Controller::init(bus).unwrap();

            let sqe = Sqe { opcode: Opcode::Nop as u16, flags: SqeFlags::new(Direction::None).raw(), ..Sqe::zeroed() };
            assert_eq!(ctrl.exec(sqe.clone(), None, None, None, 100), Err(ControllerError::ProtocolViolation));
            assert!(ctrl.is_faulted());
            assert_eq!(ctrl.bus().soft_reset_count, 1);
            assert_eq!(ctrl.exec(sqe, None, None, None, 100), Err(ControllerError::Faulted));
        }
    }

    #[test]
    fn exec_transfers_data_and_aux_buffers() {
        let bus = MockBus::new_ready(Capabilities::DMA_64BIT).with_handler(|sqe, data_out| {
            assert_eq!(sqe.opcode, Opcode::IdentifyController as u16);
            assert!(data_out.is_empty());
            MockCommandResult {
                status: StatusCode::Ok,
                residual: 0,
                detail: 0x1234,
                data_in: std::vec![0xAB; 16],
                aux_in: std::vec![0x55; 20],
            }
        });
        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let mut data = [0u8; 16];
        let mut aux = [0u8; 20];
        let sqe = Sqe {
            opcode: Opcode::IdentifyController as u16,
            flags: SqeFlags::new(Direction::FromDevice).raw(),
            ..Sqe::zeroed()
        };
        let cqe = ctrl.exec(sqe, None, Some(&mut data), Some(&mut aux), 1000).unwrap();
        assert_eq!(cqe.code(), Some(StatusCode::Ok));
        assert_eq!(cqe.detail, 0x1234);
        assert_eq!(data, [0xAB; 16]);
        assert_eq!(aux, [0x55; 20]);
    }

    #[test]
    fn boot_fault_is_rejected_without_mmio_writes() {
        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        bus.scratchpad = FwState::BootFault9f(0xe1).to_raw();
        assert_eq!(probe_firmware_readonly(&mut bus, 100), Err(ControllerError::BootFault(0x009f_00e1)));
        assert!(bus.recorded_writes.is_empty());
    }

    #[test]
    fn exec_timeout_faults_controller_soft_resets_and_blocks_subsequent_commands() {
        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        bus.drop_completions = true;
        let mut ctrl = Pm8011Controller::init(bus).unwrap();

        // Firmware timeout in CfgTable must be configured to 10,000 ms (< host 15,000 ms).
        let committed_cfg = CfgTable::from_bytes(&ctrl.bus().cfg_mem);
        assert_eq!(committed_cfg.cmd_timeout_ms, 10_000);

        let sqe = Sqe { opcode: Opcode::Nop as u16, flags: SqeFlags::new(Direction::None).raw(), ..Sqe::zeroed() };
        assert_eq!(ctrl.exec(sqe.clone(), None, None, None, 2), Err(ControllerError::Timeout));
        assert!(ctrl.bus().stalled_us >= 2_000);
        assert!(ctrl.is_faulted());
        assert_eq!(ctrl.bus().soft_reset_count, 1);

        // Even if completions resume later, the faulted controller must refuse all further commands without posting.
        ctrl.bus_mut().drop_completions = false;
        let writes_before = ctrl.bus().recorded_writes.len();
        assert_eq!(ctrl.exec(sqe, None, None, None, 100), Err(ControllerError::Faulted));
        assert_eq!(ctrl.bus().recorded_writes.len(), writes_before);
    }

    /// A controller that a command without a completion has faulted; completions work again.
    fn faulted_controller() -> Pm8011Controller<MockBus> {
        let mut ctrl = Pm8011Controller::init(MockBus::new_ready(Capabilities::DMA_64BIT)).unwrap();
        for _ in 0..3 {
            ctrl.exec(nop(), None, None, None, 100).unwrap();
        }
        ctrl.bus_mut().drop_completions = true;
        assert_eq!(ctrl.exec(nop(), None, None, None, 2), Err(ControllerError::Timeout));
        ctrl.bus_mut().drop_completions = false;
        ctrl
    }

    fn nop() -> Sqe {
        Sqe { opcode: Opcode::Nop as u16, flags: SqeFlags::new(Direction::None).raw(), ..Sqe::zeroed() }
    }

    #[test]
    fn recovery_clears_stale_completions_and_restarts_the_rings() {
        let mut ctrl = faulted_controller();
        // Completions of the phase that a new ring expects first.
        ctrl.bus_mut().dma[SQ_OFFSET..QUEUE_DESC_OFFSET].fill(0xff);
        ctrl.bus_mut().recorded_writes.clear();

        ctrl.recover_faulted().unwrap();
        assert!(!ctrl.is_faulted());
        assert_eq!(doorbell_writes(ctrl.bus()), [DB_SOFT_RESET, DB_CFG_COMMIT]);
        assert!(ctrl.bus().dma[SQ_OFFSET..QUEUE_DESC_OFFSET].iter().all(|&byte| byte == 0));

        // More commands than the ring holds: tail, head and phase agree with the firmware again.
        for _ in 0..20 {
            assert_eq!(ctrl.exec(nop(), None, None, None, 100).unwrap().code(), Some(StatusCode::Ok));
        }

        // A working controller is left alone.
        ctrl.bus_mut().recorded_writes.clear();
        ctrl.recover_faulted().unwrap();
        assert!(ctrl.bus().recorded_writes.is_empty());
    }

    #[test]
    fn failed_recovery_leaves_the_controller_faulted_and_can_be_repeated() {
        // Without a confirmed reset the firmware may still own the rings: they stay as they are.
        let mut ctrl = faulted_controller();
        ctrl.bus_mut().stuck_doorbell_bits = DB_SOFT_RESET;
        ctrl.bus_mut().dma[CQ_OFFSET..QUEUE_DESC_OFFSET].fill(0xee);
        let commits = ctrl.bus().cfg_commit_count;
        assert_eq!(ctrl.recover_faulted(), Err(ControllerError::Timeout));
        assert!(ctrl.is_faulted());
        assert_eq!(ctrl.bus().cfg_commit_count, commits);
        assert!(ctrl.bus().dma[CQ_OFFSET..QUEUE_DESC_OFFSET].iter().all(|&byte| byte == 0xee));
        ctrl.bus_mut().stuck_doorbell_bits = 0;
        ctrl.recover_faulted().unwrap();

        let mut ctrl = faulted_controller();
        ctrl.bus_mut().reject_cfg_with = Some(6);
        assert_eq!(ctrl.recover_faulted(), Err(ControllerError::ConfigRejected(6)));
        assert!(ctrl.is_faulted());
        assert_eq!(ctrl.exec(nop(), None, None, None, 100), Err(ControllerError::Faulted));
        ctrl.bus_mut().reject_cfg_with = None;
        ctrl.recover_faulted().unwrap();
        assert!(ctrl.exec(nop(), None, None, None, 100).is_ok());
    }

    #[test]
    fn exec_zeroes_residual_tail_on_short_data_in_transfer() {
        let bus = MockBus::new_ready(Capabilities::DMA_64BIT).with_handler(|_sqe, _| MockCommandResult {
            status: StatusCode::Ok,
            residual: 4,
            detail: 0,
            data_in: std::vec![0x77; 12],
            aux_in: std::vec![],
        });
        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        // Pre-poison bounce buffer tail to prove stale DMA bytes cannot leak past residual.
        ctrl.bus_mut().dma_slice_mut()[BOUNCE_OFFSET..BOUNCE_OFFSET + 16].fill(0xee);

        let mut dst = [0xffu8; 16];
        let sqe = Sqe {
            opcode: Opcode::IdentifyController as u16,
            flags: SqeFlags::new(Direction::FromDevice).raw(),
            ..Sqe::zeroed()
        };
        let cqe = ctrl.exec(sqe, None, Some(&mut dst), None, 1000).unwrap();
        assert_eq!(cqe.residual, 4);
        assert_eq!(&dst[..12], &[0x77; 12]);
        assert_eq!(&dst[12..], &[0x00; 4]);
    }
}
