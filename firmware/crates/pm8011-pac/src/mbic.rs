//! MBIC, the bus interface of a core: its identity, address windows, interrupt controller, timers and DMAXOR.
//!
//! A core sees its own MBIC at [`crate::addr::MBIC_LOCAL`] and those of all cores in the common window.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 4.1, 7.1 and 7.2; DMAXOR is from `pm8011-pcie-dma.md`, 4.5.

use crate::addr;
use crate::mmio::{ReadOnly, ReadWrite, gap};

/// An address window: what the core reaches through it.
///
/// A bound is the number of a unit of 64 KiB of the physical space in bits 31:16, that is `unit << 16`, as the ILA
/// writes it (`0xbfc069a0..0xbfc06bb8`).
#[repr(C)]
pub struct Window {
    /// The last unit of the window, in bits 31:16.
    pub limit: ReadWrite<u32>,
    /// The first unit of the window, in bits 31:16.
    pub base: ReadWrite<u32>,
    /// The enable word of the window.
    pub enable: ReadWrite<u32>,
}

/// The registers of an MBIC.
#[repr(C)]
pub struct RegisterBlock {
    /// Bits 9:0 are the number of the core, see [`CoreId`].
    pub core_id: ReadWrite<u32>,
    /// Bit 0 starts the core; bit 1 is cleared at initialization.
    pub core_control: ReadWrite<u32>,
    _gap008: [u32; gap(0x08, 0x14)],
    /// The windows of the SRAM, the queues, the peripherals and the flash.
    pub windows: [Window; 7],
    _gap068: [u32; gap(0x68, 0x74)],
    /// The windows of the DDR2 and of the boot area.
    pub memory_windows: [Window; 2],
    _gap08c: [u32; gap(0x8c, 0xa4)],
    /// The ILA writes `0x100`; the meaning is not established.
    pub setup_0a4: ReadWrite<u32>,
    /// The ILA writes 0; the meaning is not established.
    pub setup_0a8: ReadWrite<u32>,
    /// The ILA writes `0x100`; the meaning is not established.
    pub setup_0ac: ReadWrite<u32>,
    /// The ILA writes 0; the meaning is not established.
    pub setup_0b0: ReadWrite<u32>,
    /// The high word of the AXI address of the MSI window.
    pub msi_window_hi: ReadWrite<u32>,
    /// The low word of the AXI address of the MSI window.
    pub msi_window_lo: ReadWrite<u32>,
    _gap0bc: [u32; gap(0xbc, 0xc0)],
    /// The ILA writes `0x4000_0000`; the meaning is not established.
    pub setup_0c0: ReadWrite<u32>,
    _gap0c4: [u32; gap(0xc4, 0xc8)],
    /// Core 0 writes `0x20_0000`; the meaning is not established.
    pub setup_0c8: ReadWrite<u32>,
    _gap0cc: [u32; gap(0xcc, 0x104)],
    /// Bit 0 puts the windows into effect.
    pub window_control: ReadWrite<u32>,
    _gap108: [u32; gap(0x108, 0x118)],
    /// The address of the NMI handler, 0 when there is none.
    pub nmi_vector: ReadWrite<u32>,
    /// The state of an error.
    pub error_state: ReadOnly<u32>,
    /// The mask of errors.
    pub error_mask: ReadWrite<u32>,
    /// The latched errors; a write clears them.
    pub error_status: ReadWrite<u32>,
    /// The second mask of errors.
    pub error_mask_128: ReadWrite<u32>,
    _gap12c: [u32; gap(0x12c, 0x140)],
    /// The divider of the timers: 250 makes 1 MHz.
    pub timer_divider: ReadWrite<u32>,
    /// The modes of the three timers, three bits each, see [`TIMER2_MODE_SHIFT`].
    pub timer_mode: ReadWrite<u32>,
    /// The timers that have expired, see [`TIMER2_BIT`]; writing ones clears them.
    pub timer_status: ReadWrite<u32>,
    /// The timers that raise an interrupt, by the bits of `timer_status`.
    pub timer_irq_mask: ReadWrite<u32>,
    /// The reload values of the timers 2, 1 and 0, in this order; see [`TIMER_RELOAD_START`].
    pub timer_reload: [ReadWrite<u32>; 3],
    _gap15c: [u32; gap(0x15c, 0x180)],
    /// DMAXOR: the length in bytes, 20 bits.
    pub dma_length: ReadWrite<u32>,
    /// DMAXOR: an address; the meaning is not established.
    pub dma_address_184: ReadWrite<u32>,
    /// DMAXOR: the source address or the fill pattern.
    pub dma_source: ReadWrite<u32>,
    /// DMAXOR: the high word of the destination.
    pub dma_destination_hi: ReadWrite<u32>,
    /// DMAXOR: the low word of the destination.
    pub dma_destination_lo: ReadWrite<u32>,
    /// DMAXOR: the operation in bits 31:24 and the status.
    pub dma_command: ReadWrite<u32>,
    /// The state of an error.
    pub error_state_198: ReadOnly<u32>,
    /// The state of an error; the stock exception handler reads it as well.
    pub error_state_19c: ReadOnly<u32>,
    _gap1a0: [u32; gap(0x1a0, 0x400)],
    /// The state of the interrupts: 0 at initialization, then all ones.
    pub irq_state: ReadWrite<u32>,
    _gap404: [u32; gap(0x404, 0x410)],
    /// The state of the interrupts, handled as `irq_state`.
    pub irq_state_410: ReadWrite<u32>,
    _gap414: [u32; gap(0x414, 0x418)],
    /// The software request to the core.
    pub ipi_request: ReadWrite<u32>,
    /// The second software request to the core.
    pub ipi_request_41c: ReadWrite<u32>,
    /// The levels of sources 1 to 32, see [`Irq::level_field`].
    pub irq_level: [ReadWrite<u32>; 4],
    /// The stock firmware writes `0xf`; the meaning is not established.
    pub irq_setup_430: ReadWrite<u32>,
    /// The stock firmware writes `0x1f`; the meaning is not established.
    pub irq_setup_434: ReadWrite<u32>,
    /// The levels of the groups; the stock firmware writes the bytes `0x01` to `0x08`.
    pub irq_group_level: [ReadWrite<u32>; 8],
    /// The enable bits of the 256 sources, see [`Irq::enable_bit`].
    pub irq_enable: [ReadWrite<u32>; 8],
}

/// The mask of the core number in `core_id`.
pub const CORE_ID_MASK: u32 = 0x3ff;
/// The bit of `core_control` that starts the core.
pub const CORE_START: u32 = 1;
/// The bit of `core_control` that the initialization clears.
pub const CORE_CONTROL_BIT1: u32 = 1 << 1;
/// The bit of `window_control` that puts the windows into effect.
pub const WINDOWS_ENABLE: u32 = 1;
/// The value of `timer_divider` for a clock of 1 MHz.
pub const TIMER_DIVIDER_1MHZ: u32 = 250;
/// The bit of timer 2 in `timer_status` and `timer_irq_mask`.
pub const TIMER2_BIT: u32 = 1 << 2;
/// The lowest bit of the mode of timer 2 in `timer_mode`.
pub const TIMER2_MODE_SHIFT: u32 = 6;
/// The mask of the mode of timer 2 in `timer_mode`.
pub const TIMER2_MODE_MASK: u32 = 0x7 << TIMER2_MODE_SHIFT;
/// The mode the stock firmware gives timer 2 for the adaptation of the receivers.
pub const TIMER2_MODE_DFE: u32 = 4;
/// The bit of `timer_reload` that starts the timer.
pub const TIMER_RELOAD_START: u32 = 1 << 31;
/// The bit of `dma_command` that is set while the engine works.
pub const DMA_BUSY: u32 = 1 << 1;
/// The operation of `dma_command` that fills the destination with the pattern.
pub const DMA_FILL: u32 = 0x72 << 24;

/// A core of the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum CoreId {
    /// The I/O processor.
    Iop = 0,
    /// The first application processor, the one that boots.
    Aap1 = 2,
    /// The second application processor.
    Aap2 = 4,
}

impl CoreId {
    /// Returns the core a value of `core_id` names, or `None` when no core has the number.
    pub const fn from_register(value: u32) -> Option<Self> {
        match value & CORE_ID_MASK {
            0 => Some(Self::Iop),
            2 => Some(Self::Aap1),
            4 => Some(Self::Aap2),
            _ => None,
        }
    }

    /// Returns the address of the MBIC of the core in the common window.
    pub const fn mbic_address(self) -> u32 {
        match self {
            Self::Iop => addr::MBIC_IOP,
            Self::Aap1 => addr::MBIC_AAP1,
            Self::Aap2 => addr::MBIC_AAP2,
        }
    }
}

/// An interrupt source of the MBIC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq(pub u8);

/// The place of a field in an array of registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Field {
    /// The index of the register.
    pub word: usize,
    /// The number of the lowest bit.
    pub shift: u32,
}

impl Irq {
    /// The high-resolution timer.
    pub const HR_TIMER: Self = Self(0);
    /// The tick of `CP0 Compare`.
    pub const CP0_COMPARE: Self = Self(2);
    /// The first UART.
    pub const UART0: Self = Self(8);
    /// The second UART.
    pub const UART1: Self = Self(9);

    /// Returns the bit of `irq_enable` that belongs to the source.
    pub const fn enable_bit(self) -> Field {
        Field { word: self.0 as usize / 32, shift: self.0 as u32 % 32 }
    }

    /// Returns the 4-bit field of `irq_level` that belongs to the source; only sources 1 to 32 have one.
    pub const fn level_field(self) -> Option<Field> {
        match self.0 {
            1..=32 => Some(Field { word: (self.0 as usize - 1) / 8, shift: (self.0 as u32 - 1) % 8 * 4 }),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{CoreId, Field, Irq, RegisterBlock, Window};

    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! { Window, size 0xc, limit: 0x0, base: 0x4, enable: 0x8 }
        assert_layout! {
            RegisterBlock, size 0x478,
            core_id: 0x000, core_control: 0x004, windows: 0x014, memory_windows: 0x074, setup_0a4: 0x0a4,
            setup_0a8: 0x0a8, setup_0ac: 0x0ac, setup_0b0: 0x0b0, msi_window_hi: 0x0b4, msi_window_lo: 0x0b8,
            setup_0c0: 0x0c0, setup_0c8: 0x0c8, window_control: 0x104, nmi_vector: 0x118, error_state: 0x11c,
            error_mask: 0x120, error_status: 0x124, error_mask_128: 0x128, timer_divider: 0x140, timer_mode: 0x144,
            timer_status: 0x148, timer_irq_mask: 0x14c, timer_reload: 0x150, dma_length: 0x180,
            dma_address_184: 0x184, dma_source: 0x188, dma_destination_hi: 0x18c,
            dma_destination_lo: 0x190, dma_command: 0x194, error_state_198: 0x198, error_state_19c: 0x19c,
            irq_state: 0x400, irq_state_410: 0x410, ipi_request: 0x418, ipi_request_41c: 0x41c, irq_level: 0x420,
            irq_setup_430: 0x430, irq_setup_434: 0x434, irq_group_level: 0x438, irq_enable: 0x458,
        }
    }

    #[test]
    fn the_core_number_is_the_low_ten_bits() {
        assert_eq!(CoreId::from_register(0x000f_0002), Some(CoreId::Aap1));
        assert_eq!((CoreId::from_register(0), CoreId::from_register(4)), (Some(CoreId::Iop), Some(CoreId::Aap2)));
        assert_eq!((CoreId::from_register(1), CoreId::from_register(0x202)), (None, None));
    }

    #[test]
    fn every_source_has_its_enable_bit() {
        for (irq, word, shift) in [(0, 0, 0), (31, 0, 31), (32, 1, 0), (255, 7, 31)] {
            assert_eq!(Irq(irq).enable_bit(), Field { word, shift }, "{irq}");
        }
    }

    #[test]
    fn only_sources_1_to_32_have_a_level() {
        for (irq, word, shift) in [(1, 0, 0), (8, 0, 28), (9, 1, 0), (32, 3, 28)] {
            assert_eq!(Irq(irq).level_field(), Some(Field { word, shift }), "{irq}");
        }
        assert_eq!((Irq(0).level_field(), Irq(33).level_field()), (None, None));
    }
}
