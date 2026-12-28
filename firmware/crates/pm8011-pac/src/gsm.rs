//! The queue controller of the GSM: its configuration, the descriptors of the rings and the memory behind them.
//!
//! Source: `re/registers/pm8011-pcie-dma.md`, 4.3. The ports of the queues are in [`crate::pcie`].

use crate::addr;
use crate::mmio::{ReadWrite, gap};

/// The number of hardware queues.
pub const QUEUES: usize = 128;
/// The cells of 8 bytes that the rings share; the ones above are the sink.
pub const RING_CELLS: u16 = 0x3ff0;
/// The lowest depth of a ring; the stock firmware refuses 1 to 7.
pub const MIN_RING_DEPTH: u16 = 8;
/// The highest depth of a ring.
pub const MAX_RING_DEPTH: u16 = 0xfff;
/// The number of words in the sink at [`crate::addr::GSM_SINK`].
pub const SINK_WORDS: usize = 32;

/// A register of 32 bits that takes 8 bytes of the address space.
#[repr(C)]
pub struct WideRegister {
    /// The register.
    pub word: ReadWrite<u32>,
    _high: u32,
}

/// The configuration of the queue controller at [`crate::addr::GSM_CONFIG`].
#[repr(C)]
pub struct ConfigRegisters {
    /// Bit 0 is the inverse of bit 0 of [`crate::spc::RegisterBlock::setup_028`]; the meaning is not established.
    pub setup_000: ReadWrite<u32>,
    _gap004: [u32; gap(0x04, 0x10)],
    /// The errors of the events `0x80` and `0x40`, the mask `0x1f`; writing ones clears them.
    pub memory_errors: [WideRegister; 2],
    /// The interrupt enable bits of `memory_errors`.
    pub memory_error_enable: [WideRegister; 2],
    _gap030: [u32; gap(0x30, 0x58)],
    /// The errors of the events `0x100`, `0x200` and `0x400`, 24 bits each; writing ones clears them.
    pub access_errors: [WideRegister; 3],
    /// The interrupt enable bits of `access_errors`.
    pub access_error_enable: [WideRegister; 3],
    _gap088: [u32; gap(0x88, 0x90)],
    /// The errors of the event `0x800`, the mask `0x1f_0000`.
    pub errors_090: WideRegister,
    /// The interrupt enable bits of `errors_090`.
    pub error_enable_098: WideRegister,
    /// The errors of the event `0x1000`, 24 bits.
    pub errors_0a0: WideRegister,
    /// The interrupt enable bits of `errors_0a0`.
    pub error_enable_0a8: WideRegister,
    /// The end of the used interrupt vectors.
    pub vector_limit: ReadWrite<u32>,
    _gap0b4: [u32; gap(0xb4, 0x800)],
    /// The sources of each interrupt vector, three fields of 10 bits.
    pub vectors: [WideRegister; 0x88],
    _gapc40: [u32; gap(0xc40, 0x1000)],
    /// The state of each ring: bit `8 * op` is set while the operation has no element.
    pub ring_state: [WideRegister; QUEUES],
    _gap1400: [u32; gap(0x1400, 0x1800)],
    /// The errors of each ring, bit `8 * op`; writing ones clears them.
    pub ring_errors: [WideRegister; QUEUES],
    _gap1c00: [u32; gap(0x1c00, 0x2000)],
    /// The interrupt enable bits of `ring_errors`.
    pub ring_error_enable: [WideRegister; QUEUES],
}

/// The memory that defines the rings, at [`crate::addr::GSM_RINGS`]; the second index is the operation.
#[repr(C)]
pub struct RingRegisters {
    /// The state of every operation; the setup writes 0.
    pub state: [[WideRegister; 4]; QUEUES],
    /// The read pointer in bits 13:0 and the write pointer in bits 29:16 of every operation.
    pub pointers: [[WideRegister; 4]; QUEUES],
    /// The place of every ring, see [`RingDescriptor`].
    pub descriptors: [WideRegister; QUEUES],
}

/// The place of a ring: the first cell in bits 13:0 and the depth in bits 27:16.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingDescriptor(u32);

impl RingDescriptor {
    /// The descriptor of a queue that is not used: it points to the sink.
    pub const DISABLED: Self = Self(0x0010_3ff0);

    /// Returns the descriptor of a ring, `None` for a wrong depth or a ring that does not fit below the sink.
    pub fn new(base: u16, depth: u16) -> Option<Self> {
        let is_deep = (MIN_RING_DEPTH..=MAX_RING_DEPTH).contains(&depth);
        let fits = u32::from(base) + u32::from(depth) <= u32::from(RING_CELLS);
        (is_deep && fits).then_some(Self((u32::from(depth) << 16) | u32::from(base)))
    }

    /// Returns the value of the register.
    pub const fn raw(self) -> u32 {
        self.0
    }

    /// Returns the number of the first cell.
    pub const fn base(self) -> u16 {
        (self.0 & 0x3fff) as u16
    }

    /// Returns the number of cells.
    pub const fn depth(self) -> u16 {
        ((self.0 >> 16) & 0xfff) as u16
    }
}

/// Returns whether words from an offset in the GSM are memory: the SRAM or the table of the IOST.
pub const fn is_memory(offset: u32, words: usize) -> bool {
    let end = offset as u64 + 4 * words as u64;
    let is_sram = end <= addr::GSM_SIZE as u64;
    let is_iost = offset >= addr::GSM_IOST && end <= (addr::GSM_IOST + addr::GSM_IOST_SIZE) as u64;
    offset.is_multiple_of(4) && (is_sram || is_iost)
}

#[cfg(test)]
mod tests {
    use super::{ConfigRegisters, RingDescriptor, RingRegisters, WideRegister, is_memory};

    #[test]
    fn the_layout_of_the_configuration_matches_the_specification() {
        assert_layout! { WideRegister, size 0x8, word: 0x0 }
        assert_layout! {
            ConfigRegisters, size 0x2400,
            setup_000: 0x000, memory_errors: 0x010, memory_error_enable: 0x020, access_errors: 0x058,
            access_error_enable: 0x070, errors_090: 0x090, error_enable_098: 0x098, errors_0a0: 0x0a0,
            error_enable_0a8: 0x0a8, vector_limit: 0x0b0, vectors: 0x800, ring_state: 0x1000, ring_errors: 0x1800,
            ring_error_enable: 0x2000,
        }
    }

    #[test]
    fn the_layout_of_the_rings_matches_the_specification() {
        assert_layout! { RingRegisters, size 0x2400, state: 0x0000, pointers: 0x1000, descriptors: 0x2000 }
    }

    #[test]
    fn a_descriptor_has_the_depth_above_the_base() {
        let host = RingDescriptor::new(0x0450, 0x0400).unwrap();
        assert_eq!((host.raw(), host.base(), host.depth()), (0x0400_0450, 0x0450, 0x0400));
        let disabled = RingDescriptor::DISABLED;
        assert_eq!((disabled.base(), disabled.depth()), (0x3ff0, 0x10));
    }

    #[test]
    fn a_ring_is_deep_enough_and_ends_below_the_sink() {
        for (base, depth, is_right) in [
            (0, 7, false),
            (0, 8, true),
            (0, 0xfff, true),
            (0, 0x1000, false),
            (0x3fe8, 8, true),
            (0x3fe9, 8, false),
            (0xffff, 0xfff, false),
        ] {
            assert_eq!(RingDescriptor::new(base, depth).is_some(), is_right, "{base:#x}, {depth:#x}");
        }
    }

    #[test]
    fn only_the_sram_and_the_iost_are_memory() {
        for (offset, words, is_right) in [
            (0, 0x4_0000, true),
            (0xf_fffc, 1, true),
            (0xf_fffc, 2, false),
            (0x24_0000, 0x4000, true),
            (0x24_0000, 0x4001, false),
            (0x23_fffc, 2, false),
            (0x1001, 1, false),
        ] {
            assert_eq!(is_memory(offset, words), is_right, "{offset:#x}, {words:#x}");
        }
    }
}
