//! The address map: the only place that knows where a block or a memory is.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, sections 3 and 4. Device addresses are given in kseg1 (uncached),
//! as the stock firmware uses them.

/// The size of the physical space that kseg0 and kseg1 map.
const UNMAPPED_SIZE: u32 = 0x2000_0000;
/// The start of kseg0, the cached unmapped segment.
const KSEG0: u32 = 0x8000_0000;
/// The start of kseg1, the uncached unmapped segment.
const KSEG1: u32 = 0xa000_0000;
/// The first address after kseg1.
const KSEG2: u32 = 0xc000_0000;

/// Returns the cached address of a physical one, or `None` above the 512 MiB that kseg0 maps.
pub const fn kseg0(phys: u32) -> Option<u32> {
    if phys < UNMAPPED_SIZE { Some(KSEG0 + phys) } else { None }
}

/// Returns the uncached address of a physical one, or `None` above the 512 MiB that kseg1 maps.
pub const fn kseg1(phys: u32) -> Option<u32> {
    if phys < UNMAPPED_SIZE { Some(KSEG1 + phys) } else { None }
}

/// Returns the physical address of a kseg0 or kseg1 one, or `None` for an address the TLB translates.
pub const fn phys(vma: u32) -> Option<u32> {
    if vma >= KSEG0 && vma < KSEG2 { Some(vma & (UNMAPPED_SIZE - 1)) } else { None }
}

/// The physical address of the DDR2.
pub const DDR2_PHYS: u32 = 0;
/// The uncached address of the DDR2.
pub const DDR2_UNCACHED: u32 = 0xa000_0000;
/// The distance from the cached address of a memory in kseg0 to its uncached one in kseg1.
pub const UNCACHED_OFFSET: u32 = KSEG1 - KSEG0;
/// The uncached address of the flash.
pub const FLASH: u32 = 0xb800_0000;
/// The size of the flash: two images.
pub const FLASH_SIZE: u32 = 0x80_0000;

/// The shared SRAM (GSM) as core 2 sees it, uncached. BAR0 of the host starts at the same byte.
pub const GSM: u32 = 0xbc40_0000;
/// The size of the part of the GSM that the stock firmware uses as memory.
pub const GSM_SIZE: u32 = 0x10_0000;
/// The offset of the table of the IOST in the GSM (`re/registers/pm8011-sas-phy.md`, 7.3).
pub const GSM_IOST: u32 = 0x24_0000;
/// The size of the table of the IOST.
pub const GSM_IOST_SIZE: u32 = 0x1_0000;
/// The distance between two entries of the IOST in bytes.
pub const GSM_IOST_STRIDE: u32 = 0x40;
/// The number of entries in the IOST.
pub const GSM_IOST_COUNT: usize = (GSM_IOST_SIZE / GSM_IOST_STRIDE) as usize;
/// The cached address of the table of the IOST as core 2 sees it.
///
/// The table is in the bank 2 of the high GSM. The stock firmware reaches that bank through kseg0 only, with explicit
/// operations on the data cache; on a live P212 an entry written through kseg1 did not read back.
pub const GSM_IOST_CACHED: u32 = GSM - UNCACHED_OFFSET + GSM_IOST;

const _: () = assert!(GSM_IOST_CACHED == 0x9c64_0000);
const _: () = assert!(matches!(phys(GSM_IOST_CACHED), Some(0x1c64_0000)));

/// What the devices add to an offset in the GSM.
pub const GSM_DEVICE_OFFSET: u32 = 0x40_0000;
/// The start-up mailbox in the shared SRAM, as core 2 sees it.
pub const BOOT_MAILBOX: u32 = 0xbc40_0400;
/// What the ILA leaves for the firmware in the shared SRAM, as core 2 sees it.
pub const ILA_HANDOFF: u32 = 0xbc4f_ff80;
/// The high-resolution timer as core 0 (IOP) sees it.
pub const HR_TIMER_IOP: u32 = 0xb8a1_0000;
/// The high-resolution timer as core 2 (AAP1) sees it.
pub const HR_TIMER_AAP1: u32 = 0xbfc1_0000;
/// The high-resolution timer as core 4 (AAP2) sees it.
pub const HR_TIMER_AAP2: u32 = 0xbc81_0000;
/// The MBIC of the core that makes the access.
pub const MBIC_LOCAL: u32 = 0xbca0_0000;
/// The register that frames an access of several words to a hardware queue.
pub const QUEUE_FRAME: u32 = 0xbca1_0000;
/// The top-level control block (SPC).
pub const SPC: u32 = 0xbf80_0000;
/// The scatter/gather DMA engine.
pub const BDMA: u32 = 0xbf81_0000;
/// The DDR2 controller.
pub const DMC: u32 = 0xbf81_1000;
/// The DDR2 PHY.
pub const DDR_PHY: u32 = 0xbf81_2000;
/// The PCIe wrapper: doorbells, events, address translation.
pub const PCIE_WRAPPER: u32 = 0xbf81_3000;
/// The SERDES of the PCIe lanes; the registers of lane `n` are at `0x100 * (n + 1)`.
pub const PCIE_SERDES: u32 = 0xbf81_4000;
/// The configuration space and the port logic of the PCIe core.
pub const PCIE_DBI: u32 = 0xbf81_8000;
/// The common SAS registers.
pub const SAS_GLOBAL: u32 = 0xbf82_0000;
/// The SERDES registers of PHY 0.
pub const SERDES: u32 = 0xbf82_0100;
/// The distance between the SERDES registers of two PHYs.
pub const SERDES_STRIDE: u32 = 0x100;
/// The common HSST registers.
pub const HSST_GLOBAL: u32 = 0xbf82_1000;
/// The registers of PHY 0.
pub const SAS_PHY: u32 = 0xbf83_0000;
/// The distance between the registers of two PHYs.
pub const SAS_PHY_STRIDE: u32 = 0x4000;
/// The MBIC of core 0 (IOP) in the common window.
pub const MBIC_IOP: u32 = 0xbf86_0000;
/// The MBIC of core 2 (AAP1) in the common window.
pub const MBIC_AAP1: u32 = 0xbf87_0000;
/// The MBIC of core 4 (AAP2) in the common window.
pub const MBIC_AAP2: u32 = 0xbf88_0000;
/// The two-wire interfaces.
pub const TWI: u32 = 0xbf89_0000;
/// The general-purpose pins.
pub const GPIO: u32 = 0xbf89_0100;
/// The first UART.
pub const UART0: u32 = 0xbf89_1400;
/// The second UART.
pub const UART1: u32 = 0xbf89_1800;
/// The last cells of the rings, where the queues that are not used point.
pub const GSM_SINK: u32 = 0xbfe9_ff80;
/// The memory that defines the rings of the hardware queues.
pub const GSM_RINGS: u32 = 0xbfea_0000;
/// The hardware queues of the GSM.
pub const GSM_QUEUES: u32 = 0xbfea_8000;
/// The configuration of the queue controller.
pub const GSM_CONFIG: u32 = 0xbff0_0000;

#[cfg(test)]
mod tests {
    use super::{UART0, kseg0, kseg1, phys};

    #[test]
    fn the_unmapped_segments_cover_the_low_512_mib() {
        assert_eq!((kseg0(0), kseg1(0)), (Some(0x8000_0000), Some(0xa000_0000)));
        assert_eq!((kseg0(0x1fff_ffff), kseg1(0x1fff_ffff)), (Some(0x9fff_ffff), Some(0xbfff_ffff)));
        assert_eq!((kseg0(0x2000_0000), kseg1(0x2000_0000)), (None, None));
    }

    #[test]
    fn only_an_unmapped_address_has_a_physical_one() {
        assert_eq!(phys(UART0), Some(0x1f89_1400));
        assert_eq!((phys(0x8000_0000), phys(0xbfff_ffff)), (Some(0), Some(0x1fff_ffff)));
        assert_eq!((phys(0x7fff_ffff), phys(0xc000_0000), phys(0xe000_0000)), (None, None, None));
    }
}
