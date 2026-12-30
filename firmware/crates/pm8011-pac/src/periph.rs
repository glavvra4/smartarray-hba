//! The blocks at their addresses: the only place that makes a reference to a device out of a number.
//!
//! The functions are safe and may be called more than once: a block is reached through shared references only, and its
//! cells do volatile accesses. They do not order accesses from an interrupt handler or another core; a driver does.

// An address becomes a reference here.
#![allow(unsafe_code)]

use core::slice;

use crate::mbic::CoreId;
use crate::mmio::{ReadWrite, WriteOnly};
use crate::pcie::{QueueId, QueueOp, QueuePort};
use crate::sas::PhyId;
use crate::{addr, ddr, gpio, gsm, handoff, mailbox, mbic, pcie, sas, spc, timer, twi, uart};

/// Returns the block of type `B` at `address`.
///
/// # Safety
///
/// `address` is a kseg1 address where the PM8011 has registers or shared memory laid out as `B`.
unsafe fn block<B>(address: u32) -> &'static B {
    // SAFETY: the caller guarantees the address. kseg1 needs no translation, the blocks are aligned to a word and never
    // go away, and every field a user reaches is a cell, so aliases are allowed.
    unsafe { &*(address as usize as *const B) }
}

/// Returns the top-level control.
pub fn spc() -> &'static spc::RegisterBlock {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::SPC) }
}

/// Returns the MBIC of the core that runs the call.
pub fn mbic() -> &'static mbic::RegisterBlock {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::MBIC_LOCAL) }
}

/// Returns the MBIC of a core through the common window.
pub fn mbic_of(core: CoreId) -> &'static mbic::RegisterBlock {
    // SAFETY: the address belongs to the type.
    unsafe { block(core.mbic_address()) }
}

/// Returns the start-up mailbox as core 2 sees it.
pub fn boot_mailbox() -> &'static mailbox::Mailbox {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::BOOT_MAILBOX) }
}

/// Returns what the ILA leaves for the firmware, as core 2 sees it.
pub fn ila_handoff() -> &'static handoff::HandoffBlock {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::ILA_HANDOFF) }
}

/// Returns a UART.
pub fn uart(port: uart::Port) -> &'static uart::RegisterBlock {
    // SAFETY: the address belongs to the type.
    unsafe { block(port.address()) }
}

/// Returns the general-purpose pins.
pub fn gpio() -> &'static gpio::RegisterBlock {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::GPIO) }
}

/// Returns the two-wire interfaces.
pub fn twi() -> &'static twi::RegisterBlock {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::TWI) }
}

/// Returns the high-resolution timer as core 2 sees it.
pub fn hr_timer() -> &'static timer::RegisterBlock {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::HR_TIMER_AAP1) }
}

/// Returns the DDR2 controller.
pub fn ddr_controller() -> &'static ddr::ControllerRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::DMC) }
}

/// Returns the DDR2 PHY.
pub fn ddr_phy() -> &'static ddr::PhyRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::DDR_PHY) }
}

/// Returns a parameter register of the DDR2, or `None` when [`ddr::is_tunable`] refuses the address.
pub fn ddr_parameter(address: u32) -> Option<&'static ReadWrite<u32>> {
    // SAFETY: the function accepts only aligned addresses of registers that are read and written.
    ddr::is_tunable(address).then(|| unsafe { block(address) })
}

/// Returns the configuration space and the port logic of the PCIe core.
pub fn pcie_dbi() -> &'static pcie::DbiRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::PCIE_DBI) }
}

/// Returns the wrapper of the PCIe core.
pub fn pcie_wrapper() -> &'static pcie::WrapperRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::PCIE_WRAPPER) }
}

/// Returns the scatter/gather DMA engine.
pub fn bdma() -> &'static pcie::BdmaRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::BDMA) }
}

/// Returns the port for an operation of a hardware queue.
pub fn gsm_queue(queue: QueueId, op: QueueOp) -> &'static QueuePort {
    // SAFETY: the address belongs to the type.
    unsafe { block(pcie::gsm_queue_addr(queue, op)) }
}

/// Returns the register that frames an access of several words to a hardware queue, see [`pcie::QueueFrame`].
pub fn queue_frame() -> &'static WriteOnly<u32> {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::QUEUE_FRAME) }
}

/// Returns a register of the PCIe SERDES, or `None` when [`pcie::is_serdes_parameter`] refuses the address.
pub fn pcie_serdes_parameter(address: u32) -> Option<&'static ReadWrite<u32>> {
    // SAFETY: the function accepts only aligned addresses of registers that are read and written.
    pcie::is_serdes_parameter(address).then(|| unsafe { block(address) })
}

/// Returns `N` words of the shared SRAM from an offset; a range outside of it does not compile.
///
/// Who owns the words is for the caller to know: the memory has no allocator.
pub fn gsm_words<const OFFSET: u32, const N: usize>() -> &'static [ReadWrite<u32>; N] {
    const {
        assert!(OFFSET.is_multiple_of(4), "the offset is not aligned to a word");
        assert!(OFFSET as u64 + 4 * N as u64 <= addr::GSM_SIZE as u64, "the range is not in the GSM");
    }
    // SAFETY: the range is aligned and in the SRAM, where any word may be read and written.
    unsafe { block(addr::GSM + OFFSET) }
}

/// Returns words of the GSM from an offset, or `None` when [`gsm::is_memory`] refuses the range.
///
/// Who owns the words is for the caller to know, as with [`gsm_words`].
pub fn gsm_range(offset: u32, words: usize) -> Option<&'static [ReadWrite<u32>]> {
    let start = (addr::GSM + offset) as usize as *const ReadWrite<u32>;
    // SAFETY: the function accepts only aligned ranges of memory, where any word may be read and written. The memory
    // never goes away, and its words are cells, so aliases are allowed.
    gsm::is_memory(offset, words).then(|| unsafe { slice::from_raw_parts(start, words) })
}

/// Returns the cached address of an entry of the IOST, or `None` for a number above the table.
pub const fn iost_entry_addr(index: u16) -> Option<u32> {
    if (index as usize) < addr::GSM_IOST_COUNT {
        Some(addr::GSM_IOST_CACHED + index as u32 * addr::GSM_IOST_STRIDE)
    } else {
        None
    }
}

/// Returns the words of an entry of the IOST, or `None` for a number above the table.
///
/// The table is in the bank 2 of the high GSM and is accessed through kseg0, unlike every other block here. The caller
/// keeps the data cache in step with the hardware: it writes the lines back after a write and drops them before a
/// read. The address of the lines is [`iost_entry_addr`].
pub fn iost_entry(index: u16) -> Option<&'static [ReadWrite<u32>; (addr::GSM_IOST_STRIDE / 4) as usize]> {
    let address = iost_entry_addr(index)?;
    // SAFETY: the address is that of a whole entry in the table. kseg0 needs no translation, the entry is aligned to
    // 64 bytes and never goes away, and its words are cells, so aliases are allowed.
    Some(unsafe { &*(address as usize as *const [ReadWrite<u32>; (addr::GSM_IOST_STRIDE / 4) as usize]) })
}

/// Returns the configuration of the queue controller.
pub fn gsm_config() -> &'static gsm::ConfigRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::GSM_CONFIG) }
}

/// Returns the memory that defines the rings of the hardware queues.
pub fn gsm_rings() -> &'static gsm::RingRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::GSM_RINGS) }
}

/// Returns the cells where the queues that are not used point.
pub fn gsm_sink() -> &'static [ReadWrite<u32>; gsm::SINK_WORDS] {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::GSM_SINK) }
}

/// Returns an analog register of the SAS block, or `None` when [`sas::is_analog_parameter`] refuses the address.
pub fn sas_parameter(address: u32) -> Option<&'static ReadWrite<u32>> {
    // SAFETY: the function accepts only aligned addresses of registers that are read and written.
    sas::is_analog_parameter(address).then(|| unsafe { block(address) })
}

/// Returns the common SAS registers.
pub fn sas() -> &'static sas::GlobalRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::SAS_GLOBAL) }
}

/// Returns the common HSST registers.
pub fn hsst() -> &'static sas::HsstRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(addr::HSST_GLOBAL) }
}

/// Returns the SERDES registers of a PHY.
pub fn serdes(phy: PhyId) -> &'static sas::SerdesRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(phy.serdes_address()) }
}

/// Returns the registers of a PHY.
pub fn sas_phy(phy: PhyId) -> &'static sas::PhyRegisters {
    // SAFETY: the address belongs to the type.
    unsafe { block(phy.address()) }
}

#[cfg(test)]
mod tests {
    use super::iost_entry_addr;

    #[test]
    fn an_entry_of_the_iost_is_cached_and_in_the_table() {
        for (index, address) in
            [(0, Some(0x9c64_0000)), (1, Some(0x9c64_0040)), (1023, Some(0x9c64_ffc0)), (1024, None), (u16::MAX, None)]
        {
            assert_eq!(iost_entry_addr(index), address, "{index}");
        }
    }
}
