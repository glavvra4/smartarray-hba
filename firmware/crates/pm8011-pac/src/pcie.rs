//! The host side: the PCIe core, its wrapper, the BDMA engine and the hardware queues of the GSM.
//!
//! Source: `re/registers/pm8011-pcie-dma.md`, 1 and 3 to 6.

use crate::addr;
use crate::mmio::{ReadOnly, ReadWrite, gap};
use crate::sas::PhyId;

/// The configuration space and the port logic of the PCIe core (DBI) at [`crate::addr::PCIE_DBI`]; 3.1.
#[repr(C)]
pub struct DbiRegisters {
    /// The device ID above the vendor ID.
    pub id: ReadWrite<u32>,
    /// The status above the command.
    pub command_status: ReadWrite<u32>,
    /// The class above the revision.
    pub class_revision: ReadWrite<u32>,
    _gap00c: [u32; gap(0x0c, 0x10)],
    /// The attributes of BAR0 to BAR5.
    pub bars: [ReadWrite<u32>; 6],
    _gap028: [u32; gap(0x28, 0x2c)],
    /// The subsystem ID above the subsystem vendor ID.
    pub subsystem: ReadWrite<u32>,
    /// The BAR of the expansion ROM.
    pub expansion_rom: ReadWrite<u32>,
    _gap034: [u32; gap(0x34, 0x40)],
    /// The power management capability.
    pub pm_capability: ReadWrite<u32>,
    /// The power management control: the power state.
    pub pm_control: ReadWrite<u32>,
    _gap048: [u32; gap(0x48, 0x50)],
    /// The MSI capability, see [`MSI_ENABLED`].
    pub msi_capability: ReadWrite<u32>,
    _gap054: [u32; gap(0x54, 0x7c)],
    /// The link capabilities.
    pub link_capabilities: ReadWrite<u32>,
    /// The link status above the link control, see [`LinkStatus`].
    pub link_control_status: ReadWrite<u32>,
    _gap084: [u32; gap(0x84, 0xac)],
    /// The MSI-X capability, see [`MSIX_ENABLED`].
    pub msix_capability: ReadWrite<u32>,
    _gap0b0: [u32; gap(0xb0, 0x70c)],
    /// Port logic: the ILA sets the low byte to 1.
    pub port_logic_70c: ReadWrite<u32>,
    _gap710: [u32; gap(0x710, 0x728)],
    /// Port logic: the state of the LTSSM, see [`LTSSM_MASK`].
    pub ltssm: ReadOnly<u32>,
    /// Port logic: the state of the link, see [`LINK_UP`].
    pub link_state: ReadOnly<u32>,
    _gap730: [u32; gap(0x730, 0x1010)],
    /// The masks that size BAR0 to BAR5.
    pub bar_masks: [ReadWrite<u32>; 6],
    _gap1028: [u32; gap(0x1028, 0x1030)],
    /// The mask that sizes the expansion ROM.
    pub expansion_rom_mask: ReadWrite<u32>,
}

/// The bit of `msi_capability` the host sets to enable MSI.
pub const MSI_ENABLED: u32 = 1 << 16;
/// The bit of `msix_capability` the host sets to enable MSI-X.
pub const MSIX_ENABLED: u32 = 1 << 31;
/// The mask of the state in `ltssm`.
pub const LTSSM_MASK: u32 = 0x3f;
/// The state of the LTSSM of a working link.
pub const LTSSM_L0: u32 = 0x11;
/// The bit of `link_state` that is set while the link is up.
pub const LINK_UP: u32 = 1 << 4;

/// The negotiated link, the upper half of `link_control_status`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkStatus {
    /// The speed: 1 is 2.5 GT/s, 2 is 5 GT/s.
    pub speed: u32,
    /// The number of lanes, 0 without a link.
    pub width: u32,
}

impl LinkStatus {
    /// Splits a value of `link_control_status`.
    pub const fn from_register(value: u32) -> Self {
        Self { speed: (value >> 16) & 0xf, width: (value >> 20) & 0x3f }
    }
}

/// The address of a queue on the AXI bus.
#[repr(C)]
pub struct AxiAddress {
    /// The low word.
    pub lo: ReadWrite<u32>,
    /// The high word.
    pub hi: ReadWrite<u32>,
}

/// The wrapper of the PCIe core at [`crate::addr::PCIE_WRAPPER`]; 3.2 and 3.3.
#[repr(C)]
pub struct WrapperRegisters {
    /// The control bits around a reset.
    pub control: ReadWrite<u32>,
    _gap004: [u32; gap(0x04, 0x18)],
    /// The ILA writes `0x119`; the meaning is not established.
    pub setup_018: ReadWrite<u32>,
    _gap01c: [u32; gap(0x1c, 0x30)],
    /// The interrupt enable bits of the inbound doorbell.
    pub doorbell_enable: ReadWrite<u32>,
    /// The pending bits of the inbound doorbell; writing ones clears them.
    pub doorbell_pending: ReadWrite<u32>,
    _gap038: [u32; gap(0x38, 0x40)],
    /// The mask of the events.
    pub event_mask: ReadWrite<u32>,
    /// The events; writing ones clears them.
    pub event_status: ReadWrite<u32>,
    /// The mask of the first group of errors.
    pub error1_mask: ReadWrite<u32>,
    /// The first group of errors; writing ones clears them.
    pub error1_status: ReadWrite<u32>,
    _gap050: [u32; gap(0x50, 0x70)],
    /// The mask of the second group of errors.
    pub error2_mask: ReadWrite<u32>,
    /// The second group of errors.
    pub error2_status: ReadWrite<u32>,
    /// The mask of the third group of errors.
    pub error3_mask: ReadWrite<u32>,
    /// The third group of errors.
    pub error3_status: ReadWrite<u32>,
    _gap080: [u32; gap(0x80, 0x100)],
    /// Outbound windows: the low words of the AXI addresses.
    pub outbound_axi_lo: [ReadWrite<u32>; 4],
    /// Outbound windows: the high words of the AXI addresses.
    pub outbound_axi_hi: [ReadWrite<u32>; 4],
    /// Outbound windows: the low words of the PCI addresses.
    pub outbound_pci_lo: [ReadWrite<u32>; 4],
    /// Outbound windows: the high words of the PCI addresses.
    pub outbound_pci_hi: [ReadWrite<u32>; 4],
    /// Outbound windows: the low words of the masks; bit 0 enables the window.
    pub outbound_mask_lo: [ReadWrite<u32>; 4],
    /// Outbound windows: the high words of the masks.
    pub outbound_mask_hi: [ReadWrite<u32>; 4],
    /// Outbound windows: the attributes.
    pub outbound_attributes: [ReadWrite<u32>; 4],
    /// The AXI address where a write makes an MSI.
    pub msi_window: AxiAddress,
    _gap178: [u32; gap(0x178, 0x200)],
    /// Inbound windows: the low words of the masks with the flags.
    pub inbound_mask_lo: [ReadWrite<u32>; 4],
    /// Inbound windows: the high words of the masks.
    pub inbound_mask_hi: [ReadWrite<u32>; 4],
    _gap220: [u32; gap(0x220, 0x250)],
    /// Inbound windows: the low words of the AXI addresses.
    pub inbound_axi_lo: [ReadWrite<u32>; 4],
    /// Inbound windows: the high words of the AXI addresses.
    pub inbound_axi_hi: [ReadWrite<u32>; 4],
    /// The window of the expansion ROM: the mask.
    pub expansion_rom_mask: ReadWrite<u32>,
    /// The window of the expansion ROM: the AXI address.
    pub expansion_rom_axi: AxiAddress,
    _gap27c: [u32; gap(0x27c, 0x2a0)],
    /// AAP1 writes `0x2_0000`; the meaning is not established.
    pub setup_2a0: ReadWrite<u32>,
    _gap2a4: [u32; gap(0x2a4, 0x300)],
    /// The queues of the I2O ports: inbound free, inbound post, outbound post, outbound free.
    pub i2o_queues: [AxiAddress; 4],
    _gap320: [u32; gap(0x320, 0x334)],
    /// Opens the inbound port.
    pub inbound_control: ReadWrite<u32>,
    _gap338: [u32; gap(0x338, 0x35c)],
    /// The mask of the outbound doorbell (a hypothesis).
    pub outbound_doorbell_mask: ReadWrite<u32>,
    /// What the host reads at `BAR0 + 0xb0`: the readiness or the code of a fatal error.
    pub scratchpad: ReadWrite<u32>,
    /// What the host reads at `BAR0 + 0xb4`: the BAR of the configuration table.
    pub config_table_bar: ReadWrite<u32>,
    /// What the host reads at `BAR0 + 0xb8`: the offset of the configuration table.
    pub config_table_offset: ReadWrite<u32>,
    _gap36c: [u32; gap(0x36c, 0x3c0)],
    /// The delay of the interrupt coalescing.
    pub coalesce_delay: ReadWrite<u32>,
    /// All ones with coalescing, 0 without; the meaning is not established.
    pub coalesce_setup_3c4: ReadWrite<u32>,
}

/// The bit of `control` that AAP1 sets at the end of its start; the meaning is not established.
pub const CONTROL_START_DONE: u32 = 1 << 18;
/// The bit of `inbound_control` that lets the port take writes of the host.
pub const INBOUND_ENABLE: u32 = 1;
/// The bit of `inbound_control` that AAP1 clears before it sets [`INBOUND_ENABLE`].
pub const INBOUND_CLOSED: u32 = 1 << 2;
/// The value AAP1 writes to `setup_2a0`; the meaning is not established.
pub const SETUP_2A0: u32 = 0x2_0000;
/// The AXI address of `msi_window`: a write of 1 to its word `n` sends the interrupt vector `n`; 6.2.
pub const MSI_WINDOW: u64 = 0x1c0_0000_0000;

/// The upper half of a `scratchpad` value that reports a fatal error of the boot code.
pub const SCRATCHPAD_BOOT_FATAL: u32 = 0x009f_0000;

/// The mask and the status of a group of BDMA interrupts.
#[repr(C)]
pub struct BdmaInterrupts {
    /// The mask.
    pub mask: ReadWrite<u32>,
    /// The status.
    pub status: ReadWrite<u32>,
    _gap08: u32,
}

/// An arbitration group of the BDMA.
#[repr(C)]
pub struct BdmaGroup {
    /// The mask of the FIFOs in the group.
    pub fifo_mask: ReadWrite<u32>,
    /// The FIFOs whose configuration has bit 23.
    pub fifo_flags: ReadWrite<u32>,
    /// Bit 31 enables the group, bits 29:28 are its weight.
    pub weight: ReadWrite<u32>,
    _gap0c: u32,
}

/// The scatter/gather DMA engine at [`crate::addr::BDMA`]; 4.2.
#[repr(C)]
pub struct BdmaRegisters {
    /// The control and reset.
    pub control: ReadWrite<u32>,
    /// The configuration.
    pub config: ReadWrite<u32>,
    _gap008: [u32; gap(0x08, 0x10)],
    /// Bit 31 is set while the engine is busy.
    pub state: ReadOnly<u32>,
    _gap014: [u32; gap(0x14, 0x20)],
    /// The base of SG pool 1.
    pub pool1: AxiAddress,
    /// The base of SG pool 0, in the DDR2.
    pub pool0: AxiAddress,
    /// The base of SG pool 2, in the GSM.
    pub pool2: AxiAddress,
    /// The ILA writes `0x1_0004` and clears bit 2; the meaning is not established.
    pub setup_038: ReadWrite<u32>,
    /// The command that allocates an SG element, see [`SG_COMMAND_BUSY`].
    pub sg_command: ReadWrite<u32>,
    _gap040: [u32; gap(0x40, 0x70)],
    /// The common interrupt enable, bits 31:28.
    pub interrupt_enable: ReadWrite<u32>,
    _gap074: [u32; gap(0x74, 0x84)],
    /// The four groups of interrupts.
    pub interrupts: [BdmaInterrupts; 4],
    _gap0b4: [u32; gap(0xb4, 0x100)],
    /// The seven arbitration groups.
    pub groups: [BdmaGroup; 7],
    _gap170: [u32; gap(0x170, 0x200)],
    /// The configuration of the 32 input FIFOs.
    pub fifos: [ReadWrite<u32>; 32],
}

/// The bit of `state` that is set while the engine works.
pub const BDMA_BUSY: u32 = 1 << 31;
/// The value of `control` that resets the engine; 0 ends the reset.
pub const BDMA_CONTROL_RESET: u32 = 1;
/// The value of `control` that holds the engine during its setup: AAP1 writes it after the reset (`aap1.mem`
/// `0x9c614db0`) and takes it away when everything else is set up (`0x9c614eb4`).
pub const BDMA_CONTROL_HOLD: u32 = 0x80;
/// The field of `control` that the stock firmware sets to [`BDMA_CONTROL_MODE`] at the end.
pub const BDMA_CONTROL_MODE_MASK: u32 = 0x3 << 5;
/// The value of [`BDMA_CONTROL_MODE_MASK`].
pub const BDMA_CONTROL_MODE: u32 = 0x2 << 5;
/// The bits of `config` that enable groups of interrupts.
pub const BDMA_CONFIG_INTERRUPTS: u32 = (1 << 27) | (1 << 29) | (1 << 31);
/// The first value of `setup_038`.
pub const BDMA_SETUP_038: u32 = 0x1_0004;
/// The bit of `setup_038` that is cleared after the groups and the FIFOs are set up (`aap1.mem` `0x9c614e98`).
pub const BDMA_SETUP_038_START: u32 = 1 << 2;
/// The bit that AAP1 sets in `0xbf8100ac`, the `status` of the last of [`BdmaRegisters::interrupts`], before it lets the
/// engine go (`aap1.mem` `0x9c616834`); the meaning is not established.
pub const BDMA_STATUS3_ENABLE: u32 = 1 << 31;
/// The bit of [`BdmaGroup::weight`] that enables the group.
pub const BDMA_GROUP_ENABLE: u32 = 1 << 31;

/// The bit of `sg_command` that starts a command when written and is set while it runs.
pub const SG_COMMAND_BUSY: u32 = 1 << 24;

/// A hardware queue of the GSM; 4.3.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueId(u8);

impl QueueId {
    /// The queue of the host ports `BAR0 + 0x40` and `BAR0 + 0x44`.
    pub const HOST: Self = Self(9);
    /// The queue of the requests from the IOP to the SAS stack.
    pub const SAS_REQUEST: Self = Self(0x1c);
    /// The BDMA queue DDR2 → DDR2.
    pub const BDMA_DDR_TO_DDR: Self = Self(0x42);
    /// The BDMA queue DDR2 → host, which also takes the writes to the MSI window.
    pub const BDMA_DDR_TO_HOST: Self = Self(0x45);
    /// The BDMA queue DDR2 → GSM.
    pub const BDMA_DDR_TO_GSM: Self = Self(0x4a);
    /// The BDMA queue host → DDR2. AAP1 reads the data of the host through it; `0x43` is for the fetch of commands,
    /// whose completions go to the IOP.
    pub const BDMA_HOST_TO_DDR: Self = Self(0x4b);
    /// The BDMA queue host → GSM.
    pub const BDMA_HOST_TO_GSM: Self = Self(0x4c);
    /// The BDMA queue GSM → DDR2.
    pub const BDMA_GSM_TO_DDR: Self = Self(0x4d);
    /// The BDMA queue GSM → host.
    pub const BDMA_GSM_TO_HOST: Self = Self(0x4e);
    /// The two queues of the events of the SAS block (IMQ).
    pub const SAS_EVENTS: [Self; 2] = [Self(0x61), Self(0x62)];
    /// The queue of the headers of received frames.
    pub const SAS_HEADERS: Self = Self(0x7e);
    /// The queue of the buffers of received frames.
    pub const SAS_BUFFERS: Self = Self(0x7f);

    /// Returns the queue with the number, or `None` above `0x7f`, the last one the stock firmware uses.
    pub const fn new(number: u8) -> Option<Self> {
        if number <= 0x7f { Some(Self(number)) } else { None }
    }

    /// Returns the queue of the frames to send through a port, which has the number of its PHY here.
    pub const fn sas_send(phy: PhyId) -> Self {
        Self(0x50 + phy.number())
    }

    /// Returns the number.
    pub const fn number(self) -> u8 {
        self.0
    }
}

/// An operation of a hardware queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum QueueOp {
    /// The free elements.
    Free = 0,
    /// The posted elements.
    Post = 1,
    /// The completed elements.
    Complete = 2,
}

/// What an empty queue returns.
pub const QUEUE_EMPTY: u32 = 0xffff_ffff;

/// A port of a hardware queue: a read takes an element, a write adds one.
pub type QueuePort = ReadWrite<u32>;

/// Returns the address of the port for an operation of a queue.
pub const fn gsm_queue_addr(queue: QueueId, op: QueueOp) -> u32 {
    addr::GSM_QUEUES + (((queue.0 as u32) << 2) + op as u32) * 0x20
}

/// The address of the queues as the devices on the AXI bus see them: the high word and the low one.
const AXI_QUEUES: (u32, u32) = (0x10, 0x006a_8000);

/// Returns the low word of the AXI address of a queue, which is also its address in the configuration of a BDMA FIFO.
pub const fn queue_axi_lo(queue: QueueId, op: QueueOp) -> u32 {
    AXI_QUEUES.1 + queue.0 as u32 * 0x20 + op as u32 * 8
}

/// The high word of the AXI address of every queue.
pub const QUEUE_AXI_HI: u32 = AXI_QUEUES.0;

/// The words for [`crate::addr::QUEUE_FRAME`] around the two reads that take an element of 8 bytes; 4.3.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueFrame {
    /// What is written before the reads.
    pub begin: u32,
    /// What is written after them.
    pub end: u32,
}

impl QueueFrame {
    /// Returns the frame of a read of 8 bytes from the port of a queue.
    pub const fn read_8_bytes(queue: QueueId, op: QueueOp) -> Self {
        let port = gsm_queue_addr(queue, op) & 0x007f_ffff;
        Self { begin: 0x1000_0003 | port, end: 0x4000_0002 | port }
    }
}

/// The register of the SERDES with a nibble for each lane, which repeats the bits 25:22 of [`serdes_lane`].
pub const SERDES_LANES: u32 = addr::PCIE_SERDES + 0x940;

/// Returns whether the `initstring` may write the register: a SERDES register in `PCIE_SERDES..PCIE_SERDES + 0x1000`,
/// excluding the first register of each of the 8 lanes (`0xbf81_4100..=0xbf81_4800` at offset `0x00`), as the ILA does.
pub const fn is_serdes_parameter(address: u32) -> bool {
    let is_lane_base =
        address >= addr::PCIE_SERDES + 0x100 && address <= addr::PCIE_SERDES + 0x800 && address & 0xff == 0;
    address.is_multiple_of(4) && address >= addr::PCIE_SERDES && address < addr::PCIE_SERDES + 0x1000 && !is_lane_base
}

/// Returns the lane, 0 to 7, whose register `0x008` is at the address: its bits 25:22 are repeated in [`SERDES_LANES`].
pub const fn serdes_lane(address: u32) -> Option<u32> {
    let offset = address.wrapping_sub(addr::PCIE_SERDES + 0x108);
    if offset < 0x800 && offset.is_multiple_of(0x100) { Some(offset / 0x100) } else { None }
}

#[cfg(test)]
mod tests {
    use super::{
        AxiAddress, BdmaGroup, BdmaInterrupts, BdmaRegisters, DbiRegisters, LinkStatus, QUEUE_AXI_HI, QueueFrame,
        QueueId, QueueOp, WrapperRegisters, gsm_queue_addr, is_serdes_parameter, queue_axi_lo, serdes_lane,
    };

    #[test]
    fn the_layout_of_the_core_matches_the_specification() {
        assert_layout! {
            DbiRegisters, size 0x1034,
            id: 0x000, command_status: 0x004, class_revision: 0x008, bars: 0x010, subsystem: 0x02c,
            expansion_rom: 0x030, pm_capability: 0x040, pm_control: 0x044, msi_capability: 0x050,
            link_capabilities: 0x07c, link_control_status: 0x080, msix_capability: 0x0ac, port_logic_70c: 0x70c,
            ltssm: 0x728, link_state: 0x72c, bar_masks: 0x1010, expansion_rom_mask: 0x1030,
        }
    }

    #[test]
    fn the_layout_of_the_wrapper_matches_the_specification() {
        assert_layout! { AxiAddress, size 0x8, lo: 0x0, hi: 0x4 }
        assert_layout! {
            WrapperRegisters, size 0x3c8,
            control: 0x000, setup_018: 0x018, doorbell_enable: 0x030, doorbell_pending: 0x034, event_mask: 0x040,
            event_status: 0x044, error1_mask: 0x048, error1_status: 0x04c, error2_mask: 0x070, error2_status: 0x074,
            error3_mask: 0x078, error3_status: 0x07c, outbound_axi_lo: 0x100, outbound_axi_hi: 0x110,
            outbound_pci_lo: 0x120, outbound_pci_hi: 0x130, outbound_mask_lo: 0x140, outbound_mask_hi: 0x150,
            outbound_attributes: 0x160, msi_window: 0x170, inbound_mask_lo: 0x200, inbound_mask_hi: 0x210,
            inbound_axi_lo: 0x250, inbound_axi_hi: 0x260, expansion_rom_mask: 0x270, expansion_rom_axi: 0x274,
            setup_2a0: 0x2a0, i2o_queues: 0x300, inbound_control: 0x334, outbound_doorbell_mask: 0x35c,
            scratchpad: 0x360, config_table_bar: 0x364, config_table_offset: 0x368, coalesce_delay: 0x3c0,
            coalesce_setup_3c4: 0x3c4,
        }
    }

    #[test]
    fn the_layout_of_the_bdma_matches_the_specification() {
        assert_layout! { BdmaInterrupts, size 0xc, mask: 0x0, status: 0x4 }
        assert_layout! { BdmaGroup, size 0x10, fifo_mask: 0x0, fifo_flags: 0x4, weight: 0x8 }
        assert_layout! {
            BdmaRegisters, size 0x280,
            control: 0x000, config: 0x004, state: 0x010, pool1: 0x020, pool0: 0x028, pool2: 0x030, setup_038: 0x038,
            sg_command: 0x03c, interrupt_enable: 0x070, interrupts: 0x084, groups: 0x100, fifos: 0x200,
        }
    }

    #[test]
    fn the_link_status_is_split_into_speed_and_width() {
        assert_eq!(LinkStatus::from_register(0x1042_0000), LinkStatus { speed: 2, width: 4 });
    }

    #[test]
    fn a_queue_has_a_port_for_every_operation() {
        assert_eq!(gsm_queue_addr(QueueId::HOST, QueueOp::Post), 0xbfea_84a0);
        assert_eq!(gsm_queue_addr(QueueId::HOST, QueueOp::Complete), 0xbfea_84c0);
        assert_eq!(gsm_queue_addr(QueueId::SAS_REQUEST, QueueOp::Free), 0xbfea_8e00);
        assert_eq!((QueueId::new(0x7f), QueueId::new(0x80)), (Some(QueueId(0x7f)), None));
    }

    #[test]
    fn the_devices_see_the_queue_of_the_host_where_aap1_puts_it() {
        let ports = [QueueOp::Free, QueueOp::Post, QueueOp::Complete].map(|op| queue_axi_lo(QueueId::HOST, op));
        assert_eq!((QUEUE_AXI_HI, ports), (0x10, [0x006a_8120, 0x006a_8128, 0x006a_8130]));
    }

    #[test]
    fn a_read_of_the_host_queue_has_the_frame_of_aap1() {
        let frame = QueueFrame::read_8_bytes(QueueId::HOST, QueueOp::Post);
        assert_eq!(frame, QueueFrame { begin: 0x106a_84a3, end: 0x406a_84a2 });
    }

    #[test]
    fn the_initstring_reaches_only_the_serdes_past_the_first_register_of_a_lane() {
        for address in [
            0xbf81_4000,
            0xbf81_4010,
            0xbf81_405c,
            0xbf81_4104,
            0xbf81_4108,
            0xbf81_4808,
            0xbf81_4900,
            0xbf81_4940,
            0xbf81_4ffc,
        ] {
            assert!(is_serdes_parameter(address), "{address:#x}");
        }
        for address in [0, 0xbf81_3ffc, 0xbf81_4100, 0xbf81_4800, 0xbf81_4106, 0xbf81_5000, 0xbf81_5004, 0xbf81_8004] {
            assert!(!is_serdes_parameter(address), "{address:#x}");
        }
    }

    #[test]
    fn the_lane_is_known_by_its_register_008() {
        assert_eq!((serdes_lane(0xbf81_4108), serdes_lane(0xbf81_4808)), (Some(0), Some(7)));
        assert_eq!((serdes_lane(0xbf81_4908), serdes_lane(0xbf81_410c), serdes_lane(0)), (None, None, None));
    }
}
