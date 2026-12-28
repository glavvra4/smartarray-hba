//! The formats of the BDMA engine: descriptors, completions, input FIFOs and arbitration groups.
//!
//! Source: `re/registers/pm8011-pcie-dma.md`, 4.2, 4.3 and 6.2.

use pm8011_pac::pcie::{MSI_WINDOW, QueueId, QueueOp, queue_axi_lo};

/// The longest transfer of a descriptor.
pub const MAX_DESCRIPTOR_BYTES: u32 = 0x10_0000;
/// The field of the length, where 0 means [`MAX_DESCRIPTOR_BYTES`].
const LENGTH_MASK: u32 = 0xf_ffff;
/// The bit that the stock firmware sets for every transfer of data and clears for an interrupt; what it does is not
/// established.
const DATA_TRANSFER: u32 = 1 << 27;
/// The mask of a DDR2 address.
const DDR_MASK: u32 = 0x3fff_ffff;
/// The mask of a GSM address.
const GSM_MASK: u32 = 0x007f_ffff;

/// One end of a transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Endpoint {
    /// The DDR2, by an address of the CPU in kseg0.
    Ddr(u32),
    /// The shared SRAM, by an address of the CPU.
    Gsm(u32),
    /// The memory of the host, by its DMA address.
    Host(u64),
}

impl Endpoint {
    /// Returns the address as the engine wants it.
    pub const fn address(self) -> u64 {
        match self {
            Self::Ddr(address) => (address & DDR_MASK) as u64,
            Self::Gsm(address) => (address & GSM_MASK) as u64,
            Self::Host(address) => address,
        }
    }
}

/// Returns the queue for software transfers between two memories, `None` for a pair the engine has no group for.
pub const fn queue_for(source: Endpoint, destination: Endpoint) -> Option<QueueId> {
    match (source, destination) {
        (Endpoint::Ddr(_), Endpoint::Ddr(_)) => Some(QueueId::BDMA_DDR_TO_DDR),
        (Endpoint::Ddr(_), Endpoint::Gsm(_)) => Some(QueueId::BDMA_DDR_TO_GSM),
        (Endpoint::Ddr(_), Endpoint::Host(_)) => Some(QueueId::BDMA_DDR_TO_HOST),
        (Endpoint::Host(_), Endpoint::Ddr(_)) => Some(QueueId::BDMA_HOST_TO_DDR),
        (Endpoint::Host(_), Endpoint::Gsm(_)) => Some(QueueId::BDMA_HOST_TO_GSM),
        (Endpoint::Gsm(_), Endpoint::Ddr(_)) => Some(QueueId::BDMA_GSM_TO_DDR),
        (Endpoint::Gsm(_), Endpoint::Host(_)) => Some(QueueId::BDMA_GSM_TO_HOST),
        (Endpoint::Host(_), Endpoint::Host(_)) | (Endpoint::Gsm(_), Endpoint::Gsm(_)) => None,
    }
}

/// A descriptor as it lies in the GSM.
#[repr(C, align(32))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BdmaDescriptor {
    words: [u32; 8],
}

impl BdmaDescriptor {
    /// Returns the descriptor of a transfer of data, `None` when the length is 0 or above [`MAX_DESCRIPTOR_BYTES`].
    ///
    /// The engine returns `context` untouched.
    pub const fn transfer(source: Endpoint, destination: Endpoint, length: u32, context: u32) -> Option<Self> {
        if length == 0 || length > MAX_DESCRIPTOR_BYTES {
            return None;
        }
        Some(Self::new(source.address(), destination.address(), DATA_TRANSFER | (length & LENGTH_MASK), context))
    }

    /// Returns the descriptor that sends an interrupt vector: it copies the word at `source`, which has to be 1, to the
    /// MSI window. The queue is [`QueueId::BDMA_DDR_TO_HOST`].
    pub const fn interrupt(source: Endpoint, vector: u16, context: u32) -> Self {
        Self::new(source.address(), msi_address(vector), 4, context)
    }

    /// Returns the eight words.
    pub const fn words(&self) -> &[u32; 8] {
        &self.words
    }

    const fn new(source: u64, destination: u64, control: u32, context: u32) -> Self {
        let (source_lo, source_hi) = halves(source);
        let (destination_lo, destination_hi) = halves(destination);
        Self { words: [source_lo, source_hi, destination_lo, destination_hi, control, 0, 0, context] }
    }
}

/// Returns the AXI address where a write of 1 sends an interrupt vector.
pub const fn msi_address(vector: u16) -> u64 {
    MSI_WINDOW + 4 * vector as u64
}

/// Returns the low and the high word of an address.
pub const fn halves(address: u64) -> (u32, u32) {
    (address as u32, (address >> 32) as u32)
}

/// Returns the element of a queue that stands for a descriptor at an address of the CPU.
pub const fn descriptor_index(address: u32) -> u32 {
    (address >> 3) & LENGTH_MASK
}

/// What the engine reports about a descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The descriptor, see [`descriptor_index`].
    pub index: u32,
    /// The result; an error is a code of 9 bits.
    pub result: Result<(), u16>,
}

impl Completion {
    /// Decodes an element of the queue of completions.
    pub const fn from_element(element: u32) -> Self {
        let result = if element >> 31 == 1 { Ok(()) } else { Err(((element >> 22) & 0x1ff) as u16) };
        Self { index: element & LENGTH_MASK, result }
    }
}

/// The queues that feed the input FIFOs, with the flags from the table of AAP1 (`aap1.mem` `0x9c614a38..0x9c614c74`).
/// Of the flags the register of a FIFO takes [`FIFO_HW_FLAGS_MASK`]; the group in bits 26:24 and [`FIFO_FLAG`] are only
/// for the masks of the groups.
///
/// The position in the table is not the number of the FIFO, see [`hw_fifo_index`]. The table of AAP1 has 32 entries.
/// Entry 0 (`0xa600_0000`) has no queue, and AAP1 leaves early for it (`0x9c614018..0x9c614040`): it reaches neither a
/// register nor the masks of group 6. The other 31 fill the FIFOs 0 to 30, and nothing writes FIFO 31.
#[rustfmt::skip]
const FIFOS: [(u8, u32); 31] = [
    (0x42, 0x9680_0000),
    (0x43, 0x9280_0000),
    (0x44, 0x9280_0000),
    (0x45, 0x9080_0000),
    (0x46, 0x9080_0000),
    (0x47, 0x9280_0000),
    (0x48, 0x9680_0000),
    (0x49, 0xa000_0000),
    (0x4a, 0xa100_0000),
    (0x4b, 0x9280_0000),
    (0x4c, 0xa300_0000),
    (0x4d, 0xa400_0000),
    (0x4e, 0xa500_0000),
    // SAS, one for each PHY: writes to a disk from the DDR2, then from the host.
    (0x63, 0x9180_0000), (0x64, 0x9180_0000), (0x65, 0x9180_0000), (0x66, 0x9180_0000),
    (0x67, 0x9180_0000), (0x68, 0x9180_0000), (0x69, 0x9180_0000), (0x6a, 0x9180_0000),
    (0x6b, 0x9380_0000), (0x6c, 0x9380_0000), (0x6d, 0x9380_0000), (0x6e, 0x9380_0000),
    (0x6f, 0x9380_0000), (0x70, 0x9380_0000), (0x71, 0x9380_0000), (0x72, 0x9380_0000),
    // SAS: reads from a disk to the DDR2 and to the host.
    (0x7b, 0x9480_0000),
    (0x7c, 0x9580_0000),
];

/// The bit of a FIFO that a group repeats in its second mask.
const FIFO_FLAG: u32 = 1 << 23;
/// The flags that AAP1 lets through to the register of a FIFO: `aap1.mem` `0x9c6140fc..0x9c614120`.
const FIFO_HW_FLAGS_MASK: u32 = 0xb000_0000;

/// Returns the number of the input FIFO a queue feeds, `None` for a queue that is not one of the BDMA engine.
///
/// The number is wired in the chip: the register `0xbf81_0200 + 4 * n` and the bit `n` in the masks of the groups
/// belong to it (`aap1.mem` `0x9c61a0a4..0x9c61a11c`, called at `0x9c614070`).
pub const fn hw_fifo_index(queue: QueueId) -> Option<usize> {
    match queue.number() {
        number @ 0x63..=0x72 => Some((number - 0x63) as usize),
        0x7b => Some(16),
        0x7c => Some(17),
        number @ 0x42..=0x4e => Some((number - 0x30) as usize),
        _ => None,
    }
}

/// Returns the number of the FIFO, the queue and the flags of every entry of [`FIFOS`].
fn numbered_fifos() -> impl Iterator<Item = (usize, QueueId, u32)> {
    FIFOS.into_iter().filter_map(|(number, flags)| {
        let queue = QueueId::new(number)?;
        Some((hw_fifo_index(queue)?, queue, flags))
    })
}

/// Returns the configuration words of the 32 input FIFOs by their numbers in the chip, `None` for FIFO 31, whose
/// register AAP1 does not write.
pub fn fifo_words() -> [Option<u32>; 32] {
    let mut words = [None; 32];
    for (index, queue, flags) in numbered_fifos() {
        words[index] = Some((flags & FIFO_HW_FLAGS_MASK) | (queue_axi_lo(queue, QueueOp::Free) & GSM_MASK));
    }
    words
}

/// The FIFOs of an arbitration group, a bit for each by its number in the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GroupMasks {
    /// All FIFOs of the group.
    pub fifos: u32,
    /// Those of them whose configuration has bit 23.
    pub flagged: u32,
}

/// Returns the masks of the seven arbitration groups.
///
/// The number of a group is a direction: 0 DDR2 → host, 1 DDR2 → GSM, 2 host → DDR2, 3 host → GSM, 4 GSM → DDR2,
/// 5 GSM → host, 6 DDR2 → DDR2. Every FIFO from 0 to 30 is in exactly one group, which AAP1 checks as well (`aap1.mem`
/// `0x9c6145b8`).
pub fn group_masks() -> [GroupMasks; 7] {
    let mut groups = [GroupMasks { fifos: 0, flagged: 0 }; 7];
    for (index, _, flags) in numbered_fifos() {
        if let Some(group) = groups.get_mut((flags >> 24) as usize & 7) {
            group.fifos |= 1 << index;
            if flags & FIFO_FLAG != 0 {
                group.flagged |= 1 << index;
            }
        }
    }
    groups
}

#[cfg(test)]
mod tests {
    use pm8011_pac::pcie::{QueueId, QueueOp, gsm_queue_addr};

    use super::{
        BdmaDescriptor, Completion, Endpoint, GroupMasks, descriptor_index, fifo_words, group_masks, hw_fifo_index,
        msi_address, queue_for,
    };

    #[test]
    fn a_write_to_the_host_has_its_descriptor() {
        let source = Endpoint::Ddr(0x8018_1000);
        let destination = Endpoint::Host(0x1122_3344_5566_7788);
        let descriptor = BdmaDescriptor::transfer(source, destination, 0x1_0000, 0xdead_beef).unwrap();
        let words = [0x0018_1000, 0, 0x5566_7788, 0x1122_3344, 0x0801_0000, 0, 0, 0xdead_beef];
        assert_eq!(descriptor.words(), &words);
        assert_eq!((size_of::<BdmaDescriptor>(), align_of::<BdmaDescriptor>()), (32, 32));
    }

    #[test]
    fn a_local_address_loses_the_bits_of_the_cpu() {
        let descriptor = BdmaDescriptor::transfer(Endpoint::Gsm(0xbc45_0400), Endpoint::Ddr(0x9abc_def0), 1, 0);
        assert_eq!(descriptor.unwrap().words(), &[0x0045_0400, 0, 0x1abc_def0, 0, 0x0800_0001, 0, 0, 0]);
    }

    #[test]
    fn the_length_of_1_mib_is_0_and_nothing_is_longer() {
        let control = |length| {
            let descriptor = BdmaDescriptor::transfer(Endpoint::Ddr(0), Endpoint::Host(0), length, 0);
            descriptor.map(|descriptor| descriptor.words()[4])
        };
        assert_eq!((control(0xf_ffff), control(0x10_0000)), (Some(0x080f_ffff), Some(0x0800_0000)));
        assert_eq!((control(0), control(0x10_0001)), (None, None));
    }

    #[test]
    fn an_interrupt_writes_4_bytes_to_the_window_without_the_data_bit() {
        let descriptor = BdmaDescriptor::interrupt(Endpoint::Ddr(0x8018_0040), 15, 0);
        assert_eq!(descriptor.words(), &[0x0018_0040, 0, 0x0000_003c, 0x0000_01c0, 4, 0, 0, 0]);
        assert_eq!((msi_address(0), msi_address(1)), (0x1c0_0000_0000, 0x1c0_0000_0004));
    }

    #[test]
    fn a_direction_has_its_queue() {
        let (ddr, gsm, host) = (Endpoint::Ddr(0), Endpoint::Gsm(0), Endpoint::Host(0));
        for (source, destination, number) in [
            (ddr, host, 0x45),
            (ddr, gsm, 0x4a),
            (host, ddr, 0x4b),
            (host, gsm, 0x4c),
            (gsm, ddr, 0x4d),
            (gsm, host, 0x4e),
            (ddr, ddr, 0x42),
        ] {
            assert_eq!(queue_for(source, destination), QueueId::new(number), "{number:#x}");
        }
        assert_eq!((queue_for(host, host), queue_for(gsm, gsm)), (None, None));
    }

    #[test]
    fn the_cpu_sees_the_ports_of_the_two_queues_in_use() {
        assert_eq!(gsm_queue_addr(QueueId::BDMA_DDR_TO_HOST, QueueOp::Post), 0xbfea_a2a0);
        assert_eq!(gsm_queue_addr(QueueId::BDMA_HOST_TO_DDR, QueueOp::Complete), 0xbfea_a5c0);
    }

    #[test]
    fn a_completion_names_the_descriptor_and_the_error() {
        let index = descriptor_index(0xbc45_0400);
        assert_eq!(index, 0x0008_a080);
        assert_eq!(Completion::from_element(0x8008_a080), Completion { index, result: Ok(()) });
        assert_eq!(Completion::from_element(0x7fc8_a080), Completion { index, result: Err(0x1ff) });
    }

    #[test]
    fn a_queue_of_the_engine_has_its_fifo_in_the_chip() {
        for (number, index) in [
            (0x63, Some(0)),
            (0x6a, Some(7)),
            (0x6b, Some(8)),
            (0x72, Some(15)),
            (0x7b, Some(16)),
            (0x7c, Some(17)),
            (0x42, Some(18)),
            (0x45, Some(21)),
            (0x4b, Some(27)),
            (0x4e, Some(30)),
            (0x00, None),
            (0x41, None),
            (0x4f, None),
            (0x62, None),
            (0x73, None),
            (0x7a, None),
            (0x7d, None),
            (0x7f, None),
        ] {
            assert_eq!(hw_fifo_index(QueueId::new(number).unwrap()), index, "{number:#x}");
        }
    }

    #[test]
    fn the_fifos_are_those_of_aap1() {
        #[rustfmt::skip]
        let expected = [
            // 0x63..=0x72
            0x906a_8c60, 0x906a_8c80, 0x906a_8ca0, 0x906a_8cc0, 0x906a_8ce0, 0x906a_8d00, 0x906a_8d20, 0x906a_8d40,
            0x906a_8d60, 0x906a_8d80, 0x906a_8da0, 0x906a_8dc0, 0x906a_8de0, 0x906a_8e00, 0x906a_8e20, 0x906a_8e40,
            // 0x7b, 0x7c
            0x906a_8f60, 0x906a_8f80,
            // 0x42..=0x4e
            0x906a_8840, 0x906a_8860, 0x906a_8880, 0x906a_88a0, 0x906a_88c0, 0x906a_88e0, 0x906a_8900, 0xa06a_8920,
            0xa06a_8940, 0x906a_8960, 0xa06a_8980, 0xa06a_89a0, 0xa06a_89c0,
        ];
        let words = fifo_words();
        assert_eq!((&words[..31], words[31]), (&expected.map(Some)[..], None));
    }

    #[test]
    fn a_group_has_the_fifos_of_its_direction() {
        let expected = [
            (0x0260_0000, 0x0060_0000),
            (0x0400_00ff, 0x0000_00ff),
            (0x0898_0000, 0x0898_0000),
            (0x1000_ff00, 0x0000_ff00),
            (0x2001_0000, 0x0001_0000),
            (0x4002_0000, 0x0002_0000),
            (0x0104_0000, 0x0104_0000),
        ];
        assert_eq!(group_masks(), expected.map(|(fifos, flagged)| GroupMasks { fifos, flagged }));
    }

    /// The check of AAP1 at `aap1.mem` `0x9c6145b8`.
    #[test]
    fn every_fifo_but_the_last_is_in_exactly_one_group() {
        let mut all = 0;
        for (number, group) in group_masks().into_iter().enumerate() {
            assert_eq!(group.fifos & all, 0, "group {number} shares a FIFO");
            assert_eq!(group.flagged & !group.fifos, 0, "group {number} flags a FIFO of another one");
            all |= group.fifos;
        }
        assert_eq!(all, 0x7fff_ffff);
    }
}
