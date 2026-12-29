//! The plan of the hardware queues of the GSM: where every ring lies and which free elements the SAS rings start with.
//!
//! Source: `re/registers/pm8011-pcie-dma.md`, 4.3, and `re/registers/pm8011-sas-phy.md`, 3.2. The depths are those of
//! the `boot_cfg` of the board, for all queues: only then the base of the queue 9 is the one that the ILA has already
//! set up. Without a usable table they are those of the P212.

use core::fmt;
use core::ops::Range;

use pm8011_boot::line::LineBuf;
use pm8011_boot::overrides::INITSTRING_MAGIC;
use pm8011_pac::addr;
use pm8011_pac::gsm::{QUEUES, RING_CELLS, RingDescriptor};
use pm8011_pac::pcie::QueueId;

/// The first and the last queue of a range and the depth of each; a queue without a range is not used.
#[rustfmt::skip]
const STOCK_DEPTHS: [(u8, u8, u16); 32] = [
    (0x00, 0x00, 0x20), (0x01, 0x01, 0x400), (0x02, 0x04, 0x10),
    // The port of the host.
    (0x09, 0x09, 0x400),
    (0x0b, 0x0d, 0x10), (0x15, 0x15, 0x100), (0x16, 0x16, 0x600), (0x17, 0x17, 0x20), (0x18, 0x1a, 0x40),
    (0x1b, 0x1b, 0x140), (0x1c, 0x1d, 0x400), (0x1e, 0x1e, 0x20), (0x1f, 0x1f, 0x600), (0x20, 0x20, 0x20),
    // The BDMA engine.
    (0x42, 0x43, 0x40), (0x44, 0x44, 0x200), (0x45, 0x46, 0x20), (0x47, 0x47, 0x200), (0x48, 0x48, 0x20),
    (0x49, 0x49, 0x40), (0x4a, 0x4e, 0x20),
    // SAS: frames to send, one ring for each PHY, one ring for all, two rings of events.
    (0x50, 0x57, 0x20), (0x58, 0x5f, 0x100), (0x60, 0x60, 0x10), (0x61, 0x61, 0x400), (0x62, 0x62, 0x20),
    // SAS: the descriptors of the sequencer for the BDMA engine.
    (0x63, 0x6a, 0x20), (0x6b, 0x72, 0x20), (0x73, 0x7a, 0x20), (0x7b, 0x7d, 0x100),
    // SAS: the headers and the buffers of received frames.
    (0x7e, 0x7e, 0x100), (0x7f, 0x7f, 0x100),
];

/// The place of the depths in the `boot_cfg`: a big-endian `u16` for each queue.
const BOOT_CFG_DEPTHS: Range<usize> = 0x680..0x680 + 2 * QUEUES;
/// How much of the `boot_cfg` [`QueuePlan::from_boot_cfg`] needs.
pub const BOOT_CFG_SIZE: usize = BOOT_CFG_DEPTHS.end;

/// The lowest depth of the queue of the host: every command of the host may bring an element
/// ([`crate::identity::MAX_QUEUE_PAIRS`]).
const MIN_HOST_DEPTH: u16 = 0x400;
/// The queues whose depth the SAS block hardcodes in its registers: the frames to send and the per-PHY BDMA
/// descriptors (`hw::sas` writes `SEND_SLOTS` and `DESCRIPTORS_PER_PHY`).
const FIXED_QUEUES: [(u8, u8); 2] = [(0x50, 0x57), (0x63, 0x72)];
/// The queues that have to exist with any non-zero depth: the BDMA queues, the event queues (`0x61..=0x62`), the
/// remaining SAS queues, and the received frame rings (`0x7b..=0x7f`).
const NEEDED_QUEUES: [(u8, u8); 5] = [(0x42, 0x42), (0x45, 0x45), (0x4b, 0x4b), (0x58, 0x62), (0x73, 0x7f)];

/// Why the depths make no plan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlanError {
    /// There is no `boot_cfg`: its signature is missing, or it is cut off.
    NoBootCfg,
    /// The queue has a depth that the hardware does not have or that the program cannot work with.
    Depth(u8),
    /// The rings do not fit into the memory; the value is the number of cells they need.
    Capacity(u32),
    /// The free elements of the SAS rings do not fit into the GSM; the value is the offset of their end.
    Elements(u32),
    /// The buffers of the received frames are not aligned to their size; the value is the offset of the first one.
    Misaligned(u32),
}

impl PlanError {
    /// Appends the text of the error to a line.
    pub fn describe(&self, line: &mut LineBuf) {
        match *self {
            Self::NoBootCfg => line.put_str("no boot_cfg in the flash"),
            Self::Depth(queue) => line.put_str("the queue 0x").put_hex_u8(queue).put_str(" has a wrong depth"),
            Self::Capacity(cells) => {
                line.put_str("the queues need 0x").put_hex(cells).put_str(" cells, there are 0x");
                line.put_hex(u32::from(RING_CELLS))
            }
            Self::Elements(end) => {
                line.put_str("the SAS elements end at 0x").put_hex(end).put_str(", above 0x").put_hex(SAS_ELEMENTS_END)
            }
            Self::Misaligned(offset) => {
                line.put_str("the SAS buffers at 0x").put_hex(offset).put_str(" are not aligned")
            }
        };
    }
}

impl fmt::Display for PlanError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut line = LineBuf::new();
        self.describe(&mut line);
        f.write_str(line.as_str())
    }
}

impl core::error::Error for PlanError {}

/// The rings of all queues, one after another by their numbers.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QueuePlan {
    descriptors: [RingDescriptor; QUEUES],
}

impl QueuePlan {
    /// Returns the plan of the stock firmware on the P212.
    ///
    /// # Errors
    ///
    /// The first rule that the depths break.
    pub fn stock() -> Result<Self, PlanError> {
        Self::new(&stock_depths())
    }

    /// Returns the plan of the board from the first [`BOOT_CFG_SIZE`] bytes of its `boot_cfg`.
    ///
    /// # Errors
    ///
    /// The first rule that the depths break: those of the hardware, then those of this program.
    pub fn from_boot_cfg(boot_cfg: &[u8]) -> Result<Self, PlanError> {
        if !boot_cfg.starts_with(&INITSTRING_MAGIC) {
            return Err(PlanError::NoBootCfg);
        }
        let table = boot_cfg.get(BOOT_CFG_DEPTHS).ok_or(PlanError::NoBootCfg)?;
        let mut depths = [0; QUEUES];
        for (depth, bytes) in depths.iter_mut().zip(table.as_chunks::<2>().0) {
            *depth = u16::from_be_bytes(*bytes);
        }
        let plan = Self::new(&depths)?;
        check_depths(&depths)?;
        check_elements(&plan)?;
        Ok(plan)
    }

    /// Returns the plan of the depths by the numbers of the queues; 0 stands for a queue that is not used.
    fn new(depths: &[u16; QUEUES]) -> Result<Self, PlanError> {
        let cells = depths.iter().map(|depth| u32::from(*depth)).sum();
        if cells > u32::from(RING_CELLS) {
            return Err(PlanError::Capacity(cells));
        }
        let mut descriptors = [RingDescriptor::DISABLED; QUEUES];
        let mut base = 0;
        for ((queue, descriptor), depth) in (0..).zip(&mut descriptors).zip(depths) {
            if *depth != 0 {
                *descriptor = RingDescriptor::new(base, *depth).ok_or(PlanError::Depth(queue))?;
                base += *depth;
            }
        }
        Ok(Self { descriptors })
    }

    /// Returns the descriptors by the numbers of the queues.
    pub const fn descriptors(&self) -> &[RingDescriptor; QUEUES] {
        &self.descriptors
    }

    /// Returns the ring of a queue.
    pub fn descriptor(&self, queue: QueueId) -> RingDescriptor {
        self.descriptors[usize::from(queue.number())]
    }
}

/// Returns the depths of the stock firmware on the P212 by the numbers of the queues.
fn stock_depths() -> [u16; QUEUES] {
    let mut depths = [0; QUEUES];
    for (first, last, depth) in STOCK_DEPTHS {
        depths[usize::from(first)..=usize::from(last)].fill(depth);
    }
    depths
}

/// Checks the depths that this program relies on.
fn check_depths(depths: &[u16; QUEUES]) -> Result<(), PlanError> {
    let stock = stock_depths();
    let host = QueueId::HOST.number();
    if depths[usize::from(host)] < MIN_HOST_DEPTH {
        return Err(PlanError::Depth(host));
    }
    for (first, last) in FIXED_QUEUES {
        for queue in first..=last {
            if depths[usize::from(queue)] != stock[usize::from(queue)] {
                return Err(PlanError::Depth(queue));
            }
        }
    }
    for (first, last) in NEEDED_QUEUES {
        for queue in first..=last {
            if depths[usize::from(queue)] == 0 {
                return Err(PlanError::Depth(queue));
            }
        }
    }
    Ok(())
}

/// Checks the memory of the free elements that the rings of a plan get.
fn check_elements(plan: &QueuePlan) -> Result<(), PlanError> {
    for pool in sas_pools(plan) {
        let end = pool.start + pool.depth * pool.size;
        if end > SAS_ELEMENTS_END {
            return Err(PlanError::Elements(end));
        }
        if pool.queue == QueueId::SAS_BUFFERS && !pool.start.is_multiple_of(pool.size) {
            return Err(PlanError::Misaligned(pool.start));
        }
    }
    Ok(())
}

/// The bits of an address as the devices see it that the elements have.
pub const ELEMENT_MASK: u32 = 0x007f_ffff;

/// How an element names its memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ElementFormat {
    /// The address as the devices see it, in units of 8 bytes.
    Index,
    /// The address as the devices see it.
    Address,
}

impl ElementFormat {
    const fn element(self, offset: u32) -> u32 {
        let address = addr::GSM_DEVICE_OFFSET + offset;
        match self {
            Self::Index => address >> 3,
            Self::Address => address,
        }
    }

    /// Returns the offset in the GSM that an element names, `None` for one below the GSM.
    const fn offset(self, element: u32) -> Option<u32> {
        let address = match self {
            Self::Index => element << 3,
            Self::Address => element,
        };
        (address & ELEMENT_MASK).checked_sub(addr::GSM_DEVICE_OFFSET)
    }
}

/// The first and the last queue with elements of one kind, the size of an element and its format.
#[rustfmt::skip]
static SAS_POOLS: [(u8, u8, u32, ElementFormat); 8] = [
    (0x50, 0x57, 0x40, ElementFormat::Index),
    (0x58, 0x5f, 0x10, ElementFormat::Index),
    (0x60, 0x60, 0x40, ElementFormat::Index),
    (0x61, 0x62, 0x10, ElementFormat::Index),
    (0x63, 0x7a, 0x20, ElementFormat::Index),
    (0x7b, 0x7d, 0x20, ElementFormat::Index),
    (0x7e, 0x7e, 0x60, ElementFormat::Address),
    (0x7f, 0x7f, 0x400, ElementFormat::Address),
];

/// Where the memory of the elements starts in the GSM. The stock firmware leaves `+0x70000..0xfe37f` to the core that
/// runs its SAS stack, and [`crate::sas`] has its tables below this offset. With this start every buffer of the queue
/// `0x7f` is aligned to its size.
pub const SAS_ELEMENTS: u32 = 0x7_8200;
/// The end of that memory.
const SAS_ELEMENTS_END: u32 = 0xf_e380;

/// The free elements of a SAS ring: one after another from an offset in the GSM.
#[derive(Debug, Clone, Copy)]
pub struct ElementPool {
    /// The ring.
    pub queue: QueueId,
    /// The number of the elements: the depth of the ring.
    pub depth: u32,
    start: u32,
    size: u32,
    format: ElementFormat,
}

impl ElementPool {
    /// Returns the element of a slot below [`ElementPool::depth`].
    pub const fn element(&self, slot: u32) -> u32 {
        self.format.element(self.start + slot * self.size)
    }
}

/// The free elements of the SAS rings, see [`sas_pools`].
#[derive(Debug)]
pub struct ElementPools<'a> {
    plan: &'a QueuePlan,
    /// The place in [`SAS_POOLS`] and the number of the queue in its range.
    kind: usize,
    place: u8,
    /// The offset in the GSM of the next pool.
    start: u32,
}

impl Iterator for ElementPools<'_> {
    type Item = ElementPool;

    fn next(&mut self) -> Option<ElementPool> {
        let (first, last, size, format) = *SAS_POOLS.get(self.kind)?;
        let number = first + self.place;
        if number == last {
            (self.kind, self.place) = (self.kind + 1, 0);
        } else {
            self.place += 1;
        }
        let queue = QueueId::new(number)?;
        let depth = u32::from(self.plan.descriptor(queue).depth());
        if queue == QueueId::SAS_BUFFERS {
            self.start = self.start.next_multiple_of(size);
        }
        let pool = ElementPool { queue, depth, start: self.start, size, format };
        self.start += depth * size;
        Some(pool)
    }
}

/// Returns the free elements of the SAS rings, ring by ring, as many for each as it is deep. No two share memory.
pub const fn sas_pools(plan: &QueuePlan) -> ElementPools<'_> {
    ElementPools { plan, kind: 0, place: 0, start: SAS_ELEMENTS }
}

/// Returns the offset in the GSM of the memory behind an element, `None` for one that [`sas_pools`] has not given to
/// the queue. The time does not depend on the depths of the rings.
pub fn sas_element_offset(plan: &QueuePlan, queue: QueueId, element: u32) -> Option<u32> {
    let pool = sas_pools(plan).find(|pool| pool.queue == queue)?;
    let offset = pool.format.offset(element)?;
    let inside = offset.checked_sub(pool.start)?;
    (inside < pool.depth * pool.size && inside.is_multiple_of(pool.size)).then_some(offset)
}

/// Returns the queue of the descriptors that move the data of the disks to a memory, by the number of the memory in the
/// IOST: 0 the DDR2, 1 the host, 2 the GSM.
pub fn read_descriptor_queue(space: u8) -> Option<QueueId> {
    if space < 3 { QueueId::new(0x7b + space) } else { None }
}

#[cfg(test)]
mod tests {
    use pm8011_pac::gsm::RingDescriptor;
    use pm8011_pac::pcie::QueueId;

    use super::{PlanError, QueuePlan, read_descriptor_queue, sas_element_offset, sas_pools, stock_depths};

    fn queue(number: u8) -> QueueId {
        QueueId::new(number).unwrap()
    }

    /// Returns the free elements of all rings with their queues.
    fn sas_elements(plan: &QueuePlan) -> impl Iterator<Item = (QueueId, u32)> {
        sas_pools(plan).flat_map(|pool| (0..pool.depth).map(move |slot| (pool.queue, pool.element(slot))))
    }

    /// Returns the start of the `boot_cfg` of the P212 with other depths for some queues.
    fn boot_cfg(changes: &[(u8, u16)]) -> [u8; 0x780] {
        let mut bytes = [0; 0x780];
        bytes[..5].copy_from_slice(&[0x00, 0xa5, 0x5a, 0x96, 0x69]);
        for (number, depth) in (0..).zip(stock_depths()).chain(changes.iter().copied()) {
            bytes[0x680 + 2 * usize::from(number)..][..2].copy_from_slice(&depth.to_be_bytes());
        }
        bytes
    }

    #[test]
    fn the_boot_cfg_of_the_p212_makes_the_stock_plan() {
        let bytes = boot_cfg(&[]);
        assert_eq!((bytes[0x692], bytes[0x693]), (0x04, 0x00));
        assert_eq!(QueuePlan::from_boot_cfg(&bytes), QueuePlan::stock());
    }

    #[test]
    fn a_board_may_have_other_depths_where_nothing_relies_on_them() {
        let bytes = boot_cfg(&[
            (0x01, 0x200),
            (0x09, 0x600),
            (0x0b, 0),
            (0x42, 0x20),
            (0x60, 0x18),
            (0x61, 0x200),
            (0x62, 0x40),
            (0x7b, 0x80),
            (0x7f, 0x80),
        ]);
        let plan = QueuePlan::from_boot_cfg(&bytes).unwrap();
        assert_eq!(plan.descriptor(queue(0x09)).raw(), 0x0600_0250);
        assert_eq!(plan.descriptor(queue(0x0b)), RingDescriptor::DISABLED);
        assert_eq!(plan.descriptor(queue(0x60)).depth(), 0x18);
        assert_eq!(plan.descriptor(queue(0x61)).depth(), 0x200);
        assert_eq!(plan.descriptor(queue(0x7f)).depth(), 0x80);
        // Changing 0x60/0x61/0x7b shifts offsets, and SAS_BUFFERS (0x7f) is aligned upward to 0x400.
        let buffers = sas_pools(&plan).find(|pool| pool.queue == QueueId::SAS_BUFFERS).unwrap();
        assert_eq!(buffers.element(0) % 0x400, 0);
        let headers = sas_pools(&plan).find(|pool| pool.queue == QueueId::SAS_HEADERS).unwrap();
        assert!(buffers.element(0) >= headers.element(headers.depth - 1) + 0x60);
    }

    #[test]
    fn depths_that_the_program_cannot_work_with_make_no_plan() {
        type Case<'a> = (&'a [(u8, u16)], PlanError);
        let cases: [Case<'_>; 17] = [
            (&[(0x09, 0x3ff)], PlanError::Depth(0x09)),
            (&[(0x09, 0)], PlanError::Depth(0x09)),
            (&[(0x02, 7)], PlanError::Depth(0x02)),
            // The rings whose depth is fixed, at both ends of each range.
            (&[(0x50, 0x40)], PlanError::Depth(0x50)),
            (&[(0x57, 0x10)], PlanError::Depth(0x57)),
            (&[(0x63, 0x40)], PlanError::Depth(0x63)),
            (&[(0x72, 0x10)], PlanError::Depth(0x72)),
            // The rings that only have to exist (non-zero depth).
            (&[(0x42, 0)], PlanError::Depth(0x42)),
            (&[(0x45, 0)], PlanError::Depth(0x45)),
            (&[(0x4b, 0)], PlanError::Depth(0x4b)),
            (&[(0x58, 0)], PlanError::Depth(0x58)),
            (&[(0x61, 0)], PlanError::Depth(0x61)),
            (&[(0x62, 0)], PlanError::Depth(0x62)),
            (&[(0x7a, 0)], PlanError::Depth(0x7a)),
            (&[(0x7b, 0)], PlanError::Depth(0x7b)),
            (&[(0x7f, 0)], PlanError::Depth(0x7f)),
            // 0xa00 more elements of 0x40 bytes exceed SAS_ELEMENTS_END.
            (&[(0x16, 0), (0x60, 0xa10)], PlanError::Elements(0x10_2800)),
        ];
        for (changes, error) in cases {
            assert_eq!(QueuePlan::from_boot_cfg(&boot_cfg(changes)), Err(error), "{changes:x?}");
        }
    }

    #[test]
    fn a_table_with_the_low_byte_first_makes_no_plan() {
        let mut bytes = boot_cfg(&[]);
        for pair in bytes[0x680..].as_chunks_mut::<2>().0 {
            pair.reverse();
        }
        assert_eq!(QueuePlan::from_boot_cfg(&bytes), Err(PlanError::Capacity(0x7_d033)));
    }

    #[test]
    fn a_boot_cfg_that_is_missing_or_cut_off_makes_no_plan() {
        let bytes = boot_cfg(&[]);
        for part in [&bytes[..0x77f], &bytes[1..], &[0xff; 0x780], &[]] {
            assert_eq!(QueuePlan::from_boot_cfg(part), Err(PlanError::NoBootCfg));
        }
    }

    // The bases are the ones of the table in `re/registers/pm8011-pcie-dma.md`, 4.3.
    #[test]
    fn the_rings_lie_where_the_stock_firmware_has_them() {
        let plan = QueuePlan::stock().unwrap();
        for (number, raw) in [
            (0x09, 0x0400_0450),
            (0x20, 0x0020_1fc0),
            (0x42, 0x0040_1fe0),
            (0x45, 0x0020_2260),
            (0x4b, 0x0020_2520),
            (0x50, 0x0020_25a0),
            (0x61, 0x0400_2eb0),
            (0x63, 0x0020_32d0),
            (0x7b, 0x0100_35d0),
            (0x7f, 0x0100_39d0),
            (0x06, 0x0010_3ff0),
        ] {
            assert_eq!(plan.descriptor(queue(number)).raw(), raw, "{number:#x}");
        }
    }

    #[test]
    fn no_ring_overlaps_another() {
        let plan = QueuePlan::stock().unwrap();
        let mut end = 0;
        for ring in plan.descriptors().iter().filter(|ring| **ring != RingDescriptor::DISABLED) {
            assert_eq!(ring.base(), end);
            end += ring.depth();
        }
        assert_eq!(end, 0x3ad0);
    }

    #[test]
    fn depths_that_the_hardware_does_not_have_make_no_plan() {
        let with = |number: usize, depth| {
            let mut depths = [0x40; 128];
            depths[number] = depth;
            QueuePlan::new(&depths).map(|plan| plan.descriptors[number].depth())
        };
        assert_eq!((with(5, 8), with(5, 7)), (Ok(8), Err(PlanError::Depth(5))));
        assert_eq!(QueuePlan::new(&[0x80; 128]), Err(PlanError::Capacity(0x4000)));
    }

    #[test]
    fn the_free_elements_have_memory_of_their_own() {
        let plan = QueuePlan::stock().unwrap();
        // The size of the memory behind an element and whether the element is an address or an index.
        let place = |queue: QueueId, element: u32| match queue.number() {
            0x50..=0x57 | 0x60 => (element << 3, 0x40),
            0x58..=0x5f | 0x61 | 0x62 => (element << 3, 0x10),
            0x7e => (element, 0x60),
            0x7f => (element, 0x400),
            _ => (element << 3, 0x20),
        };
        let mut end = 0x47_8200;
        let mut count = 0;
        for (queue, element) in sas_elements(&plan) {
            let (start, size) = place(queue, element);
            assert_eq!(start, end, "{queue:?}");
            assert!(size != 0x400 || start % 0x400 == 0, "{start:#x}");
            end += size;
            count += 1;
        }
        // The area that is free in the stock layout ends at 0xfe380.
        assert_eq!((count, end), (5424, 0x4d_a800));
        assert_eq!(sas_elements(&plan).filter(|(number, _)| *number == queue(0x7e)).count(), 0x100);
    }

    #[test]
    fn every_free_element_leads_back_to_its_memory() {
        let plan = QueuePlan::stock().unwrap();
        for (queue, element) in sas_elements(&plan) {
            let address = if queue.number() < 0x7e { element << 3 } else { element };
            assert_eq!(sas_element_offset(&plan, queue, element), Some(address - 0x40_0000), "{queue:?} {element:#x}");
        }
    }

    #[test]
    fn an_element_that_the_queue_has_not_got_has_no_memory() {
        let plan = QueuePlan::stock().unwrap();
        for number in 0x50..=0x7f {
            let mut own = sas_elements(&plan).filter(|(other, _)| *other == queue(number)).map(|(_, element)| element);
            let (first, second) = (own.next().unwrap(), own.next().unwrap());
            let last = own.last().unwrap();
            let step = second - first;
            // Before the first one, after the last one and between two; an index of 0x10 bytes has a step of 2.
            for element in [first - step, last + step, first + 1, last - 1, 0, u32::MAX] {
                assert_eq!(sas_element_offset(&plan, queue(number), element), None, "{number:#x} {element:#x}");
            }
        }
        // A queue without elements of the SAS block.
        assert_eq!(sas_element_offset(&plan, queue(0x09), 0x47_8200 >> 3), None);
    }

    #[test]
    fn the_number_of_a_memory_names_the_queue_of_its_descriptors() {
        let numbers = [0, 1, 2, 3].map(|space| read_descriptor_queue(space).map(QueueId::number));
        assert_eq!(numbers, [Some(0x7b), Some(0x7c), Some(0x7d), None]);
    }
}
