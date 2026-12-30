//! The table of the devices (ITCT): the format of its entries and who has which.
//!
//! Source: `re/registers/pm8011-sas-phy.md`, 7.2.

use pm8011_proto::sas::{LinkRate, MAX_PHYS};

/// The number of entries.
pub const ITCT_COUNT: usize = 256;
/// The first entry that is given out. The number of an entry is the `itct_handle` of the protocol, where the numbers
/// below this one are those of the PHYs.
const FIRST_INDEX: u16 = MAX_PHYS as u16;

/// The bit of the first word for an entry that is valid.
const VALID: u32 = 1 << 31;
/// The bit of the first word for a SAS device.
const SAS: u32 = 1 << 30;
/// Bit 29 of the first word, always set by the stock firmware (`aap2.mem` `0x80342dc4`).
const ACTIVE: u32 = 1 << 29;
/// The bit of the word [`ItctEntry::QUEUE_WORD`] that the stock firmware sets while it recovers from an error of NCQ.
pub const RECOVERY: u32 = 1 << 31;
/// Bits 15:0 of the second word on a board whose `boot_cfg` does not set them (`aap2.mem` `0x80341840`).
pub const DEFAULT_WORD1_LO: u16 = 0x000a;

/// The number of an entry in bits 13:0 and its generation in bits 15:14.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ItctTag(u16);

impl ItctTag {
    /// Returns the tag that an event names.
    pub const fn from_raw(raw: u16) -> Self {
        Self(raw)
    }

    /// Returns the value for a frame.
    pub const fn raw(self) -> u16 {
        self.0
    }

    /// Returns the number of the entry, the handle of the device.
    pub const fn index(self) -> u16 {
        self.0 & 0x3fff
    }
}

/// What an entry describes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ItctDevice {
    /// A SATA/STP device: 0 for direct-attach SATA, or the 64-bit attached SAS address for STP behind an expander.
    Sata(u64),
    /// A SAS device or expander with its 64-bit SAS address.
    Sas(u64),
}

/// An entry as the hardware reads it.
#[repr(C, align(32))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ItctEntry {
    words: [u32; 24],
}

const _: () = assert!(size_of::<ItctEntry>() == 0x60);

impl ItctEntry {
    /// The number of the word with the active tags of NCQ. The sequencer owns it while the device has commands.
    pub const QUEUE_WORD: usize = 4;

    /// Returns the entry of a new device. `word1_lo` is [`super::SasBootConfig::itct_word1_lo`] of the board.
    pub const fn new(device: ItctDevice, rate: LinkRate, tag: ItctTag, word1_lo: u16) -> Self {
        let (kind, address) = match device {
            ItctDevice::Sata(address) => (0, address),
            ItctDevice::Sas(address) => (SAS, address),
        };
        let mut words = [0; 24];
        words[0] = VALID | kind | ACTIVE | ((rate as u32) << 24) | 0xffff;
        words[1] = ((tag.0 as u32 >> 14) << 30) | word1_lo as u32;
        words[2] = address as u32;
        words[3] = (address >> 32) as u32;
        Self { words }
    }

    /// Returns whether the device is a SATA one.
    pub const fn is_sata(&self) -> bool {
        self.words[0] & SAS == 0
    }

    /// Returns the words.
    pub const fn words(&self) -> &[u32; 24] {
        &self.words
    }
}

/// Who has which entry. The numbers go round, so the next device on a PHY gets another one than the last.
#[derive(Debug, Clone)]
pub struct ItctPool {
    used: [bool; ITCT_COUNT],
    generations: [u8; ITCT_COUNT],
    next: u16,
}

impl ItctPool {
    /// Returns a pool where every entry is free.
    pub const fn new() -> Self {
        Self { used: [false; ITCT_COUNT], generations: [0; ITCT_COUNT], next: FIRST_INDEX }
    }

    /// Takes a free entry, `None` when there is none.
    pub fn allocate(&mut self) -> Option<ItctTag> {
        let last = ITCT_COUNT as u16;
        let index = (self.next..last).chain(FIRST_INDEX..self.next).find(|index| !self.used[usize::from(*index)])?;
        self.used[usize::from(index)] = true;
        self.next = if index + 1 == last { FIRST_INDEX } else { index + 1 };
        Some(ItctTag((u16::from(self.generations[usize::from(index)]) << 14) | index))
    }

    /// Gives an entry back. Its next generation tells late events of this device from those of the next one.
    pub fn free(&mut self, tag: ItctTag) {
        let index = usize::from(tag.index());
        self.used[index] = false;
        self.generations[index] = (self.generations[index] + 1) & 0x3;
    }
}

impl Default for ItctPool {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use pm8011_proto::sas::LinkRate;

    use super::{ItctDevice, ItctEntry, ItctPool, ItctTag};

    #[test]
    fn an_entry_has_the_kind_the_rate_the_generation_and_the_address() {
        let sata = ItctEntry::new(ItctDevice::Sata(0), LinkRate::Gen3, ItctTag(0x0008), 0x000a);
        assert_eq!(sata.words()[..4], [0xaa00_ffff, 0x0000_000a, 0, 0]);
        let stp = ItctEntry::new(ItctDevice::Sata(0x5001_4380_1122_3344), LinkRate::Gen2, ItctTag(0x400a), 0x0014);
        assert_eq!(stp.words()[..4], [0xa900_ffff, 0x4000_0014, 0x1122_3344, 0x5001_4380]);
        // All 16 bits of the board are taken, and none of them gets into the generation.
        let sas = ItctEntry::new(ItctDevice::Sas(0x5000_c500_1234_5678), LinkRate::Gen1, ItctTag(0xc009), 0xffff);
        assert_eq!(sas.words()[..4], [0xe800_ffff, 0xc000_ffff, 0x1234_5678, 0x5000_c500]);
        assert_eq!((sata.is_sata(), stp.is_sata(), sas.is_sata()), (true, true, false));
        assert_eq!((&sata.words()[4..], &sas.words()[4..]), (&[0; 20][..], &[0; 20][..]));
    }

    #[test]
    fn a_handle_is_no_number_of_a_phy_and_the_next_device_has_another() {
        let mut pool = ItctPool::new();
        let mut handles = [0; 3];
        for handle in &mut handles {
            let tag = pool.allocate().unwrap();
            *handle = tag.index();
            pool.free(tag);
        }
        assert_eq!(handles, [8, 9, 10]);
    }

    #[test]
    fn an_entry_that_comes_round_again_has_the_next_generation() {
        let mut pool = ItctPool::new();
        for generation in [0x0000, 0x4000, 0x8000, 0xc000, 0x0000] {
            for index in 8..256 {
                let tag = pool.allocate().unwrap();
                assert_eq!(tag.raw(), generation | index);
                pool.free(tag);
            }
        }
    }

    #[test]
    fn a_used_entry_is_not_given_out() {
        let mut pool = ItctPool::new();
        let first = pool.allocate().unwrap();
        assert_eq!((1..248).filter(|_| pool.allocate().is_some_and(|tag| tag != first)).count(), 247);
        assert_eq!(pool.allocate(), None);
        pool.free(first);
        assert_eq!(pool.allocate().map(ItctTag::raw), Some(0x4008));
    }
}
