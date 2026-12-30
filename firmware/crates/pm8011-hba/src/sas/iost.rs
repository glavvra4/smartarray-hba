//! The table of the commands (IOST): the format of its entries and the commands that are in work.
//!
//! Source: `re/registers/pm8011-sas-phy.md`, 7.3. An entry takes 64 bytes, of which the hardware reads the first 32.
//! The stock firmware keeps its own state in the other half; here it is an [`ActiveCommand`] in the DDR2 and the other
//! half stays 0. The table itself is in the high GSM and is reached through kseg0: whoever accesses an entry keeps the
//! data cache in step with the hardware.

use pm8011_pac::addr::GSM_IOST_COUNT;
use pm8011_pac::sas::PortId;
use pm8011_proto::sas::TmfFunction;

use super::itct::ItctTag;
use crate::transport::CommandId;

/// The number of entries.
pub const IOST_COUNT: usize = GSM_IOST_COUNT;
/// The first entry that is given out: the stock firmware never uses the entry 0 (`aap2.mem` `0x80342530..0x803425b4`).
const FIRST_INDEX: u16 = 1;
/// The number of the word where the hardware counts the bytes it has transferred.
pub const TRANSFERRED_WORD: usize = 3;
/// The number of the word that names the memory of the data in the bits [`SPACE_MASK`].
pub const SPACE_WORD: usize = 1;
/// The bits of the memory of the data: 0 the DDR2, 1 the host, 2 the GSM.
pub const SPACE_MASK: u32 = 0x3;

/// The bit of the first word for a read from the device.
const READ: u32 = 1 << 29;
/// The bit of the first word that every SSP command of the stock firmware has; what it does is not established.
const SSP_ALWAYS: u32 = 1 << 28;
/// The bit of the first word that asks for the FIS of a command that succeeds; that is a conclusion from `CK_COND`.
const RETURN_FIS: u32 = 1 << 21;
/// The bit of the first word for a command without data.
const NO_DATA: u32 = 1 << 20;
/// The bit of the second word for data that a list describes.
const IS_LIST: u32 = 1 << 8;

/// The number of an entry in bits 13:0 and its generation in bits 15:14.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IostTag(u16);

impl IostTag {
    /// Returns the tag that an event names; [`IostPool::get`] tells whether it is one in use.
    pub const fn from_raw(raw: u16) -> Self {
        Self(raw)
    }

    /// Returns the value for a frame.
    pub const fn raw(self) -> u16 {
        self.0
    }

    /// Returns the number of the entry.
    pub const fn index(self) -> u16 {
        self.0 & 0x3fff
    }

    const fn generation(self) -> u8 {
        (self.0 >> 14) as u8
    }
}

/// The kind of a command for the hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IostKind {
    /// An SSP command.
    Ssp,
    /// An STP command.
    Stp,
    /// An STP command whose FIS is wanted after success as well.
    StpWithFis,
    /// A task management function or an SMP request.
    Management,
}

/// The direction of the data, as the device sees the command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// The device sends the data.
    Read,
    /// The device receives the data.
    Write,
}

/// Where the data is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Place {
    /// One buffer in the memory of the host.
    Host(u64),
    /// Buffers in the memory of the host; the value is the reference to their list, see [`super::sgl::bst_entry`].
    HostList(u16),
    /// One buffer in the DDR2, by its physical address.
    Ddr(u32),
}

/// The data of a command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Data {
    /// There is none.
    None,
    /// A transfer in one direction.
    Transfer {
        /// The direction.
        access: Access,
        /// The number of bytes.
        length: u32,
        /// The memory.
        place: Place,
    },
}

impl Data {
    /// Returns the number of bytes.
    pub const fn length(&self) -> u32 {
        match self {
            Self::None => 0,
            Self::Transfer { length, .. } => *length,
        }
    }
}

/// The half of an entry that the hardware reads.
#[repr(C, align(32))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IostEntry {
    words: [u32; 8],
}

const _: () = assert!(size_of::<IostEntry>() == 0x20);

impl IostEntry {
    /// Returns the entry of a new command.
    pub const fn new(kind: IostKind, itct: ItctTag, tag: IostTag, data: Data) -> Self {
        let kind = match kind {
            IostKind::Ssp => 0xc00c_0000 | SSP_ALWAYS,
            IostKind::Stp => 0xc004_0000,
            IostKind::StpWithFis => 0xc004_0000 | RETURN_FIS,
            IostKind::Management => 0xc000_0000,
        };
        let (flags, length, place) = match data {
            Data::None => (NO_DATA, 0, Place::Ddr(0)),
            Data::Transfer { access: Access::Read, length, place } => (READ, length, place),
            Data::Transfer { access: Access::Write, length, place } => (0, length, place),
        };
        // The number of the memory in the bits `SPACE_MASK`.
        let (space, low, high) = match place {
            Place::Host(address) => (1, address as u32, (address >> 32) as u32),
            Place::HostList(reference) => (1 | IS_LIST, 0, reference as u32),
            Place::Ddr(address) => (0, address, 0),
        };
        let owner = ((itct.raw() as u32) << 16) | ((tag.generation() as u32) << 2);
        Self { words: [kind | flags, owner | space, length, 0, low, high, 0, 0] }
    }

    /// Returns the words.
    pub const fn words(&self) -> &[u32; 8] {
        &self.words
    }
}

/// The second buffer of a command, for the answer of the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AnswerBuffer {
    /// The address in the memory of the host.
    pub address: u64,
    /// The length, 0 when there is none.
    pub length: u32,
}

/// Whether a successful `STP_EXEC` command asks for the ending Register D2H FIS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FisReturn {
    /// Only on `DEVICE_ERROR`.
    OnError,
    /// `RETURN_D2H_ALWAYS` on a protocol with a trailing Register D2H FIS (Non-Data, DMA, PIO Data-Out):
    /// completing without a FIS fails with `DmaError` so missing registers never look like zeros.
    Required,
    /// `RETURN_D2H_ALWAYS` on PIO Data-In: per SATA 3.x §11.7 a successful PIO Data-In transfer ends with
    /// PIO Setup + Data FIS and no trailing Register D2H FIS, so the PM8011 sequencer delivers IMQ `0x200`
    /// without a frame (matching `aap2.mem` `0x9c85c39c`); return `Ok` with `fis_len = 0` unless a FIS arrives.
    BestEffort,
}

/// What a command in work is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandKind {
    /// `STP_EXEC`.
    Stp {
        /// The tag of a queued command.
        ncq_tag: Option<u8>,
        /// Whether the host wants the FIS after success as well.
        fis_return: FisReturn,
        /// The host lets the firmware recover from an error of NCQ.
        recovers: bool,
        /// The host itself reads the log of an error of NCQ, after which the device works again.
        reads_error_log: bool,
        /// `DEVICE RESET` or `SRST` deassert: completion aborts all other commands on the PHY and clears NCQ state.
        resets_device: bool,
    },
    /// `SSP_EXEC` to a logical unit.
    Ssp {
        /// The logical unit.
        lun: [u8; 8],
    },
    /// `SSP_TMF`.
    Tmf {
        /// The function.
        function: TmfFunction,
        /// The logical unit.
        lun: [u8; 8],
        /// The command it is about, for a function that manages one.
        managed: Option<IostTag>,
    },
    /// `SMP_EXEC`.
    Smp {
        /// Whether the request body was transferred via DDR (indirect SMP).
        is_indirect: bool,
    },
    /// Internal SMP request issued by the built-in expander discovery state machine.
    DiscoverySmp,
    /// `SMP PHY CONTROL` issued for `TARGET_RESET` on an expander-attached target.
    ResetSmp {
        /// The target being reset.
        target: ItctTag,
    },
    /// The firmware reads the log of the errors of NCQ.
    ReadLog,
}

/// A command that the hardware works on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActiveCommand {
    /// The command of the host, `None` for one of the firmware itself.
    pub id: Option<CommandId>,
    /// The hardware port (`0..7`) the frame was sent on.
    pub port_id: PortId,
    /// The ITCT tag of the target this command addresses.
    pub itct: ItctTag,
    /// What it is.
    pub kind: CommandKind,
    /// The length of the data.
    pub data_len: u32,
    /// The buffer for the answer.
    pub answer: AnswerBuffer,
    /// The list of the data in the DDR2, which is free again after the command.
    pub list: Option<u16>,
    /// When the time of the command is over, `None` without a limit.
    pub deadline_ms: Option<u64>,
    /// The `detail` of the first error whose command the sequencer has not ended yet (`EventKind::Deferred`): the last
    /// event of the command must not pass for a success.
    pub deferred_error: Option<u32>,
    /// The first word of the last event that did not end the command (`EventKind::Ignored`), 0 if none.
    pub last_ignored_head: u32,
    /// The status of that event, 0 if none.
    pub last_ignored_status: u32,
    /// The length of the frame of that event, 0 if none.
    pub last_ignored_frame_len: u16,
    /// How many such events there were; the count stops at its maximum.
    pub ignored_count: u16,
}

impl ActiveCommand {
    /// Returns a command of the firmware itself without data, without an answer and without a limit of time.
    pub const fn new(port_id: PortId, itct: ItctTag, kind: CommandKind) -> Self {
        Self {
            id: None,
            port_id,
            itct,
            kind,
            data_len: 0,
            answer: AnswerBuffer { address: 0, length: 0 },
            list: None,
            deadline_ms: None,
            deferred_error: None,
            last_ignored_head: 0,
            last_ignored_status: 0,
            last_ignored_frame_len: 0,
            ignored_count: 0,
        }
    }

    /// Returns whether the time of the command is over.
    pub fn is_expired(&self, now_ms: u64) -> bool {
        self.deadline_ms.is_some_and(|deadline| deadline <= now_ms)
    }

    /// Returns whether this command expects an SMP response frame.
    pub const fn is_smp(&self) -> bool {
        matches!(self.kind, CommandKind::Smp { .. } | CommandKind::DiscoverySmp | CommandKind::ResetSmp { .. })
    }

    /// Returns whether this is a command to a SATA device.
    pub const fn is_ata(&self) -> bool {
        matches!(self.kind, CommandKind::Stp { .. } | CommandKind::ReadLog)
    }

    /// Returns the tag of a queued command.
    pub const fn ncq_tag(&self) -> Option<u8> {
        match self.kind {
            CommandKind::Stp { ncq_tag, .. } => ncq_tag,
            CommandKind::Ssp { .. }
            | CommandKind::Tmf { .. }
            | CommandKind::Smp { .. }
            | CommandKind::DiscoverySmp
            | CommandKind::ResetSmp { .. }
            | CommandKind::ReadLog => None,
        }
    }

    /// Returns whether the host lets the firmware recover from an error of this queued command.
    pub const fn recovers(&self) -> bool {
        matches!(self.kind, CommandKind::Stp { recovers: true, .. })
    }
}

/// An entry of [`IostPool`] whose empty state is all zero bytes, so static tables live in `.bss` instead of `.data`.
#[derive(Clone, Copy)]
#[repr(u8)]
enum CommandSlot {
    Empty = 0,
    Active(ActiveCommand) = 1,
}

impl CommandSlot {
    const fn is_empty(&self) -> bool {
        matches!(self, Self::Empty)
    }

    const fn as_ref(&self) -> Option<&ActiveCommand> {
        match self {
            Self::Empty => None,
            Self::Active(command) => Some(command),
        }
    }

    const fn as_mut(&mut self) -> Option<&mut ActiveCommand> {
        match self {
            Self::Empty => None,
            Self::Active(command) => Some(command),
        }
    }

    fn take(&mut self) -> Option<ActiveCommand> {
        match core::mem::replace(self, Self::Empty) {
            Self::Empty => None,
            Self::Active(command) => Some(command),
        }
    }
}

/// The commands in work by their entries.
pub struct IostPool {
    commands: [CommandSlot; IOST_COUNT],
    generations: [u8; IOST_COUNT],
    /// Where the search for a free entry starts; 0 stands for [`FIRST_INDEX`], so that an empty pool is all zeros.
    next: u16,
}

impl IostPool {
    /// Returns a pool without commands.
    pub const fn new() -> Self {
        Self { commands: [CommandSlot::Empty; IOST_COUNT], generations: [0; IOST_COUNT], next: 0 }
    }

    /// Takes a free entry for a command, `None` when there is none. The hardware may still have the old contents of the
    /// entry: its copy has to be flushed first.
    pub fn allocate(&mut self, command: ActiveCommand) -> Option<IostTag> {
        let end = IOST_COUNT as u16;
        let start = self.next.max(FIRST_INDEX);
        let index =
            (start..end).chain(FIRST_INDEX..start).find(|index| self.commands[usize::from(*index)].is_empty())?;
        self.commands[usize::from(index)] = CommandSlot::Active(command);
        self.next = (index + 1) % end;
        Some(self.tag(index))
    }

    /// Returns the command of a tag, `None` for one that is over.
    pub fn get(&self, tag: IostTag) -> Option<&ActiveCommand> {
        let command = self.commands.get(usize::from(tag.index()))?.as_ref()?;
        (self.tag(tag.index()) == tag).then_some(command)
    }

    /// Returns a mutable reference to the command of a tag, `None` for one that is over.
    pub fn get_mut(&mut self, tag: IostTag) -> Option<&mut ActiveCommand> {
        let expected = self.tag(tag.index());
        if expected != tag {
            return None;
        }
        self.commands.get_mut(usize::from(tag.index()))?.as_mut()
    }

    /// Returns the command of the entry with a number, if there is one.
    pub fn at(&self, index: u16) -> Option<(IostTag, &ActiveCommand)> {
        let command = self.commands.get(usize::from(index))?.as_ref()?;
        Some((self.tag(index), command))
    }

    /// Returns the commands with their tags.
    pub fn iter(&self) -> impl Iterator<Item = (IostTag, &ActiveCommand)> {
        (0..IOST_COUNT as u16).filter_map(move |index| self.at(index))
    }

    /// Gives the entry of a tag back and returns its command, `None` for one that is over.
    pub fn free(&mut self, tag: IostTag) -> Option<ActiveCommand> {
        self.get(tag)?;
        let index = usize::from(tag.index());
        self.generations[index] = (self.generations[index] + 1) & 0x3;
        self.commands[index].take()
    }

    fn tag(&self, index: u16) -> IostTag {
        IostTag((u16::from(self.generations[usize::from(index)]) << 14) | index)
    }
}

impl Default for IostPool {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use pm8011_pac::sas::PortId;

    use super::{Access, ActiveCommand, CommandKind, Data, IostEntry, IostKind, IostPool, IostTag, Place};
    use crate::sas::itct::{ItctPool, ItctTag};

    fn command(data_len: u32) -> ActiveCommand {
        let command = ActiveCommand::new(PortId::ALL[0], ItctTag::from_raw(8), CommandKind::ReadLog);
        ActiveCommand { data_len, deadline_ms: Some(10), ..command }
    }

    #[test]
    fn an_entry_has_the_words_of_the_stock_firmware() {
        let itct = ItctPool::new().allocate().unwrap();
        let tag = IostTag(0x8003);
        let read = |place| Data::Transfer { access: Access::Read, length: 0x1200, place };
        let write = Data::Transfer { access: Access::Write, length: 512, place: Place::Host(0x1_2345_6789) };
        let smp_ddr = Data::Transfer { access: Access::Write, length: 120, place: Place::Ddr(0x001a_0000) };
        type Case = (IostKind, Data, [u32; 8]);
        let cases: [Case; 7] = [
            (IostKind::Ssp, read(Place::HostList(5)), [0xf00c_0000, 0x0008_0109, 0x1200, 0, 0, 5, 0, 0]),
            (IostKind::Ssp, Data::None, [0xd01c_0000, 0x0008_0008, 0, 0, 0, 0, 0, 0]),
            (IostKind::Stp, write, [0xc004_0000, 0x0008_0009, 512, 0, 0x2345_6789, 1, 0, 0]),
            (IostKind::Stp, read(Place::Ddr(0x18_0000)), [0xe004_0000, 0x0008_0008, 0x1200, 0, 0x18_0000, 0, 0, 0]),
            (IostKind::StpWithFis, Data::None, [0xc034_0000, 0x0008_0008, 0, 0, 0, 0, 0, 0]),
            (IostKind::Management, Data::None, [0xc010_0000, 0x0008_0008, 0, 0, 0, 0, 0, 0]),
            (IostKind::Management, smp_ddr, [0xc000_0000, 0x0008_0008, 120, 0, 0x001a_0000, 0, 0, 0]),
        ];
        for (kind, data, words) in cases {
            assert_eq!(IostEntry::new(kind, itct, tag, data).words(), &words, "{kind:?}, {data:?}");
        }
    }

    #[test]
    fn a_late_event_does_not_find_the_next_command_of_the_entry() {
        let mut pool = IostPool::new();
        let first = pool.allocate(command(1)).unwrap();
        assert_eq!(pool.free(first), Some(command(1)));
        assert_eq!(pool.get(first), None);
        assert_eq!(pool.free(first), None);
        // The numbers go round past the entry 0, which the hardware must never see.
        for index in 2..1024 {
            let tag = pool.allocate(command(2)).unwrap();
            assert_eq!(tag.raw(), index);
            pool.free(tag);
        }
        let second = pool.allocate(command(3)).unwrap();
        assert_eq!((first.raw(), second.raw()), (0x0001, 0x4001));
        assert_eq!((pool.get(first), pool.get(second)), (None, Some(&command(3))));
    }

    #[test]
    fn a_full_pool_takes_no_command() {
        let mut pool = IostPool::new();
        assert!((1..1024).all(|index| pool.allocate(command(index)).is_some()));
        assert_eq!(pool.allocate(command(0)), None);
        assert_eq!((pool.iter().count(), pool.at(0)), (1023, None));
    }

    #[test]
    fn a_tag_that_no_entry_has_is_no_command() {
        assert_eq!(IostPool::new().get(IostTag::from_raw(0x3fff)), None);
    }

    #[test]
    fn a_command_expires_at_its_deadline() {
        assert_eq!([9, 10].map(|now| command(0).is_expired(now)), [false, true]);
        assert!(!ActiveCommand { deadline_ms: None, ..command(0) }.is_expired(u64::MAX));
    }
}
