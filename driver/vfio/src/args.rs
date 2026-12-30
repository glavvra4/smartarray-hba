//! The command line.

use std::ffi::{OsStr, OsString};
use std::fmt;
use std::path::PathBuf;
use std::str::FromStr;

use pm8011_proto::flash::FlashBank;
use pm8011_proto::sas::{PhyAction, PhyControlCmd, TargetResetAction};

use crate::bmic::{EmbeddedPolicy, IlaPolicy};
use crate::client::{FlashRange, PhyId, TargetHandle, TargetId};

/// The text about the usage, printed after an error of the command line.
pub(crate) const USAGE: &str = "\
Usage: pm8011-vfio bar0 <PCI address> <probe | read-log | emergency-switch-bank <1|2>>
       pm8011-vfio drv </dev/pm8011_hbaN> <command>
       pm8011-vfio <group> <PCI address> <command> [--allow-bus-reset]
       pm8011-vfio bmic-dump <sg device> <8 MiB dump>
       pm8011-vfio bmic-flash <sg device> <4 MiB image> [--allow-ila-change] [--allow-embedded]

Flash access on a card running stock firmware, via the hpsa driver:
  bmic-dump            read the entire flash into a new file
  bmic-flash           write an image to the inactive bank; the ILA bootblock must match
                       the flash, otherwise nothing is written
  --allow-ila-change   allow a different ILA bootblock: there is no backup copy, and a failed
                       write requires an external programmer to recover the card
  --allow-embedded     allow flashing an embedded controller (such as P410i)

Card running PM8011-HBA firmware without vfio-pci, directly via sysfs resource0:
  bar0                 non-DMA commands only: probe, read-log and emergency-switch-bank; the card
                       is neither reset nor placed into D3hot

Card running PM8011-HBA firmware via the pm8011_hba kernel module (no vfio-pci or bus reset):
  drv                  all commands below with the same arguments, except --allow-bus-reset

Commands for a card running PM8011-HBA firmware via vfio-pci:
  --allow-bus-reset    allow the Secondary Bus Reset that the kernel performs on open/close:
                       on some hosts it locks up the machine until power-cycled
  probe                read-only: firmware, board, capabilities
  identify             IDENTIFY_CONTROLLER
  echo-dma [bytes]     ECHO_DMA with CRC-32 and data verification (default: 4096)
  phy-info             PHY link states and error counters
  phy-reset <phy>      HARD_RESET device on PHY (alias for phy-control <phy> hard-reset)
  phy-control <phy> <enable|disable|link-reset|hard-reset|clear-counters> [--rate 1.5g|3g|6g]
                       control PHY action and optional comma-separated rate mask
  target-list          list all targets (direct-attach and behind SAS expanders) with ITCT handles
  target-reset <handle> <link|hard>
                       reset a single target by ITCT handle (8..255) without resetting the expander uplink
  sat-identify <target>
                       ATA IDENTIFY DEVICE to a SATA disk (PHY 0..7 or target handle 8..255)
  scsi-inquiry <target>
                       SCSI INQUIRY to a SAS disk (PHY 0..7 or target handle 8..255)
  read-log             read-only: firmware log ring, including after a halt/fault
  load-wcs <file>      load SAS PHY microcode (2048 B) to enable disk links
  flash-info           flash chip, banks and their image status
  flash-read <offset> <length> <file>
                       read flash range into a new file; numbers are decimal or 0x...
  flash-switch-bank <1|2> [--allow-embedded]
                       select boot bank for next start; firmware rejects banks without a valid image
  flash-update-inactive <4 MiB image> [--allow-embedded]
                       write image to the inactive bank and select it; ILA bootblock is not written
                       and must match the flash
  emergency-switch-bank <1|2>
                       same as flash-switch-bank, via BAR0 registers only (no queues or DMA),
                       even after firmware stops with an error

Examples: pm8011-vfio bar0 0000:01:00.0 probe
          pm8011-vfio drv /dev/pm8011_hba0 flash-info
          pm8011-vfio drv /dev/pm8011_hba0 phy-control 0 enable --rate 3g,6g
          pm8011-vfio 17 0000:01:00.0 identify
          pm8011-vfio 17 0000:01:00.0 flash-read 0x400000 0x10000 selector.bin
          pm8011-vfio bmic-dump /dev/sg0 dump-a.bin";

const DEFAULT_ECHO_LEN: u32 = 4096;

/// The names of arguments that more than one form of the command line has.
const IMAGE_FILE: &str = "image file";
const FLASH_OUTPUT: &str = "flash output file";

/// The PCI address of a function, `0000:01:00.0`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct PciAddress(String);

impl PciAddress {
    /// Returns the address as sysfs and VFIO write it.
    pub(crate) fn as_str(&self) -> &str {
        &self.0
    }

    /// Returns the address of the text, `None` when it does not have the format of sysfs.
    fn parse(text: &str) -> Option<Self> {
        let (domain, rest) = text.split_once(':')?;
        let (bus, rest) = rest.split_once(':')?;
        let (device, function) = rest.split_once('.')?;
        let is_valid = (4..=8).contains(&domain.len())
            && is_hex(domain)
            && bus.len() == 2
            && is_hex(bus)
            && device.len() == 2
            && is_hex(device)
            && matches!(device.as_bytes()[0], b'0' | b'1')
            && matches!(function.as_bytes(), [b'0'..=b'7']);
        is_valid.then(|| Self(text.to_ascii_lowercase()))
    }
}

fn is_hex(text: &str) -> bool {
    text.bytes().all(|byte| byte.is_ascii_hexdigit())
}

/// What to do with the card.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Command {
    /// Only reads the registers and the table.
    Probe,
    /// Only reads the log of the firmware.
    ReadLog,
    /// Starts a queue and runs a command of the protocol.
    Run(Action),
    /// `LOAD_WCS` with the microcode of the file.
    LoadWcs(PathBuf),
    /// `FLASH_READ` to a new file.
    FlashRead { range: FlashRange, output: PathBuf },
    /// `FLASH_SWITCH_BANK` with optional embedded-controller confirmation.
    FlashSwitchBank { bank: FlashBank, embedded: EmbeddedPolicy },
    /// `FLASH_WRITE_SECTOR` of the image to the bank that does not run, then `FLASH_SWITCH_BANK`.
    FlashUpdateInactive { image: PathBuf, embedded: EmbeddedPolicy },
    /// The choice of the bank through the registers alone, without a queue.
    EmergencySwitchBank(FlashBank),
}

/// A command that needs a queue and no file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Action {
    /// `IDENTIFY_CONTROLLER`.
    Identify,
    /// `ECHO_DMA` of so many bytes.
    EchoDma(u32),
    /// `PHY_INFO`.
    PhyInfo,
    /// `PHY_CONTROL` with a hard reset.
    PhyReset(PhyId),
    /// `PHY_CONTROL` with any action and optional rate mask.
    PhyControl { phy: PhyId, action: PhyAction, rate_mask: u8 },
    /// `TARGET_LIST`.
    TargetList,
    /// `TARGET_RESET` for one target handle.
    TargetReset { handle: TargetHandle, action: TargetResetAction },
    /// `STP_EXEC` with IDENTIFY DEVICE.
    SatIdentify(TargetId),
    /// `SSP_EXEC` with INQUIRY.
    ScsiInquiry(TargetId),
    /// `FLASH_INFO`.
    FlashInfo,
}

/// A command that needs neither a queue nor DMA, so BAR0 alone is enough for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Bar0Command {
    /// [`Command::Probe`].
    Probe,
    /// [`Command::ReadLog`].
    ReadLog,
    /// [`Command::EmergencySwitchBank`].
    EmergencySwitchBank(FlashBank),
}

impl Bar0Command {
    /// Returns whether the command writes to BAR0.
    pub(crate) const fn needs_write(self) -> bool {
        match self {
            Self::Probe | Self::ReadLog => false,
            Self::EmergencySwitchBank(_) => true,
        }
    }
}

impl From<Bar0Command> for Command {
    fn from(command: Bar0Command) -> Self {
        match command {
            Bar0Command::Probe => Self::Probe,
            Bar0Command::ReadLog => Self::ReadLog,
            Bar0Command::EmergencySwitchBank(bank) => Self::EmergencySwitchBank(bank),
        }
    }
}

/// A command of the flash, which the kernel module has a request for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum KernelFlashCommand {
    /// [`Action::FlashInfo`].
    Info,
    /// [`Command::FlashRead`].
    Read { range: FlashRange, output: PathBuf },
    /// [`Command::FlashSwitchBank`].
    SwitchBank { bank: FlashBank, embedded: EmbeddedPolicy },
    /// [`Command::FlashUpdateInactive`].
    UpdateInactive { image: PathBuf, embedded: EmbeddedPolicy },
}

/// Whether the card may be opened when the kernel is going to reset its bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum BusResetPolicy {
    /// Such a card is not opened.
    Refuse,
    /// The human has checked that the host survives the reset.
    Allow,
}

/// A command to the card, and not to its flash, through the character device of the kernel module.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum KernelCardCommand {
    /// Prints the state of the driver and the configuration table.
    Probe,
    /// Prints the log of the firmware.
    ReadLog,
    /// Runs `IDENTIFY_CONTROLLER`.
    Identify,
    /// Runs `ECHO_DMA` with so many bytes.
    EchoDma(u32),
    /// Prints the table of the PHYs.
    PhyInfo,
    /// Resets a PHY.
    PhyReset(PhyId),
    /// Controls a PHY with any action and optional rate mask.
    PhyControl { phy: PhyId, action: PhyAction, rate_mask: u8 },
    /// Lists all direct-attach and expander targets.
    TargetList,
    /// Resets one target by ITCT handle.
    TargetReset { handle: TargetHandle, action: TargetResetAction },
    /// Asks a SATA disk who it is (by PHY or ITCT handle).
    SatIdentify(TargetId),
    /// Asks a SAS disk who it is (by PHY or ITCT handle).
    ScsiInquiry(TargetId),
    /// Loads the microcode of the SAS block from the file.
    LoadWcs(PathBuf),
    /// Chooses the bank without the queues.
    EmergencySwitchBank(FlashBank),
}

impl KernelCardCommand {
    /// Parses the arguments after the name of the command.
    fn parse(name: String, args: &mut impl Iterator<Item = OsString>) -> Result<Self, ArgsError> {
        Ok(match name.as_str() {
            "probe" => Self::Probe,
            "read-log" => Self::ReadLog,
            "identify" => Self::Identify,
            "echo-dma" => Self::EchoDma(parse_echo_len(args.next())?),
            "phy-info" => Self::PhyInfo,
            "phy-reset" => Self::PhyReset(parse_phy(args.next())?),
            "phy-control" => {
                let mut peek = args.peekable();
                let (phy, action, rate_mask) = parse_phy_control(&mut peek)?;
                if let Some(extra) = peek.next() {
                    return Err(ArgsError::Extra(extra.to_string_lossy().into_owned()));
                }
                Self::PhyControl { phy, action, rate_mask }
            }
            "target-list" => Self::TargetList,
            "target-reset" => {
                let handle = parse_target_handle(args.next())?;
                let action = parse_target_reset_action(args.next())?;
                Self::TargetReset { handle, action }
            }
            "sat-identify" => Self::SatIdentify(parse_target_id(args.next())?),
            "scsi-inquiry" => Self::ScsiInquiry(parse_target_id(args.next())?),
            "load-wcs" => Self::LoadWcs(parse_path("microcode file", args.next())?),
            "emergency-switch-bank" => Self::EmergencySwitchBank(parse_bank(args.next())?),
            _ => return Err(ArgsError::Invalid("command", name)),
        })
    }
}

/// What the human asks for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Invocation {
    /// A command to a card that belongs to `vfio-pci`.
    Card(Args),
    /// A command to a card through `resource0` of sysfs, without `vfio-pci`.
    Bar0 { address: PciAddress, command: Bar0Command },
    /// A command to the flash through the character device of the kernel module.
    Kernel { device: PathBuf, command: KernelFlashCommand },
    /// Any other command through the character device of the kernel module.
    KernelCard { device: PathBuf, command: KernelCardCommand },
    /// The read of the flash through a file of SCSI generic.
    BmicDump { device: PathBuf, output: PathBuf },
    /// The write of an image through a file of SCSI generic.
    BmicFlash { device: PathBuf, image: PathBuf, ila: IlaPolicy, embedded: EmbeddedPolicy },
}

impl Invocation {
    /// Parses the arguments, without the name of the program.
    ///
    /// # Errors
    ///
    /// [`ArgsError`] of the first argument that is wrong.
    pub(crate) fn parse(args: impl IntoIterator<Item = OsString>) -> Result<Self, ArgsError> {
        const DEVICE: &str = "sg device";
        let mut args = args.into_iter();
        let first = args.next();
        match first.as_deref().and_then(OsStr::to_str) {
            Some("bar0") => {
                let address = parse_address(args.next())?;
                let command = parse_text("command", args.next())?;
                let command = match command.as_str() {
                    "probe" => Bar0Command::Probe,
                    "read-log" => Bar0Command::ReadLog,
                    "emergency-switch-bank" => Bar0Command::EmergencySwitchBank(parse_bank(args.next())?),
                    _ => return Err(ArgsError::Invalid("non-DMA command for bar0", command)),
                };
                refuse_extra(args.next())?;
                Ok(Self::Bar0 { address, command })
            }
            Some("drv") => {
                let device = parse_path("/dev/pm8011_hbaN device", args.next())?;
                let command = parse_text("command", args.next())?;
                let command = match command.as_str() {
                    "flash-info" => KernelFlashCommand::Info,
                    "flash-read" => {
                        let range = parse_flash_range(args.next(), args.next())?;
                        let output = parse_path(FLASH_OUTPUT, args.next())?;
                        KernelFlashCommand::Read { range, output }
                    }
                    "flash-switch-bank" => {
                        let bank = parse_bank(args.next())?;
                        let embedded = parse_optional_embedded(&mut args)?;
                        KernelFlashCommand::SwitchBank { bank, embedded }
                    }
                    "flash-update-inactive" => {
                        let image = parse_path(IMAGE_FILE, args.next())?;
                        let embedded = parse_optional_embedded(&mut args)?;
                        KernelFlashCommand::UpdateInactive { image, embedded }
                    }
                    _ => {
                        let command = KernelCardCommand::parse(command, &mut args)?;
                        refuse_extra(args.next())?;
                        return Ok(Self::KernelCard { device, command });
                    }
                };
                refuse_extra(args.next())?;
                Ok(Self::Kernel { device, command })
            }
            Some("bmic-dump") => {
                let device = parse_path(DEVICE, args.next())?;
                let output = parse_path("dump file", args.next())?;
                refuse_extra(args.next())?;
                Ok(Self::BmicDump { device, output })
            }
            Some("bmic-flash") => {
                let device = parse_path(DEVICE, args.next())?;
                let image = parse_path(IMAGE_FILE, args.next())?;
                let mut ila = IlaPolicy::Keep;
                let mut embedded = EmbeddedPolicy::Refuse;
                for flag in args {
                    match flag.as_os_str().to_str() {
                        Some("--allow-ila-change") if ila == IlaPolicy::Keep => ila = IlaPolicy::AllowChange,
                        Some("--allow-embedded") if embedded == EmbeddedPolicy::Refuse => {
                            embedded = EmbeddedPolicy::Allow;
                        }
                        _ => return Err(ArgsError::Extra(flag.to_string_lossy().into_owned())),
                    }
                }
                Ok(Self::BmicFlash { device, image, ila, embedded })
            }
            _ => Args::parse(first.into_iter().chain(args)).map(Self::Card),
        }
    }
}

/// The command line of a card that belongs to `vfio-pci`, after the check.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Args {
    /// The number of the IOMMU group, the name of a file in `/dev/vfio`.
    pub(crate) group: u32,
    /// The card.
    pub(crate) address: PciAddress,
    /// What to do.
    pub(crate) command: Command,
    /// Whether a reset of the bus is accepted.
    pub(crate) bus_reset: BusResetPolicy,
}

/// Why the command line is refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum ArgsError {
    /// The argument with the name is absent.
    Missing(&'static str),
    /// The argument with the name has a wrong value.
    Invalid(&'static str, String),
    /// There is one argument too many.
    Extra(String),
}

impl fmt::Display for ArgsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Missing(name) => write!(f, "missing argument: {name}"),
            Self::Invalid(name, value) => write!(f, "invalid {name}: {value:?}"),
            Self::Extra(value) => write!(f, "unexpected extra argument: {value:?}"),
        }
    }
}

impl std::error::Error for ArgsError {}

impl Args {
    /// Parses the arguments, without the name of the program.
    ///
    /// # Errors
    ///
    /// [`ArgsError`] of the first argument that is wrong.
    pub(crate) fn parse(args: impl IntoIterator<Item = OsString>) -> Result<Self, ArgsError> {
        const ALLOW_BUS_RESET: &str = "--allow-bus-reset";
        let mut args = args.into_iter().peekable();
        let group = parse_number("IOMMU group number", args.next())?;
        let address = parse_address(args.next())?;
        let command = parse_text("command", args.next())?;
        let command = match command.as_str() {
            "probe" => Command::Probe,
            "read-log" => Command::ReadLog,
            "identify" => Command::Run(Action::Identify),
            // The length may be absent, and the flag is not one.
            "echo-dma" => {
                let len = args.next_if(|arg| arg.as_os_str() != ALLOW_BUS_RESET);
                Command::Run(Action::EchoDma(parse_echo_len(len)?))
            }
            "phy-info" => Command::Run(Action::PhyInfo),
            "phy-reset" => Command::Run(Action::PhyReset(parse_phy(args.next())?)),
            "phy-control" => {
                let (phy, action, rate_mask) = parse_phy_control(&mut args)?;
                Command::Run(Action::PhyControl { phy, action, rate_mask })
            }
            "target-list" => Command::Run(Action::TargetList),
            "target-reset" => {
                let handle = parse_target_handle(args.next())?;
                let action = parse_target_reset_action(args.next())?;
                Command::Run(Action::TargetReset { handle, action })
            }
            "sat-identify" => Command::Run(Action::SatIdentify(parse_target_id(args.next())?)),
            "scsi-inquiry" => Command::Run(Action::ScsiInquiry(parse_target_id(args.next())?)),
            "load-wcs" => Command::LoadWcs(parse_path("microcode file", args.next())?),
            "flash-info" => Command::Run(Action::FlashInfo),
            "flash-read" => {
                let range = parse_flash_range(args.next(), args.next())?;
                let output = parse_path(FLASH_OUTPUT, args.next())?;
                Command::FlashRead { range, output }
            }
            "flash-switch-bank" => {
                let bank = parse_bank(args.next())?;
                let (embedded, bus_reset) = parse_vfio_flash_flags(&mut args)?;
                return Ok(Self { group, address, command: Command::FlashSwitchBank { bank, embedded }, bus_reset });
            }
            "flash-update-inactive" => {
                let image = parse_path(IMAGE_FILE, args.next())?;
                let (embedded, bus_reset) = parse_vfio_flash_flags(&mut args)?;
                return Ok(Self {
                    group,
                    address,
                    command: Command::FlashUpdateInactive { image, embedded },
                    bus_reset,
                });
            }
            "emergency-switch-bank" => Command::EmergencySwitchBank(parse_bank(args.next())?),
            _ => return Err(ArgsError::Invalid("command", command)),
        };
        let bus_reset = match args.next_if(|arg| arg.as_os_str() == ALLOW_BUS_RESET) {
            Some(_) => BusResetPolicy::Allow,
            None => BusResetPolicy::Refuse,
        };
        refuse_extra(args.next())?;
        Ok(Self { group, address, command, bus_reset })
    }
}

fn parse_address(arg: Option<OsString>) -> Result<PciAddress, ArgsError> {
    const NAME: &str = "PCI address";
    let text = parse_text(NAME, arg)?;
    PciAddress::parse(&text).ok_or(ArgsError::Invalid(NAME, text))
}

/// Returns the argument as text; what is not UTF-8 is replaced, and no value of the command line has it.
fn parse_text(name: &'static str, arg: Option<OsString>) -> Result<String, ArgsError> {
    arg.map(|arg| arg.to_string_lossy().into_owned()).ok_or(ArgsError::Missing(name))
}

fn parse_path(name: &'static str, arg: Option<OsString>) -> Result<PathBuf, ArgsError> {
    arg.map(PathBuf::from).ok_or(ArgsError::Missing(name))
}

fn refuse_extra(arg: Option<OsString>) -> Result<(), ArgsError> {
    match arg {
        Some(extra) => Err(ArgsError::Extra(extra.to_string_lossy().into_owned())),
        None => Ok(()),
    }
}

/// Parses an optional `--allow-embedded` trailing flag.
fn parse_optional_embedded(args: &mut impl Iterator<Item = OsString>) -> Result<EmbeddedPolicy, ArgsError> {
    match args.next() {
        None => Ok(EmbeddedPolicy::Refuse),
        Some(flag) if flag.as_os_str() == "--allow-embedded" => Ok(EmbeddedPolicy::Allow),
        Some(extra) => Err(ArgsError::Extra(extra.to_string_lossy().into_owned())),
    }
}

/// Parses optional `--allow-embedded` and `--allow-bus-reset` trailing flags in either order, without duplicates.
fn parse_vfio_flash_flags(
    args: &mut impl Iterator<Item = OsString>,
) -> Result<(EmbeddedPolicy, BusResetPolicy), ArgsError> {
    let mut embedded = EmbeddedPolicy::Refuse;
    let mut bus_reset = BusResetPolicy::Refuse;
    for flag in args {
        match flag.as_os_str().to_str() {
            Some("--allow-embedded") if embedded == EmbeddedPolicy::Refuse => embedded = EmbeddedPolicy::Allow,
            Some("--allow-bus-reset") if bus_reset == BusResetPolicy::Refuse => bus_reset = BusResetPolicy::Allow,
            _ => return Err(ArgsError::Extra(flag.to_string_lossy().into_owned())),
        }
    }
    Ok((embedded, bus_reset))
}

/// Parses a decimal number of digits only: `FromStr` would accept a plus as well.
fn parse_number<T: FromStr>(name: &'static str, arg: Option<OsString>) -> Result<T, ArgsError> {
    let text = parse_text(name, arg)?;
    let number = if text.starts_with('+') { None } else { text.parse().ok() };
    number.ok_or(ArgsError::Invalid(name, text))
}

/// Parses a decimal number, or a hexadecimal one after `0x` or `0X`.
fn parse_flash_number(name: &'static str, arg: Option<OsString>) -> Result<u32, ArgsError> {
    let text = parse_text(name, arg)?;
    let (digits, radix) =
        text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")).map_or((text.as_str(), 10), |digits| (digits, 16));
    let number = if digits.starts_with('+') { None } else { u32::from_str_radix(digits, radix).ok() };
    number.ok_or(ArgsError::Invalid(name, text))
}

fn parse_phy_action(arg: Option<OsString>) -> Result<PhyAction, ArgsError> {
    const NAME: &str = "PHY action";
    let text = parse_text(NAME, arg)?;
    match text.as_str() {
        "enable" => Ok(PhyAction::Enable),
        "disable" => Ok(PhyAction::Disable),
        "link-reset" => Ok(PhyAction::LinkReset),
        "hard-reset" => Ok(PhyAction::HardReset),
        "clear-counters" => Ok(PhyAction::ClearCounters),
        _ => Err(ArgsError::Invalid(NAME, text)),
    }
}

fn parse_rate_mask(arg: Option<OsString>) -> Result<u8, ArgsError> {
    const NAME: &str = "PHY rate (1.5g, 3g, 6g)";
    let text = parse_text(NAME, arg)?;
    let mut mask = 0_u8;
    for part in text.split(',') {
        mask |= match part.to_ascii_lowercase().as_str() {
            "1.5g" | "gen1" => PhyControlCmd::RATE_GEN1,
            "3g" | "3.0g" | "gen2" => PhyControlCmd::RATE_GEN2,
            "6g" | "6.0g" | "gen3" => PhyControlCmd::RATE_GEN3,
            _ => return Err(ArgsError::Invalid(NAME, text)),
        };
    }
    Ok(mask)
}

fn parse_phy_control(
    args: &mut std::iter::Peekable<impl Iterator<Item = OsString>>,
) -> Result<(PhyId, PhyAction, u8), ArgsError> {
    let phy = parse_phy(args.next())?;
    let action = parse_phy_action(args.next())?;
    let rate_mask =
        if args.next_if(|arg| arg.as_os_str() == "--rate").is_some() { parse_rate_mask(args.next())? } else { 0 };
    Ok((phy, action, rate_mask))
}

fn parse_flash_range(offset: Option<OsString>, len: Option<OsString>) -> Result<FlashRange, ArgsError> {
    let offset = parse_flash_number("flash offset", offset)?;
    let len = parse_flash_number("length in bytes", len)?;
    let invalid = || ArgsError::Invalid("offset and length within 8 MiB", format!("{offset:#x} {len:#x}"));
    FlashRange::new(offset, len).ok_or_else(invalid)
}

fn parse_bank(arg: Option<OsString>) -> Result<FlashBank, ArgsError> {
    const NAME: &str = "bank number (1 or 2)";
    let number: u8 = parse_number(NAME, arg)?;
    FlashBank::from_raw(number).ok_or_else(|| ArgsError::Invalid(NAME, number.to_string()))
}

fn parse_phy(arg: Option<OsString>) -> Result<PhyId, ArgsError> {
    const NAME: &str = "PHY number (0 to 7)";
    let number: u8 = parse_number(NAME, arg)?;
    PhyId::new(number).ok_or_else(|| ArgsError::Invalid(NAME, number.to_string()))
}

fn parse_u16_dec_or_hex(name: &'static str, arg: Option<OsString>) -> Result<u16, ArgsError> {
    let text = parse_text(name, arg)?;
    let (digits, radix) =
        text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")).map_or((text.as_str(), 10), |digits| (digits, 16));
    let number = if digits.starts_with('+') { None } else { u16::from_str_radix(digits, radix).ok() };
    number.ok_or(ArgsError::Invalid(name, text))
}

fn parse_target_handle(arg: Option<OsString>) -> Result<TargetHandle, ArgsError> {
    const NAME: &str = "target handle (8 to 255)";
    let number = parse_u16_dec_or_hex(NAME, arg)?;
    TargetHandle::new(number).ok_or_else(|| ArgsError::Invalid(NAME, number.to_string()))
}

fn parse_target_id(arg: Option<OsString>) -> Result<TargetId, ArgsError> {
    const NAME: &str = "PHY number (0..7) or target handle (8..255)";
    let number = parse_u16_dec_or_hex(NAME, arg)?;
    TargetId::new(number).ok_or_else(|| ArgsError::Invalid(NAME, number.to_string()))
}

fn parse_target_reset_action(arg: Option<OsString>) -> Result<TargetResetAction, ArgsError> {
    const NAME: &str = "target reset action (link or hard)";
    let text = parse_text(NAME, arg)?;
    match text.as_str() {
        "link" => Ok(TargetResetAction::LinkReset),
        "hard" => Ok(TargetResetAction::HardReset),
        _ => Err(ArgsError::Invalid(NAME, text)),
    }
}

fn parse_echo_len(arg: Option<OsString>) -> Result<u32, ArgsError> {
    const NAME: &str = "length in bytes";
    if arg.is_none() {
        return Ok(DEFAULT_ECHO_LEN);
    }
    match parse_number::<u32>(NAME, arg)? {
        0 => Err(ArgsError::Invalid(NAME, "0".to_owned())),
        len => Ok(len),
    }
}

#[cfg(test)]
mod tests {
    use pm8011_proto::flash::FlashBank;

    use super::{
        Action, Args, ArgsError, Bar0Command, BusResetPolicy, Command, Invocation, KernelCardCommand,
        KernelFlashCommand, PciAddress,
    };
    use crate::bmic::{EmbeddedPolicy, IlaPolicy};
    use crate::client::{FlashRange, PhyId, TargetHandle, TargetId};
    use pm8011_proto::sas::{PhyAction, PhyControlCmd, TargetResetAction};

    fn parse(line: &str) -> Result<Args, ArgsError> {
        Args::parse(line.split_whitespace().map(Into::into))
    }

    fn invocation(line: &str) -> Result<Invocation, ArgsError> {
        Invocation::parse(line.split_whitespace().map(Into::into))
    }

    #[test]
    fn the_first_word_tells_the_flash_from_a_card_of_vfio() {
        let (device, image) = (|| "/dev/sg0".into(), || "a.bin".into());
        let flash = |ila, embedded| Invocation::BmicFlash { device: device(), image: image(), ila, embedded };
        let cases = [
            ("bmic-dump /dev/sg0 a.bin", Invocation::BmicDump { device: device(), output: image() }),
            ("bmic-flash /dev/sg0 a.bin", flash(IlaPolicy::Keep, EmbeddedPolicy::Refuse)),
            ("bmic-flash /dev/sg0 a.bin --allow-ila-change", flash(IlaPolicy::AllowChange, EmbeddedPolicy::Refuse)),
            ("bmic-flash /dev/sg0 a.bin --allow-embedded", flash(IlaPolicy::Keep, EmbeddedPolicy::Allow)),
            (
                "bmic-flash /dev/sg0 a.bin --allow-embedded --allow-ila-change",
                flash(IlaPolicy::AllowChange, EmbeddedPolicy::Allow),
            ),
            ("1 0000:01:00.0 probe", Invocation::Card(parse("1 0000:01:00.0 probe").unwrap())),
        ];
        for (line, expected) in cases {
            assert_eq!(invocation(line), Ok(expected), "{line}");
        }
    }

    #[test]
    fn phy_control_parses_action_and_rates_and_uppercase_hex_flash_numbers() {
        let phy = PhyId::new(2).unwrap();
        assert_eq!(
            invocation("drv /dev/pm8011_hba0 phy-control 2 enable --rate 3g,6g"),
            Ok(Invocation::KernelCard {
                device: "/dev/pm8011_hba0".into(),
                command: KernelCardCommand::PhyControl {
                    phy,
                    action: PhyAction::Enable,
                    rate_mask: PhyControlCmd::RATE_GEN2 | PhyControlCmd::RATE_GEN3,
                },
            })
        );
        assert_eq!(
            parse("1 0000:01:00.0 phy-control 2 clear-counters --allow-bus-reset").unwrap().command,
            Command::Run(Action::PhyControl { phy, action: PhyAction::ClearCounters, rate_mask: 0 })
        );
        assert_eq!(
            parse("1 0000:01:00.0 flash-read 0X400000 0X10000 a.bin").unwrap().command,
            Command::FlashRead { range: FlashRange::new(0x40_0000, 0x1_0000).unwrap(), output: "a.bin".into() }
        );
    }

    #[test]
    fn a_wrong_command_to_the_flash_is_refused() {
        let extra = |value: &str| ArgsError::Extra(value.to_owned());
        for (line, error) in [
            ("", ArgsError::Missing("IOMMU group number")),
            ("bmic-read /dev/sg0", ArgsError::Invalid("IOMMU group number", "bmic-read".to_owned())),
            ("bmic-dump", ArgsError::Missing("sg device")),
            ("bmic-dump /dev/sg0", ArgsError::Missing("dump file")),
            ("bmic-dump /dev/sg0 a.bin b", extra("b")),
            ("bmic-flash", ArgsError::Missing("sg device")),
            ("bmic-flash /dev/sg0", ArgsError::Missing("image file")),
            ("bmic-flash /dev/sg0 a.bin --allow-ila", extra("--allow-ila")),
            ("bmic-flash /dev/sg0 a.bin --allow-ila-change b", extra("b")),
        ] {
            assert_eq!(invocation(line), Err(error), "{line}");
        }
    }

    #[test]
    fn bar0_takes_the_commands_without_dma() {
        let address = PciAddress::parse("0000:01:00.0").unwrap();
        for (line, command, needs_write) in [
            ("probe", Bar0Command::Probe, false),
            ("read-log", Bar0Command::ReadLog, false),
            ("emergency-switch-bank 1", Bar0Command::EmergencySwitchBank(FlashBank::First), true),
        ] {
            let expected = Invocation::Bar0 { address: address.clone(), command };
            assert_eq!(invocation(&format!("bar0 0000:01:00.0 {line}")), Ok(expected), "{line}");
            assert_eq!(command.needs_write(), needs_write, "{line}");
        }
    }

    #[test]
    fn bar0_refuses_everything_else() {
        let invalid = |name, value: &str| ArgsError::Invalid(name, value.to_owned());
        for (line, error) in [
            ("bar0", ArgsError::Missing("PCI address")),
            ("bar0 17", invalid("PCI address", "17")),
            ("bar0 0000:01:00.0", ArgsError::Missing("command")),
            ("bar0 0000:01:00.0 echo-dma", invalid("non-DMA command for bar0", "echo-dma")),
            ("bar0 0000:01:00.0 identify", invalid("non-DMA command for bar0", "identify")),
            ("bar0 0000:01:00.0 emergency-switch-bank", ArgsError::Missing("bank number (1 or 2)")),
            ("bar0 0000:01:00.0 emergency-switch-bank 3", invalid("bank number (1 or 2)", "3")),
            ("bar0 0000:01:00.0 probe --allow-bus-reset", ArgsError::Extra("--allow-bus-reset".to_owned())),
        ] {
            assert_eq!(invocation(line), Err(error), "{line}");
        }
    }

    #[test]
    fn drv_takes_the_commands_of_the_flash() {
        let range = FlashRange::new(0x40_0000, 0x1_0000).unwrap();
        for (line, command) in [
            ("flash-info", KernelFlashCommand::Info),
            ("flash-read 0x400000 65536 a.bin", KernelFlashCommand::Read { range, output: "a.bin".into() }),
            (
                "flash-switch-bank 1",
                KernelFlashCommand::SwitchBank { bank: FlashBank::First, embedded: EmbeddedPolicy::Refuse },
            ),
            (
                "flash-switch-bank 2 --allow-embedded",
                KernelFlashCommand::SwitchBank { bank: FlashBank::Second, embedded: EmbeddedPolicy::Allow },
            ),
            (
                "flash-update-inactive a.bin",
                KernelFlashCommand::UpdateInactive { image: "a.bin".into(), embedded: EmbeddedPolicy::Refuse },
            ),
            (
                "flash-update-inactive a.bin --allow-embedded",
                KernelFlashCommand::UpdateInactive { image: "a.bin".into(), embedded: EmbeddedPolicy::Allow },
            ),
        ] {
            let expected = Invocation::Kernel { device: "/dev/pm8011_hba0".into(), command };
            assert_eq!(invocation(&format!("drv /dev/pm8011_hba0 {line}")), Ok(expected), "{line}");
        }
    }

    #[test]
    fn drv_takes_the_commands_of_the_card() {
        let phy = |number| PhyId::new(number).unwrap();
        let target = |number| TargetId::new(number).unwrap();
        let handle = |number| TargetHandle::new(number).unwrap();
        for (line, command) in [
            ("probe", KernelCardCommand::Probe),
            ("read-log", KernelCardCommand::ReadLog),
            ("identify", KernelCardCommand::Identify),
            ("echo-dma 512", KernelCardCommand::EchoDma(512)),
            ("phy-info", KernelCardCommand::PhyInfo),
            ("phy-reset 7", KernelCardCommand::PhyReset(phy(7))),
            ("target-list", KernelCardCommand::TargetList),
            (
                "target-reset 12 hard",
                KernelCardCommand::TargetReset { handle: handle(12), action: TargetResetAction::HardReset },
            ),
            (
                "target-reset 0x10 link",
                KernelCardCommand::TargetReset { handle: handle(16), action: TargetResetAction::LinkReset },
            ),
            ("sat-identify 0", KernelCardCommand::SatIdentify(target(0))),
            ("sat-identify 18", KernelCardCommand::SatIdentify(target(18))),
            ("scsi-inquiry 3", KernelCardCommand::ScsiInquiry(target(3))),
            ("scsi-inquiry 0x20", KernelCardCommand::ScsiInquiry(target(32))),
            ("load-wcs a.bin", KernelCardCommand::LoadWcs("a.bin".into())),
            ("emergency-switch-bank 2", KernelCardCommand::EmergencySwitchBank(FlashBank::Second)),
        ] {
            let expected = Invocation::KernelCard { device: "/dev/pm8011_hba0".into(), command };
            assert_eq!(invocation(&format!("drv /dev/pm8011_hba0 {line}")), Ok(expected), "{line}");
        }
    }

    #[test]
    fn drv_refuses_everything_else() {
        let invalid = |name, value: &str| ArgsError::Invalid(name, value.to_owned());
        for (line, error) in [
            ("drv", ArgsError::Missing("/dev/pm8011_hbaN device")),
            ("drv /dev/pm8011_hba0", ArgsError::Missing("command")),
            ("drv /dev/pm8011_hba0 bmic-dump", invalid("command", "bmic-dump")),
            ("drv /dev/pm8011_hba0 probe --allow-bus-reset", ArgsError::Extra("--allow-bus-reset".to_owned())),
            ("drv /dev/pm8011_hba0 load-wcs", ArgsError::Missing("microcode file")),
            ("drv /dev/pm8011_hba0 emergency-switch-bank 3", invalid("bank number (1 or 2)", "3")),
            ("drv /dev/pm8011_hba0 flash-read 0 1", ArgsError::Missing("flash output file")),
            ("drv /dev/pm8011_hba0 flash-switch-bank 3", invalid("bank number (1 or 2)", "3")),
            ("drv /dev/pm8011_hba0 flash-update-inactive", ArgsError::Missing("image file")),
            ("drv /dev/pm8011_hba0 flash-info --allow-bus-reset", ArgsError::Extra("--allow-bus-reset".to_owned())),
        ] {
            assert_eq!(invocation(line), Err(error), "{line}");
        }
    }

    #[test]
    fn a_reset_of_the_bus_is_allowed_only_by_the_last_argument() {
        for (line, command, bus_reset) in [
            ("probe", Command::Probe, BusResetPolicy::Refuse),
            ("probe --allow-bus-reset", Command::Probe, BusResetPolicy::Allow),
            ("echo-dma --allow-bus-reset", Command::Run(Action::EchoDma(4096)), BusResetPolicy::Allow),
            ("echo-dma 64 --allow-bus-reset", Command::Run(Action::EchoDma(64)), BusResetPolicy::Allow),
        ] {
            let args = parse(&format!("1 0000:01:00.0 {line}")).unwrap();
            assert_eq!((args.command, args.bus_reset), (command, bus_reset), "{line}");
        }
        for (line, extra) in [("probe --allow-bus", "--allow-bus"), ("probe --allow-bus-reset 1", "1")] {
            let refused = Err(ArgsError::Extra(extra.to_owned()));
            assert_eq!(parse(&format!("1 0000:01:00.0 {line}")), refused, "{line}");
        }
    }

    #[test]
    fn a_full_line_gives_the_group_the_address_and_the_command() {
        let args = parse("17 0000:0A:1f.7 probe").unwrap();
        assert_eq!((args.group, args.address.as_str(), args.command), (17, "0000:0a:1f.7", Command::Probe));
    }

    #[test]
    fn every_command_has_its_name_and_arguments() {
        let phy = |number| PhyId::new(number).unwrap();
        let target = |number| TargetId::new(number).unwrap();
        let handle = |number| TargetHandle::new(number).unwrap();
        for (line, action) in [
            ("identify", Action::Identify),
            ("echo-dma", Action::EchoDma(4096)),
            ("echo-dma 65537", Action::EchoDma(65537)),
            ("phy-info", Action::PhyInfo),
            ("phy-reset 0", Action::PhyReset(phy(0))),
            ("target-list", Action::TargetList),
            ("target-reset 8 link", Action::TargetReset { handle: handle(8), action: TargetResetAction::LinkReset }),
            (
                "target-reset 255 hard",
                Action::TargetReset { handle: handle(255), action: TargetResetAction::HardReset },
            ),
            ("sat-identify 3", Action::SatIdentify(target(3))),
            ("sat-identify 12", Action::SatIdentify(target(12))),
            ("scsi-inquiry 7", Action::ScsiInquiry(target(7))),
            ("scsi-inquiry 255", Action::ScsiInquiry(target(255))),
            ("flash-info", Action::FlashInfo),
        ] {
            let args = parse(&format!("1 0000:01:00.0 {line}")).unwrap();
            assert_eq!(args.command, Command::Run(action), "{line}");
        }
        for (line, command, bus_reset) in [
            (
                "flash-switch-bank 1",
                Command::FlashSwitchBank { bank: FlashBank::First, embedded: EmbeddedPolicy::Refuse },
                BusResetPolicy::Refuse,
            ),
            (
                "flash-switch-bank 2 --allow-embedded",
                Command::FlashSwitchBank { bank: FlashBank::Second, embedded: EmbeddedPolicy::Allow },
                BusResetPolicy::Refuse,
            ),
            (
                "flash-switch-bank 2 --allow-bus-reset --allow-embedded",
                Command::FlashSwitchBank { bank: FlashBank::Second, embedded: EmbeddedPolicy::Allow },
                BusResetPolicy::Allow,
            ),
            (
                "flash-update-inactive a.bin --allow-embedded --allow-bus-reset",
                Command::FlashUpdateInactive { image: "a.bin".into(), embedded: EmbeddedPolicy::Allow },
                BusResetPolicy::Allow,
            ),
        ] {
            let args = parse(&format!("1 0000:01:00.0 {line}")).unwrap();
            assert_eq!((args.command, args.bus_reset), (command, bus_reset), "{line}");
        }
    }

    #[test]
    fn an_emergency_switch_is_no_command_of_a_queue() {
        let args = parse("1 0000:01:00.0 emergency-switch-bank 1").unwrap();
        assert_eq!(args.command, Command::EmergencySwitchBank(FlashBank::First));
    }

    #[test]
    fn a_command_with_a_file_keeps_its_path() {
        let read = |offset, len| {
            let range = FlashRange::new(offset, len).unwrap();
            Command::FlashRead { range, output: "a.bin".into() }
        };
        for (line, command) in [
            ("read-log", Command::ReadLog),
            ("load-wcs a.bin", Command::LoadWcs("a.bin".into())),
            ("flash-read 0x400000 65536 a.bin", read(0x40_0000, 0x1_0000)),
            ("flash-read 0 0x800000 a.bin", read(0, 0x80_0000)),
            (
                "flash-update-inactive a.bin",
                Command::FlashUpdateInactive { image: "a.bin".into(), embedded: EmbeddedPolicy::Refuse },
            ),
        ] {
            assert_eq!(parse(&format!("1 0000:01:00.0 {line}")).unwrap().command, command, "{line}");
        }
    }

    #[test]
    fn an_absent_argument_is_named() {
        for (line, name) in [
            ("", "IOMMU group number"),
            ("1", "PCI address"),
            ("1 0000:01:00.0", "command"),
            ("1 0000:01:00.0 phy-reset", "PHY number (0 to 7)"),
            ("1 0000:01:00.0 target-reset", "target handle (8 to 255)"),
            ("1 0000:01:00.0 target-reset 8", "target reset action (link or hard)"),
            ("1 0000:01:00.0 sat-identify", "PHY number (0..7) or target handle (8..255)"),
            ("1 0000:01:00.0 scsi-inquiry", "PHY number (0..7) or target handle (8..255)"),
            ("1 0000:01:00.0 load-wcs", "microcode file"),
            ("1 0000:01:00.0 flash-read", "flash offset"),
            ("1 0000:01:00.0 flash-read 0", "length in bytes"),
            ("1 0000:01:00.0 flash-read 0 1", "flash output file"),
            ("1 0000:01:00.0 flash-switch-bank", "bank number (1 or 2)"),
            ("1 0000:01:00.0 flash-update-inactive", "image file"),
            ("1 0000:01:00.0 emergency-switch-bank", "bank number (1 or 2)"),
        ] {
            assert_eq!(parse(line), Err(ArgsError::Missing(name)), "{line}");
        }
    }

    #[test]
    fn a_wrong_value_is_shown() {
        for (line, name, value) in [
            ("../vfio 0000:01:00.0 probe", "IOMMU group number", "../vfio"),
            ("+1 0000:01:00.0 probe", "IOMMU group number", "+1"),
            ("1 01:00.0 probe", "PCI address", "01:00.0"),
            ("1 0000:01:00.0 reset", "command", "reset"),
            ("1 0000:01:00.0 phy-reset 8", "PHY number (0 to 7)", "8"),
            ("1 0000:01:00.0 phy-reset -1", "PHY number (0 to 7)", "-1"),
            ("1 0000:01:00.0 target-reset 7 link", "target handle (8 to 255)", "7"),
            ("1 0000:01:00.0 target-reset 256 hard", "target handle (8 to 255)", "256"),
            ("1 0000:01:00.0 target-reset 8 soft", "target reset action (link or hard)", "soft"),
            ("1 0000:01:00.0 sat-identify 256", "PHY number (0..7) or target handle (8..255)", "256"),
            ("1 0000:01:00.0 scsi-inquiry 256", "PHY number (0..7) or target handle (8..255)", "256"),
            ("1 0000:01:00.0 echo-dma 0", "length in bytes", "0"),
            ("1 0000:01:00.0 echo-dma 4k", "length in bytes", "4k"),
            ("1 0000:01:00.0 flash-read 400000h 1 a", "flash offset", "400000h"),
            ("1 0000:01:00.0 flash-read 0x+1 1 a", "flash offset", "0x+1"),
            ("1 0000:01:00.0 flash-read 1 0 a", "offset and length within 8 MiB", "0x1 0x0"),
            ("1 0000:01:00.0 flash-read 0x7fffff 2 a", "offset and length within 8 MiB", "0x7fffff 0x2"),
            ("1 0000:01:00.0 flash-read 0xffffffff 2 a", "offset and length within 8 MiB", "0xffffffff 0x2"),
            ("1 0000:01:00.0 flash-switch-bank 3", "bank number (1 or 2)", "3"),
        ] {
            assert_eq!(parse(line), Err(ArgsError::Invalid(name, value.to_owned())), "{line}");
        }
    }

    #[test]
    fn an_argument_too_many_is_refused() {
        for line in ["probe 1", "read-log 1", "echo-dma 1 1", "phy-reset 1 1", "flash-read 0 1 a.bin 1"] {
            assert_eq!(parse(&format!("1 0000:01:00.0 {line}")), Err(ArgsError::Extra("1".to_owned())), "{line}");
        }
    }

    #[test]
    fn only_the_format_of_sysfs_is_an_address() {
        for text in ["0000:01:00.0", "10000:ff:1f.7"] {
            assert!(PciAddress::parse(text).is_some(), "{text}");
        }
        for text in [
            "",
            "000:01:00.0",
            "0000:1:00.0",
            "0000:01:20.0",
            "0000:01:00.8",
            "0000:01:00.",
            "0000:01:00.00",
            "0000:01:00",
            "0000:0g:00.0",
            "0000:01:00.0/../y",
        ] {
            assert!(PciAddress::parse(text).is_none(), "{text}");
        }
    }
}
