//! The command line.

use std::ffi::{OsStr, OsString};
use std::fmt;
use std::path::PathBuf;

use pm8011_image::{Aap1SlotPlacement, Bank, ContainerName, IlaCore, PciClass};

/// Default PCI Vendor ID for HPE Smart Array PM8011.
const DEFAULT_VENDOR_ID: u16 = 0x103c;
/// Default PCI Device ID for HPE Smart Array PM8011.
const DEFAULT_DEVICE_ID: u16 = 0x323a;

/// The help text.
pub(crate) const USAGE: &str = "\
Usage: pm8011-fwtool <command>

  inspect <image_or_dump.bin>               headers, tables and containers of a 4 MiB image,
                                            or a two-bank summary of an 8 MiB flash dump
  inspect-rom <option_rom.rom>              structure and headers of a standalone PCI Option ROM file
  verify <firmware.bin>                     check checksums, boot_cfg tables, decompression and segment contents
  extract <firmware.bin> <out_dir>          extract CPQ_LZH segments, option_rom.bin and cinfo_*.bin to a directory
  extract-wcs <firmware.bin> <out_dir>      extract PHY microcode from aap2.mem: wcs_rev1.bin and wcs_rev2.bin
  extract-bank <dump_8mib.bin> <1|2> <output_4mib.bin>
                                            extract an intact bank as a 4 MiB image; bank 2 gets ILA from bank 1
                                            and a tail SANDMAN copy when erased
  diff <a_4mib.bin> <b_4mib.bin>            compare two 4 MiB images part by part; differences are not an error (exit 0)
  diff <dump_8mib.bin>                      compare banks 1 and 2 of an 8 MiB flash dump
  pack-lzh <name> <input.bin> <output.cpq>  pack a file into a CPQ_LZH container
  patch-ila-checksum <input.bin> <output.bin>
                                            write a 4 MiB copy with zero ILA checksum (byte 0x38ffff)
  patch-bootblock <base_4mib.bin> <bootblock.bin> <output_4mib.bin>
                                            write a 4 MiB copy with a replacement bootblock (up to 64 KiB)
                                            and zero ILA checksum
  replace-container <base_4mib.bin> <name> <payload.bin> <output_4mib.bin>
                                            write a 4 MiB copy with new payload in container <name>,
                                            updated slot CRC-32 and zero ILA checksum
  check-elf <file.elf> [aap1|aap2|iop]      run ILA ELF load checks for a core (default: aap1);
                                            an aap1 ELF larger than 320 KiB is checked against the 1.375 MiB
                                            buffer that build-hba-image provides unless --aap1-slot keep is set
  build-option-rom [--legacy <legacy.rom>] [--uefi <driver.efi>] [--vid <hex>] [--did <hex>] [--pci-class <sas|raid>] <out.rom>
                                            build a PCI Option ROM chain (default 103c:323a, EFI-only: SAS)
  build-hba-image <base_4mib.bin> <pm8011-hba.elf> <output_4mib.bin> [--with-wcs] [--allow-unknown-wcs] [--option-rom <rom>] [--pci-class <sas|raid>] [--aap1-slot <auto|keep|wide|max>]
                                            write a 4 MiB copy with pm8011-hba in aap1.mem and park stubs
                                            in aap2.mem and firmware.stp; ILA bootblock is preserved
                                            --aap1-slot: auto (default) keeps the base slot while aap1.mem fits,
                                            otherwise swaps with the shortest fitting slot (stock: 64 KiB ->
                                            256 KiB -> 639 KiB); wide uses the aap2.mem slot (256 KiB) if larger;
                                            max uses the largest slot (639 KiB, firmware.stp); keep disables swaps.
                                            An ELF larger than the AAP1 unpack buffer (320 KiB) expands it at
                                            boot_cfg + 0x1004 to the AAP2/IOP buffer size (1.375 MiB); keep
                                            leaves both the slot table and unpack buffers unchanged.
                                            Slot swapping and buffer expansion are verified against ILA 02.31
                                            code, NOT yet on real hardware: test in bank 2 with stock bank 1 first
  --help                                    show this help

Existing files are never overwritten.
Exit codes: 0 — success, 1 — data, verification or I/O error, 2 — invalid arguments.";

/// What the human asks for.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Command {
    Help,
    Inspect {
        image: PathBuf,
    },
    InspectRom {
        rom: PathBuf,
    },
    Verify {
        image: PathBuf,
    },
    Extract {
        image: PathBuf,
        directory: PathBuf,
    },
    ExtractWcs {
        image: PathBuf,
        directory: PathBuf,
    },
    ExtractBank {
        dump: PathBuf,
        bank: Bank,
        output: PathBuf,
    },
    DiffImages {
        a: PathBuf,
        b: PathBuf,
    },
    DiffBanks {
        dump: PathBuf,
    },
    PackLzh {
        name: ContainerName,
        input: PathBuf,
        output: PathBuf,
    },
    PatchIlaChecksum {
        input: PathBuf,
        output: PathBuf,
    },
    PatchBootblock {
        base: PathBuf,
        bootblock: PathBuf,
        output: PathBuf,
    },
    ReplaceContainer {
        base: PathBuf,
        name: ContainerName,
        payload: PathBuf,
        output: PathBuf,
    },
    CheckElf {
        elf: PathBuf,
        core: IlaCore,
    },
    BuildOptionRom {
        legacy: Option<PathBuf>,
        uefi: Option<PathBuf>,
        vendor_id: u16,
        device_id: u16,
        pci_class: Option<PciClass>,
        output: PathBuf,
    },
    BuildHbaImage {
        base: PathBuf,
        elf: PathBuf,
        output: PathBuf,
        with_wcs: bool,
        allow_unknown_wcs: bool,
        option_rom: Option<PathBuf>,
        pci_class: Option<PciClass>,
        aap1_slot: Aap1SlotPlacement,
    },
}

/// Why the arguments make no command.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum UsageError {
    /// There are no arguments.
    NoCommand,
    /// There is no such command.
    UnknownCommand(OsString),
    /// The command takes another number of arguments.
    ArgumentCount,
    /// A container cannot have the name.
    Name(pm8011_image::Error),
    /// The ILA loads no program for such a core.
    UnknownCore(OsString),
    /// The flash has no such bank.
    UnknownBank(OsString),
    /// An unrecognized option flag was passed.
    UnknownOption(OsString),
    /// An option taking a value was given without one.
    MissingOptionValue(&'static str),
    /// An option was repeated.
    DuplicateOption(&'static str),
    /// A hexadecimal 16-bit option value could not be parsed.
    InvalidHex { option: &'static str, value: OsString },
    /// An unrecognized PCI class name was passed to `--pci-class`.
    UnknownPciClass(OsString),
    /// An unrecognized policy was passed to `--aap1-slot`.
    UnknownAap1Slot(OsString),
    /// `build-option-rom` was called with neither `--legacy` nor `--uefi`.
    NoOptionRomInput,
}

impl fmt::Display for UsageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoCommand => write!(f, "missing command"),
            Self::UnknownCommand(command) => write!(f, "unknown command {command:?}"),
            Self::ArgumentCount => write!(f, "wrong number of arguments"),
            Self::Name(error) => write!(f, "{error}"),
            Self::UnknownCore(core) => write!(f, "unknown core {core:?}, expected aap1, aap2 or iop"),
            Self::UnknownBank(bank) => write!(f, "unknown bank {bank:?}, expected 1 or 2"),
            Self::UnknownOption(option) => write!(f, "unknown option {option:?}"),
            Self::MissingOptionValue(option) => write!(f, "option {option} requires a value"),
            Self::DuplicateOption(option) => write!(f, "option {option} specified more than once"),
            Self::InvalidHex { option, value } => {
                write!(f, "invalid hexadecimal u16 value {value:?} for {option}")
            }
            Self::UnknownPciClass(value) => write!(f, "unknown PCI class {value:?}, expected sas or raid"),
            Self::UnknownAap1Slot(value) => {
                write!(f, "unknown slot placement {value:?}, expected auto, keep, wide or max")
            }
            Self::NoOptionRomInput => write!(f, "at least one flag is required: --legacy and/or --uefi"),
        }
    }
}

impl std::error::Error for UsageError {}

impl Command {
    /// Parses the arguments after the name of the program.
    pub(crate) fn parse(args: impl Iterator<Item = OsString>) -> Result<Self, UsageError> {
        let args: Vec<OsString> = args.collect();
        let (command, rest) = args.split_first().ok_or(UsageError::NoCommand)?;
        match (command.to_str(), rest) {
            (Some("--help" | "-h" | "help"), []) => Ok(Self::Help),
            (Some("inspect"), [image]) => Ok(Self::Inspect { image: image.into() }),
            (Some("inspect-rom"), [rom]) => Ok(Self::InspectRom { rom: rom.into() }),
            (Some("verify"), [image]) => Ok(Self::Verify { image: image.into() }),
            (Some("extract"), [image, directory]) => {
                Ok(Self::Extract { image: image.into(), directory: directory.into() })
            }
            (Some("extract-wcs"), [image, directory]) => {
                Ok(Self::ExtractWcs { image: image.into(), directory: directory.into() })
            }
            (Some("extract-bank"), [dump, bank, output]) => {
                Ok(Self::ExtractBank { dump: dump.into(), bank: bank_number(bank)?, output: output.into() })
            }
            (Some("diff"), [a, b]) => Ok(Self::DiffImages { a: a.into(), b: b.into() }),
            (Some("diff"), [dump]) => Ok(Self::DiffBanks { dump: dump.into() }),
            (Some("patch-ila-checksum"), [input, output]) => {
                Ok(Self::PatchIlaChecksum { input: input.into(), output: output.into() })
            }
            (Some("patch-bootblock"), [base, bootblock, output]) => {
                Ok(Self::PatchBootblock { base: base.into(), bootblock: bootblock.into(), output: output.into() })
            }
            (Some("pack-lzh"), [name, input, output]) => {
                Ok(Self::PackLzh { name: container_name(name)?, input: input.into(), output: output.into() })
            }
            (Some("replace-container"), [base, name, payload, output]) => Ok(Self::ReplaceContainer {
                base: base.into(),
                name: container_name(name)?,
                payload: payload.into(),
                output: output.into(),
            }),
            (Some("check-elf"), [elf]) => Ok(Self::CheckElf { elf: elf.into(), core: IlaCore::Aap1 }),
            (Some("check-elf"), [elf, core]) => Ok(Self::CheckElf { elf: elf.into(), core: ila_core(core)? }),
            (Some("build-option-rom"), rest) => parse_build_option_rom(rest),
            (Some("build-hba-image"), rest) => parse_build_hba_image(rest),
            (
                Some(
                    "--help" | "-h" | "help" | "inspect" | "inspect-rom" | "verify" | "extract" | "extract-wcs"
                    | "extract-bank" | "diff" | "pack-lzh" | "patch-ila-checksum" | "patch-bootblock"
                    | "replace-container" | "check-elf",
                ),
                _,
            ) => Err(UsageError::ArgumentCount),
            _ => Err(UsageError::UnknownCommand(command.clone())),
        }
    }
}

fn parse_build_hba_image(rest: &[OsString]) -> Result<Command, UsageError> {
    let mut positional = Vec::new();
    let mut with_wcs = false;
    let mut allow_unknown_wcs = false;
    let mut option_rom: Option<PathBuf> = None;
    let mut pci_class: Option<PciClass> = None;
    let mut aap1_slot: Option<Aap1SlotPlacement> = None;
    let mut index = 0;
    while index < rest.len() {
        let arg = &rest[index];
        match arg.to_str() {
            Some("--aap1-slot") => {
                if aap1_slot.is_some() {
                    return Err(UsageError::DuplicateOption("--aap1-slot"));
                }
                index += 1;
                let value = rest.get(index).ok_or(UsageError::MissingOptionValue("--aap1-slot"))?;
                aap1_slot = Some(parse_aap1_slot(value)?);
            }
            Some("--with-wcs") => {
                if with_wcs {
                    return Err(UsageError::DuplicateOption("--with-wcs"));
                }
                with_wcs = true;
            }
            Some("--allow-unknown-wcs") => {
                if allow_unknown_wcs {
                    return Err(UsageError::DuplicateOption("--allow-unknown-wcs"));
                }
                allow_unknown_wcs = true;
            }
            Some("--option-rom") => {
                if option_rom.is_some() {
                    return Err(UsageError::DuplicateOption("--option-rom"));
                }
                index += 1;
                let value = rest.get(index).ok_or(UsageError::MissingOptionValue("--option-rom"))?;
                option_rom = Some(value.into());
            }
            Some("--pci-class") => {
                if pci_class.is_some() {
                    return Err(UsageError::DuplicateOption("--pci-class"));
                }
                index += 1;
                let value = rest.get(index).ok_or(UsageError::MissingOptionValue("--pci-class"))?;
                pci_class = Some(parse_pci_class(value)?);
            }
            Some(flag) if flag.starts_with('-') => return Err(UsageError::UnknownOption(arg.clone())),
            _ => positional.push(arg.into()),
        }
        index += 1;
    }
    let [base, elf, output]: [PathBuf; 3] = positional.try_into().map_err(|_| UsageError::ArgumentCount)?;
    let aap1_slot = aap1_slot.unwrap_or_default();
    Ok(Command::BuildHbaImage { base, elf, output, with_wcs, allow_unknown_wcs, option_rom, pci_class, aap1_slot })
}

fn parse_build_option_rom(rest: &[OsString]) -> Result<Command, UsageError> {
    let mut positional = Vec::new();
    let mut legacy: Option<PathBuf> = None;
    let mut uefi: Option<PathBuf> = None;
    let mut vendor_id: Option<u16> = None;
    let mut device_id: Option<u16> = None;
    let mut pci_class: Option<PciClass> = None;
    let mut index = 0;
    while index < rest.len() {
        let arg = &rest[index];
        match arg.to_str() {
            Some("--legacy") => {
                if legacy.is_some() {
                    return Err(UsageError::DuplicateOption("--legacy"));
                }
                index += 1;
                let value = rest.get(index).ok_or(UsageError::MissingOptionValue("--legacy"))?;
                legacy = Some(value.into());
            }
            Some("--uefi") => {
                if uefi.is_some() {
                    return Err(UsageError::DuplicateOption("--uefi"));
                }
                index += 1;
                let value = rest.get(index).ok_or(UsageError::MissingOptionValue("--uefi"))?;
                uefi = Some(value.into());
            }
            Some("--vid") => {
                if vendor_id.is_some() {
                    return Err(UsageError::DuplicateOption("--vid"));
                }
                index += 1;
                let value = rest.get(index).ok_or(UsageError::MissingOptionValue("--vid"))?;
                vendor_id = Some(hex_u16("--vid", value)?);
            }
            Some("--did") => {
                if device_id.is_some() {
                    return Err(UsageError::DuplicateOption("--did"));
                }
                index += 1;
                let value = rest.get(index).ok_or(UsageError::MissingOptionValue("--did"))?;
                device_id = Some(hex_u16("--did", value)?);
            }
            Some("--pci-class") => {
                if pci_class.is_some() {
                    return Err(UsageError::DuplicateOption("--pci-class"));
                }
                index += 1;
                let value = rest.get(index).ok_or(UsageError::MissingOptionValue("--pci-class"))?;
                pci_class = Some(parse_pci_class(value)?);
            }
            Some(flag) if flag.starts_with('-') => return Err(UsageError::UnknownOption(arg.clone())),
            _ => positional.push(arg.into()),
        }
        index += 1;
    }
    let [output]: [PathBuf; 1] = positional.try_into().map_err(|_| UsageError::ArgumentCount)?;
    if legacy.is_none() && uefi.is_none() {
        return Err(UsageError::NoOptionRomInput);
    }
    Ok(Command::BuildOptionRom {
        legacy,
        uefi,
        vendor_id: vendor_id.unwrap_or(DEFAULT_VENDOR_ID),
        device_id: device_id.unwrap_or(DEFAULT_DEVICE_ID),
        pci_class,
        output,
    })
}

fn parse_pci_class(value: &OsStr) -> Result<PciClass, UsageError> {
    match value.to_str() {
        Some("sas") => Ok(PciClass::Sas),
        Some("raid") => Ok(PciClass::Raid),
        _ => Err(UsageError::UnknownPciClass(value.to_owned())),
    }
}

fn parse_aap1_slot(value: &OsStr) -> Result<Aap1SlotPlacement, UsageError> {
    match value.to_str() {
        Some("auto") => Ok(Aap1SlotPlacement::Auto),
        Some("keep") => Ok(Aap1SlotPlacement::KeepBase),
        Some("wide") => Ok(Aap1SlotPlacement::PreferWide),
        Some("max") => Ok(Aap1SlotPlacement::PreferMax),
        _ => Err(UsageError::UnknownAap1Slot(value.to_owned())),
    }
}

fn hex_u16(option: &'static str, value: &OsStr) -> Result<u16, UsageError> {
    let text = value.to_str().ok_or_else(|| UsageError::InvalidHex { option, value: value.to_owned() })?;
    let digits = text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")).unwrap_or(text);
    u16::from_str_radix(digits, 16).map_err(|_| UsageError::InvalidHex { option, value: value.to_owned() })
}

/// Parses the name of a container. What is not Unicode is no such name either.
fn container_name(name: &OsStr) -> Result<ContainerName, UsageError> {
    ContainerName::new(&name.to_string_lossy()).map_err(UsageError::Name)
}

/// Parses the name of a core.
fn ila_core(name: &OsStr) -> Result<IlaCore, UsageError> {
    match name.to_str() {
        Some("aap1") => Ok(IlaCore::Aap1),
        Some("aap2") => Ok(IlaCore::Aap2),
        Some("iop") => Ok(IlaCore::Iop),
        _ => Err(UsageError::UnknownCore(name.to_owned())),
    }
}

/// Parses the number of a bank.
fn bank_number(number: &OsStr) -> Result<Bank, UsageError> {
    match number.to_str() {
        Some("1") => Ok(Bank::First),
        Some("2") => Ok(Bank::Second),
        _ => Err(UsageError::UnknownBank(number.to_owned())),
    }
}

#[cfg(test)]
mod tests {
    use pm8011_image::{Aap1SlotPlacement, IlaCore, PciClass};

    use super::{Command, UsageError};

    #[test]
    fn an_elf_is_checked_for_the_named_core_or_for_aap1() {
        let cases: [(&[&str], IlaCore); 4] = [
            (&["check-elf", "a"], IlaCore::Aap1),
            (&["check-elf", "a", "aap1"], IlaCore::Aap1),
            (&["check-elf", "a", "aap2"], IlaCore::Aap2),
            (&["check-elf", "a", "iop"], IlaCore::Iop),
        ];
        for (args, core) in cases {
            let command = Command::CheckElf { elf: "a".into(), core };
            assert_eq!(Command::parse(args.iter().map(Into::into)), Ok(command), "{args:?}");
        }
    }

    #[test]
    fn build_hba_image_accepts_optional_flags() {
        let cmd = Command::parse(
            [
                "build-hba-image",
                "base.bin",
                "hba.elf",
                "out.bin",
                "--with-wcs",
                "--allow-unknown-wcs",
                "--option-rom",
                "opt.rom",
                "--pci-class",
                "sas",
            ]
            .iter()
            .map(Into::into),
        );
        assert_eq!(
            cmd,
            Ok(Command::BuildHbaImage {
                base: "base.bin".into(),
                elf: "hba.elf".into(),
                output: "out.bin".into(),
                with_wcs: true,
                allow_unknown_wcs: true,
                option_rom: Some("opt.rom".into()),
                pci_class: Some(PciClass::Sas),
                aap1_slot: Aap1SlotPlacement::Auto,
            })
        );
    }

    #[test]
    fn the_slot_of_aap1_is_chosen_by_name() {
        let cases = [
            ("auto", Aap1SlotPlacement::Auto),
            ("keep", Aap1SlotPlacement::KeepBase),
            ("wide", Aap1SlotPlacement::PreferWide),
            ("max", Aap1SlotPlacement::PreferMax),
        ];
        for (name, aap1_slot) in cases {
            let command = Command::BuildHbaImage {
                base: "a".into(),
                elf: "b".into(),
                output: "c".into(),
                with_wcs: false,
                allow_unknown_wcs: false,
                option_rom: None,
                pci_class: None,
                aap1_slot,
            };
            let args = ["build-hba-image", "a", "b", "c", "--aap1-slot", name];
            assert_eq!(Command::parse(args.iter().map(Into::into)), Ok(command), "{name}");
        }
    }

    #[test]
    fn build_option_rom_parses_flags_and_defaults() {
        let cmd = Command::parse(["build-option-rom", "--uefi", "drv.efi", "out.rom"].iter().map(Into::into));
        assert_eq!(
            cmd,
            Ok(Command::BuildOptionRom {
                legacy: None,
                uefi: Some("drv.efi".into()),
                vendor_id: 0x103c,
                device_id: 0x323a,
                pci_class: None,
                output: "out.rom".into(),
            })
        );

        let cmd = Command::parse(
            [
                "build-option-rom",
                "--legacy",
                "leg.rom",
                "--uefi",
                "drv.efi",
                "--vid",
                "0x1234",
                "--did",
                "abcd",
                "--pci-class",
                "raid",
                "out.rom",
            ]
            .iter()
            .map(Into::into),
        );
        assert_eq!(
            cmd,
            Ok(Command::BuildOptionRom {
                legacy: Some("leg.rom".into()),
                uefi: Some("drv.efi".into()),
                vendor_id: 0x1234,
                device_id: 0xabcd,
                pci_class: Some(PciClass::Raid),
                output: "out.rom".into(),
            })
        );
    }

    #[test]
    fn wrong_arguments_are_told_apart() {
        let cases: [(&[&str], UsageError); 35] = [
            (&["build-hba-image", "a", "b", "c", "--aap1-slot"], UsageError::MissingOptionValue("--aap1-slot")),
            (&["build-hba-image", "a", "b", "c", "--aap1-slot", "Wide"], UsageError::UnknownAap1Slot("Wide".into())),
            (
                &["build-hba-image", "a", "b", "c", "--aap1-slot", "auto", "--aap1-slot", "auto"],
                UsageError::DuplicateOption("--aap1-slot"),
            ),
            (&[], UsageError::NoCommand),
            (&["flash"], UsageError::UnknownCommand("flash".into())),
            (&["inspect"], UsageError::ArgumentCount),
            (&["inspect-rom"], UsageError::ArgumentCount),
            (&["verify", "a", "b"], UsageError::ArgumentCount),
            (&["extract", "a"], UsageError::ArgumentCount),
            (&["extract-wcs", "a"], UsageError::ArgumentCount),
            (&["extract-bank", "a", "1"], UsageError::ArgumentCount),
            (&["extract-bank", "a", "0", "b"], UsageError::UnknownBank("0".into())),
            (&["diff"], UsageError::ArgumentCount),
            (&["diff", "a", "b", "c"], UsageError::ArgumentCount),
            (&["patch-ila-checksum", "a"], UsageError::ArgumentCount),
            (&["patch-bootblock", "a", "b"], UsageError::ArgumentCount),
            (&["replace-container", "a", "b", "c"], UsageError::ArgumentCount),
            (&["check-elf", "a", "iop", "b"], UsageError::ArgumentCount),
            (&["check-elf", "a", "AAP1"], UsageError::UnknownCore("AAP1".into())),
            (&["build-hba-image", "a", "b"], UsageError::ArgumentCount),
            (&["build-hba-image", "a", "b", "c", "--unknown"], UsageError::UnknownOption("--unknown".into())),
            (&["build-hba-image", "a", "b", "c", "--option-rom"], UsageError::MissingOptionValue("--option-rom")),
            (&["build-hba-image", "a", "b", "c", "--pci-class"], UsageError::MissingOptionValue("--pci-class")),
            (&["build-hba-image", "a", "b", "c", "--pci-class", "scsi"], UsageError::UnknownPciClass("scsi".into())),
            (
                &["build-hba-image", "a", "b", "c", "--pci-class", "sas", "--pci-class", "raid"],
                UsageError::DuplicateOption("--pci-class"),
            ),
            (
                &["build-hba-image", "a", "b", "c", "--with-wcs", "--with-wcs"],
                UsageError::DuplicateOption("--with-wcs"),
            ),
            (
                &["build-hba-image", "a", "b", "c", "--allow-unknown-wcs", "--allow-unknown-wcs"],
                UsageError::DuplicateOption("--allow-unknown-wcs"),
            ),
            (&["build-option-rom", "out.rom"], UsageError::NoOptionRomInput),
            (
                &["build-option-rom", "--uefi", "a", "--vid", "zzzz", "out.rom"],
                UsageError::InvalidHex { option: "--vid", value: "zzzz".into() },
            ),
            (&["build-option-rom", "--legacy"], UsageError::MissingOptionValue("--legacy")),
            (&["build-option-rom", "--uefi", "a", "--pci-class"], UsageError::MissingOptionValue("--pci-class")),
            (
                &["build-option-rom", "--uefi", "a", "--pci-class", "nvme", "out.rom"],
                UsageError::UnknownPciClass("nvme".into()),
            ),
            (&["build-option-rom", "--uefi", "a", "--uefi", "b", "out.rom"], UsageError::DuplicateOption("--uefi")),
            (&["pack-lzh", "../a", "in", "out"], UsageError::Name(pm8011_image::Error::BadContainerName)),
            (&["replace-container", "a", "", "b", "c"], UsageError::Name(pm8011_image::Error::BadContainerName)),
        ];
        for (args, error) in cases {
            assert_eq!(Command::parse(args.iter().map(Into::into)), Err(error), "{args:?}");
        }
    }
}
