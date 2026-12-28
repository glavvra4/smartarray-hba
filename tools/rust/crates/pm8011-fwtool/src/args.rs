//! The command line.

use std::ffi::{OsStr, OsString};
use std::fmt;
use std::path::PathBuf;

use pm8011_image::{Bank, ContainerName, IlaCore};

/// The help text.
pub(crate) const USAGE: &str = "\
Usage: pm8011-fwtool <command>

  inspect <image_or_dump.bin>               headers, tables and containers of a 4 MiB image,
                                            or a two-bank summary of an 8 MiB flash dump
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
  check-elf <file.elf> [aap1|aap2|iop]      run ILA ELF load checks for a core (default: aap1)
  build-hba-image <base_4mib.bin> <pm8011-hba.elf> <output_4mib.bin>
                                            write a 4 MiB copy with pm8011-hba in aap1.mem and park stubs
                                            in aap2.mem and firmware.stp; ILA bootblock is preserved
  --help                                    show this help

Existing files are never overwritten.
Exit codes: 0 — success, 1 — data, verification or I/O error, 2 — invalid arguments.";

/// What the human asks for.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Command {
    Help,
    Inspect { image: PathBuf },
    Verify { image: PathBuf },
    Extract { image: PathBuf, directory: PathBuf },
    ExtractWcs { image: PathBuf, directory: PathBuf },
    ExtractBank { dump: PathBuf, bank: Bank, output: PathBuf },
    DiffImages { a: PathBuf, b: PathBuf },
    DiffBanks { dump: PathBuf },
    PackLzh { name: ContainerName, input: PathBuf, output: PathBuf },
    PatchIlaChecksum { input: PathBuf, output: PathBuf },
    PatchBootblock { base: PathBuf, bootblock: PathBuf, output: PathBuf },
    ReplaceContainer { base: PathBuf, name: ContainerName, payload: PathBuf, output: PathBuf },
    CheckElf { elf: PathBuf, core: IlaCore },
    BuildHbaImage { base: PathBuf, elf: PathBuf, output: PathBuf },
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
            (Some("build-hba-image"), [base, elf, output]) => {
                Ok(Self::BuildHbaImage { base: base.into(), elf: elf.into(), output: output.into() })
            }
            (
                Some(
                    "--help" | "-h" | "help" | "inspect" | "verify" | "extract" | "extract-wcs" | "extract-bank"
                    | "diff" | "pack-lzh" | "patch-ila-checksum" | "patch-bootblock" | "replace-container"
                    | "check-elf" | "build-hba-image",
                ),
                _,
            ) => Err(UsageError::ArgumentCount),
            _ => Err(UsageError::UnknownCommand(command.clone())),
        }
    }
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
    use pm8011_image::IlaCore;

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
    fn wrong_arguments_are_told_apart() {
        let cases: [(&[&str], UsageError); 18] = [
            (&[], UsageError::NoCommand),
            (&["flash"], UsageError::UnknownCommand("flash".into())),
            (&["inspect"], UsageError::ArgumentCount),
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
            (&["pack-lzh", "../a", "in", "out"], UsageError::Name(pm8011_image::Error::BadContainerName)),
            (&["replace-container", "a", "", "b", "c"], UsageError::Name(pm8011_image::Error::BadContainerName)),
        ];
        for (args, error) in cases {
            assert_eq!(Command::parse(args.iter().map(Into::into)), Err(error), "{args:?}");
        }
    }
}
