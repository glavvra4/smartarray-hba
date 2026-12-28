//! `pm8011-fwtool`: inspects, verifies and unpacks a flash image of the HPE Smart Array controllers on the PM8011 and
//! packs its components, and builds the image that starts `pm8011-hba` through the stock ILA.
//!
//! The format is the matter of `pm8011_image`; here are the arguments, the files and the text for the human. The image
//! is only read, and no existing file is overwritten.

mod args;
mod diff;
mod error;
mod hba;
mod inspect;
mod pack;
mod summary;
mod verify;

use std::fs::{self, File};
use std::io::{self, Write};
use std::path::Path;
use std::process::ExitCode;

use pm8011_image::checksum::{ILA_BALANCE, ila_image_checksum8, recalculate_checksum8};
use pm8011_image::{
    BOOTBLOCK_SIZE, Bank, ContainerName, Error, FLASH_DUMP_SIZE, FirmwareImage, FlashDump, IlaCore, IlaElfReport,
    SlotSpec, build_hba_image, patch_ila_bootblock, replace_container, sha256, validate_ila_elf, verify_slot_crc,
};

use crate::args::{Command, USAGE};
use crate::error::ToolError;
use crate::inspect::hex;
use crate::pack::Component;
use crate::summary::Summary;

/// The exit code of a failure in the data, a check or a file.
const FAILURE: u8 = 1;
/// The exit code of wrong arguments.
const WRONG_USAGE: u8 = 2;

/// The SHA-256 of the WCS tables of the firmware 6.64 (`re/registers/pm8011-sas-phy.md`, 5.7).
const KNOWN_WCS: [(&str, &str); 2] = [
    ("6.64 rev B", "0259ca0efc87d78e946de301ccb4842accef9fcf81f43abf5f81c36230ca2534"),
    ("6.64 rev C", "0dd1ba4a5a73287d9a60fda31120d59f5bf87b8de1c17fcc23485793942a9f4a"),
];

fn main() -> ExitCode {
    let command = match Command::parse(std::env::args_os().skip(1)) {
        Ok(command) => command,
        Err(error) => {
            eprintln!("pm8011-fwtool: {error}\n\n{USAGE}");
            return ExitCode::from(WRONG_USAGE);
        }
    };
    match run(&command) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("pm8011-fwtool: {error}");
            ExitCode::from(FAILURE)
        }
    }
}

fn run(command: &Command) -> Result<(), ToolError> {
    match command {
        Command::Help => print(USAGE),
        Command::Inspect { image } => {
            let bytes = read(image)?;
            let text = if bytes.len() == FLASH_DUMP_SIZE {
                inspect::describe_dump(&bytes).map_err(|source| ToolError::Image { path: image.to_owned(), source })?
            } else {
                inspect::describe(&bytes, &parse(image, &bytes)?)
            };
            print(&text)
        }
        Command::Verify { image } => {
            let bytes = read(image)?;
            let report = verify::check(&bytes, &parse(image, &bytes)?);
            print(&report.text)?;
            if report.failures == 0 { Ok(()) } else { Err(ToolError::ChecksFailed { count: report.failures }) }
        }
        Command::Extract { image, directory } => {
            let bytes = read(image)?;
            // Everything is unpacked before anything is written: a damaged image leaves no files.
            let components = pack::unpack_all(&parse(image, &bytes)?)?;
            fs::create_dir_all(directory).map_err(|source| ToolError::write(directory, source))?;
            for Component { name, data } in components {
                write_new(&directory.join(&name), &data)?;
                print(&format!("{name:<16} {} B", data.len()))?;
            }
            Ok(())
        }
        Command::PackLzh { name, input, output } => {
            let payload = read(input)?;
            let container = pack::pack(name, &payload)?;
            write_new(output, &container)?;
            print(&format!("{name}: {} B -> {} B", payload.len(), container.len()))
        }
        Command::ExtractWcs { image, directory } => extract_wcs(image, directory),
        Command::ExtractBank { dump, bank, output } => extract_bank(dump, *bank, output),
        Command::DiffImages { a, b } => diff_images(a, b),
        Command::DiffBanks { dump } => diff_banks(dump),
        Command::PatchIlaChecksum { input, output } => patch_ila_checksum(input, output),
        Command::PatchBootblock { base, bootblock, output } => patch_bootblock(base, bootblock, output),
        Command::ReplaceContainer { base, name, payload, output } => replace(base, name, payload, output),
        Command::CheckElf { elf, core } => {
            let report = check_elf(elf, &read(elf)?, *core)?;
            print(&hba::describe_elf(&report, *core))
        }
        Command::BuildHbaImage { base, elf, output } => build_hba(base, elf, output),
    }
}

fn check_elf(path: &Path, bytes: &[u8], core: IlaCore) -> Result<IlaElfReport, ToolError> {
    validate_ila_elf(bytes, core).map_err(|source| ToolError::Elf { path: path.to_owned(), source })
}

/// Writes a copy of the base image that starts the program on AAP1 and keeps the other cores asleep.
fn build_hba(base: &Path, elf: &Path, output: &Path) -> Result<(), ToolError> {
    let image = read(base)?;
    let program = read(elf)?;
    // The builder checks the program too; here its error gets the name of the right file.
    check_elf(elf, &program, IlaCore::Aap1)?;
    let built = build_hba_image(&image, &program).map_err(|source| match source {
        Error::SlotOverflow { .. } => ToolError::Component { name: IlaCore::Aap1.container().to_owned(), source },
        _ => ToolError::Image { path: base.to_owned(), source },
    })?;
    let report = verify::check(&built, &parse(output, &built)?);
    if report.failures > 0 {
        print(&report.text)?;
        return Err(ToolError::ChecksFailed { count: report.failures });
    }
    let text = hba::describe_image(&built)?;
    write_new(output, &built)?;
    print(&text)
}

/// Writes the microcode tables of the image to the directory.
fn extract_wcs(image: &Path, directory: &Path) -> Result<(), ToolError> {
    let bytes = read(image)?;
    let wcs = parse(image, &bytes)?
        .extract_wcs()
        .map_err(|source| ToolError::Component { name: "aap2.mem".to_owned(), source })?;
    fs::create_dir_all(directory).map_err(|source| ToolError::write(directory, source))?;
    for (name, table) in [("wcs_rev1.bin", wcs.rev_b), ("wcs_rev2.bin", wcs.rev_c)] {
        write_new(&directory.join(name), &table.to_le_bytes())?;
        let (vma, offset, digest) = (table.vma, table.elf_offset, hex(&table.sha256()));
        let known = match KNOWN_WCS.iter().find(|known| known.1 == digest) {
            Some((version, _)) => format!("matches {version}"),
            None => "not from 6.64: unknown table".to_owned(),
        };
        print(&format!("{name}  VMA {vma:#010x}  ELF {offset:#08x}  SHA-256 {digest}  {known}"))?;
    }
    Ok(())
}

/// Writes the image of an intact bank of the dump.
fn extract_bank(path: &Path, bank: Bank, output: &Path) -> Result<(), ToolError> {
    let dump = read(path)?;
    let image = FlashDump::extract_bank(&dump, bank).map_err(|source| match source {
        Error::DumpSize { .. } => ToolError::Image { path: path.to_owned(), source },
        _ => ToolError::Bank { path: path.to_owned(), bank, source },
    })?;
    let mut lines = Vec::new();
    match bank {
        Bank::First => lines.push("Bank 1:  0x000000..0x3fffff of dump unchanged".to_owned()),
        Bank::Second => {
            // The bank came without the ILA it is to be used with, so the whole is checked anew.
            let report = verify::check(&image.bytes, &parse(output, &image.bytes)?);
            if report.failures > 0 {
                print(&report.text)?;
                return Err(ToolError::ChecksFailed { count: report.failures });
            }
            lines.push("ILA:     0x000000..0x00ffff of dump, from bank 1".to_owned());
            lines.push("Bank 2:  0x410000..0x7fffff of dump".to_owned());
        }
    }
    if image.is_tail_header_copied {
        lines.push("SANDMAN: bank 2 @ 0x7f0000 is erased, copied header from @ 0x010000 to @ 0x3f0000".to_owned());
    }
    lines.push(format!("SHA-256: {}", hex(&sha256(&image.bytes))));
    write_new(output, &image.bytes)?;
    print(&lines.join("\n"))
}

/// Compares two images of 4 MiB.
fn diff_images(a: &Path, b: &Path) -> Result<(), ToolError> {
    let (bytes_a, bytes_b) = (read(a)?, read(b)?);
    let (image_a, image_b) = (parse(a, &bytes_a)?, parse(b, &bytes_b)?);
    let (side_a, side_b) = (Summary::of_image(&bytes_a, &image_a), Summary::of_image(&bytes_b, &image_b));
    let text = diff::compare(&side_a, &side_b).map_err(|source| ToolError::Image { path: a.to_owned(), source })?;
    print(&format!("A: {a:?}\nB: {b:?}\n\n{text}"))
}

/// Compares the banks of a dump of 8 MiB.
fn diff_banks(path: &Path) -> Result<(), ToolError> {
    let bytes = read(path)?;
    let failed = |source| ToolError::Image { path: path.to_owned(), source };
    let dump = FlashDump::parse(&bytes).map_err(failed)?;
    let (first, second) = FlashDump::split_banks(&bytes).map_err(failed)?;
    let [first_state, second_state] = dump.banks();
    let side = |bank, bytes, state| {
        Summary::of_bank(bytes, state).map_err(|source| ToolError::Bank { path: path.to_owned(), bank, source })
    };
    let (side_a, side_b) = (side(Bank::First, first, first_state)?, side(Bank::Second, second, second_state)?);
    let text = diff::compare(&side_a, &side_b).map_err(failed)?;
    print(&format!("A: {path:?}, bank 1\nB: {path:?}, bank 2; offsets are relative to bank start\n\n{text}"))
}

/// Writes a copy of the image with the ILA checksum at zero.
///
/// The image is not parsed as a whole: one with a boot block of its own has no tables of the stock ILA.
fn patch_ila_checksum(input: &Path, output: &Path) -> Result<(), ToolError> {
    let mut bytes = read(input)?;
    let old_sum = ila_image_checksum8(&bytes);
    let new =
        recalculate_checksum8(&mut bytes).map_err(|source| ToolError::Image { path: input.to_owned(), source })?;
    // The recalculation takes the old sum off the byte.
    let old = new.wrapping_add(old_sum);
    write_new(output, &bytes)?;
    let new_sum = ila_image_checksum8(&bytes);
    print(&format!("ILA checksum: {old_sum:#04x} -> {new_sum:#04x}\nByte 0x38ffff: {old:#04x} -> {new:#04x}"))
}

/// Writes a copy of the base image with another boot block and the ILA checksum at zero.
///
/// Only the size of the base is checked: one with a boot block of its own has no tables of the stock ILA.
fn patch_bootblock(base: &Path, bootblock: &Path, output: &Path) -> Result<(), ToolError> {
    let image = read(base)?;
    let block = read(bootblock)?;
    let patched = patch_ila_bootblock(&image, &block).map_err(|source| match source {
        Error::BootblockSize { .. } => ToolError::Bootblock { path: bootblock.to_owned(), source },
        _ => ToolError::Image { path: base.to_owned(), source },
    })?;
    write_new(output, &patched)?;
    let (old_sum, new_sum) = (ila_image_checksum8(&image), ila_image_checksum8(&patched));
    print(&format!(
        "Bootblock:    {} B of {BOOTBLOCK_SIZE} B, remainder erased\nILA checksum: {old_sum:#04x} -> {new_sum:#04x}",
        block.len()
    ))
}

/// Writes a copy of the base image with another payload in a container and both checksums recalculated.
fn replace(base: &Path, name: &ContainerName, payload: &Path, output: &Path) -> Result<(), ToolError> {
    let image = read(base)?;
    let payload = read(payload)?;
    let failed = |source| ToolError::Component { name: name.to_string(), source };
    let offset = parse(base, &image)?.container(name).map_err(failed)?.offset();
    // Only the length is of use, but the packing also checks that the container unpacks to the payload.
    let packed_len = pack::pack(name, &payload)?.len();
    let patched = replace_container(&image, name.as_str(), &payload, None).map_err(failed)?;
    let crc = match SlotSpec::containing(offset) {
        Some(slot) => format!("{:#010x}", verify_slot_crc(&patched, slot).map_err(failed)?.stored),
        None => "none: slot has no trailer".to_owned(),
    };
    write_new(output, &patched)?;
    print(&format!(
        "Container:     {name} @ {offset:#08x}, {} B -> {packed_len} B\nSlot CRC-32:   {crc}\nByte {ILA_BALANCE:#08x}: {:#04x} -> {:#04x}",
        payload.len(),
        image[ILA_BALANCE],
        patched[ILA_BALANCE]
    ))
}

fn parse<'a>(path: &Path, bytes: &'a [u8]) -> Result<FirmwareImage<'a>, ToolError> {
    FirmwareImage::parse(bytes).map_err(|source| ToolError::Image { path: path.to_owned(), source })
}

fn read(path: &Path) -> Result<Vec<u8>, ToolError> {
    fs::read(path).map_err(|source| ToolError::Read { path: path.to_owned(), source })
}

/// Writes a file that does not exist yet; a failed write leaves no part of it.
fn write_new(path: &Path, bytes: &[u8]) -> Result<(), ToolError> {
    let mut file =
        File::options().write(true).create_new(true).open(path).map_err(|source| ToolError::write(path, source))?;
    file.write_all(bytes).map_err(|source| {
        // The failure to report is the one of the write.
        let _ = fs::remove_file(path);
        ToolError::write(path, source)
    })
}

/// Prints a line or a text to the standard output, which may be a closed pipe.
fn print(text: &str) -> Result<(), ToolError> {
    writeln!(io::stdout(), "{}", text.trim_end()).map_err(ToolError::Output)
}
