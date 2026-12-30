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
    Aap1SlotPlacement, BOOTBLOCK_SIZE, Bank, ContainerName, Error, FLASH_DUMP_SIZE, FirmwareImage, FlashDump,
    HbaBuildOptions, IlaCore, IlaElfReport, PciClass, ReplacedContainer, UnpackBuffer, build_hba_image_with_options,
    build_option_rom_chain, effective_aap1_unpack_buffer, known_wcs_name, parse_standalone_chain, patch_ila_bootblock,
    replace_container, sha256, validate_ila_elf_with_unpack,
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

/// Warning printed to stderr by `patch-bootblock`.
const BOOTBLOCK_WARNING: &str = "\
WARNING: the ILA bootblock has no backup copy. The controller always boots from the first 64 KiB of flash;
the second bank cannot recover from a bad bootblock, and only an external programmer can restore the card.
This is especially dangerous on embedded controllers such as the P410i, which cannot be removed or replaced.";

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
        Command::InspectRom { rom } => {
            let bytes = read(rom)?;
            let chain = parse_standalone_chain(&bytes)
                .map_err(|source| ToolError::OptionRom { path: rom.to_owned(), source })?;
            print(&inspect::describe_option_rom(&bytes, &chain))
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
            write_all_new(directory, &components)?;
            let lines: Vec<_> =
                components.iter().map(|Component { name, data }| format!("{name:<16} {} B", data.len())).collect();
            print(&lines.join("\n"))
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
            let bytes = read(elf)?;
            let unpack = stock_unpack_buffer(*core, bytes.len());
            let report = check_elf(elf, &bytes, *core, unpack)?;
            print(&hba::describe_elf(&report, *core, unpack))
        }
        Command::BuildOptionRom { legacy, uefi, vendor_id, device_id, pci_class, output } => {
            build_option_rom(legacy.as_deref(), uefi.as_deref(), *vendor_id, *device_id, *pci_class, output)
        }
        Command::BuildHbaImage { base, elf, output, with_wcs, allow_unknown_wcs, option_rom, pci_class, aap1_slot } => {
            let options = HbaBuildOptions {
                embed_wcs: *with_wcs,
                allow_unknown_wcs: *allow_unknown_wcs,
                option_rom: None,
                pci_class: *pci_class,
                aap1_slot: *aap1_slot,
            };
            build_hba(base, elf, output, option_rom.as_deref(), options)
        }
    }
}

fn check_elf(path: &Path, bytes: &[u8], core: IlaCore, unpack: UnpackBuffer) -> Result<IlaElfReport, ToolError> {
    validate_ila_elf_with_unpack(bytes, core, unpack).map_err(|source| ToolError::Elf { path: path.to_owned(), source })
}

/// Returns the buffer a program of `elf_len` bytes for the core has in an image `build-hba-image` makes from the stock one
/// by default.
fn stock_unpack_buffer(core: IlaCore, elf_len: usize) -> UnpackBuffer {
    match core {
        IlaCore::Aap1 => {
            let stock = [IlaCore::Aap1, IlaCore::Aap2].map(IlaCore::default_unpack_buffer);
            effective_aap1_unpack_buffer(stock, elf_len, Aap1SlotPlacement::default())
        }
        IlaCore::Aap2 | IlaCore::Iop => core.default_unpack_buffer(),
    }
}

/// Builds a chained PCI Option ROM from an optional Legacy ROM and/or EFI PE image.
fn build_option_rom(
    legacy_path: Option<&Path>,
    uefi_path: Option<&Path>,
    vendor_id: u16,
    device_id: u16,
    pci_class: Option<PciClass>,
    output: &Path,
) -> Result<(), ToolError> {
    let legacy = legacy_path.map(read).transpose()?;
    let uefi = uefi_path.map(read).transpose()?;
    let rom = build_option_rom_chain(legacy.as_deref(), uefi.as_deref(), vendor_id, device_id, pci_class).map_err(
        |source| {
            let path = match &source {
                Error::BadEfiImage { .. } => uefi_path.or(legacy_path).unwrap_or(output),
                Error::BadOptionRomInput { .. } => legacy_path.or(uefi_path).unwrap_or(output),
                _ => output,
            };
            ToolError::OptionRom { path: path.to_owned(), source }
        },
    )?;
    let chain =
        parse_standalone_chain(&rom).map_err(|source| ToolError::OptionRom { path: output.to_owned(), source })?;
    write_new(output, &rom)?;
    print(&inspect::describe_option_rom(&rom, &chain))
}

/// Writes a copy of the base image that starts the program on AAP1 and keeps the other cores asleep.
///
/// The Option ROM of `options` comes from `option_rom_path`.
fn build_hba(
    base: &Path,
    elf: &Path,
    output: &Path,
    option_rom_path: Option<&Path>,
    options: HbaBuildOptions<'_>,
) -> Result<(), ToolError> {
    let image = read(base)?;
    let program = read(elf)?;
    let option_rom = option_rom_path.map(read).transpose()?;
    // The builder checks the program too; here its error gets the name of the right file.
    let parsed_base = parse(base, &image)?;
    let boot_cfg = parsed_base.boot_cfg();
    let unpack = effective_aap1_unpack_buffer(boot_cfg.unpack_buffers, program.len(), options.aap1_slot);
    check_elf(elf, &program, IlaCore::Aap1, unpack)?;
    let options = HbaBuildOptions { option_rom: option_rom.as_deref(), ..options };
    let built = build_hba_image_with_options(&image, &program, options).map_err(|source| match &source {
        Error::SlotOverflow { slot, .. } => ToolError::Component { name: slot.to_string(), source },
        Error::BadWcsTable { .. } | Error::BadWcsContents { .. } | Error::UnknownWcs { .. } => {
            ToolError::Component { name: "aap2.mem".to_owned(), source }
        }
        Error::BadOptionRom { .. } | Error::BadOptionRomInput { .. } | Error::OptionRomTooLarge { .. }
            if option_rom_path.is_some() =>
        {
            ToolError::OptionRom { path: option_rom_path.unwrap_or(base).to_owned(), source }
        }
        _ => ToolError::Image { path: base.to_owned(), source },
    })?;
    let parsed = parse(output, &built.image)?;
    let report = verify::check(&built.image, &parsed);
    if report.failures > 0 {
        print(&report.text)?;
        return Err(ToolError::ChecksFailed { count: report.failures });
    }
    write_new(output, &built.image)?;
    let replaced_rom = option_rom_path.map(|_| parsed.option_rom());
    print(&hba::describe_image(&built, boot_cfg.unpack_buffer(IlaCore::Aap1), replaced_rom))
}

/// Writes the microcode tables of the image to the directory, both or none.
///
/// Words that are no microcode are an error of the extraction, so they never get into a file.
fn extract_wcs(image: &Path, directory: &Path) -> Result<(), ToolError> {
    let bytes = read(image)?;
    let wcs = parse(image, &bytes)?
        .extract_wcs()
        .map_err(|source| ToolError::Component { name: "aap2.mem".to_owned(), source })?;
    let tables = [("wcs_rev1.bin", wcs.rev_b), ("wcs_rev2.bin", wcs.rev_c)];
    let files = tables
        .each_ref()
        .map(|(name, table)| Component { name: (*name).to_owned(), data: table.to_le_bytes().to_vec() });
    write_all_new(directory, &files)?;
    for (name, table) in tables {
        let digest_bytes = table.sha256();
        let (vma, offset, digest) = (table.vma, table.elf_offset, hex(&digest_bytes));
        let known = match known_wcs_name(table.revision, &digest_bytes) {
            Some(version) => format!("matches {version}"),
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
    eprintln!("{BOOTBLOCK_WARNING}");
    // A base with a boot block of its own does not parse, and then the board is just not known.
    if let Ok(parsed) = FirmwareImage::parse(&image)
        && parsed.pcie().board_model().is_embedded()
    {
        eprintln!("This image's boot_cfg targets {}: controller is embedded", summary::subsystem(parsed.pcie()));
    }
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
    // An error of the base as a whole gets the name of the file, one of the container its own name.
    parse(base, &image)?;
    let ReplacedContainer { image: patched, usage } =
        replace_container(&image, name.as_str(), &payload, None).map_err(failed)?;
    pack::check_round_trip(parse(output, &patched)?.container(name).map_err(failed)?, &payload)?;
    write_new(output, &patched)?;
    print(&format!(
        "Container:     {name} @ {:#08x}, {} B -> {} B\nSlot:          {}\nSlot CRC-32:   {}\nByte {ILA_BALANCE:#08x}: {:#04x} -> {:#04x}",
        usage.offset,
        usage.unpacked_len,
        usage.packed_len,
        hba::fill(&usage),
        hba::slot_crc(&usage),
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

/// Writes the files to the directory, which may not exist yet, all or none: a conflict is found before the first write,
/// and a later failure takes back what has been written.
fn write_all_new(directory: &Path, files: &[Component]) -> Result<(), ToolError> {
    let paths: Vec<_> = files.iter().map(|file| directory.join(&file.name)).collect();
    for path in &paths {
        // A dangling link is in the way too, so the links are not followed.
        match path.symlink_metadata() {
            Ok(_) => return Err(ToolError::write(path, io::ErrorKind::AlreadyExists.into())),
            Err(error) if error.kind() == io::ErrorKind::NotFound => {}
            Err(error) => return Err(ToolError::write(path, error)),
        }
    }
    fs::create_dir_all(directory).map_err(|source| ToolError::write(directory, source))?;
    for (index, (path, file)) in paths.iter().zip(files).enumerate() {
        write_new(path, &file.data).inspect_err(|_| {
            for written in &paths[..index] {
                // The failure to report is the one of the write.
                let _ = fs::remove_file(written);
            }
        })?;
    }
    Ok(())
}

/// Prints a line or a text to the standard output, which may be a closed pipe.
fn print(text: &str) -> Result<(), ToolError> {
    writeln!(io::stdout(), "{}", text.trim_end()).map_err(ToolError::Output)
}
