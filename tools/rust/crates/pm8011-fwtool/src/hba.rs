//! The programs the ILA loads: the check of an ELF file and the image with `pm8011-hba`.

use pm8011_image::checksum::ila_image_checksum8;
use pm8011_image::{ContainerName, Error, FirmwareImage, IlaCore, IlaElfReport, SlotSpec, sha256, verify_slot_crc};

use crate::error::ToolError;
use crate::inspect::hex;

/// The length of the header of a container.
const CONTAINER_HEADER: usize = 29;

/// Returns the text about a file that has passed the checks.
pub(crate) fn describe_elf(report: &IlaElfReport, core: IlaCore) -> String {
    let mut lines = vec![
        format!("Entry point: {:#010x}", report.entry),
        format!("Size:        {} B, ILA unpack buffer is {} B", report.unpacked_size, core.unpack_capacity()),
        "\nPT_LOAD".to_owned(),
    ];
    for segment in &report.segments {
        let flag = |bit, letter| if segment.flags & bit == 0 { '-' } else { letter };
        lines.push(format!(
            "  {:#010x}  filesz {:>7} B  memsz {:>7} B  align {:#x}  {}{}{}",
            segment.vaddr,
            segment.filesz,
            segment.memsz,
            segment.align,
            flag(4, 'R'),
            flag(2, 'W'),
            flag(1, 'X'),
        ));
    }
    lines.push(format!("\nILA checks for {core} ({}) passed", core.container()));
    lines.join("\n")
}

/// Returns the text about an image with custom programs for all three cores.
pub(crate) fn describe_image(image: &[u8]) -> Result<String, ToolError> {
    let parsed = FirmwareImage::parse(image).map_err(failed("image"))?;
    let mut lines = Vec::new();
    for core in [IlaCore::Aap1, IlaCore::Aap2, IlaCore::Iop] {
        let name = core.container();
        let container = ContainerName::new(name).and_then(|name| parsed.container(&name)).map_err(failed(name))?;
        let (program, stream_len) = container.decompress().map_err(failed(name))?;
        let packed_len = CONTAINER_HEADER + stream_len;
        let crc = match SlotSpec::containing(container.offset()) {
            Some(slot) => format!("{:#010x}", verify_slot_crc(image, slot).map_err(failed(name))?.stored),
            None => "none: slot has no trailer".to_owned(),
        };
        let (offset, size) = (container.offset(), program.len());
        lines.push(format!("{name:<12} @ {offset:#08x}  {size:>7} B -> {packed_len:>6} B  CRC-32 {crc}"));
    }
    lines.push(format!("ILA checksum: {:#04x}", ila_image_checksum8(image)));
    lines.push(format!("SHA-256:      {}", hex(&sha256(image))));
    Ok(lines.join("\n"))
}

/// Returns the function that adds the name of the component to an error.
fn failed(name: &str) -> impl FnOnce(Error) -> ToolError {
    move |source| ToolError::Component { name: name.to_owned(), source }
}
