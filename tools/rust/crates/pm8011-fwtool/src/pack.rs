//! Unpacking of all components of an image and packing of one.

use pm8011_image::{ContainerName, CpqLzhContainer, Error, FirmwareImage};

use crate::error::ToolError;

/// The header bytes after the checksum, as in the stock `.mem` and `.stp` containers.
const META: [u8; 5] = [0, 0, 0, 0x7b, 0x30];

/// An unpacked component of an image.
pub(crate) struct Component {
    /// The name of the file to write it to.
    pub(crate) name: String,
    pub(crate) data: Vec<u8>,
}

/// Returns every component of the image: the containers, the Option ROM, the blobs of the ILA.
pub(crate) fn unpack_all(image: &FirmwareImage<'_>) -> Result<Vec<Component>, ToolError> {
    let component = |name: String, data: Result<Vec<u8>, Error>| match data {
        Ok(data) => Ok(Component { name, data }),
        Err(source) => Err(ToolError::Component { name, source }),
    };
    let containers = image
        .containers()
        .iter()
        .map(|container| component(container.name().to_string(), container.decompress().map(|(data, _)| data)));
    let option_rom = component("option_rom.bin".to_owned(), Ok(image.option_rom_bytes().to_vec()));
    let blobs =
        image.cinfo().iter().enumerate().map(|(index, entry)| component(format!("cinfo_{index}.bin"), entry.unpack()));
    containers.chain([option_rom]).chain(blobs).collect()
}

/// Returns a container with the payload, after checking that it unpacks back to it.
pub(crate) fn pack(name: &ContainerName, payload: &[u8]) -> Result<Vec<u8>, ToolError> {
    let failed = |source| ToolError::Component { name: name.to_string(), source };
    let container = CpqLzhContainer::encode(name.as_str(), META, payload).map_err(failed)?;
    check_round_trip(&CpqLzhContainer::parse(&container, 0).map_err(failed)?, payload)?;
    Ok(container)
}

/// Checks that a packed container unpacks to the payload.
pub(crate) fn check_round_trip(container: &CpqLzhContainer<'_>, payload: &[u8]) -> Result<(), ToolError> {
    let name = || container.name().to_string();
    let (unpacked, _) = container.decompress().map_err(|source| ToolError::Component { name: name(), source })?;
    if unpacked == payload { Ok(()) } else { Err(ToolError::RoundTrip { name: name() }) }
}
