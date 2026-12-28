//! The boards on the PM8011: what differs between them, as data, and how a board is recognized.
//!
//! All of them have the PCI ID `103c:323a`; the subsystem ID names the board. The numbers of [`BoardId`] and the IDs
//! are those of `driver/protocol/src/board.rs`. The form factor, the PHYs and the memory follow the descriptions of
//! the products: nothing of it is read from a board, and what is not known for certain is `None`.

use crate::overrides::INITSTRING_MAGIC;

/// The subsystem vendor of the boards: HP.
const HP: u16 = 0x103c;

/// The place of the subsystem device ID in the `boot_cfg`; the vendor ID follows it, both are big-endian.
const SUBSYS_DEVICE: usize = 0x1064;
/// How much of the `boot_cfg` [`detect_board`] needs: up to the end of the subsystem IDs.
pub const BOOT_CFG_SIZE: usize = SUBSYS_DEVICE + 4;

/// A board; the number is the one the host protocol uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum BoardId {
    /// A board without a profile.
    Unknown = 0,
    /// Smart Array P212.
    P212 = 1,
    /// Smart Array P410.
    P410 = 2,
    /// Smart Array P410i, embedded in the system board of a server.
    P410i = 3,
    /// Smart Array P411.
    P411 = 4,
    /// Smart Array P711m, a mezzanine card.
    P711m = 5,
    /// Smart Array P712m, a mezzanine card.
    P712m = 6,
    /// Smart Array P812.
    P812 = 7,
}

/// How a board is built into the server.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormFactor {
    /// A PCIe card.
    AddInCard,
    /// Soldered to the system board: a bad boot block cannot be repaired by a swap of the card.
    Embedded,
    /// A mezzanine card of a blade server.
    Mezzanine,
}

impl FormFactor {
    /// Returns the name for the console.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::AddInCard => "add-in card",
            Self::Embedded => "embedded",
            Self::Mezzanine => "mezzanine card",
        }
    }
}

/// What a missing memory module means. In both cases the firmware goes on in the SRAM, the mode ZMR of the ILA.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DdrPolicy {
    /// The board is also sold without a module: its absence is normal.
    OptionalZmrFallback,
    /// The board is sold with a module: its absence deserves a warning.
    ExpectedWithZmrFallback,
}

impl DdrPolicy {
    /// Returns the name for the console.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::OptionalZmrFallback => "module optional, else ZMR",
            Self::ExpectedWithZmrFallback => "module expected, else ZMR with a warning",
        }
    }
}

/// What the firmware knows about a board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardProfile {
    /// The board.
    pub id: BoardId,
    /// The name as HPE writes it.
    pub name: &'static str,
    /// The subsystem vendor ID the profile was looked up by, 0 when none was read.
    pub subsys_vendor: u16,
    /// The subsystem device ID the profile was looked up by, 0 when none was read.
    pub subsys_device: u16,
    /// How the board is built in.
    pub form_factor: Option<FormFactor>,
    /// The PHYs that go to internal connectors.
    pub internal_phys: Option<u8>,
    /// The PHYs that go to external connectors.
    pub external_phys: Option<u8>,
    /// What a missing memory module means.
    pub ddr_policy: DdrPolicy,
    /// Whether GPIO 0 to 7 show the POST codes. The stock ILA drives them on every board; whether a board has the LEDs
    /// is not confirmed.
    pub has_post_leds: bool,
}

/// What the boards of HP have in common.
const HP_BOARD: BoardProfile = BoardProfile { subsys_vendor: HP, has_post_leds: true, ..BoardProfile::generic() };

/// The known boards: a new one is a new element.
const BOARDS: [BoardProfile; 7] = [
    BoardProfile {
        id: BoardId::P212,
        name: "P212",
        subsys_device: 0x3241,
        form_factor: Some(FormFactor::AddInCard),
        internal_phys: Some(4),
        external_phys: Some(4),
        ..HP_BOARD
    },
    BoardProfile {
        id: BoardId::P410,
        name: "P410",
        subsys_device: 0x3243,
        form_factor: Some(FormFactor::AddInCard),
        internal_phys: Some(8),
        external_phys: Some(0),
        ..HP_BOARD
    },
    BoardProfile {
        id: BoardId::P410i,
        name: "P410i",
        subsys_device: 0x3245,
        form_factor: Some(FormFactor::Embedded),
        internal_phys: Some(8),
        external_phys: Some(0),
        ..HP_BOARD
    },
    BoardProfile {
        id: BoardId::P411,
        name: "P411",
        subsys_device: 0x3247,
        form_factor: Some(FormFactor::AddInCard),
        internal_phys: Some(0),
        external_phys: Some(8),
        ddr_policy: DdrPolicy::ExpectedWithZmrFallback,
        ..HP_BOARD
    },
    // It has more ports than the chip has PHYs, so they do not go to the connectors directly.
    BoardProfile {
        id: BoardId::P812,
        name: "P812",
        subsys_device: 0x3249,
        form_factor: Some(FormFactor::AddInCard),
        ddr_policy: DdrPolicy::ExpectedWithZmrFallback,
        ..HP_BOARD
    },
    BoardProfile {
        id: BoardId::P712m,
        name: "P712m",
        subsys_device: 0x324a,
        form_factor: Some(FormFactor::Mezzanine),
        ..HP_BOARD
    },
    BoardProfile {
        id: BoardId::P711m,
        name: "P711m",
        subsys_device: 0x324b,
        form_factor: Some(FormFactor::Mezzanine),
        ddr_policy: DdrPolicy::ExpectedWithZmrFallback,
        ..HP_BOARD
    },
];

impl BoardProfile {
    /// Returns the profile of a board nothing is known about.
    pub const fn generic() -> Self {
        Self {
            id: BoardId::Unknown,
            name: "unknown",
            subsys_vendor: 0,
            subsys_device: 0,
            form_factor: None,
            internal_phys: None,
            external_phys: None,
            ddr_policy: DdrPolicy::OptionalZmrFallback,
            has_post_leds: false,
        }
    }

    /// Returns the profile of the board with the subsystem IDs: [`BoardProfile::generic`] with these IDs for a board
    /// that is not in the list.
    pub fn from_subsys(subsys_vendor: u16, subsys_device: u16) -> Self {
        BOARDS
            .into_iter()
            .find(|board| (board.subsys_vendor, board.subsys_device) == (subsys_vendor, subsys_device))
            .unwrap_or(Self { subsys_vendor, subsys_device, ..Self::generic() })
    }

    /// Returns whether the boot block may be replaced: only on a board that is known to come out of the server, to a
    /// programmer. The others run the `ila-payload` build.
    pub const fn boot_block_is_replaceable(&self) -> bool {
        matches!(self.form_factor, Some(FormFactor::AddInCard | FormFactor::Mezzanine))
    }
}

/// Recognizes the board by the `boot_cfg` in the flash, of which the first [`BOOT_CFG_SIZE`] bytes are enough.
///
/// Without the signature or the IDs the result is [`BoardProfile::generic`]. The stock ILA replaces these IDs by those
/// of another source (`0xbfc07a04..0xbfc07a9c`), so the flash of a board may name another one: the IDs in
/// [`crate::handoff::Handoff`] come first when there are any.
pub fn detect_board(boot_cfg_flash: Option<&[u8]>) -> BoardProfile {
    match boot_cfg_flash.and_then(subsystem) {
        Some((vendor, device)) => BoardProfile::from_subsys(vendor, device),
        None => BoardProfile::generic(),
    }
}

/// Returns the subsystem vendor and device IDs of a `boot_cfg`.
fn subsystem(boot_cfg: &[u8]) -> Option<(u16, u16)> {
    if !boot_cfg.starts_with(&INITSTRING_MAGIC) {
        return None;
    }
    let [device_high, device_low, vendor_high, vendor_low] = *boot_cfg.get(SUBSYS_DEVICE..)?.first_chunk::<4>()?;
    Some((u16::from_be_bytes([vendor_high, vendor_low]), u16::from_be_bytes([device_high, device_low])))
}

#[cfg(test)]
mod tests {
    use super::{BOOT_CFG_SIZE, BoardId, BoardProfile, detect_board};

    /// Returns a `boot_cfg` with the signature and the subsystem of a P410i.
    fn boot_cfg() -> [u8; BOOT_CFG_SIZE] {
        let mut bytes = [0; BOOT_CFG_SIZE];
        bytes[..5].copy_from_slice(&[0x00, 0xa5, 0x5a, 0x96, 0x69]);
        bytes[0x1064..0x1068].copy_from_slice(&[0x32, 0x45, 0x10, 0x3c]);
        bytes
    }

    // The numbers and the names are the same as in `driver/protocol/src/board.rs`.
    #[test]
    fn a_subsystem_id_gives_the_board_and_whether_its_boot_block_may_be_replaced() {
        for (vendor, device, number, name, replaceable) in [
            (0x103c, 0x3241, 1, "P212", true),
            (0x103c, 0x3243, 2, "P410", true),
            (0x103c, 0x3245, 3, "P410i", false),
            (0x103c, 0x3247, 4, "P411", true),
            (0x103c, 0x324b, 5, "P711m", true),
            (0x103c, 0x324a, 6, "P712m", true),
            (0x103c, 0x3249, 7, "P812", true),
            (0x103c, 0x324f, 0, "unknown", false),
            // The device ID means nothing without the vendor.
            (0x9005, 0x3241, 0, "unknown", false),
        ] {
            let board = BoardProfile::from_subsys(vendor, device);
            let found = (board.id as u16, board.name, board.boot_block_is_replaceable());
            assert_eq!(found, (number, name, replaceable), "{vendor:04x}:{device:04x}");
            assert_eq!((board.subsys_vendor, board.subsys_device), (vendor, device));
        }
    }

    #[test]
    fn the_boot_cfg_names_the_board() {
        assert_eq!(detect_board(Some(&boot_cfg())).id, BoardId::P410i);
    }

    #[test]
    fn a_boot_cfg_that_is_missing_unsigned_or_cut_off_names_no_board() {
        let signed = boot_cfg();
        let mut unsigned = boot_cfg();
        unsigned[4] ^= 1;
        let cases = [
            ("missing", None),
            ("empty", Some(&signed[..0])),
            ("unsigned", Some(&unsigned[..])),
            ("cut off", Some(&signed[..BOOT_CFG_SIZE - 1])),
        ];
        for (case, bytes) in cases {
            assert_eq!(detect_board(bytes), BoardProfile::generic(), "{case}");
        }
    }
}
