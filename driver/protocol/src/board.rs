//! The boards on the PM8011 and the PCI IDs that tell them apart.
//!
//! All of them have one PCI ID, [`PCI_VENDOR`] and [`PCI_DEVICE`]; the subsystem device names the board. The numbers of
//! the boards are those of `drivers/scsi/hpsa.c`.

/// The PCI vendor and the subsystem vendor of the boards: HP.
pub const PCI_VENDOR: u16 = 0x103c;
/// The PCI device of the boards.
pub const PCI_DEVICE: u16 = 0x323a;

/// The subsystem device of Smart Array P212.
pub const SUBSYS_P212: u16 = 0x3241;
/// The subsystem device of Smart Array P410.
pub const SUBSYS_P410: u16 = 0x3243;
/// The subsystem device of Smart Array P410i.
pub const SUBSYS_P410I: u16 = 0x3245;
/// The subsystem device of Smart Array P411.
pub const SUBSYS_P411: u16 = 0x3247;
/// The subsystem device of Smart Array P812.
pub const SUBSYS_P812: u16 = 0x3249;
/// The subsystem device of Smart Array P712m.
pub const SUBSYS_P712M: u16 = 0x324a;
/// The subsystem device of Smart Array P711m.
pub const SUBSYS_P711M: u16 = 0x324b;

/// The board whose profile the firmware works by, the value of the field `board_id`.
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

impl BoardId {
    /// Returns the board of a subsystem device ID, [`BoardId::Unknown`] for an ID that is not in the list.
    pub const fn from_subsys_device(subsys_device: u16) -> Self {
        match subsys_device {
            SUBSYS_P212 => Self::P212,
            SUBSYS_P410 => Self::P410,
            SUBSYS_P410I => Self::P410i,
            SUBSYS_P411 => Self::P411,
            SUBSYS_P812 => Self::P812,
            SUBSYS_P712M => Self::P712m,
            SUBSYS_P711M => Self::P711m,
            _ => Self::Unknown,
        }
    }

    /// Returns the name of the board as HPE writes it.
    pub const fn as_str(&self) -> &'static str {
        match self {
            Self::Unknown => "unknown",
            Self::P212 => "P212",
            Self::P410 => "P410",
            Self::P410i => "P410i",
            Self::P411 => "P411",
            Self::P711m => "P711m",
            Self::P712m => "P712m",
            Self::P812 => "P812",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::BoardId;

    // The numbers and the names are the same as in driver/linux/tests/test_proto_abi.c.
    #[test]
    fn a_subsystem_device_gives_the_number_and_the_name_of_the_board() {
        for (subsys_device, number, name) in [
            (0x3241, 1, "P212"),
            (0x3243, 2, "P410"),
            (0x3245, 3, "P410i"),
            (0x3247, 4, "P411"),
            (0x324b, 5, "P711m"),
            (0x324a, 6, "P712m"),
            (0x3249, 7, "P812"),
            (0x3240, 0, "unknown"),
            (0x3242, 0, "unknown"),
            (0x324f, 0, "unknown"),
            (0xffff, 0, "unknown"),
        ] {
            let board = BoardId::from_subsys_device(subsys_device);
            assert_eq!((board as u16, board.as_str()), (number, name), "{subsys_device:#06x}");
        }
    }
}
