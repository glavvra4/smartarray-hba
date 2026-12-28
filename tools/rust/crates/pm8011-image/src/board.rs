//! The Smart Array boards on the PM8011 and the subsystem IDs that tell them apart.
//!
//! All of them have the PCI ID `103c:323a`. The list is the same as in `driver/protocol/src/board.rs`.

/// The subsystem vendor of the boards: HP.
const HP: u16 = 0x103c;

/// A model of the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardModel {
    /// Smart Array P212.
    P212,
    /// Smart Array P410.
    P410,
    /// Smart Array P410i, embedded in the system board of a server.
    P410i,
    /// Smart Array P411.
    P411,
    /// Smart Array P711m, a mezzanine card.
    P711m,
    /// Smart Array P712m, a mezzanine card.
    P712m,
    /// Smart Array P812.
    P812,
    /// A board that is not in the list.
    Unknown {
        /// The subsystem vendor ID.
        vendor: u16,
        /// The subsystem device ID.
        device: u16,
    },
}

impl BoardModel {
    /// Returns the board with the subsystem IDs.
    pub fn from_subsys(vendor: u16, device: u16) -> Self {
        match (vendor, device) {
            (HP, 0x3241) => Self::P212,
            (HP, 0x3243) => Self::P410,
            (HP, 0x3245) => Self::P410i,
            (HP, 0x3247) => Self::P411,
            (HP, 0x3249) => Self::P812,
            (HP, 0x324a) => Self::P712m,
            (HP, 0x324b) => Self::P711m,
            _ => Self::Unknown { vendor, device },
        }
    }

    /// Returns the name of the model as HPE writes it, `None` for an unknown board.
    pub fn name(&self) -> Option<&'static str> {
        match self {
            Self::P212 => Some("P212"),
            Self::P410 => Some("P410"),
            Self::P410i => Some("P410i"),
            Self::P411 => Some("P411"),
            Self::P711m => Some("P711m"),
            Self::P712m => Some("P712m"),
            Self::P812 => Some("P812"),
            Self::Unknown { .. } => None,
        }
    }

    /// Returns whether the controller is soldered to the system board of a server, so that a flash without a working
    /// boot block takes the whole server out of service. An unknown board is not known to be.
    pub fn is_embedded(&self) -> bool {
        match self {
            Self::P410i => true,
            Self::P212 | Self::P410 | Self::P411 | Self::P711m | Self::P712m | Self::P812 | Self::Unknown { .. } => {
                false
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::BoardModel;

    #[test]
    fn the_subsystem_ids_give_the_model_and_its_name() {
        let unknown = |vendor, device| BoardModel::Unknown { vendor, device };
        for (vendor, device, model, name) in [
            (0x103c, 0x3241, BoardModel::P212, Some("P212")),
            (0x103c, 0x3243, BoardModel::P410, Some("P410")),
            (0x103c, 0x3245, BoardModel::P410i, Some("P410i")),
            (0x103c, 0x3247, BoardModel::P411, Some("P411")),
            (0x103c, 0x3249, BoardModel::P812, Some("P812")),
            (0x103c, 0x324a, BoardModel::P712m, Some("P712m")),
            (0x103c, 0x324b, BoardModel::P711m, Some("P711m")),
            (0x103c, 0x3242, unknown(0x103c, 0x3242), None),
            // The device ID means nothing without the vendor.
            (0x9005, 0x3241, unknown(0x9005, 0x3241), None),
        ] {
            let found = BoardModel::from_subsys(vendor, device);
            assert_eq!((found, found.name()), (model, name), "{vendor:04x}:{device:04x}");
        }
    }

    #[test]
    fn only_the_p410i_is_embedded() {
        let devices = [0x3241, 0x3243, 0x3245, 0x3247, 0x3249, 0x324a, 0x324b, 0x3242];
        let embedded = devices.map(|device| BoardModel::from_subsys(0x103c, device)).into_iter();
        assert_eq!(embedded.filter(BoardModel::is_embedded).collect::<Vec<_>>(), [BoardModel::P410i]);
    }
}
