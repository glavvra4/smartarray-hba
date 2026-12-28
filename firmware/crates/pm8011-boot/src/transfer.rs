//! The steps of a read on the two-wire bus.
//!
//! The SEEPROM holds the `boot_cfg` of the board, so the module knows reads only. A device writes when a data byte
//! follows the offset: no [`Step`] stands for one, and [`random_read`] always goes on with a repeated START and the
//! read address.
//!
//! Source: the ILA, `0xbfc05884` for the sequence and `0xbfc04e6c..0xbfc04f4c` for the commands.

use pm8011_pac::twi::{
    COMMAND_ACK, COMMAND_DATA_SHIFT, COMMAND_RECEIVE, COMMAND_SEND, COMMAND_START, COMMAND_STOP, Port,
};

/// The address of a device, as the first byte on the bus has it: bit 0 is free for the direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BusAddress(u8);

impl BusAddress {
    /// The SEEPROM of the board on port 0.
    pub const SEEPROM: Self = Self(0xa0);

    /// Returns the address in a byte whose lowest bit is the direction.
    pub const fn from_byte(byte: u8) -> Self {
        Self(byte & 0xfe)
    }

    /// Returns the first byte of a transfer to the device.
    const fn to_write(self) -> u8 {
        self.0
    }

    /// Returns the first byte of a transfer from the device.
    const fn to_read(self) -> u8 {
        self.0 | 1
    }
}

/// A device on one of the ports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Device {
    /// The port.
    pub port: Port,
    /// The address on its bus.
    pub address: BusAddress,
}

/// The place of the first byte in a device; the device defines the width.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Offset {
    /// One byte: an SPD or a SEEPROM of up to 2 KiB.
    Byte(u8),
    /// Two bytes, the high one first: a larger SEEPROM.
    Word(u16),
}

impl Offset {
    /// Returns whether so many bytes from here, at least one, end before the offset would wrap around.
    pub fn holds(self, length: usize) -> bool {
        let (start, end) = match self {
            Self::Byte(offset) => (usize::from(offset), 0x100),
            Self::Word(offset) => (usize::from(offset), 0x1_0000),
        };
        length != 0 && length <= end - start
    }
}

/// A step of a read: one byte on the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// A START, or a repeated one, and the address byte of the device.
    Start(u8),
    /// A byte of the offset.
    Offset(u8),
    /// A byte from the device, acknowledged when another one follows.
    Receive,
    /// The last byte from the device, followed by a STOP.
    ReceiveLast,
}

impl Step {
    /// Returns the data byte in its place in the command register and the bits that start the step.
    pub const fn command(self) -> (u32, u32) {
        match self {
            Self::Start(byte) => ((byte as u32) << COMMAND_DATA_SHIFT, COMMAND_START | COMMAND_SEND),
            Self::Offset(byte) => ((byte as u32) << COMMAND_DATA_SHIFT, COMMAND_SEND),
            Self::Receive => (0, COMMAND_RECEIVE | COMMAND_ACK),
            Self::ReceiveLast => (0, COMMAND_RECEIVE | COMMAND_STOP),
        }
    }
}

/// Returns the steps that select an offset, turn the bus around and read `length` bytes, at least one.
pub fn random_read(address: BusAddress, offset: Offset, length: usize) -> impl Iterator<Item = Step> {
    let (high, low) = match offset {
        Offset::Byte(offset) => (None, offset),
        Offset::Word(offset) => {
            let [high, low] = offset.to_be_bytes();
            (Some(Step::Offset(high)), low)
        }
    };
    let select = [Some(Step::Start(address.to_write())), high, Some(Step::Offset(low))];
    let turn = [Some(Step::Start(address.to_read()))];
    let more = (1..length).map(|_| Step::Receive);
    select.into_iter().chain(turn).flatten().chain(more).chain([Step::ReceiveLast])
}

#[cfg(test)]
mod tests {
    use super::{BusAddress, Offset, Step, random_read};

    #[test]
    fn a_read_selects_the_offset_and_turns_the_bus_around() {
        let steps = [Step::Start(0xa0), Step::Offset(0x04), Step::Start(0xa1), Step::Receive, Step::ReceiveLast];
        assert!(random_read(BusAddress::SEEPROM, Offset::Byte(0x04), 2).eq(steps));
    }

    #[test]
    fn a_wide_offset_goes_high_byte_first() {
        let steps = [Step::Start(0xa0), Step::Offset(0x12), Step::Offset(0x34), Step::Start(0xa1), Step::ReceiveLast];
        assert!(random_read(BusAddress::SEEPROM, Offset::Word(0x1234), 1).eq(steps));
    }

    #[test]
    fn only_the_offset_is_sent_after_the_write_address() {
        for (offset, width) in [(Offset::Byte(0), 1), (Offset::Word(0), 2)] {
            for length in [1, 2, 64, 256] {
                let after_address = random_read(BusAddress::SEEPROM, offset, length).skip(1);
                let sent = after_address.take_while(|step| *step != Step::Start(0xa1)).count();
                assert_eq!(sent, width, "{offset:?}, {length} bytes");
            }
        }
    }

    #[test]
    fn the_commands_are_those_of_the_ila() {
        let cases = [
            (Step::Start(0xaa), (0xaa00, 0x05)),
            (Step::Offset(0x04), (0x0400, 0x01)),
            (Step::Receive, (0, 0x12)),
            (Step::ReceiveLast, (0, 0x0a)),
        ];
        for (step, command) in cases {
            assert_eq!(step.command(), command, "{step:?}");
        }
    }

    #[test]
    fn a_read_ends_before_the_offset_wraps_around() {
        assert!(Offset::Byte(0x04).holds(0xfc) && !Offset::Byte(0x04).holds(0xfd));
        assert!(Offset::Word(0xfff0).holds(0x10) && !Offset::Word(0xfff0).holds(0x11));
        assert!(!Offset::Byte(0).holds(0));
    }

    #[test]
    fn the_direction_bit_is_no_part_of_an_address() {
        assert_eq!(BusAddress::from_byte(0xa1), BusAddress::SEEPROM);
    }
}
