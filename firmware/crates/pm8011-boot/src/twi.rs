//! The two-wire ports: initialization, recovery of the bus and reads.
//!
//! There is no write to a device and there must be none: the SEEPROM holds the `boot_cfg` of the board. What goes over
//! the bus is decided in [`crate::transfer`].
//!
//! Source: the ILA, `0xbfc05154` for the initialization, `0xbfc0521c` for the recovery, `0xbfc0537c` for the idle check
//! and `0xbfc04fb4..0xbfc05884` for the transfer.

use core::fmt;

use pm8011_pac::periph;
use pm8011_pac::twi::{
    COMMAND_STOP, DIVIDER_100_KHZ, Port, PortRegisters, STATE_ACK, STATE_BUSY, STATE_DATA_HELD, STATE_LINES,
    STATUS_BUS_ACTIVE, STATUS_BUS_ERROR, STATUS_CLEAR, STATUS_DONE, received_byte,
};

use crate::boot_cfg::{HEADER_OFFSET, HEADER_SIZE, Header, HeaderError, SEEPROM};
use crate::checksum::sum8;
use crate::spd::{SPD_SIZE, SpdError};
use crate::time;
use crate::transfer::{Device, Offset, Step, random_read};

/// Half a period of the recovery clock, and the time the lines have to settle.
const LINE_US: u32 = 50;
/// The clock pulses that make a device give up a byte it is in the middle of: 8 bits and the acknowledge.
const RECOVERY_PULSES: u32 = 9;
/// The time from a command until its state is valid.
const COMMAND_US: u32 = 20;
/// The time limit of a byte to the device, about five bytes at 100 kHz.
const SEND_TIMEOUT_US: u32 = 500;
/// The time limit of a byte from the device.
const RECEIVE_TIMEOUT_US: u32 = 1_000;
/// How many times a read is tried.
const ATTEMPTS: u32 = 3;

/// Why nothing was read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TwiError {
    /// The bytes are not all behind the offset, or there are none.
    Range,
    /// The lines do not become idle; the value is the state of the port.
    Stuck(u32),
    /// The device does not answer.
    NoAcknowledge,
    /// The port reports a bus error.
    BusError,
    /// The port did not finish a byte.
    Timeout,
    /// The header of the SEEPROM is not valid.
    Header(HeaderError),
    /// The SPD is not valid.
    Spd(SpdError),
}

impl fmt::Display for TwiError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Range => write!(f, "the read is empty or passes the end of the device"),
            Self::Stuck(state) => write!(f, "the bus is stuck, state {state:#010x}"),
            Self::NoAcknowledge => write!(f, "no acknowledge"),
            Self::BusError => write!(f, "bus error"),
            Self::Timeout => write!(f, "the port does not finish"),
            Self::Header(error) => write!(f, "{error}"),
            Self::Spd(error) => write!(f, "{error}"),
        }
    }
}

impl core::error::Error for TwiError {}

/// Resets a port, enables it at 100 kHz and frees its bus.
///
/// # Errors
///
/// [`TwiError::Stuck`] when the bus does not become idle.
pub fn init(port: Port) -> Result<(), TwiError> {
    let registers = registers(port);
    periph::twi().control.modify(|control| control | port.reset_bit() | port.enable_bit());
    registers.divider.write(DIVIDER_100_KHZ);
    registers.status.write(STATUS_CLEAR);
    recover_bus(port)
}

/// Returns the state register of a port: the busy bit, the levels of the lines and the last byte.
pub fn state(port: Port) -> u32 {
    registers(port).state.read()
}

/// Resets a port, and when a device holds the data line low, sends nine clock pulses so that it lets go.
///
/// No START and no data go out: a device cannot take the pulses for a write.
///
/// # Errors
///
/// [`TwiError::Stuck`] when the lines are not idle after it.
pub fn recover_bus(port: Port) -> Result<(), TwiError> {
    let twi = periph::twi();
    twi.control.modify(|control| control | port.reset_bit());
    time::udelay(LINE_US);
    twi.control.modify(|control| control & !port.reset_bit());

    if state(port) & STATE_LINES == STATE_DATA_HELD {
        let released = twi.manual.read();
        let taken = released | port.manual_take();
        twi.manual.write(taken);
        let taken = taken & !port.manual_release();
        twi.manual.write(taken);
        time::udelay(LINE_US);
        for _ in 0..RECOVERY_PULSES {
            twi.manual.write(taken & !port.manual_clock());
            time::udelay(LINE_US);
            twi.manual.write(taken | port.manual_clock());
            time::udelay(LINE_US);
        }
        twi.manual.write(released);
    }
    if is_idle(port) { Ok(()) } else { Err(TwiError::Stuck(state(port))) }
}

/// Reads bytes of a device from an offset; `bytes` has at least one place.
///
/// # Errors
///
/// The error of the last attempt.
pub fn read_bytes(device: Device, offset: Offset, bytes: &mut [u8]) -> Result<(), TwiError> {
    if !offset.holds(bytes.len()) {
        return Err(TwiError::Range);
    }
    retry(device.port, || transfer(device, offset, bytes))
}

/// Reads the header of the `boot_cfg` in the SEEPROM.
///
/// The offset has one byte, as in the ILA. A SEEPROM with offsets of two bytes answers with other data then, which the
/// CRC does not pass; it is not changed by that.
///
/// # Errors
///
/// The error of the last attempt; [`TwiError::Header`] for a wrong CRC or version.
pub fn read_seeprom_header() -> Result<Header, TwiError> {
    retry(SEEPROM.port, || {
        let mut bytes = [0; HEADER_SIZE];
        transfer(SEEPROM, HEADER_OFFSET, &mut bytes)?;
        Header::parse(bytes).map_err(TwiError::Header)
    })
}

/// Reads the SPD of a memory module and compares its checksum, byte 63.
///
/// # Errors
///
/// The error of the last attempt; [`TwiError::NoAcknowledge`] when there is no module.
pub fn read_spd(module: Device) -> Result<[u8; SPD_SIZE], TwiError> {
    retry(module.port, || {
        let mut bytes = [0; SPD_SIZE];
        transfer(module, Offset::Byte(0), &mut bytes)?;
        let (calculated, stored) = (sum8(&bytes[..SPD_SIZE - 1]), bytes[SPD_SIZE - 1]);
        if calculated == stored { Ok(bytes) } else { Err(TwiError::Spd(SpdError::Checksum { calculated, stored })) }
    })
}

fn registers(port: Port) -> &'static PortRegisters {
    &periph::twi().ports[port.index()]
}

/// Tries a read several times and recovers the bus in between.
fn retry<T>(port: Port, mut attempt: impl FnMut() -> Result<T, TwiError>) -> Result<T, TwiError> {
    let mut result = attempt();
    for _ in 1..ATTEMPTS {
        if result.is_ok() || recover_bus(port).is_err() {
            break;
        }
        result = attempt();
    }
    result
}

/// Reads bytes once; the caller has checked that the offset holds them.
fn transfer(device: Device, offset: Offset, bytes: &mut [u8]) -> Result<(), TwiError> {
    if !is_idle(device.port) {
        registers(device.port).status.write(STATUS_BUS_ERROR);
        return Err(TwiError::Stuck(state(device.port)));
    }
    let length = bytes.len();
    let mut places = bytes.iter_mut();
    for step in random_read(device.address, offset, length) {
        if let Some(byte) = execute(device.port, step)?
            && let Some(place) = places.next()
        {
            *place = byte;
        }
    }
    Ok(())
}

/// Puts one byte on the bus or takes one from it; after an error the transfer is over.
fn execute(port: Port, step: Step) -> Result<Option<u8>, TwiError> {
    let registers = registers(port);
    let (data, start) = step.command();
    let received = match step {
        Step::Start(_) | Step::Offset(_) => {
            // The byte first and the bits that send it after it, as the ILA does.
            registers.command.write(data);
            registers.command.write(data | start);
            time::udelay(COMMAND_US);
            if !time::wait_until(SEND_TIMEOUT_US, || registers.state.read() & STATE_BUSY == 0) {
                return Err(give_up(registers, TwiError::Timeout));
            }
            None
        }
        Step::Receive | Step::ReceiveLast => {
            registers.command.write(start);
            time::udelay(COMMAND_US);
            registers.status.write(STATUS_DONE);
            if !time::wait_until(RECEIVE_TIMEOUT_US, || registers.status.read() & STATUS_DONE != 0) {
                return Err(give_up(registers, TwiError::Timeout));
            }
            Some(received_byte(registers.state.read()))
        }
    };
    if registers.status.read() & STATUS_BUS_ERROR != 0 {
        registers.status.write(STATUS_BUS_ERROR);
        return Err(TwiError::BusError);
    }
    if received.is_none() && registers.state.read() & STATE_ACK == 0 {
        return Err(give_up(registers, TwiError::NoAcknowledge));
    }
    Ok(received)
}

/// Ends a transfer with a STOP and returns its error.
fn give_up(registers: &PortRegisters, error: TwiError) -> TwiError {
    // The whole register: a send bit that is still set would put another byte on the bus.
    registers.command.write(COMMAND_STOP);
    time::udelay(COMMAND_US);
    // The recovery before the next attempt sees whether the STOP went out.
    let _ = time::wait_until(SEND_TIMEOUT_US, || registers.state.read() & STATE_BUSY == 0);
    error
}

/// Returns whether nobody uses the bus: both lines are high and stay so.
fn is_idle(port: Port) -> bool {
    let registers = registers(port);
    registers.status.write(STATUS_BUS_ACTIVE);
    time::udelay(LINE_US);
    registers.status.read() & STATUS_BUS_ACTIVE == 0 && registers.state.read() & STATE_LINES == STATE_LINES
}
