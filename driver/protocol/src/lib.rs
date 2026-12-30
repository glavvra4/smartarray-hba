//! The protocol PM8011-HBA v1 between a host driver and the firmware of a controller on the PM8011.
//!
//! The crate holds what both sides must agree on: registers, structures in shared memory and the arithmetic of the
//! rings. It does no input or output. The specification is `docs/protocol.md`; the C mirror of the crate is
//! `driver/linux/pm8011_proto.h`. A change of one of the three changes all of them.
//!
//! Every multi-byte value on the wire is little-endian. The structures keep values in the byte order of the CPU, and
//! only `to_bytes` and `from_bytes` cross the boundary.

#![no_std]
#![forbid(unsafe_code)]

pub mod board;
pub mod cfg;
pub mod crc32;
pub mod flash;
pub mod flash_wcs;
pub mod log;
pub mod queue;
pub mod regs;
pub mod sas;
mod wire;

/// The major version of the protocol: sides with different major versions do not work together.
pub const PROTO_MAJOR: u16 = 1;
/// The minor version of the protocol: a higher one only adds to a lower one.
pub const PROTO_MINOR: u16 = 3;

/// The highest number of queue pairs: one for each of the 16 MSI-X vectors of the chip.
pub const MAX_QUEUES: u16 = 16;
/// The lowest depth of a ring.
pub const MIN_QUEUE_DEPTH: u16 = 16;
/// The highest depth of a ring.
pub const MAX_QUEUE_DEPTH: u16 = 1024;
/// The lowest limit of the data of a command that a firmware may have, in bytes.
pub const MIN_MAX_TRANSFER: u32 = 4096;
