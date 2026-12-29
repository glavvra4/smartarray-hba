//! Open-source UEFI x86_64 Option ROM driver for HPE Smart Array PM8011 HBA controllers (`103c:323a`).
//!
//! All controller handshake, DMA ring management, SATA/SAS discovery, block I/O, Device Path construction, and UEFI
//! Driver Model callbacks live in this `#![no_std]` library crate so every layer can be unit-tested on the host.

#![no_std]

#[cfg(test)]
extern crate std;

pub mod controller;
pub mod device_path;
pub mod disk;
pub mod driver;
pub mod efi;
