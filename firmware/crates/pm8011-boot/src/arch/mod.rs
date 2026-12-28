//! What only assembly can do on the MIPS32r2 cores: the entry of a payload, the exception entry, CP0 and the caches.
//!
//! The reset vector is in the binary: a program that the ILA starts must not have one.

pub mod mips;
pub mod payload;
pub mod trap;
