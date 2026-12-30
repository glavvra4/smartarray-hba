//! Gives the linker script to the firmware build. The search path is absolute, so cargo may start in any directory.

use std::env::{self, VarError};

fn main() -> Result<(), VarError> {
    let linker = format!("{}/../../linker", env::var("CARGO_MANIFEST_DIR")?);
    println!("cargo::rerun-if-changed={linker}/link-payload.x");
    println!("cargo::rerun-if-changed={linker}/memory-payload.x");
    // A host build, the one of the tests, links as any program.
    if env::var("CARGO_CFG_TARGET_ARCH")? == "mips" {
        println!("cargo::rustc-link-search={linker}");
        println!("cargo::rustc-link-arg-bins=-Tlink-payload.x");
        // The default page of lld for MIPS is 64 KiB. It becomes the p_align of the only segment, which link-payload.x
        // starts at a multiple of 64 bytes.
        println!("cargo::rustc-link-arg-bins=-zmax-page-size=64");
        // Functions with the same code share one copy. The firmware compares no addresses of functions, so `all`, which
        // folds those whose address is taken too, changes nothing it can see.
        println!("cargo::rustc-link-arg-bins=--icf=all");
    }
    Ok(())
}
