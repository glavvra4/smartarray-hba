//! Gives the linker script to the firmware build. The search path is absolute, so cargo may start in any directory.

use std::env::{self, VarError};

fn main() -> Result<(), VarError> {
    let linker = format!("{}/../../linker", env::var("CARGO_MANIFEST_DIR")?);
    let is_payload = env::var_os("CARGO_FEATURE_ILA_PAYLOAD").is_some();
    let (script, memory) = if is_payload { ("link-payload.x", "memory-payload.x") } else { ("link.x", "memory.x") };
    println!("cargo::rerun-if-changed={linker}/{script}");
    println!("cargo::rerun-if-changed={linker}/{memory}");
    // A host build, the one of the tests, links as any program.
    if env::var("CARGO_CFG_TARGET_ARCH")? == "mips" {
        println!("cargo::rustc-link-search={linker}");
        println!("cargo::rustc-link-arg-bins=-T{script}");
        if is_payload {
            // The default page of lld for MIPS is 64 KiB. It becomes the p_align of the only segment, which
            // link-payload.x starts at a multiple of 64 bytes.
            println!("cargo::rustc-link-arg-bins=-zmax-page-size=64");
        }
    }
    Ok(())
}
