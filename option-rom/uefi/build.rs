//! Build script selecting PE32+ Subsystem 11 (`EFI_BOOT_SERVICE_DRIVER`) for UEFI targets.

fn main() {
    println!("cargo::rerun-if-changed=build.rs");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("uefi") {
        println!("cargo::rustc-link-arg=/subsystem:efi_boot_service_driver");
    }
}
