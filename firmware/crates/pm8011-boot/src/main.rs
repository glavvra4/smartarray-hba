//! The boot firmware of the PM8011 boards. It is a program for the chip only; on the host it is a stub that says so, so
//! that the workspace can be tested and linted there.

#![cfg_attr(target_arch = "mips", no_std, no_main, feature(asm_experimental_arch))]

#[cfg(target_arch = "mips")]
mod firmware;

#[cfg(not(target_arch = "mips"))]
fn main() {
    eprintln!("pm8011-boot runs on the PM8011: build it with --target mipsel-unknown-none");
}
