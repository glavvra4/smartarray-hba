//! Thin PE32+ UEFI Boot Service Driver entry point delegating to [`pm8011_uefi::driver::efi_main`].

#![cfg_attr(target_os = "uefi", no_std)]
#![cfg_attr(target_os = "uefi", no_main)]

#[cfg(target_os = "uefi")]
use pm8011_uefi::efi::{EfiHandle, EfiStatus, EfiSystemTable};

/// UEFI firmware entry point (`efi_main`).
///
/// # Safety
///
/// `image_handle` and `system_table` must be valid pointers supplied by UEFI firmware on image entry.
#[cfg(target_os = "uefi")]
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub unsafe extern "efiapi" fn efi_main(image_handle: EfiHandle, system_table: *mut EfiSystemTable) -> EfiStatus {
    // SAFETY: Firmware passes valid `image_handle` and `system_table` pointers at image entry.
    unsafe { pm8011_uefi::driver::efi_main(image_handle, system_table) }
}

#[cfg(target_os = "uefi")]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    loop {
        core::hint::spin_loop();
    }
}

#[cfg(not(target_os = "uefi"))]
fn main() {}
