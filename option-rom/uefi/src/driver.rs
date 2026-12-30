//! UEFI Driver Model implementation (`DriverBinding`, `BlockIo`, `ComponentName2`, and `ExitBootServices`).
//!
//! This module contains the thin UEFI FFI boundary connecting `EFI_PCI_IO_PROTOCOL` and `EFI_BOOT_SERVICES` to the
//! platform-independent [`crate::controller`] and [`crate::disk`] layers.

#![allow(unsafe_code)]

use core::ffi::c_void;
use core::mem::size_of;
use core::ptr::{self, null_mut};
use core::sync::atomic::{AtomicPtr, Ordering};

use pm8011_proto::board::{PCI_DEVICE, PCI_VENDOR};
use pm8011_proto::cfg::Capabilities;

use crate::controller::{
    ControllerBus, ControllerError, DEFAULT_BAR0_SIZE, DMA_REGION_PAGES, DMA_REGION_SIZE, MmioReader, Pm8011Controller,
    probe_firmware_readonly,
};
use crate::device_path::{
    MAX_PARENT_DP_BYTES, RemainingPath, append_scsi_node, child_path_len, measure_parent_prefix, parse_remaining_path,
};
use crate::disk::{
    self, DiskError, DiskInfo, MAX_DISKS, SCSI_SENSE_ILLEGAL_REQUEST, SCSI_STATUS_CHECK_CONDITION, ScsiSense,
};
use crate::efi::{
    Boolean, Char16, EFI_ALREADY_STARTED, EFI_BAD_BUFFER_SIZE, EFI_BLOCK_IO_PROTOCOL_GUID,
    EFI_BLOCK_IO_PROTOCOL_REVISION, EFI_BOOT_SERVICES_REVISION_2_00, EFI_COMPONENT_NAME2_PROTOCOL_GUID,
    EFI_DEVICE_ERROR, EFI_DEVICE_PATH_PROTOCOL_GUID, EFI_DRIVER_BINDING_PROTOCOL_GUID,
    EFI_EVENT_GROUP_EXIT_BOOT_SERVICES, EFI_INVALID_PARAMETER, EFI_MEDIA_CHANGED, EFI_NO_MEDIA, EFI_NOT_FOUND,
    EFI_OPEN_PROTOCOL_BY_CHILD_CONTROLLER, EFI_OPEN_PROTOCOL_BY_DRIVER, EFI_OPEN_PROTOCOL_GET_PROTOCOL,
    EFI_OUT_OF_RESOURCES, EFI_PCI_IO_ATTRIBUTE_BUS_MASTER, EFI_PCI_IO_ATTRIBUTE_DUAL_ADDRESS_CYCLE,
    EFI_PCI_IO_ATTRIBUTE_MEMORY, EFI_PCI_IO_PROTOCOL_GUID, EFI_SUCCESS, EFI_TIMEOUT, EFI_UNSUPPORTED,
    EVT_NOTIFY_SIGNAL, EVT_SIGNAL_EXIT_BOOT_SERVICES, EfiAllocateType, EfiBlockIoMedia, EfiBlockIoProtocol,
    EfiBootServices, EfiComponentName2Protocol, EfiDevicePathProtocol, EfiDriverBindingProtocol, EfiEvent, EfiHandle,
    EfiInterfaceType, EfiLba, EfiMemoryType, EfiPciIoProtocol, EfiPciIoProtocolAttributeOperation,
    EfiPciIoProtocolOperation, EfiPciIoProtocolWidth, EfiPhysicalAddress, EfiStatus, EfiSystemTable, FALSE,
    TPL_CALLBACK, TRUE, efi_is_error,
};

const DRIVER_VERSION: u32 = 0x10;
const MAX_CONTROLLERS: usize = 8;
const PCI_CMD_OFFSET: u32 = 0x04;
const PCI_CMD_MEMORY_BIT: u16 = 0x0002;
const ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR: u8 = 0x8a;
const ACPI_QWORD_MIN_PAYLOAD_LEN: usize = 43;
const ACPI_QWORD_DESCRIPTOR_MIN_LEN: usize = 3 + ACPI_QWORD_MIN_PAYLOAD_LEN;

static BOOT_SERVICES: AtomicPtr<EfiBootServices> = AtomicPtr::new(null_mut());
static CONTROLLERS: [AtomicPtr<ControllerContext>; MAX_CONTROLLERS] =
    [const { AtomicPtr::new(null_mut()) }; MAX_CONTROLLERS];

const DRIVER_NAME_UTF16: [Char16; 30] = encode_utf16_const::<30>(b"PM8011 Open-Source HBA Driver");
const CONTROLLER_NAME_UTF16: [Char16; 23] = encode_utf16_const::<23>(b"PM8011 Smart Array HBA");
const SUPPORTED_LANGUAGES: &core::ffi::CStr = c"en";

const fn encode_utf16_const<const N: usize>(ascii: &[u8]) -> [Char16; N] {
    let mut out = [0u16; N];
    let mut i = 0usize;
    while i < ascii.len() && i + 1 < N {
        out[i] = ascii[i] as u16;
        i += 1;
    }
    out
}

/// Formats `"PM8011 SAS/SATA Disk <id>: <Model>"` (or `"PM8011 SAS/SATA Disk <id>"` if `model` is empty)
/// as NUL-terminated UTF-16LE into `out`.
pub fn format_child_name_utf16(target_id: u16, model: &str, out: &mut [Char16; 64]) {
    out.fill(0);
    let mut pos = 0usize;
    let mut push_ascii = |bytes: &[u8]| {
        for &b in bytes {
            if pos + 1 >= out.len() {
                break;
            }
            out[pos] = u16::from(b);
            pos += 1;
        }
    };
    push_ascii(b"PM8011 SAS/SATA Disk ");
    let mut digits = [0u8; 5];
    let mut n = target_id;
    let mut len = 0usize;
    if n == 0 {
        digits[0] = b'0';
        len = 1;
    } else {
        while n > 0 && len < digits.len() {
            digits[len] = b'0' + (n % 10) as u8;
            n /= 10;
            len += 1;
        }
        digits[..len].reverse();
    }
    push_ascii(&digits[..len]);
    if !model.is_empty() {
        push_ascii(b": ");
        push_ascii(model.as_bytes());
    }
}

/// Returns whether a NUL-terminated RFC 4646 language code begins with `"en"` (case-insensitive).
pub fn language_is_english(lang: &[u8]) -> bool {
    if lang.len() < 2 {
        return false;
    }
    let e = lang[0].to_ascii_lowercase();
    let n = lang[1].to_ascii_lowercase();
    e == b'e' && n == b'n' && (lang.len() == 2 || lang[2] == b'-' || lang[2] == b';')
}

struct SyncDriverBinding(core::cell::UnsafeCell<EfiDriverBindingProtocol>);
// SAFETY: UEFI Boot Services are single-threaded; `DRIVER_BINDING` is mutated only once in `efi_main`.
unsafe impl Sync for SyncDriverBinding {}

static DRIVER_BINDING: SyncDriverBinding = SyncDriverBinding(core::cell::UnsafeCell::new(EfiDriverBindingProtocol {
    supported: driver_binding_supported,
    start: driver_binding_start,
    stop: driver_binding_stop,
    version: DRIVER_VERSION,
    image_handle: null_mut(),
    driver_binding_handle: null_mut(),
}));

struct SyncComponentName2(EfiComponentName2Protocol);
// SAFETY: Read-only protocol table with static function pointers and static ASCII language tag.
unsafe impl Sync for SyncComponentName2 {}

static COMPONENT_NAME2: SyncComponentName2 = SyncComponentName2(EfiComponentName2Protocol {
    get_driver_name: component_name2_get_driver_name,
    get_controller_name: component_name2_get_controller_name,
    supported_languages: SUPPORTED_LANGUAGES.as_ptr().cast::<u8>(),
});

/// Read-only BAR0 MMIO adapter backed by `EFI_PCI_IO_PROTOCOL` (used before DMA allocation).
struct UefiMmioReader {
    pci_io: *mut EfiPciIoProtocol,
    bs: *mut EfiBootServices,
    bar0_size: u32,
}

impl UefiMmioReader {
    fn new(pci_io: *mut EfiPciIoProtocol, bs: *mut EfiBootServices) -> Self {
        let bar0_size = query_bar0_size(pci_io, bs).unwrap_or(DEFAULT_BAR0_SIZE);
        Self { pci_io, bs, bar0_size }
    }
}

impl MmioReader for UefiMmioReader {
    fn read_reg32(&mut self, offset: u32) -> Result<u32, ControllerError> {
        let mut value = 0u32;
        let status = unsafe {
            ((*self.pci_io).mem.read)(
                self.pci_io,
                EfiPciIoProtocolWidth::Uint32,
                0,
                u64::from(offset),
                1,
                (&raw mut value).cast::<c_void>(),
            )
        };
        if efi_is_error(status) { Err(ControllerError::MmioFailure) } else { Ok(value) }
    }

    fn bar0_size(&self) -> u32 {
        self.bar0_size
    }

    fn stall_us(&mut self, us: u64) {
        let _ = unsafe { ((*self.bs).stall)(us as usize) };
    }
}

/// Full BAR0 MMIO + common-buffer DMA adapter backed by `EFI_PCI_IO_PROTOCOL`.
struct UefiPciBus {
    pci_io: *mut EfiPciIoProtocol,
    bs: *mut EfiBootServices,
    bar0_size: u32,
    dma_host: *mut u8,
    dma_phys: u64,
    dma_len: usize,
}

impl MmioReader for UefiPciBus {
    fn read_reg32(&mut self, offset: u32) -> Result<u32, ControllerError> {
        let mut value = 0u32;
        let status = unsafe {
            ((*self.pci_io).mem.read)(
                self.pci_io,
                EfiPciIoProtocolWidth::Uint32,
                0,
                u64::from(offset),
                1,
                (&raw mut value).cast::<c_void>(),
            )
        };
        if efi_is_error(status) { Err(ControllerError::MmioFailure) } else { Ok(value) }
    }

    fn bar0_size(&self) -> u32 {
        self.bar0_size
    }

    fn stall_us(&mut self, us: u64) {
        let _ = unsafe { ((*self.bs).stall)(us as usize) };
    }
}

impl ControllerBus for UefiPciBus {
    fn write_reg32(&mut self, offset: u32, value: u32) -> Result<(), ControllerError> {
        let mut val = value;
        let status = unsafe {
            ((*self.pci_io).mem.write)(
                self.pci_io,
                EfiPciIoProtocolWidth::Uint32,
                0,
                u64::from(offset),
                1,
                (&raw mut val).cast::<c_void>(),
            )
        };
        if efi_is_error(status) { Err(ControllerError::MmioFailure) } else { Ok(()) }
    }

    fn dma_base_phys(&self) -> u64 {
        self.dma_phys
    }

    fn dma_slice(&self) -> &[u8] {
        unsafe { core::slice::from_raw_parts(self.dma_host, self.dma_len) }
    }

    fn dma_slice_mut(&mut self) -> &mut [u8] {
        unsafe { core::slice::from_raw_parts_mut(self.dma_host, self.dma_len) }
    }
}

#[repr(C)]
struct ChildBlockDevice {
    // Must stay at offset 0 so `EFI_BLOCK_IO_PROTOCOL` callbacks cast `this` directly to `*mut ChildBlockDevice`.
    block_io: EfiBlockIoProtocol,
    media: EfiBlockIoMedia,
    handle: EfiHandle,
    device_path: *mut EfiDevicePathProtocol,
    controller_ctx: *mut ControllerContext,
    disk: DiskInfo,
    /// The disk was not found after a restart of the controller, so the handle in `disk` may name another one. Final:
    /// a disk that comes back gets a new child from the next `Start()`.
    offline: bool,
    name_utf16: [Char16; 64],
}

struct ControllerContext {
    controller_handle: EfiHandle,
    pci_io: *mut EfiPciIoProtocol,
    original_pci_attributes: u64,
    dma_host: *mut c_void,
    dma_mapping: *mut c_void,
    exit_bs_event: EfiEvent,
    exited_boot_services: bool,
    controller: Pm8011Controller<UefiPciBus>,
    children: [Option<*mut ChildBlockDevice>; MAX_DISKS],
}

/// UEFI entry point: installs `EFI_DRIVER_BINDING_PROTOCOL` and `EFI_COMPONENT_NAME2_PROTOCOL` on `image_handle`.
///
/// # Safety
///
/// `image_handle` and `system_table` must be valid UEFI firmware pointers passed to the image entry point.
pub unsafe extern "efiapi" fn efi_main(image_handle: EfiHandle, system_table: *mut EfiSystemTable) -> EfiStatus {
    if image_handle.is_null() || system_table.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let bs = unsafe { (*system_table).boot_services };
    if bs.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    BOOT_SERVICES.store(bs, Ordering::SeqCst);

    let binding_ptr = DRIVER_BINDING.0.get();
    unsafe {
        (*binding_ptr).image_handle = image_handle;
        (*binding_ptr).driver_binding_handle = image_handle;
    }

    let mut handle = image_handle;
    let status = unsafe {
        ((*bs).install_protocol_interface)(
            &raw mut handle,
            &EFI_DRIVER_BINDING_PROTOCOL_GUID,
            EfiInterfaceType::NativeInterface,
            binding_ptr.cast::<c_void>(),
        )
    };
    if efi_is_error(status) {
        return status;
    }

    let status = unsafe {
        ((*bs).install_protocol_interface)(
            &raw mut handle,
            &EFI_COMPONENT_NAME2_PROTOCOL_GUID,
            EfiInterfaceType::NativeInterface,
            (&raw const COMPONENT_NAME2.0).cast_mut().cast::<c_void>(),
        )
    };
    if efi_is_error(status) {
        let _ = unsafe {
            ((*bs).uninstall_protocol_interface)(
                image_handle,
                &EFI_DRIVER_BINDING_PROTOCOL_GUID,
                binding_ptr.cast::<c_void>(),
            )
        };
        return status;
    }

    EFI_SUCCESS
}

extern "efiapi" fn driver_binding_supported(
    this: *mut EfiDriverBindingProtocol,
    controller_handle: EfiHandle,
    remaining_device_path: *mut EfiDevicePathProtocol,
) -> EfiStatus {
    let bs = BOOT_SERVICES.load(Ordering::SeqCst);
    if bs.is_null() || this.is_null() || controller_handle.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    if unsafe { parse_remaining_path(remaining_device_path) }.is_none() {
        return EFI_UNSUPPORTED;
    }
    let binding_handle = unsafe { (*this).driver_binding_handle };

    let mut pci_io_raw: *mut c_void = null_mut();
    let status = unsafe {
        ((*bs).open_protocol)(
            controller_handle,
            &EFI_PCI_IO_PROTOCOL_GUID,
            &raw mut pci_io_raw,
            binding_handle,
            controller_handle,
            EFI_OPEN_PROTOCOL_BY_DRIVER,
        )
    };
    if status == EFI_ALREADY_STARTED {
        return if find_controller_by_handle(controller_handle).is_some() { EFI_SUCCESS } else { EFI_ALREADY_STARTED };
    }
    if efi_is_error(status) {
        return status;
    }

    let pci_io = pci_io_raw.cast::<EfiPciIoProtocol>();
    let result = check_pci_device_supported(pci_io, bs);

    let _ = unsafe {
        ((*bs).close_protocol)(controller_handle, &EFI_PCI_IO_PROTOCOL_GUID, binding_handle, controller_handle)
    };
    result
}

fn check_pci_device_supported(pci_io: *mut EfiPciIoProtocol, bs: *mut EfiBootServices) -> EfiStatus {
    let Some((vendor, device)) = read_pci_vid_did(pci_io) else {
        return EFI_UNSUPPORTED;
    };
    if vendor != PCI_VENDOR || device != PCI_DEVICE {
        return EFI_UNSUPPORTED;
    }

    // Only touch BAR0 during Supported() if memory space decode is already enabled; otherwise defer the read-only
    // signature probe to Start() where enabling MEMORY decode is permitted by the UEFI Driver Model.
    if let Some(cmd) = read_pci_u16(pci_io, PCI_CMD_OFFSET)
        && (cmd & PCI_CMD_MEMORY_BIT) != 0
    {
        let mut reader = UefiMmioReader::new(pci_io, bs);
        match probe_firmware_readonly(&mut reader, 0) {
            Ok(_) | Err(ControllerError::Timeout) => return EFI_SUCCESS,
            Err(_) => return EFI_UNSUPPORTED,
        }
    }

    EFI_SUCCESS
}

extern "efiapi" fn driver_binding_start(
    this: *mut EfiDriverBindingProtocol,
    controller_handle: EfiHandle,
    remaining_device_path: *mut EfiDevicePathProtocol,
) -> EfiStatus {
    let bs = BOOT_SERVICES.load(Ordering::SeqCst);
    if bs.is_null() || this.is_null() || controller_handle.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let Some(remaining) = (unsafe { parse_remaining_path(remaining_device_path) }) else {
        return EFI_UNSUPPORTED;
    };
    let binding_handle = unsafe { (*this).driver_binding_handle };

    // Handle reconnect / incremental Start() on an already-started controller cleanly per UEFI Driver Model.
    if let Some(ctx_ptr) = find_controller_by_handle(controller_handle) {
        return start_existing_controller(bs, binding_handle, ctx_ptr, remaining);
    }

    let mut pci_io_raw: *mut c_void = null_mut();
    let status = unsafe {
        ((*bs).open_protocol)(
            controller_handle,
            &EFI_PCI_IO_PROTOCOL_GUID,
            &raw mut pci_io_raw,
            binding_handle,
            controller_handle,
            EFI_OPEN_PROTOCOL_BY_DRIVER,
        )
    };
    if efi_is_error(status) {
        return status;
    }
    let pci_io = pci_io_raw.cast::<EfiPciIoProtocol>();

    let close_pci = || unsafe {
        let _ = ((*bs).close_protocol)(controller_handle, &EFI_PCI_IO_PROTOCOL_GUID, binding_handle, controller_handle);
    };

    let Some((vendor, device)) = read_pci_vid_did(pci_io) else {
        close_pci();
        return EFI_UNSUPPORTED;
    };
    if vendor != PCI_VENDOR || device != PCI_DEVICE {
        close_pci();
        return EFI_UNSUPPORTED;
    }

    let mut original_attrs = 0u64;
    let mut supported_attrs = 0u64;
    if efi_is_error(unsafe {
        ((*pci_io).attributes)(pci_io, EfiPciIoProtocolAttributeOperation::Get, 0, &raw mut original_attrs)
    }) || efi_is_error(unsafe {
        ((*pci_io).attributes)(pci_io, EfiPciIoProtocolAttributeOperation::Supported, 0, &raw mut supported_attrs)
    }) {
        close_pci();
        return EFI_DEVICE_ERROR;
    }

    let restore_attrs = |orig: u64| unsafe {
        let _ = ((*pci_io).attributes)(pci_io, EfiPciIoProtocolAttributeOperation::Set, orig, null_mut());
    };

    // Enable memory decode ONLY before verifying open-source PM8011-HBA signature so stock firmware is never touched.
    let mem_attr = EFI_PCI_IO_ATTRIBUTE_MEMORY & supported_attrs;
    if mem_attr != 0
        && efi_is_error(unsafe {
            ((*pci_io).attributes)(pci_io, EfiPciIoProtocolAttributeOperation::Enable, mem_attr, null_mut())
        })
    {
        close_pci();
        return EFI_DEVICE_ERROR;
    }

    let mut reader = UefiMmioReader::new(pci_io, bs);
    let Ok(probed) = probe_firmware_readonly(&mut reader, crate::controller::BOOT_WAIT_MS) else {
        restore_attrs(original_attrs);
        close_pci();
        return EFI_UNSUPPORTED;
    };
    let bar0_size = reader.bar0_size();

    // Firmware signature confirmed: enable PCI Bus Master.
    let bm_attr = EFI_PCI_IO_ATTRIBUTE_BUS_MASTER & supported_attrs;
    if bm_attr != 0
        && efi_is_error(unsafe {
            ((*pci_io).attributes)(pci_io, EfiPciIoProtocolAttributeOperation::Enable, bm_attr, null_mut())
        })
    {
        restore_attrs(original_attrs);
        close_pci();
        return EFI_DEVICE_ERROR;
    }
    let dac_attr = EFI_PCI_IO_ATTRIBUTE_DUAL_ADDRESS_CYCLE & supported_attrs;
    let caps = Capabilities::from_raw(probed.cfg.capabilities);
    let buffer = match allocate_dma(pci_io, dac_attr, caps) {
        Ok(buffer) => buffer,
        Err(status) => {
            restore_attrs(original_attrs);
            close_pci();
            return status;
        }
    };
    let DmaBuffer { host: dma_host, mapping: dma_mapping, phys: dma_phys } = buffer;

    let bus = UefiPciBus { pci_io, bs, bar0_size, dma_host: dma_host.cast::<u8>(), dma_phys, dma_len: DMA_REGION_SIZE };

    let Ok(mut controller) = Pm8011Controller::init_probed(bus, probed) else {
        release_dma(pci_io, dma_mapping, dma_host, original_attrs);
        close_pci();
        return EFI_DEVICE_ERROR;
    };

    let disks = match remaining {
        RemainingPath::End => disk::DiskList::new(),
        // On scan failure treat as 0 disks so Start() cleanly resets the controller and returns EFI_NOT_FOUND.
        RemainingPath::All | RemainingPath::Scsi { .. } => disk::scan_disks(&mut controller).unwrap_or_default(),
    };

    // Do not hold the controller open when no matching disks are present (unless caller asked for controller-only End).
    let has_matching_disk = match remaining {
        RemainingPath::End => true,
        RemainingPath::All => !disks.is_empty(),
        RemainingPath::Scsi { pun } => usize::from(pun) < disks.len(),
    };
    if !has_matching_disk {
        let _ = controller.soft_reset();
        release_dma(pci_io, dma_mapping, dma_host, original_attrs);
        close_pci();
        return EFI_NOT_FOUND;
    }

    let Some(ctx_ptr) = alloc_pool_typed::<ControllerContext>(bs) else {
        let _ = controller.soft_reset();
        release_dma(pci_io, dma_mapping, dma_host, original_attrs);
        close_pci();
        return EFI_OUT_OF_RESOURCES;
    };

    unsafe {
        ctx_ptr.write(ControllerContext {
            controller_handle,
            pci_io,
            original_pci_attributes: original_attrs,
            dma_host,
            dma_mapping,
            exit_bs_event: null_mut(),
            exited_boot_services: false,
            controller,
            children: [None; MAX_DISKS],
        });
    }

    let mut event: EfiEvent = null_mut();
    let evt_status = register_exit_boot_services_event(bs, ctx_ptr.cast::<c_void>(), &raw mut event);
    if efi_is_error(evt_status) {
        unsafe {
            let mut ctx = ctx_ptr.read();
            let _ = ctx.controller.soft_reset();
            let _ = ((*bs).free_pool)(ctx_ptr.cast::<c_void>());
        }
        release_dma(pci_io, dma_mapping, dma_host, original_attrs);
        close_pci();
        return evt_status;
    }
    unsafe {
        (*ctx_ptr).exit_bs_event = event;
    }

    if !register_controller(ctx_ptr) {
        unsafe {
            let _ = ((*bs).close_event)(event);
            let mut ctx = ctx_ptr.read();
            let _ = ctx.controller.soft_reset();
            let _ = ((*bs).free_pool)(ctx_ptr.cast::<c_void>());
        }
        release_dma(pci_io, dma_mapping, dma_host, original_attrs);
        close_pci();
        return EFI_OUT_OF_RESOURCES;
    }

    if remaining == RemainingPath::End {
        return EFI_SUCCESS;
    }

    let parent_dp = open_parent_device_path(bs, binding_handle, controller_handle);
    attach_matching_children(bs, binding_handle, ctx_ptr, parent_dp, &disks, remaining);
    EFI_SUCCESS
}

/// The common DMA buffer: its host address, its mapping, and its address for the controller.
struct DmaBuffer {
    host: *mut c_void,
    mapping: *mut c_void,
    phys: EfiPhysicalAddress,
}

/// Allocates and maps the common DMA buffer, below 4 GiB when the platform can do that.
///
/// With Dual Address Cycle (DAC) disabled the buffer never aliases the AXI windows of the PM8011 at 1 TiB..1.75 TiB. A
/// platform without free memory or an IOMMU window below 4 GiB gets a second try with DAC when the firmware has
/// [`Capabilities::DMA_64BIT`]; [`Pm8011Controller::init_probed`] then refuses a buffer that ends above 40 bits.
fn allocate_dma(pci_io: *mut EfiPciIoProtocol, dac_attr: u64, caps: Capabilities) -> Result<DmaBuffer, EfiStatus> {
    let set_dac = |operation| {
        dac_attr == 0 || !efi_is_error(unsafe { ((*pci_io).attributes)(pci_io, operation, dac_attr, null_mut()) })
    };
    let below_4gib = if set_dac(EfiPciIoProtocolAttributeOperation::Disable) {
        try_allocate_dma(pci_io)
    } else {
        Err(EFI_DEVICE_ERROR)
    };
    if below_4gib.is_err()
        && dac_attr != 0
        && caps.contains(Capabilities::DMA_64BIT)
        && set_dac(EfiPciIoProtocolAttributeOperation::Enable)
    {
        return try_allocate_dma(pci_io);
    }
    below_4gib
}

/// Allocates and maps the buffer with the current PCI attributes; a failure leaves nothing allocated.
fn try_allocate_dma(pci_io: *mut EfiPciIoProtocol) -> Result<DmaBuffer, EfiStatus> {
    let mut host: *mut c_void = null_mut();
    let status = unsafe {
        ((*pci_io).allocate_buffer)(
            pci_io,
            EfiAllocateType::AllocateAnyPages,
            EfiMemoryType::BootServicesData,
            DMA_REGION_PAGES,
            &raw mut host,
            0,
        )
    };
    if efi_is_error(status) || host.is_null() {
        return Err(EFI_OUT_OF_RESOURCES);
    }

    let mut mapped_bytes = DMA_REGION_SIZE;
    let mut phys: EfiPhysicalAddress = 0;
    let mut mapping: *mut c_void = null_mut();
    let map_status = unsafe {
        ((*pci_io).map)(
            pci_io,
            EfiPciIoProtocolOperation::BusMasterCommonBuffer,
            host,
            &raw mut mapped_bytes,
            &raw mut phys,
            &raw mut mapping,
        )
    };
    if efi_is_error(map_status) || mapped_bytes < DMA_REGION_SIZE {
        // The controller has never got this address, so bus mastering may stay on.
        free_dma(pci_io, mapping, host);
        return Err(EFI_DEVICE_ERROR);
    }
    Ok(DmaBuffer { host, mapping, phys })
}

/// Unmaps and frees the common DMA buffer. The controller must not be able to write to it any more.
fn free_dma(pci_io: *mut EfiPciIoProtocol, dma_mapping: *mut c_void, dma_host: *mut c_void) {
    // A failure here leaves nothing to undo, and the caller reports the error that has led to the release.
    if !dma_mapping.is_null() {
        let _ = unsafe { ((*pci_io).unmap)(pci_io, dma_mapping) };
    }
    if !dma_host.is_null() {
        let _ = unsafe { ((*pci_io).free_buffer)(pci_io, DMA_REGION_PAGES, dma_host) };
    }
}

/// Turns off bus mastering, so that no DMA of the controller reaches memory that is about to change its owner.
fn disable_bus_master(pci_io: *mut EfiPciIoProtocol) {
    // Best effort: when the write to the PCI command register fails, nothing else is left to stop the controller.
    let _ = unsafe {
        ((*pci_io).attributes)(
            pci_io,
            EfiPciIoProtocolAttributeOperation::Disable,
            EFI_PCI_IO_ATTRIBUTE_BUS_MASTER,
            null_mut(),
        )
    };
}

/// Frees the common DMA buffer and restores the PCI attributes, except for bus mastering, which stays off.
///
/// The protocol allows the host to free the memory only after a confirmed `DB_SOFT_RESET` or with bus mastering off. A
/// hung firmware never confirms the reset, and bus mastering turned on again would let it write to the freed pages.
fn release_dma(pci_io: *mut EfiPciIoProtocol, dma_mapping: *mut c_void, dma_host: *mut c_void, original_attrs: u64) {
    disable_bus_master(pci_io);
    free_dma(pci_io, dma_mapping, dma_host);
    let attrs = original_attrs & !EFI_PCI_IO_ATTRIBUTE_BUS_MASTER;
    let _ = unsafe { ((*pci_io).attributes)(pci_io, EfiPciIoProtocolAttributeOperation::Set, attrs, null_mut()) };
}

fn register_exit_boot_services_event(
    bs: *mut EfiBootServices,
    ctx_ptr: *mut c_void,
    event_out: *mut EfiEvent,
) -> EfiStatus {
    // UEFI 2.0+ provides CreateEventEx with EFI_EVENT_GROUP_EXIT_BOOT_SERVICES; fall back to legacy CreateEvent on 1.x.
    if unsafe { (*bs).hdr.revision } >= EFI_BOOT_SERVICES_REVISION_2_00 {
        unsafe {
            ((*bs).create_event_ex)(
                EVT_NOTIFY_SIGNAL,
                TPL_CALLBACK,
                Some(exit_boot_services_callback),
                ctx_ptr.cast_const(),
                &EFI_EVENT_GROUP_EXIT_BOOT_SERVICES,
                event_out,
            )
        }
    } else {
        unsafe {
            ((*bs).create_event)(
                EVT_SIGNAL_EXIT_BOOT_SERVICES,
                TPL_CALLBACK,
                Some(exit_boot_services_callback),
                ctx_ptr,
                event_out,
            )
        }
    }
}

fn open_parent_device_path(
    bs: *mut EfiBootServices,
    binding_handle: EfiHandle,
    controller_handle: EfiHandle,
) -> *mut EfiDevicePathProtocol {
    let mut parent_dp_raw: *mut c_void = null_mut();
    let dp_status = unsafe {
        ((*bs).open_protocol)(
            controller_handle,
            &EFI_DEVICE_PATH_PROTOCOL_GUID,
            &raw mut parent_dp_raw,
            binding_handle,
            controller_handle,
            EFI_OPEN_PROTOCOL_GET_PROTOCOL,
        )
    };
    if efi_is_error(dp_status) { null_mut() } else { parent_dp_raw.cast::<EfiDevicePathProtocol>() }
}

/// Returns whether `a` and `b` are the same disk at the same place of the topology.
fn same_disk_identity(a: &DiskInfo, b: &DiskInfo) -> bool {
    a.port_id == b.port_id
        && a.phy_id == b.phy_id
        && a.behind_expander == b.behind_expander
        && a.itct_handle == b.itct_handle
}

/// An offline child does not count: the firmware may have given its handle to another disk.
fn has_child_for_disk(ctx_ptr: *mut ControllerContext, disk: &DiskInfo) -> bool {
    (0..MAX_DISKS)
        .filter_map(|slot| unsafe { (*ctx_ptr).children[slot] })
        .any(|child_ptr| unsafe { !(*child_ptr).offline && same_disk_identity(&(*child_ptr).disk, disk) })
}

/// Creates a child for every disk of `disks` that has none yet and that `remaining` asks for.
///
/// The PUN of a child is its slot in [`ControllerContext::children`], not the position of its disk in `disks`: a
/// repeated `Start()` may see another set of disks, and the device paths of existing children must not change.
fn attach_matching_children(
    bs: *mut EfiBootServices,
    binding_handle: EfiHandle,
    ctx_ptr: *mut ControllerContext,
    parent_dp: *const EfiDevicePathProtocol,
    disks: &disk::DiskList,
    remaining: RemainingPath,
) -> usize {
    let mut taken: [bool; MAX_DISKS] = core::array::from_fn(|slot| unsafe { (*ctx_ptr).children[slot] }.is_some());
    let mut created = 0usize;
    for disk_info in disks.iter() {
        if has_child_for_disk(ctx_ptr, disk_info) {
            continue;
        }
        let Some(slot) = taken.iter().position(|&used| !used) else {
            break;
        };
        // A slot counts as taken even when its disk is not attached here, so that a disk gets the same PUN whether
        // `Start()` asks for all disks or for this one alone.
        taken[slot] = true;
        let pun = slot as u16;
        if let RemainingPath::Scsi { pun: wanted } = remaining
            && pun != wanted
        {
            continue;
        }
        if let Some(child_ptr) =
            create_child_block_device(bs, binding_handle, ctx_ptr, parent_dp, pun, disk_info.clone())
        {
            unsafe {
                (*ctx_ptr).children[slot] = Some(child_ptr);
            }
            created += 1;
        }
    }
    created
}

fn start_existing_controller(
    bs: *mut EfiBootServices,
    binding_handle: EfiHandle,
    ctx_ptr: *mut ControllerContext,
    remaining: RemainingPath,
) -> EfiStatus {
    match remaining {
        RemainingPath::End => EFI_SUCCESS,
        RemainingPath::Scsi { pun } => {
            if usize::from(pun) < MAX_DISKS && unsafe { (*ctx_ptr).children[usize::from(pun)] }.is_some() {
                return EFI_SUCCESS;
            }
            let disks = match disk::scan_disks(unsafe { &mut (*ctx_ptr).controller }) {
                Ok(list) => list,
                Err(_) => return EFI_DEVICE_ERROR,
            };
            let controller_handle = unsafe { (*ctx_ptr).controller_handle };
            let parent_dp = open_parent_device_path(bs, binding_handle, controller_handle);
            let created = attach_matching_children(bs, binding_handle, ctx_ptr, parent_dp, &disks, remaining);
            if created > 0 { EFI_SUCCESS } else { EFI_NOT_FOUND }
        }
        RemainingPath::All => {
            let disks = match disk::scan_disks(unsafe { &mut (*ctx_ptr).controller }) {
                Ok(list) => list,
                Err(_) => return EFI_DEVICE_ERROR,
            };
            let controller_handle = unsafe { (*ctx_ptr).controller_handle };
            let parent_dp = open_parent_device_path(bs, binding_handle, controller_handle);
            let _ = attach_matching_children(bs, binding_handle, ctx_ptr, parent_dp, &disks, remaining);
            EFI_SUCCESS
        }
    }
}

fn create_child_block_device(
    bs: *mut EfiBootServices,
    binding_handle: EfiHandle,
    ctx_ptr: *mut ControllerContext,
    parent_dp: *const EfiDevicePathProtocol,
    pun: u16,
    disk_info: DiskInfo,
) -> Option<*mut ChildBlockDevice> {
    let parent_prefix_len = unsafe { measure_parent_prefix(parent_dp, MAX_PARENT_DP_BYTES) }.unwrap_or(0);
    let dp_bytes = child_path_len(parent_prefix_len)?;
    let dp_buf = alloc_pool_bytes(bs, dp_bytes)?;
    let parent_slice = if parent_prefix_len > 0 && !parent_dp.is_null() {
        unsafe { core::slice::from_raw_parts(parent_dp.cast::<u8>(), parent_prefix_len) }
    } else {
        &[]
    };
    let out_slice = unsafe { core::slice::from_raw_parts_mut(dp_buf, dp_bytes) };
    if append_scsi_node(parent_slice, pun, 0, out_slice).is_none() {
        let _ = unsafe { ((*bs).free_pool)(dp_buf.cast::<c_void>()) };
        return None;
    }

    let Some(child_ptr) = alloc_pool_typed::<ChildBlockDevice>(bs) else {
        let _ = unsafe { ((*bs).free_pool)(dp_buf.cast::<c_void>()) };
        return None;
    };

    let mut name_utf16 = [0u16; 64];
    format_child_name_utf16(pun, disk_info.model_str(), &mut name_utf16);

    let media = EfiBlockIoMedia {
        media_id: 1,
        removable_media: FALSE,
        media_present: TRUE,
        logical_partition: FALSE,
        read_only: FALSE,
        write_caching: TRUE,
        block_size: disk_info.block_size,
        io_align: 0,
        last_block: disk_info.last_block(),
    };

    unsafe {
        child_ptr.write(ChildBlockDevice {
            block_io: EfiBlockIoProtocol {
                revision: EFI_BLOCK_IO_PROTOCOL_REVISION,
                media: null_mut(),
                reset: block_io_reset,
                read_blocks: block_io_read_blocks,
                write_blocks: block_io_write_blocks,
                flush_blocks: block_io_flush_blocks,
            },
            media,
            handle: null_mut(),
            device_path: dp_buf.cast::<EfiDevicePathProtocol>(),
            controller_ctx: ctx_ptr,
            disk: disk_info,
            offline: false,
            name_utf16,
        });
        (*child_ptr).block_io.media = &raw mut (*child_ptr).media;
    }

    let mut child_handle: EfiHandle = null_mut();
    let status = unsafe {
        ((*bs).install_protocol_interface)(
            &raw mut child_handle,
            &EFI_DEVICE_PATH_PROTOCOL_GUID,
            EfiInterfaceType::NativeInterface,
            dp_buf.cast::<c_void>(),
        )
    };
    if efi_is_error(status) {
        unsafe {
            let _ = ((*bs).free_pool)(dp_buf.cast::<c_void>());
            let _ = ((*bs).free_pool)(child_ptr.cast::<c_void>());
        }
        return None;
    }

    let status = unsafe {
        ((*bs).install_protocol_interface)(
            &raw mut child_handle,
            &EFI_BLOCK_IO_PROTOCOL_GUID,
            EfiInterfaceType::NativeInterface,
            (&raw mut (*child_ptr).block_io).cast::<c_void>(),
        )
    };
    if efi_is_error(status) {
        unsafe {
            let _ = ((*bs).uninstall_protocol_interface)(
                child_handle,
                &EFI_DEVICE_PATH_PROTOCOL_GUID,
                dp_buf.cast::<c_void>(),
            );
            let _ = ((*bs).free_pool)(dp_buf.cast::<c_void>());
            let _ = ((*bs).free_pool)(child_ptr.cast::<c_void>());
        }
        return None;
    }

    // Link child handle to parent PciIo protocol per UEFI Driver Model.
    let controller_handle = unsafe { (*ctx_ptr).controller_handle };
    let mut ignored_pci: *mut c_void = null_mut();
    let open_status = unsafe {
        ((*bs).open_protocol)(
            controller_handle,
            &EFI_PCI_IO_PROTOCOL_GUID,
            &raw mut ignored_pci,
            binding_handle,
            child_handle,
            EFI_OPEN_PROTOCOL_BY_CHILD_CONTROLLER,
        )
    };
    if efi_is_error(open_status) {
        unsafe {
            let _ = ((*bs).uninstall_protocol_interface)(
                child_handle,
                &EFI_BLOCK_IO_PROTOCOL_GUID,
                (&raw mut (*child_ptr).block_io).cast::<c_void>(),
            );
            let _ = ((*bs).uninstall_protocol_interface)(
                child_handle,
                &EFI_DEVICE_PATH_PROTOCOL_GUID,
                dp_buf.cast::<c_void>(),
            );
            let _ = ((*bs).free_pool)(dp_buf.cast::<c_void>());
            let _ = ((*bs).free_pool)(child_ptr.cast::<c_void>());
        }
        return None;
    }

    unsafe {
        (*child_ptr).handle = child_handle;
    }
    Some(child_ptr)
}

extern "efiapi" fn driver_binding_stop(
    this: *mut EfiDriverBindingProtocol,
    controller_handle: EfiHandle,
    number_of_children: usize,
    child_handle_buffer: *mut EfiHandle,
) -> EfiStatus {
    let bs = BOOT_SERVICES.load(Ordering::SeqCst);
    if bs.is_null() || this.is_null() || controller_handle.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let binding_handle = unsafe { (*this).driver_binding_handle };
    let Some(ctx_ptr) = find_controller_by_handle(controller_handle) else {
        return EFI_SUCCESS;
    };

    if number_of_children > 0 {
        if child_handle_buffer.is_null() {
            return EFI_INVALID_PARAMETER;
        }
        let targets = unsafe { core::slice::from_raw_parts(child_handle_buffer, number_of_children) };
        let mut all_ok = true;
        for &child_handle in targets {
            if !teardown_child_by_handle(bs, binding_handle, ctx_ptr, child_handle) {
                all_ok = false;
            }
        }
        return if all_ok { EFI_SUCCESS } else { EFI_DEVICE_ERROR };
    }

    // Stop any remaining child handles before tearing down the controller itself.
    for slot_idx in 0..MAX_DISKS {
        let child_opt = unsafe { (*ctx_ptr).children[slot_idx] };
        if let Some(child_ptr) = child_opt {
            let handle = unsafe { (*child_ptr).handle };
            if !teardown_child_by_handle(bs, binding_handle, ctx_ptr, handle) {
                return EFI_DEVICE_ERROR;
            }
        }
    }

    unregister_controller(ctx_ptr);

    let mut ctx = unsafe { ctx_ptr.read() };
    if !ctx.exit_bs_event.is_null() {
        let _ = unsafe { ((*bs).close_event)(ctx.exit_bs_event) };
    }
    if !ctx.exited_boot_services {
        let _ = ctx.controller.soft_reset();
    }
    release_dma(ctx.pci_io, ctx.dma_mapping, ctx.dma_host, ctx.original_pci_attributes);
    let _ = unsafe {
        ((*bs).close_protocol)(controller_handle, &EFI_PCI_IO_PROTOCOL_GUID, binding_handle, controller_handle)
    };
    let _ = unsafe { ((*bs).free_pool)(ctx_ptr.cast::<c_void>()) };

    EFI_SUCCESS
}

fn teardown_child_ptr(
    bs: *mut EfiBootServices,
    binding_handle: EfiHandle,
    ctx_ptr: *mut ControllerContext,
    child_ptr: *mut ChildBlockDevice,
    child_handle: EfiHandle,
) -> bool {
    let controller_handle = unsafe { (*ctx_ptr).controller_handle };
    let block_io_ptr = unsafe { (&raw mut (*child_ptr).block_io).cast::<c_void>() };
    let dp_ptr = unsafe { (*child_ptr).device_path };

    // Uninstall child protocols BEFORE closing the BY_CHILD_CONTROLLER parent reference; re-install on partial failure.
    let block_status =
        unsafe { ((*bs).uninstall_protocol_interface)(child_handle, &EFI_BLOCK_IO_PROTOCOL_GUID, block_io_ptr) };
    if efi_is_error(block_status) {
        return false;
    }

    let dp_status = unsafe {
        ((*bs).uninstall_protocol_interface)(child_handle, &EFI_DEVICE_PATH_PROTOCOL_GUID, dp_ptr.cast::<c_void>())
    };
    if efi_is_error(dp_status) {
        let mut handle = child_handle;
        let _ = unsafe {
            ((*bs).install_protocol_interface)(
                &raw mut handle,
                &EFI_BLOCK_IO_PROTOCOL_GUID,
                EfiInterfaceType::NativeInterface,
                block_io_ptr,
            )
        };
        return false;
    }

    let _ =
        unsafe { ((*bs).close_protocol)(controller_handle, &EFI_PCI_IO_PROTOCOL_GUID, binding_handle, child_handle) };
    unsafe {
        let _ = ((*bs).free_pool)(dp_ptr.cast::<c_void>());
        let _ = ((*bs).free_pool)(child_ptr.cast::<c_void>());
    }
    true
}

fn teardown_child_by_handle(
    bs: *mut EfiBootServices,
    binding_handle: EfiHandle,
    ctx_ptr: *mut ControllerContext,
    child_handle: EfiHandle,
) -> bool {
    for slot_idx in 0..MAX_DISKS {
        let Some(child_ptr) = (unsafe { (*ctx_ptr).children[slot_idx] }) else {
            continue;
        };
        if unsafe { (*child_ptr).handle } != child_handle {
            continue;
        }
        if !teardown_child_ptr(bs, binding_handle, ctx_ptr, child_ptr, child_handle) {
            return false;
        }
        unsafe {
            (*ctx_ptr).children[slot_idx] = None;
        }
        return true;
    }
    false
}

extern "efiapi" fn exit_boot_services_callback(_event: EfiEvent, context: *mut c_void) {
    if context.is_null() {
        return;
    }
    let ctx = unsafe { &mut *context.cast::<ControllerContext>() };
    if !ctx.exited_boot_services {
        // Quiesce controller DMA before handing control to the OS kernel; never call BootServices here.
        if ctx.controller.soft_reset_nosleep().is_err() {
            // The OS takes over the pages of the rings, and the firmware has not confirmed that it leaves them alone.
            disable_bus_master(ctx.pci_io);
        }
        ctx.exited_boot_services = true;
    }
}

extern "efiapi" fn block_io_reset(this: *mut EfiBlockIoProtocol, _extended_verification: Boolean) -> EfiStatus {
    if this.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let child_ptr = this.cast::<ChildBlockDevice>();
    if !child_is_usable(child_ptr) {
        return EFI_DEVICE_ERROR;
    }
    let ctx = unsafe { &mut *(*child_ptr).controller_ctx };
    if ctx.controller.is_faulted() {
        // The recovery changes the children, this one included, so no reference to it may be alive here.
        return match recover_controller(ctx) {
            Ok(()) if child_is_usable(child_ptr) => EFI_SUCCESS,
            Ok(()) | Err(_) => EFI_DEVICE_ERROR,
        };
    }
    map_flush_result(disk::flush(&mut ctx.controller, unsafe { &(*child_ptr).disk }))
}

/// Returns whether the child may send commands: its disk is known, and the OS has not taken over the DMA buffer.
fn child_is_usable(child_ptr: *const ChildBlockDevice) -> bool {
    unsafe { !(*child_ptr).offline && !(*(*child_ptr).controller_ctx).exited_boot_services }
}

/// Restarts a faulted controller, scans the disks again, and gives every child the new handle of its disk.
///
/// A child whose disk is not found for certain goes offline. When the scan itself fails, nothing is known about the
/// disks: the controller stays faulted, which keeps the old handles from being used, and the next reset tries again.
fn recover_controller(ctx: &mut ControllerContext) -> Result<(), DiskError> {
    ctx.controller.recover_faulted()?;
    let scanned = disk::scan_disks(&mut ctx.controller);
    if ctx.controller.is_faulted() {
        return Err(DiskError::Controller(ControllerError::Faulted));
    }
    let disks = scanned.inspect_err(|_| ctx.controller.mark_faulted())?;

    for child_ptr in ctx.children.iter().copied().flatten() {
        let child = unsafe { &mut *child_ptr };
        if child.offline {
            continue;
        }
        match disks.iter().find(|disk| child.disk.is_same_disk(disk)) {
            Some(disk) => child.disk = disk.clone(),
            None => child.offline = true,
        }
    }
    Ok(())
}

/// `SYNCHRONIZE CACHE(10)` is optional: a disk that rejects it as an illegal request has nothing to flush.
fn map_flush_result(res: Result<(), DiskError>) -> EfiStatus {
    match res {
        Ok(())
        | Err(DiskError::ScsiError {
            status: SCSI_STATUS_CHECK_CONDITION,
            sense: Some(ScsiSense { key: SCSI_SENSE_ILLEGAL_REQUEST, .. }),
        }) => EFI_SUCCESS,
        Err(err) => map_disk_error(err),
    }
}

extern "efiapi" fn block_io_read_blocks(
    this: *mut EfiBlockIoProtocol,
    media_id: u32,
    lba: EfiLba,
    buffer_size: usize,
    buffer: *mut c_void,
) -> EfiStatus {
    if this.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    if !child_is_usable(this.cast::<ChildBlockDevice>()) {
        return EFI_DEVICE_ERROR;
    }
    let child = unsafe { &mut *this.cast::<ChildBlockDevice>() };
    if media_id != child.media.media_id {
        return EFI_MEDIA_CHANGED;
    }
    if buffer_size == 0 {
        return EFI_SUCCESS;
    }
    if buffer.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let block_size = child.media.block_size as usize;
    if block_size == 0 || !buffer_size.is_multiple_of(block_size) {
        return EFI_BAD_BUFFER_SIZE;
    }
    let blocks = (buffer_size / block_size) as u64;
    if lba > child.media.last_block || lba.checked_add(blocks).is_none_or(|end| end > child.disk.block_count) {
        return EFI_INVALID_PARAMETER;
    }

    let ctx = unsafe { &mut *child.controller_ctx };
    let out = unsafe { core::slice::from_raw_parts_mut(buffer.cast::<u8>(), buffer_size) };
    match disk::read_blocks(&mut ctx.controller, &child.disk, lba, out) {
        Ok(()) => EFI_SUCCESS,
        Err(err) => map_disk_error(err),
    }
}

extern "efiapi" fn block_io_write_blocks(
    this: *mut EfiBlockIoProtocol,
    media_id: u32,
    lba: EfiLba,
    buffer_size: usize,
    buffer: *mut c_void,
) -> EfiStatus {
    if this.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    if !child_is_usable(this.cast::<ChildBlockDevice>()) {
        return EFI_DEVICE_ERROR;
    }
    let child = unsafe { &mut *this.cast::<ChildBlockDevice>() };
    if media_id != child.media.media_id {
        return EFI_MEDIA_CHANGED;
    }
    if buffer_size == 0 {
        return EFI_SUCCESS;
    }
    if buffer.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let block_size = child.media.block_size as usize;
    if block_size == 0 || !buffer_size.is_multiple_of(block_size) {
        return EFI_BAD_BUFFER_SIZE;
    }
    let blocks = (buffer_size / block_size) as u64;
    if lba > child.media.last_block || lba.checked_add(blocks).is_none_or(|end| end > child.disk.block_count) {
        return EFI_INVALID_PARAMETER;
    }

    let ctx = unsafe { &mut *child.controller_ctx };
    let data = unsafe { core::slice::from_raw_parts(buffer.cast::<u8>(), buffer_size) };
    match disk::write_blocks(&mut ctx.controller, &child.disk, lba, data) {
        Ok(()) => EFI_SUCCESS,
        Err(err) => map_disk_error(err),
    }
}

extern "efiapi" fn block_io_flush_blocks(this: *mut EfiBlockIoProtocol) -> EfiStatus {
    if this.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    if !child_is_usable(this.cast::<ChildBlockDevice>()) {
        return EFI_DEVICE_ERROR;
    }
    let child = unsafe { &mut *this.cast::<ChildBlockDevice>() };
    let ctx = unsafe { &mut *child.controller_ctx };
    map_flush_result(disk::flush(&mut ctx.controller, &child.disk))
}

extern "efiapi" fn component_name2_get_driver_name(
    _this: *const EfiComponentName2Protocol,
    language: *const u8,
    driver_name: *mut *const Char16,
) -> EfiStatus {
    if language.is_null() || driver_name.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let lang = unsafe { cstr_bytes(language, 32) };
    if !language_is_english(lang) {
        return EFI_UNSUPPORTED;
    }
    unsafe {
        *driver_name = DRIVER_NAME_UTF16.as_ptr();
    }
    EFI_SUCCESS
}

extern "efiapi" fn component_name2_get_controller_name(
    _this: *const EfiComponentName2Protocol,
    controller_handle: EfiHandle,
    child_handle: EfiHandle,
    language: *const u8,
    controller_name: *mut *const Char16,
) -> EfiStatus {
    if controller_handle.is_null() || language.is_null() || controller_name.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let lang = unsafe { cstr_bytes(language, 32) };
    if !language_is_english(lang) {
        return EFI_UNSUPPORTED;
    }
    let Some(ctx_ptr) = find_controller_by_handle(controller_handle) else {
        return EFI_UNSUPPORTED;
    };
    if child_handle.is_null() {
        unsafe {
            *controller_name = CONTROLLER_NAME_UTF16.as_ptr();
        }
        return EFI_SUCCESS;
    }
    for slot_idx in 0..MAX_DISKS {
        if let Some(child_ptr) = unsafe { (*ctx_ptr).children[slot_idx] }
            && unsafe { (*child_ptr).handle } == child_handle
        {
            unsafe {
                *controller_name = (*child_ptr).name_utf16.as_ptr();
            }
            return EFI_SUCCESS;
        }
    }
    EFI_UNSUPPORTED
}

fn map_disk_error(err: DiskError) -> EfiStatus {
    match err {
        DiskError::UnalignedBuffer => EFI_BAD_BUFFER_SIZE,
        DiskError::OutOfRange => EFI_INVALID_PARAMETER,
        DiskError::LinkDown => EFI_NO_MEDIA,
        DiskError::Controller(ControllerError::Timeout) => EFI_TIMEOUT,
        _ => EFI_DEVICE_ERROR,
    }
}

fn read_pci_vid_did(pci_io: *mut EfiPciIoProtocol) -> Option<(u16, u16)> {
    let mut id = 0u32;
    let status =
        unsafe { ((*pci_io).pci.read)(pci_io, EfiPciIoProtocolWidth::Uint32, 0x00, 1, (&raw mut id).cast::<c_void>()) };
    if efi_is_error(status) {
        return None;
    }
    Some((id as u16, (id >> 16) as u16))
}

fn read_pci_u16(pci_io: *mut EfiPciIoProtocol, offset: u32) -> Option<u16> {
    let mut value = 0u16;
    let status = unsafe {
        ((*pci_io).pci.read)(pci_io, EfiPciIoProtocolWidth::Uint16, offset, 1, (&raw mut value).cast::<c_void>())
    };
    if efi_is_error(status) { None } else { Some(value) }
}

fn parse_acpi_qword_bar_size(resources: *const u8) -> Option<u32> {
    if resources.is_null() {
        return None;
    }
    // Validate the 3-byte ACPI large resource header before slicing the full 46-byte QWord descriptor.
    let tag = unsafe { *resources };
    if tag != ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR {
        return None;
    }
    let payload_len = usize::from(u16::from_le_bytes([unsafe { *resources.add(1) }, unsafe { *resources.add(2) }]));
    if payload_len < ACPI_QWORD_MIN_PAYLOAD_LEN {
        return None;
    }
    let bytes = unsafe { core::slice::from_raw_parts(resources, ACPI_QWORD_DESCRIPTOR_MIN_LEN) };
    let len =
        u64::from_le_bytes([bytes[38], bytes[39], bytes[40], bytes[41], bytes[42], bytes[43], bytes[44], bytes[45]]);
    u32::try_from(len).ok().filter(|&s| s >= 0x1000)
}

fn query_bar0_size(pci_io: *mut EfiPciIoProtocol, bs: *mut EfiBootServices) -> Option<u32> {
    let mut resources: *mut c_void = null_mut();
    let status = unsafe { ((*pci_io).get_bar_attributes)(pci_io, 0, null_mut(), &raw mut resources) };
    if efi_is_error(status) || resources.is_null() {
        return None;
    }
    let size = parse_acpi_qword_bar_size(resources.cast::<u8>());
    let _ = unsafe { ((*bs).free_pool)(resources) };
    size
}

fn alloc_pool_bytes(bs: *mut EfiBootServices, len: usize) -> Option<*mut u8> {
    let mut ptr: *mut c_void = null_mut();
    let status = unsafe { ((*bs).allocate_pool)(EfiMemoryType::BootServicesData, len, &raw mut ptr) };
    if efi_is_error(status) || ptr.is_null() { None } else { Some(ptr.cast::<u8>()) }
}

fn alloc_pool_typed<T>(bs: *mut EfiBootServices) -> Option<*mut T> {
    alloc_pool_bytes(bs, size_of::<T>()).map(|p| p.cast::<T>())
}

unsafe fn cstr_bytes<'a>(ptr: *const u8, max_len: usize) -> &'a [u8] {
    let mut len = 0usize;
    while len < max_len {
        if unsafe { *ptr.add(len) } == 0 {
            break;
        }
        len += 1;
    }
    unsafe { core::slice::from_raw_parts(ptr, len) }
}

fn register_controller(ctx: *mut ControllerContext) -> bool {
    for slot in &CONTROLLERS {
        if slot.compare_exchange(null_mut(), ctx, Ordering::SeqCst, Ordering::SeqCst).is_ok() {
            return true;
        }
    }
    false
}

fn unregister_controller(ctx: *mut ControllerContext) {
    for slot in &CONTROLLERS {
        let _ = slot.compare_exchange(ctx, null_mut(), Ordering::SeqCst, Ordering::SeqCst);
    }
}

fn find_controller_by_handle(handle: EfiHandle) -> Option<*mut ControllerContext> {
    for slot in &CONTROLLERS {
        let ptr = slot.load(Ordering::SeqCst);
        if !ptr.is_null() && ptr::eq(unsafe { (*ptr).controller_handle }, handle) {
            return Some(ptr);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use core::cell::RefCell;
    use std::boxed::Box;
    use std::rc::Rc;
    use std::vec;
    use std::vec::Vec;

    use pm8011_proto::queue::{Opcode, StatusCode};
    use pm8011_proto::regs::DB_SOFT_RESET;
    use pm8011_proto::sas::{
        DataPresent, LinkState, NO_HANDLE, PhyInfoEntry, PhyInfoTable, PhyProtocol, SspDetail, SspExecCmd,
    };

    use super::*;
    use crate::controller::test_support::{CmdHandler, MOCK_DMA_PHYS, MockBus, MockCommandResult};

    #[test]
    fn child_name_utf16_formats_single_and_multi_digit_target_ids_with_nul_terminator() {
        fn utf16_eq(buf: &[Char16; 64], expected: &str) {
            for (idx, b) in expected.bytes().enumerate() {
                assert_eq!(buf[idx], u16::from(b), "mismatch at {idx} for {expected}");
            }
            assert_eq!(buf[expected.len()], 0, "missing NUL for {expected}");
        }

        let mut buf = [0u16; 64];
        format_child_name_utf16(0, "Samsung SSD 870", &mut buf);
        utf16_eq(&buf, "PM8011 SAS/SATA Disk 0: Samsung SSD 870");

        format_child_name_utf16(12, "SEAGATE ST300MM0006", &mut buf);
        utf16_eq(&buf, "PM8011 SAS/SATA Disk 12: SEAGATE ST300MM0006");

        format_child_name_utf16(123, "", &mut buf);
        utf16_eq(&buf, "PM8011 SAS/SATA Disk 123");
    }

    #[test]
    fn language_matcher_accepts_rfc4646_english_codes_only() {
        assert!(language_is_english(b"en"));
        assert!(language_is_english(b"en-US"));
        assert!(language_is_english(b"EN-gb"));
        assert!(!language_is_english(b"eng"));
        assert!(!language_is_english(b"fr"));
        assert!(!language_is_english(b""));
    }

    #[test]
    fn component_name2_driver_name_returns_utf16_string() {
        let mut out: *const Char16 = core::ptr::null();
        let status =
            component_name2_get_driver_name(&raw const COMPONENT_NAME2.0, c"en-US".as_ptr().cast::<u8>(), &raw mut out);
        assert_eq!(status, EFI_SUCCESS);
        assert!(!out.is_null());
        let slice = unsafe { core::slice::from_raw_parts(out, DRIVER_NAME_UTF16.len()) };
        assert_eq!(slice, &DRIVER_NAME_UTF16);

        let unsupported =
            component_name2_get_driver_name(&raw const COMPONENT_NAME2.0, c"de-DE".as_ptr().cast::<u8>(), &raw mut out);
        assert_eq!(unsupported, EFI_UNSUPPORTED);
    }

    #[test]
    fn disk_error_mapping_covers_uefi_block_io_codes() {
        assert_eq!(map_disk_error(DiskError::UnalignedBuffer), EFI_BAD_BUFFER_SIZE);
        assert_eq!(map_disk_error(DiskError::OutOfRange), EFI_INVALID_PARAMETER);
        assert_eq!(map_disk_error(DiskError::LinkDown), EFI_NO_MEDIA);
        assert_eq!(map_disk_error(DiskError::Controller(ControllerError::Timeout)), EFI_TIMEOUT);
        assert_eq!(map_disk_error(DiskError::InvalidGeometry), EFI_DEVICE_ERROR);
    }

    #[test]
    fn reset_and_flush_ignore_only_an_illegal_request_from_optional_synchronize_cache() {
        // (sense key of the answer to SYNCHRONIZE CACHE(10), expected status of both callbacks)
        let cases =
            [(None, EFI_SUCCESS), (Some(SCSI_SENSE_ILLEGAL_REQUEST), EFI_SUCCESS), (Some(0x03), EFI_DEVICE_ERROR)];
        for (sense_key, expected) in cases {
            let mut bus = MockBus::new_ready(Capabilities::SAS_SSP).with_handler(move |sqe, _data_out| {
                assert_eq!(SspExecCmd::from_bytes(&sqe.cmd).cdb[0], 0x35);
                let Some(key) = sense_key else {
                    return MockCommandResult::ok();
                };
                let mut sense = std::vec![0u8; 18];
                sense[0] = 0x70;
                sense[2] = key;
                let data_present = DataPresent::Sense as u8;
                MockCommandResult {
                    status: StatusCode::DeviceError,
                    detail: SspDetail { status: SCSI_STATUS_CHECK_CONDITION, sense_len: 18, data_present }.to_raw(),
                    aux_in: sense,
                    ..MockCommandResult::ok()
                }
            });
            let dma_host = bus.dma.as_mut_ptr();
            let mut pci_io = pci_io_over_mock_bus(&raw mut bus);
            let mut bs = dummy_boot_services();
            let mut ctx = make_context(&raw mut pci_io, &raw mut bs, dma_host);
            let mut child = make_child(&raw mut ctx, sas_disk(0, 8));
            let block_io = (&raw mut child).cast::<EfiBlockIoProtocol>();

            assert_eq!(block_io_flush_blocks(block_io), expected, "flush, sense key {sense_key:?}");
            assert_eq!(block_io_reset(block_io, FALSE), expected, "reset, sense key {sense_key:?}");
        }
    }

    #[test]
    fn flush_result_keeps_errors_that_are_not_scsi_sense() {
        assert_eq!(map_flush_result(Err(DiskError::LinkDown)), EFI_NO_MEDIA);
    }

    /// A started controller over `pci_io` that has no children yet.
    fn make_context(pci_io: *mut EfiPciIoProtocol, bs: *mut EfiBootServices, dma_host: *mut u8) -> ControllerContext {
        let bus = UefiPciBus {
            pci_io,
            bs,
            bar0_size: DEFAULT_BAR0_SIZE,
            dma_host,
            dma_phys: MOCK_DMA_PHYS,
            dma_len: DMA_REGION_SIZE,
        };
        ControllerContext {
            controller_handle: 0x1000usize as EfiHandle,
            pci_io,
            original_pci_attributes: 0,
            dma_host: null_mut(),
            dma_mapping: null_mut(),
            exit_bs_event: null_mut(),
            exited_boot_services: false,
            controller: Pm8011Controller::init(bus).unwrap(),
            children: [None; MAX_DISKS],
        }
    }

    /// (SAS address, ITCT handle) of the disks that the firmware sees now.
    type PresentDisks = Rc<RefCell<Vec<(u64, u16)>>>;

    /// Firmware with 512-byte SAS disks of 101 blocks. A read returns the handle in every byte, and a command to a
    /// handle that no disk has fails the test.
    fn bus_with_sas_disks(present: PresentDisks) -> MockBus {
        MockBus::new_ready(Capabilities::SAS_SSP).with_handler(move |sqe, _data_out| {
            let present = present.borrow();
            if sqe.opcode == Opcode::PhyInfo as u16 {
                let mut table = PhyInfoTable::zeroed();
                for entry in &mut table.entries {
                    entry.flags = PhyInfoEntry::PRESENT | PhyInfoEntry::ENABLED;
                    entry.itct_handle = NO_HANDLE;
                }
                for (entry, &(sas_addr, handle)) in table.entries.iter_mut().zip(present.iter()) {
                    entry.link_state = LinkState::Up as u8;
                    entry.protocol = PhyProtocol::SasSsp as u8;
                    entry.itct_handle = handle;
                    entry.attached_sas_addr = sas_addr;
                }
                return MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() };
            }
            assert!(present.iter().any(|&(_, handle)| handle == sqe.target_id), "stale handle {}", sqe.target_id);
            let data_in = match SspExecCmd::from_bytes(&sqe.cmd).cdb[0] {
                0x12 => vec![0u8; 36],
                0x25 => vec![0, 0, 0, 100, 0, 0, 2, 0],
                0x28 => vec![sqe.target_id as u8; sqe.data_len as usize],
                _ => Vec::new(),
            };
            MockCommandResult { data_in, ..MockCommandResult::ok() }
        })
    }

    /// Statuses of reset, read, write and flush, in this order.
    fn call_block_io(child: *mut ChildBlockDevice) -> [EfiStatus; 4] {
        let block_io = child.cast::<EfiBlockIoProtocol>();
        let mut buf = [0u8; 512];
        let buf_ptr = buf.as_mut_ptr().cast::<c_void>();
        [
            block_io_reset(block_io, FALSE),
            block_io_read_blocks(block_io, 1, 0, 512, buf_ptr),
            block_io_write_blocks(block_io, 1, 0, 512, buf_ptr),
            block_io_flush_blocks(block_io),
        ]
    }

    #[test]
    fn reset_of_a_faulted_controller_remaps_every_child_and_takes_missing_disks_offline() {
        // (child whose reset starts the recovery, expected status)
        for (reset_child, expected) in [(0, EFI_SUCCESS), (2, EFI_DEVICE_ERROR)] {
            let present: PresentDisks = Rc::new(RefCell::new(vec![(0xa, 8), (0xb, 9), (0xc, 10)]));
            let mut bus = bus_with_sas_disks(Rc::clone(&present));
            let dma_host = bus.dma.as_mut_ptr();
            let mut pci_io = pci_io_over_mock_bus(&raw mut bus);
            let mut bs = dummy_boot_services();
            let mut ctx = make_context(&raw mut pci_io, &raw mut bs, dma_host);
            let ctx_ptr = &raw mut ctx;
            let mut storage = [(0xa, 8), (0xb, 9), (0xc, 10)]
                .map(|(sas_addr, handle)| make_child(ctx_ptr, DiskInfo { sas_addr, ..sas_disk(0, handle) }));
            let children = storage.each_mut().map(ptr::from_mut);
            for (slot, &child) in children.iter().enumerate() {
                unsafe { (*ctx_ptr).children[slot] = Some(child) };
            }

            // After the restart disks 0xa and 0xb have each other's handle, and disk 0xc is gone.
            *present.borrow_mut() = vec![(0xb, 8), (0xa, 9)];
            unsafe { (*ctx_ptr).controller.mark_faulted() };
            assert_eq!(block_io_reset(children[reset_child].cast::<EfiBlockIoProtocol>(), FALSE), expected);

            let state = children.map(|child| unsafe { ((*child).disk.itct_handle, (*child).offline) });
            assert_eq!(state, [(9, false), (8, false), (10, true)]);
            let mut buf = [0u8; 512];
            let block_io = children[0].cast::<EfiBlockIoProtocol>();
            let status = block_io_read_blocks(block_io, 1, 0, 512, buf.as_mut_ptr().cast::<c_void>());
            assert_eq!((status, buf), (EFI_SUCCESS, [9; 512]));
            assert_eq!(call_block_io(children[1]), [EFI_SUCCESS; 4]);
            assert_eq!(call_block_io(children[2]), [EFI_DEVICE_ERROR; 4]);
        }
    }

    #[test]
    fn failed_recovery_keeps_children_and_the_next_reset_tries_again() {
        let present: PresentDisks = Rc::new(RefCell::new(vec![(0xa, 8)]));
        let mut bus = bus_with_sas_disks(present);
        let dma_host = bus.dma.as_mut_ptr();
        let bus_ptr = &raw mut bus;
        let mut pci_io = pci_io_over_mock_bus(bus_ptr);
        let mut bs = dummy_boot_services();
        let mut ctx = make_context(&raw mut pci_io, &raw mut bs, dma_host);
        let ctx_ptr = &raw mut ctx;
        let mut storage = make_child(ctx_ptr, DiskInfo { sas_addr: 0xa, ..sas_disk(0, 8) });
        let child = &raw mut storage;
        unsafe {
            (*ctx_ptr).children[0] = Some(child);
            (*ctx_ptr).controller.mark_faulted();
        }

        // 1. The firmware does not confirm the reset.
        unsafe { (*bus_ptr).stuck_doorbell_bits = DB_SOFT_RESET };
        assert_eq!(call_block_io(child), [EFI_DEVICE_ERROR; 4]);
        // 2. The controller restarts, but the scan fails.
        let unsupported: CmdHandler =
            Box::new(|_, _| MockCommandResult { status: StatusCode::Unsupported, ..MockCommandResult::ok() });
        let working = {
            let bus = unsafe { &mut *bus_ptr };
            bus.stuck_doorbell_bits = 0;
            bus.handler.replace(unsupported)
        };
        assert_eq!(call_block_io(child), [EFI_DEVICE_ERROR; 4]);
        assert!(unsafe { (*ctx_ptr).controller.is_faulted() && !(*child).offline });

        // 3. Everything works again.
        unsafe { (*bus_ptr).handler = working };
        assert_eq!(call_block_io(child), [EFI_SUCCESS; 4]);
    }

    #[test]
    fn block_io_does_not_touch_the_controller_after_exit_boot_services() {
        let present: PresentDisks = Rc::new(RefCell::new(vec![(0xa, 8)]));
        let mut bus = bus_with_sas_disks(present);
        let dma_host = bus.dma.as_mut_ptr();
        let bus_ptr = &raw mut bus;
        let mut pci_io = pci_io_over_mock_bus(bus_ptr);
        let mut bs = dummy_boot_services();
        let mut ctx = make_context(&raw mut pci_io, &raw mut bs, dma_host);
        let ctx_ptr = &raw mut ctx;
        let mut child = make_child(ctx_ptr, DiskInfo { sas_addr: 0xa, ..sas_disk(0, 8) });

        exit_boot_services_callback(null_mut(), ctx_ptr.cast::<c_void>());
        for faulted in [false, true] {
            if faulted {
                unsafe { (*ctx_ptr).controller.mark_faulted() };
            }
            unsafe { (*bus_ptr).recorded_writes = Vec::new() };
            assert_eq!(call_block_io(&raw mut child), [EFI_DEVICE_ERROR; 4], "faulted {faulted}");
            let bus = unsafe { &*bus_ptr };
            assert!(bus.recorded_writes.is_empty(), "faulted {faulted}");
        }
    }

    #[test]
    fn dma_buffer_is_allocated_with_dac_only_when_the_first_try_fails_and_the_firmware_takes_64_bits() {
        use std::sync::Mutex;
        use std::sync::atomic::AtomicBool;

        static TRACE: Mutex<Vec<&'static str>> = Mutex::new(Vec::new());
        static DAC_ENABLED: AtomicBool = AtomicBool::new(true);
        static DAC_STUCK: AtomicBool = AtomicBool::new(false);
        static LOW_MEMORY: AtomicBool = AtomicBool::new(false);

        extern "efiapi" fn attributes(
            _: *mut EfiPciIoProtocol,
            operation: EfiPciIoProtocolAttributeOperation,
            attrs: u64,
            _: *mut u64,
        ) -> EfiStatus {
            assert_eq!(attrs, EFI_PCI_IO_ATTRIBUTE_DUAL_ADDRESS_CYCLE);
            if operation == EfiPciIoProtocolAttributeOperation::Enable {
                TRACE.lock().unwrap().push("enable_dac");
                DAC_ENABLED.store(true, Ordering::SeqCst);
                return EFI_SUCCESS;
            }
            assert_eq!(operation, EfiPciIoProtocolAttributeOperation::Disable);
            TRACE.lock().unwrap().push("disable_dac");
            if DAC_STUCK.load(Ordering::SeqCst) {
                return EFI_UNSUPPORTED;
            }
            DAC_ENABLED.store(false, Ordering::SeqCst);
            EFI_SUCCESS
        }
        extern "efiapi" fn allocate_buffer(
            _: *mut EfiPciIoProtocol,
            _: EfiAllocateType,
            _: EfiMemoryType,
            _: usize,
            host: *mut *mut c_void,
            _: u64,
        ) -> EfiStatus {
            TRACE.lock().unwrap().push("alloc_buf");
            unsafe { *host = 0x7000usize as *mut c_void };
            EFI_SUCCESS
        }
        extern "efiapi" fn map(
            _: *mut EfiPciIoProtocol,
            _: EfiPciIoProtocolOperation,
            _: *mut c_void,
            _: *mut usize,
            phys: *mut EfiPhysicalAddress,
            mapping: *mut *mut c_void,
        ) -> EfiStatus {
            TRACE.lock().unwrap().push("map");
            if !DAC_ENABLED.load(Ordering::SeqCst) && !LOW_MEMORY.load(Ordering::SeqCst) {
                return EFI_OUT_OF_RESOURCES;
            }
            unsafe {
                *phys = 0x8000;
                *mapping = 0x5555usize as *mut c_void;
            }
            EFI_SUCCESS
        }
        extern "efiapi" fn free_buffer(_: *mut EfiPciIoProtocol, _: usize, _: *mut c_void) -> EfiStatus {
            TRACE.lock().unwrap().push("free_buf");
            EFI_SUCCESS
        }

        const DAC: u64 = EFI_PCI_IO_ATTRIBUTE_DUAL_ADDRESS_CYCLE;
        struct DmaCase {
            /// The host memory lies below 4 GiB, so mapping succeeds without DAC.
            low_memory: bool,
            /// The platform refuses to disable DAC.
            dac_stuck: bool,
            /// The DAC attribute that the platform supports.
            dac_attr: u64,
            caps: Capabilities,
            succeeds: bool,
            trace: &'static [&'static str],
        }

        let wide = Capabilities::DMA_64BIT;
        let narrow = Capabilities::SAS_SSP;
        let cases = [
            DmaCase {
                low_memory: true,
                dac_stuck: false,
                dac_attr: DAC,
                caps: wide,
                succeeds: true,
                trace: &["disable_dac", "alloc_buf", "map"],
            },
            DmaCase {
                low_memory: false,
                dac_stuck: false,
                dac_attr: DAC,
                caps: wide,
                succeeds: true,
                trace: &["disable_dac", "alloc_buf", "map", "free_buf", "enable_dac", "alloc_buf", "map"],
            },
            DmaCase {
                low_memory: false,
                dac_stuck: false,
                dac_attr: DAC,
                caps: narrow,
                succeeds: false,
                trace: &["disable_dac", "alloc_buf", "map", "free_buf"],
            },
            DmaCase {
                low_memory: false,
                dac_stuck: true,
                dac_attr: DAC,
                caps: wide,
                succeeds: true,
                trace: &["disable_dac", "enable_dac", "alloc_buf", "map"],
            },
            DmaCase {
                low_memory: false,
                dac_stuck: true,
                dac_attr: DAC,
                caps: narrow,
                succeeds: false,
                trace: &["disable_dac"],
            },
        ];

        let mut bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        let mut pci_io = pci_io_over_mock_bus(&raw mut bus);
        pci_io.attributes = attributes;
        pci_io.allocate_buffer = allocate_buffer;
        pci_io.map = map;
        pci_io.free_buffer = free_buffer;
        for (idx, case) in cases.into_iter().enumerate() {
            let DmaCase { low_memory, dac_stuck, dac_attr, caps, succeeds, trace } = case;
            TRACE.lock().unwrap().clear();
            DAC_ENABLED.store(true, Ordering::SeqCst);
            DAC_STUCK.store(dac_stuck, Ordering::SeqCst);
            LOW_MEMORY.store(low_memory, Ordering::SeqCst);
            let res = allocate_dma(&raw mut pci_io, dac_attr, caps);
            assert_eq!(res.is_ok_and(|buffer| buffer.phys == 0x8000), succeeds, "case {idx}");
            assert_eq!(*TRACE.lock().unwrap(), trace, "case {idx}");
        }
    }

    /// `EFI_PCI_IO_PROTOCOL` whose BAR0 is `bus`; `rom_image` carries the pointer to the accessors.
    fn pci_io_over_mock_bus(bus: *mut MockBus) -> EfiPciIoProtocol {
        extern "efiapi" fn mem_read(
            this: *mut EfiPciIoProtocol,
            _width: EfiPciIoProtocolWidth,
            _bar: u8,
            offset: u64,
            _count: usize,
            buf: *mut c_void,
        ) -> EfiStatus {
            let bus = unsafe { &mut *(*this).rom_image.cast::<MockBus>() };
            unsafe { *buf.cast::<u32>() = bus.read_reg32(offset as u32).unwrap() };
            EFI_SUCCESS
        }
        extern "efiapi" fn mem_write(
            this: *mut EfiPciIoProtocol,
            _width: EfiPciIoProtocolWidth,
            _bar: u8,
            offset: u64,
            _count: usize,
            buf: *mut c_void,
        ) -> EfiStatus {
            let bus = unsafe { &mut *(*this).rom_image.cast::<MockBus>() };
            bus.write_reg32(offset as u32, unsafe { *buf.cast::<u32>() }).unwrap();
            EFI_SUCCESS
        }
        extern "efiapi" fn no_config(
            _: *mut EfiPciIoProtocol,
            _: EfiPciIoProtocolWidth,
            _: u32,
            _: usize,
            _: *mut c_void,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn no_map(
            _: *mut EfiPciIoProtocol,
            _: EfiPciIoProtocolOperation,
            _: *mut c_void,
            _: *mut usize,
            _: *mut EfiPhysicalAddress,
            _: *mut *mut c_void,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn no_unmap(_: *mut EfiPciIoProtocol, _: *mut c_void) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn no_alloc_buffer(
            _: *mut EfiPciIoProtocol,
            _: EfiAllocateType,
            _: EfiMemoryType,
            _: usize,
            _: *mut *mut c_void,
            _: u64,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn no_free_buffer(_: *mut EfiPciIoProtocol, _: usize, _: *mut c_void) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn no_flush(_: *mut EfiPciIoProtocol) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn no_location(
            _: *mut EfiPciIoProtocol,
            _: *mut usize,
            _: *mut usize,
            _: *mut usize,
            _: *mut usize,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn no_attributes(
            _: *mut EfiPciIoProtocol,
            _: EfiPciIoProtocolAttributeOperation,
            _: u64,
            _: *mut u64,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn no_bar_attributes(
            _: *mut EfiPciIoProtocol,
            _: u8,
            _: *mut u64,
            _: *mut *mut c_void,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }

        EfiPciIoProtocol {
            poll_mem: core::ptr::null(),
            poll_io: core::ptr::null(),
            mem: crate::efi::EfiPciIoProtocolAccess { read: mem_read, write: mem_write },
            io: crate::efi::EfiPciIoProtocolAccess { read: mem_read, write: mem_write },
            pci: crate::efi::EfiPciIoProtocolConfigAccess { read: no_config, write: no_config },
            copy_mem: core::ptr::null(),
            map: no_map,
            unmap: no_unmap,
            allocate_buffer: no_alloc_buffer,
            free_buffer: no_free_buffer,
            flush: no_flush,
            get_location: no_location,
            attributes: no_attributes,
            get_bar_attributes: no_bar_attributes,
            set_bar_attributes: core::ptr::null(),
            rom_size: 0,
            rom_image: bus.cast::<c_void>(),
        }
    }

    fn sas_disk(phy_id: u8, itct_handle: u16) -> DiskInfo {
        DiskInfo {
            phy_id,
            port_id: 0,
            behind_expander: true,
            itct_handle,
            transport: disk::DiskTransport::Sas,
            block_size: 512,
            block_count: 101,
            model: [0; 40],
            model_len: 0,
            sas_addr: 0,
            serial: [b' '; 20],
        }
    }

    fn make_child(ctx_ptr: *mut ControllerContext, disk: DiskInfo) -> ChildBlockDevice {
        ChildBlockDevice {
            block_io: EfiBlockIoProtocol {
                revision: EFI_BLOCK_IO_PROTOCOL_REVISION,
                media: null_mut(),
                reset: block_io_reset,
                read_blocks: block_io_read_blocks,
                write_blocks: block_io_write_blocks,
                flush_blocks: block_io_flush_blocks,
            },
            media: EfiBlockIoMedia {
                media_id: 1,
                removable_media: FALSE,
                media_present: TRUE,
                logical_partition: FALSE,
                read_only: FALSE,
                write_caching: TRUE,
                block_size: 512,
                io_align: 0,
                last_block: 100,
            },
            handle: 0x2000usize as EfiHandle,
            device_path: 0x3000usize as *mut EfiDevicePathProtocol,
            controller_ctx: ctx_ptr,
            disk,
            offline: false,
            name_utf16: [0; 64],
        }
    }

    #[test]
    fn repeated_start_keeps_the_pun_of_existing_children_when_the_disk_set_changes() {
        use core::mem::MaybeUninit;

        // The blocks stay allocated until the test process ends: the children live in them.
        extern "efiapi" fn stub_alloc_pool(_: EfiMemoryType, size: usize, out: *mut *mut c_void) -> EfiStatus {
            let block = Box::leak(std::vec![0u64; size.div_ceil(size_of::<u64>())].into_boxed_slice());
            unsafe { *out = block.as_mut_ptr().cast::<c_void>() };
            EFI_SUCCESS
        }
        extern "efiapi" fn stub_install(
            _handle: *mut EfiHandle,
            _protocol: *const crate::efi::EfiGuid,
            _iface_type: EfiInterfaceType,
            _iface: *mut c_void,
        ) -> EfiStatus {
            EFI_SUCCESS
        }
        extern "efiapi" fn stub_open(
            _handle: EfiHandle,
            _protocol: *const crate::efi::EfiGuid,
            _iface: *mut *mut c_void,
            _agent: EfiHandle,
            _ctrl: EfiHandle,
            _attrs: u32,
        ) -> EfiStatus {
            EFI_SUCCESS
        }

        fn disk_list(handles: &[u16]) -> disk::DiskList {
            let mut list = disk::DiskList::new();
            for &handle in handles {
                assert!(list.push(sas_disk(handle as u8, handle)));
            }
            list
        }

        /// (slot, PUN in the device path, handle of the disk) of every child.
        fn children(ctx_ptr: *mut ControllerContext) -> Vec<(usize, u16, u16)> {
            let mut found = Vec::new();
            for slot in 0..MAX_DISKS {
                if let Some(child_ptr) = unsafe { (*ctx_ptr).children[slot] } {
                    let node = unsafe { (*child_ptr).device_path.cast::<[u8; 8]>().read() };
                    let handle = unsafe { (*child_ptr).disk.itct_handle };
                    found.push((slot, u16::from_le_bytes([node[4], node[5]]), handle));
                }
            }
            found
        }

        let mut bs = dummy_boot_services();
        bs.allocate_pool = stub_alloc_pool;
        bs.install_protocol_interface = stub_install;
        bs.open_protocol = stub_open;

        let mut ctx_uninit = MaybeUninit::<ControllerContext>::zeroed();
        let ctx_ptr = ctx_uninit.as_mut_ptr();
        unsafe {
            (&raw mut (*ctx_ptr).children).write([None; MAX_DISKS]);
        }
        let mut start = |handles: &[u16], remaining| {
            let binding_handle = 0x4000usize as EfiHandle;
            attach_matching_children(
                &raw mut bs,
                binding_handle,
                ctx_ptr,
                core::ptr::null(),
                &disk_list(handles),
                remaining,
            )
        };

        // One disk alone gets the PUN that it has among all of them.
        assert_eq!(start(&[20, 21, 22], RemainingPath::Scsi { pun: 1 }), 1);
        assert_eq!(children(ctx_ptr), [(1, 1, 21)]);
        assert_eq!(start(&[20, 21, 22], RemainingPath::All), 2);
        assert_eq!(children(ctx_ptr), [(0, 0, 20), (1, 1, 21), (2, 2, 22)]);

        // Disk 20 is gone and disk 23 comes first: nothing moves and nothing is attached twice.
        assert_eq!(start(&[23, 21, 22], RemainingPath::Scsi { pun: 0 }), 0);
        assert_eq!(start(&[23, 21, 22], RemainingPath::All), 1);
        assert_eq!(children(ctx_ptr), [(0, 0, 20), (1, 1, 21), (2, 2, 22), (3, 3, 23)]);

        // A stopped child leaves its PUN to the first disk without a child.
        drop(start);
        unsafe {
            (*ctx_ptr).children[1] = None;
        }
        let binding_handle = 0x4000usize as EfiHandle;
        assert_eq!(
            attach_matching_children(
                &raw mut bs,
                binding_handle,
                ctx_ptr,
                core::ptr::null(),
                &disk_list(&[23, 24, 22]),
                RemainingPath::Scsi { pun: 1 },
            ),
            1,
        );
        assert_eq!(children(ctx_ptr), [(0, 0, 20), (1, 1, 24), (2, 2, 22), (3, 3, 23)]);

        // An offline child keeps its PUN, but a disk with its old handle is another disk and gets its own child.
        unsafe {
            if let Some(child_ptr) = (*ctx_ptr).children[0] {
                (*child_ptr).offline = true;
            }
        }
        let disks = disk_list(&[20, 24]);
        let parent_dp = core::ptr::null();
        assert_eq!(
            attach_matching_children(&raw mut bs, binding_handle, ctx_ptr, parent_dp, &disks, RemainingPath::All),
            1
        );
        assert_eq!(children(ctx_ptr), [(0, 0, 20), (1, 1, 24), (2, 2, 22), (3, 3, 23), (4, 4, 20)]);
    }

    #[test]
    fn acpi_qword_bar_size_validates_tag_and_descriptor_length_before_slicing() {
        // Valid 46-byte ACPI QWord Address Space Descriptor with payload length 43 and BAR size 2 MiB.
        let mut valid = [0u8; 46];
        valid[0] = ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR;
        valid[1..3].copy_from_slice(&43u16.to_le_bytes());
        valid[38..46].copy_from_slice(&0x0020_0000u64.to_le_bytes());
        assert_eq!(parse_acpi_qword_bar_size(valid.as_ptr()), Some(0x0020_0000));

        // Short 1-byte End Tag (0x79) must be rejected without reading past byte 0.
        let end_tag = [0x79u8];
        assert_eq!(parse_acpi_qword_bar_size(end_tag.as_ptr()), None);

        // Short payload length (< 43) must be rejected without reading past byte 2.
        let short_hdr = [ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR, 10, 0];
        assert_eq!(parse_acpi_qword_bar_size(short_hdr.as_ptr()), None);

        assert_eq!(parse_acpi_qword_bar_size(core::ptr::null()), None);
    }

    fn dummy_boot_services() -> EfiBootServices {
        extern "efiapi" fn noop_raise_tpl(_: crate::efi::EfiTpl) -> crate::efi::EfiTpl {
            0
        }
        extern "efiapi" fn noop_restore_tpl(_: crate::efi::EfiTpl) {}
        extern "efiapi" fn noop_alloc_pages(
            _: EfiAllocateType,
            _: EfiMemoryType,
            _: usize,
            _: *mut EfiPhysicalAddress,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_free_pages(_: EfiPhysicalAddress, _: usize) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_alloc_pool(_: EfiMemoryType, _: usize, _: *mut *mut c_void) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_free_pool(_: *mut c_void) -> EfiStatus {
            EFI_SUCCESS
        }
        extern "efiapi" fn noop_create_event(
            _: u32,
            _: crate::efi::EfiTpl,
            _: Option<crate::efi::EfiEventNotify>,
            _: *mut c_void,
            _: *mut EfiEvent,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_event(_: EfiEvent) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_install(
            _: *mut EfiHandle,
            _: *const crate::efi::EfiGuid,
            _: EfiInterfaceType,
            _: *mut c_void,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_uninstall(_: EfiHandle, _: *const crate::efi::EfiGuid, _: *mut c_void) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_handle_proto(
            _: EfiHandle,
            _: *const crate::efi::EfiGuid,
            _: *mut *mut c_void,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_stall(_: usize) -> EfiStatus {
            EFI_SUCCESS
        }
        extern "efiapi" fn noop_open_proto(
            _: EfiHandle,
            _: *const crate::efi::EfiGuid,
            _: *mut *mut c_void,
            _: EfiHandle,
            _: EfiHandle,
            _: u32,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }
        extern "efiapi" fn noop_close_proto(
            _: EfiHandle,
            _: *const crate::efi::EfiGuid,
            _: EfiHandle,
            _: EfiHandle,
        ) -> EfiStatus {
            EFI_SUCCESS
        }
        extern "efiapi" fn noop_copy_mem(_: *mut c_void, _: *const c_void, _: usize) {}
        extern "efiapi" fn noop_set_mem(_: *mut c_void, _: usize, _: u8) {}
        extern "efiapi" fn noop_create_event_ex(
            _: u32,
            _: crate::efi::EfiTpl,
            _: Option<crate::efi::EfiEventNotify>,
            _: *const c_void,
            _: *const crate::efi::EfiGuid,
            _: *mut EfiEvent,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }

        EfiBootServices {
            hdr: crate::efi::EfiTableHeader {
                signature: 0,
                revision: EFI_BOOT_SERVICES_REVISION_2_00,
                header_size: size_of::<EfiBootServices>() as u32,
                crc32: 0,
                reserved: 0,
            },
            raise_tpl: noop_raise_tpl,
            restore_tpl: noop_restore_tpl,
            allocate_pages: noop_alloc_pages,
            free_pages: noop_free_pages,
            get_memory_map: core::ptr::null(),
            allocate_pool: noop_alloc_pool,
            free_pool: noop_free_pool,
            create_event: noop_create_event,
            set_timer: core::ptr::null(),
            wait_for_event: core::ptr::null(),
            signal_event: noop_event,
            close_event: noop_event,
            check_event: noop_event,
            install_protocol_interface: noop_install,
            reinstall_protocol_interface: core::ptr::null(),
            uninstall_protocol_interface: noop_uninstall,
            handle_protocol: noop_handle_proto,
            reserved: null_mut(),
            register_protocol_notify: core::ptr::null(),
            locate_handle: core::ptr::null(),
            locate_device_path: core::ptr::null(),
            install_configuration_table: core::ptr::null(),
            load_image: core::ptr::null(),
            start_image: core::ptr::null(),
            exit: core::ptr::null(),
            unload_image: core::ptr::null(),
            exit_boot_services: core::ptr::null(),
            get_next_monotonic_count: core::ptr::null(),
            stall: noop_stall,
            set_watchdog_timer: core::ptr::null(),
            connect_controller: core::ptr::null(),
            disconnect_controller: core::ptr::null(),
            open_protocol: noop_open_proto,
            close_protocol: noop_close_proto,
            open_protocol_information: core::ptr::null(),
            protocols_per_handle: core::ptr::null(),
            locate_handle_buffer: core::ptr::null(),
            locate_protocol: core::ptr::null(),
            install_multiple_protocol_interfaces: core::ptr::null(),
            uninstall_multiple_protocol_interfaces: core::ptr::null(),
            calculate_crc32: core::ptr::null(),
            copy_mem: noop_copy_mem,
            set_mem: noop_set_mem,
            create_event_ex: noop_create_event_ex,
        }
    }

    #[test]
    fn exit_boot_services_registration_uses_create_event_ex_on_uefi_2_and_falls_back_on_1x() {
        use core::sync::atomic::{AtomicU32, AtomicUsize};

        static CREATE_EX_CALLS: AtomicUsize = AtomicUsize::new(0);
        static CREATE_LEGACY_CALLS: AtomicUsize = AtomicUsize::new(0);
        static LAST_LEGACY_TYPE: AtomicU32 = AtomicU32::new(0);
        static LAST_EX_TYPE: AtomicU32 = AtomicU32::new(0);

        extern "efiapi" fn stub_create_event(
            event_type: u32,
            notify_tpl: crate::efi::EfiTpl,
            notify_fn: Option<crate::efi::EfiEventNotify>,
            _ctx: *mut c_void,
            event: *mut EfiEvent,
        ) -> EfiStatus {
            assert_eq!(notify_tpl, TPL_CALLBACK);
            assert!(notify_fn.is_some());
            CREATE_LEGACY_CALLS.fetch_add(1, Ordering::SeqCst);
            LAST_LEGACY_TYPE.store(event_type, Ordering::SeqCst);
            unsafe {
                *event = 0x1111usize as EfiEvent;
            }
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_create_event_ex(
            event_type: u32,
            notify_tpl: crate::efi::EfiTpl,
            notify_fn: Option<crate::efi::EfiEventNotify>,
            _ctx: *const c_void,
            event_group: *const crate::efi::EfiGuid,
            event: *mut EfiEvent,
        ) -> EfiStatus {
            assert_eq!(notify_tpl, TPL_CALLBACK);
            assert!(notify_fn.is_some());
            assert_eq!(unsafe { *event_group }, EFI_EVENT_GROUP_EXIT_BOOT_SERVICES);
            CREATE_EX_CALLS.fetch_add(1, Ordering::SeqCst);
            LAST_EX_TYPE.store(event_type, Ordering::SeqCst);
            unsafe {
                *event = 0x2222usize as EfiEvent;
            }
            EFI_SUCCESS
        }

        let mut bs = dummy_boot_services();
        bs.create_event = stub_create_event;
        bs.create_event_ex = stub_create_event_ex;

        CREATE_EX_CALLS.store(0, Ordering::SeqCst);
        CREATE_LEGACY_CALLS.store(0, Ordering::SeqCst);

        // UEFI 2.70 -> must use CreateEventEx with EVT_NOTIFY_SIGNAL and EFI_EVENT_GROUP_EXIT_BOOT_SERVICES.
        bs.hdr.revision = 0x0002_0046;
        let mut ev: EfiEvent = null_mut();
        assert_eq!(register_exit_boot_services_event(&raw mut bs, null_mut(), &raw mut ev), EFI_SUCCESS);
        assert_eq!(CREATE_EX_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(CREATE_LEGACY_CALLS.load(Ordering::SeqCst), 0);
        assert_eq!(LAST_EX_TYPE.load(Ordering::SeqCst), EVT_NOTIFY_SIGNAL);
        assert_eq!(ev as usize, 0x2222);

        // Legacy EFI 1.10 -> must fall back to CreateEvent with EVT_SIGNAL_EXIT_BOOT_SERVICES (0x201).
        bs.hdr.revision = 0x0001_000a;
        let mut ev2: EfiEvent = null_mut();
        assert_eq!(register_exit_boot_services_event(&raw mut bs, null_mut(), &raw mut ev2), EFI_SUCCESS);
        assert_eq!(CREATE_EX_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(CREATE_LEGACY_CALLS.load(Ordering::SeqCst), 1);
        assert_eq!(LAST_LEGACY_TYPE.load(Ordering::SeqCst), 0x0000_0201);
        assert_eq!(ev2 as usize, 0x1111);
    }

    #[test]
    fn teardown_child_uninstalls_protocols_before_closing_parent_and_rolls_back_on_failure() {
        extern crate alloc;
        use alloc::vec::Vec;
        use core::mem::MaybeUninit;
        use std::sync::Mutex;

        static EVENTS: Mutex<Vec<&'static str>> = Mutex::new(Vec::new());
        static FAIL_DP_UNINSTALL: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

        extern "efiapi" fn stub_install(
            _handle: *mut EfiHandle,
            protocol: *const crate::efi::EfiGuid,
            _iface_type: EfiInterfaceType,
            _iface: *mut c_void,
        ) -> EfiStatus {
            let guid = unsafe { *protocol };
            if guid == EFI_BLOCK_IO_PROTOCOL_GUID {
                EVENTS.lock().unwrap().push("reinstall_block_io");
            }
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_uninstall(
            _handle: EfiHandle,
            protocol: *const crate::efi::EfiGuid,
            _iface: *mut c_void,
        ) -> EfiStatus {
            let guid = unsafe { *protocol };
            if guid == EFI_BLOCK_IO_PROTOCOL_GUID {
                EVENTS.lock().unwrap().push("uninstall_block_io");
                EFI_SUCCESS
            } else if guid == EFI_DEVICE_PATH_PROTOCOL_GUID {
                EVENTS.lock().unwrap().push("uninstall_dp");
                if FAIL_DP_UNINSTALL.load(Ordering::SeqCst) { EFI_DEVICE_ERROR } else { EFI_SUCCESS }
            } else {
                EFI_UNSUPPORTED
            }
        }

        extern "efiapi" fn stub_close(
            _handle: EfiHandle,
            _protocol: *const crate::efi::EfiGuid,
            _agent: EfiHandle,
            _child: EfiHandle,
        ) -> EfiStatus {
            EVENTS.lock().unwrap().push("close_pci_child");
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_free_pool(_buf: *mut c_void) -> EfiStatus {
            EVENTS.lock().unwrap().push("free_pool");
            EFI_SUCCESS
        }

        let mut bs = dummy_boot_services();
        bs.install_protocol_interface = stub_install;
        bs.uninstall_protocol_interface = stub_uninstall;
        bs.close_protocol = stub_close;
        bs.free_pool = stub_free_pool;

        let mut ctx_uninit = MaybeUninit::<ControllerContext>::zeroed();
        let ctx_ptr = ctx_uninit.as_mut_ptr();
        let mut child = make_child(ctx_ptr, sas_disk(0, 8));
        unsafe {
            (&raw mut (*ctx_ptr).controller_handle).write(0x1000usize as EfiHandle);
            (&raw mut (*ctx_ptr).children).write([None; MAX_DISKS]);
            (*ctx_ptr).children[0] = Some(&raw mut child);
        }

        // Case 1: DevicePath uninstall fails -> BlockIo must be reinstalled and CloseProtocol must NOT be called.
        EVENTS.lock().unwrap().clear();
        FAIL_DP_UNINSTALL.store(true, Ordering::SeqCst);
        assert!(!teardown_child_by_handle(&raw mut bs, 0x4000usize as EfiHandle, ctx_ptr, child.handle));
        assert_eq!(*EVENTS.lock().unwrap(), ["uninstall_block_io", "uninstall_dp", "reinstall_block_io"]);
        assert!(unsafe { (*ctx_ptr).children[0] }.is_some());

        // Case 2: Success path -> BlockIo and DevicePath uninstalled BEFORE CloseProtocol(BY_CHILD_CONTROLLER).
        EVENTS.lock().unwrap().clear();
        FAIL_DP_UNINSTALL.store(false, Ordering::SeqCst);
        assert!(teardown_child_by_handle(&raw mut bs, 0x4000usize as EfiHandle, ctx_ptr, child.handle));
        assert_eq!(
            *EVENTS.lock().unwrap(),
            ["uninstall_block_io", "uninstall_dp", "close_pci_child", "free_pool", "free_pool"]
        );
        assert!(unsafe { (*ctx_ptr).children[0] }.is_none());
    }

    #[test]
    fn start_disables_dac_before_allocate_buffer_and_every_release_stops_dma_first() {
        extern crate alloc;
        use alloc::vec;
        use alloc::vec::Vec;
        use pm8011_proto::cfg::{Capabilities, CfgTable, SIGNATURE};
        use pm8011_proto::regs::{
            CTCFG_BAR0, CTCFG_OFFSET, CTMEM_OFFSET, DB_CFG_COMMIT, DB_SOFT_RESET, FwState, INBOUND_DOORBELL, SCRATCHPAD,
        };
        use pm8011_proto::{PROTO_MAJOR, PROTO_MINOR};
        use std::sync::Mutex;

        static DRIVER_LOCK: Mutex<()> = Mutex::new(());
        static TRACE: Mutex<Vec<&'static str>> = Mutex::new(Vec::new());
        static PCI_IO_PTR: AtomicPtr<EfiPciIoProtocol> = AtomicPtr::new(null_mut());
        static DMA_STORAGE: Mutex<Vec<u8>> = Mutex::new(Vec::new());
        static SCRATCHPAD_VAL: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        static CFG_BYTES: Mutex<[u8; CfgTable::SIZE]> = Mutex::new([0u8; CfgTable::SIZE]);
        static DOORBELL_VAL: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        // Doorbell bits that the firmware never clears.
        static STUCK_BITS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        static POOL: Mutex<Vec<u64>> = Mutex::new(Vec::new());
        const RESTORED_ATTRS: u64 = EFI_PCI_IO_ATTRIBUTE_MEMORY | EFI_PCI_IO_ATTRIBUTE_DUAL_ADDRESS_CYCLE;
        const ORIG_ATTRS: u64 = RESTORED_ATTRS | EFI_PCI_IO_ATTRIBUTE_BUS_MASTER;

        extern "efiapi" fn stub_alloc_pool(_: EfiMemoryType, size: usize, out: *mut *mut c_void) -> EfiStatus {
            let mut pool = POOL.lock().unwrap();
            *pool = vec![0u64; size.div_ceil(size_of::<u64>())];
            unsafe { *out = pool.as_mut_ptr().cast::<c_void>() };
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_create_event_ex(
            _type: u32,
            _tpl: crate::efi::EfiTpl,
            _notify: Option<crate::efi::EfiEventNotify>,
            _ctx: *const c_void,
            _group: *const crate::efi::EfiGuid,
            event: *mut EfiEvent,
        ) -> EfiStatus {
            unsafe { *event = 0x2222usize as EfiEvent };
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_open_proto(
            _handle: EfiHandle,
            protocol: *const crate::efi::EfiGuid,
            iface: *mut *mut c_void,
            _agent: EfiHandle,
            _ctrl: EfiHandle,
            _attrs: u32,
        ) -> EfiStatus {
            if unsafe { *protocol } == EFI_PCI_IO_PROTOCOL_GUID {
                TRACE.lock().unwrap().push("open_pci");
                unsafe {
                    *iface = PCI_IO_PTR.load(Ordering::SeqCst).cast::<c_void>();
                }
                EFI_SUCCESS
            } else {
                EFI_UNSUPPORTED
            }
        }

        extern "efiapi" fn stub_close_proto(
            _handle: EfiHandle,
            _protocol: *const crate::efi::EfiGuid,
            _agent: EfiHandle,
            _ctrl: EfiHandle,
        ) -> EfiStatus {
            TRACE.lock().unwrap().push("close_pci");
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_pci_read(
            _this: *mut EfiPciIoProtocol,
            width: EfiPciIoProtocolWidth,
            offset: u32,
            _count: usize,
            buf: *mut c_void,
        ) -> EfiStatus {
            if offset == 0x00 && width == EfiPciIoProtocolWidth::Uint32 {
                let id = u32::from(PCI_VENDOR) | (u32::from(PCI_DEVICE) << 16);
                unsafe { *buf.cast::<u32>() = id };
                EFI_SUCCESS
            } else {
                EFI_UNSUPPORTED
            }
        }

        extern "efiapi" fn stub_pci_write(
            _this: *mut EfiPciIoProtocol,
            _width: EfiPciIoProtocolWidth,
            _offset: u32,
            _count: usize,
            _buf: *mut c_void,
        ) -> EfiStatus {
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_mem_read(
            _this: *mut EfiPciIoProtocol,
            _width: EfiPciIoProtocolWidth,
            _bar: u8,
            offset: u64,
            _count: usize,
            buf: *mut c_void,
        ) -> EfiStatus {
            let off = offset as u32;
            let val = match off {
                SCRATCHPAD => SCRATCHPAD_VAL.load(Ordering::SeqCst),
                CTCFG_OFFSET => CTCFG_BAR0,
                CTMEM_OFFSET => 0x1000,
                INBOUND_DOORBELL => DOORBELL_VAL.load(Ordering::SeqCst),
                o if (0x1000..0x1000 + CfgTable::SIZE as u32).contains(&o) => {
                    let rel = (o - 0x1000) as usize;
                    let cfg = CFG_BYTES.lock().unwrap();
                    u32::from_le_bytes([cfg[rel], cfg[rel + 1], cfg[rel + 2], cfg[rel + 3]])
                }
                _ => 0,
            };
            unsafe { *buf.cast::<u32>() = val };
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_mem_write(
            _this: *mut EfiPciIoProtocol,
            _width: EfiPciIoProtocolWidth,
            _bar: u8,
            offset: u64,
            _count: usize,
            buf: *mut c_void,
        ) -> EfiStatus {
            let off = offset as u32;
            let val = unsafe { *buf.cast::<u32>() };
            match off {
                INBOUND_DOORBELL => {
                    DOORBELL_VAL.store(val & STUCK_BITS.load(Ordering::SeqCst), Ordering::SeqCst);
                    if val & DB_CFG_COMMIT != 0 {
                        SCRATCHPAD_VAL.store(FwState::Running.to_raw(), Ordering::SeqCst);
                    }
                    if val & DB_SOFT_RESET != 0 {
                        TRACE.lock().unwrap().push("soft_reset");
                        SCRATCHPAD_VAL.store(FwState::Ready.to_raw(), Ordering::SeqCst);
                    }
                }
                o if (0x1000..0x1000 + CfgTable::SIZE as u32).contains(&o) => {
                    let rel = (o - 0x1000) as usize;
                    let mut cfg = CFG_BYTES.lock().unwrap();
                    cfg[rel..rel + 4].copy_from_slice(&val.to_le_bytes());
                }
                _ => {}
            }
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_attrs(
            _this: *mut EfiPciIoProtocol,
            op: EfiPciIoProtocolAttributeOperation,
            attrs: u64,
            result: *mut u64,
        ) -> EfiStatus {
            match op {
                EfiPciIoProtocolAttributeOperation::Get => unsafe { *result = ORIG_ATTRS },
                EfiPciIoProtocolAttributeOperation::Supported => unsafe {
                    *result = EFI_PCI_IO_ATTRIBUTE_MEMORY
                        | EFI_PCI_IO_ATTRIBUTE_BUS_MASTER
                        | EFI_PCI_IO_ATTRIBUTE_DUAL_ADDRESS_CYCLE;
                },
                EfiPciIoProtocolAttributeOperation::Disable => {
                    if attrs & EFI_PCI_IO_ATTRIBUTE_DUAL_ADDRESS_CYCLE != 0 {
                        TRACE.lock().unwrap().push("disable_dac");
                    }
                    if attrs & EFI_PCI_IO_ATTRIBUTE_BUS_MASTER != 0 {
                        TRACE.lock().unwrap().push("disable_bus_master");
                    }
                }
                EfiPciIoProtocolAttributeOperation::Set => {
                    assert_eq!(attrs, RESTORED_ATTRS);
                    TRACE.lock().unwrap().push("restore_attrs");
                }
                EfiPciIoProtocolAttributeOperation::Enable => {}
            }
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_alloc_buf(
            _this: *mut EfiPciIoProtocol,
            _alloc: EfiAllocateType,
            _mem: EfiMemoryType,
            pages: usize,
            host_addr: *mut *mut c_void,
            _attrs: u64,
        ) -> EfiStatus {
            TRACE.lock().unwrap().push("alloc_buf");
            let mut storage = DMA_STORAGE.lock().unwrap();
            *storage = vec![0u8; pages * 4096];
            unsafe { *host_addr = storage.as_mut_ptr().cast::<c_void>() };
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_free_buf(_this: *mut EfiPciIoProtocol, _pages: usize, _host: *mut c_void) -> EfiStatus {
            TRACE.lock().unwrap().push("free_buf");
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_map(
            _this: *mut EfiPciIoProtocol,
            _op: EfiPciIoProtocolOperation,
            _host: *mut c_void,
            _bytes: *mut usize,
            dev_addr: *mut EfiPhysicalAddress,
            mapping: *mut *mut c_void,
        ) -> EfiStatus {
            unsafe {
                *dev_addr = 0x0010_0000;
                *mapping = 0x5555usize as *mut c_void;
            }
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_unmap(_this: *mut EfiPciIoProtocol, _mapping: *mut c_void) -> EfiStatus {
            TRACE.lock().unwrap().push("unmap");
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_flush(_this: *mut EfiPciIoProtocol) -> EfiStatus {
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_get_loc(
            _this: *mut EfiPciIoProtocol,
            _s: *mut usize,
            _b: *mut usize,
            _d: *mut usize,
            _f: *mut usize,
        ) -> EfiStatus {
            EFI_SUCCESS
        }

        extern "efiapi" fn stub_get_bar(
            _this: *mut EfiPciIoProtocol,
            _bar: u8,
            _sup: *mut u64,
            _res: *mut *mut c_void,
        ) -> EfiStatus {
            EFI_UNSUPPORTED
        }

        let _guard = DRIVER_LOCK.lock().unwrap();
        TRACE.lock().unwrap().clear();
        SCRATCHPAD_VAL.store(FwState::Ready.to_raw(), Ordering::SeqCst);
        // Firmware with no SAS_STP/SAS_SSP capabilities -> scan_disks returns 0 disks immediately.
        let cfg = CfgTable {
            signature: SIGNATURE,
            proto_major: PROTO_MAJOR,
            proto_minor: PROTO_MINOR,
            capabilities: Capabilities::DMA_64BIT.raw(),
            max_queues: 4,
            max_queue_depth: 64,
            max_sgl_entries: 64,
            max_phys: 8,
            max_transfer_bytes: 0x0010_0000,
            active_state: FwState::Ready.to_raw(),
            ..CfgTable::zeroed()
        };
        *CFG_BYTES.lock().unwrap() = cfg.to_bytes();

        let mut pci_io = EfiPciIoProtocol {
            poll_mem: core::ptr::null(),
            poll_io: core::ptr::null(),
            mem: crate::efi::EfiPciIoProtocolAccess { read: stub_mem_read, write: stub_mem_write },
            io: crate::efi::EfiPciIoProtocolAccess { read: stub_mem_read, write: stub_mem_write },
            pci: crate::efi::EfiPciIoProtocolConfigAccess { read: stub_pci_read, write: stub_pci_write },
            copy_mem: core::ptr::null(),
            map: stub_map,
            unmap: stub_unmap,
            allocate_buffer: stub_alloc_buf,
            free_buffer: stub_free_buf,
            flush: stub_flush,
            get_location: stub_get_loc,
            attributes: stub_attrs,
            get_bar_attributes: stub_get_bar,
            set_bar_attributes: core::ptr::null(),
            rom_size: 0,
            rom_image: null_mut(),
        };
        PCI_IO_PTR.store(&raw mut pci_io, Ordering::SeqCst);

        let mut bs = dummy_boot_services();
        bs.open_protocol = stub_open_proto;
        bs.close_protocol = stub_close_proto;
        bs.allocate_pool = stub_alloc_pool;
        bs.create_event_ex = stub_create_event_ex;
        let prev_bs = BOOT_SERVICES.swap(&raw mut bs, Ordering::SeqCst);

        let mut binding = EfiDriverBindingProtocol {
            supported: driver_binding_supported,
            start: driver_binding_start,
            stop: driver_binding_stop,
            version: DRIVER_VERSION,
            image_handle: 0x100usize as EfiHandle,
            driver_binding_handle: 0x100usize as EfiHandle,
        };
        let ctrl_handle = 0x200usize as EfiHandle;

        // Invalid RemainingDevicePath (non-End, non-SCSI) must be rejected in Supported() without opening PciIo.
        let mut bad_dp = EfiDevicePathProtocol { node_type: 0x01, sub_type: 0x01, length: [6, 0] };
        assert_eq!(driver_binding_supported(&raw mut binding, ctrl_handle, &raw mut bad_dp), EFI_UNSUPPORTED);
        assert!(TRACE.lock().unwrap().is_empty());

        // Start() with 0 disks must disable DAC before AllocateBuffer, then soft_reset, turn off bus mastering, free
        // DMA, restore attrs, close PciIo, and return EFI_NOT_FOUND. A commit and a reset that the firmware never
        // acknowledges must end in the same release.
        let released_start = [
            "open_pci",
            "disable_dac",
            "alloc_buf",
            "soft_reset",
            "disable_bus_master",
            "unmap",
            "free_buf",
            "restore_attrs",
            "close_pci",
        ];
        for (stuck_bits, expected) in [(0, EFI_NOT_FOUND), (DB_CFG_COMMIT | DB_SOFT_RESET, EFI_DEVICE_ERROR)] {
            TRACE.lock().unwrap().clear();
            STUCK_BITS.store(stuck_bits, Ordering::SeqCst);
            assert_eq!(driver_binding_start(&raw mut binding, ctrl_handle, null_mut()), expected);
            assert_eq!(*TRACE.lock().unwrap(), released_start, "stuck doorbell bits {stuck_bits:#x}");
        }

        // ExitBootServices() must turn off bus mastering when the firmware does not acknowledge the reset.
        STUCK_BITS.store(0, Ordering::SeqCst);
        let mut end_dp = EfiDevicePathProtocol { node_type: 0x7f, sub_type: 0xff, length: [4, 0] };
        assert_eq!(driver_binding_start(&raw mut binding, ctrl_handle, &raw mut end_dp), EFI_SUCCESS);
        let ctx_ptr = find_controller_by_handle(ctrl_handle).expect("a started controller is registered");
        TRACE.lock().unwrap().clear();
        STUCK_BITS.store(DB_SOFT_RESET, Ordering::SeqCst);
        exit_boot_services_callback(null_mut(), ctx_ptr.cast::<c_void>());
        assert_eq!(*TRACE.lock().unwrap(), ["soft_reset", "disable_bus_master"]);

        // Stop() after that must not free the DMA buffer before bus mastering is off.
        TRACE.lock().unwrap().clear();
        assert_eq!(driver_binding_stop(&raw mut binding, ctrl_handle, 0, null_mut()), EFI_SUCCESS);
        assert_eq!(*TRACE.lock().unwrap(), ["disable_bus_master", "unmap", "free_buf", "restore_attrs", "close_pci"]);
        BOOT_SERVICES.store(prev_bs, Ordering::SeqCst);
    }
}
