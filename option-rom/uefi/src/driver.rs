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

use crate::controller::{
    ControllerBus, ControllerError, DEFAULT_BAR0_SIZE, DMA_REGION_PAGES, DMA_REGION_SIZE, MmioReader, Pm8011Controller,
    probe_firmware_readonly,
};
use crate::device_path::{MAX_PARENT_DP_BYTES, append_scsi_node, child_path_len, measure_parent_prefix};
use crate::disk::{self, DiskError, DiskInfo, MAX_DISKS};
use crate::efi::{
    Boolean, Char16, EFI_ALREADY_STARTED, EFI_BAD_BUFFER_SIZE, EFI_BLOCK_IO_PROTOCOL_GUID,
    EFI_BLOCK_IO_PROTOCOL_REVISION, EFI_COMPONENT_NAME2_PROTOCOL_GUID, EFI_DEVICE_ERROR, EFI_DEVICE_PATH_PROTOCOL_GUID,
    EFI_DRIVER_BINDING_PROTOCOL_GUID, EFI_INVALID_PARAMETER, EFI_MEDIA_CHANGED, EFI_NO_MEDIA,
    EFI_OPEN_PROTOCOL_BY_CHILD_CONTROLLER, EFI_OPEN_PROTOCOL_BY_DRIVER, EFI_OPEN_PROTOCOL_GET_PROTOCOL,
    EFI_OUT_OF_RESOURCES, EFI_PCI_IO_ATTRIBUTE_BUS_MASTER, EFI_PCI_IO_ATTRIBUTE_MEMORY, EFI_PCI_IO_PROTOCOL_GUID,
    EFI_SUCCESS, EFI_TIMEOUT, EFI_UNSUPPORTED, EVT_SIGNAL_EXIT_BOOT_SERVICES, EfiAllocateType, EfiBlockIoMedia,
    EfiBlockIoProtocol, EfiBootServices, EfiComponentName2Protocol, EfiDevicePathProtocol, EfiDriverBindingProtocol,
    EfiEvent, EfiHandle, EfiInterfaceType, EfiLba, EfiMemoryType, EfiPciIoProtocol, EfiPciIoProtocolAttributeOperation,
    EfiPciIoProtocolOperation, EfiPciIoProtocolWidth, EfiPhysicalAddress, EfiStatus, EfiSystemTable, FALSE,
    TPL_CALLBACK, TRUE, efi_is_error,
};

const DRIVER_VERSION: u32 = 0x10;
const MAX_CONTROLLERS: usize = 8;
const PCI_CMD_OFFSET: u32 = 0x04;
const PCI_CMD_MEMORY_BIT: u16 = 0x0002;
const ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR: u8 = 0x8a;
const ACPI_QWORD_DESCRIPTOR_MIN_LEN: usize = 46;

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

/// Formats `"PM8011 PHY N: <Model>"` as NUL-terminated UTF-16LE into `out`.
pub fn format_child_name_utf16(phy_id: u8, model: &str, out: &mut [Char16; 64]) {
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
    push_ascii(b"PM8011 PHY ");
    let digit = b'0' + (phy_id % 10);
    push_ascii(&[digit]);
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
    _remaining_device_path: *mut EfiDevicePathProtocol,
) -> EfiStatus {
    let bs = BOOT_SERVICES.load(Ordering::SeqCst);
    if bs.is_null() || this.is_null() || controller_handle.is_null() {
        return EFI_INVALID_PARAMETER;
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
    _remaining_device_path: *mut EfiDevicePathProtocol,
) -> EfiStatus {
    let bs = BOOT_SERVICES.load(Ordering::SeqCst);
    if bs.is_null() || this.is_null() || controller_handle.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let binding_handle = unsafe { (*this).driver_binding_handle };

    if find_controller_by_handle(controller_handle).is_some() {
        return EFI_ALREADY_STARTED;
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
    if probe_firmware_readonly(&mut reader, crate::controller::BOOT_WAIT_MS).is_err() {
        restore_attrs(original_attrs);
        close_pci();
        return EFI_UNSUPPORTED;
    }
    let bar0_size = reader.bar0_size();

    // Firmware signature confirmed: enable PCI Bus Master and allocate the contiguous 72 KiB DMA common buffer.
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

    let mut dma_host: *mut c_void = null_mut();
    let status = unsafe {
        ((*pci_io).allocate_buffer)(
            pci_io,
            EfiAllocateType::AllocateAnyPages,
            EfiMemoryType::BootServicesData,
            DMA_REGION_PAGES,
            &raw mut dma_host,
            0,
        )
    };
    if efi_is_error(status) || dma_host.is_null() {
        restore_attrs(original_attrs);
        close_pci();
        return EFI_OUT_OF_RESOURCES;
    }

    let mut mapped_bytes = DMA_REGION_SIZE;
    let mut dma_phys: EfiPhysicalAddress = 0;
    let mut dma_mapping: *mut c_void = null_mut();
    let map_status = unsafe {
        ((*pci_io).map)(
            pci_io,
            EfiPciIoProtocolOperation::BusMasterCommonBuffer,
            dma_host,
            &raw mut mapped_bytes,
            &raw mut dma_phys,
            &raw mut dma_mapping,
        )
    };
    if efi_is_error(map_status) || mapped_bytes < DMA_REGION_SIZE {
        if !dma_mapping.is_null() {
            let _ = unsafe { ((*pci_io).unmap)(pci_io, dma_mapping) };
        }
        let _ = unsafe { ((*pci_io).free_buffer)(pci_io, DMA_REGION_PAGES, dma_host) };
        restore_attrs(original_attrs);
        close_pci();
        return EFI_DEVICE_ERROR;
    }

    let bus = UefiPciBus { pci_io, bs, bar0_size, dma_host: dma_host.cast::<u8>(), dma_phys, dma_len: DMA_REGION_SIZE };

    let Ok(mut controller) = Pm8011Controller::init(bus) else {
        let _ = unsafe { ((*pci_io).unmap)(pci_io, dma_mapping) };
        let _ = unsafe { ((*pci_io).free_buffer)(pci_io, DMA_REGION_PAGES, dma_host) };
        restore_attrs(original_attrs);
        close_pci();
        return EFI_DEVICE_ERROR;
    };

    let disks = match disk::scan_disks(&mut controller) {
        Ok(list) => list,
        Err(_) => disk::DiskList::new(),
    };

    let Some(ctx_ptr) = alloc_pool_typed::<ControllerContext>(bs) else {
        let _ = controller.soft_reset();
        let _ = unsafe { ((*pci_io).unmap)(pci_io, dma_mapping) };
        let _ = unsafe { ((*pci_io).free_buffer)(pci_io, DMA_REGION_PAGES, dma_host) };
        restore_attrs(original_attrs);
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
    let evt_status = unsafe {
        ((*bs).create_event)(
            EVT_SIGNAL_EXIT_BOOT_SERVICES,
            TPL_CALLBACK,
            Some(exit_boot_services_callback),
            ctx_ptr.cast::<c_void>(),
            &raw mut event,
        )
    };
    if efi_is_error(evt_status) {
        unsafe {
            let mut ctx = ctx_ptr.read();
            let _ = ctx.controller.soft_reset();
            let _ = ((*pci_io).unmap)(pci_io, ctx.dma_mapping);
            let _ = ((*pci_io).free_buffer)(pci_io, DMA_REGION_PAGES, ctx.dma_host);
            let _ = ((*bs).free_pool)(ctx_ptr.cast::<c_void>());
        }
        restore_attrs(original_attrs);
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
            let _ = ((*pci_io).unmap)(pci_io, ctx.dma_mapping);
            let _ = ((*pci_io).free_buffer)(pci_io, DMA_REGION_PAGES, ctx.dma_host);
            let _ = ((*bs).free_pool)(ctx_ptr.cast::<c_void>());
        }
        restore_attrs(original_attrs);
        close_pci();
        return EFI_OUT_OF_RESOURCES;
    }

    // Fetch the parent controller's device path (non-owning GET_PROTOCOL) so each child gets a valid path.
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
    let parent_dp = if efi_is_error(dp_status) { null_mut() } else { parent_dp_raw.cast::<EfiDevicePathProtocol>() };

    for (idx, disk_info) in disks.iter().enumerate() {
        if let Some(child_ptr) = create_child_block_device(bs, binding_handle, ctx_ptr, parent_dp, disk_info.clone()) {
            unsafe {
                (*ctx_ptr).children[idx] = Some(child_ptr);
            }
        }
    }

    EFI_SUCCESS
}

fn create_child_block_device(
    bs: *mut EfiBootServices,
    binding_handle: EfiHandle,
    ctx_ptr: *mut ControllerContext,
    parent_dp: *const EfiDevicePathProtocol,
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
    if append_scsi_node(parent_slice, u16::from(disk_info.phy_id), 0, out_slice).is_none() {
        let _ = unsafe { ((*bs).free_pool)(dp_buf.cast::<c_void>()) };
        return None;
    }

    let Some(child_ptr) = alloc_pool_typed::<ChildBlockDevice>(bs) else {
        let _ = unsafe { ((*bs).free_pool)(dp_buf.cast::<c_void>()) };
        return None;
    };

    let mut name_utf16 = [0u16; 64];
    format_child_name_utf16(disk_info.phy_id, disk_info.model_str(), &mut name_utf16);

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
    if !ctx.dma_mapping.is_null() {
        let _ = unsafe { ((*ctx.pci_io).unmap)(ctx.pci_io, ctx.dma_mapping) };
    }
    if !ctx.dma_host.is_null() {
        let _ = unsafe { ((*ctx.pci_io).free_buffer)(ctx.pci_io, DMA_REGION_PAGES, ctx.dma_host) };
    }
    let _ = unsafe {
        ((*ctx.pci_io).attributes)(
            ctx.pci_io,
            EfiPciIoProtocolAttributeOperation::Set,
            ctx.original_pci_attributes,
            null_mut(),
        )
    };
    let _ = unsafe {
        ((*bs).close_protocol)(controller_handle, &EFI_PCI_IO_PROTOCOL_GUID, binding_handle, controller_handle)
    };
    let _ = unsafe { ((*bs).free_pool)(ctx_ptr.cast::<c_void>()) };

    EFI_SUCCESS
}

fn teardown_child_by_handle(
    bs: *mut EfiBootServices,
    binding_handle: EfiHandle,
    ctx_ptr: *mut ControllerContext,
    child_handle: EfiHandle,
) -> bool {
    let controller_handle = unsafe { (*ctx_ptr).controller_handle };
    for slot_idx in 0..MAX_DISKS {
        let Some(child_ptr) = (unsafe { (*ctx_ptr).children[slot_idx] }) else {
            continue;
        };
        if unsafe { (*child_ptr).handle } != child_handle {
            continue;
        }
        let _ = unsafe {
            ((*bs).close_protocol)(controller_handle, &EFI_PCI_IO_PROTOCOL_GUID, binding_handle, child_handle)
        };
        let block_status = unsafe {
            ((*bs).uninstall_protocol_interface)(
                child_handle,
                &EFI_BLOCK_IO_PROTOCOL_GUID,
                (&raw mut (*child_ptr).block_io).cast::<c_void>(),
            )
        };
        let dp_ptr = unsafe { (*child_ptr).device_path };
        let dp_status = unsafe {
            ((*bs).uninstall_protocol_interface)(child_handle, &EFI_DEVICE_PATH_PROTOCOL_GUID, dp_ptr.cast::<c_void>())
        };
        if efi_is_error(block_status) || efi_is_error(dp_status) {
            return false;
        }
        unsafe {
            let _ = ((*bs).free_pool)(dp_ptr.cast::<c_void>());
            let _ = ((*bs).free_pool)(child_ptr.cast::<c_void>());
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
        let _ = ctx.controller.soft_reset_nosleep();
        ctx.exited_boot_services = true;
    }
}

extern "efiapi" fn block_io_reset(this: *mut EfiBlockIoProtocol, _extended_verification: Boolean) -> EfiStatus {
    if this.is_null() {
        return EFI_INVALID_PARAMETER;
    }
    let child = unsafe { &mut *this.cast::<ChildBlockDevice>() };
    let ctx = unsafe { &mut *child.controller_ctx };
    match disk::flush(&mut ctx.controller, &child.disk) {
        Ok(()) => EFI_SUCCESS,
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
    let child = unsafe { &mut *this.cast::<ChildBlockDevice>() };
    let ctx = unsafe { &mut *child.controller_ctx };
    match disk::flush(&mut ctx.controller, &child.disk) {
        Ok(()) => EFI_SUCCESS,
        Err(err) => map_disk_error(err),
    }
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

fn query_bar0_size(pci_io: *mut EfiPciIoProtocol, bs: *mut EfiBootServices) -> Option<u32> {
    let mut resources: *mut c_void = null_mut();
    let status = unsafe { ((*pci_io).get_bar_attributes)(pci_io, 0, null_mut(), &raw mut resources) };
    if efi_is_error(status) || resources.is_null() {
        return None;
    }
    let bytes = unsafe { core::slice::from_raw_parts(resources.cast::<u8>(), ACPI_QWORD_DESCRIPTOR_MIN_LEN) };
    let size = if bytes[0] == ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR {
        let len = u64::from_le_bytes([
            bytes[38], bytes[39], bytes[40], bytes[41], bytes[42], bytes[43], bytes[44], bytes[45],
        ]);
        u32::try_from(len).ok()
    } else {
        None
    };
    let _ = unsafe { ((*bs).free_pool)(resources) };
    size.filter(|&s| s >= 0x1000)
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
    use super::*;

    #[test]
    fn child_name_utf16_formats_phy_and_model_with_nul_terminator() {
        let mut buf = [0u16; 64];
        format_child_name_utf16(3, "Samsung SSD 870", &mut buf);
        let expected: [u16; 29] = [
            b'P' as u16,
            b'M' as u16,
            b'8' as u16,
            b'0' as u16,
            b'1' as u16,
            b'1' as u16,
            b' ' as u16,
            b'P' as u16,
            b'H' as u16,
            b'Y' as u16,
            b' ' as u16,
            b'3' as u16,
            b':' as u16,
            b' ' as u16,
            b'S' as u16,
            b'a' as u16,
            b'm' as u16,
            b's' as u16,
            b'u' as u16,
            b'n' as u16,
            b'g' as u16,
            b' ' as u16,
            b'S' as u16,
            b'S' as u16,
            b'D' as u16,
            b' ' as u16,
            b'8' as u16,
            b'7' as u16,
            b'0' as u16,
        ];
        assert_eq!(&buf[..expected.len()], &expected);
        assert_eq!(buf[expected.len()], 0);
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
}
