//! UEFI 2.10 ABI definitions for the x86_64 Option ROM driver.
//!
//! Every structure matches the C layout specified in the UEFI 2.10 specification for 64-bit little-endian targets
//! (`x86_64-unknown-uefi`). Function pointers use `extern "efiapi"` so calling conventions match Microsoft x64 ABI on
//! UEFI targets and compile cleanly for host unit tests.

use core::ffi::c_void;

/// UEFI status code (`EFI_STATUS`).
pub type EfiStatus = usize;
/// Opaque UEFI handle (`EFI_HANDLE`).
pub type EfiHandle = *mut c_void;
/// Opaque UEFI event (`EFI_EVENT`).
pub type EfiEvent = *mut c_void;
/// Logical block address (`EFI_LBA`).
pub type EfiLba = u64;
/// Task priority level (`EFI_TPL`).
pub type EfiTpl = usize;
/// Physical memory address (`EFI_PHYSICAL_ADDRESS`).
pub type EfiPhysicalAddress = u64;
/// Virtual memory address (`EFI_VIRTUAL_ADDRESS`).
pub type EfiVirtualAddress = u64;
/// UTF-16 code unit (`CHAR16`).
pub type Char16 = u16;
/// UEFI boolean (`BOOLEAN`), 0 for false and 1 for true.
pub type Boolean = u8;

/// UEFI boolean false.
pub const FALSE: Boolean = 0;
/// UEFI boolean true.
pub const TRUE: Boolean = 1;

const EFI_ERROR_BIT: usize = 1usize << (usize::BITS - 1);

const fn efi_err(code: usize) -> EfiStatus {
    EFI_ERROR_BIT | code
}

/// The operation completed successfully.
pub const EFI_SUCCESS: EfiStatus = 0;
/// The image failed to load.
pub const EFI_LOAD_ERROR: EfiStatus = efi_err(1);
/// A parameter was incorrect.
pub const EFI_INVALID_PARAMETER: EfiStatus = efi_err(2);
/// The operation is not supported.
pub const EFI_UNSUPPORTED: EfiStatus = efi_err(3);
/// The buffer was not the proper size for the request.
pub const EFI_BAD_BUFFER_SIZE: EfiStatus = efi_err(4);
/// The buffer is not large enough to hold the requested data.
pub const EFI_BUFFER_TOO_SMALL: EfiStatus = efi_err(5);
/// There is no data pending upon return.
pub const EFI_NOT_READY: EfiStatus = efi_err(6);
/// The physical device reported an error while attempting the operation.
pub const EFI_DEVICE_ERROR: EfiStatus = efi_err(7);
/// The device cannot be written to.
pub const EFI_WRITE_PROTECTED: EfiStatus = efi_err(8);
/// A resource has run out.
pub const EFI_OUT_OF_RESOURCES: EfiStatus = efi_err(9);
/// The device does not contain any medium to perform the operation.
pub const EFI_NO_MEDIA: EfiStatus = efi_err(12);
/// The medium in the device has changed since the last access.
pub const EFI_MEDIA_CHANGED: EfiStatus = efi_err(13);
/// The item was not found.
pub const EFI_NOT_FOUND: EfiStatus = efi_err(14);
/// Access was denied.
pub const EFI_ACCESS_DENIED: EfiStatus = efi_err(15);
/// The server was not found or did not respond to the request.
pub const EFI_NO_RESPONSE: EfiStatus = efi_err(16);
/// A timeout time expired.
pub const EFI_TIMEOUT: EfiStatus = efi_err(18);
/// The protocol has not been started.
pub const EFI_NOT_STARTED: EfiStatus = efi_err(19);
/// The protocol has already been started.
pub const EFI_ALREADY_STARTED: EfiStatus = efi_err(20);
/// The function was aborted.
pub const EFI_ABORTED: EfiStatus = efi_err(21);

/// Returns whether a UEFI status code represents an error.
pub const fn efi_is_error(status: EfiStatus) -> bool {
    (status & EFI_ERROR_BIT) != 0
}

/// 128-bit globally unique identifier (`EFI_GUID`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(C)]
pub struct EfiGuid {
    /// First 32-bit group (little-endian).
    pub data1: u32,
    /// Second 16-bit group (little-endian).
    pub data2: u16,
    /// Third 16-bit group (little-endian).
    pub data3: u16,
    /// Final 8 bytes in big-endian order.
    pub data4: [u8; 8],
}

/// `EFI_PCI_IO_PROTOCOL_GUID` (`4cf5b200-68b8-4ca5-9eec-b23e3f50029a`).
pub const EFI_PCI_IO_PROTOCOL_GUID: EfiGuid = EfiGuid {
    data1: 0x4cf5_b200,
    data2: 0x68b8,
    data3: 0x4ca5,
    data4: [0x9e, 0xec, 0xb2, 0x3e, 0x3f, 0x50, 0x02, 0x9a],
};

/// `EFI_DRIVER_BINDING_PROTOCOL_GUID` (`18a031ab-b443-4d1a-a5c0-0c09261e9f71`).
pub const EFI_DRIVER_BINDING_PROTOCOL_GUID: EfiGuid = EfiGuid {
    data1: 0x18a0_31ab,
    data2: 0xb443,
    data3: 0x4d1a,
    data4: [0xa5, 0xc0, 0x0c, 0x09, 0x26, 0x1e, 0x9f, 0x71],
};

/// `EFI_BLOCK_IO_PROTOCOL_GUID` (`964e5b21-6459-11d2-8e39-00a0c969723b`).
pub const EFI_BLOCK_IO_PROTOCOL_GUID: EfiGuid = EfiGuid {
    data1: 0x964e_5b21,
    data2: 0x6459,
    data3: 0x11d2,
    data4: [0x8e, 0x39, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b],
};

/// `EFI_DEVICE_PATH_PROTOCOL_GUID` (`09576e91-6d3f-11d2-8e39-00a0c969723b`).
pub const EFI_DEVICE_PATH_PROTOCOL_GUID: EfiGuid = EfiGuid {
    data1: 0x0957_6e91,
    data2: 0x6d3f,
    data3: 0x11d2,
    data4: [0x8e, 0x39, 0x00, 0xa0, 0xc9, 0x69, 0x72, 0x3b],
};

/// `EFI_COMPONENT_NAME2_PROTOCOL_GUID` (`6a7a5cff-e8d9-4f70-bada-75ab3025ce14`).
pub const EFI_COMPONENT_NAME2_PROTOCOL_GUID: EfiGuid = EfiGuid {
    data1: 0x6a7a_5cff,
    data2: 0xe8d9,
    data3: 0x4f70,
    data4: [0xba, 0xda, 0x75, 0xab, 0x30, 0x25, 0xce, 0x14],
};

/// `EFI_EVENT_GROUP_EXIT_BOOT_SERVICES` (`27abf055-b1b8-4c26-8048-748f37baa2df`).
pub const EFI_EVENT_GROUP_EXIT_BOOT_SERVICES: EfiGuid = EfiGuid {
    data1: 0x27ab_f055,
    data2: 0xb1b8,
    data3: 0x4c26,
    data4: [0x80, 0x48, 0x74, 0x8f, 0x37, 0xba, 0xa2, 0xdf],
};

/// OpenProtocol attribute: open by handle protocol.
pub const EFI_OPEN_PROTOCOL_BY_HANDLE_PROTOCOL: u32 = 0x0000_0001;
/// OpenProtocol attribute: get protocol without tracking.
pub const EFI_OPEN_PROTOCOL_GET_PROTOCOL: u32 = 0x0000_0002;
/// OpenProtocol attribute: test whether protocol exists.
pub const EFI_OPEN_PROTOCOL_TEST_PROTOCOL: u32 = 0x0000_0004;
/// OpenProtocol attribute: child controller reference.
pub const EFI_OPEN_PROTOCOL_BY_CHILD_CONTROLLER: u32 = 0x0000_0008;
/// OpenProtocol attribute: driver binding ownership.
pub const EFI_OPEN_PROTOCOL_BY_DRIVER: u32 = 0x0000_0010;
/// OpenProtocol attribute: exclusive access.
pub const EFI_OPEN_PROTOCOL_EXCLUSIVE: u32 = 0x0000_0020;

/// Event type for legacy `CreateEvent` signaled on `ExitBootServices()` (UEFI 2.10 §7.1).
pub const EVT_SIGNAL_EXIT_BOOT_SERVICES: u32 = 0x0000_0201;
/// Event type for `CreateEventEx` notification on event group signal.
pub const EVT_NOTIFY_SIGNAL: u32 = 0x0000_0200;
/// Minimum `EFI_BOOT_SERVICES` header revision that provides `CreateEventEx` (UEFI 2.0).
pub const EFI_BOOT_SERVICES_REVISION_2_00: u32 = 0x0002_0000;

/// Task priority level for asynchronous callbacks.
pub const TPL_CALLBACK: EfiTpl = 8;
/// Task priority level for notification handlers.
pub const TPL_NOTIFY: EfiTpl = 16;

/// Interface type for `InstallProtocolInterface`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum EfiInterfaceType {
    /// Native protocol pointer.
    NativeInterface = 0,
}

/// Allocation type for `AllocatePages` and `PciIo.AllocateBuffer`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum EfiAllocateType {
    /// Allocate any available range of pages.
    AllocateAnyPages = 0,
    /// Allocate pages at or below a specified physical address.
    AllocateMaxAddress = 1,
    /// Allocate pages at an exact physical address.
    AllocateAddress = 2,
}

/// UEFI memory type (`EFI_MEMORY_TYPE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum EfiMemoryType {
    /// Memory used by boot service drivers for data.
    BootServicesData = 4,
}

/// Common UEFI table header (`EFI_TABLE_HEADER`).
#[derive(Debug, Clone, Copy)]
#[repr(C)]
pub struct EfiTableHeader {
    /// 64-bit table signature.
    pub signature: u64,
    /// UEFI specification revision of the table.
    pub revision: u32,
    /// Size of the table in bytes.
    pub header_size: u32,
    /// 32-bit CRC of the table.
    pub crc32: u32,
    /// Reserved, must be 0.
    pub reserved: u32,
}

/// Event notification callback (`EFI_EVENT_NOTIFY`).
pub type EfiEventNotify = extern "efiapi" fn(event: EfiEvent, context: *mut c_void);

/// UEFI System Table (`EFI_SYSTEM_TABLE`).
#[repr(C)]
pub struct EfiSystemTable {
    /// Table header.
    pub hdr: EfiTableHeader,
    /// Firmware vendor UTF-16 string.
    pub firmware_vendor: *const Char16,
    /// Firmware revision.
    pub firmware_revision: u32,
    /// Console input handle.
    pub console_in_handle: EfiHandle,
    /// Simple text input protocol pointer.
    pub con_in: *mut c_void,
    /// Console output handle.
    pub console_out_handle: EfiHandle,
    /// Simple text output protocol pointer.
    pub con_out: *mut c_void,
    /// Standard error handle.
    pub standard_error_handle: EfiHandle,
    /// Simple text error output protocol pointer.
    pub std_err: *mut c_void,
    /// Runtime services table pointer.
    pub runtime_services: *mut c_void,
    /// Boot services table pointer.
    pub boot_services: *mut EfiBootServices,
    /// Number of configuration table entries.
    pub number_of_table_entries: usize,
    /// Configuration table array pointer.
    pub configuration_table: *mut c_void,
}

/// UEFI Boot Services Table (`EFI_BOOT_SERVICES`).
#[repr(C)]
pub struct EfiBootServices {
    /// Table header.
    pub hdr: EfiTableHeader,

    // Task Priority Services
    /// Raises the task priority level.
    pub raise_tpl: extern "efiapi" fn(new_tpl: EfiTpl) -> EfiTpl,
    /// Restores the task priority level.
    pub restore_tpl: extern "efiapi" fn(old_tpl: EfiTpl),

    // Memory Services
    /// Allocates memory pages.
    pub allocate_pages: extern "efiapi" fn(
        alloc_type: EfiAllocateType,
        memory_type: EfiMemoryType,
        pages: usize,
        memory: *mut EfiPhysicalAddress,
    ) -> EfiStatus,
    /// Frees memory pages.
    pub free_pages: extern "efiapi" fn(memory: EfiPhysicalAddress, pages: usize) -> EfiStatus,
    /// Returns the current memory map.
    pub get_memory_map: *const c_void,
    /// Allocates pool memory.
    pub allocate_pool: extern "efiapi" fn(pool_type: EfiMemoryType, size: usize, buffer: *mut *mut c_void) -> EfiStatus,
    /// Frees pool memory.
    pub free_pool: extern "efiapi" fn(buffer: *mut c_void) -> EfiStatus,

    // Event & Timer Services
    /// Creates an event.
    pub create_event: extern "efiapi" fn(
        event_type: u32,
        notify_tpl: EfiTpl,
        notify_function: Option<EfiEventNotify>,
        notify_context: *mut c_void,
        event: *mut EfiEvent,
    ) -> EfiStatus,
    /// Sets a timer event.
    pub set_timer: *const c_void,
    /// Waits for an event to be signaled.
    pub wait_for_event: *const c_void,
    /// Signals an event.
    pub signal_event: extern "efiapi" fn(event: EfiEvent) -> EfiStatus,
    /// Closes an event.
    pub close_event: extern "efiapi" fn(event: EfiEvent) -> EfiStatus,
    /// Checks whether an event is signaled.
    pub check_event: extern "efiapi" fn(event: EfiEvent) -> EfiStatus,

    // Protocol Handler Services
    /// Installs a protocol interface on a handle.
    pub install_protocol_interface: extern "efiapi" fn(
        handle: *mut EfiHandle,
        protocol: *const EfiGuid,
        interface_type: EfiInterfaceType,
        interface: *mut c_void,
    ) -> EfiStatus,
    /// Reinstalls a protocol interface.
    pub reinstall_protocol_interface: *const c_void,
    /// Uninstalls a protocol interface from a handle.
    pub uninstall_protocol_interface:
        extern "efiapi" fn(handle: EfiHandle, protocol: *const EfiGuid, interface: *mut c_void) -> EfiStatus,
    /// Queries a handle for a protocol (deprecated).
    pub handle_protocol:
        extern "efiapi" fn(handle: EfiHandle, protocol: *const EfiGuid, interface: *mut *mut c_void) -> EfiStatus,
    /// Reserved slot.
    pub reserved: *mut c_void,
    /// Registers a protocol notification.
    pub register_protocol_notify: *const c_void,
    /// Locates handles supporting a protocol.
    pub locate_handle: *const c_void,
    /// Locates a device path handle.
    pub locate_device_path: *const c_void,
    /// Installs a configuration table.
    pub install_configuration_table: *const c_void,

    // Image Services
    /// Loads a UEFI image.
    pub load_image: *const c_void,
    /// Starts a loaded UEFI image.
    pub start_image: *const c_void,
    /// Exits a loaded UEFI image.
    pub exit: *const c_void,
    /// Unloads a UEFI image.
    pub unload_image: *const c_void,
    /// Terminates boot services.
    pub exit_boot_services: *const c_void,

    // Miscellaneous Services
    /// Returns a monotonic count.
    pub get_next_monotonic_count: *const c_void,
    /// Stalls the processor for the specified number of microseconds.
    pub stall: extern "efiapi" fn(microseconds: usize) -> EfiStatus,
    /// Sets the watchdog timer.
    pub set_watchdog_timer: *const c_void,

    // DriverSupport Services
    /// Connects drivers to a controller.
    pub connect_controller: *const c_void,
    /// Disconnects drivers from a controller.
    pub disconnect_controller: *const c_void,

    // Open and Close Protocol Services
    /// Opens a protocol on a handle.
    pub open_protocol: extern "efiapi" fn(
        handle: EfiHandle,
        protocol: *const EfiGuid,
        interface: *mut *mut c_void,
        agent_handle: EfiHandle,
        controller_handle: EfiHandle,
        attributes: u32,
    ) -> EfiStatus,
    /// Closes a previously opened protocol.
    pub close_protocol: extern "efiapi" fn(
        handle: EfiHandle,
        protocol: *const EfiGuid,
        agent_handle: EfiHandle,
        controller_handle: EfiHandle,
    ) -> EfiStatus,
    /// Retrieves open protocol information.
    pub open_protocol_information: *const c_void,

    // Library Services
    /// Lists protocols installed on a handle.
    pub protocols_per_handle: *const c_void,
    /// Allocates and returns handles supporting a protocol.
    pub locate_handle_buffer: *const c_void,
    /// Locates the first instance of a protocol.
    pub locate_protocol: *const c_void,
    /// Installs multiple protocol interfaces (variadic).
    pub install_multiple_protocol_interfaces: *const c_void,
    /// Uninstalls multiple protocol interfaces (variadic).
    pub uninstall_multiple_protocol_interfaces: *const c_void,

    // 32-bit CRC Services
    /// Computes CRC-32.
    pub calculate_crc32: *const c_void,

    // Miscellaneous Services (UEFI 2.0+)
    /// Copies memory.
    pub copy_mem: extern "efiapi" fn(destination: *mut c_void, source: *const c_void, length: usize),
    /// Fills memory with a byte value.
    pub set_mem: extern "efiapi" fn(buffer: *mut c_void, size: usize, value: u8),
    /// Creates an event in an event group.
    pub create_event_ex: extern "efiapi" fn(
        event_type: u32,
        notify_tpl: EfiTpl,
        notify_function: Option<EfiEventNotify>,
        notify_context: *const c_void,
        event_group: *const EfiGuid,
        event: *mut EfiEvent,
    ) -> EfiStatus,
}

/// Access width for `EFI_PCI_IO_PROTOCOL` memory, I/O, and config-space operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum EfiPciIoProtocolWidth {
    /// 8-bit access.
    Uint8 = 0,
    /// 16-bit access.
    Uint16 = 1,
    /// 32-bit access.
    Uint32 = 2,
    /// 64-bit access.
    Uint64 = 3,
}

/// DMA operation kind for `EFI_PCI_IO_PROTOCOL.Map`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum EfiPciIoProtocolOperation {
    /// Bus master reads from host memory.
    BusMasterRead = 0,
    /// Bus master writes to host memory.
    BusMasterWrite = 1,
    /// Bidirectional common buffer shared by CPU and device.
    BusMasterCommonBuffer = 2,
}

/// Attribute operation for `EFI_PCI_IO_PROTOCOL.Attributes`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum EfiPciIoProtocolAttributeOperation {
    /// Retrieves current attributes.
    Get = 0,
    /// Replaces attributes with the given mask.
    Set = 1,
    /// Enables the specified attributes.
    Enable = 2,
    /// Disables the specified attributes.
    Disable = 3,
    /// Retrieves attributes supported by the PCI controller.
    Supported = 4,
}

/// PCI I/O attribute: enable I/O space decode.
pub const EFI_PCI_IO_ATTRIBUTE_IO: u64 = 0x0002;
/// PCI I/O attribute: enable memory space decode.
pub const EFI_PCI_IO_ATTRIBUTE_MEMORY: u64 = 0x0004;
/// PCI I/O attribute: enable PCI bus mastering.
pub const EFI_PCI_IO_ATTRIBUTE_BUS_MASTER: u64 = 0x0008;
/// PCI I/O attribute: enable 64-bit Dual Address Cycle DMA.
pub const EFI_PCI_IO_ATTRIBUTE_DUAL_ADDRESS_CYCLE: u64 = 0x8000;

/// BAR memory or I/O accessor pair inside [`EfiPciIoProtocol`].
#[repr(C)]
pub struct EfiPciIoProtocolAccess {
    /// Reads from a BAR region.
    pub read: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        width: EfiPciIoProtocolWidth,
        bar_index: u8,
        offset: u64,
        count: usize,
        buffer: *mut c_void,
    ) -> EfiStatus,
    /// Writes to a BAR region.
    pub write: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        width: EfiPciIoProtocolWidth,
        bar_index: u8,
        offset: u64,
        count: usize,
        buffer: *mut c_void,
    ) -> EfiStatus,
}

/// PCI configuration space accessor pair inside [`EfiPciIoProtocol`].
#[repr(C)]
pub struct EfiPciIoProtocolConfigAccess {
    /// Reads from PCI configuration space.
    pub read: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        width: EfiPciIoProtocolWidth,
        offset: u32,
        count: usize,
        buffer: *mut c_void,
    ) -> EfiStatus,
    /// Writes to PCI configuration space.
    pub write: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        width: EfiPciIoProtocolWidth,
        offset: u32,
        count: usize,
        buffer: *mut c_void,
    ) -> EfiStatus,
}

/// UEFI PCI I/O Protocol (`EFI_PCI_IO_PROTOCOL`).
#[repr(C)]
pub struct EfiPciIoProtocol {
    /// Polls memory space.
    pub poll_mem: *const c_void,
    /// Polls I/O space.
    pub poll_io: *const c_void,
    /// Memory-mapped BAR read/write accessors.
    pub mem: EfiPciIoProtocolAccess,
    /// I/O BAR read/write accessors.
    pub io: EfiPciIoProtocolAccess,
    /// PCI configuration space read/write accessors.
    pub pci: EfiPciIoProtocolConfigAccess,
    /// Copies memory within PCI BAR regions.
    pub copy_mem: *const c_void,
    /// Maps host memory for PCI bus master DMA.
    pub map: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        operation: EfiPciIoProtocolOperation,
        host_address: *mut c_void,
        number_of_bytes: *mut usize,
        device_address: *mut EfiPhysicalAddress,
        mapping: *mut *mut c_void,
    ) -> EfiStatus,
    /// Unmaps a previous DMA mapping.
    pub unmap: extern "efiapi" fn(this: *mut EfiPciIoProtocol, mapping: *mut c_void) -> EfiStatus,
    /// Allocates pages suitable for PCI bus master common buffer DMA.
    pub allocate_buffer: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        alloc_type: EfiAllocateType,
        memory_type: EfiMemoryType,
        pages: usize,
        host_address: *mut *mut c_void,
        attributes: u64,
    ) -> EfiStatus,
    /// Frees pages previously allocated with `allocate_buffer`.
    pub free_buffer:
        extern "efiapi" fn(this: *mut EfiPciIoProtocol, pages: usize, host_address: *mut c_void) -> EfiStatus,
    /// Flushes posted PCI writes.
    pub flush: extern "efiapi" fn(this: *mut EfiPciIoProtocol) -> EfiStatus,
    /// Retrieves PCI segment, bus, device, and function numbers.
    pub get_location: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        segment_number: *mut usize,
        bus_number: *mut usize,
        device_number: *mut usize,
        function_number: *mut usize,
    ) -> EfiStatus,
    /// Reads or modifies PCI controller attributes.
    pub attributes: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        operation: EfiPciIoProtocolAttributeOperation,
        attributes: u64,
        result: *mut u64,
    ) -> EfiStatus,
    /// Queries BAR resource descriptors and attributes.
    pub get_bar_attributes: extern "efiapi" fn(
        this: *mut EfiPciIoProtocol,
        bar_index: u8,
        supports: *mut u64,
        resources: *mut *mut c_void,
    ) -> EfiStatus,
    /// Modifies BAR attributes.
    pub set_bar_attributes: *const c_void,
    /// Size of the PCI expansion ROM image in bytes.
    pub rom_size: u64,
    /// Pointer to the PCI expansion ROM image.
    pub rom_image: *mut c_void,
}

/// Generic UEFI Device Path node header (`EFI_DEVICE_PATH_PROTOCOL`).
#[derive(Debug, Clone, Copy)]
#[repr(C)]
pub struct EfiDevicePathProtocol {
    /// Major device path node type.
    pub node_type: u8,
    /// Subtype within `node_type`.
    pub sub_type: u8,
    /// Little-endian 16-bit byte length of this node, including the 4-byte header.
    pub length: [u8; 2],
}

/// UEFI Driver Binding Protocol (`EFI_DRIVER_BINDING_PROTOCOL`).
#[repr(C)]
pub struct EfiDriverBindingProtocol {
    /// Tests whether this driver supports a given controller handle.
    pub supported: extern "efiapi" fn(
        this: *mut EfiDriverBindingProtocol,
        controller_handle: EfiHandle,
        remaining_device_path: *mut EfiDevicePathProtocol,
    ) -> EfiStatus,
    /// Starts this driver on a supported controller handle.
    pub start: extern "efiapi" fn(
        this: *mut EfiDriverBindingProtocol,
        controller_handle: EfiHandle,
        remaining_device_path: *mut EfiDevicePathProtocol,
    ) -> EfiStatus,
    /// Stops this driver on a controller handle or a list of its child handles.
    pub stop: extern "efiapi" fn(
        this: *mut EfiDriverBindingProtocol,
        controller_handle: EfiHandle,
        number_of_children: usize,
        child_handle_buffer: *mut EfiHandle,
    ) -> EfiStatus,
    /// Driver version number used for binding priority.
    pub version: u32,
    /// Image handle of the loaded driver.
    pub image_handle: EfiHandle,
    /// Handle on which this driver binding protocol is installed.
    pub driver_binding_handle: EfiHandle,
}

/// Revision 1 of [`EfiBlockIoProtocol`].
pub const EFI_BLOCK_IO_PROTOCOL_REVISION: u64 = 0x0001_0000;

/// Media geometry and flags for [`EfiBlockIoProtocol`] (`EFI_BLOCK_IO_MEDIA`, revision 1).
#[derive(Debug, Clone, Copy)]
#[repr(C)]
pub struct EfiBlockIoMedia {
    /// Current media identifier; changes when removable media is replaced.
    pub media_id: u32,
    /// Non-zero if the medium is removable.
    pub removable_media: Boolean,
    /// Non-zero if a medium is currently present.
    pub media_present: Boolean,
    /// Non-zero if this handle represents a logical partition.
    pub logical_partition: Boolean,
    /// Non-zero if the medium is read-only.
    pub read_only: Boolean,
    /// Non-zero if writes may be cached by the device.
    pub write_caching: Boolean,
    /// Intrinsic logical block size in bytes.
    pub block_size: u32,
    /// Required buffer alignment in bytes (0 or 1 means any alignment).
    pub io_align: u32,
    /// Last valid logical block address (`block_count - 1`).
    pub last_block: EfiLba,
}

/// UEFI Block I/O Protocol (`EFI_BLOCK_IO_PROTOCOL`).
#[repr(C)]
pub struct EfiBlockIoProtocol {
    /// Protocol revision ([`EFI_BLOCK_IO_PROTOCOL_REVISION`]).
    pub revision: u64,
    /// Pointer to the associated [`EfiBlockIoMedia`] descriptor.
    pub media: *mut EfiBlockIoMedia,
    /// Resets the block device.
    pub reset: extern "efiapi" fn(this: *mut EfiBlockIoProtocol, extended_verification: Boolean) -> EfiStatus,
    /// Reads logical blocks from the device.
    pub read_blocks: extern "efiapi" fn(
        this: *mut EfiBlockIoProtocol,
        media_id: u32,
        lba: EfiLba,
        buffer_size: usize,
        buffer: *mut c_void,
    ) -> EfiStatus,
    /// Writes logical blocks to the device.
    pub write_blocks: extern "efiapi" fn(
        this: *mut EfiBlockIoProtocol,
        media_id: u32,
        lba: EfiLba,
        buffer_size: usize,
        buffer: *mut c_void,
    ) -> EfiStatus,
    /// Flushes cached writes to non-volatile storage.
    pub flush_blocks: extern "efiapi" fn(this: *mut EfiBlockIoProtocol) -> EfiStatus,
}

/// UEFI Component Name 2 Protocol (`EFI_COMPONENT_NAME2_PROTOCOL`).
#[repr(C)]
pub struct EfiComponentName2Protocol {
    /// Returns the human-readable driver name for the requested RFC 4646 language.
    pub get_driver_name: extern "efiapi" fn(
        this: *const EfiComponentName2Protocol,
        language: *const u8,
        driver_name: *mut *const Char16,
    ) -> EfiStatus,
    /// Returns the human-readable controller or child device name for the requested language.
    pub get_controller_name: extern "efiapi" fn(
        this: *const EfiComponentName2Protocol,
        controller_handle: EfiHandle,
        child_handle: EfiHandle,
        language: *const u8,
        controller_name: *mut *const Char16,
    ) -> EfiStatus,
    /// NUL-terminated ASCII list of supported RFC 4646 language codes.
    pub supported_languages: *const u8,
}

#[cfg(test)]
mod tests {
    use core::mem::{offset_of, size_of};

    use super::*;

    #[test]
    fn uefi_table_and_protocol_sizes_match_x86_64_spec() {
        assert_eq!(size_of::<EfiGuid>(), 16);
        assert_eq!(size_of::<EfiTableHeader>(), 24);
        assert_eq!(size_of::<EfiSystemTable>(), 120);
        assert_eq!(size_of::<EfiBootServices>(), 376);
        assert_eq!(size_of::<EfiPciIoProtocol>(), 160);
        assert_eq!(size_of::<EfiDevicePathProtocol>(), 4);
        assert_eq!(size_of::<EfiDriverBindingProtocol>(), 48);
        assert_eq!(size_of::<EfiBlockIoMedia>(), 32);
        assert_eq!(size_of::<EfiBlockIoProtocol>(), 48);
        assert_eq!(size_of::<EfiComponentName2Protocol>(), 24);
    }

    #[test]
    fn boot_services_and_pci_io_field_offsets_match_uefi_2_10() {
        assert_eq!(offset_of!(EfiSystemTable, boot_services), 0x60);

        assert_eq!(offset_of!(EfiBootServices, allocate_pool), 0x40);
        assert_eq!(offset_of!(EfiBootServices, free_pool), 0x48);
        assert_eq!(offset_of!(EfiBootServices, create_event), 0x50);
        assert_eq!(offset_of!(EfiBootServices, close_event), 0x70);
        assert_eq!(offset_of!(EfiBootServices, install_protocol_interface), 0x80);
        assert_eq!(offset_of!(EfiBootServices, uninstall_protocol_interface), 0x90);
        assert_eq!(offset_of!(EfiBootServices, stall), 0xf8);
        assert_eq!(offset_of!(EfiBootServices, open_protocol), 0x118);
        assert_eq!(offset_of!(EfiBootServices, close_protocol), 0x120);
        assert_eq!(offset_of!(EfiBootServices, create_event_ex), 0x170);

        assert_eq!(offset_of!(EfiPciIoProtocol, mem), 0x10);
        assert_eq!(offset_of!(EfiPciIoProtocol, io), 0x20);
        assert_eq!(offset_of!(EfiPciIoProtocol, pci), 0x30);
        assert_eq!(offset_of!(EfiPciIoProtocol, map), 0x48);
        assert_eq!(offset_of!(EfiPciIoProtocol, unmap), 0x50);
        assert_eq!(offset_of!(EfiPciIoProtocol, allocate_buffer), 0x58);
        assert_eq!(offset_of!(EfiPciIoProtocol, free_buffer), 0x60);
        assert_eq!(offset_of!(EfiPciIoProtocol, attributes), 0x78);
        assert_eq!(offset_of!(EfiPciIoProtocol, get_bar_attributes), 0x80);
        assert_eq!(offset_of!(EfiPciIoProtocol, rom_size), 0x90);

        assert_eq!(offset_of!(EfiDriverBindingProtocol, version), 0x18);
        assert_eq!(offset_of!(EfiDriverBindingProtocol, image_handle), 0x20);
        assert_eq!(offset_of!(EfiDriverBindingProtocol, driver_binding_handle), 0x28);

        assert_eq!(offset_of!(EfiBlockIoMedia, block_size), 0x0c);
        assert_eq!(offset_of!(EfiBlockIoMedia, io_align), 0x10);
        assert_eq!(offset_of!(EfiBlockIoMedia, last_block), 0x18);
    }

    #[test]
    fn error_status_helper_distinguishes_success_and_errors() {
        assert!(!efi_is_error(EFI_SUCCESS));
        assert!(efi_is_error(EFI_UNSUPPORTED));
        assert!(efi_is_error(EFI_DEVICE_ERROR));
        assert!(efi_is_error(EFI_MEDIA_CHANGED));
        assert!(efi_is_error(EFI_BAD_BUFFER_SIZE));
    }

    #[test]
    fn exit_boot_services_event_type_matches_uefi_2_10_spec() {
        assert_eq!(EVT_SIGNAL_EXIT_BOOT_SERVICES, 0x0000_0201);
        assert_eq!(EVT_NOTIFY_SIGNAL, 0x0000_0200);
        assert_ne!(EVT_SIGNAL_EXIT_BOOT_SERVICES, EVT_NOTIFY_SIGNAL);
        assert_eq!(EFI_BOOT_SERVICES_REVISION_2_00, 0x0002_0000);
    }
}
