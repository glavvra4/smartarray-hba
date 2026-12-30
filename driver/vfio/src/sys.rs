//! The calls to the kernel that std does not have: the ioctls of VFIO, of SCSI generic and of the module `pm8011_hba`,
//! and the mapping of memory.
//!
//! This is the only module with `unsafe`; what it exports is safe. The numbers and the structures are those of
//! `include/uapi/linux/vfio.h`, `include/scsi/sg.h` and `driver/linux/pm8011_uapi.h`.

use std::ffi::{CStr, c_int, c_ulong, c_void};
use std::fs::File;
use std::io;
use std::mem::offset_of;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::ptr::NonNull;

use pm8011_proto::flash::{FlashInfoData, SECTOR_SIZE};

// The commands of VFIO also need pages of 4 KiB and coherent DMA; main.rs refuses them on any CPU but x86_64.
#[cfg(not(all(target_os = "linux", any(target_arch = "x86_64", target_arch = "aarch64", target_arch = "riscv64"))))]
compile_error!("the numbers of the requests are those of Linux on x86_64, aarch64 and riscv64");

/// The size of a page: the unit of mappings for the CPU and for the IOMMU.
pub(crate) const PAGE_SIZE: usize = 4096;
/// The version of the VFIO API the module is written for.
pub(crate) const API_VERSION: c_int = 0;
/// The index of the region of BAR0.
pub(crate) const REGION_BAR0: u32 = 0;
/// The index of the region of the config space.
pub(crate) const REGION_CONFIG: u32 = 7;

// _IO(';', 100 + n)
const VFIO_GET_API_VERSION: c_ulong = 0x3b64;
const VFIO_CHECK_EXTENSION: c_ulong = 0x3b65;
const VFIO_SET_IOMMU: c_ulong = 0x3b66;
const VFIO_GROUP_GET_STATUS: c_ulong = 0x3b67;
const VFIO_GROUP_SET_CONTAINER: c_ulong = 0x3b68;
const VFIO_GROUP_GET_DEVICE_FD: c_ulong = 0x3b6a;
const VFIO_DEVICE_GET_REGION_INFO: c_ulong = 0x3b6c;
const VFIO_IOMMU_MAP_DMA: c_ulong = 0x3b71;
const VFIO_IOMMU_UNMAP_DMA: c_ulong = 0x3b72;

const VFIO_TYPE1_IOMMU: c_ulong = 1;
const VFIO_GROUP_FLAGS_VIABLE: u32 = 1 << 0;
const VFIO_REGION_INFO_FLAG_MMAP: u32 = 1 << 2;
const VFIO_DMA_MAP_FLAG_READ: u32 = 1 << 0;
const VFIO_DMA_MAP_FLAG_WRITE: u32 = 1 << 1;

/// The error of the module for an echo that has come back changed.
const EIO: i32 = 5;

const SG_IO: c_ulong = 0x2285;
/// `interface_id` of the third version of the interface, the only one `SG_IO` takes with [`SgIoHdr`].
const SG_INTERFACE_ID: c_int = b'S' as c_int;
const SG_DXFER_NONE: c_int = -1;
const SG_DXFER_TO_DEV: c_int = -2;
const SG_DXFER_FROM_DEV: c_int = -3;

/// Returns the number of a request of the module: the direction in bits 31:30, the size of the argument in bits 29:16,
/// the magic in bits 15:8 and the number of the command.
const fn pm8011_ioc<T>(direction: c_ulong, nr: c_ulong) -> c_ulong {
    assert!(size_of::<T>() < 1 << 14 && nr < 1 << 8, "the fields of the number do not overlap");
    (direction << 30) | ((size_of::<T>() as c_ulong) << 16) | ((b'P' as c_ulong) << 8) | nr
}

/// `_IOR('P', nr, T)`: the kernel fills the argument.
const fn ior<T>(nr: c_ulong) -> c_ulong {
    pm8011_ioc::<T>(2, nr)
}

/// `_IOWR('P', nr, T)`: the kernel reads the argument and writes it back.
const fn iowr<T>(nr: c_ulong) -> c_ulong {
    pm8011_ioc::<T>(3, nr)
}

const PM8011_IOC_FLASH_INFO: c_ulong = ior::<IocFlashInfo>(0x01);
const PM8011_IOC_FLASH_READ: c_ulong = iowr::<IocFlashRw>(0x02);
const PM8011_IOC_FLASH_WRITE_SECTOR: c_ulong = iowr::<IocFlashRw>(0x03);
const PM8011_IOC_FLASH_SWITCH_BANK: c_ulong = iowr::<IocFlashSwitch>(0x04);
const PM8011_IOC_GET_INFO: c_ulong = ior::<IocInfo>(0x05);
const PM8011_IOC_READ_LOG: c_ulong = iowr::<IocLog>(0x06);
const PM8011_IOC_IDENTIFY: c_ulong = ior::<IocAnswer<256>>(0x07);
const PM8011_IOC_ECHO_DMA: c_ulong = iowr::<IocEcho>(0x08);
const PM8011_IOC_PHY_INFO: c_ulong = ior::<IocAnswer<512>>(0x09);
const PM8011_IOC_PHY_CONTROL: c_ulong = iowr::<IocPhyControl>(0x0a);
const PM8011_IOC_LOAD_WCS: c_ulong = iowr::<IocLoadWcs>(0x0b);
const PM8011_IOC_PHY_PROBE_DISK: c_ulong = iowr::<IocPhyProbe>(0x0c);
const PM8011_IOC_EMERGENCY_SWITCH_BANK: c_ulong = iowr::<IocEmergencySwitch>(0x0d);
const PM8011_IOC_TARGET_LIST: c_ulong = iowr::<IocTargetList>(0x0e);
const PM8011_IOC_TARGET_RESET: c_ulong = iowr::<IocTargetReset>(0x0f);

// The values that driver/linux/tests/test_proto_abi.c checks on the side of C.
const _: () = {
    assert!(PM8011_IOC_FLASH_INFO == 0x8048_5001 && PM8011_IOC_FLASH_READ == 0xc018_5002);
    assert!(PM8011_IOC_FLASH_WRITE_SECTOR == 0xc018_5003 && PM8011_IOC_FLASH_SWITCH_BANK == 0xc010_5004);
    assert!(PM8011_IOC_GET_INFO == 0x8120_5005 && PM8011_IOC_READ_LOG == 0xc028_5006);
    assert!(PM8011_IOC_IDENTIFY == 0x8108_5007 && PM8011_IOC_ECHO_DMA == 0xc018_5008);
    assert!(PM8011_IOC_PHY_INFO == 0x8208_5009 && PM8011_IOC_PHY_CONTROL == 0xc018_500a);
    assert!(PM8011_IOC_LOAD_WCS == 0xc020_500b && PM8011_IOC_PHY_PROBE_DISK == 0xc218_500c);
    assert!(PM8011_IOC_EMERGENCY_SWITCH_BANK == 0xc010_500d);
    assert!(PM8011_IOC_TARGET_LIST == 0xc018_500e && PM8011_IOC_TARGET_RESET == 0xc010_500f);

    assert!(offset_of!(IocInfo, pci_bus) == 24 && offset_of!(IocInfo, cfg_table) == 32);
    assert!(offset_of!(IocLog, flags) == 16 && offset_of!(IocLog, text_len) == 28);
    assert!(offset_of!(IocLog, overwritten) == 32 && offset_of!(IocEcho, crc32) == 16);
    assert!(offset_of!(IocPhyControl, fw_status) == 12 && offset_of!(IocLoadWcs, fw_status) == 12);
    assert!(offset_of!(IocLoadWcs, capabilities) == 24 && offset_of!(IocPhyProbe, data) == 24);
    assert!(offset_of!(IocEmergencySwitch, last_error) == 4 && offset_of!(IocEmergencySwitch, fw_state) == 8);
    assert!(offset_of!(IocTargetList, buf_ptr) == 0 && offset_of!(IocTargetList, buf_len) == 8);
    assert!(offset_of!(IocTargetList, written_len) == 12 && offset_of!(IocTargetList, fw_status) == 16);
    assert!(offset_of!(IocTargetList, fw_detail) == 20);
    assert!(offset_of!(IocTargetReset, target_handle) == 0 && offset_of!(IocTargetReset, action) == 4);
    assert!(offset_of!(IocTargetReset, fw_status) == 8 && offset_of!(IocTargetReset, fw_detail) == 12);

    // Explicit size assertions for every UAPI v1/v2 structure, matching driver/linux/pm8011_uapi.h.
    assert!(size_of::<IocFlashInfo>() == 72 && size_of::<IocFlashRw>() == 24 && size_of::<IocFlashSwitch>() == 16);
    assert!(size_of::<IocInfo>() == 288 && size_of::<IocLog>() == 40 && size_of::<IocAnswer<256>>() == 264);
    assert!(size_of::<IocEcho>() == 24 && size_of::<IocAnswer<512>>() == 520 && size_of::<IocPhyControl>() == 24);
    assert!(size_of::<IocLoadWcs>() == 32 && size_of::<IocPhyProbe>() == 536 && size_of::<IocEmergencySwitch>() == 16);
    assert!(size_of::<IocTargetList>() == 24 && size_of::<IocTargetReset>() == 16);
};

/// `struct pm8011_ioc_info`.
#[derive(Debug)]
#[repr(C)]
pub(crate) struct IocInfo {
    pub(crate) uapi_version: u32,
    pub(crate) state: u32,
    pub(crate) flags: u32,
    pub(crate) dma_mask_bits: u32,
    pub(crate) scratchpad: u32,
    pub(crate) pci_domain: u32,
    pub(crate) pci_bus: u8,
    pub(crate) pci_dev: u8,
    pub(crate) pci_fn: u8,
    pad: u8,
    reserved: u32,
    pub(crate) cfg_table: [u8; 256],
}

#[cfg(test)]
impl IocInfo {
    pub(crate) fn zeroed_for_test() -> Self {
        Self {
            uapi_version: 2,
            state: 0,
            flags: 0,
            dma_mask_bits: 64,
            scratchpad: 0x504d_0003,
            pci_domain: 0,
            pci_bus: 1,
            pci_dev: 0,
            pci_fn: 0,
            pad: 0,
            reserved: 0,
            cfg_table: [0; 256],
        }
    }
}

/// `struct pm8011_ioc_log`.
#[derive(Debug, Default)]
#[repr(C)]
struct IocLog {
    buf_ptr: u64,
    buf_len: u32,
    pad: u32,
    flags: u32,
    capacity: u32,
    write_pos: u32,
    text_len: u32,
    overwritten: u32,
    pad2: u32,
}

/// `struct pm8011_ioc_identify` and `struct pm8011_ioc_phy_info`.
#[repr(C)]
struct IocAnswer<const N: usize> {
    fw_status: u32,
    fw_detail: u32,
    data: [u8; N],
}

/// `struct pm8011_ioc_echo`.
#[derive(Debug, Default)]
#[repr(C)]
struct IocEcho {
    len: u32,
    seed: u32,
    fw_status: u32,
    fw_detail: u32,
    crc32: u32,
    pad: u32,
}

/// `struct pm8011_ioc_phy_control`.
#[derive(Debug, Default)]
#[repr(C)]
struct IocPhyControl {
    phy_id: u32,
    action: u32,
    rate_mask: u32,
    fw_status: u32,
    fw_detail: u32,
    pad: u32,
}

/// `struct pm8011_ioc_load_wcs`.
#[derive(Debug, Default)]
#[repr(C)]
struct IocLoadWcs {
    buf_ptr: u64,
    buf_len: u32,
    fw_status: u32,
    fw_detail: u32,
    crc32: u32,
    capabilities: u32,
    pad: u32,
}

/// `struct pm8011_ioc_phy_probe`.
#[repr(C)]
struct IocPhyProbe {
    phy_id: u32,
    protocol: u32,
    fw_status: u32,
    fw_detail: u32,
    resp_len: u32,
    pad: u32,
    data: [u8; 512],
}

/// `struct pm8011_ioc_emergency_switch`.
#[derive(Debug, Default)]
#[repr(C)]
struct IocEmergencySwitch {
    bank: u8,
    magic: [u8; 3],
    last_error: u32,
    fw_state: u32,
    pad: u32,
}

/// `struct pm8011_ioc_target_list`.
#[derive(Debug, Default)]
#[repr(C)]
struct IocTargetList {
    buf_ptr: u64,
    buf_len: u32,
    written_len: u32,
    fw_status: u32,
    fw_detail: u32,
}

/// `struct pm8011_ioc_target_reset`.
#[derive(Debug, Default)]
#[repr(C)]
struct IocTargetReset {
    target_handle: u32,
    action: u32,
    fw_status: u32,
    fw_detail: u32,
}

const PROT_READ: c_int = 1;
const PROT_WRITE: c_int = 2;
const MAP_SHARED: c_int = 1;
const MAP_ANONYMOUS: c_int = 0x20;

#[repr(C)]
struct GroupStatus {
    argsz: u32,
    flags: u32,
}

#[repr(C)]
struct RegionInfo {
    argsz: u32,
    flags: u32,
    index: u32,
    cap_offset: u32,
    size: u64,
    offset: u64,
}

#[repr(C)]
struct DmaMap {
    argsz: u32,
    flags: u32,
    vaddr: u64,
    iova: u64,
    size: u64,
}

#[repr(C)]
struct DmaUnmap {
    argsz: u32,
    flags: u32,
    iova: u64,
    size: u64,
}

/// `sg_io_hdr_t`.
#[repr(C)]
struct SgIoHdr {
    interface_id: c_int,
    dxfer_direction: c_int,
    cmd_len: u8,
    mx_sb_len: u8,
    iovec_count: u16,
    dxfer_len: u32,
    dxferp: *mut c_void,
    cmdp: *const u8,
    sbp: *mut u8,
    timeout: u32,
    flags: u32,
    pack_id: c_int,
    usr_ptr: *mut c_void,
    status: u8,
    masked_status: u8,
    msg_status: u8,
    sb_len_wr: u8,
    host_status: u16,
    driver_status: u16,
    resid: c_int,
    duration: u32,
    info: u32,
}

const _: () = assert!(size_of::<SgIoHdr>() == 88);

const _: () = {
    assert!(size_of::<GroupStatus>() == 8);
    assert!(size_of::<RegionInfo>() == 32);
    assert!(size_of::<DmaMap>() == 32);
    assert!(size_of::<DmaUnmap>() == 24);
};

/// `struct pm8011_ioc_flash_info`.
#[repr(C)]
struct IocFlashInfo {
    fw_status: u32,
    fw_detail: u32,
    data: [u8; FlashInfoData::SIZE],
}

/// `struct pm8011_ioc_flash_rw`.
#[repr(C)]
struct IocFlashRw {
    offset: u32,
    len: u32,
    buf_ptr: u64,
    fw_status: u32,
    fw_detail: u32,
}

/// `struct pm8011_ioc_flash_switch`.
#[repr(C)]
struct IocFlashSwitch {
    target_bank: u32,
    magic: [u8; 4],
    fw_status: u32,
    fw_detail: u32,
}

const _: () = {
    assert!(size_of::<IocFlashInfo>() == 72);
    assert!(offset_of!(IocFlashInfo, fw_status) == 0);
    assert!(offset_of!(IocFlashInfo, fw_detail) == 4);
    assert!(offset_of!(IocFlashInfo, data) == 8);

    assert!(size_of::<IocFlashRw>() == 24);
    assert!(offset_of!(IocFlashRw, offset) == 0);
    assert!(offset_of!(IocFlashRw, len) == 4);
    assert!(offset_of!(IocFlashRw, buf_ptr) == 8);
    assert!(offset_of!(IocFlashRw, fw_status) == 16);
    assert!(offset_of!(IocFlashRw, fw_detail) == 20);

    assert!(size_of::<IocFlashSwitch>() == 16);
    assert!(offset_of!(IocFlashSwitch, target_bank) == 0);
    assert!(offset_of!(IocFlashSwitch, magic) == 4);
    assert!(offset_of!(IocFlashSwitch, fw_status) == 8);
    assert!(offset_of!(IocFlashSwitch, fw_detail) == 12);

    // The number of a request has the size of its structure in bits 29:16.
    assert!((PM8011_IOC_FLASH_INFO >> 16) & 0x3fff == size_of::<IocFlashInfo>() as c_ulong);
    assert!((PM8011_IOC_FLASH_READ >> 16) & 0x3fff == size_of::<IocFlashRw>() as c_ulong);
    assert!((PM8011_IOC_FLASH_WRITE_SECTOR >> 16) & 0x3fff == size_of::<IocFlashRw>() as c_ulong);
    assert!((PM8011_IOC_FLASH_SWITCH_BANK >> 16) & 0x3fff == size_of::<IocFlashSwitch>() as c_ulong);
};

unsafe extern "C" {
    fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
    fn mmap(addr: *mut c_void, len: usize, prot: c_int, flags: c_int, fd: c_int, offset: i64) -> *mut c_void;
    fn munmap(addr: *mut c_void, len: usize) -> c_int;
}

fn check(result: c_int) -> io::Result<c_int> {
    if result < 0 { Err(io::Error::last_os_error()) } else { Ok(result) }
}

/// Runs an ioctl with a pointer to its argument.
///
/// # Safety
///
/// The request takes a pointer to a `T`, and the kernel does not write past it: a structure with `argsz` has its own
/// size there.
unsafe fn ioctl_pointer<T>(file: &File, request: c_ulong, arg: &mut T) -> io::Result<c_int> {
    // SAFETY: the file is open and the pointer is valid during the call; the rest is the contract of the function.
    check(unsafe { ioctl(file.as_raw_fd(), request, std::ptr::from_mut(arg)) })
}

/// Returns the version of the VFIO API of the kernel.
pub(crate) fn api_version(container: &File) -> io::Result<c_int> {
    // SAFETY: the request has no argument.
    check(unsafe { ioctl(container.as_raw_fd(), VFIO_GET_API_VERSION) })
}

/// Returns whether the kernel has the IOMMU of type 1, that of x86.
pub(crate) fn has_type1_iommu(container: &File) -> io::Result<bool> {
    // SAFETY: the argument of the request is a number.
    let result = check(unsafe { ioctl(container.as_raw_fd(), VFIO_CHECK_EXTENSION, VFIO_TYPE1_IOMMU) })?;
    Ok(result != 0)
}

/// Gives the container an IOMMU of type 1; the container must have a group.
pub(crate) fn set_type1_iommu(container: &File) -> io::Result<()> {
    // SAFETY: the argument of the request is a number.
    check(unsafe { ioctl(container.as_raw_fd(), VFIO_SET_IOMMU, VFIO_TYPE1_IOMMU) })?;
    Ok(())
}

/// Returns whether every device of the group belongs to VFIO or to no driver.
pub(crate) fn is_group_viable(group: &File) -> io::Result<bool> {
    let mut status = GroupStatus { argsz: size_of::<GroupStatus>() as u32, flags: 0 };
    // SAFETY: the request takes the structure, and `argsz` is its size.
    unsafe { ioctl_pointer(group, VFIO_GROUP_GET_STATUS, &mut status) }?;
    Ok(status.flags & VFIO_GROUP_FLAGS_VIABLE != 0)
}

/// Puts the group into the container.
pub(crate) fn set_container(group: &File, container: &File) -> io::Result<()> {
    let mut fd = container.as_raw_fd();
    // SAFETY: the request takes a pointer to the number of a file.
    unsafe { ioctl_pointer(group, VFIO_GROUP_SET_CONTAINER, &mut fd) }?;
    Ok(())
}

/// Opens the device of the group with the PCI address.
pub(crate) fn open_device(group: &File, address: &CStr) -> io::Result<File> {
    // SAFETY: the request reads a string with NUL at its end, which a `CStr` is.
    let fd = check(unsafe { ioctl(group.as_raw_fd(), VFIO_GROUP_GET_DEVICE_FD, address.as_ptr()) })?;
    // SAFETY: the request has returned a new file, which nobody else owns.
    Ok(File::from(unsafe { OwnedFd::from_raw_fd(fd) }))
}

/// A region of the device: a BAR or the config space.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Region {
    /// Where the region begins in the file of the device.
    pub(crate) offset: u64,
    /// The length in bytes, 0 for a region the device does not have.
    pub(crate) size: u64,
    /// Whether the region can be mapped.
    pub(crate) can_map: bool,
}

/// Returns the region with the index.
pub(crate) fn region(device: &File, index: u32) -> io::Result<Region> {
    let argsz = size_of::<RegionInfo>() as u32;
    let mut info = RegionInfo { argsz, flags: 0, index, cap_offset: 0, size: 0, offset: 0 };
    // SAFETY: the request takes the structure, and `argsz` is its size.
    unsafe { ioctl_pointer(device, VFIO_DEVICE_GET_REGION_INFO, &mut info) }?;
    Ok(Region { offset: info.offset, size: info.size, can_map: info.flags & VFIO_REGION_INFO_FLAG_MMAP != 0 })
}

/// Lets the device read and write the memory at the address `iova`.
///
/// The kernel pins the pages until [`unmap_dma`] or the end of the container, so the device cannot reach memory that
/// has another owner, even when the mapping is dropped earlier.
pub(crate) fn map_dma(container: &File, memory: &Mapping, iova: u64) -> io::Result<()> {
    let mut map = DmaMap {
        argsz: size_of::<DmaMap>() as u32,
        flags: VFIO_DMA_MAP_FLAG_READ | VFIO_DMA_MAP_FLAG_WRITE,
        vaddr: memory.start.as_ptr() as u64,
        iova,
        size: memory.len as u64,
    };
    // SAFETY: the request takes the structure, and `argsz` is its size. The range is a whole mapping, and `Mapping`
    // gives no references to its memory, so the writes of the device break no rule of Rust.
    unsafe { ioctl_pointer(container, VFIO_IOMMU_MAP_DMA, &mut map) }?;
    Ok(())
}

/// Takes the memory at the address away from the device.
pub(crate) fn unmap_dma(container: &File, iova: u64, size: usize) -> io::Result<()> {
    let mut unmap = DmaUnmap { argsz: size_of::<DmaUnmap>() as u32, flags: 0, iova, size: size as u64 };
    // SAFETY: the request takes the structure, and `argsz` is its size.
    unsafe { ioctl_pointer(container, VFIO_IOMMU_UNMAP_DMA, &mut unmap) }?;
    Ok(())
}

/// Which way the data of a SCSI command goes, with its buffer.
#[derive(Debug)]
pub(crate) enum SgDirection<'a> {
    /// The command has no data.
    None,
    /// The device takes the bytes.
    ToDev(&'a [u8]),
    /// The device fills the buffer.
    FromDev(&'a mut [u8]),
}

/// How a SCSI command the kernel has passed on has ended. It has succeeded when the three statuses are 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SgOutcome {
    /// The status of the device.
    pub(crate) status: u8,
    /// The error of the host adapter, `DID_*`.
    pub(crate) host_status: u16,
    /// The error of the driver.
    pub(crate) driver_status: u16,
    /// The number of bytes in the buffer of the sense data.
    pub(crate) sense_len: usize,
    /// How much less data than asked for has been transferred.
    pub(crate) residual: i32,
}

/// Sends a SCSI command to the device and waits for its end.
///
/// # Errors
///
/// The error of the ioctl: the file is no SCSI device, or the process may not send the command. A command that the
/// device has failed is an [`SgOutcome`].
pub(crate) fn sg_io(
    file: &File,
    cdb: &[u8],
    direction: SgDirection<'_>,
    sense: &mut [u8],
    timeout_ms: u32,
) -> io::Result<SgOutcome> {
    let (dxfer_direction, dxferp, len) = match direction {
        SgDirection::None => (SG_DXFER_NONE, std::ptr::null_mut(), 0),
        SgDirection::ToDev(data) => (SG_DXFER_TO_DEV, data.as_ptr().cast_mut().cast(), data.len()),
        SgDirection::FromDev(data) => (SG_DXFER_FROM_DEV, data.as_mut_ptr().cast(), data.len()),
    };
    let mut header = SgIoHdr {
        interface_id: SG_INTERFACE_ID,
        dxfer_direction,
        cmd_len: u8::try_from(cdb.len()).map_err(io::Error::other)?,
        mx_sb_len: u8::try_from(sense.len()).map_err(io::Error::other)?,
        iovec_count: 0,
        dxfer_len: u32::try_from(len).map_err(io::Error::other)?,
        dxferp,
        cmdp: cdb.as_ptr(),
        sbp: sense.as_mut_ptr(),
        timeout: timeout_ms,
        flags: 0,
        pack_id: 0,
        usr_ptr: std::ptr::null_mut(),
        status: 0,
        masked_status: 0,
        msg_status: 0,
        sb_len_wr: 0,
        host_status: 0,
        driver_status: 0,
        resid: 0,
        duration: 0,
        info: 0,
    };
    // SAFETY: the request takes the structure and does not write past it. Its pointers are to the slices, which are
    // borrowed until the end of the call, and its lengths are theirs: the kernel reads `cmdp` and writes `sbp` within
    // them. It writes `dxferp` only in the direction from the device, where the slice is a mutable one. Without
    // SG_FLAG_DIRECT_IO in `flags` it copies the data during the call only.
    unsafe { ioctl_pointer(file, SG_IO, &mut header) }?;
    Ok(SgOutcome {
        status: header.status,
        host_status: header.host_status,
        driver_status: header.driver_status,
        sense_len: usize::from(header.sb_len_wr).min(sense.len()),
        residual: header.resid,
    })
}

/// Runs `FLASH_INFO` through the module `pm8011_hba`. Returns the status and the detail of the firmware and the data,
/// which is zeros unless the status is 0.
///
/// # Errors
///
/// Here and in the three functions below, the error of the ioctl: the controller has not completed the command, or the
/// file is no device of the module. A command that the firmware has failed is a status.
pub(crate) fn flash_info_ioctl(file: &File) -> io::Result<(u32, u32, [u8; FlashInfoData::SIZE])> {
    let mut info = IocFlashInfo { fw_status: 0, fw_detail: 0, data: [0; FlashInfoData::SIZE] };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_FLASH_INFO, &mut info) }?;
    Ok((info.fw_status, info.fw_detail, info.data))
}

/// Runs `FLASH_READ` and fills `out`, 1 to [`SECTOR_SIZE`] bytes, when the status is 0. Returns the status and the
/// detail of the firmware.
pub(crate) fn flash_read_ioctl(file: &File, offset: u32, out: &mut [u8]) -> io::Result<(u32, u32)> {
    let len = u32::try_from(out.len()).map_err(io::Error::other)?;
    let mut request = IocFlashRw { offset, len, buf_ptr: out.as_mut_ptr() as u64, fw_status: 0, fw_detail: 0 };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it. The pointer in
    // it is to a slice that is borrowed for writing until the end of the call, and the kernel writes at most `len`
    // bytes.
    unsafe { ioctl_pointer(file, PM8011_IOC_FLASH_READ, &mut request) }?;
    Ok((request.fw_status, request.fw_detail))
}

/// Runs `FLASH_WRITE_SECTOR`. Returns the status and the detail of the firmware.
pub(crate) fn flash_write_sector_ioctl(
    file: &File,
    offset: u32,
    data: &[u8; SECTOR_SIZE as usize],
) -> io::Result<(u32, u32)> {
    let mut request =
        IocFlashRw { offset, len: SECTOR_SIZE, buf_ptr: data.as_ptr() as u64, fw_status: 0, fw_detail: 0 };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it. The pointer in
    // it is to an array of `len` bytes that is borrowed until the end of the call, and the kernel only reads it.
    unsafe { ioctl_pointer(file, PM8011_IOC_FLASH_WRITE_SECTOR, &mut request) }?;
    Ok((request.fw_status, request.fw_detail))
}

/// Runs `FLASH_SWITCH_BANK`. Returns the status and the detail of the firmware.
pub(crate) fn flash_switch_bank_ioctl(file: &File, target_bank: u32, magic: [u8; 3]) -> io::Result<(u32, u32)> {
    let [first, second, third] = magic;
    let mut request = IocFlashSwitch { target_bank, magic: [first, second, third, 0], fw_status: 0, fw_detail: 0 };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_FLASH_SWITCH_BANK, &mut request) }?;
    Ok((request.fw_status, request.fw_detail))
}

/// Runs `GET_INFO`, which works in every state of the module.
pub(crate) fn info_ioctl(file: &File) -> io::Result<IocInfo> {
    // SAFETY: the structure has only integers and arrays of them, for which zeros are a value.
    let mut info: IocInfo = unsafe { std::mem::zeroed() };
    // SAFETY: the request fills the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_GET_INFO, &mut info) }?;
    Ok(info)
}

/// Runs `READ_LOG` and fills `out` from its start. Returns the length of the text, the flags of the log and whether
/// the firmware has printed during the copy.
pub(crate) fn read_log_ioctl(file: &File, out: &mut [u8]) -> io::Result<(usize, u32, bool)> {
    let buf_len = u32::try_from(out.len()).unwrap_or(u32::MAX);
    let mut request = IocLog { buf_ptr: out.as_mut_ptr() as u64, buf_len, ..IocLog::default() };
    // SAFETY: besides the structure the request writes at most `buf_len` bytes at `buf_ptr`, and `out` has them.
    unsafe { ioctl_pointer(file, PM8011_IOC_READ_LOG, &mut request) }?;
    Ok((out.len().min(request.text_len as usize), request.flags, request.overwritten != 0))
}

/// Runs `IDENTIFY_CONTROLLER`. Here and below, the pair is the status and the detail of the firmware.
pub(crate) fn identify_ioctl(file: &File) -> io::Result<((u32, u32), [u8; 256])> {
    let mut answer = IocAnswer { fw_status: 0, fw_detail: 0, data: [0; 256] };
    // SAFETY: the request fills the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_IDENTIFY, &mut answer) }?;
    Ok(((answer.fw_status, answer.fw_detail), answer.data))
}

/// The answer to `ECHO_DMA`: the status and the detail of the firmware, the CRC-32 it has counted, and whether the
/// module has found a difference in the CRC-32 or in the data.
pub(crate) type EchoAnswer = ((u32, u32), u32, bool);

/// Runs `ECHO_DMA` with the seed 0. The module compares the data.
pub(crate) fn echo_dma_ioctl(file: &File, len: u32) -> io::Result<EchoAnswer> {
    let mut request = IocEcho { len, ..IocEcho::default() };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it.
    let result = unsafe { ioctl_pointer(file, PM8011_IOC_ECHO_DMA, &mut request) };
    echo_answer(result, &request)
}

/// Returns the answer in the structure. The module fills it before `EIO` as well, when the data differs; zeros mean
/// that the controller has not completed the command.
fn echo_answer(result: io::Result<c_int>, request: &IocEcho) -> io::Result<EchoAnswer> {
    let is_filled = (request.fw_status, request.fw_detail, request.crc32) != (0, 0, 0);
    let is_damaged = match result {
        Ok(_) => false,
        Err(error) if error.raw_os_error() == Some(EIO) && is_filled => true,
        Err(error) => return Err(error),
    };
    Ok(((request.fw_status, request.fw_detail), request.crc32, is_damaged))
}

/// Runs `PHY_INFO`; the last part of the result is the table.
pub(crate) fn phy_info_ioctl(file: &File) -> io::Result<((u32, u32), [u8; 512])> {
    let mut answer = IocAnswer { fw_status: 0, fw_detail: 0, data: [0; 512] };
    // SAFETY: the request fills the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_PHY_INFO, &mut answer) }?;
    Ok(((answer.fw_status, answer.fw_detail), answer.data))
}

/// Runs `PHY_CONTROL` with the requested rate mask (0 leaves the rates as they are).
pub(crate) fn phy_control_ioctl(file: &File, phy_id: u32, action: u32, rate_mask: u32) -> io::Result<(u32, u32)> {
    let mut request = IocPhyControl { phy_id, action, rate_mask, ..IocPhyControl::default() };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_PHY_CONTROL, &mut request) }?;
    Ok((request.fw_status, request.fw_detail))
}

/// Runs `LOAD_WCS`. The last parts of the result are the CRC-32 and the low half of the new capabilities.
pub(crate) fn load_wcs_ioctl(file: &File, microcode: &[u8; 2048]) -> io::Result<((u32, u32), u32, u32)> {
    let mut request = IocLoadWcs { buf_ptr: microcode.as_ptr() as u64, buf_len: 2048, ..IocLoadWcs::default() };
    // SAFETY: besides the structure the request only reads `buf_len` bytes at `buf_ptr`, the size of the array.
    unsafe { ioctl_pointer(file, PM8011_IOC_LOAD_WCS, &mut request) }?;
    Ok(((request.fw_status, request.fw_detail), request.crc32, request.capabilities))
}

/// Runs `PHY_PROBE_DISK`, IDENTIFY DEVICE for the protocol 1 and INQUIRY for 2. The last parts of the result are the
/// data and its length.
pub(crate) fn probe_disk_ioctl(file: &File, phy_id: u32, protocol: u32) -> io::Result<((u32, u32), [u8; 512], u32)> {
    let mut request = IocPhyProbe { phy_id, protocol, fw_status: 0, fw_detail: 0, resp_len: 0, pad: 0, data: [0; 512] };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_PHY_PROBE_DISK, &mut request) }?;
    Ok(((request.fw_status, request.fw_detail), request.data, request.resp_len))
}

/// Runs `EMERGENCY_SWITCH_BANK`. Returns `(last_error, fw_state)`.
pub(crate) fn emergency_switch_ioctl(file: &File, bank: u8, magic: [u8; 3]) -> io::Result<(u32, u32)> {
    let mut request = IocEmergencySwitch { bank, magic, ..IocEmergencySwitch::default() };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_EMERGENCY_SWITCH_BANK, &mut request) }?;
    Ok((request.last_error, request.fw_state))
}

/// Runs `TARGET_LIST` and fills `out` with `TargetListHeader` followed by `TargetEntry` records.
///
/// Returns `((fw_status, fw_detail), written_len)`.
pub(crate) fn target_list_ioctl(file: &File, out: &mut [u8]) -> io::Result<((u32, u32), usize)> {
    let buf_len = u32::try_from(out.len()).map_err(io::Error::other)?;
    let mut request = IocTargetList { buf_ptr: out.as_mut_ptr() as u64, buf_len, ..IocTargetList::default() };
    // SAFETY: besides the structure the request writes at most `buf_len` bytes at `buf_ptr`, and `out` has them.
    unsafe { ioctl_pointer(file, PM8011_IOC_TARGET_LIST, &mut request) }?;
    let written = out.len().min(request.written_len as usize);
    Ok(((request.fw_status, request.fw_detail), written))
}

/// Runs `TARGET_RESET` on an ITCT handle (`8..=255`). Returns `(fw_status, fw_detail)`.
pub(crate) fn target_reset_ioctl(file: &File, target_handle: u32, action: u32) -> io::Result<(u32, u32)> {
    let mut request = IocTargetReset { target_handle, action, ..IocTargetReset::default() };
    // SAFETY: the request takes the structure, whose size is in its number, and does not write past it.
    unsafe { ioctl_pointer(file, PM8011_IOC_TARGET_RESET, &mut request) }?;
    Ok((request.fw_status, request.fw_detail))
}

/// Memory shared with the device: a BAR or a buffer of DMA. Every access is volatile and within the bounds, and a write
/// to a read-only mapping panics.
#[derive(Debug)]
pub(crate) struct Mapping {
    start: NonNull<u8>,
    len: usize,
    writable: bool,
}

impl Mapping {
    /// Maps a region of the device.
    pub(crate) fn of_region(device: &File, region: &Region) -> io::Result<Self> {
        let len = usize::try_from(region.size).map_err(io::Error::other)?;
        let offset = i64::try_from(region.offset).map_err(io::Error::other)?;
        Self::new(len, MAP_SHARED, device.as_raw_fd(), offset, true)
    }

    /// Maps the first `len` bytes of a file, such as `resource0` of sysfs. A writable mapping needs a file that is open
    /// for writing.
    pub(crate) fn of_file(file: &File, len: usize, writable: bool) -> io::Result<Self> {
        Self::new(len, MAP_SHARED, file.as_raw_fd(), 0, writable)
    }

    /// Maps new memory of zeros, `len` bytes rounded up to whole pages.
    pub(crate) fn anonymous(len: usize) -> io::Result<Self> {
        Self::new(len.next_multiple_of(PAGE_SIZE), MAP_SHARED | MAP_ANONYMOUS, -1, 0, true)
    }

    fn new(len: usize, flags: c_int, fd: c_int, offset: i64, writable: bool) -> io::Result<Self> {
        let protection = if writable { PROT_READ | PROT_WRITE } else { PROT_READ };
        // SAFETY: without MAP_FIXED the kernel chooses a free range, so the call changes no memory in use.
        let start = unsafe { mmap(std::ptr::null_mut(), len, protection, flags, fd, offset) };
        if start.addr() == usize::MAX {
            return Err(io::Error::last_os_error());
        }
        let start = NonNull::new(start.cast()).ok_or_else(|| io::Error::other("mmap has returned a null pointer"))?;
        Ok(Self { start, len, writable })
    }

    /// Returns the length in bytes.
    pub(crate) const fn len(&self) -> usize {
        self.len
    }

    /// Returns the pointer to `len` bytes at the offset. Panics when they are not all within the mapping.
    fn pointer(&self, offset: usize, len: usize) -> *mut u8 {
        let is_inside = offset.checked_add(len).is_some_and(|end| end <= self.len);
        assert!(is_inside, "{len} bytes at {offset:#x} are outside of a mapping of {:#x}", self.len);
        // SAFETY: the offset is within the mapping, as checked above.
        unsafe { self.start.as_ptr().add(offset) }
    }

    /// Returns the pointer to the 32-bit word at the offset. Panics when it is not aligned.
    fn word(&self, offset: usize) -> *mut u32 {
        assert!(offset.is_multiple_of(size_of::<u32>()), "the word at {offset:#x} is not aligned");
        self.pointer(offset, size_of::<u32>()).cast()
    }

    /// Reads a 32-bit word with one access.
    pub(crate) fn read32(&self, offset: usize) -> u32 {
        // SAFETY: `word` has checked the bounds and the alignment; the mapping lives as long as `self`.
        unsafe { self.word(offset).read_volatile() }
    }

    /// Writes a 32-bit word with one access. Panics when the mapping is read-only.
    pub(crate) fn write32(&self, offset: usize, value: u32) {
        assert!(self.writable, "the mapping is read-only");
        // SAFETY: as in `read32`; the mapping is writable, and nobody has a reference to the memory.
        unsafe { self.word(offset).write_volatile(value) }
    }

    /// Copies bytes out of the mapping.
    pub(crate) fn read(&self, offset: usize, out: &mut [u8]) {
        let start = self.pointer(offset, out.len());
        for (index, byte) in out.iter_mut().enumerate() {
            // SAFETY: `pointer` has checked the whole range.
            *byte = unsafe { start.add(index).read_volatile() };
        }
    }

    /// Copies bytes into the mapping. Panics when it is read-only.
    pub(crate) fn write(&self, offset: usize, bytes: &[u8]) {
        assert!(self.writable, "the mapping is read-only");
        let start = self.pointer(offset, bytes.len());
        for (index, byte) in bytes.iter().enumerate() {
            // SAFETY: `pointer` has checked the whole range; the mapping is writable, and nobody has a reference to the
            // memory.
            unsafe { start.add(index).write_volatile(*byte) };
        }
    }
}

impl Drop for Mapping {
    fn drop(&mut self) {
        // SAFETY: the range is the one mmap has returned, and no pointer to it outlives `self`.
        unsafe { munmap(self.start.as_ptr().cast(), self.len) };
    }
}

#[cfg(test)]
mod tests {
    use std::fs::File;
    use std::{env, io};

    use super::{
        IocEcho, Mapping, SgDirection, echo_answer, flash_info_ioctl, flash_read_ioctl, flash_switch_bank_ioctl,
        flash_write_sector_ioctl, sg_io, target_list_ioctl, target_reset_ioctl,
    };

    const ENOTTY: i32 = 25;

    #[test]
    fn a_damaged_echo_keeps_the_answer_of_the_firmware() {
        let error = |errno| Err(io::Error::from_raw_os_error(errno));
        let request = IocEcho { fw_detail: 7, crc32: 0x1234_5678, ..IocEcho::default() };
        assert_eq!(echo_answer(Ok(0), &request).unwrap(), ((0, 7), 0x1234_5678, false));
        assert_eq!(echo_answer(error(5), &request).unwrap(), ((0, 7), 0x1234_5678, true));
        // Another error comes before the structure is filled, and so does EIO of a command without a completion.
        assert_eq!(echo_answer(error(19), &request).unwrap_err().raw_os_error(), Some(19));
        assert_eq!(echo_answer(error(5), &IocEcho::default()).unwrap_err().raw_os_error(), Some(5));
    }

    #[test]
    fn a_file_that_is_no_device_of_the_module_takes_no_command_of_the_flash() {
        let file = File::open("/dev/null").unwrap();
        let mut data = [0x5a; 4];
        let mut target_buf = [0xa5; 16];
        let errors = [
            flash_info_ioctl(&file).unwrap_err(),
            flash_read_ioctl(&file, 0, &mut data).unwrap_err(),
            flash_write_sector_ioctl(&file, 0x1_0000, &[0; 0x1_0000]).unwrap_err(),
            flash_switch_bank_ioctl(&file, 1, *b"SWB").unwrap_err(),
            target_list_ioctl(&file, &mut target_buf).unwrap_err(),
            target_reset_ioctl(&file, 8, 2).unwrap_err(),
        ];
        assert_eq!(errors.map(|error| error.raw_os_error()), [Some(ENOTTY); 6]);
        assert_eq!(data, [0x5a; 4]);
        assert_eq!(target_buf, [0xa5; 16]);
    }

    #[test]
    fn a_file_that_is_no_scsi_device_takes_no_command() {
        let file = File::open("/dev/null").unwrap();
        let mut data = [0x5a; 4];
        for direction in [SgDirection::None, SgDirection::ToDev(&[1, 2]), SgDirection::FromDev(&mut data)] {
            let error = sg_io(&file, &[0; 10], direction, &mut [0; 64], 1000).unwrap_err();
            assert_eq!(error.raw_os_error(), Some(ENOTTY));
        }
        assert_eq!(data, [0x5a; 4]);
        assert_eq!(sg_io(&file, &[0; 256], SgDirection::None, &mut [], 1000).unwrap_err().raw_os_error(), None);
    }

    #[test]
    fn a_mapping_has_whole_pages_of_zeros_and_keeps_what_is_written() {
        let memory = Mapping::anonymous(5000).unwrap();
        assert_eq!((memory.len(), memory.read32(8188)), (8192, 0));

        memory.write(4094, &[1, 2, 3, 4]);
        memory.write32(8, 0x1122_3344);
        let mut bytes = [0; 6];
        memory.read(4093, &mut bytes);
        assert_eq!(bytes, [0, 1, 2, 3, 4, 0]);
        memory.read(7, &mut bytes);
        assert_eq!(bytes, [0, 0x44, 0x33, 0x22, 0x11, 0]);
    }

    /// A file that is open only for reading cannot be mapped for writing, so the mapping asks the kernel for no more
    /// than it needs.
    #[test]
    fn a_read_only_mapping_needs_no_right_to_write() {
        const EACCES: i32 = 13;
        let file = File::open(env::current_exe().unwrap()).unwrap();
        let mut magic = [0; 4];
        Mapping::of_file(&file, 4096, false).unwrap().read(0, &mut magic);
        assert_eq!(&magic, b"\x7fELF");
        assert_eq!(Mapping::of_file(&file, 4096, true).unwrap_err().raw_os_error(), Some(EACCES));
    }

    #[test]
    #[should_panic(expected = "the mapping is read-only")]
    fn a_word_is_not_written_to_a_read_only_mapping() {
        Mapping::of_file(&File::open("/dev/zero").unwrap(), 4096, false).unwrap().write32(0, 1);
    }

    #[test]
    #[should_panic(expected = "the mapping is read-only")]
    fn bytes_are_not_written_to_a_read_only_mapping() {
        Mapping::of_file(&File::open("/dev/zero").unwrap(), 4096, false).unwrap().write(0, &[1]);
    }

    #[test]
    #[should_panic(expected = "outside of a mapping")]
    fn an_access_past_the_end_is_refused() {
        Mapping::anonymous(4096).unwrap().write(4095, &[1, 2]);
    }

    #[test]
    #[should_panic(expected = "is not aligned")]
    fn a_word_across_the_alignment_is_refused() {
        Mapping::anonymous(4096).unwrap().read32(2);
    }
}
