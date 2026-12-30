//! The access to the card: its BAR0 and memory both sides see. [`VfioDevice`] is a real card with DMA, and
//! [`SysfsBarDevice`] is one without it, but also without the reset and the change of power that `vfio-pci` makes.

#[cfg(test)]
pub(crate) mod mock;
#[cfg(test)]
mod tests;

use std::ffi::CString;
use std::fmt;
use std::fs::{self, File, OpenOptions};
use std::io::{self, ErrorKind};
use std::os::unix::fs::FileExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{Ordering, fence};
use std::thread;
use std::time::Duration;

use crate::args::{BusResetPolicy, PciAddress};
use crate::sys::{self, Mapping, Region};

/// Where the kernel mounts sysfs.
const SYSFS: &str = "/sys";

/// The offset of the register Command in the config space.
const PCI_COMMAND: u64 = 0x04;
const PCI_COMMAND_MEMORY: u16 = 1 << 1;
const PCI_COMMAND_MASTER: u16 = 1 << 2;

/// The addresses the card gets for its DMA: above the first MiB and below the window of MSI at `0xfee0_0000`.
const IOVA_START: u64 = 0x0010_0000;
const IOVA_END: u64 = 0xfee0_0000;

/// What has failed, and why.
#[derive(Debug)]
pub(crate) struct TransportError {
    action: String,
    reason: io::Error,
}

impl fmt::Display for TransportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.action, self.reason)
    }
}

impl std::error::Error for TransportError {}

/// Returns the function that adds to a reason what has failed.
pub(crate) fn failed(action: impl Into<String>) -> impl FnOnce(io::Error) -> TransportError {
    move |reason| TransportError { action: action.into(), reason }
}

/// Returns the error of a refusal of our own.
fn refused(action: impl Into<String>, reason: impl Into<String>) -> TransportError {
    TransportError { action: action.into(), reason: io::Error::other(reason.into()) }
}

/// Returns the directory of the card in sysfs.
fn card_directory(sysfs: &Path, address: &PciAddress) -> PathBuf {
    sysfs.join("bus/pci/devices").join(address.as_str())
}

/// A buffer of DMA. The transport that has allocated it owns the memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct DmaBuffer {
    index: usize,
    iova: u64,
}

impl DmaBuffer {
    /// Returns the address of the buffer for the card, a multiple of the page.
    pub(crate) const fn iova(self) -> u64 {
        self.iova
    }
}

/// The access of the client to a card.
///
/// An offset outside of the BAR or of a buffer is an error of the caller, and the method panics.
pub(crate) trait BarTransport {
    /// Returns the length of BAR0 in bytes.
    fn bar_len(&self) -> u64;

    /// Reads a word of BAR0.
    fn read32(&mut self, offset: u32) -> u32;

    /// Writes a word of BAR0. The card sees everything written to the buffers before.
    fn write32(&mut self, offset: u32, value: u32);

    /// Lets the card reach the memory of the host. Until then nothing of the config space is changed.
    fn enable_dma(&mut self) -> Result<(), TransportError>;

    /// Allocates a buffer of zeros, which lives as long as the transport.
    fn alloc_dma(&mut self, len: usize) -> Result<DmaBuffer, TransportError>;

    /// Copies bytes out of a buffer. What is read by a later call is not older than these bytes.
    fn read_dma(&self, buffer: DmaBuffer, offset: usize, out: &mut [u8]);

    /// Copies bytes into a buffer.
    fn write_dma(&mut self, buffer: DmaBuffer, offset: usize, bytes: &[u8]);

    /// Waits between two reads of a state that the card changes.
    fn pause(&mut self, time: Duration);
}

/// A card that belongs to `vfio-pci`.
#[derive(Debug)]
pub(crate) struct VfioDevice {
    bar: Mapping,
    config: Region,
    buffers: Vec<(u64, Mapping)>,
    next_iova: u64,
    is_dma_enabled: bool,
    device: File,
    // The kernel keeps the device usable only while the group is open.
    _group: File,
    container: File,
}

impl VfioDevice {
    /// Opens the card of the IOMMU group and maps its BAR0.
    ///
    /// # Errors
    ///
    /// [`TransportError`] of the step that has failed. The check of the reset and of D3hot comes first: when it refuses
    /// the card, no file of VFIO has been opened.
    pub(crate) fn open(group: u32, address: &PciAddress, bus_reset: BusResetPolicy) -> Result<Self, TransportError> {
        check_vfio_safety(address, bus_reset)?;
        let container = open_file("/dev/vfio/vfio")?;
        let version = sys::api_version(&container).map_err(failed("VFIO version"))?;
        if version != sys::API_VERSION {
            return Err(failed("VFIO version")(io::Error::other(format!("{version} is not supported"))));
        }
        if !sys::has_type1_iommu(&container).map_err(failed("IOMMU check"))? {
            return Err(failed("IOMMU check")(io::Error::other("kernel lacks Type 1 IOMMU support")));
        }

        let group_file = open_file(&format!("/dev/vfio/{group}"))?;
        if !sys::is_group_viable(&group_file).map_err(failed("group status"))? {
            let reason = io::Error::other("not all devices in the group are bound to vfio-pci");
            return Err(failed(format!("group {group}"))(reason));
        }
        sys::set_container(&group_file, &container).map_err(failed("attaching group to container"))?;
        sys::set_type1_iommu(&container).map_err(failed("enabling IOMMU"))?;

        let name = CString::new(address.as_str()).map_err(|error| failed("PCI address")(error.into()))?;
        let action = format!("opening {} in group {group}", address.as_str());
        let device = sys::open_device(&group_file, &name).map_err(failed(action))?;
        let config = sys::region(&device, sys::REGION_CONFIG).map_err(failed("config space"))?;
        let bar0 = sys::region(&device, sys::REGION_BAR0).map_err(failed("BAR0"))?;
        if !bar0.can_map || bar0.size == 0 {
            return Err(failed("BAR0")(io::Error::other("region is not mappable")));
        }
        // An access to a BAR that is switched off would end the process with SIGBUS.
        update_command(&device, &config, PCI_COMMAND_MEMORY, 0).map_err(failed("enabling BAR memory"))?;
        let bar = Mapping::of_region(&device, &bar0).map_err(failed("mapping BAR0"))?;

        Ok(Self {
            bar,
            config,
            buffers: Vec::new(),
            next_iova: IOVA_START,
            is_dma_enabled: false,
            device,
            _group: group_file,
            container,
        })
    }
}

/// Refuses a card that `vfio-pci` would put to D3hot or reset through its bus: on some hosts either hangs the root port
/// until the power is off.
fn check_vfio_safety(address: &PciAddress, bus_reset: BusResetPolicy) -> Result<(), TransportError> {
    check_vfio_safety_in(Path::new(SYSFS), address, bus_reset)
}

fn check_vfio_safety_in(sysfs: &Path, address: &PciAddress, bus_reset: BusResetPolicy) -> Result<(), TransportError> {
    let idle_d3 = read_attribute(&sysfs.join("module/vfio_pci/parameters/disable_idle_d3"))?;
    if let Some(value) = idle_d3
        && !matches!(value.trim(), "Y" | "1")
    {
        return Err(refused(
            "vfio-pci check",
            "disable_idle_d3 is off, so the kernel puts an idle card into D3hot, while PM8011 lacks PME from D3hot \
             (PME(D3hot-)) and reset on exit (NoSoftRst+); unbind the card and reload the module: \
             sudo modprobe -r vfio-pci && sudo modprobe vfio-pci disable_idle_d3=1",
        ));
    }

    if bus_reset == BusResetPolicy::Allow {
        return Ok(());
    }
    let Some(methods) = read_attribute(&card_directory(sysfs, address).join("reset_method"))? else {
        return Ok(());
    };
    let methods: Vec<&str> = methods.split_whitespace().collect();
    let cause = if methods.is_empty() {
        "reset_method is empty, yet Linux 6.12 still performs a Secondary Bus Reset on close: \
         vfio_pci_core_disable() calls pci_reset_bus()"
    } else if methods.contains(&"bus") {
        "reset_method includes bus: the kernel performs a Secondary Bus Reset on open and close"
    } else {
        return Ok(());
    };
    let address = address.as_str();
    Err(refused(
        format!("reset check for {address}"),
        format!(
            "{cause}. On some hosts this locks up the PCIe root port until power-cycled. Without DMA: \
             pm8011-vfio bar0 {address} <probe|read-log|emergency-switch-bank>; with DMA: use the pm8011_hba.ko \
             kernel module; if this host is known to survive bus resets: --allow-bus-reset"
        ),
    ))
}

/// Returns the text of a file of sysfs, `None` when the kernel does not have it.
fn read_attribute(path: &Path) -> Result<Option<String>, TransportError> {
    match fs::read_to_string(path) {
        Ok(text) => Ok(Some(text)),
        Err(error) if error.kind() == ErrorKind::NotFound => Ok(None),
        Err(error) => Err(failed(format!("reading {}", path.display()))(error)),
    }
}

fn open_file(path: &str) -> Result<File, TransportError> {
    OpenOptions::new().read(true).write(true).open(path).map_err(failed(format!("opening {path}")))
}

/// Sets and clears bits of the register Command; writes nothing when they have their values already.
fn update_command(device: &File, config: &Region, set: u16, clear: u16) -> io::Result<()> {
    let mut raw = [0; 2];
    device.read_exact_at(&mut raw, config.offset + PCI_COMMAND)?;
    let old = u16::from_le_bytes(raw);
    let new = (old | set) & !clear;
    if new == old { Ok(()) } else { device.write_all_at(&new.to_le_bytes(), config.offset + PCI_COMMAND) }
}

impl BarTransport for VfioDevice {
    fn bar_len(&self) -> u64 {
        self.bar.len() as u64
    }

    fn read32(&mut self, offset: u32) -> u32 {
        self.bar.read32(offset as usize)
    }

    fn write32(&mut self, offset: u32, value: u32) {
        fence(Ordering::SeqCst);
        self.bar.write32(offset as usize, value);
    }

    fn enable_dma(&mut self) -> Result<(), TransportError> {
        self.is_dma_enabled = true;
        update_command(&self.device, &self.config, PCI_COMMAND_MASTER, 0).map_err(failed("enabling bus master"))
    }

    fn alloc_dma(&mut self, len: usize) -> Result<DmaBuffer, TransportError> {
        let action = format!("DMA buffer of {len} bytes");
        let memory = Mapping::anonymous(len).map_err(failed(action.clone()))?;
        let iova = self.next_iova;
        let Some(end) = iova.checked_add(memory.len() as u64).filter(|end| *end <= IOVA_END) else {
            return Err(failed(action)(io::Error::other("out of IOVA addresses below 4 GiB")));
        };
        sys::map_dma(&self.container, &memory, iova).map_err(failed(action))?;
        self.next_iova = end;
        self.buffers.push((iova, memory));
        Ok(DmaBuffer { index: self.buffers.len() - 1, iova })
    }

    fn read_dma(&self, buffer: DmaBuffer, offset: usize, out: &mut [u8]) {
        self.buffers[buffer.index].1.read(offset, out);
        fence(Ordering::SeqCst);
    }

    fn write_dma(&mut self, buffer: DmaBuffer, offset: usize, bytes: &[u8]) {
        self.buffers[buffer.index].1.write(offset, bytes);
    }

    fn pause(&mut self, time: Duration) {
        thread::sleep(time);
    }
}

impl Drop for VfioDevice {
    fn drop(&mut self) {
        // A failure here has nobody to handle it, and the kernel does the same when the files are closed.
        if self.is_dma_enabled {
            let _ = update_command(&self.device, &self.config, 0, PCI_COMMAND_MASTER);
        }
        for (iova, memory) in &self.buffers {
            let _ = sys::unmap_dma(&self.container, *iova, memory.len());
        }
    }
}

/// A card whose BAR0 is mapped through `resource0` of sysfs: no DMA, no driver, no reset and no change of the power
/// state.
#[derive(Debug)]
pub(crate) struct SysfsBarDevice {
    bar: Mapping,
}

impl SysfsBarDevice {
    /// Maps BAR0 of the card; without `writable` a write to a register panics.
    ///
    /// # Errors
    ///
    /// [`TransportError`] when the memory of the card is switched off in the register Command, which is not changed
    /// here, or when a file of sysfs does not open.
    pub(crate) fn open(address: &PciAddress, writable: bool) -> Result<Self, TransportError> {
        Self::open_in(Path::new(SYSFS), address, writable)
    }

    fn open_in(sysfs: &Path, address: &PciAddress, writable: bool) -> Result<Self, TransportError> {
        let directory = card_directory(sysfs, address);
        let config = directory.join("config");
        let mut command = [0; 2];
        File::open(&config)
            .and_then(|file| file.read_exact_at(&mut command, PCI_COMMAND))
            .map_err(failed(format!("reading {}", config.display())))?;
        // An access to a BAR that is switched off reads all ones or ends the process with SIGBUS.
        if u16::from_le_bytes(command) & PCI_COMMAND_MEMORY == 0 {
            return Err(refused(address.as_str(), "BAR0 memory decoding is disabled in PCI Command"));
        }

        let path = directory.join("resource0");
        let action = || format!("mapping {}", path.display());
        let file = OpenOptions::new().read(true).write(writable).open(&path).map_err(failed(action()))?;
        let len = file.metadata().map_err(failed(action()))?.len();
        if len == 0 {
            return Err(refused(action(), "file is empty"));
        }
        let len = usize::try_from(len).map_err(|error| refused(action(), error.to_string()))?;
        let bar = Mapping::of_file(&file, len, writable).map_err(failed(action()))?;
        Ok(Self { bar })
    }
}

/// Returns the error of every request for DMA to a [`SysfsBarDevice`].
fn no_dma() -> TransportError {
    refused("DMA", "direct BAR0 access does not support DMA")
}

impl BarTransport for SysfsBarDevice {
    fn bar_len(&self) -> u64 {
        self.bar.len() as u64
    }

    fn read32(&mut self, offset: u32) -> u32 {
        self.bar.read32(offset as usize)
    }

    fn write32(&mut self, offset: u32, value: u32) {
        fence(Ordering::SeqCst);
        self.bar.write32(offset as usize, value);
    }

    fn enable_dma(&mut self) -> Result<(), TransportError> {
        Err(no_dma())
    }

    fn alloc_dma(&mut self, _len: usize) -> Result<DmaBuffer, TransportError> {
        Err(no_dma())
    }

    fn read_dma(&self, _buffer: DmaBuffer, _offset: usize, _out: &mut [u8]) {
        unreachable!("direct BAR0 transport allocates no DMA buffers")
    }

    fn write_dma(&mut self, _buffer: DmaBuffer, _offset: usize, _bytes: &[u8]) {
        unreachable!("direct BAR0 transport allocates no DMA buffers")
    }

    fn pause(&mut self, time: Duration) {
        thread::sleep(time);
    }
}
