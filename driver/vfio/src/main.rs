//! The userspace bench of a card: one command to the firmware PM8011-HBA, over VFIO or straight through BAR0 without a
//! kernel driver, or through the module `pm8011_hba`; or the read and the write of the flash of a card with the stock
//! firmware over SCSI generic.
//!
//! The specification of the protocol is `docs/protocol.md`; how to give a card to VFIO is in `driver/README.md`, and
//! flashing/recovery guides are in `docs/getting-started.md` and `docs/recovery.md`.

mod args;
mod bmic;
mod card_command;
mod client;
mod flash_command;
mod kernel_device;
#[allow(unsafe_code)]
mod sys;
mod transport;

use std::env;
use std::io::{self, Write};
use std::path::Path;
use std::process::ExitCode;

use pm8011_proto::board::BoardId;
use pm8011_proto::cfg::{Capabilities, CfgTable, FwVersion, IdentifyData};
use pm8011_proto::flash::FlashBank;
use pm8011_proto::regs::FwState;
use pm8011_proto::sas::{DfeState, LinkState, MAX_PHYS, NO_DLEV, NO_PORT, PhyAction, PhyInfoEntry, PhyInfoTable};

use crate::args::{Action, Args, Bar0Command, Command, Invocation, PciAddress, USAGE};
use crate::bmic::EmbeddedPolicy;
use crate::card_command::{
    CardError, describe_flash, describe_protocol, describe_rate, describe_target_list, print, read_flash,
    read_microcode, start, update_inactive,
};
use crate::client::{CardBackend, Client, ClientError, FirmwareLog, Session, TargetId, printable, switch_bank_checked};
use crate::kernel_device::KernelDevice;
use crate::transport::{BarTransport, SysfsBarDevice, VfioDevice};

/// The exit code after a failure of the card, of the access to it, of a file or of the output.
const EXIT_FAILURE: u8 = 1;
/// The exit code after a wrong command line.
const EXIT_USAGE: u8 = 2;

fn main() -> ExitCode {
    let invocation = match Invocation::parse(env::args_os().skip(1)) {
        Ok(invocation) => invocation,
        Err(error) => {
            eprintln!("pm8011-vfio: {error}\n\n{USAGE}");
            return ExitCode::from(EXIT_USAGE);
        }
    };
    match execute(&invocation) {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("pm8011-vfio: {message}");
            ExitCode::from(EXIT_FAILURE)
        }
    }
}

/// Does what the human asks for and prints the result. The error is the message for the human.
fn execute(invocation: &Invocation) -> Result<(), String> {
    let mut out = io::stdout();
    match invocation {
        Invocation::Card(_) if cfg!(not(target_arch = "x86_64")) => {
            Err("vfio-pci commands are only supported on x86_64".to_owned())
        }
        Invocation::Card(args) => run_on_card(args, &mut out).map_err(|error| error.to_string()),
        Invocation::Bar0 { address, command } => {
            run_on_bar0(address, *command, &mut out).map_err(|error| error.to_string())
        }
        Invocation::Kernel { device, command } => {
            run(Module(device), command, &mut out).map_err(|error| error.to_string())
        }
        Invocation::BmicDump { device, output } => flash_command::open(device)
            .and_then(|mut device| flash_command::dump(&mut device, output, &mut out))
            .map_err(|error| error.to_string()),
        Invocation::BmicFlash { device, image, ila, embedded } => {
            flash_command::flash_path(device, image, *ila, *embedded, &mut out).map_err(|error| error.to_string())
        }
    }
}

fn run_on_card(args: &Args, out: &mut impl Write) -> Result<(), CardError> {
    let transport = VfioDevice::open(args.group, &args.address, args.bus_reset)?;
    run(Direct { transport, pci_bdf: args.address.as_str() }, &args.command, out)
}

fn run_on_bar0(address: &PciAddress, command: Bar0Command, out: &mut impl Write) -> Result<(), CardError> {
    let transport = SysfsBarDevice::open(address, command.needs_write())?;
    run(Direct { transport, pci_bdf: address.as_str() }, &Command::from(command), out)
}

/// A way to a card. Here is what every way does by itself, [`run`] does the rest.
trait CardAccess {
    /// The card with a working queue.
    type Backend: CardBackend;

    /// Returns the text about the card.
    fn probe(self) -> Result<String, CardError>;

    /// Returns the text of the log.
    fn read_log(self) -> Result<String, CardError>;

    /// Chooses the bank without a queue: the firmware may have stopped because its DMA does not work. Returns the state
    /// of the firmware.
    fn emergency_switch_bank(self, bank: FlashBank, embedded: EmbeddedPolicy) -> Result<u32, CardError>;

    /// Gives the card for the commands of the queue.
    fn open(self) -> Result<Self::Backend, CardError>;
}

/// The card itself, without a driver of the kernel.
struct Direct<'a, T> {
    transport: T,
    pci_bdf: &'a str,
}

impl<T: BarTransport> Direct<'_, T> {
    fn client(self) -> Result<Client<T>, ClientError> {
        Ok(Client::probe(self.transport)?.with_pci_bdf(self.pci_bdf))
    }
}

impl<T: BarTransport> CardAccess for Direct<'_, T> {
    type Backend = Session<T>;

    fn probe(self) -> Result<String, CardError> {
        let mut client = self.client()?;
        let state = client.state();
        Ok(describe_card(client.table(), state))
    }

    /// The probe would wait for a firmware that has stopped during the boot.
    fn read_log(mut self) -> Result<String, CardError> {
        Ok(describe_log(&FirmwareLog::read(&mut self.transport)?))
    }

    fn emergency_switch_bank(self, bank: FlashBank, embedded: EmbeddedPolicy) -> Result<u32, CardError> {
        Ok(self.client()?.emergency_switch_bank(bank, embedded)?)
    }

    fn open(self) -> Result<Session<T>, CardError> {
        Ok(start(self.client()?)?)
    }
}

/// The card of the module `pm8011_hba`, by its character device.
struct Module<'a>(&'a Path);

impl CardAccess for Module<'_> {
    type Backend = KernelDevice;

    fn probe(self) -> Result<String, CardError> {
        let info = self.open()?.info()?;
        let state = match info.state {
            0 => "running",
            1 => "stopped after fault",
            2 => "failed to start; only probe, read-log and emergency-switch-bank are available",
            _ => "disconnected",
        };
        let card = describe_card(&CfgTable::from_bytes(&info.cfg_table), FwState::from_raw(info.scratchpad));
        Ok(format!("Driver:       {state}, {}-bit DMA\n{card}", info.dma_mask_bits))
    }

    fn read_log(self) -> Result<String, CardError> {
        let (log, is_overwritten) = self.open()?.read_log()?;
        let mark =
            if is_overwritten { "*** firmware wrote to log while reading; text may be incomplete ***\n" } else { "" };
        Ok(format!("{mark}{}", describe_log(&log)))
    }

    fn emergency_switch_bank(self, bank: FlashBank, embedded: EmbeddedPolicy) -> Result<u32, CardError> {
        Ok(self.open()?.emergency_switch_bank(bank, embedded)?)
    }

    fn open(self) -> Result<KernelDevice, CardError> {
        Ok(KernelDevice::open(self.0)?)
    }
}

/// Runs the command on the card and prints its result.
fn run(access: impl CardAccess, command: &Command, out: &mut impl Write) -> Result<(), CardError> {
    match command {
        Command::Probe => print(out, &access.probe()?),
        Command::ReadLog => print(out, &access.read_log()?),
        Command::Run(action) => print(out, &run_action(&mut access.open()?, *action)?),
        Command::LoadWcs(path) => {
            let microcode = read_microcode(path)?;
            let report = access.open()?.load_wcs(&microcode)?;
            let capabilities = describe_capabilities(report.capabilities);
            print(out, &format!("LOAD_WCS: CRC-32 {:#010x}\nCapabilities: {capabilities}\n", report.crc))
        }
        Command::FlashRead { range, output } => read_flash(|| access.open(), *range, output, out),
        Command::FlashSwitchBank { bank, embedded } => {
            switch_bank_checked(&mut access.open()?, *bank, *embedded)?;
            print(out, &describe_choice(*bank))
        }
        Command::FlashUpdateInactive { image, embedded } => update_inactive(|| access.open(), image, *embedded, out),
        Command::EmergencySwitchBank { bank, embedded } => {
            let fw_state = access.emergency_switch_bank(*bank, *embedded)?;
            print(out, &describe_emergency_choice(*bank, fw_state))
        }
    }
}

/// Runs the command in the queue and returns the text to print.
fn run_action(session: &mut impl CardBackend, action: Action) -> Result<String, ClientError> {
    Ok(match action {
        Action::Identify => describe_controller(&session.identify()?),
        Action::EchoDma(len) => {
            let report = session.echo_dma(len)?;
            format!("ECHO_DMA: {} bytes, CRC-32 {:#010x}, data matched\n", report.len, report.crc)
        }
        Action::PhyInfo => {
            let has_dfe = session.capabilities()?.contains(Capabilities::DFE);
            describe_phys(&session.phy_info()?, has_dfe)
        }
        Action::PhyReset(phy) => {
            session.phy_control(phy, PhyAction::HardReset, 0)?;
            format!("PHY {phy}: HARD_RESET completed; check link state with phy-info\n")
        }
        Action::PhyControl { phy, action, rate_mask } => {
            session.phy_control(phy, action, rate_mask)?;
            format!("PHY {phy}: {action:?} (rate_mask {rate_mask:#04x}) completed; check link state with phy-info\n")
        }
        Action::TargetList => describe_target_list(&session.target_list()?),
        Action::TargetReset { handle, action } => {
            session.target_reset(handle, action)?;
            format!("Target {handle}: {action:?} completed\n")
        }
        Action::SatIdentify(target) => {
            let disk = session.sat_identify(target)?;
            let (model, serial, firmware, sectors) = (disk.model, disk.serial, disk.firmware, disk.sectors);
            let label = target_label(target);
            format!("{label}: SATA {model}, serial {serial}, firmware {firmware}, {sectors} sectors\n")
        }
        Action::ScsiInquiry(target) => {
            let disk = session.scsi_inquiry(target)?;
            let (vendor, product, revision, kind) = (disk.vendor, disk.product, disk.revision, disk.device_type);
            let label = target_label(target);
            format!("{label}: SAS {vendor} {product}, firmware {revision}, device type {kind:#04x}\n")
        }
        Action::FlashInfo => describe_flash(&session.flash_info()?),
    })
}

fn target_label(target: TargetId) -> String {
    if target.is_phy() { format!("PHY {target}") } else { format!("Target {target}") }
}

fn describe_choice(bank: FlashBank) -> String {
    format!("Bank {} selected for next start\n", bank as u8)
}

fn describe_emergency_choice(bank: FlashBank, fw_state: u32) -> String {
    format!("Bank {} selected for next start (fw_state {fw_state:#010x})\n", bank as u8)
}

/// Returns the log with a mark of how the firmware has stopped.
fn describe_log(log: &FirmwareLog) -> String {
    let mark = match (log.has_panic, log.has_exception) {
        (false, false) => "",
        (true, false) => "*** PANIC: firmware halted ***\n",
        (false, true) => "*** EXCEPTION: firmware halted ***\n",
        (true, true) => "*** PANIC, EXCEPTION: firmware halted ***\n",
    };
    let end = if log.text.is_empty() || log.text.ends_with('\n') { "" } else { "\n" };
    format!("{mark}{}{end}", log.text)
}

fn describe_version(raw: u32) -> String {
    let version = FwVersion::from_raw(raw);
    format!("{}.{}.{}", version.major, version.minor, version.patch)
}

fn describe_capabilities(raw: u64) -> String {
    let names: Vec<&str> = [
        (Capabilities::DMA_64BIT, "DMA_64BIT"),
        (Capabilities::MSIX, "MSIX"),
        (Capabilities::ECHO_DMA, "ECHO_DMA"),
        (Capabilities::SAS_STP, "SAS_STP"),
        (Capabilities::SAS_SSP, "SAS_SSP"),
        (Capabilities::NCQ, "NCQ"),
        (Capabilities::SMP, "SMP"),
        (Capabilities::LOG_RING, "LOG_RING"),
        (Capabilities::LOAD_WCS, "LOAD_WCS"),
        (Capabilities::FLASH_OPS, "FLASH_OPS"),
        (Capabilities::EMERGENCY_BANK_SWITCH, "EMERGENCY_BANK_SWITCH"),
        (Capabilities::AEN, "AEN"),
        (Capabilities::EXPANDER, "EXPANDER"),
        (Capabilities::DFE, "DFE"),
    ]
    .into_iter()
    .filter(|(capability, _)| Capabilities::from_raw(raw).contains(*capability))
    .map(|(_, name)| name)
    .collect();
    format!("{raw:#x} {}", names.join(" "))
}

fn describe_card(table: &CfgTable, state: Option<FwState>) -> String {
    let state = state.map_or_else(|| "unknown".to_owned(), |state| format!("{state:?}"));
    let board = BoardId::from_subsys_device(table.subsys_device).as_str();
    [
        format!("Firmware:     PM8011-HBA {}\n", describe_version(table.fw_version)),
        format!("Protocol:     {}.{}\n", table.proto_major, table.proto_minor),
        format!("State:        {state}, last_error {}\n", table.last_error),
        format!("Board:        {board} ({:04x}:{:04x})\n", table.subsys_vendor, table.subsys_device),
        format!("Capabilities: {}\n", describe_capabilities(table.capabilities)),
        format!("Queues:       up to {}, max depth {}\n", table.max_queues, table.max_queue_depth),
        format!("Max transfer: {} bytes\n", table.max_transfer_bytes),
        format!("Heartbeat:    {}\n", table.heartbeat),
    ]
    .concat()
}

fn describe_controller(data: &IdentifyData) -> String {
    [
        format!("Model:        {}\n", printable(&data.model)),
        format!("Firmware:     {}, build {}\n", describe_version(data.fw_version), printable(&data.fw_build)),
        format!("Protocol:     {}.{}\n", data.proto_major, data.proto_minor),
        format!("Capabilities: {}\n", describe_capabilities(data.capabilities)),
        format!("DDR2:         {} MiB\n", data.ddr_size_mib),
        format!("SAS WWN:      {:016x}\n", data.sas_wwn),
        format!("PHY:          present {:#04x}, enabled {:#04x}\n", data.phy_present_mask, data.phy_enabled_mask),
    ]
    .concat()
}

/// Returns the state of the receiver and its parameters, if it has any: all of them, as a tap of 0 is a value too. An
/// idle receiver has none: what is left in the fields is of an earlier adaptation. The module prints the same in
/// `phy_info` of sysfs.
fn describe_dfe(phy: &PhyInfoEntry, has_dfe: bool) -> String {
    if !has_dfe {
        return "-".to_owned();
    }
    let state = match DfeState::from_raw(phy.dfe_state) {
        Some(DfeState::Idle) => return "idle".to_owned(),
        Some(DfeState::Armed6g) => "armed",
        Some(DfeState::CtlePhase) => "ctle",
        Some(DfeState::SatRecovery) => "sat",
        Some(DfeState::NormalSettle) => "settle",
        Some(DfeState::Done) => "done",
        None => "?",
    };
    let (gain, pi, h1, h2) = (phy.dfe_ctle_gain, phy.dfe_pi_offset, phy.dfe_h1, phy.dfe_h2);
    if (gain, pi, h1, h2) == (0, 0, 0, 0) && matches!(phy.dfe_dlev, 0 | NO_DLEV) {
        return state.to_owned();
    }
    let dlev = if phy.dfe_dlev == NO_DLEV { "-".to_owned() } else { phy.dfe_dlev.to_string() };
    format!("{state} ctle={gain:#04x} pi={pi} dlev={dlev} h1={h1} h2={h2}")
}

fn describe_phys(table: &PhyInfoTable, has_dfe: bool) -> String {
    let mut text =
        "phy link     rate protocol handle port mask sas_address      invalid disparity sync reset dfe\n".to_owned();
    for phy in &table.entries {
        let link = match LinkState::from_raw(phy.link_state) {
            Some(LinkState::Disabled) => "disabled",
            Some(LinkState::Down) => "down",
            Some(LinkState::Up) => "up",
            None => "?",
        };
        let (rate, protocol) = (describe_rate(phy.link_rate), describe_protocol(phy.protocol));
        let port = if phy.port_id != NO_PORT && usize::from(phy.port_id) < MAX_PHYS && phy.port_phy_mask != 0 {
            phy.port_id.to_string()
        } else {
            "-".to_owned()
        };
        let mask = if phy.port_phy_mask != 0 { format!("0x{:02x}", phy.port_phy_mask) } else { "-".to_owned() };
        let (handle, address) = (phy.itct_handle, phy.attached_sas_addr);
        let device = format!("{link:<8} {rate:<4} {protocol:<8} {handle:04x}   {port:<4} {mask:<4} {address:016x}");
        let (invalid, disparity) = (phy.invalid_dword_count, phy.running_disparity_count);
        let (sync, reset) = (phy.loss_of_sync_count, phy.phy_reset_failed_count);
        let dfe = describe_dfe(phy, has_dfe);
        text += &format!("{:<3} {device} {invalid:<7} {disparity:<9} {sync:<4} {reset:<5} {dfe}\n", phy.phy_id);
    }
    text
}

#[cfg(test)]
mod tests {
    use std::path::{Path, PathBuf};
    use std::{env, fs, process};

    use pm8011_proto::cfg::Capabilities;
    use pm8011_proto::flash::FlashBank;
    use pm8011_proto::sas::{PhyInfoEntry, TargetResetAction};

    use super::{Action, CardError, Command, Direct, Module, describe_dfe};
    use crate::bmic::EmbeddedPolicy;
    use crate::client::{PhyId, TargetHandle, TargetId};
    use crate::transport::mock::{Fault, MockDevice};

    fn run(device: MockDevice, command: Command) -> Result<String, CardError> {
        let mut out = Vec::new();
        super::run(Direct { transport: device, pci_bdf: "0000:01:00.0" }, &command, &mut out)?;
        Ok(String::from_utf8(out).unwrap())
    }

    fn output(action: Action) -> String {
        run(MockDevice::new(), Command::Run(action)).unwrap()
    }

    #[test]
    fn the_log_is_read_in_every_state_of_the_firmware_without_a_write() {
        // Ready, booting, a fault, and a fault of the boot, which leaves no table
        for (scratchpad, ctcfg) in [(0x504d_0002, 0x10), (0x504d_0001, 0x10), (0x504d_e001, 0x10), (0x009f_00e1, 0)] {
            let device = MockDevice::autonomous(2);
            device.set_log(b"one\r\ntwo\x1b[2J", 12, 0);
            device.card_mut().scratchpad = scratchpad;
            device.card_mut().ctcfg = ctcfg;
            assert_eq!(run(device.clone(), Command::ReadLog).unwrap(), "one\ntwo?[2J\n", "{scratchpad:#010x}");
            assert!(device.card().writes.is_empty() && device.card().paused.is_zero());
        }
    }

    #[test]
    fn a_wrapped_log_starts_with_its_oldest_byte() {
        let device = MockDevice::autonomous(2);
        let mut text = vec![b'a'; 0x1ff0];
        text[..4].copy_from_slice(b"end\n");
        device.set_log(&text, 0x1ff4, 0);
        let text = run(device, Command::ReadLog).unwrap();
        assert_eq!((text.len(), text.starts_with('a'), text.ends_with("aend\n")), (0x1ff0, true, true));
    }

    #[test]
    fn the_log_tells_how_the_firmware_has_stopped() {
        for (flags, mark) in [(1, "*** PANIC:"), (2, "*** EXCEPTION:"), (3, "*** PANIC, EXCEPTION:")] {
            let device = MockDevice::autonomous(2);
            device.set_log(b"last\n", 5, flags);
            let text = run(device, Command::ReadLog).unwrap();
            assert!(text.starts_with(mark) && text.ends_with("\nlast\n"), "{text}");
        }
    }

    #[test]
    fn a_card_without_a_log_says_so() {
        for device in [MockDevice::new(), MockDevice::stock()] {
            let error = run(device.clone(), Command::ReadLog).unwrap_err();
            assert_eq!(error.to_string(), "no PM8011-HBA log ring in BAR0");
            assert!(device.card().writes.is_empty());
        }
    }

    #[test]
    fn the_microcode_adds_the_disks_to_the_capabilities() {
        let path: PathBuf = env::temp_dir().join(format!("pm8011-vfio-load-wcs-{}", process::id()));
        fs::write(&path, [0; 2048]).unwrap();
        let text = run(MockDevice::autonomous(2), Command::LoadWcs(path.clone()));
        let refused = run(MockDevice::new(), Command::LoadWcs(path.clone()));
        fs::remove_file(&path).unwrap();
        assert_eq!(
            text.unwrap(),
            "LOAD_WCS: CRC-32 0xf1e8ba9e\n\
             Capabilities: 0x39d DMA_64BIT ECHO_DMA SAS_STP SAS_SSP LOG_RING LOAD_WCS FLASH_OPS\n"
        );
        assert_eq!(refused.unwrap_err().to_string(), "firmware does not support LoadWcs");
    }

    #[test]
    fn the_flash_info_shows_the_chip_and_the_banks() {
        let device = MockDevice::autonomous(2);
        device.card_mut().flash[0x1_0000..0x39_0000].fill(0xff);
        assert_eq!(
            run(device, Command::Run(Action::FlashInfo)).unwrap(),
            "Chip:         MX29LV640EB (00c2:22cb)\n\
             Size:         8388608 B, 65536 B sectors\n\
             Running:      bank 2\n\
             Selected:     bank 2\n\
             Bank 1:       invalid, start erased\n\
             Bank 2:       valid, header: SANDMAN  BB=2.00  FW\n"
        );
    }

    #[test]
    fn the_choice_of_a_bank_is_checked_before_and_after() {
        let switch = |device: &MockDevice| {
            run(device.clone(), Command::FlashSwitchBank { bank: FlashBank::First, embedded: EmbeddedPolicy::Refuse })
        };
        let device = MockDevice::autonomous(2);
        assert_eq!(switch(&device).unwrap(), "Bank 1 selected for next start\n");
        assert_eq!(device.card().flash[0x40_0000], 1);

        let device = MockDevice::autonomous(2);
        device.card_mut().flash[0x1_0000] = 0;
        assert_eq!(switch(&device).unwrap_err().to_string(), "bank 1 has no valid image; bank selection unchanged");
        assert_eq!(device.card().flash[0x40_0000], 2);

        let device = MockDevice::autonomous(2);
        device.card_mut().fault = Fault::StuckSelector;
        assert_eq!(switch(&device).unwrap_err().to_string(), "selector did not change: bank 2 selected instead of 1");
    }

    #[test]
    fn the_device_of_the_module_is_opened_after_the_file_of_the_command() {
        let absent = Path::new("/nonexistent/pm8011_hba0");
        let error = |command| super::run(Module(absent), &command, &mut Vec::new()).unwrap_err();
        let error_of_file = error(Command::LoadWcs("/nonexistent/wcs.bin".into()));
        assert!(matches!(error_of_file, CardError::Read { .. }), "{error_of_file}");
        for command in [Command::Probe, Command::ReadLog, Command::Run(Action::Identify)] {
            let text = error(command).to_string();
            assert!(text.contains("opening \"/nonexistent/pm8011_hba0\""), "{text}");
        }
    }

    #[test]
    fn an_emergency_switch_starts_no_queue() {
        let device = MockDevice::autonomous(2);
        device.card_mut().table.capabilities |= 1 << 10;
        device.card_mut().scratchpad = 0x504d_e013;
        let command = Command::EmergencySwitchBank { bank: FlashBank::First, embedded: EmbeddedPolicy::Refuse };
        let text = run(device.clone(), command).unwrap();
        assert!(text.starts_with("Bank 1 selected for next start (fw_state 0x"), "{text}");
        assert!(!device.card().is_dma_enabled && device.card().commands.is_empty());
    }

    #[test]
    fn the_probe_prints_the_card_and_writes_nothing() {
        let device = MockDevice::new();
        let text = run(device.clone(), Command::Probe).unwrap();
        for part in ["HBA 1.2.3\n", "Ready, last_error 0\n", "P212 (103c:3241)\n", " ECHO_DMA SAS_STP SAS_SSP\n"] {
            assert!(text.contains(part), "{part:?} is not in {text}");
        }
        assert!(device.card().writes.is_empty());
    }

    #[test]
    fn a_stock_card_gets_no_command() {
        let device = MockDevice::stock();
        let error = run(device.clone(), Command::Run(Action::Identify)).unwrap_err();
        assert_eq!(error.to_string(), "card is running stock firmware (CISS); nothing written to card");
        assert!(device.card().writes.is_empty());
    }

    #[test]
    fn every_command_prints_its_result() {
        let phy = |number| PhyId::new(number).unwrap();
        let target = |number| TargetId::new(number).unwrap();
        let handle = |number| TargetHandle::new(number).unwrap();
        let text = output(Action::Identify);
        assert!(text.contains("Smart Array P212\n") && text.contains("build v1?[2J\n"), "{text}");
        assert_eq!(output(Action::EchoDma(1)), "ECHO_DMA: 1 bytes, CRC-32 0xd202ef8d, data matched\n");
        assert_eq!(
            output(Action::SatIdentify(target(0))),
            "PHY 0: SATA WDC WD40EFRX, serial WD-1234, firmware 82.00A82, 7814037168 sectors\n"
        );
        assert_eq!(
            output(Action::SatIdentify(target(12))),
            "Target 12: SATA WDC WD40EFRX, serial WD-1234, firmware 82.00A82, 7814037168 sectors\n"
        );
        assert_eq!(
            output(Action::ScsiInquiry(target(1))),
            "PHY 1: SAS HP EG0300FARTT, firmware HPD6, device type 0x00\n"
        );
        assert_eq!(
            output(Action::ScsiInquiry(target(11))),
            "Target 11: SAS HP EG0300FARTT, firmware HPD6, device type 0x00\n"
        );
        assert!(output(Action::PhyReset(phy(3))).starts_with("PHY 3: HARD_RESET"));

        let exp_device = MockDevice::with_expander();
        let probe_text = run(exp_device.clone(), Command::Probe).unwrap();
        assert!(probe_text.contains("EXPANDER"), "{probe_text}");
        let list_text = run(exp_device.clone(), Command::Run(Action::TargetList)).unwrap();
        assert!(list_text.starts_with("generation: 3, total_targets: 3, discovery_in_progress: no\n"), "{list_text}");
        assert!(list_text.contains("11     sas      3.0G 0    0x0f     7       exp"), "{list_text}");
        let reset_text = run(
            exp_device,
            Command::Run(Action::TargetReset { handle: handle(11), action: TargetResetAction::HardReset }),
        )
        .unwrap();
        assert_eq!(reset_text, "Target 11: HardReset completed\n");
    }

    #[test]
    fn the_phys_are_printed_as_a_table() {
        let text = output(Action::PhyInfo);
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 9);
        assert_eq!(
            lines[0],
            "phy link     rate protocol handle port mask sas_address      invalid disparity sync reset dfe"
        );
        assert_eq!(
            lines[1],
            "0   up       6.0G sata     0008   0    0x01 0000000000000000 3       0         0    0     -"
        );
        assert_eq!(
            lines[2],
            "1   up       3.0G sas      0009   1    0x02 5000c50012345678 0       0         0    0     -"
        );
        assert_eq!(
            lines[3],
            "2   down     -    -        ffff   -    -    0000000000000000 0       0         0    0     -"
        );

        let device = MockDevice::with_expander();
        device.card_mut().table.capabilities |= Capabilities::DFE.raw();
        let text = run(device.clone(), Command::Run(Action::PhyInfo)).unwrap();
        assert!(text.contains("0   up       6.0G sata     0008   0    0x01"), "{text}");
        assert!(text.lines().skip(1).all(|line| line.ends_with(" 0     idle")), "{text}");
        let text = run(device, Command::Probe).unwrap();
        assert!(text.contains(" EXPANDER DFE\n"), "{text}");
    }

    #[test]
    fn the_receiver_shows_its_state_and_its_parameters() {
        let idle = PhyInfoEntry::zeroed();
        let done = PhyInfoEntry {
            dfe_state: 5,
            dfe_ctle_gain: 0x1d,
            dfe_pi_offset: -1,
            dfe_dlev: 31,
            dfe_h1: -32,
            dfe_h2: 15,
            ..PhyInfoEntry::zeroed()
        };
        for (state, text) in [(0, "idle"), (1, "armed"), (2, "ctle"), (3, "sat"), (4, "settle"), (5, "done")] {
            assert_eq!(describe_dfe(&PhyInfoEntry { dfe_state: state, ..idle.clone() }, true), text);
        }
        assert_eq!(describe_dfe(&PhyInfoEntry { dfe_state: 6, ..idle.clone() }, true), "?");
        assert_eq!(describe_dfe(&done, true), "done ctle=0x1d pi=-1 dlev=31 h1=-32 h2=15");
        assert_eq!(describe_dfe(&done, false), "-");
        // An amplitude that is not measured is no parameter.
        let armed = PhyInfoEntry { dfe_state: 1, ..idle };
        assert_eq!(describe_dfe(&PhyInfoEntry { dfe_dlev: 0xff, ..armed.clone() }, true), "armed");
        let unmeasured = PhyInfoEntry { dfe_ctle_gain: 0x0a, dfe_dlev: 0xff, ..armed.clone() };
        assert_eq!(describe_dfe(&unmeasured, true), "armed ctle=0x0a pi=0 dlev=- h1=0 h2=0");
        let one_tap = PhyInfoEntry { dfe_h2: -1, ..armed };
        assert_eq!(describe_dfe(&one_tap, true), "armed ctle=0x00 pi=0 dlev=0 h1=0 h2=-1");
    }

    #[test]
    fn an_idle_receiver_has_no_parameters_whatever_the_firmware_left_in_them() {
        let offset = PhyInfoEntry { dfe_pi_offset: -7, ..PhyInfoEntry::zeroed() };
        assert_eq!(describe_dfe(&offset, true), "idle");
        let all = PhyInfoEntry { dfe_ctle_gain: 0x1d, dfe_dlev: 31, dfe_h1: -32, dfe_h2: 15, ..offset };
        assert_eq!(describe_dfe(&all, true), "idle");
        assert_eq!(describe_dfe(&all, false), "-");
    }
}
