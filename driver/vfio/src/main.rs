//! The userspace bench of a card: one command to the firmware PM8011-HBA, over VFIO or straight through BAR0 without a
//! kernel driver, or to its flash through the module `pm8011_hba`; or the read and the write of the flash of a card
//! with the stock firmware over SCSI generic.
//!
//! The specification of the protocol is `docs/protocol.md`; how to give a card to VFIO is in `driver/README.md`, and
//! flashing/recovery guides are in `docs/getting-started.md` and `docs/recovery.md`.

mod args;
mod bmic;
mod card_command;
mod client;
mod flash_command;
mod kernel_card;
mod kernel_flash;
#[allow(unsafe_code)]
mod sys;
mod transport;

use std::env;
use std::io::{self, Write};
use std::process::ExitCode;

use pm8011_proto::board::BoardId;
use pm8011_proto::cfg::{Capabilities, CfgTable, FwVersion, IdentifyData};
use pm8011_proto::flash::FlashBank;
use pm8011_proto::regs::FwState;
use pm8011_proto::sas::{LinkRate, LinkState, MAX_PHYS, NO_PORT, PhyAction, PhyInfoTable, PhyProtocol};

use crate::args::{
    Action, Args, Bar0Command, Command, Invocation, KernelCardCommand, KernelFlashCommand, PciAddress, USAGE,
};
use crate::card_command::{
    CardError, describe_flash, describe_target_list, print, read_flash, read_flash_with, read_microcode, start,
    update_inactive, update_inactive_with,
};
use crate::client::{
    Client, ClientError, FirmwareLog, FlashBackend, Session, TargetId, printable, switch_bank_checked,
};
use crate::kernel_card::KernelCard;
use crate::kernel_flash::KernelFlashDevice;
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
        Invocation::KernelCard { device, command } => {
            run_on_module(device, command, &mut out).map_err(|error| error.to_string())
        }
        Invocation::Card(args) => run_on_card(args, &mut out).map_err(|error| error.to_string()),
        Invocation::Bar0 { address, command } => {
            run_on_bar0(address, *command, &mut out).map_err(|error| error.to_string())
        }
        Invocation::Kernel { device, command } => {
            run_on_flash(|| Ok(KernelFlashDevice::open(device)?), command, &mut out).map_err(|error| error.to_string())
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
    run(VfioDevice::open(args.group, &args.address, args.bus_reset)?, Some(args.address.as_str()), &args.command, out)
}

fn run_on_bar0(address: &PciAddress, command: Bar0Command, out: &mut impl Write) -> Result<(), CardError> {
    run(SysfsBarDevice::open(address, command.needs_write())?, Some(address.as_str()), &Command::from(command), out)
}

/// Runs the command on the card of the module and prints its result.
fn run_on_module(device: &std::path::Path, command: &KernelCardCommand, out: &mut impl Write) -> Result<(), CardError> {
    let card = KernelCard::open(device)?;
    let text = match command {
        KernelCardCommand::Probe => {
            let info = card.info()?;
            let state = match info.state {
                0 => "running",
                1 => "stopped after fault",
                2 => "failed to start; only probe, read-log and emergency-switch-bank are available",
                _ => "disconnected",
            };
            let table = CfgTable::from_bytes(&info.cfg_table);
            let bits = info.dma_mask_bits;
            format!(
                "Driver:       {state}, {bits}-bit DMA\n{}",
                describe_card(&table, FwState::from_raw(info.scratchpad))
            )
        }
        KernelCardCommand::ReadLog => {
            let (log, is_overwritten) = card.read_log()?;
            let mark = if is_overwritten {
                "*** firmware wrote to log while reading; text may be incomplete ***\n"
            } else {
                ""
            };
            format!("{mark}{}", describe_log(&log))
        }
        KernelCardCommand::Identify => describe_controller(&card.identify()?),
        KernelCardCommand::EchoDma(len) => {
            let report = card.echo_dma(*len)?;
            format!("ECHO_DMA: {} bytes, CRC-32 {:#010x}, data matched\n", report.len, report.crc)
        }
        KernelCardCommand::PhyInfo => describe_phys(&card.phy_info()?),
        KernelCardCommand::PhyReset(phy) => {
            card.phy_control(*phy, PhyAction::HardReset, 0)?;
            format!("PHY {phy}: HARD_RESET completed; check link state with phy-info\n")
        }
        KernelCardCommand::PhyControl { phy, action, rate_mask } => {
            card.phy_control(*phy, *action, *rate_mask)?;
            format!("PHY {phy}: {action:?} (rate_mask {rate_mask:#04x}) completed; check link state with phy-info\n")
        }
        KernelCardCommand::TargetList => describe_target_list(&card.target_list()?),
        KernelCardCommand::TargetReset { handle, action } => {
            card.target_reset(*handle, *action)?;
            format!("Target {handle}: {action:?} completed\n")
        }
        KernelCardCommand::SatIdentify(target) => {
            let disk = card.sat_identify(*target)?;
            let (model, serial, firmware, sectors) = (disk.model, disk.serial, disk.firmware, disk.sectors);
            let label = target_label(*target);
            format!("{label}: SATA {model}, serial {serial}, firmware {firmware}, {sectors} sectors\n")
        }
        KernelCardCommand::ScsiInquiry(target) => {
            let disk = card.scsi_inquiry(*target)?;
            let (vendor, product, revision, kind) = (disk.vendor, disk.product, disk.revision, disk.device_type);
            let label = target_label(*target);
            format!("{label}: SAS {vendor} {product}, firmware {revision}, device type {kind:#04x}\n")
        }
        KernelCardCommand::LoadWcs(path) => {
            let report = card.load_wcs(&read_microcode(path)?)?;
            let capabilities = describe_capabilities(report.capabilities);
            format!("LOAD_WCS: CRC-32 {:#010x}\nCapabilities: {capabilities}\n", report.crc)
        }
        KernelCardCommand::EmergencySwitchBank(bank) => {
            let fw_state = card.emergency_switch_bank(*bank)?;
            describe_emergency_choice(*bank, fw_state)
        }
    };
    print(out, &text)
}

/// Runs the command on the flash that `open` gives and prints its result.
fn run_on_flash<B: FlashBackend>(
    open: impl FnOnce() -> Result<B, CardError>,
    command: &KernelFlashCommand,
    out: &mut impl Write,
) -> Result<(), CardError> {
    match command {
        KernelFlashCommand::Info => print(out, &describe_flash(&open()?.flash_info()?)),
        KernelFlashCommand::Read { range, output } => read_flash_with(open, *range, output, out),
        KernelFlashCommand::SwitchBank { bank, embedded } => {
            switch_bank_checked(&mut open()?, *bank, *embedded)?;
            print(out, &describe_choice(*bank))
        }
        KernelFlashCommand::UpdateInactive { image, embedded } => update_inactive_with(open, image, *embedded, out),
    }
}

/// Runs the command on the card and prints its result.
fn run<T: BarTransport>(
    mut transport: T,
    pci_bdf: Option<&str>,
    command: &Command,
    out: &mut impl Write,
) -> Result<(), CardError> {
    let probe = |transport: T| -> Result<Client<T>, ClientError> {
        let client = Client::probe(transport)?;
        Ok(match pci_bdf {
            Some(bdf) => client.with_pci_bdf(bdf),
            None => client,
        })
    };
    match command {
        Command::Probe => {
            let mut client = probe(transport)?;
            let state = client.state();
            print(out, &describe_card(client.table(), state))
        }
        // The probe would wait for a firmware that has stopped during the boot.
        Command::ReadLog => print(out, &describe_log(&FirmwareLog::read(&mut transport)?)),
        Command::Run(action) => {
            let mut session = start(probe(transport)?)?;
            print(out, &run_action(&mut session, *action)?)
        }
        Command::LoadWcs(path) => {
            let microcode = read_microcode(path)?;
            let report = start(probe(transport)?)?.load_wcs(&microcode)?;
            let capabilities = describe_capabilities(report.capabilities);
            print(out, &format!("LOAD_WCS: CRC-32 {:#010x}\nCapabilities: {capabilities}\n", report.crc))
        }
        Command::FlashRead { range, output } => read_flash(probe(transport)?, *range, output, out),
        Command::FlashSwitchBank { bank, embedded } => {
            start(probe(transport)?)?.switch_bank(*bank, *embedded)?;
            print(out, &describe_choice(*bank))
        }
        Command::FlashUpdateInactive { image, embedded } => update_inactive(probe(transport)?, image, *embedded, out),
        // No queue is started: the firmware may have stopped because its DMA does not work.
        Command::EmergencySwitchBank(bank) => {
            let fw_state = probe(transport)?.emergency_switch_bank(*bank)?;
            print(out, &describe_emergency_choice(*bank, fw_state))
        }
    }
}

/// Runs the command in the queue and returns the text to print.
fn run_action<T: BarTransport>(session: &mut Session<T>, action: Action) -> Result<String, ClientError> {
    Ok(match action {
        Action::Identify => describe_controller(&session.identify()?),
        Action::EchoDma(len) => {
            let report = session.echo_dma(len)?;
            format!("ECHO_DMA: {} bytes, CRC-32 {:#010x}, data matched\n", report.len, report.crc)
        }
        Action::PhyInfo => describe_phys(&session.phy_info()?),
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

fn describe_phys(table: &PhyInfoTable) -> String {
    let mut text =
        "phy link     rate protocol handle port mask sas_address      invalid disparity sync reset\n".to_owned();
    for phy in &table.entries {
        let link = match LinkState::from_raw(phy.link_state) {
            Some(LinkState::Disabled) => "disabled",
            Some(LinkState::Down) => "down",
            Some(LinkState::Up) => "up",
            None => "?",
        };
        let rate = match LinkRate::from_raw(phy.link_rate) {
            Some(LinkRate::Unknown) => "-",
            Some(LinkRate::Gen1) => "1.5G",
            Some(LinkRate::Gen2) => "3.0G",
            Some(LinkRate::Gen3) => "6.0G",
            None => "?",
        };
        let protocol = match PhyProtocol::from_raw(phy.protocol) {
            Some(PhyProtocol::None) => "-",
            Some(PhyProtocol::Sata) => "sata",
            Some(PhyProtocol::SasSsp) => "sas",
            Some(PhyProtocol::SasExpander) => "expander",
            None => "?",
        };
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
        text += &format!("{:<3} {device} {invalid:<7} {disparity:<9} {sync:<4} {reset}\n", phy.phy_id);
    }
    text
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::{env, fs, process};

    use pm8011_proto::cfg::Capabilities;
    use pm8011_proto::flash::FlashBank;
    use pm8011_proto::sas::TargetResetAction;

    use super::{Action, CardError, Command, KernelFlashCommand, run_on_flash, start};
    use crate::bmic::EmbeddedPolicy;
    use crate::client::{Client, PhyId, TargetHandle, TargetId};
    use crate::transport::mock::{Fault, MockDevice};

    fn run(device: MockDevice, command: Command) -> Result<String, CardError> {
        let mut out = Vec::new();
        super::run(device, Some("0000:01:00.0"), &command, &mut out)?;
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
    fn a_command_of_the_flash_prints_the_same_for_every_way_to_it() {
        for (kernel, card_cmd, selected) in [
            (KernelFlashCommand::Info, Command::Run(Action::FlashInfo), 2),
            (
                KernelFlashCommand::SwitchBank { bank: FlashBank::First, embedded: EmbeddedPolicy::Refuse },
                Command::FlashSwitchBank { bank: FlashBank::First, embedded: EmbeddedPolicy::Refuse },
                1,
            ),
        ] {
            let device = MockDevice::autonomous(2);
            let mut out = Vec::new();
            run_on_flash(|| Ok(start(Client::probe(device.clone())?)?), &kernel, &mut out).unwrap();
            let expected = run(MockDevice::autonomous(2), card_cmd.clone()).unwrap();
            assert_eq!(String::from_utf8(out).unwrap(), expected);
            assert_eq!(device.card().flash[0x40_0000], selected, "{card_cmd:?}");
        }
    }

    #[test]
    fn an_emergency_switch_starts_no_queue() {
        let device = MockDevice::autonomous(2);
        device.card_mut().table.capabilities |= 1 << 10;
        device.card_mut().scratchpad = 0x504d_e013;
        let text = run(device.clone(), Command::EmergencySwitchBank(FlashBank::First)).unwrap();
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
            "phy link     rate protocol handle port mask sas_address      invalid disparity sync reset"
        );
        assert_eq!(lines[1], "0   up       6.0G sata     0008   0    0x01 0000000000000000 3       0         0    0");
        assert_eq!(lines[2], "1   up       3.0G sas      0009   1    0x02 5000c50012345678 0       0         0    0");
        assert_eq!(lines[3], "2   down     -    -        ffff   -    -    0000000000000000 0       0         0    0");

        let device = MockDevice::with_expander();
        device.card_mut().table.capabilities |= Capabilities::EXPANDER.raw();
        let text = run(device, Command::Run(Action::PhyInfo)).unwrap();
        assert!(text.contains("0   up       6.0G sata     0008   0    0x01"), "{text}");
    }
}
