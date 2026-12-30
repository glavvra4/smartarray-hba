//! The contract of the command line: exit codes, output, files.

#![allow(clippy::unwrap_used, reason = "clippy exempts the test functions, but not their helpers")]

use std::ffi::OsStr;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::{env, fs, process};

use pm8011_image::checksum::{crc32_bzip2, recalculate_checksum8, sum8};
use pm8011_image::{CpqLzhContainer, PciClass, build_hba_image, build_mips_park_elf, replace_container};

#[path = "../../pm8011-image/tests/common/aap2.rs"]
mod aap2;
#[path = "../../pm8011-image/tests/common/mod.rs"]
mod common;
#[path = "../../pm8011-image/tests/common/live.rs"]
mod live;
#[path = "../../pm8011-image/tests/common/stock.rs"]
mod stock;

/// A directory of one test, removed with it.
struct Workdir(PathBuf);

impl Workdir {
    fn new(test: &str) -> Self {
        let path = env::temp_dir().join(format!("pm8011-fwtool-{test}-{}", process::id()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }

    fn file(&self, name: &str, bytes: &[u8]) -> PathBuf {
        let path = self.0.join(name);
        fs::write(&path, bytes).unwrap();
        path
    }
}

impl Drop for Workdir {
    fn drop(&mut self) {
        // A leftover in the temporary directory is no reason to fail.
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// Runs the program; returns the exit code, the standard output and the standard error.
fn fwtool<A: AsRef<OsStr>>(args: &[A]) -> (Option<i32>, String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_pm8011-fwtool")).args(args).output().unwrap();
    let text = |bytes| String::from_utf8(bytes).unwrap();
    (output.status.code(), text(output.stdout), text(output.stderr))
}

/// Returns the sorted names in a directory.
fn names(directory: &Path) -> Vec<String> {
    let mut names: Vec<_> =
        fs::read_dir(directory).unwrap().map(|it| it.unwrap().file_name().into_string().unwrap()).collect();
    names.sort();
    names
}

const INSPECTED: &str = "\
Size:         4194304 B
SHA-256:      f31f64a68cd427a8efc1f9e51384c14a9ec69a217d365901c0410082aadf8c4e
ILA checksum: 0x00 (0x010000..0x390000, expected 0x00)

SANDMAN
  0x010000  BB=2.00 FW=6.63
  0x3f0000  BB=2.00 FW=6.63

boot_cfg PCIe @ 0x281060
  device 103c:323a
  subsystem 103c:3241 (HPE Smart Array P212) (boot_cfg default; ILA overrides actual ID)
  BAR0   0x001fffff
  BAR1   0x00000000
  BAR2   0x00000fff
  BAR3   0x00000000
  BAR4   0x00000001
  BAR5   0x00000000
  ExpROM 0x0007ffff
  class/rev 0x73747576 (73:74:75)
  flags 0x71, capabilities 0x72
  default MSI-X vector 0x03 (0x280084)
  CfgTable BAR offset 0x18 (0x280085)

boot_cfg ATU
  outbound 0  AXI 0x0102030405060708 -> PCI 0x2122232425262728  mask 0x4142434445464748  attr 0x61626364
  outbound 1  AXI 0x090a0b0c0d0e0f10 -> PCI 0x292a2b2c2d2e2f30  mask 0x494a4b4c4d4e4f50  attr 0x65666768
  outbound 2  AXI 0x1112131415161718 -> PCI 0x3132333435363738  mask 0x5152535455565758  attr 0x696a6b6c
  outbound 3  AXI 0x191a1b1c1d1e1f20 -> PCI 0x393a3b3c3d3e3f40  mask 0x595a5b5c5d5e5f60  attr 0x6d6e6f70
  inbound 0   AXI 0x00000088898a8b8c  mask 0x8d8e8f90
  inbound 1   AXI 0x0000009495969798  mask 0x999a9b9c
  inbound 2   AXI 0x000000a0a1a2a3a4  mask 0xa5a6a7a8
  inbound 3   AXI 0x000000acadaeafb0  mask 0xb1b2b3b4
  ExpROM      AXI 0x0000007c7d7e7f80  mask 0x81828384

boot_cfg: tables
  GSM        queue 9: depth 0x400, 3 of 128 rings active
  unpack     AAP1 0x804a0000+0x50000, AAP2 and IOP 0x804a0000+0x160000
  ILA slots  0xb8290000+0x10000, 0xb8200000+0x40000, 0xb8010100+0x9ff00 (aap1.mem, aap2.mem, firmware.stp)
  initstring 4 records, keys: 0x01 0x06 0xf0
  CLD        SATA G1 (LE), SATA G2 (LE), SAS G2 (LE), SAS G3 (LE)

Option ROM
  0x340000     1024 B  103c:323a  x86 Legacy (checksum OK)
  0x340400      512 B  103c:3230  EFI

cinfo @ 0x00ea20
  0x00f000        4 B  -> 0x9fc1d000  uncompressed
  0x00f004        4 B  -> 0x9fc24e30  uncompressed
  0x00f008       32 B  -> 0x9fc1d5d8  GHS-LZSS

CPQ_LZH
  0x010100     4112 B  firmware.stp  meta 2700007b30
  0x1c0000       11 B  HOSTINIT.TMP  meta 9100007b30
  0x1c6000        4 B  orca.tmp      meta a500007b30
  0x200000     4112 B  aap2.mem      meta 3d00007b30
  0x240000       13 B  aap2_zmr.mem  meta 5300007b30
  0x290000     4112 B  aap1.mem      meta ef00007b30
  0x2a0000       13 B  aap1_zmr.mem  meta 5200007b30
  0x2c0000       30 B  flash.tmp     meta e400007b30
";

#[test]
fn inspect_describes_the_image() {
    let dir = Workdir::new("inspect");
    let image = dir.file("firmware.bin", &common::synthetic_image());
    assert_eq!(fwtool(&["inspect".as_ref(), image.as_os_str()]), (Some(0), INSPECTED.to_owned(), String::new()));
}

const INSPECTED_DUMP: &str = "\
Size:          8388608 B (flash dump, 2 x 4 MiB banks)
SHA-256:       e6a9f36f44dd30667e0f3ccc3357498fe2c6c37c0fbdd2e640342f25d14a9a90
Bank selector: 0x02 (bank 2) @ 0x400000

Bank 1 @ 0x000000
  SHA-256    f31f64a68cd427a8efc1f9e51384c14a9ec69a217d365901c0410082aadf8c4e
  ILA sum    0x00 (expected 0x00)
  CRC-32     valid for all slots (6)
  SANDMAN    BB=2.00 FW=6.63
  subsystem 103c:3241 (HPE Smart Array P212) (boot_cfg default; ILA overrides actual ID)
  GSM        queue 9: depth 0x400, 3 of 128 rings active
  unpack     AAP1 0x804a0000+0x50000, AAP2 and IOP 0x804a0000+0x160000
  ILA slots  0xb8290000+0x10000, 0xb8200000+0x40000, 0xb8010100+0x9ff00 (aap1.mem, aap2.mem, firmware.stp)
  initstring 4 records, keys: 0x01 0x06 0xf0
  CLD        SATA G1 (LE), SATA G2 (LE), SAS G2 (LE), SAS G3 (LE)
  CPQ_LZH containers: 8

Bank 2 @ 0x400000
  SHA-256    be1414810e37abc37c92638c787b6aedec22be8fc0783e5149c973bfc634b414
  ILA sum    0x1a (expected 0x00)
  CRC-32     valid for all slots (6)
  SANDMAN    BB=2.00 FW=6.64
  subsystem 103c:3245 (HPE Smart Array P410i) (boot_cfg default; ILA overrides actual ID)
  GSM        queue 9: depth 0x400, 3 of 128 rings active
  unpack     AAP1 0x804a0000+0x50000, AAP2 and IOP 0x804a0000+0x160000
  ILA slots  0xb8290000+0x10000, 0xb8200000+0x40000, 0xb8010100+0x9ff00 (aap1.mem, aap2.mem, firmware.stp)
  initstring 4 records, keys: 0x01 0x06 0xf0
  CLD        SATA G1 (LE), SATA G2 (LE), SAS G2 (LE), SAS G3 (LE)
  CPQ_LZH containers: 7
";

#[test]
fn inspect_describes_both_banks_of_a_dump() {
    let dir = Workdir::new("inspect-dump");
    let mut dump = common::synthetic_image().repeat(2);
    // The second bank differs in every line of its summary.
    let bank = &mut dump[0x40_0000..];
    bank[0] = 2;
    bank[0x28_1065] = 0x45;
    bank[0x01_0018] = b'4';
    bank[0x2c_0000] = b'X';
    let path = dir.file("dump.bin", &dump);
    assert_eq!(fwtool(&["inspect".as_ref(), path.as_os_str()]), (Some(0), INSPECTED_DUMP.to_owned(), String::new()));
}

#[test]
fn inspect_tells_an_erased_bank_from_a_damaged_one() {
    let dir = Workdir::new("inspect-second-bank");
    let image = common::synthetic_image();
    let mut damaged = image.clone();
    damaged[0x28_0001] = 0;
    let no_boot_cfg = "  not a firmware image: missing boot_cfg signature 00 a5 5a 96 69 @ 0x280000\n";
    let cases = [("erased", vec![0xff; image.len()], "  erased\n"), ("damaged", damaged, no_boot_cfg)];
    for (case, second, expected) in cases {
        let path = dir.file(case, &[image.clone(), second].concat());
        let (code, stdout, stderr) = fwtool(&["inspect".as_ref(), path.as_os_str()]);
        assert_eq!((code, stderr.as_str()), (Some(0), ""), "{case}");
        assert!(stdout.contains("\nBank selector: 0xff (unset, ILA boots bank 1) @ 0x400000\n"), "{case}: {stdout}");
        let (_, bank) = stdout.split_once("\nBank 2 @ 0x400000\n").unwrap();
        assert_eq!(bank, expected, "{case}");
    }
}

#[test]
fn verify_reports_every_failed_check() {
    let dir = Workdir::new("verify");
    let good = common::synthetic_image();
    let image = dir.file("good.bin", &good);
    let expected = "\
[OK  ] headers: SANDMAN, boot_cfg, Option ROM, cinfo
[OK  ] ILA checksum: 0x00
[OK  ] slot firmware.stp CRC-32: 0x6ecfc6e5
[OK  ] slot uncompressed IOP CRC-32: 0x59b4ae88
[OK  ] slot aap2.mem CRC-32: 0x0a8cf855
[OK  ] slot aap2_zmr.mem CRC-32: 0x27cc1322
[OK  ] slot aap1.mem CRC-32: 0x29f0c244
[OK  ] slot aap1_zmr.mem CRC-32: 0xe4826a39
[OK  ] boot_cfg slot table: aap1.mem, aap2.mem, firmware.stp
[OK  ] initstring: 4 records, keys: 0x01 0x06 0xf0
[OK  ] CLD tables: SATA G1 (LE), SATA G2 (LE), SAS G2 (LE), SAS G3 (LE)
[OK  ] Option ROM: x86 Legacy (checksum OK) (1024 B, 103c:323a); EFI (512 B, 103c:3230)
[OK  ] firmware.stp: 4112 B
[OK  ] HOSTINIT.TMP: 11 B
[OK  ] orca.tmp: 4 B
[OK  ] aap2.mem: 4112 B
[OK  ] aap2_zmr.mem: 13 B
[OK  ] aap1.mem: 4112 B
[OK  ] aap1_zmr.mem: 13 B
[OK  ] flash.tmp: 30 B
[OK  ] cinfo[0]: 4 B
[OK  ] cinfo[1]: 4 B
[OK  ] cinfo[2]: 28 B
[OK  ] ILA version: 02.31
";
    assert_eq!(fwtool(&["verify".as_ref(), image.as_os_str()]), (Some(0), expected.to_owned(), String::new()));

    let mut bad = good;
    // A container that is not an ELF, under the old CRC of its slot, a wrong checksum, a missing container, no ILA
    // version, another slot of AAP1 in `boot_cfg`.
    let aap2 = CpqLzhContainer::encode("aap2.mem", [0; 5], b"not ELF").unwrap();
    bad[0x20_0000..0x20_0000 + aap2.len()].copy_from_slice(&aap2);
    bad[0x1c_0014] ^= 1;
    bad[0x2c_0000] = b'X';
    let version = bad[..0x1_0000].windows(3).position(|window| window == b"PMC").unwrap();
    bad[version] = b'X';
    bad[0x28_1011] = 0x2a;
    recalculate_checksum8(&mut bad).unwrap();
    bad[0x30_0000] = 0;
    let image = dir.file("bad.bin", &bad);
    let expected = "\
[OK  ] headers: SANDMAN, boot_cfg, Option ROM, cinfo
[FAIL] ILA checksum: 0x01, expected 0x00
[OK  ] slot firmware.stp CRC-32: 0x6ecfc6e5
[OK  ] slot uncompressed IOP CRC-32: 0x59b4ae88
[FAIL] slot aap2.mem CRC-32: 0x699e30e1, trailer has 0x0a8cf855
[OK  ] slot aap2_zmr.mem CRC-32: 0x27cc1322
[OK  ] slot aap1.mem CRC-32: 0x29f0c244
[OK  ] slot aap1_zmr.mem CRC-32: 0xe4826a39
[FAIL] boot_cfg slot table: slot aap1.mem entry points to 0xb82a0000, 0x10000 B, which does not match image slot
[OK  ] initstring: 4 records, keys: 0x01 0x06 0xf0
[OK  ] CLD tables: SATA G1 (LE), SATA G2 (LE), SAS G2 (LE), SAS G3 (LE)
[OK  ] Option ROM: x86 Legacy (checksum OK) (1024 B, 103c:323a); EFI (512 B, 103c:3230)
[OK  ] firmware.stp: 4112 B
[FAIL] HOSTINIT.TMP: unpacked data checksum is 0x91, header has 0x90
[OK  ] orca.tmp: 4 B
[FAIL] aap2.mem: data does not start with \"\\x7fELF\"
[OK  ] aap2_zmr.mem: 13 B
[OK  ] aap1.mem: 4112 B
[OK  ] aap1_zmr.mem: 13 B
[FAIL] flash.tmp: container not found in image
[OK  ] cinfo[0]: 4 B
[OK  ] cinfo[1]: 4 B
[OK  ] cinfo[2]: 28 B
[FAIL] ILA version: missing string \"PMC ILA: ILA version: \"
";
    let failed = "pm8011-fwtool: checks failed: 7\n".to_owned();
    assert_eq!(fwtool(&["verify".as_ref(), image.as_os_str()]), (Some(1), expected.to_owned(), failed));
}

#[test]
fn verify_checks_the_tables_of_boot_cfg_and_the_programs_as_the_ila_does() {
    let dir = Workdir::new("verify-deep");
    let failures = |name: &str, bytes: &[u8]| {
        let image = dir.file(name, bytes);
        let (code, stdout, _) = fwtool(&["verify".as_ref(), image.as_os_str()]);
        assert_eq!(code, Some(1), "{name}");
        stdout.lines().filter(|line| line.starts_with("[FAIL]")).map(str::to_owned).collect::<Vec<_>>()
    };
    let good = common::synthetic_image();
    // Every sum is right in these images.
    let with = |offset: usize, byte: u8| {
        let mut bytes = good.clone();
        bytes[offset] = byte;
        recalculate_checksum8(&mut bytes).unwrap();
        bytes
    };
    let mark = "[FAIL] initstring: unreadable: byte 0x160b is 0x00, expected 0xa5";
    assert_eq!(failures("mark.bin", &with(0x28_160b, 0)), [mark]);
    assert_eq!(failures("empty.bin", &with(0x28_1608, 0)), ["[FAIL] initstring: 0 records, keys: "]);
    let cld = "[FAIL] CLD tables: SATA G1 (LE), none, SAS G2 (LE), SAS G3 (LE)";
    assert_eq!(failures("cld.bin", &with(0x2b_808c, 0)), [cld]);
    let rom = "[FAIL] Option ROM: x86 Legacy (checksum != 0x00) (1024 B, 103c:323a); EFI (512 B, 103c:3230)";
    assert_eq!(failures("rom.bin", &with(0x34_0100, 0)), [rom]);

    // The buffer the ILA unpacks to starts at 0x004a0000.
    let elf = build_mips_park_elf(0x804a_0000);
    for (name, end) in [("aap1.mem", "4effff"), ("aap2.mem", "5fffff"), ("firmware.stp", "5fffff")] {
        let bytes = replace_container(&good, name, &elf, None).unwrap().image;
        let line = format!(
            "[FAIL] {name}: cannot be loaded by ILA: ILA will reject segment 0: 0x10 B at 0x804a0000 overlaps \
             ILA memory 0x004a0000..0x00{end}"
        );
        assert_eq!(failures(name, &bytes), [line]);
    }
    // `boot_cfg` gives the buffer of AAP1 0x1000 bytes in place of 0x50000.
    let mut short = with(0x28_1005, 0);
    short[0x28_1006] = 0x10;
    recalculate_checksum8(&mut short).unwrap();
    let line = "[FAIL] aap1.mem: cannot be loaded by ILA: ELF size is 4112 B, ILA unpack buffer is 4096 B; \
                strip unused sections";
    assert_eq!(failures("buffer.bin", &short), [line]);
}

/// Optional test against the proprietary HPE stock 6.64 firmware image.
/// Set `PM8011_STOCK_FW` to the image path to run it; skips cleanly when unset or empty.
#[test]
fn verify_accepts_the_stock_image() {
    let Some(image) = stock::path() else { return };
    let (code, stdout, stderr) = fwtool(&["verify".as_ref(), image.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");
    assert!(stdout.ends_with("\n[OK  ] ILA version: 02.31\n"), "{stdout}");

    let dir = Workdir::new("stock-wcs");
    let (code, stdout, stderr) = fwtool(&["extract-wcs".as_ref(), image.as_os_str(), dir.0.join("out").as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""));
    let known: Vec<_> = stdout.lines().filter_map(|line| line.rsplit_once("  ")).map(|(_, known)| known).collect();
    assert_eq!(known, ["matches 6.64 rev B", "matches 6.64 rev C"]);
}

/// Returns a dump of a card: the synthetic image in the first bank, one with another `aap1.mem` in the second one.
fn live_dump() -> (Vec<u8>, Vec<u8>) {
    let first = common::synthetic_image();
    let second = replace_container(&first, "aap1.mem", &build_mips_park_elf(0x8018_0000), None).unwrap().image;
    (live::dump(&first, &second, 2), second)
}

const INSPECTED_LIVE_DUMP: &str = "  \
  image without ILA: selector sector occupies its space
  SHA-256    d80ee669f5fe33f88da8f0a398ca2ff345ba4cde2fe221ed435c763c763b7499 (0x410000..0x78ffff)
  ILA sum    0x00 (expected 0x00)
  CRC-32     valid for all slots (6)
  SANDMAN    BB=2.00 FW=6.63
  SANDMAN    none (tail @ 0x7f0000)
  subsystem 103c:3241 (HPE Smart Array P212) (boot_cfg default; ILA overrides actual ID)
  GSM        queue 9: depth 0x400, 3 of 128 rings active
  unpack     AAP1 0x804a0000+0x50000, AAP2 and IOP 0x804a0000+0x160000
  ILA slots  0xb8290000+0x10000, 0xb8200000+0x40000, 0xb8010100+0x9ff00 (aap1.mem, aap2.mem, firmware.stp)
  initstring 4 records, keys: 0x01 0x06 0xf0
  CLD        SATA G1 (LE), SATA G2 (LE), SAS G2 (LE), SAS G3 (LE)
  CPQ_LZH containers: 8
";

#[test]
fn inspect_describes_a_second_bank_without_an_ila() {
    let dir = Workdir::new("inspect-live");
    let (mut dump, _) = live_dump();
    let path = dir.file("dump.bin", &dump);
    let (code, stdout, stderr) = fwtool(&["inspect".as_ref(), path.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""));
    let (_, bank) = stdout.split_once("\nBank 2 @ 0x400000\n").unwrap();
    assert_eq!(bank, INSPECTED_LIVE_DUMP);

    // A damaged slot, no mark of the initstring and of a CLD table, another slot table, a header at the end.
    dump[0x4b_0000] = 0;
    dump[0x68_160b] = 0;
    dump[0x6b_8000] = 0;
    dump[0x68_1029] = 0;
    dump.copy_within(0x41_0000..0x41_0100, 0x7f_0000);
    let path = dir.file("damaged.bin", &dump);
    let (_, stdout, _) = fwtool(&["inspect".as_ref(), path.as_os_str()]);
    let (_, bank) = stdout.split_once("\nBank 2 @ 0x400000\n").unwrap();
    let expected = [
        "  CRC-32     MISMATCH: uncompressed IOP",
        "  SANDMAN    BB=2.00 FW=6.63 (tail @ 0x7f0000)",
        "  ILA slots  0xb8290000+0x10000, 0xb8000000+0x40000, 0xb8010100+0x9ff00 — MISMATCH: \
         slot aap2.mem entry points to 0xb8000000, 0x40000 B, which does not match image slot",
        "  initstring unreadable: byte 0x160b is 0x00, expected 0xa5",
        "  CLD        none, SATA G2 (LE), SAS G2 (LE), SAS G3 (LE)",
    ];
    for line in expected {
        assert!(bank.lines().any(|found| found == line), "{line}\n{bank}");
    }
}

#[test]
fn extract_bank_writes_an_image_that_verify_accepts_and_overwrites_nothing() {
    let dir = Workdir::new("extract-bank");
    let (dump, second) = live_dump();
    let path = dir.file("dump.bin", &dump);
    let output = dir.0.join("bank.bin");
    let args = |bank| ["extract-bank".as_ref(), path.as_os_str(), bank, output.as_os_str()];
    let expected = "\
ILA:     0x000000..0x00ffff of dump, from bank 1
Bank 2:  0x410000..0x7fffff of dump
SANDMAN: bank 2 @ 0x7f0000 is erased, copied header from @ 0x010000 to @ 0x3f0000
SHA-256: 0f811713b451cfdbac64e72b39332deab934fdb1bb5bb5d9175040baa0ccde23
";
    assert_eq!(fwtool(&args("2".as_ref())), (Some(0), expected.to_owned(), String::new()));
    assert!(fs::read(&output).unwrap() == second);
    assert_eq!(fwtool(&["verify".as_ref(), output.as_os_str()]).0, Some(0));

    fs::write(&output, b"mine").unwrap();
    assert_eq!(fwtool(&args("2".as_ref())).0, Some(1));
    assert_eq!(fs::read(&output).unwrap(), b"mine");

    fs::remove_file(&output).unwrap();
    let expected = "\
Bank 1:  0x000000..0x3fffff of dump unchanged
SHA-256: f31f64a68cd427a8efc1f9e51384c14a9ec69a217d365901c0410082aadf8c4e
";
    assert_eq!(fwtool(&args("1".as_ref())), (Some(0), expected.to_owned(), String::new()));
    assert!(fs::read(&output).unwrap() == common::synthetic_image());
}

#[test]
fn extract_bank_refuses_a_damaged_bank_and_writes_nothing() {
    let dir = Workdir::new("damaged-bank");
    let (good, _) = live_dump();
    let output = dir.0.join("bank.bin");
    let run = |name: &str, dump: &[u8]| {
        let path = dir.file(name, dump);
        let result = fwtool(&["extract-bank".as_ref(), path.as_os_str(), "2".as_ref(), output.as_os_str()]);
        assert!(!output.exists(), "{name}");
        (path, result)
    };
    let mut dump = good.clone();
    dump[0x70_0000] = 0;
    let (path, result) = run("sum.bin", &dump);
    let error = format!("pm8011-fwtool: {path:?}, bank 2: ILA checksum is 0x01, expected 0x00\n");
    assert_eq!(result, (Some(1), String::new(), error));

    // The sums do not cover the ILA of the first bank, the report of the checks does.
    let mut dump = good;
    let version = dump.windows(3).position(|window| window == b"PMC").unwrap();
    dump[version] = b'X';
    let (_, (code, stdout, stderr)) = run("ila.bin", &dump);
    assert_eq!((code, stderr.as_str()), (Some(1), "pm8011-fwtool: checks failed: 1\n"));
    assert!(stdout.ends_with("\n[FAIL] ILA version: missing string \"PMC ILA: ILA version: \"\n"), "{stdout}");
}

const COMPARED_BANKS: &str = "\
[!] SHA-256 of full 4 MiB: f31f64a68cd427a8efc1f9e51384c14a9ec69a217d365901c0410082aadf8c4e -> 92703553da6028ab182db94b757a1177e82bee884afc7cf9d624772df58d97c5
[!] SHA-256 0x010000..0x38ffff: 68d05ef0341eef51dad56c6743c8e1ccd13dec7798a62c344419e10c2445bab5 -> d80ee669f5fe33f88da8f0a398ca2ff345ba4cde2fe221ed435c763c763b7499
[=] SANDMAN: BB=2.00 FW=6.63
[!] ILA: SHA-256 581f9b1e6dd42dee4af2643be701375eb422a356846d59da9b3cf31a2680bf9f -> none, selector sector occupies its space
[=] boot_cfg PCIe: subsystem 103c:3241 (HPE Smart Array P212), class 73:74:75
[=] boot_cfg GSM: queue 9: depth 0x400, 3 of 128 rings active
[=] boot_cfg unpack buffers: AAP1 0x804a0000+0x50000, AAP2 and IOP 0x804a0000+0x160000
[=] boot_cfg ILA slots: 0xb8290000+0x10000, 0xb8200000+0x40000, 0xb8010100+0x9ff00 (aap1.mem, aap2.mem, firmware.stp)
[=] boot_cfg initstring: 4 records, keys: 0x01 0x06 0xf0
[=] CLD: SATA G1 (LE), SATA G2 (LE), SAS G2 (LE), SAS G3 (LE)
[=] Option ROM: 1536 B, CRC-32 0xbab19b23
[=] Flash WCS (0x300000): none
[=] slot firmware.stp: CRC-32 0x6ecfc6e5
[=] slot uncompressed IOP: CRC-32 0x59b4ae88
[=] slot aap2.mem: CRC-32 0x0a8cf855
[=] slot aap2_zmr.mem: CRC-32 0x27cc1322
[!] slot aap1.mem: CRC-32 0x29f0c244 -> CRC-32 0x20d91663
[=] slot aap1_zmr.mem: CRC-32 0xe4826a39
[=] container firmware.stp: 4112 B, CRC-32 0x1b42ebd0
[=] container HOSTINIT.TMP: 11 B, CRC-32 0xe038ee85
[=] container orca.tmp: 4 B, CRC-32 0x0e066c86
[=] container aap2.mem: 4112 B, CRC-32 0x974d9328
[=] container aap2_zmr.mem: 13 B, CRC-32 0xca1c9809
[!] container aap1.mem: 4112 B, CRC-32 0x849e7275 -> 4112 B, CRC-32 0x124a0231
[=] container aap1_zmr.mem: 13 B, CRC-32 0x110b309e
[=] container flash.tmp: 30 B, CRC-32 0x2fb4506b
[!] tail 0x390000..0x3fffff: SANDMAN BB=2.00 FW=6.63 -> no SANDMAN

Differences: 6
";

#[test]
fn diff_compares_the_banks_of_a_dump() {
    let dir = Workdir::new("diff-banks");
    let (mut dump, _) = live_dump();
    let path = dir.file("dump.bin", &dump);
    let expected =
        format!("A: {path:?}, bank 1\nB: {path:?}, bank 2; offsets are relative to bank start\n\n{COMPARED_BANKS}");
    assert_eq!(fwtool(&["diff".as_ref(), path.as_os_str()]), (Some(0), expected, String::new()));

    dump[0x40_0001..].fill(0xff);
    let path = dir.file("erased.bin", &dump);
    let error = format!("pm8011-fwtool: {path:?}, bank 2: bank is erased\n");
    assert_eq!(fwtool(&["diff".as_ref(), path.as_os_str()]), (Some(1), String::new(), error));
}

#[test]
fn diff_names_every_part_that_differs_between_two_images() {
    let dir = Workdir::new("diff-images");
    let good = common::synthetic_image();
    let a = dir.file("a.bin", &good);
    let run = |b: &Path| {
        let (code, stdout, stderr) = fwtool(&["diff".as_ref(), a.as_os_str(), b.as_os_str()]);
        assert_eq!((code, stderr.as_str()), (Some(0), ""));
        let is_different = |line: &&str| line.starts_with("[!]");
        let parts: Vec<_> = stdout.lines().filter(is_different).map(str::to_owned).collect();
        assert!(stdout.ends_with(&format!("\n\nDifferences: {}\n", parts.len())), "{stdout}");
        parts
    };
    assert_eq!(run(&a), [""; 0]);

    let mut other = good;
    let patches: [(usize, &[u8]); 13] = [
        (0, b"\0"),
        (0x01_0018, b"4"),
        (0x0b_0000, b"\0"),
        (0x1c_0014, b"\0"),
        (0x28_0684, b"\0\x08"),
        (0x28_0693, b"\x10"),
        (0x28_101f, b"\0"),
        (0x28_1065, b"\x45"),
        (0x28_1613, b"\x01"),
        (0x2b_8010, b"\0"),
        (0x2c_0007, b"other.tmp"),
        (0x34_0100, b"\0"),
        (0x3a_0000, b"\0"),
    ];
    for (offset, patch) in patches {
        other[offset..offset + patch.len()].copy_from_slice(patch);
    }
    let b = dir.file("b.bin", &other);
    let expected = [
        "[!] SANDMAN: BB=2.00 FW=6.63 -> BB=2.00 FW=6.64",
        "[!] ILA: SHA-256 581f9b1e6dd42dee4af2643be701375eb422a356846d59da9b3cf31a2680bf9f -> SHA-256 87bcc190161b874f75e35a4725d0f980713c24f12be4e6a4c3870effa04caefc",
        "[!] boot_cfg PCIe: subsystem 103c:3241 (HPE Smart Array P212), class 73:74:75 -> subsystem 103c:3245 (HPE Smart Array P410i), class 73:74:75",
        "[!] boot_cfg GSM: queue 9: depth 0x400, 3 of 128 rings active -> queue 9: depth 0x410, 4 of 128 rings active",
        "[!] boot_cfg ILA slots: 0xb8290000+0x10000, 0xb8200000+0x40000, 0xb8010100+0x9ff00 (aap1.mem, aap2.mem, firmware.stp), contents differ",
        "[!] boot_cfg initstring: 4 records, keys: 0x01 0x06 0xf0, contents differ",
        "[!] CLD: SATA G1 (LE), SATA G2 (LE), SAS G2 (LE), SAS G3 (LE), contents differ",
        "[!] Option ROM: 1536 B, CRC-32 0xbab19b23 -> 1536 B, CRC-32 0x958dd8b8",
        "[!] slot uncompressed IOP: CRC-32 0x59b4ae88 -> CRC-32 0x3c6d24dc",
        "[!] container HOSTINIT.TMP: 11 B, CRC-32 0xe038ee85 -> failed to decompress: unpacked data checksum is 0x91, header has 0x00",
        "[!] container flash.tmp: 30 B, CRC-32 0x2fb4506b -> missing",
        "[!] container other.tmp: missing -> 30 B, CRC-32 0x2fb4506b",
        "[!] tail 0x390000..0x3fffff: SANDMAN BB=2.00 FW=6.63, contents differ",
    ];
    // The two digests of the whole come first.
    assert_eq!(run(&b)[2..], expected);
}

#[test]
fn extract_writes_every_component_and_overwrites_nothing() {
    let dir = Workdir::new("extract");
    let bytes = common::synthetic_image();
    let image = dir.file("firmware.bin", &bytes);
    let out = dir.0.join("new/out");
    let args = ["extract".as_ref(), image.as_os_str(), out.as_os_str()];
    let (code, _, stderr) = fwtool(&args);
    assert_eq!((code, stderr.as_str()), (Some(0), ""));

    let expected = [
        "HOSTINIT.TMP",
        "aap1.mem",
        "aap1_zmr.mem",
        "aap2.mem",
        "aap2_zmr.mem",
        "cinfo_0.bin",
        "cinfo_1.bin",
        "cinfo_2.bin",
        "firmware.stp",
        "flash.tmp",
        "option_rom.bin",
        "orca.tmp",
    ];
    assert_eq!(names(&out), expected);
    let read = |name: &str| fs::read(out.join(name)).unwrap();
    assert_eq!(read("aap1_zmr.mem"), b"\x7fELF aap1 zmr");
    assert_eq!(read("cinfo_2.bin"), b"PMC ILA: ILA version: 02.31\n");
    assert_eq!(read("option_rom.bin"), &bytes[0x34_0000..0x34_0600]);

    // The last file to be written is in the way: none of the others appears.
    fs::remove_dir_all(&out).unwrap();
    fs::create_dir(&out).unwrap();
    fs::write(out.join("cinfo_2.bin"), b"mine").unwrap();
    let error = format!("pm8011-fwtool: failed to write {:?}: entity already exists\n", out.join("cinfo_2.bin"));
    assert_eq!(fwtool(&args), (Some(1), String::new(), error));
    assert_eq!(names(&out), ["cinfo_2.bin"]);
    assert_eq!(read("cinfo_2.bin"), b"mine");
}

#[test]
fn extract_takes_back_its_files_when_two_components_have_one_name() {
    let dir = Workdir::new("extract-twice");
    let mut bytes = common::synthetic_image();
    let twin = CpqLzhContainer::encode("orca.tmp", [0; 5], b"twin").unwrap();
    bytes[0x30_0000..0x30_0000 + twin.len()].copy_from_slice(&twin);
    let image = dir.file("firmware.bin", &bytes);
    let out = dir.0.join("out");
    assert_eq!(fwtool(&["extract".as_ref(), image.as_os_str(), out.as_os_str()]).0, Some(1));
    assert_eq!(names(&out), [""; 0]);
}

#[test]
fn extract_wcs_writes_both_tables_and_overwrites_nothing() {
    let dir = Workdir::new("extract-wcs");
    let elf = aap2::elf();
    let bytes = replace_container(&common::synthetic_image(), "aap2.mem", &elf, None).unwrap().image;
    let image = dir.file("firmware.bin", &bytes);
    let out = dir.0.join("new/out");
    let args = ["extract-wcs".as_ref(), image.as_os_str(), out.as_os_str()];
    let expected = "\
wcs_rev1.bin  VMA 0x9c871000  ELF 0x000200  SHA-256 8a007b287d8c8e98534a5e3237cd20a50167935791d3d50559b88237e2992ad2  not from 6.64: unknown table
wcs_rev2.bin  VMA 0x9c871800  ELF 0x000a00  SHA-256 7b3967db35b86e6210a6cf4c17d129204e262585b921fb97c309f0ee7215977c  not from 6.64: unknown table
";
    assert_eq!(fwtool(&args), (Some(0), expected.to_owned(), String::new()));
    assert_eq!(fs::read(out.join("wcs_rev1.bin")).unwrap(), elf[0x200..0xa00]);
    assert_eq!(fs::read(out.join("wcs_rev2.bin")).unwrap(), elf[0xa00..0x1200]);

    // A conflict with the second file leaves no first one either.
    fs::write(out.join("wcs_rev2.bin"), b"mine").unwrap();
    fs::remove_file(out.join("wcs_rev1.bin")).unwrap();
    assert_eq!(fwtool(&args).0, Some(1));
    assert_eq!(names(&out), ["wcs_rev2.bin"]);
    assert_eq!(fs::read(out.join("wcs_rev2.bin")).unwrap(), b"mine");
}

#[test]
fn extract_wcs_refuses_words_that_are_no_microcode_and_writes_nothing() {
    let dir = Workdir::new("garbage-wcs");
    let mut elf = aap2::elf();
    elf[0xa00..0x1200].fill(0xff);
    let bytes = replace_container(&common::synthetic_image(), "aap2.mem", &elf, None).unwrap().image;
    let image = dir.file("firmware.bin", &bytes);
    let out = dir.0.join("out");
    let error = "pm8011-fwtool: aap2.mem: WCS rev 2: data at 0x9c871800 is not microcode: all words equal 0xffffffff; \
                 image may not be version 6.64\n";
    let args = ["extract-wcs".as_ref(), image.as_os_str(), out.as_os_str()];
    assert_eq!(fwtool(&args), (Some(1), String::new(), error.to_owned()));
    assert!(!out.exists());
}

#[test]
fn extract_wcs_names_what_is_missing_and_writes_nothing() {
    let dir = Workdir::new("no-wcs");
    let mut bytes = common::synthetic_image();
    let out = dir.0.join("out");
    let stderr_for = |name, bytes: &[u8]| {
        let image = dir.file(name, bytes);
        let (code, stdout, stderr) = fwtool(&["extract-wcs".as_ref(), image.as_os_str(), out.as_os_str()]);
        assert_eq!((code, stdout.as_str(), out.exists()), (Some(1), "", false), "{name}");
        stderr
    };
    let no_sections =
        "pm8011-fwtool: aap2.mem: not a little-endian MIPS ELF32: section header table is missing or corrupted\n";
    assert_eq!(stderr_for("other.bin", &bytes), no_sections);
    bytes[0x20_0000] = b'X';
    assert_eq!(stderr_for("absent.bin", &bytes), "pm8011-fwtool: aap2.mem: container aap2.mem not found in image\n");
}

#[test]
fn patch_ila_checksum_writes_a_copy_with_a_zero_sum_and_overwrites_nothing() {
    let dir = Workdir::new("patch");
    let good = common::synthetic_image();
    let mut bad = good.clone();
    bad[0x38_ffff] = 0x97;
    // A boot block of one's own: no table of the stock ILA.
    bad[..0x1_0000].fill(0xff);
    let input = dir.file("input.bin", &bad);
    let output = dir.0.join("output.bin");
    let args = ["patch-ila-checksum".as_ref(), input.as_os_str(), output.as_os_str()];
    let expected = "ILA checksum: 0x3c -> 0x00\nByte 0x38ffff: 0x97 -> 0x5b\n";
    assert_eq!(fwtool(&args), (Some(0), expected.to_owned(), String::new()));
    let written = fs::read(&output).unwrap();
    assert!(written[..0x38_ffff] == bad[..0x38_ffff] && written[0x38_ffff..] == good[0x38_ffff..]);
    assert!(fs::read(&input).unwrap() == bad);

    fs::write(&output, b"mine").unwrap();
    assert_eq!(fwtool(&args).0, Some(1));
    assert_eq!(fs::read(&output).unwrap(), b"mine");
    let short = dir.file("short.bin", b"short");
    let other = dir.0.join("other.bin");
    let args = ["patch-ila-checksum".as_ref(), short.as_os_str(), other.as_os_str()];
    assert_eq!((fwtool(&args).0, other.exists()), (Some(1), false));
}

const BOOTBLOCK_WARNING: &str = "\
WARNING: the ILA bootblock has no backup copy. The controller always boots from the first 64 KiB of flash;
the second bank cannot recover from a bad bootblock, and only an external programmer can restore the card.
This is especially dangerous on embedded controllers such as the P410i, which cannot be removed or replaced.
";

#[test]
fn patch_bootblock_names_the_embedded_board_of_the_base() {
    let dir = Workdir::new("embedded-bootblock");
    let mut bytes = common::synthetic_image();
    bytes[0x28_1065] = 0x45;
    let base = dir.file("base.bin", &bytes);
    let block = dir.file("boot.bin", b"boot");
    let output = dir.0.join("output.bin");
    let (code, _, stderr) =
        fwtool(&["patch-bootblock".as_ref(), base.as_os_str(), block.as_os_str(), output.as_os_str()]);
    let board = "This image's boot_cfg targets 103c:3245 (HPE Smart Array P410i): controller is embedded\n";
    assert_eq!((code, stderr), (Some(0), format!("{BOOTBLOCK_WARNING}{board}")));
}

#[test]
fn patch_bootblock_writes_a_copy_with_the_block_and_a_zero_sum_and_overwrites_nothing() {
    let dir = Workdir::new("patch-bootblock");
    let good = common::synthetic_image();
    let mut bad = good.clone();
    bad[0x38_ffff] = 0x97;
    let base = dir.file("base.bin", &bad);
    let block = dir.file("boot.bin", b"boot");
    let output = dir.0.join("output.bin");
    let args = ["patch-bootblock".as_ref(), base.as_os_str(), block.as_os_str(), output.as_os_str()];
    let expected = "Bootblock:    4 B of 65536 B, remainder erased\nILA checksum: 0x3c -> 0x00\n";
    assert_eq!(fwtool(&args), (Some(0), expected.to_owned(), BOOTBLOCK_WARNING.to_owned()));
    let written = fs::read(&output).unwrap();
    assert!(written[..4] == *b"boot" && written[4..0x1_0000].iter().all(|byte| *byte == 0xff));
    assert!(written[0x1_0000..] == good[0x1_0000..]);
    assert!(fs::read(&base).unwrap() == bad);

    fs::write(&output, b"mine").unwrap();
    assert_eq!(fwtool(&args).0, Some(1));
    assert_eq!(fs::read(&output).unwrap(), b"mine");
}

#[test]
fn patch_bootblock_names_the_file_of_a_wrong_size_and_writes_nothing() {
    let dir = Workdir::new("bad-bootblock");
    let base = dir.file("base.bin", &common::synthetic_image());
    let long = dir.file("long.bin", &[0; 0x1_0001]);
    let output = dir.0.join("output.bin");
    let block_error = format!("{long:?}: bootblock size is 65537 B, expected 1 to 65536 B");
    let base_error =
        format!("{long:?} is not a PM8011 firmware image: image size is 65537 B, expected exactly 4194304 B (4 MiB)");
    for (base, block, error) in [(&base, &long, block_error), (&long, &base, base_error)] {
        let args = ["patch-bootblock".as_ref(), base.as_os_str(), block.as_os_str(), output.as_os_str()];
        assert_eq!(fwtool(&args), (Some(1), String::new(), format!("pm8011-fwtool: {error}\n")));
        assert!(!output.exists());
    }
}

#[test]
fn replace_container_writes_a_copy_that_verify_accepts_and_overwrites_nothing() {
    let dir = Workdir::new("replace");
    let base_bytes = common::synthetic_image();
    let base = dir.file("base.bin", &base_bytes);
    let program = build_mips_park_elf(0x8018_0000);
    let payload = dir.file("payload.elf", &program);
    let output = dir.0.join("output.bin");
    let args = |name| ["replace-container".as_ref(), base.as_os_str(), name, payload.as_os_str(), output.as_os_str()];
    let expected = "\
Container:     aap1.mem @ 0x290000, 4112 B -> 195 B
Slot:          195 / 65007 B (64812 B free)
Slot CRC-32:   0x20d91663
Byte 0x38ffff: 0x5b -> 0x0c
";
    assert_eq!(fwtool(&args("aap1.mem".as_ref())), (Some(0), expected.to_owned(), String::new()));
    assert!(fs::read(&base).unwrap() == base_bytes);
    let written = fs::read(&output).unwrap();
    assert!(written == replace_container(&base_bytes, "aap1.mem", &program, None).unwrap().image);
    assert_eq!(fwtool(&["verify".as_ref(), output.as_os_str()]).0, Some(0));

    fs::write(&output, b"mine").unwrap();
    assert_eq!(fwtool(&args("aap1.mem".as_ref())).0, Some(1));
    assert_eq!(fs::read(&output).unwrap(), b"mine");

    fs::remove_file(&output).unwrap();
    let absent = "pm8011-fwtool: absent.mem: container absent.mem not found in image\n".to_owned();
    assert_eq!(fwtool(&args("absent.mem".as_ref())), (Some(1), String::new(), absent));
    assert!(!output.exists());
    let (code, stdout, _) = fwtool(&args("orca.tmp".as_ref()));
    assert_eq!(code, Some(0));
    assert!(stdout.contains("\nSlot CRC-32:   none: slot has no trailer\n"), "{stdout}");
}

#[test]
fn check_elf_describes_a_program_or_tells_why_the_ila_refuses_it() {
    let dir = Workdir::new("check-elf");
    let elf = dir.file("park.elf", &build_mips_park_elf(0x8050_0000));
    let expected = "\
Entry point: 0x80500000
Size:        4112 B, ILA unpack buffer is 327680 B

PT_LOAD
  0x80500000  filesz      16 B  memsz      16 B  align 0x1000  R-X

ILA checks for AAP1 (aap1.mem) passed
";
    assert_eq!(fwtool(&["check-elf".as_ref(), elf.as_os_str()]), (Some(0), expected.to_owned(), String::new()));

    let error = format!(
        "pm8011-fwtool: {elf:?} cannot be loaded by ILA: ILA will reject segment 0: 0x10 B at 0x80500000 \
         overlaps ILA memory 0x004a0000..0x005fffff\n"
    );
    let args = ["check-elf".as_ref(), elf.as_os_str(), "aap2".as_ref()];
    assert_eq!(fwtool(&args), (Some(1), String::new(), error));

    // An aligned address does not help when the offset in the file has another remainder.
    let mut bytes = build_mips_park_elf(0x8018_0000);
    bytes[0x38..0x3c].copy_from_slice(&0x10_u32.to_le_bytes());
    bytes[0x50..0x54].copy_from_slice(&0x40_u32.to_le_bytes());
    let elf = dir.file("offset.elf", &bytes);
    let error = format!(
        "pm8011-fwtool: {elf:?} cannot be loaded by ILA: ILA will reject segment 0: p_vaddr 0x80180000 and p_offset \
         0x10 are not congruent modulo p_align 0x40 (0xaa000016)\n"
    );
    assert_eq!(fwtool(&["check-elf".as_ref(), elf.as_os_str()]), (Some(1), String::new(), error));
}

#[test]
fn check_elf_marks_a_program_that_needs_a_longer_unpack_buffer() {
    let dir = Workdir::new("check-large-elf");
    let check = |name: &str, vaddr, size| {
        let mut bytes = build_mips_park_elf(vaddr);
        bytes.resize(size, 0);
        let elf = dir.file(name, &bytes);
        let result = fwtool(&["check-elf".as_ref(), elf.as_os_str()]);
        (elf, result)
    };
    let expected = "\
Entry point: 0x80180000
Size:        1441792 B, ILA unpack buffer is 1441792 B
WARNING:     ELF exceeds stock buffer 327680 B: build-hba-image will expand it at boot_cfg + 0x1004 (unless --aap1-slot keep; verified against ILA 02.31 code, not yet tested on hardware)

PT_LOAD
  0x80180000  filesz      16 B  memsz      16 B  align 0x1000  R-X

ILA checks for AAP1 (aap1.mem) passed
";
    assert_eq!(check("large.elf", 0x8018_0000, 0x16_0000).1, (Some(0), expected.to_owned(), String::new()));

    // The same address is free beside the stock buffer.
    assert_eq!(check("free.elf", 0x8050_0000, 0x5_0000).1.0, Some(0));
    let (elf, result) = check("inside.elf", 0x8050_0000, 0x5_0001);
    let error = format!(
        "pm8011-fwtool: {elf:?} cannot be loaded by ILA: ILA will reject segment 0: 0x10 B at 0x80500000 overlaps \
         ILA memory 0x004a0000..0x005fffff\n"
    );
    assert_eq!(result, (Some(1), String::new(), error));
    let (elf, result) = check("too-large.elf", 0x8018_0000, 0x16_0001);
    let error = format!(
        "pm8011-fwtool: {elf:?} cannot be loaded by ILA: ELF size is 1441793 B, ILA unpack buffer is 1441792 B; \
         strip unused sections\n"
    );
    assert_eq!(result, (Some(1), String::new(), error));
}

#[test]
fn build_hba_image_writes_an_image_that_verify_accepts_and_overwrites_nothing() {
    let dir = Workdir::new("build-hba");
    let base_bytes = common::synthetic_image();
    let program = build_mips_park_elf(0x8018_0000);
    let base = dir.file("base.bin", &base_bytes);
    let elf = dir.file("hba.elf", &program);
    let output = dir.0.join("output.bin");
    let args = |elf| ["build-hba-image".as_ref(), base.as_os_str(), elf, output.as_os_str()];
    let expected = "\
aap1.mem: 195 / 65007 B (64812 B free)
  @ 0x290000, ELF 4112 B, slot CRC-32 0x20d91663
aap2.mem: 195 / 261615 B (261420 B free)
  @ 0x200000, ELF 4112 B, slot CRC-32 0xcb0d257f
firmware.stp: 195 / 654575 B (654380 B free)
  @ 0x010100, ELF 4112 B, slot CRC-32 0xbb9748e7
aap1.mem slot: 0x290000, boot_cfg slot table unchanged from base image
ILA checksum: 0x00
SHA-256:      eafce6fce9b6418d796b2d2212993a09e85780183d63314468f174a8a39916e6
";
    assert_eq!(fwtool(&args(elf.as_os_str())), (Some(0), expected.to_owned(), String::new()));
    assert!(fs::read(&output).unwrap() == build_hba_image(&base_bytes, &program).unwrap().image);
    assert_eq!(fwtool(&["verify".as_ref(), output.as_os_str()]).0, Some(0));

    fs::write(&output, b"mine").unwrap();
    assert_eq!(fwtool(&args(elf.as_os_str())).0, Some(1));
    assert_eq!(fs::read(&output).unwrap(), b"mine");

    fs::remove_file(&output).unwrap();
    // The base is no ELF file: the error names the program, not the base.
    let error = format!(
        "pm8011-fwtool: {base:?} cannot be loaded by ILA: not a little-endian MIPS ELF32: missing 7f 45 4c 46 magic\n"
    );
    assert_eq!(fwtool(&args(base.as_os_str())), (Some(1), String::new(), error));
    assert!(!output.exists());
}

#[test]
fn build_hba_image_exchanges_the_aap_slots_and_verify_and_diff_see_it() {
    let dir = Workdir::new("aap1-slot");
    let base = dir.file("base.bin", &common::synthetic_image());
    let elf = dir.file("hba.elf", &build_mips_park_elf(0x8018_0000));
    let output = dir.0.join("output.bin");
    let args = [
        "build-hba-image".as_ref(),
        base.as_os_str(),
        elf.as_os_str(),
        output.as_os_str(),
        "--aap1-slot".as_ref(),
        "wide".as_ref(),
    ];
    let (code, stdout, stderr) = fwtool(&args);
    assert_eq!((code, stderr.as_str()), (Some(0), ""));
    let line = "aap1.mem slot: 0x200000, aap1.mem and aap2.mem entries swapped in boot_cfg \
                (verified against ILA 02.31 code, not yet tested on hardware)";
    assert_eq!(stdout.lines().find(|line| line.starts_with("aap1.mem slot:")), Some(line));

    let (code, stdout, stderr) = fwtool(&["verify".as_ref(), output.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");

    let (code, stdout, stderr) = fwtool(&["diff".as_ref(), base.as_os_str(), output.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""));
    let line = "[!] boot_cfg ILA slots: 0xb8290000+0x10000, 0xb8200000+0x40000, 0xb8010100+0x9ff00 (aap1.mem, \
                aap2.mem, firmware.stp) -> 0xb8200000+0x40000, 0xb8290000+0x10000, 0xb8010100+0x9ff00 (aap1.mem, \
                aap2.mem, firmware.stp)";
    assert_eq!(stdout.lines().find(|line| line.contains("boot_cfg ILA slots")), Some(line));
}

#[test]
fn build_hba_image_gives_a_large_program_the_longest_slot_and_buffer() {
    let dir = Workdir::new("aap1-max");
    let base = dir.file("base.bin", &common::synthetic_image());
    let mut program = build_mips_park_elf(0x8018_0000);
    program.resize(350 << 10, 0);
    let elf = dir.file("hba.elf", &program);
    let output = dir.0.join("output.bin");
    let run = |placement: &str| {
        fwtool(&[
            "build-hba-image".as_ref(),
            base.as_os_str(),
            elf.as_os_str(),
            output.as_os_str(),
            "--aap1-slot".as_ref(),
            placement.as_ref(),
        ])
    };
    let error = format!(
        "pm8011-fwtool: {elf:?} cannot be loaded by ILA: ELF size is 358400 B, ILA unpack buffer is 327680 B; \
         strip unused sections\n"
    );
    assert_eq!(run("keep"), (Some(1), String::new(), error));
    assert!(!output.exists());

    let (code, stdout, stderr) = run("max");
    assert_eq!((code, stderr.as_str()), (Some(0), ""));
    let expected = [
        "aap1.mem slot: 0x010100, aap1.mem and firmware.stp entries swapped in boot_cfg \
         (verified against ILA 02.31 code, not yet tested on hardware)",
        "aap1.mem unpack buffer: 327680 B -> 1441792 B at boot_cfg + 0x1004 \
         (verified against ILA 02.31 code, not yet tested on hardware)",
    ];
    let changes: Vec<_> = stdout.lines().filter(|line| line.contains("boot_cfg")).collect();
    assert_eq!(changes, expected);

    let (code, stdout, stderr) = fwtool(&["verify".as_ref(), output.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");

    let (_, stdout, _) = fwtool(&["inspect".as_ref(), output.as_os_str()]);
    let line = "  unpack     AAP1 0x804a0000+0x160000, AAP2 and IOP 0x804a0000+0x160000";
    assert_eq!(stdout.lines().find(|line| line.starts_with("  unpack")), Some(line));

    let (code, stdout, stderr) = fwtool(&["diff".as_ref(), base.as_os_str(), output.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""));
    let expected = [
        "[!] boot_cfg unpack buffers: AAP1 0x804a0000+0x50000, AAP2 and IOP 0x804a0000+0x160000 -> \
         AAP1 0x804a0000+0x160000, AAP2 and IOP 0x804a0000+0x160000",
        "[!] boot_cfg ILA slots: 0xb8290000+0x10000, 0xb8200000+0x40000, 0xb8010100+0x9ff00 (aap1.mem, aap2.mem, \
         firmware.stp) -> 0xb8010100+0x9ff00, 0xb8200000+0x40000, 0xb8290000+0x10000 (aap1.mem, aap2.mem, \
         firmware.stp)",
    ];
    let changes: Vec<_> = stdout.lines().filter(|line| line.starts_with("[!] boot_cfg")).collect();
    assert_eq!(changes, expected);
}

#[test]
fn an_overflow_names_the_slot_that_is_too_short_and_nothing_is_written() {
    let dir = Workdir::new("overflow");
    let mut bytes = common::synthetic_image();
    // `boot_cfg` gives `aap2.mem` 0x280 bytes, and the CRC-32 is where the trailer of such a slot has it.
    bytes[0x28_102c..0x28_1030].copy_from_slice(&0x280_u32.to_be_bytes());
    let crc = crc32_bzip2(&bytes[0x20_0000..0x20_0070]);
    bytes[0x20_0078..0x20_007c].copy_from_slice(&crc.to_be_bytes());
    let base = dir.file("base.bin", &bytes);
    let elf = dir.file("hba.elf", &build_mips_park_elf(0x8018_0000));
    let output = dir.0.join("output.bin");
    let error = "pm8011-fwtool: aap2.mem: container requires 195 B, slot aap2.mem capacity is only 111 B\n".to_owned();
    let args = ["build-hba-image".as_ref(), base.as_os_str(), elf.as_os_str(), output.as_os_str()];
    assert_eq!(fwtool(&args), (Some(1), String::new(), error.clone()));
    let args =
        ["replace-container".as_ref(), base.as_os_str(), "aap2.mem".as_ref(), elf.as_os_str(), output.as_os_str()];
    assert_eq!(fwtool(&args), (Some(1), String::new(), error));
    assert!(!output.exists());
}

#[test]
fn pack_lzh_writes_a_container_that_unpacks_to_the_input() {
    let dir = Workdir::new("pack");
    let payload = b"\x7fELF payload ".repeat(1000);
    let input = dir.file("input.bin", &payload);
    let output = dir.0.join("output.cpq");
    let (code, _, stderr) =
        fwtool(&["pack-lzh".as_ref(), "firmware.stp".as_ref(), input.as_os_str(), output.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""));

    let packed = fs::read(&output).unwrap();
    let container = CpqLzhContainer::parse(&packed, 0).unwrap();
    assert_eq!(container.name().as_str(), "firmware.stp");
    assert!(container.decompress() == Ok((payload, packed.len() - 29)));
}

#[test]
fn failures_and_wrong_usage_have_their_exit_codes() {
    let dir = Workdir::new("codes");
    let short = dir.file("short.bin", b"SANDMAN");
    let (code, stdout, stderr) = fwtool(&["inspect".as_ref(), short.as_os_str()]);
    let expected = format!(
        "pm8011-fwtool: {short:?} is not a PM8011 firmware image: image size is 7 B, expected exactly 4194304 B (4 MiB)\n"
    );
    assert_eq!((code, stdout.as_str(), stderr), (Some(1), "", expected));

    assert_eq!(fwtool(&["verify".as_ref(), Path::new("/nonexistent").as_os_str()]).0, Some(1));
    let (code, stdout, stderr) = fwtool(&["flash"]);
    assert_eq!((code, stdout.as_str()), (Some(2), ""));
    assert!(stderr.starts_with("pm8011-fwtool: unknown command \"flash\"\n\nUsage:"), "{stderr}");
    let (code, stdout, stderr) = fwtool(&["--help"]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""));
    assert!(stdout.starts_with("Usage:"), "{stdout}");
}

fn sample_efi_pe_x64() -> Vec<u8> {
    let mut pe = vec![0_u8; 600];
    pe[0..2].copy_from_slice(b"MZ");
    pe[0x3c..0x40].copy_from_slice(&0x80_u32.to_le_bytes());
    pe[0x80..0x84].copy_from_slice(b"PE\0\0");
    pe[0x84..0x86].copy_from_slice(&0x8664_u16.to_le_bytes());
    pe[0x84 + 16..0x84 + 18].copy_from_slice(&0x70_u16.to_le_bytes());
    pe[0x98..0x9a].copy_from_slice(&0x020b_u16.to_le_bytes());
    pe[0x98 + 0x44..0x98 + 0x46].copy_from_slice(&11_u16.to_le_bytes());
    pe
}

fn sample_legacy_rom_with_pnp(class_code: [u8; 3]) -> Vec<u8> {
    let mut rom = vec![0_u8; 1024];
    rom[0..2].copy_from_slice(&[0x55, 0xaa]);
    rom[2] = 2;
    rom[0x18..0x1a].copy_from_slice(&0x20_u16.to_le_bytes());
    rom[0x1a..0x1c].copy_from_slice(&0x40_u16.to_le_bytes());
    rom[0x20..0x24].copy_from_slice(b"PCIR");
    rom[0x24..0x26].copy_from_slice(&0x103c_u16.to_le_bytes());
    rom[0x26..0x28].copy_from_slice(&0x323a_u16.to_le_bytes());
    rom[0x2a..0x2c].copy_from_slice(&24_u16.to_le_bytes());
    rom[0x2d..0x30].copy_from_slice(&class_code);
    rom[0x30..0x32].copy_from_slice(&2_u16.to_le_bytes());
    rom[0x34] = 0;
    rom[0x35] = 0x80;
    rom[0x40..0x44].copy_from_slice(b"$PnP");
    rom[0x40 + 4] = 1;
    rom[0x40 + 5] = 2;
    rom[0x40 + 0x16..0x40 + 0x18].copy_from_slice(&0x0098_u16.to_le_bytes());
    let pnp_sum = sum8(&rom[0x40..0x60]);
    rom[0x40 + 9] = pnp_sum.wrapping_neg();
    rom
}

#[test]
fn build_option_rom_inspect_rom_and_build_hba_image_round_trip() {
    let dir = Workdir::new("option-rom-wcs-roundtrip");
    let legacy = dir.file("legacy.rom", &sample_legacy_rom_with_pnp(PciClass::Sas.class_code_pcir()));
    let uefi = dir.file("driver.efi", &sample_efi_pe_x64());
    let chain_path = dir.0.join("chain.rom");

    let (code, stdout, stderr) = fwtool(&[
        "build-option-rom".as_ref(),
        "--legacy".as_ref(),
        legacy.as_os_str(),
        "--uefi".as_ref(),
        uefi.as_os_str(),
        "--vid".as_ref(),
        "0x103c".as_ref(),
        "--did".as_ref(),
        "323a".as_ref(),
        chain_path.as_os_str(),
    ]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");
    assert!(stdout.contains("x86 Legacy (checksum OK, $PnP BCV 0x0098, class 01:07:00 SAS)"), "{stdout}");
    assert!(
        stdout.contains("EFI x64 (subsystem 11 (Boot Service Driver), uncompressed, class 01:07:00 SAS)"),
        "{stdout}"
    );

    // Existing file is never overwritten.
    assert_eq!(
        fwtool(&["build-option-rom".as_ref(), "--uefi".as_ref(), uefi.as_os_str(), chain_path.as_os_str()]).0,
        Some(1)
    );

    // inspect-rom describes the standalone chain including PCI class.
    let (code, stdout, stderr) = fwtool(&["inspect-rom".as_ref(), chain_path.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");
    assert!(stdout.contains("Size:    2048 B (images: 2)"), "{stdout}");
    assert!(
        stdout
            .contains("0x000000     1024 B  103c:323a  x86 Legacy (checksum OK, $PnP BCV 0x0098, class 01:07:00 SAS)"),
        "{stdout}"
    );
    assert!(
        stdout.contains(
            "0x000400     1024 B  103c:323a  EFI x64 (subsystem 11 (Boot Service Driver), uncompressed, class 01:07:00 SAS)"
        ),
        "{stdout}"
    );

    // Build HBA image with both --with-wcs and --option-rom: unknown WCS is rejected without --allow-unknown-wcs.
    let base_bytes = replace_container(&common::synthetic_image(), "aap2.mem", &aap2::elf(), None).unwrap().image;
    let base = dir.file("base.bin", &base_bytes);
    let hba = dir.file("hba.elf", &build_mips_park_elf(0x8018_0000));
    let out = dir.0.join("hba.bin");
    let (code, _, stderr) = fwtool(&[
        "build-hba-image".as_ref(),
        base.as_os_str(),
        hba.as_os_str(),
        out.as_os_str(),
        "--with-wcs".as_ref(),
        "--option-rom".as_ref(),
        chain_path.as_os_str(),
    ]);
    assert_eq!(code, Some(1));
    assert!(stderr.contains("--allow-unknown-wcs"), "{stderr}");
    assert!(!out.exists());

    let (code, stdout, stderr) = fwtool(&[
        "build-hba-image".as_ref(),
        base.as_os_str(),
        hba.as_os_str(),
        out.as_os_str(),
        "--with-wcs".as_ref(),
        "--allow-unknown-wcs".as_ref(),
        "--option-rom".as_ref(),
        chain_path.as_os_str(),
    ]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");
    assert!(stdout.contains("Flash WCS: rev1 CRC-32 0x"), "{stdout}");
    assert!(stdout.contains("Option ROM: x86 Legacy (checksum OK, $PnP BCV 0x0098, class 01:07:00 SAS)"), "{stdout}");
    assert!(stdout.contains("EFI x64"), "{stdout}");

    // Mismatched --pci-class raid against SAS Option ROM is refused.
    let mismatch_out = dir.0.join("mismatch.bin");
    let (code, _, stderr) = fwtool(&[
        "build-hba-image".as_ref(),
        base.as_os_str(),
        hba.as_os_str(),
        mismatch_out.as_os_str(),
        "--option-rom".as_ref(),
        chain_path.as_os_str(),
        "--pci-class".as_ref(),
        "raid".as_ref(),
    ]);
    assert_eq!(code, Some(1));
    assert!(stderr.contains("does not match requested RAID (01:04:00)"), "{stderr}");
    assert!(!mismatch_out.exists());

    // Rebuilding from the HBA image with --with-wcs reuses the validated PM8011WC package cleanly.
    let rebuilt = dir.0.join("hba-rebuilt.bin");
    let (code, stdout, stderr) = fwtool(&[
        "build-hba-image".as_ref(),
        out.as_os_str(),
        hba.as_os_str(),
        rebuilt.as_os_str(),
        "--with-wcs".as_ref(),
        "--allow-unknown-wcs".as_ref(),
    ]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");
    assert!(stdout.contains("Flash WCS: rev1 CRC-32 0x"), "{stdout}");

    // diff reports both the Flash WCS and the synced boot_cfg PCI class difference (73:74:75 -> 01:07:00 SAS).
    let (code, stdout, stderr) = fwtool(&["diff".as_ref(), base.as_os_str(), out.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");
    assert!(stdout.contains("[!] Flash WCS (0x300000): none -> rev1 CRC-32 0x"), "{stdout}");
    assert!(
        stdout.contains("class 73:74:75 -> subsystem 103c:3241 (HPE Smart Array P212), class 01:07:00 SAS"),
        "{stdout}"
    );

    // verify reports Option ROM and Flash WCS (0x300000), and catches boot_cfg/PCIR class mismatch.
    let (code, stdout, stderr) = fwtool(&["verify".as_ref(), out.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");
    assert!(
        stdout.contains("[OK  ] Option ROM: x86 Legacy (checksum OK, $PnP BCV 0x0098, class 01:07:00 SAS)"),
        "{stdout}"
    );
    assert!(stdout.contains("[OK  ] Flash WCS (0x300000): rev1 CRC-32 0x"), "{stdout}");

    let mut mismatched_verify = fs::read(&out).unwrap();
    mismatched_verify[0x28_10da..0x28_10dd].copy_from_slice(&PciClass::Raid.class_code_be());
    recalculate_checksum8(&mut mismatched_verify).unwrap();
    let mismatch_img = dir.file("mismatch_verify.bin", &mismatched_verify);
    let (code, stdout, _) = fwtool(&["verify".as_ref(), mismatch_img.as_os_str()]);
    assert_eq!(code, Some(1));
    assert!(stdout.contains("[FAIL] Option ROM:"), "{stdout}");
    assert!(stdout.contains("PCIR class 01:07:00 SAS does not match boot_cfg 01:04:00 RAID"), "{stdout}");

    // inspect shows boot_cfg PCI class 01:07:00 SAS, Flash WCS @ 0x300000 and rich Option ROM details.
    let (code, stdout, stderr) = fwtool(&["inspect".as_ref(), out.as_os_str()]);
    assert_eq!((code, stderr.as_str()), (Some(0), ""), "{stdout}");
    assert!(stdout.contains("class/rev 0x01070076 (01:07:00 SAS)"), "{stdout}");
    assert!(stdout.contains("\nFlash WCS @ 0x300000\n"), "{stdout}");
    assert!(
        stdout.contains("EFI x64 (subsystem 11 (Boot Service Driver), uncompressed, class 01:07:00 SAS)"),
        "{stdout}"
    );

    // Corrupted Flash WCS CRC is rejected by verify.
    let mut bad_wcs = fs::read(&out).unwrap();
    bad_wcs[0x30_0020] ^= 0xff;
    recalculate_checksum8(&mut bad_wcs).unwrap();
    let bad_path = dir.file("bad_wcs.bin", &bad_wcs);
    let (code, _, stderr) = fwtool(&["verify".as_ref(), bad_path.as_os_str()]);
    assert_eq!(code, Some(1));
    assert!(stderr.contains("corrupted Flash WCS package @ 0x300000"), "{stderr}");
}

#[test]
fn inspect_rom_and_build_option_rom_refuse_bad_inputs() {
    let dir = Workdir::new("bad-option-rom");
    let bad = dir.file("garbage.bin", b"not a rom");
    let out = dir.0.join("out.rom");
    assert_eq!(fwtool(&["inspect-rom".as_ref(), bad.as_os_str()]).0, Some(1));
    assert_eq!(fwtool(&["build-option-rom".as_ref(), "--uefi".as_ref(), bad.as_os_str(), out.as_os_str()]).0, Some(1));
    assert!(!out.exists());
    assert_eq!(fwtool(&["build-option-rom".as_ref(), out.as_os_str()]).0, Some(2));
}
