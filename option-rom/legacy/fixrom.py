#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Finalize and verify the PM8011-HBA 16-bit Legacy BIOS Option ROM image.

Tasks performed:
1. Validate raw binary starts with 0x55 0xAA, valid PCIR, and valid $PnP header.
2. Pad to a 512-byte boundary (always reserving the final byte for the checksum),
   strictly enforcing size <= 32768 bytes (64 blocks).
3. Patch ROM header length byte (offset 0x02) and PCIR ImageLen (PCIR + 0x10).
4. Compute and patch $PnP Expansion Header 8-bit checksum ($PnP + 0x09).
5. Compute and patch the whole-ROM 8-bit checksum in the last byte.
6. Re-parse and verify every header field and checksum before writing output.
7. Repeat the DDIM runtime shrink of rom_init_entry (head.S) on a copy: the first
   --runtime-blocks blocks must hold everything the BIOS uses after POST, have a
   free last byte, and sum up to zero once that byte holds the checksum.

--runtime-blocks is the symbol __runtime_blocks of the linked ELF (rom.ld).
"""

import argparse
import struct
import sys
from pathlib import Path

MAX_ROM_SIZE = 32768
MAX_RUNTIME_SIZE = 16384
BLOCK_SIZE = 512
EXPECTED_VID = 0x103C
EXPECTED_DID = 0x323A
EXPECTED_PNP_DEVID = 0x103C323A
EXPECTED_CLASS = (0x01, 0x07, 0x00)


def finalize_rom(raw: bytes, runtime_blocks: int) -> bytearray:
    if len(raw) < 0x60:
        raise ValueError(f"raw image too small: {len(raw)} bytes")

    # Reserve at least 1 trailing byte for the ROM 8-bit checksum.
    padded_len = ((len(raw) + 1 + BLOCK_SIZE - 1) // BLOCK_SIZE) * BLOCK_SIZE
    if padded_len > MAX_ROM_SIZE:
        raise ValueError(
            f"padded ROM size {padded_len} exceeds 32 KiB limit ({MAX_ROM_SIZE} bytes)"
        )

    blocks = padded_len // BLOCK_SIZE
    rom = bytearray(padded_len)
    rom[: len(raw)] = raw

    if rom[0] != 0x55 or rom[1] != 0xAA:
        raise ValueError(f"bad ROM signature: {rom[0]:02x} {rom[1]:02x}")

    # Patch ROM header size (in 512-byte blocks).
    rom[2] = blocks

    # Locate and patch PCIR header.
    pcir_off = struct.unpack_from("<H", rom, 0x18)[0]
    if pcir_off + 24 > len(rom) or rom[pcir_off : pcir_off + 4] != b"PCIR":
        raise ValueError(f"invalid PCIR header at 0x{pcir_off:04x}")
    struct.pack_into("<H", rom, pcir_off + 0x10, blocks)

    # Locate and patch $PnP Expansion Header checksum.
    pnp_off = struct.unpack_from("<H", rom, 0x1A)[0]
    if pnp_off + 32 > len(rom) or rom[pnp_off : pnp_off + 4] != b"$PnP":
        raise ValueError(f"invalid $PnP header at 0x{pnp_off:04x}")
    pnp_len = rom[pnp_off + 5] * 16
    if pnp_len < 32 or pnp_off + pnp_len > len(rom):
        raise ValueError(f"invalid $PnP length: {pnp_len}")

    rom[pnp_off + 9] = 0
    pnp_sum = sum(rom[pnp_off : pnp_off + pnp_len]) & 0xFF
    rom[pnp_off + 9] = (-pnp_sum) & 0xFF

    # Patch whole-ROM 8-bit checksum in final byte.
    rom[-1] = 0
    total_sum = sum(rom) & 0xFF
    rom[-1] = (-total_sum) & 0xFF

    verify_rom(bytes(rom), runtime_blocks)
    return rom


def shrink_rom(rom: bytes, runtime_blocks: int) -> bytes:
    """Return what rom_init_entry leaves in shadow RAM, except the values it sets itself."""
    runtime_size = runtime_blocks * BLOCK_SIZE
    if not 0 < runtime_size <= MAX_RUNTIME_SIZE:
        raise ValueError(f"runtime size {runtime_size} is not within 1..{MAX_RUNTIME_SIZE}")
    if runtime_size >= len(rom):
        raise ValueError(f"runtime size {runtime_size} leaves nothing to give up of {len(rom)}")
    if rom[runtime_size - 1] != 0x00:
        raise ValueError(f"runtime checksum byte 0x{runtime_size - 1:04x} is in use")

    shrunk = bytearray(rom[:runtime_size])
    shrunk[2] = runtime_blocks
    shrunk[-1] = -sum(shrunk[:-1]) & 0xFF
    return bytes(shrunk)


def verify_runtime(rom: bytes, runtime_blocks: int) -> None:
    """Check the image that stays in shadow RAM after POST."""
    shrunk = shrink_rom(rom, runtime_blocks)
    if (sum(shrunk) & 0xFF) != 0:
        raise ValueError("bad checksum of the runtime part")

    # The last byte is the checksum, so nothing else may start there.
    limit = len(shrunk) - 1
    pcir_off, pnp_off = struct.unpack_from("<HH", shrunk, 0x18)
    if pcir_off + 24 > limit or pnp_off + 32 > limit:
        raise ValueError("PCIR or $PnP header is outside the runtime part")
    mfg, prod = struct.unpack_from("<HH", shrunk, pnp_off + 0x0E)
    bcv = struct.unpack_from("<H", shrunk, pnp_off + 0x16)[0]
    for name, off in (("manufacturer string", mfg), ("product string", prod), ("BCV", bcv)):
        if not 0 < off < limit:
            raise ValueError(f"$PnP {name} 0x{off:04x} is outside the runtime part")


def verify_rom(rom: bytes, runtime_blocks: int) -> dict:
    if len(rom) == 0 or len(rom) % BLOCK_SIZE != 0:
        raise ValueError(f"ROM size {len(rom)} is not a non-zero multiple of 512")
    if len(rom) > MAX_ROM_SIZE:
        raise ValueError(f"ROM size {len(rom)} exceeds {MAX_ROM_SIZE}")
    if rom[0:2] != b"\x55\xAA":
        raise ValueError("missing 55 AA signature")

    blocks = rom[2]
    if blocks * BLOCK_SIZE != len(rom):
        raise ValueError(f"header blocks ({blocks}) * 512 != file size ({len(rom)})")

    pcir_off = struct.unpack_from("<H", rom, 0x18)[0]
    sig, vid, did, vpd, plen, prev, c0, c1, c2, img_len, crev, ctype, ind, _ = (
        struct.unpack_from("<4sHHHHBBBBHHBBH", rom, pcir_off)
    )
    if sig != b"PCIR":
        raise ValueError("bad PCIR signature")
    if vid != EXPECTED_VID or did != EXPECTED_DID:
        raise ValueError(f"unexpected PCI ID {vid:04x}:{did:04x}")
    if plen != 24:
        raise ValueError(f"unexpected PCIR length {plen}")
    if (c2, c1, c0) != EXPECTED_CLASS:
        raise ValueError(f"unexpected PCIR class {c2:02x}{c1:02x}{c0:02x} (expected 010700)")
    if img_len != blocks:
        raise ValueError(f"PCIR ImageLen ({img_len}) != blocks ({blocks})")
    if ctype != 0x00:
        raise ValueError(f"unexpected PCIR CodeType 0x{ctype:02x}")
    if ind != 0x80:
        raise ValueError(f"unexpected PCIR Indicator 0x{ind:02x}")

    pnp_off = struct.unpack_from("<H", rom, 0x1A)[0]
    psig, pver, ppara, pnext, pres, pchk, pdevid, pmfg, pprod, d0, d1, d2, dind, bcv, dv, bev = (
        struct.unpack_from("<4sBBHBBIHHBBBBHHH", rom, pnp_off)
    )
    if psig != b"$PnP":
        raise ValueError("bad $PnP signature")
    if pdevid != EXPECTED_PNP_DEVID:
        raise ValueError(
            f"unexpected $PnP device ID 0x{pdevid:08x} (expected 0x{EXPECTED_PNP_DEVID:08x})"
        )
    if (d0, d1, d2) != EXPECTED_CLASS:
        raise ValueError(f"unexpected $PnP device type {d0:02x}{d1:02x}{d2:02x} (expected 010700)")
    pnp_len = ppara * 16
    if (sum(rom[pnp_off : pnp_off + pnp_len]) & 0xFF) != 0:
        raise ValueError("bad $PnP checksum")
    if bcv == 0 or bcv >= len(rom):
        raise ValueError(f"invalid $PnP BCV offset 0x{bcv:04x}")

    if (sum(rom) & 0xFF) != 0:
        raise ValueError("bad whole-ROM checksum")

    verify_runtime(rom, runtime_blocks)

    return {
        "rom_size": len(rom),
        "blocks": blocks,
        "runtime_size": runtime_blocks * BLOCK_SIZE,
        "pcir_off": pcir_off,
        "vid": vid,
        "did": did,
        "class": (c2, c1, c0),
        "pnp_off": pnp_off,
        "bcv": bcv,
        "pnp_checksum": pchk,
        "rom_checksum": sum(rom) & 0xFF,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--runtime-blocks",
        required=True,
        type=lambda text: int(text, 0),
        metavar="N",
        help="512-byte blocks that stay after POST (__runtime_blocks of the ELF)",
    )
    parser.add_argument("--verify", metavar="ROM", help="check a finished image and write nothing")
    parser.add_argument("files", nargs="*", metavar="FILE", help="<raw.bin> <out.rom>")
    args = parser.parse_args()

    if args.verify is not None:
        if args.files:
            parser.error("--verify takes one image")
        info = verify_rom(Path(args.verify).read_bytes(), args.runtime_blocks)
        print(
            f"VERIFIED {args.verify}: init {info['rom_size']} B ({info['blocks']}x512), "
            f"runtime {info['runtime_size']} B ({args.runtime_blocks}x512), "
            f"PCIR {info['vid']:04x}:{info['did']:04x} class={info['class'][0]:02x}{info['class'][1]:02x}{info['class'][2]:02x}, "
            f"$PnP@0x{info['pnp_off']:04x} BCV=0x{info['bcv']:04x} chk=0, ROM chk=0, shrunk ROM chk=0"
        )
        return 0

    if len(args.files) != 2:
        parser.error("expected <raw.bin> <out.rom>")

    raw = Path(args.files[0]).read_bytes()
    rom = finalize_rom(raw, args.runtime_blocks)
    Path(args.files[1]).write_bytes(rom)
    info = verify_rom(bytes(rom), args.runtime_blocks)
    print(
        f"Built {args.files[1]}: init raw={len(raw)} B -> padded={info['rom_size']} B "
        f"({info['blocks']}/{MAX_ROM_SIZE // BLOCK_SIZE} blocks, {MAX_ROM_SIZE - len(raw) - 1} B headroom), "
        f"runtime={info['runtime_size']} B "
        f"({args.runtime_blocks}/{MAX_RUNTIME_SIZE // BLOCK_SIZE} blocks), "
        f"PCIR={info['vid']:04x}:{info['did']:04x}, BCV=0x{info['bcv']:04x}, checksums=OK"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
