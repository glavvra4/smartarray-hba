//! A minimal `aap2.mem` with WCS tables of its own words.

/// The address of the only section with data, and its place in the file.
const SECTION_VMA: u32 = 0x9c87_0f00;
const SECTION_OFFSET: u32 = 0x100;
const SECTION_SIZE: u32 = 0x1100;

/// Returns the ELF file: a header, a section with the pointers and the tables at its end, the section table.
///
/// The table for revision B is at `0x9c871000` with the words `0x01000000 + i`, the one for revision C at `0x9c871800`
/// with the words `0x02000000 + i`; the latter ends with the section, the section table with the file.
pub(crate) fn elf() -> Vec<u8> {
    let section_table = SECTION_OFFSET + SECTION_SIZE;
    let mut file = vec![0; section_table as usize + 80];
    let mut put = |offset: usize, bytes: &[u8]| file[offset..offset + bytes.len()].copy_from_slice(bytes);

    put(0, b"\x7fELF\x01\x01\x01");
    put(0x12, &[8, 0]);
    put(0x20, &section_table.to_le_bytes());
    put(0x2e, &[40, 0, 2, 0]);

    put(0x164, &0x9c87_1000_u32.to_le_bytes());
    put(0x168, &0x9c87_1800_u32.to_le_bytes());
    for index in 0..512_u32 {
        put(0x200 + index as usize * 4, &(0x0100_0000 + index).to_le_bytes());
        put(0xa00 + index as usize * 4, &(0x0200_0000 + index).to_le_bytes());
    }

    // The first header stays the null one; then the name, SHT_PROGBITS, SHF_ALLOC, the address, the offset, the size.
    for (index, field) in [0, 1, 2, SECTION_VMA, SECTION_OFFSET, SECTION_SIZE].iter().enumerate() {
        put(0x1228 + index * 4, &field.to_le_bytes());
    }
    file
}
