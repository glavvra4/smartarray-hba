//! The fields of `CP0 Cause`.

/// The bit that reports a match of `Count` and `Compare`.
pub const TIMER_PENDING: u32 = 1 << 30;
/// The code of an interrupt.
pub const CODE_INTERRUPT: u32 = 0;

/// Returns the exception code of a value of `Cause`.
pub const fn code(cause: u32) -> u32 {
    (cause >> 2) & 0x1f
}

/// Returns the name of an exception code by the MIPS32 architecture.
pub const fn name(code: u32) -> &'static str {
    match code {
        0 => "interrupt",
        1 => "TLB modification",
        2 => "TLB miss on a load or fetch",
        3 => "TLB miss on a store",
        4 => "address error on a load or fetch",
        5 => "address error on a store",
        6 => "bus error on a fetch",
        7 => "bus error on data",
        8 => "syscall",
        9 => "breakpoint",
        10 => "reserved instruction",
        11 => "coprocessor unusable",
        12 => "integer overflow",
        13 => "trap",
        15 => "floating point",
        23 => "watchpoint",
        24 => "machine check",
        25 => "thread",
        26 => "DSP disabled",
        30 => "cache error",
        _ => "reserved code",
    }
}

#[cfg(test)]
mod tests {
    use super::{code, name};

    #[test]
    fn the_code_is_taken_from_bits_6_to_2() {
        assert_eq!(code(0xffff_ff83), 0);
        assert_eq!(name(code(0x8000_001c)), "bus error on data");
    }
}
