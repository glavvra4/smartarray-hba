//! The bus interface of the boot core: address windows, interrupts and the DMAXOR fill.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 4.1 and 7.2, and `pm8011-pcie-dma.md`, 4.5.

use pm8011_pac::mbic::{CORE_CONTROL_BIT1, DMA_BUSY, DMA_FILL, Irq, WINDOWS_ENABLE, Window};
use pm8011_pac::periph;

use crate::time;

/// The limits and bases of [`pm8011_pac::mbic::RegisterBlock::windows`] for core 2, in units of 64 KiB.
///
/// The base of the window of the MBIC itself is not in the specification, which gives `0x1ca1` only: `0x1ca0` is the
/// block the registers are in.
const WINDOWS: [(u32, u32); 7] = [
    (0x1f67, 0x1f40),
    (0x1c67, 0x1c40),
    (0x1fef, 0x1fe8),
    (0x1fbf, 0x1f80),
    (0x1fff, 0x1ff0),
    (0x1ca1, 0x1ca0),
    (0x1bff, 0x1800),
];
/// The limits and bases of [`pm8011_pac::mbic::RegisterBlock::memory_windows`]: the DDR2 and the boot area.
const MEMORY_WINDOWS: [(u32, u32); 2] = [(0x17ff, 0), (0x1fdf, 0x1fc0)];

/// The longest DMAXOR operation that is aligned to the DDR2; the length has 20 bits.
const FILL_CHUNK: u32 = 0x8_0000;
/// The time limit of a chunk: about 50 times what the slowest DDR2 needs.
const FILL_TIMEOUT_US: u32 = 10_000;

/// What a handler says about an interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrqOutcome {
    /// The source was the one of the handler, and it is quiet now.
    Handled,
    /// The source is another one.
    NotMine,
}

/// The interrupt handlers. Each gets `CP0 Cause` and asks its device whether it interrupts: how the MBIC tells the number
/// of a pending source is not established.
const HANDLERS: [fn(u32) -> IrqOutcome; 1] = [time::on_compare];

/// Sets the windows as the ILA does, clears the errors and masks all interrupts.
pub fn init() {
    let mbic = periph::mbic();
    set_windows(&mbic.windows, &WINDOWS);
    set_windows(&mbic.memory_windows, &MEMORY_WINDOWS);
    mbic.window_control.modify(|control| control | WINDOWS_ENABLE);

    mbic.setup_0c0.write(0x4000_0000);
    mbic.setup_0a4.write(0x100);
    mbic.setup_0a8.write(0);
    mbic.setup_0ac.write(0x100);
    mbic.setup_0b0.write(0);
    mbic.msi_window_hi.write(0x1c0);
    mbic.msi_window_lo.write(0);

    mbic.core_control.modify(|control| control & !CORE_CONTROL_BIT1);
    mbic.error_status.write(mbic.error_status.read());
    mbic.error_mask.write(0xf_ffff);
    mbic.error_mask.write(0xf_f7ff);
    mbic.error_mask_128.write(0xf_ffc0);

    mask_all_irqs();
}

fn set_windows(windows: &[Window], values: &[(u32, u32)]) {
    for (window, (limit, base)) in windows.iter().zip(values) {
        window.limit.write(*limit);
        window.base.write(*base);
        window.enable.write(1);
    }
}

/// Masks all 256 sources of the core and resets its interrupt controller. After the ILA this replaces [`init`]: its
/// windows are in use then, by this very code.
pub fn mask_all_irqs() {
    let mbic = periph::mbic();
    for enable in &mbic.irq_enable {
        enable.write(0);
    }
    for level in &mbic.irq_level {
        level.write(0);
    }
    mbic.irq_setup_430.write(0xf);
    mbic.irq_setup_434.write(0x1f);
    for state in [&mbic.irq_state, &mbic.irq_state_410] {
        state.write(0);
        state.write(0xffff_ffff);
    }
}

/// Unmasks a source. The level, 0 to 15, counts only for the sources that have a field for it.
pub fn enable_irq(irq: Irq, level: u32) {
    let mbic = periph::mbic();
    if let Some(field) = irq.level_field() {
        mbic.irq_level[field.word].modify(|word| (word & !(0xf << field.shift)) | ((level & 0xf) << field.shift));
    }
    let bit = irq.enable_bit();
    mbic.irq_enable[bit.word].modify(|word| word | (1 << bit.shift));
}

/// Masks a source.
pub fn disable_irq(irq: Irq) {
    let bit = irq.enable_bit();
    periph::mbic().irq_enable[bit.word].modify(|word| word & !(1 << bit.shift));
}

/// Offers an interrupt to the handlers until one takes it.
pub(crate) fn dispatch(cause: u32) -> IrqOutcome {
    for handler in HANDLERS {
        if handler(cause) == IrqOutcome::Handled {
            return IrqOutcome::Handled;
        }
    }
    IrqOutcome::NotMine
}

/// Fills physical memory with a word through DMAXOR; returns whether the engine finished every chunk.
///
/// That writing the operation also starts it is an assumption, so the caller has to verify the memory.
#[must_use]
pub fn dma_fill(start: u32, length: u32, pattern: u32) -> bool {
    let mbic = periph::mbic();
    let end = start + length;
    (start..end).step_by(FILL_CHUNK as usize).all(|destination| {
        mbic.dma_length.write(FILL_CHUNK.min(end - destination));
        mbic.dma_address_184.write(0);
        mbic.dma_source.write(pattern);
        mbic.dma_destination_hi.write(0);
        mbic.dma_destination_lo.write(destination);
        mbic.dma_command.write(DMA_FILL);
        time::wait_until(FILL_TIMEOUT_US, || mbic.dma_command.read() & DMA_BUSY == 0)
    })
}
