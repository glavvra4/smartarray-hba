//! The volatile register cells every block is built of: the access a register allows is in its type.

// Volatile access goes through raw pointers.
#![allow(unsafe_code)]

use core::cell::UnsafeCell;
use core::ptr;

/// A register that is only read.
#[repr(transparent)]
pub struct ReadOnly<T>(UnsafeCell<T>);

/// A register that is only written: reading it has no meaning or has a side effect.
#[repr(transparent)]
pub struct WriteOnly<T>(UnsafeCell<T>);

/// A register that is read and written.
#[repr(transparent)]
pub struct ReadWrite<T>(UnsafeCell<T>);

impl<T: Copy> ReadOnly<T> {
    /// Reads the register.
    #[inline]
    pub fn read(&self) -> T {
        // SAFETY: the pointer comes from a live reference, so it is valid and aligned.
        unsafe { ptr::read_volatile(self.0.get()) }
    }
}

impl<T: Copy> WriteOnly<T> {
    /// Writes the register.
    #[inline]
    pub fn write(&self, value: T) {
        // SAFETY: the pointer comes from a live reference, so it is valid and aligned; `UnsafeCell` allows the write.
        unsafe { ptr::write_volatile(self.0.get(), value) }
    }
}

impl<T: Copy> ReadWrite<T> {
    /// Reads the register.
    #[inline]
    pub fn read(&self) -> T {
        // SAFETY: the pointer comes from a live reference, so it is valid and aligned.
        unsafe { ptr::read_volatile(self.0.get()) }
    }

    /// Writes the register.
    #[inline]
    pub fn write(&self, value: T) {
        // SAFETY: the pointer comes from a live reference, so it is valid and aligned; `UnsafeCell` allows the write.
        unsafe { ptr::write_volatile(self.0.get(), value) }
    }

    /// Reads the register, passes the value through `change` and writes the result: two accesses, not an atomic one.
    #[inline]
    pub fn modify(&self, change: impl FnOnce(T) -> T) {
        self.write(change(self.read()));
    }
}

/// Returns the number of 32-bit words from the offset `from` up to the offset `to`: the length of an unused area.
pub(crate) const fn gap(from: usize, to: usize) -> usize {
    (to - from) / 4
}

#[cfg(test)]
mod tests {
    use core::cell::UnsafeCell;

    use super::ReadWrite;

    #[test]
    fn modify_stores_what_the_closure_makes_of_the_old_value() {
        let register = ReadWrite(UnsafeCell::new(0xf0_u32));
        register.modify(|value| value | 0x0f);
        assert_eq!(register.read(), 0xff);
    }
}
