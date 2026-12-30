//! The codec of the structures in shared memory.
//!
//! [`wire_struct`] takes each field with its offset and proves at build time that the `#[repr(C)]` layout has the field
//! there and has no implicit padding, so the codec and the memory layout cannot diverge.

/// A field with a little-endian representation of a fixed length.
pub(crate) trait Wire {
    /// All-zero value of this field.
    const ZERO: Self;
    /// Writes the field to `out`, which has exactly the size of the field.
    fn put(&self, out: &mut [u8]);
    /// Reads the field from `raw`, which has exactly the size of the field.
    fn get(raw: &[u8]) -> Self;
}

macro_rules! wire_int {
    ($($ty:ty),*) => {
        $(
            impl Wire for $ty {
                const ZERO: Self = 0;

                #[inline(always)]
                fn put(&self, out: &mut [u8]) {
                    out.copy_from_slice(&self.to_le_bytes());
                }

                #[inline(always)]
                fn get(raw: &[u8]) -> Self {
                    let mut bytes = [0; size_of::<$ty>()];
                    bytes.copy_from_slice(raw);
                    <$ty>::from_le_bytes(bytes)
                }
            }
        )*
    };
}

wire_int!(u8, i8, u16, u32, u64);

impl<const N: usize> Wire for [u8; N] {
    const ZERO: Self = [0; N];

    #[inline(always)]
    fn put(&self, out: &mut [u8]) {
        out.copy_from_slice(self);
    }

    #[inline(always)]
    fn get(raw: &[u8]) -> Self {
        let mut bytes = [0; N];
        bytes.copy_from_slice(raw);
        bytes
    }
}

/// Declares a structure of the protocol: its size in brackets, then `offset => field: type`.
#[rustfmt::skip]
macro_rules! wire_struct {
    (
        $(#[$meta:meta])*
        pub struct $name:ident [$size:literal] {
            $($(#[$field_meta:meta])* $offset:literal => $field:ident: $ty:ty,)*
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, PartialEq, Eq)]
        pub struct $name {
            $($(#[$field_meta])* pub $field: $ty,)*
        }

        const _: () = {
            assert!(size_of::<$name>() == $size);
            $(assert!(core::mem::offset_of!($name, $field) == $offset);)*
            let mut total = 0;
            $(total += size_of::<$ty>();)*
            assert!(total == $size, "the structure has implicit padding");
        };

        impl $name {
            /// The size of the structure in bytes.
            pub const SIZE: usize = $size;

            /// Returns the structure with every byte zero.
            pub const fn zeroed() -> Self {
                Self { $($field: <$ty as $crate::wire::Wire>::ZERO,)* }
            }

            /// Returns the bytes of the structure as they lie in shared memory.
            pub fn to_bytes(&self) -> [u8; $size] {
                let mut out = [0; $size];
                $($crate::wire::Wire::put(&self.$field, &mut out[$offset..$offset + size_of::<$ty>()]);)*
                out
            }

            /// Reads the structure from its bytes in shared memory. The values are not checked.
            pub fn from_bytes(raw: &[u8; $size]) -> Self {
                Self { $($field: $crate::wire::Wire::get(&raw[$offset..$offset + size_of::<$ty>()]),)* }
            }
        }
    };
}

/// Declares a choice that takes one byte, with the check of a byte from the other side.
#[rustfmt::skip]
macro_rules! wire_enum {
    (
        $(#[$meta:meta])*
        pub enum $name:ident {
            $($(#[$variant_meta:meta])* $variant:ident = $value:literal,)*
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[repr(u8)]
        pub enum $name {
            $($(#[$variant_meta])* $variant = $value,)*
        }

        impl $name {
            /// Returns the choice of the byte, `None` for a value the protocol does not have.
            pub const fn from_raw(raw: u8) -> Option<Self> {
                match raw {
                    $($value => Some(Self::$variant),)*
                    _ => None,
                }
            }
        }
    };
}

pub(crate) use {wire_enum, wire_struct};

/// Returns `N` zero bytes with each part written at its offset: the expected image of a structure.
#[cfg(test)]
pub(crate) fn image<const N: usize>(parts: &[(usize, &[u8])]) -> [u8; N] {
    let mut out = [0; N];
    for (offset, bytes) in parts {
        out[*offset..][..bytes.len()].copy_from_slice(bytes);
    }
    out
}
