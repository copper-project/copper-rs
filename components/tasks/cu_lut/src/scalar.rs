mod sealed {
    /// Restricts encoded values to types supported by the table format.
    pub trait Sealed {}
}

/// Fixed-width primitive supported by the asset generator and reader.
pub trait Scalar: sealed::Sealed + Default + Copy + 'static {
    #[doc(hidden)]
    const TAG: u8;
    #[cfg(feature = "rerun")]
    #[doc(hidden)]
    fn display_value(self) -> f64;
    #[doc(hidden)]
    fn read(bytes: &[u8], index: usize) -> Self;
    #[doc(hidden)]
    fn interleaved<const C: usize>(bytes: &[u8], node: usize, channel: usize) -> Self;
    #[doc(hidden)]
    fn finite(self) -> bool {
        true
    }
    #[cfg(feature = "std")]
    #[doc(hidden)]
    fn write(self, out: &mut Vec<u8>);
}

macro_rules! scalar {
    ($t:ty, $tag:literal $(, $check:ident)?) => {
        impl sealed::Sealed for $t {}
        impl Scalar for $t {
            const TAG: u8 = $tag;
            #[cfg(feature = "rerun")]
            fn display_value(self) -> f64 { self as f64 }

            #[inline]
            fn read(bytes: &[u8], index: usize) -> Self {
                Self::from_le_bytes(bytes.as_chunks::<{ size_of::<$t>() }>().0[index])
            }

            #[inline]
            fn interleaved<const C: usize>(bytes: &[u8], node: usize, channel: usize) -> Self {
                let words = bytes.as_chunks::<{ size_of::<$t>() }>().0;
                Self::from_le_bytes(words.as_chunks::<C>().0[node][channel])
            }

            $(fn finite(self) -> bool { self.$check() })?

            #[cfg(feature = "std")]
            fn write(self, out: &mut Vec<u8>) {
                out.extend_from_slice(&self.to_le_bytes());
            }
        }
    };
}
scalar!(f32, 1, is_finite);
scalar!(f64, 2, is_finite);
scalar!(u8, 3);
scalar!(u16, 4);
scalar!(u32, 5);
scalar!(u64, 6);
scalar!(i8, 7);
scalar!(i16, 8);
scalar!(i32, 9);
scalar!(i64, 10);
