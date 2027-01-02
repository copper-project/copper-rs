//! This module contains writer-based structs and traits.
//!
//! Because `std::io::Write` is only limited to `std` and not `core`, we provide our own [Writer].

use crate::error::EncodeError;

/// Immutable, reference-counted slice that an asynchronous writer may retain.
#[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
#[derive(Clone)]
#[doc(hidden)]
pub struct SharedBytes {
    _owner: alloc::sync::Arc<dyn core::any::Any + Send + Sync>,
    bytes: *const [u8],
}

#[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
impl SharedBytes {
    /// # Safety
    /// The owner must keep the slice valid and immutable until its last clone drops.
    pub unsafe fn new(
        owner: alloc::sync::Arc<dyn core::any::Any + Send + Sync>,
        bytes: *const [u8],
    ) -> Self {
        Self {
            _owner: owner,
            bytes,
        }
    }
}

#[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
impl AsRef<[u8]> for SharedBytes {
    fn as_ref(&self) -> &[u8] {
        // SAFETY: the constructor requires immutable storage for the owner's lifetime.
        unsafe { &*self.bytes }
    }
}

// SAFETY: the owner is Send + Sync and the slice is immutable.
#[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
unsafe impl Send for SharedBytes {}
#[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
unsafe impl Sync for SharedBytes {}

#[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
impl super::Encode for SharedBytes {
    fn encode<E: super::Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        super::encode_slice_len(encoder, self.as_ref().len())?;
        encoder.writer().write_shared(self)
    }
}

/// Trait that indicates that a struct can be used as a destination to encode data too. This is used by [Encode]
///
/// [Encode]: ../trait.Encode.html
pub trait Writer {
    #[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
    #[doc(hidden)]
    fn write_shared(&mut self, bytes: &SharedBytes) -> Result<(), EncodeError> {
        self.write(bytes.as_ref())
    }

    /// Write `bytes` to the underlying writer. Exactly `bytes.len()` bytes must be written, or else an error should be returned.
    fn write(&mut self, bytes: &[u8]) -> Result<(), EncodeError>;
}

impl<T: Writer> Writer for &mut T {
    #[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
    fn write_shared(&mut self, bytes: &SharedBytes) -> Result<(), EncodeError> {
        (**self).write_shared(bytes)
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) -> Result<(), EncodeError> {
        (**self).write(bytes)
    }
}

/// A helper struct that implements `Writer` for a `&[u8]` slice.
///
/// ```
/// # extern crate cu_bincode as bincode;
/// use bincode::enc::write::{Writer, SliceWriter};
///
/// let destination = &mut [0u8; 100];
/// let mut writer = SliceWriter::new(destination);
/// writer.write(&[1, 2, 3, 4, 5]).unwrap();
///
/// assert_eq!(writer.bytes_written(), 5);
/// assert_eq!(destination[0..6], [1, 2, 3, 4, 5, 0]);
/// ```
pub struct SliceWriter<'storage> {
    slice: &'storage mut [u8],
    original_length: usize,
}

impl<'storage> SliceWriter<'storage> {
    /// Create a new instance of `SliceWriter` with the given byte array.
    pub fn new(bytes: &'storage mut [u8]) -> SliceWriter<'storage> {
        let original = bytes.len();
        SliceWriter {
            slice: bytes,
            original_length: original,
        }
    }

    /// Return the amount of bytes written so far.
    pub fn bytes_written(&self) -> usize {
        self.original_length - self.slice.len()
    }
}

impl Writer for SliceWriter<'_> {
    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) -> Result<(), EncodeError> {
        if bytes.len() > self.slice.len() {
            return Err(EncodeError::UnexpectedEnd);
        }
        let (a, b) = core::mem::take(&mut self.slice).split_at_mut(bytes.len());
        a.copy_from_slice(bytes);
        self.slice = b;

        Ok(())
    }
}

/// A writer that counts how many bytes were written. This is useful for e.g. pre-allocating buffers bfeore writing to them.
#[derive(Default)]
pub struct SizeWriter {
    /// the amount of bytes that were written so far
    pub bytes_written: usize,
}
impl Writer for SizeWriter {
    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) -> Result<(), EncodeError> {
        self.bytes_written += bytes.len();

        Ok(())
    }
}

#[cfg(all(test, feature = "alloc", target_has_atomic = "ptr"))]
mod shared_tests {
    use super::*;
    use alloc::sync::Arc;

    #[test]
    fn shared_fallback_preserves_slice_encoding_and_capacity_errors() {
        let owner = Arc::new([42u8; 300]);
        let slice = owner.as_slice() as *const [u8];
        // SAFETY: the owned array is immutable and the Arc keeps its address stable.
        let shared = unsafe { SharedBytes::new(owner, slice) };
        let config = crate::config::standard();
        assert_eq!(
            crate::encode_to_vec(&shared, config).unwrap(),
            crate::encode_to_vec(shared.as_ref(), config).unwrap()
        );
        let mut buffer = [0; 299];
        let mut writer = SliceWriter::new(&mut buffer);
        assert!(matches!(
            writer.write_shared(&shared),
            Err(EncodeError::UnexpectedEnd)
        ));
        assert_eq!(writer.bytes_written(), 0);
    }

    #[test]
    fn borrowed_writer_forwards_ownership_until_release() {
        struct Pending(Option<SharedBytes>);
        impl Writer for Pending {
            fn write(&mut self, _: &[u8]) -> Result<(), EncodeError> {
                panic!("lost the shared owner")
            }
            fn write_shared(&mut self, bytes: &SharedBytes) -> Result<(), EncodeError> {
                self.0 = Some(bytes.clone());
                Ok(())
            }
        }
        let owner = Arc::new([7u8; 8]);
        let weak = Arc::downgrade(&owner);
        let slice = owner.as_slice() as *const [u8];
        // SAFETY: the owned array is immutable and the Arc keeps its address stable.
        let shared = unsafe { SharedBytes::new(owner, slice) };
        let mut pending = Pending(None);
        Writer::write_shared(&mut &mut pending, &shared).unwrap();
        drop(shared);
        assert_eq!(weak.strong_count(), 1);
        assert_eq!(pending.0.as_ref().unwrap().as_ref(), &[7; 8]);
        drop(pending);
        assert_eq!(weak.strong_count(), 0);
    }
}
