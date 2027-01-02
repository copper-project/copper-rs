//! Experimental Linux grow-only writer. Aligned bulk writes bypass the page
//! cache. Misaligned shared pages use buffered io_uring without staging.
//! Headers, short writes and partial pages use buffered positional writes.

use crate::byte_log::{ByteLogger, ByteRegion, ByteStorage, publish_main};
use crate::slab::{publish_slab_family, slab_path};
use crate::{CapacityPolicy, MainHeader};
use bincode::enc::write::SharedBytes;
use cu29_traits::{CuError, CuResult};
use io_uring::{IoUring, opcode, types};
use std::alloc::{Layout, alloc_zeroed};
use std::fs::{File, OpenOptions};
use std::io;
use std::num::NonZeroUsize;
use std::os::fd::AsRawFd;
use std::os::unix::fs::{FileExt, MetadataExt, OpenOptionsExt};
use std::path::Path;
use std::sync::{Arc, Mutex, MutexGuard};

mod growth;
use growth::Growth;
pub use growth::GrowthStats;

const RESIZE: u64 = u64::MAX;
const PAGE: usize = 4096;
const CHUNK: usize = 1024 * 1024;
const DEPTH: usize = 16;
const BULK: usize = 64 * 1024;

// Only a Shared source can outlive its caller. Derive every SQE pointer
// from the retained owner, never from a separately supplied byte slice.
#[derive(Clone, Copy)]
enum Source<'a> {
    Shared(&'a SharedBytes),
    Borrowed(&'a [u8]),
}
impl<'a> Source<'a> {
    fn bytes(self) -> &'a [u8] {
        match self {
            Self::Shared(owner) => owner.as_ref(),
            Self::Borrowed(bytes) => bytes,
        }
    }
}

// Allocate directly on the heap so the 1 MiB buffer never goes on the stack.
#[repr(align(4096))]
struct Staging([u8; CHUNK]);

impl Staging {
    fn new() -> io::Result<Box<Self>> {
        // SAFETY: Staging has nonzero size and every byte may be zero. The
        // global allocator and layout match the Box that frees it.
        let ptr = unsafe { alloc_zeroed(Layout::new::<Self>()) }.cast::<Self>();
        if ptr.is_null() {
            return Err(io::ErrorKind::OutOfMemory.into());
        }
        // SAFETY: ptr is uniquely owned, initialized and correctly aligned.
        Ok(unsafe { Box::from_raw(ptr) })
    }
}

struct Slot {
    staging: Box<Staging>,
    owner: Option<SharedBytes>,
    expected: u32,
}

// A negative or short completion still ends kernel access to this slot.
// Other owners must survive until their own completions, even after a fault.
fn complete(slots: &mut [Slot], active: &mut usize, id: usize, result: i32) -> io::Result<()> {
    let slot = &mut slots[id];
    let expected = std::mem::take(&mut slot.expected);
    slot.owner = None;
    *active -= 1;
    if result < 0 {
        return Err(io::Error::from_raw_os_error(-result));
    }
    if result as u32 != expected {
        return Err(io::Error::other("Short io_uring write"));
    }
    Ok(())
}

struct DirectFile {
    file: File,
    memory_alignment: usize,
}

impl DirectFile {
    fn open(path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new()
            .write(true)
            .create(true)
            .truncate(false)
            .custom_flags(libc::O_DIRECT | libc::O_NOFOLLOW)
            .open(path)?;
        let mut stat = std::mem::MaybeUninit::zeroed();
        // SAFETY: valid fd, empty C string and writable statx output.
        if unsafe {
            libc::statx(
                file.as_raw_fd(),
                c"".as_ptr(),
                libc::AT_EMPTY_PATH,
                libc::STATX_DIOALIGN,
                stat.as_mut_ptr(),
            )
        } < 0
        {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: statx succeeded.
        let stat = unsafe { stat.assume_init() };
        let memory_alignment = stat.stx_dio_mem_align as usize;
        if stat.stx_mask & libc::STATX_DIOALIGN == 0
            || memory_alignment == 0
            || !PAGE.is_multiple_of(memory_alignment)
            || stat.stx_dio_offset_align == 0
            || !PAGE.is_multiple_of(stat.stx_dio_offset_align as usize)
        {
            return Err(io::Error::other("Unsupported direct I/O alignment"));
        }
        Ok(Self {
            file,
            memory_alignment,
        })
    }
}

#[derive(Default, Clone, Copy, Debug)]
pub struct WriteStats {
    /// Bytes submitted directly from retained owners across both descriptors.
    pub shared_bytes: u64,
    /// Subset of shared bytes that used the page cache due to memory alignment.
    pub buffered_shared_bytes: u64,
    pub staged_bytes: u64,
    pub growth: GrowthStats,
}

#[derive(Clone)]
pub struct Monitor(Arc<LogFile>);
impl Monitor {
    pub fn stats(&self) -> CuResult<WriteStats> {
        Ok(lock(&self.0.queue)?.stats)
    }
}

struct Queue {
    ring: IoUring,
    slots: Vec<Slot>,
    direct: DirectFile,
    active: usize,
    failed: bool,
    stats: WriteStats,
    growth: Growth,
}

fn lock(queue: &Mutex<Queue>) -> CuResult<MutexGuard<'_, Queue>> {
    queue
        .lock()
        .map_err(|_| CuError::from("io_uring queue poisoned"))
}

fn retry_interrupted(mut submit: impl FnMut() -> io::Result<usize>) -> io::Result<()> {
    loop {
        match submit() {
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            result => return result.map(|_| ()),
        }
    }
}

impl Queue {
    fn new(path: &Path, growth: Growth) -> io::Result<Self> {
        let ring = IoUring::new(DEPTH as u32)?;
        let mut slots = Vec::with_capacity(DEPTH);
        for _ in 0..DEPTH {
            slots.push(Slot {
                staging: Staging::new()?,
                owner: None,
                expected: 0,
            });
        }
        let buffers: Vec<_> = slots
            .iter_mut()
            .map(|slot| libc::iovec {
                iov_base: slot.staging.0.as_mut_ptr().cast(),
                iov_len: CHUNK,
            })
            .collect();
        // SAFETY: boxed buffers stay at fixed addresses until ring teardown. Only
        // vacant slots are written, and each request stays inside its slot.
        unsafe { ring.submitter().register_buffers(&buffers)? };
        Ok(Self {
            ring,
            growth,
            slots,
            direct: DirectFile::open(path)?,
            active: 0,
            failed: false,
            stats: WriteStats::default(),
        })
    }

    fn wait(&mut self) -> io::Result<()> {
        retry_interrupted(|| self.ring.submit_and_wait(1))?;
        for completion in self.ring.completion() {
            if completion.user_data() == RESIZE {
                self.growth
                    .complete(completion.result(), &mut self.stats.growth);
                continue;
            }
            complete(
                &mut self.slots,
                &mut self.active,
                completion.user_data() as usize,
                completion.result(),
            )?;
        }
        Ok(())
    }

    fn drain(&mut self) -> CuResult<()> {
        self.checked(|queue| {
            while queue.active != 0 {
                queue.wait()?
            }
            Ok(())
        })
    }

    fn checked(&mut self, operation: impl FnOnce(&mut Self) -> io::Result<()>) -> CuResult<()> {
        if self.failed {
            return Err("io_uring storage faulted".into());
        }
        operation(self).map_err(|e| {
            self.failed = true;
            CuError::new_with_cause("io_uring write failed", e)
        })
    }

    fn push(
        &mut self,
        buffered: &File,
        offset: u64,
        source: Source<'_>,
        range: std::ops::Range<usize>,
    ) -> io::Result<()> {
        while self.active == DEPTH {
            self.wait()?;
        }
        let (id, slot) = self
            .slots
            .iter_mut()
            .enumerate()
            .find(|(_, s)| s.expected == 0)
            .ok_or_else(|| io::Error::other("Missing io_uring slot"))?;
        let direct = &self.direct;
        let fd = types::Fd(direct.file.as_raw_fd());
        let bytes = &source.bytes()[range];
        let len = bytes.len() as u32;
        let entry = if let Source::Shared(owner) = source {
            // A variable-length record prefix can put the first full file page
            // at an unaligned address even for a page-aligned camera buffer.
            let fd = if (bytes.as_ptr() as usize).is_multiple_of(direct.memory_alignment) {
                fd
            } else {
                self.stats.buffered_shared_bytes += u64::from(len);
                types::Fd(buffered.as_raw_fd())
            };
            slot.owner = Some(owner.clone());
            self.stats.shared_bytes += u64::from(len);
            opcode::Write::new(fd, bytes.as_ptr(), len)
                .offset(offset)
                .build()
        } else {
            slot.staging.0[..bytes.len()].copy_from_slice(bytes);
            self.stats.staged_bytes += u64::from(len);
            opcode::WriteFixed::new(fd, slot.staging.0.as_ptr(), len, id as u16)
                .offset(offset)
                .build()
        }
        .user_data(id as u64);
        // SAFETY: the slot owns the immutable source or registered staging
        // buffer up to the matching CQE. Both descriptors outlive all submissions.
        unsafe { self.ring.submission().push(&entry) }
            .map_err(|_| io::Error::other("io_uring submission queue full"))?;
        slot.expected = len;
        self.active += 1;
        if self.ring.submission().len() >= 4 {
            retry_interrupted(|| self.ring.submit())?;
        }
        Ok(())
    }
}

impl Drop for Queue {
    fn drop(&mut self) {
        // Even on an encoding or I/O error, never release kernel-visible
        // memory before completion. An unrecoverable enter failure leaves
        // ownership uncertain, so quarantine these bounded allocations.
        while self.active != 0 {
            let before = self.active;
            if self.wait().is_err() && self.active == before {
                std::mem::forget(std::mem::take(&mut self.slots));
                break;
            }
        }
    }
}

struct LogFile {
    // Drain queued writes before closing the buffered descriptor.
    queue: Mutex<Queue>,
    buffered: File,
}

pub struct UringStorage {
    file: Arc<LogFile>,
    // Publish only the section extent, independent of speculative file length.
    capacity: u64,
    check_at: u64,
}

/// Create a single sparse `_0.copper` file. The growth increment in bytes
/// sets the initial length and the minimum target for automatic lookahead.
/// Disk blocks are allocated on write, so a later write can run out of space.
pub fn create(path: &Path, growth_bytes: usize) -> CuResult<(ByteLogger<UringStorage>, Monitor)> {
    // SAFETY: sysconf takes a constant query and no pointers.
    if unsafe { libc::sysconf(libc::_SC_PAGESIZE) } != PAGE as libc::c_long
        || growth_bytes == 0
        || growth_bytes as u64 > i64::MAX as u64
        || !growth_bytes.is_multiple_of(PAGE)
    {
        return Err("io_uring requires 4 KiB pages and a page-aligned growth increment".into());
    }
    let growth = Growth::new(growth_bytes as u64, growth::file_limit()?);
    let target = slab_path(path, 0).map_err(|e| CuError::new_with_cause("Invalid log path", e))?;
    let queue = Queue::new(&target, growth)
        .map_err(|e| CuError::new_with_cause("Cannot initialize io_uring or direct log file", e))?;
    let buffered = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NOFOLLOW)
        .open(&target)
        .map_err(|e| CuError::new_with_cause("Cannot open buffered log file", e))?;
    let prepare = || -> io::Result<()> {
        let a = buffered.metadata()?;
        let b = queue.direct.file.metadata()?;
        if (a.dev(), a.ino()) != (b.dev(), b.ino()) {
            return Err(io::Error::other("Log file changed during setup"));
        }
        buffered.try_lock().map_err(io::Error::from)?;
        buffered.set_len(0)?;
        buffered.set_len(queue.growth.length)?;
        publish_slab_family(path)?;
        buffered.unlock()
    };
    prepare().map_err(|e| CuError::new_with_cause("Cannot initialize log family", e))?;
    let check_at = queue.growth.length / 2;
    let file = Arc::new(LogFile {
        buffered,
        queue: Mutex::new(queue),
    });
    let storage = UringStorage {
        file: file.clone(),
        capacity: PAGE as u64,
        check_at,
    };
    Ok((
        ByteLogger::new(storage, 512, CapacityPolicy::Grow, PAGE as u64)?,
        Monitor(file),
    ))
}

impl ByteStorage for UringStorage {
    type Region = UringRegion;
    fn len(&self) -> u64 {
        self.capacity
    }
    fn grow(&mut self, end: u64) -> CuResult<()> {
        if end > self.capacity {
            if end >= self.check_at {
                self.check_at = lock(&self.file.queue)?.reserve(&self.file.buffered, end)?;
            }
            self.capacity = end;
        }
        Ok(())
    }
    fn region(&self, offset: u64, len: u64) -> CuResult<UringRegion> {
        if offset
            .checked_add(len)
            .is_none_or(|end| end > self.capacity)
        {
            return Err("Byte range exceeds backing file".into());
        }
        Ok(UringRegion {
            file: self.file.clone(),
            start: offset,
            length: len,
            pending: false,
            small: [0; PAGE],
            small_at: 0,
            used: 0,
        })
    }
    fn finish_growing(&mut self, header: &MainHeader, end: u64) -> CuResult<()> {
        let length = {
            let mut queue = lock(&self.file.queue)?;
            queue.finish_resize()?;
            queue.growth.length
        };
        let file = &self.file.buffered;
        // A live mmap reader can still access the original length.
        if end >= length || file.try_lock().is_err() {
            return publish_main(self, header);
        }
        let mut compact = header.clone();
        compact.sections_end = end;
        let result = publish_main(self, &compact).and_then(|()| {
            file.set_len(end)
                .map_err(|e| CuError::new_with_cause("Cannot trim io_uring log", e))
        });
        file.unlock()
            .map_err(|e| CuError::new_with_cause("Cannot unlock log", e))?;
        result
    }
}

pub struct UringRegion {
    file: Arc<LogFile>,
    start: u64,
    length: u64,
    pending: bool,
    // One fixed page per region. Scalar encoders can emit multiple tiny
    // slices per pixel, particularly for variable-length integer depths.
    small: [u8; PAGE],
    small_at: u64,
    used: usize,
}

impl UringRegion {
    fn absolute(&self, offset: u64, len: usize) -> CuResult<u64> {
        if offset
            .checked_add(len as u64)
            .is_none_or(|end| end > self.length)
        {
            return Err("Byte range exceeds section".into());
        }
        Ok(self.start + offset)
    }

    fn buffered_write(&self, absolute: u64, bytes: &[u8]) -> CuResult<()> {
        self.file
            .buffered
            .write_all_at(bytes, absolute)
            .map_err(|e| {
                // Sparse extension does not guarantee space for buffered edges.
                // A partially written header must prevent a clean close.
                if let Ok(mut queue) = self.file.queue.lock() {
                    queue.failed = true;
                }
                CuError::new_with_cause("Cannot write log bytes", e)
            })
    }

    fn flush_small(&mut self) -> CuResult<()> {
        if self.used != 0 {
            self.buffered_write(self.start + self.small_at, &self.small[..self.used])?;
            self.used = 0;
        }
        Ok(())
    }

    fn bulk(&mut self, offset: u64, source: Source<'_>) -> CuResult<()> {
        self.flush_small()?;
        let bytes = source.bytes();
        let absolute = self.absolute(offset, bytes.len())?;
        if self.start == 0 {
            lock(&self.file.queue)?.drain()?;
        }
        if bytes.len() < BULK {
            return self.buffered_write(absolute, bytes);
        }
        let head = absolute.wrapping_neg() as usize % PAGE;
        let end = bytes.len() - (bytes.len() - head) % PAGE;
        self.buffered_write(absolute, &bytes[..head])?;
        self.buffered_write(absolute + end as u64, &bytes[end..])?;
        self.pending = true;
        lock(&self.file.queue)?.checked(|queue| {
            let mut pos = head;
            while pos < end {
                let n = (end - pos).min(CHUNK);
                queue.push(
                    &self.file.buffered,
                    absolute + pos as u64,
                    source,
                    pos..pos + n,
                )?;
                pos += n;
            }
            Ok(())
        })
    }
}

impl ByteRegion for UringRegion {
    fn len(&self) -> u64 {
        self.length
    }
    fn read(&self, offset: u64, bytes: &mut [u8]) -> CuResult<()> {
        let absolute = self.absolute(offset, bytes.len())?;
        self.file
            .buffered
            .read_exact_at(bytes, absolute)
            .map_err(|e| CuError::new_with_cause("Cannot read log bytes", e))
    }
    fn write(&mut self, offset: u64, bytes: &[u8]) -> CuResult<()> {
        if bytes.len() >= PAGE || self.start == 0 {
            return self.bulk(offset, Source::Borrowed(bytes));
        }
        self.absolute(offset, bytes.len())?;
        if self.used != 0
            && (offset != self.small_at + self.used as u64 || self.used + bytes.len() > PAGE)
        {
            self.flush_small()?;
        }
        if self.used == 0 {
            self.small_at = offset;
        }
        let end = self.used + bytes.len();
        self.small[self.used..end].copy_from_slice(bytes);
        self.used = end;
        Ok(())
    }
    fn write_shared(&mut self, offset: u64, bytes: &SharedBytes) -> CuResult<()> {
        self.bulk(offset, Source::Shared(bytes))
    }
    fn begin_record_batching(&mut self) -> NonZeroUsize {
        NonZeroUsize::new(8).unwrap_or(NonZeroUsize::MIN)
    }
    fn commit(&mut self) -> CuResult<()> {
        self.flush_small()?;
        if self.pending {
            lock(&self.file.queue)?.drain()?;
            self.pending = false;
        }
        Ok(())
    }
    fn abort_record(&mut self, position: u64) {
        // Keep the preceding records in this batch. A failed record may
        // have started in the middle of the same buffered page.
        self.used = self
            .used
            .min(position.saturating_sub(self.small_at) as usize);
        // A retry may overwrite pages of the failed record.
        let _ = self.commit();
    }
    fn flush(&mut self) -> CuResult<()> {
        self.commit()?;
        #[cfg(feature = "mmap-fsync")]
        self.file
            .buffered
            .sync_data()
            .map_err(|e| CuError::new_with_cause("Cannot sync log", e))?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::UnifiedLogWrite;
    #[cfg(feature = "mmap")]
    use crate::{UnifiedLogRead, UnifiedLoggerRead};
    use cu29_traits::UnifiedLogType;

    #[test]
    #[ignore = "requires io_uring, direct I/O, and 16 MiB locked memory"]
    fn scalar_batch_keeps_prior_records_and_retries_at_the_same_offset() {
        let dir = log_dir();
        let path = dir.path().join("scalars.copper");
        let (_logger, monitor) = create(&path, 2 * BULK).unwrap();
        let storage = UringStorage {
            file: monitor.0.clone(),
            capacity: 2 * BULK as u64,
            check_at: BULK as u64,
        };
        let mut region = storage.region(BULK as u64, BULK as u64).unwrap();
        for i in 0..PAGE + 3 {
            region.write(i as u64, &[5]).unwrap();
        }
        let pos = (PAGE + 3) as u64;
        region.write(pos, &[6, 7]).unwrap();
        region.abort_record(pos);
        region.write(pos, &[8]).unwrap();
        region.write(pos + 2, &[9]).unwrap();
        region.commit().unwrap();
        let mut data = [0; PAGE + 6];
        region.read(0, &mut data).unwrap();
        assert_eq!(&data[..PAGE + 3], &[5; PAGE + 3]);
        assert_eq!(&data[PAGE + 3..], &[8, 0, 9]);
    }

    #[test]
    fn staging_matches_direct_io_geometry() {
        let buffer = Staging::new().unwrap();
        assert!(buffer.0.as_ptr().addr().is_multiple_of(PAGE));
        assert_eq!(buffer.0.len(), CHUNK);
    }

    #[test]
    fn interrupted_submission_retries_until_success_or_permanent_error() {
        let mut calls = 0;
        let result = retry_interrupted(|| {
            calls += 1;
            match calls {
                1 => Err(io::ErrorKind::Interrupted.into()),
                2 => Err(io::ErrorKind::PermissionDenied.into()),
                _ => panic!("retried a permanent error"),
            }
        });
        assert_eq!(result.unwrap_err().kind(), io::ErrorKind::PermissionDenied);
        assert_eq!(calls, 2);
    }

    pub(super) fn log_dir() -> tempfile::TempDir {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/uring-tests");
        std::fs::create_dir_all(&root).unwrap();
        tempfile::tempdir_in(root).unwrap()
    }

    #[test]
    #[ignore = "requires io_uring and 16 MiB locked memory"]
    fn failed_direct_open_preserves_existing_log_family() {
        let dir = log_dir();
        let path = dir.path().join("existing.copper");
        let first = slab_path(&path, 0).unwrap();
        let suffix = slab_path(&path, 1).unwrap();
        std::fs::write(&path, b"original").unwrap();
        std::os::unix::fs::symlink(&path, &first).unwrap();
        std::fs::write(&suffix, b"suffix").unwrap();
        let Err(error) = create(&path, PAGE) else {
            panic!("accepted a symlink as a direct slab");
        };
        assert!(
            error
                .to_string()
                .contains("Cannot initialize io_uring or direct log file")
        );
        assert_eq!(std::fs::read(&path).unwrap(), b"original");
        assert_eq!(std::fs::read(&suffix).unwrap(), b"suffix");
    }

    #[test]
    #[ignore = "requires io_uring, direct I/O, and 16 MiB locked memory"]
    fn single_file_grows_around_live_sections_and_trims_on_close() {
        let dir = log_dir();
        let path = dir.path().join("growth.copper");
        let target = slab_path(&path, 0).unwrap();
        let suffix = slab_path(&path, 1).unwrap();
        std::fs::write(&suffix, b"old").unwrap();
        let (mut logger, monitor) = create(&path, PAGE).unwrap();
        assert_eq!(target.metadata().unwrap().len(), PAGE as u64);
        let size = 2 * BULK;
        let mut first = logger
            .add_section(UnifiedLogType::CopperList, size)
            .unwrap();
        for value in 1u8..=4 {
            let mut section = logger
                .add_section(UnifiedLogType::CopperList, size)
                .unwrap();
            section.append(vec![value; BULK]).unwrap();
            logger.try_flush_section(&mut section).unwrap();
        }
        first.append(vec![0u8; BULK]).unwrap();
        logger.try_flush_section(&mut first).unwrap();
        drop(first);
        assert!(!suffix.exists());
        assert_eq!(
            path.metadata().unwrap().ino(),
            target.metadata().unwrap().ino()
        );
        drop(logger);
        assert!(monitor.stats().unwrap().growth.catch_up_extensions >= 1);
        assert_eq!(target.metadata().unwrap().len(), (512 + 5 * size) as u64);
        #[cfg(feature = "mmap")]
        {
            let mut reader = UnifiedLoggerRead::new(&path).unwrap();
            assert!(reader.raw_main_header().clean_close);
            for value in 0u8..=4 {
                let data = reader
                    .read_next_section_type(UnifiedLogType::CopperList)
                    .unwrap()
                    .unwrap();
                let (bytes, used) =
                    bincode::decode_from_slice::<Vec<u8>, _>(&data, bincode::config::standard())
                        .unwrap();
                assert_eq!(used, data.len());
                assert_eq!(bytes, vec![value; BULK]);
            }
        }
    }

    #[cfg(feature = "mmap")]
    #[test]
    #[ignore = "requires io_uring, direct I/O, and 16 MiB locked memory"]
    fn live_reader_prevents_truncation() {
        let dir = log_dir();
        let path = dir.path().join("reader.copper");
        let (logger, _monitor) = create(&path, 2 * PAGE).unwrap();
        let reader = UnifiedLoggerRead::new(&path).unwrap();
        drop(logger);
        assert_eq!(path.metadata().unwrap().len(), 2 * PAGE as u64);
        assert!(create(&path, PAGE).is_err());
        drop(reader);
        assert!(
            UnifiedLoggerRead::new(&path)
                .unwrap()
                .raw_main_header()
                .clean_close
        );
    }

    #[cfg(feature = "mmap")]
    #[test]
    #[ignore = "requires io_uring, direct I/O, and 16 MiB locked memory"]
    fn background_growth_covers_new_sections_without_advancing_published_bounds() {
        let dir = log_dir();
        let path = dir.path().join("ahead.copper");
        let (mut logger, monitor) = create(&path, BULK).unwrap();
        let first = logger
            .add_section(UnifiedLogType::CopperList, BULK)
            .unwrap();
        let before = monitor.stats().unwrap().growth.catch_up_extensions;
        lock(&monitor.0.queue).unwrap().finish_resize().unwrap();
        assert_eq!(monitor.stats().unwrap().growth.background_extensions, 1);
        let length = path.metadata().unwrap().len();
        assert!(length >= (512 + 3 * BULK) as u64);
        let reader = UnifiedLoggerRead::new(&path).unwrap();
        assert_eq!(reader.raw_main_header().sections_end, (512 + BULK) as u64);
        drop(reader);
        let second = logger
            .add_section(UnifiedLogType::CopperList, BULK)
            .unwrap();
        assert_eq!(monitor.stats().unwrap().growth.catch_up_extensions, before);
        drop((first, second, logger));
        assert_eq!(path.metadata().unwrap().len(), (512 + 2 * BULK) as u64);
    }

    #[cfg(feature = "mmap")]
    #[test]
    #[ignore = "requires io_uring, direct I/O, and 16 MiB locked memory"]
    fn failed_completion_prevents_clean_header_publication() {
        let dir = log_dir();
        let path = dir.path().join("fault.copper");
        let (mut logger, monitor) = create(&path, 2 * BULK).unwrap();
        {
            let mut queue = monitor.0.queue.lock().unwrap();
            // Force EBADF at completion without touching the mapped header.
            queue.direct.file = File::open(&path).unwrap();
            queue
                .push(
                    &monitor.0.buffered,
                    PAGE as u64,
                    Source::Borrowed(&[0; PAGE]),
                    0..PAGE,
                )
                .unwrap();
        }
        assert!(logger.close().is_err());
        assert!(monitor.0.queue.lock().unwrap().failed);
        drop(logger);
        assert!(
            !UnifiedLoggerRead::new(&path)
                .unwrap()
                .raw_main_header()
                .clean_close
        );
    }

    #[test]
    fn reordered_short_and_failed_completions_release_only_their_own_buffers() {
        let owners = [
            Arc::new([0u8; PAGE]),
            Arc::new([1; PAGE]),
            Arc::new([2; PAGE]),
        ];
        let mut slots = owners.each_ref().map(|owner| {
            // SAFETY: the array stays immutable and allocated through the last Arc.
            let bytes = unsafe { SharedBytes::new(owner.clone(), owner.as_slice()) };
            Slot {
                staging: Staging::new().unwrap(),
                owner: Some(bytes),
                expected: PAGE as u32,
            }
        });
        let mut active = slots.len();
        assert!(complete(&mut slots, &mut active, 2, 512).is_err());
        assert_eq!(owners.each_ref().map(Arc::strong_count), [2, 2, 1]);
        assert_eq!(active, 2);
        let error = complete(&mut slots, &mut active, 0, -libc::ENOSPC).unwrap_err();
        assert_eq!(error.raw_os_error(), Some(libc::ENOSPC));
        assert_eq!(owners.each_ref().map(Arc::strong_count), [1, 2, 1]);
        complete(&mut slots, &mut active, 1, PAGE as i32).unwrap();
        assert_eq!(owners.each_ref().map(Arc::strong_count), [1; 3]);
        assert_eq!(active, 0);
        assert!(slots.iter().all(|slot| slot.expected == 0));
    }
}
