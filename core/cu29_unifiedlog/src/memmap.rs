//! Mapped-file adapter for the byte-addressed section chain.
use crate::byte_log::{
    ByteLogger, ByteRegion, ByteSection, ByteStorage, publish_main, read_main, read_section_header,
};
use crate::{ApplicationMetadata, CapacityPolicy, MainHeader, SectionHeader, UnifiedLogRead};
use alloc::borrow::Cow;
use alloc::sync::Arc;
use bincode::{config::standard, decode_from_slice};
use cu29_traits::{CuError, CuResult, UnifiedLogType};
use memmap2::{Mmap, MmapMut};
use std::fs::{File, OpenOptions};
use std::io::{self, Read};
#[cfg(target_os = "linux")]
use std::os::unix::fs::FileExt;
use std::path::{Path, PathBuf};

#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
mod device_stats;
#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
mod sampler;

const MAX_SPANS: usize = 64;
// Issue a single positional write for large contiguous encoder output.
#[cfg(any(target_os = "linux", windows))]
const BULK_WRITE_BYTES: usize = 64 * 1024;

enum Mapping {
    Read(Mmap),
    Write {
        mapping: core::cell::UnsafeCell<MmapMut>,
        #[cfg(any(target_os = "linux", windows, feature = "mmap-fsync"))]
        file: File,
    },
}
struct MappedFile {
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    tracked: std::sync::atomic::AtomicU8,
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    identity: (u64, u64),
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    index: usize,
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    next: std::sync::atomic::AtomicPtr<MappedFile>,
    mapping: Mapping,
    pointer: *mut u8,
    length: usize,
}
// SAFETY: Sections receive disjoint ranges and exclusive generation leases. Header
// access uses the same lease. Only read-only mappings expose borrowed payload slices.
unsafe impl Send for MappedFile {}
unsafe impl Sync for MappedFile {}
impl MappedFile {
    fn new(file: File, writable: bool, _index: usize) -> io::Result<Self> {
        #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
        let identity = {
            use std::os::unix::fs::MetadataExt;
            let meta = file.metadata()?;
            (meta.dev(), meta.ino())
        };
        // SAFETY: Copper owns these backing files; external mutation is unsupported.
        let (mapping, pointer, length) = unsafe {
            if writable {
                let mut mapping = MmapMut::map_mut(&file)?;
                // Readahead can populate large folios that small slab updates dirty repeatedly.
                #[cfg(target_os = "linux")]
                let _ = mapping.advise(memmap2::Advice::Random);
                let pointer = mapping.as_mut_ptr();
                let length = mapping.len();
                (
                    Mapping::Write {
                        mapping: core::cell::UnsafeCell::new(mapping),
                        #[cfg(any(target_os = "linux", windows, feature = "mmap-fsync"))]
                        file,
                    },
                    pointer,
                    length,
                )
            } else {
                let mapping = Mmap::map(&file)?;
                let pointer = mapping.as_ptr().cast_mut();
                let length = mapping.len();
                (Mapping::Read(mapping), pointer, length)
            }
        };
        Ok(Self {
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            tracked: 0.into(),
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            index: _index,
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            next: Default::default(),
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            identity,
            mapping,
            pointer,
            length,
        })
    }
}

/// A range keeps mappings alive even after the logger is dropped.
pub struct MmapRegion {
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    stats: Option<crate::io_stats::LogIoMonitor>,
    maps: [Option<Arc<MappedFile>>; MAX_SPANS],
    first: usize,
    slab_size: usize,
    length: u64,
    #[cfg(test)]
    flushed: Vec<(usize, usize)>,
}
impl MmapRegion {
    fn visit(
        &self,
        offset: u64,
        len: usize,
        mut visit: impl FnMut(&MappedFile, usize, usize, usize) -> CuResult<()>,
    ) -> CuResult<()> {
        if offset
            .checked_add(len as u64)
            .is_none_or(|end| end > self.length)
        {
            return Err(CuError::from("Mapped range exceeds section"));
        }
        let mut cursor = self.first
            + usize::try_from(offset).map_err(|_| CuError::from("Offset exceeds address space"))?;
        let mut done = 0;
        while done < len {
            let index = cursor / self.slab_size;
            let local = cursor % self.slab_size;
            let map = self
                .maps
                .get(index)
                .and_then(Option::as_ref)
                .ok_or_else(|| CuError::from("Missing mapped slab"))?;
            let count = (len - done).min(map.length.saturating_sub(local));
            if count == 0 {
                return Err(CuError::from("Truncated mapped slab"));
            }
            visit(map, local, done, count)?;
            cursor += count;
            done += count;
        }
        Ok(())
    }
}
impl ByteRegion for MmapRegion {
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    fn accepted(&self, kind: UnifiedLogType, bytes: u64) {
        if let Some(stats) = &self.stats {
            stats.accepted(kind, bytes);
        }
    }
    fn len(&self) -> u64 {
        self.length
    }
    fn read(&self, offset: u64, bytes: &mut [u8]) -> CuResult<()> {
        self.visit(offset, bytes.len(), |map, local, done, count| {
            // SAFETY: Reads are bounded to a leased section or read-only file mapping.
            unsafe {
                core::ptr::copy_nonoverlapping(
                    map.pointer.add(local),
                    bytes[done..].as_mut_ptr(),
                    count,
                );
            }
            Ok(())
        })
    }
    fn write(&mut self, offset: u64, bytes: &[u8]) -> CuResult<()> {
        self.visit(offset, bytes.len(), |map, local, done, count| {
            let Mapping::Write {
                #[cfg(any(target_os = "linux", windows))]
                file,
                ..
            } = &map.mapping
            else {
                return Err(CuError::from("Read-only mapped storage"));
            };
            #[cfg(any(target_os = "linux", windows))]
            if count >= BULK_WRITE_BYTES {
                #[cfg(target_os = "linux")]
                let result = file.write_all_at(&bytes[done..done + count], local as u64);
                #[cfg(windows)]
                let result = write_all_at(file, &bytes[done..done + count], local as u64);
                return result.map_err(|e| CuError::new_with_cause("Cannot write backing slab", e));
            }
            // SAFETY: The allocator gives disjoint sections exclusive generation leases.
            // A header update seals its lease before writing; reclamation cannot overlap
            // an encoder holding BUSY. No mutable Rust references to a mapping escape.
            unsafe {
                core::ptr::copy_nonoverlapping(
                    bytes[done..].as_ptr(),
                    map.pointer.add(local),
                    count,
                );
            }
            Ok(())
        })
    }
    fn commit(&mut self) -> CuResult<()> {
        Ok(())
    }
    fn flush(&mut self) -> CuResult<()> {
        let length = usize::try_from(self.length)
            .map_err(|_| CuError::from("Section exceeds address space"))?;
        #[cfg(test)]
        let mut flushed = Vec::new();
        self.visit(0, length, |map, local, _, count| {
            let result = match &map.mapping {
                Mapping::Write {
                    mapping,
                    #[cfg(feature = "mmap-fsync")]
                    file,
                    ..
                } => {
                    // SAFETY: Flushing observes the mapping without creating payload slices.
                    let mapping = unsafe { &*mapping.get() };
                    #[cfg(not(feature = "mmap-fsync"))]
                    {
                        mapping.flush_async_range(local, count)
                    }
                    #[cfg(feature = "mmap-fsync")]
                    {
                        mapping
                            .flush_range(local, count)
                            .and_then(|()| file.sync_all())
                    }
                }
                Mapping::Read(mapping) => {
                    let _ = mapping.len();
                    return Ok(());
                }
            };
            #[cfg(test)]
            flushed.push((local, count));
            result.map_err(|e| CuError::new_with_cause("Cannot flush mapped section", e))
        })?;
        #[cfg(test)]
        self.flushed.extend(flushed);
        Ok(())
    }
}

#[doc(hidden)]
pub struct MmapStorage {
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    sampler: Option<sampler::Sampler>,
    path: PathBuf,
    slab_size: usize,
    maps: Vec<Arc<MappedFile>>,
    writable: bool,
    // An unmapped append tail must be reopened without truncation, including on retry.
    restore_tail: bool,
    // Keep slab zero shared-locked while a reader can still use the old bounds.
    _reader_guard: Option<File>,
}
fn slab_path(path: &Path, index: usize) -> io::Result<PathBuf> {
    let stem = path
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or_else(|| io::Error::other("Invalid log file name"))?;
    let extension = path
        .extension()
        .and_then(|s| s.to_str())
        .ok_or_else(|| io::Error::other("Log file requires an extension"))?;
    Ok(path.with_file_name(format!("{stem}_{index}.{extension}")))
}
impl MmapStorage {
    fn payload_view(&self, offset: u64, len: usize) -> CuResult<Cow<'_, [u8]>> {
        if len == 0 {
            return Ok(Cow::Borrowed(&[]));
        }
        let stride = self.slab_size as u64;
        let start = (offset % stride) as usize;
        if len > self.slab_size - start {
            // Separate files have independent mappings, even when adjacent in memory.
            return self.copy_payload(offset, len).map(Cow::Owned);
        }
        let index = usize::try_from(offset / stride)
            .map_err(|_| CuError::from("Offset exceeds address space"))?;
        let slab = self
            .maps
            .get(index)
            .ok_or_else(|| CuError::from("Missing mapped slab"))?;
        let Mapping::Read(map) = &slab.mapping else {
            return Err(CuError::from("Cannot borrow a writable mapping"));
        };
        map.get(start..start + len)
            .map(Cow::Borrowed)
            .ok_or_else(|| CuError::from("Truncated mapped slab"))
    }

    fn copy_payload(&self, offset: u64, len: usize) -> CuResult<Vec<u8>> {
        let region = self.region(offset, len as u64)?;
        let mut bytes = vec![0; len];
        region.read(0, &mut bytes)?;
        Ok(bytes)
    }

    fn open(path: &Path, append_slab_size: Option<usize>) -> io::Result<Self> {
        let writable = append_slab_size.is_some();
        let reader_guard = if writable {
            None
        } else {
            let first = File::open(slab_path(path, 0)?)?;
            first.lock_shared()?;
            Some(first)
        };
        let mut stride = append_slab_size;
        let mut maps: Vec<Arc<MappedFile>> = Vec::new();
        for index in 0.. {
            let file = match OpenOptions::new()
                .read(true)
                .write(writable)
                .open(slab_path(path, index)?)
            {
                Ok(file) => file,
                Err(e) if index > 0 && e.kind() == io::ErrorKind::NotFound => break,
                Err(e) => return Err(e),
            };
            let length = usize::try_from(file.metadata()?.len())
                .map_err(|_| io::Error::other("Slab exceeds address space"))?;
            let slab_size = *stride.get_or_insert(length);
            if length == 0
                || !length.is_multiple_of(512)
                || length > slab_size
                || maps
                    .last()
                    .is_some_and(|previous| previous.length != slab_size)
            {
                return Err(io::Error::other("Inconsistent backing slab sizes"));
            }
            maps.push(Arc::new(MappedFile::new(file, writable, index)?));
        }
        Ok(Self {
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            sampler: None,
            path: path.to_path_buf(),
            slab_size: stride.expect("slab zero was opened"),
            maps,
            writable,
            restore_tail: false,
            _reader_guard: reader_guard,
        })
    }
    fn create(path: &Path, slab_size: usize) -> io::Result<Self> {
        if slab_size < 1024 || !slab_size.is_multiple_of(512) {
            return Err(io::Error::other(
                "Slab size must be a multiple of 512 bytes",
            ));
        }
        let mut storage = Self {
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            sampler: None,
            path: path.to_path_buf(),
            slab_size,
            maps: Vec::new(),
            writable: true,
            restore_tail: false,
            _reader_guard: None,
        };
        storage.grow(slab_size as u64).map_err(io::Error::other)?;
        // Remove old suffixes only for this explicitly replaced log.
        for index in 1.. {
            match std::fs::remove_file(slab_path(path, index)?) {
                Ok(()) => {}
                Err(e) if e.kind() == io::ErrorKind::NotFound => break,
                Err(e) => return Err(e),
            }
        }
        match std::fs::remove_file(path) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(e),
        }
        let target = slab_path(path, 0)?;
        #[cfg(unix)]
        std::os::unix::fs::symlink(target.file_name().unwrap(), path)?;
        #[cfg(not(unix))]
        std::fs::hard_link(target, path)?;
        Ok(storage)
    }
}
// Positional writes reach the same cache-manager pages that back the mapped view.
#[cfg(windows)]
fn write_all_at(file: &File, mut bytes: &[u8], mut offset: u64) -> io::Result<()> {
    use std::os::windows::fs::FileExt;
    // `seek_write` may write fewer bytes than requested.
    while !bytes.is_empty() {
        match file.seek_write(bytes, offset) {
            Ok(0) => return Err(io::ErrorKind::WriteZero.into()),
            Ok(written) => {
                bytes = &bytes[written..];
                offset += written as u64;
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    Ok(())
}
#[cfg(windows)]
fn mark_sparse(file: &File) -> io::Result<()> {
    use std::os::windows::io::AsRawHandle;
    use std::ptr::{null, null_mut};
    use windows_sys::Win32::Foundation::{ERROR_INVALID_FUNCTION, ERROR_NOT_SUPPORTED};
    use windows_sys::Win32::System::{IO::DeviceIoControl, Ioctl::FSCTL_SET_SPARSE};

    let mut returned = 0;
    // SAFETY: The file and byte count outlive the synchronous call. This control
    // code sets the sparse flag when called without an input buffer.
    if unsafe {
        DeviceIoControl(
            file.as_raw_handle(),
            FSCTL_SET_SPARSE,
            null(),
            0,
            null_mut(),
            0,
            &mut returned,
            null_mut(),
        )
    } != 0
    {
        return Ok(());
    }
    let error = io::Error::last_os_error();
    match error.raw_os_error().map(|code| code as u32) {
        Some(ERROR_INVALID_FUNCTION | ERROR_NOT_SUPPORTED) => Ok(()),
        _ => Err(error),
    }
}

impl ByteStorage for MmapStorage {
    type Region = MmapRegion;
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    fn monitor_io(
        &self,
        clock: &cu29_clock::RobotClock,
        storage: &crate::io_stats::StorageProfile,
    ) -> Option<crate::io_stats::LogIoMonitor> {
        let sampler = self.sampler.as_ref()?;
        let stats = &sampler.stats;
        let mut slot = stats.latest.lock().ok()?;
        slot.clock = Some(clock.clone());
        slot.storage = *storage;
        if sampler.supports_checkpoints {
            stats.pressure.rate.store(
                storage
                    .sustained_write_bytes_per_second
                    .map_or(0, |rate| rate.get()),
                std::sync::atomic::Ordering::Release,
            );
        }
        slot.generation = slot.generation.wrapping_add(1);
        slot.sample = None;
        Some(stats.clone())
    }
    fn len(&self) -> u64 {
        self.maps.last().map_or(0, |last| {
            (self.maps.len() - 1) as u64 * self.slab_size as u64 + last.length as u64
        })
    }
    fn grow(&mut self, end: u64) -> CuResult<()> {
        if end <= self.len() {
            return Ok(());
        }
        if !self.writable {
            return Err(CuError::from("Read-only storage cannot grow"));
        }
        if self
            .maps
            .last()
            .is_some_and(|map| map.length < self.slab_size)
        {
            // Windows requires the short view to be unmapped before extending the file.
            self.maps.pop();
            self.restore_tail = true;
        }
        let count = end.div_ceil(self.slab_size as u64);
        while (self.maps.len() as u64) < count {
            let path = slab_path(&self.path, self.maps.len())
                .map_err(|e| CuError::new_with_cause("Invalid slab path", e))?;
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .create(!self.restore_tail)
                .truncate(!self.restore_tail)
                .open(path)
                .map_err(|e| CuError::new_with_cause("Cannot create backing slab", e))?;
            #[cfg(windows)]
            mark_sparse(&file)
                .map_err(|e| CuError::new_with_cause("Cannot mark backing slab sparse", e))?;
            file.set_len(self.slab_size as u64)
                .map_err(|e| CuError::new_with_cause("Cannot allocate backing slab", e))?;
            self.maps.push(Arc::new(
                MappedFile::new(file, true, self.maps.len())
                    .map_err(|e| CuError::new_with_cause("Cannot map backing slab", e))?,
            ));
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            if let Some(sampler) = &self.sampler {
                sampler.track(self.maps.last().unwrap());
            }
            self.restore_tail = false;
        }
        Ok(())
    }
    fn finish_growing(&mut self, header: &MainHeader, end: u64) -> CuResult<()> {
        if end >= self.len() {
            return publish_main(self, header);
        }
        let guard = OpenOptions::new()
            .read(true)
            .write(true)
            .open(
                slab_path(&self.path, 0)
                    .map_err(|e| CuError::new_with_cause("Invalid slab path", e))?,
            )
            .map_err(|e| CuError::new_with_cause("Cannot open backing slab", e))?;
        // Readers that opened before close can seek anywhere inside their mapped bounds.
        // Keep those views valid, including on Unix where truncation would succeed.
        if guard.try_lock().is_err() {
            return publish_main(self, header);
        }
        // Publish the compact bounds first. An interruption at any later step
        // leaves a readable log with some spare space still on disk.
        let mut header = header.clone();
        header.sections_end = end;
        publish_main(self, &header)?;

        let stride = self.slab_size as u64;
        let retained = end.div_ceil(stride) as usize;
        let last_len = (end - 1) % stride + 1;
        let last_index = retained - 1;
        let last_needs_trim = last_len != self.maps[last_index].length as u64;
        let count = self.maps.len();
        // Release our views before resizing on Windows. Delete suffixes from
        // the end so even a partial cleanup leaves a contiguous slab family.
        self.maps.truncate(last_index);
        let trim = || -> io::Result<()> {
            for index in (retained..count).rev() {
                std::fs::remove_file(slab_path(&self.path, index)?)?;
            }
            if last_needs_trim && last_index == 0 {
                guard.set_len(last_len)?;
            } else if last_needs_trim {
                OpenOptions::new()
                    .write(true)
                    .open(slab_path(&self.path, last_index)?)?
                    .set_len(last_len)?;
            }
            Ok(())
        };
        if let Err(error) = trim() {
            eprintln!("Failed to trim closed log: {error}");
        }
        Ok(())
    }
    fn region(&self, offset: u64, length: u64) -> CuResult<MmapRegion> {
        if offset
            .checked_add(length)
            .is_none_or(|end| end > self.len())
        {
            return Err(CuError::from("Byte range exceeds backing storage"));
        }
        let begin = usize::try_from(offset / self.slab_size as u64)
            .map_err(|_| CuError::from("Offset exceeds address space"))?;
        let count =
            ((offset % self.slab_size as u64 + length).div_ceil(self.slab_size as u64)) as usize;
        if count > MAX_SPANS {
            return Err(CuError::from("Section spans more than 64 backing files"));
        }
        let mut maps = core::array::from_fn(|_| None);
        for (slot, mapping) in maps.iter_mut().zip(self.maps[begin..begin + count].iter()) {
            *slot = Some(mapping.clone());
        }
        #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
        if let Some(sampler) = &self.sampler {
            for map in &self.maps[begin..begin + count] {
                sampler.track(map);
            }
        }
        Ok(MmapRegion {
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            stats: self.sampler.as_ref().map(|s| s.stats.clone()),
            maps,
            first: (offset % self.slab_size as u64) as usize,
            slab_size: self.slab_size,
            length,
            #[cfg(test)]
            flushed: Vec::new(),
        })
    }
}
pub type MmapSectionStorage = ByteSection<MmapRegion>;
pub type MmapUnifiedLoggerWrite = ByteLogger<MmapStorage>;
pub enum MmapUnifiedLogger {
    Read(MmapUnifiedLoggerRead),
    Write(MmapUnifiedLoggerWrite),
}

#[derive(Default)]
pub struct MmapUnifiedLoggerBuilder {
    file_base_name: Option<PathBuf>,
    preallocated_size: Option<usize>,
    write: bool,
    create: bool,
    append: bool,
    capacity: Option<u64>,
    policy: CapacityPolicy,
}
impl MmapUnifiedLoggerBuilder {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn file_base_name(mut self, path: &Path) -> Self {
        self.file_base_name = Some(path.to_path_buf());
        self
    }
    pub fn preallocated_size(mut self, size: usize) -> Self {
        self.preallocated_size = Some(size);
        self
    }
    pub fn write(mut self, write: bool) -> Self {
        self.write = write;
        self
    }
    pub fn create(mut self, create: bool) -> Self {
        self.create = create;
        self
    }
    pub fn append(mut self, append: bool) -> Self {
        self.append = append;
        self
    }
    /// Bound rotating sections by a byte capacity, retaining static metadata.
    pub fn rollover(mut self, size: usize) -> Self {
        self.capacity = Some(size as u64);
        self.policy = CapacityPolicy::OverwriteOldest;
        self
    }
    pub fn capacity(mut self, size: u64, policy: CapacityPolicy) -> Self {
        self.capacity = Some(size);
        self.policy = policy;
        self
    }
    pub fn build(self) -> io::Result<MmapUnifiedLogger> {
        let path = self
            .file_base_name
            .ok_or_else(|| io::Error::other("Log file path is required"))?;
        if !(self.write && self.create) {
            return MmapUnifiedLoggerRead::new(&path).map(MmapUnifiedLogger::Read);
        }
        let slab_size = self
            .preallocated_size
            .ok_or_else(|| io::Error::other("Preallocated size is required"))?;
        let slab_size = slab_size
            .checked_add(511)
            .ok_or_else(|| io::Error::other("Slab size overflow"))?
            / 512
            * 512;
        let slab_size = slab_size.max(1024);
        let storage = if self.append {
            MmapStorage::open(&path, Some(slab_size))?
        } else {
            MmapStorage::create(&path, slab_size)?
        };
        #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
        let storage = {
            let mut storage = storage;
            let sampler = sampler::Sampler::new(
                path.clone(),
                self.policy != CapacityPolicy::OverwriteOldest,
            )?;
            for map in &storage.maps {
                sampler.track(map);
            }
            storage.sampler = Some(sampler);
            storage
        };
        let logger = if self.append {
            let capacity = self
                .capacity
                .unwrap_or(storage.maps.len() as u64 * slab_size as u64);
            ByteLogger::append(storage, self.policy, capacity)
        } else {
            ByteLogger::new(
                storage,
                512,
                self.policy,
                self.capacity.unwrap_or(slab_size as u64),
            )
        }
        .map_err(io::Error::other)?;
        Ok(MmapUnifiedLogger::Write(logger))
    }
}

/// A byte offset relative to the beginning of the log.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct LogPosition(pub u64);
pub struct MmapUnifiedLoggerRead {
    storage: MmapStorage,
    main_header: MainHeader,
    cursor: u64,
    remaining: u64,
}
impl MmapUnifiedLoggerRead {
    pub fn new(path: &Path) -> io::Result<Self> {
        let storage = MmapStorage::open(path, None)?;
        let main_header = read_main(&storage).map_err(io::Error::other)?;
        let cursor = if main_header.metadata_offset != 0 {
            main_header.metadata_offset
        } else {
            main_header.head_section
        };
        let remaining = main_header.sections_end / 512 + 2;
        Ok(Self {
            storage,
            main_header,
            cursor,
            remaining,
        })
    }
    pub fn raw_main_header(&self) -> &MainHeader {
        &self.main_header
    }
    pub fn position(&self) -> LogPosition {
        LogPosition(self.cursor)
    }
    pub fn seek(&mut self, position: LogPosition) -> CuResult<()> {
        if position.0 != 0 {
            self.section_header(position.0)?;
        }
        self.cursor = position.0;
        self.remaining = self.main_header.sections_end / 512 + 2;
        Ok(())
    }
    pub fn application_metadata(&self) -> CuResult<Option<ApplicationMetadata>> {
        if self.main_header.metadata_offset == 0 {
            return Ok(None);
        }
        self.application_metadata_at(self.main_header.metadata_offset)
            .map(Some)
    }
    /// Read a committed application metadata section at its log offset.
    pub fn application_metadata_at(&self, offset: u64) -> CuResult<ApplicationMetadata> {
        let h = self.section_header(offset)?;
        if h.entry_type != UnifiedLogType::ApplicationMetadata || h.is_open {
            return Err(CuError::from("Invalid static application metadata"));
        }
        let mut data = vec![0; h.used as usize];
        self.storage
            .region(offset + u64::from(h.block_size), h.used as u64)?
            .read(0, &mut data)?;
        let (metadata, used) = decode_from_slice::<ApplicationMetadata, _>(&data, standard())
            .map_err(|e| CuError::new_with_cause("Invalid application metadata", e))?;
        // Earlier writers appended a redundant catalog pointer.
        if used != data.len()
            && !matches!(decode_from_slice::<u64, _>(&data[used..], standard()), Ok((_, n)) if used + n == data.len())
        {
            return Err(CuError::from("Invalid metadata body length"));
        }
        Ok(metadata)
    }
    fn section_header(&self, offset: u64) -> CuResult<SectionHeader> {
        if !offset.is_multiple_of(512)
            || offset < self.main_header.page_size as u64
            || offset >= self.main_header.sections_end
        {
            return Err(CuError::from("Invalid section offset"));
        }
        let h = read_section_header(&self.storage, offset, self.main_header.format_version)?;
        let limit = if offset < self.main_header.sections_begin {
            self.main_header.sections_begin
        } else {
            self.main_header.sections_end
        };
        if offset
            .checked_add(h.allocated)
            .is_none_or(|end| end > limit)
        {
            return Err(CuError::from("Section exceeds logical byte bounds"));
        }
        if h.next_section != 0
            && (!h.next_section.is_multiple_of(512)
                || h.next_section < self.main_header.page_size as u64
                || h.next_section >= self.main_header.sections_end)
        {
            return Err(CuError::from("Invalid section link"));
        }
        if offset >= self.main_header.sections_begin {
            if h.next_section != 0 && h.next_section < self.main_header.sections_begin {
                return Err(CuError::from("Data links into static metadata"));
            }
            if (offset == self.main_header.tail_section) != (h.next_section == 0) {
                return Err(CuError::from("Invalid tail link"));
            }
        }
        Ok(h)
    }
    /// Internal debug reader for stable recordings. Keep the log unchanged during
    /// replay. Open sections and logs without a clean close use the snapshot path.
    #[doc(hidden)]
    pub fn read_section_view(&mut self) -> CuResult<(SectionHeader, Cow<'_, [u8]>)> {
        if self.cursor == 0 {
            return Ok((self.raw_skip_section()?, Cow::Borrowed(&[])));
        }
        let header = self.section_header(self.cursor)?;
        let next = self.next_cursor(&header)?;
        let offset = self.cursor + u64::from(header.block_size);
        let len = header.used as usize;
        let bytes = if self.main_header.clean_close && !header.is_open {
            self.storage.payload_view(offset, len)?
        } else {
            Cow::Owned(self.storage.copy_payload(offset, len)?)
        };
        self.cursor = next;
        self.remaining -= 1;
        Ok((header, bytes))
    }

    fn next_cursor(&self, h: &SectionHeader) -> CuResult<u64> {
        if self.remaining == 0 {
            return Err(CuError::from("Cyclic section links"));
        }
        if self.cursor < self.main_header.sections_begin && h.next_section == 0 {
            Ok(self.main_header.head_section)
        } else {
            Ok(h.next_section)
        }
    }

    fn advance(&mut self, h: &SectionHeader) -> CuResult<()> {
        self.cursor = self.next_cursor(h)?;
        self.remaining -= 1;
        Ok(())
    }
    pub fn raw_skip_section(&mut self) -> CuResult<SectionHeader> {
        if self.cursor == 0 {
            return Ok(SectionHeader {
                entry_type: UnifiedLogType::LastEntry,
                is_open: !self.main_header.clean_close,
                allocated: 512,
                ..SectionHeader::default()
            });
        }
        let h = self.section_header(self.cursor)?;
        self.advance(&h)?;
        Ok(h)
    }
    pub fn end_of_log(&mut self) -> CuResult<LogPosition> {
        if !self.main_header.clean_close {
            return Err(CuError::from("Log was not cleanly closed"));
        }
        while self.cursor != 0 {
            if self.raw_skip_section()?.is_open {
                return Err(CuError::from("Log contains an open section"));
            }
        }
        Ok(LogPosition(0))
    }
    pub fn scan_section_bytes(&mut self, kind: UnifiedLogType) -> CuResult<u64> {
        let mut bytes = 0;
        while self.cursor != 0 {
            let h = self.raw_skip_section()?;
            if h.entry_type == kind {
                bytes += h.used as u64;
            }
        }
        Ok(bytes)
    }
}
impl UnifiedLogRead for MmapUnifiedLoggerRead {
    fn raw_read_section(&mut self) -> CuResult<(SectionHeader, Vec<u8>)> {
        if self.cursor == 0 {
            return Ok((self.raw_skip_section()?, Vec::new()));
        }
        let h = self.section_header(self.cursor)?;
        let bytes = self
            .storage
            .copy_payload(self.cursor + u64::from(h.block_size), h.used as usize)?;
        self.advance(&h)?;
        Ok((h, bytes))
    }
    fn read_next_section_type(&mut self, kind: UnifiedLogType) -> CuResult<Option<Vec<u8>>> {
        self.read_matching_section(kind, None)
    }
}
impl MmapUnifiedLoggerRead {
    fn read_matching_section(
        &mut self,
        kind: UnifiedLogType,
        run_id: Option<u64>,
    ) -> CuResult<Option<Vec<u8>>> {
        while self.cursor != 0 {
            let h = self.section_header(self.cursor)?;
            if h.entry_type == kind && run_id.is_none_or(|id| id == h.context.run_id) {
                return self.raw_read_section().map(|(_, bytes)| Some(bytes));
            }
            self.advance(&h)?;
        }
        Ok(None)
    }
}
pub struct UnifiedLoggerIOReader {
    run_id: Option<u64>,
    logger: MmapUnifiedLoggerRead,
    log_type: UnifiedLogType,
    buffer: Vec<u8>,
    buffer_pos: usize,
}
impl UnifiedLoggerIOReader {
    /// Stream only sections belonging to this recorded construction.
    pub fn for_run(logger: MmapUnifiedLoggerRead, log_type: UnifiedLogType, run_id: u64) -> Self {
        Self {
            run_id: Some(run_id),
            ..Self::new(logger, log_type)
        }
    }

    pub fn new(logger: MmapUnifiedLoggerRead, log_type: UnifiedLogType) -> Self {
        Self {
            logger,
            log_type,
            run_id: None,
            buffer: Vec::new(),
            buffer_pos: 0,
        }
    }
}
impl Read for UnifiedLoggerIOReader {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        if bytes.is_empty() {
            return Ok(0);
        }
        while self.buffer_pos == self.buffer.len() {
            match self
                .logger
                .read_matching_section(self.log_type, self.run_id)
                .map_err(io::Error::other)?
            {
                Some(buffer) => {
                    self.buffer = buffer;
                    self.buffer_pos = 0;
                }
                None => return Ok(0),
            }
        }
        let count = bytes.len().min(self.buffer.len() - self.buffer_pos);
        bytes[..count].copy_from_slice(&self.buffer[self.buffer_pos..self.buffer_pos + count]);
        self.buffer_pos += count;
        Ok(count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(any(target_os = "linux", windows))]
    #[test]
    fn bulk_write_across_slabs_is_visible_to_mapped_reads_and_small_updates() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("log.copper");
        let slab = 2 * BULK_WRITE_BYTES;
        let mut storage = MmapStorage::create(&path, slab).unwrap();
        storage.grow(2 * slab as u64).unwrap();
        let payload: Vec<u8> = (0..slab).map(|i| (i % 251) as u8).collect();
        let offset = BULK_WRITE_BYTES - 32;
        let mut region = storage.region(offset as u64, slab as u64 + 2).unwrap();
        region.write(1, &payload).unwrap();
        // The first chunk took the positional path; it must be visible through the view.
        let mut bulk = vec![0; BULK_WRITE_BYTES + 31];
        region.read(1, &mut bulk).unwrap();
        assert_eq!(bulk, payload[..bulk.len()]);
        region.write(1 + BULK_WRITE_BYTES as u64, &[0xFF]).unwrap();
        let mut expected = vec![0];
        expected.extend_from_slice(&payload);
        expected.push(0);
        expected[1 + BULK_WRITE_BYTES] = 0xFF;
        let mut actual = vec![0; expected.len()];
        region.read(0, &mut actual).unwrap();
        assert_eq!(actual, expected);
        region.flush().unwrap();
        drop(region);
        drop(storage);
        // Reopen through the read-only path used by `UnifiedLoggerRead`.
        let storage = MmapStorage::open(&path, None).unwrap();
        let mut actual = vec![0; expected.len()];
        storage
            .region(offset as u64, slab as u64 + 2)
            .unwrap()
            .read(0, &mut actual)
            .unwrap();
        assert_eq!(actual, expected);
    }

    #[test]
    fn section_flush_is_limited_to_its_own_bytes() {
        let dir = tempfile::tempdir().unwrap();
        let mut storage = MmapStorage::create(&dir.path().join("log.copper"), 4096).unwrap();
        storage.grow(3 * 4096).unwrap();
        let mut region = storage.region(4000, 4200).unwrap();
        region.write(0, &[0xAB; 4200]).unwrap();
        region.flush().unwrap();
        assert_eq!(region.flushed, [(4000, 96), (0, 4096), (0, 8)]);
    }
}
