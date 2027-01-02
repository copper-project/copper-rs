//! Disposable offline replay index. Slabs remain authoritative for payloads,
//! section positions and keyframes. Writers publish immutable files by rename.
use super::*;
use crate::copperlist::CopperList;
use crate::simulation::recorded_copperlist_timestamp;
use cu29_traits::{CuMsgOrigin, ErasedCuStampedDataSet};
use std::fs::{self, File};
use std::io::Write;
use std::path::PathBuf;
use std::time::UNIX_EPOCH;

// Magic/version, source fingerprint, payload checksum, then length-prefixed
// tables. All integers in the tables are little endian. No native pointers.
const MAGIC: &[u8; 8] = b"CUIDX\0\0\x01";

/// Prepare the recorded-timestamp index for a closed log and return its path.
/// Select a zero-based run for multi-run logs. Use the same dataset and log
/// codec configuration as the recorded application. Existing valid indexes
/// are reused. Delete the sidecar to force a refresh after a schema change.
pub fn build_replay_index<P: CopperListTuple>(
    base: &Path,
    run: Option<usize>,
) -> CuResult<PathBuf> {
    let plan = plan_log_index(base, RunSelection::Index(run))?;
    let cache = Sidecar::new::<P>(base, &plan).ok_or(CuError::from(
        "Replay indexing requires a closed, readable log",
    ))?;
    if cache.load(base, &plan).is_none() {
        let index = scan::<P>(base, plan, |_, _| {}, &mut |_| {})?;
        cache
            .save(base, &index, &[])
            .map_err(|e| CuError::new_with_cause("Cannot write replay index", e))?;
    }
    Ok(cache.path)
}

#[derive(Debug, PartialEq)]
pub(crate) struct Delivery {
    pub(crate) receiver: usize,
    pub(crate) output: usize,
    pub(crate) sample: usize,
    pub(crate) origin: Option<CuMsgOrigin>,
}

#[derive(Default)]
pub(crate) struct RecordedIndex {
    pub(crate) sections: Vec<SectionIndexEntry>,
    pub(crate) recovery: ReplayRecovery,
    pub(crate) ids: Vec<u64>,
    pub(crate) times: Vec<Option<CuTime>>,
    pub(crate) deliveries: Vec<Delivery>,
    #[cfg(feature = "clock-sync")]
    pub(crate) clocks: Option<Vec<crate::clock_sync::ClockSyncRecord>>,
}

pub(crate) fn scan<P: CopperListTuple>(
    base: &Path,
    plan: LogIndexPlan,
    mut project: impl FnMut(usize, &CopperList<P>),
    progress: &mut dyn FnMut(LogIndexProgress),
) -> CuResult<RecordedIndex> {
    let mut index = RecordedIndex::default();
    // Lifecycle corrections are log-wide. Never mix clocks across runs.
    #[cfg(feature = "clock-sync")]
    if !plan.multiple_runs {
        index.clocks = crate::clock_sync::load_clock_sync_records(base).ok();
    }
    (index.sections, index.recovery) = index_planned_log::<P, _, _>(
        base,
        |cl| {
            let receiver = index.ids.len();
            project(receiver, cl);
            index.ids.push(cl.id);
            let time = recorded_copperlist_timestamp(cl);
            index.times.push(time);
            cl.visit_batch_samples(&mut |output, sample, origin| {
                index.deliveries.push(Delivery {
                    receiver,
                    output,
                    sample,
                    origin: origin.cloned(),
                });
            });
            for (output, msg) in cl.cumsgs().into_iter().enumerate() {
                if let Some(origin) = msg.metadata().origin() {
                    index.deliveries.push(Delivery {
                        receiver,
                        output,
                        sample: 0,
                        origin: Some(origin.clone()),
                    });
                }
            }
            time
        },
        plan,
        progress,
    )?;
    Ok(index)
}

fn slabs(base: &Path) -> Option<blake3::Hash> {
    let mut hash = blake3::Hasher::new();
    for i in 0.. {
        let path = cu29_unifiedlog::memmap::slab_path(base, i).ok()?;
        let meta = match fs::metadata(path) {
            Ok(meta) => meta,
            Err(e) if i > 0 && e.kind() == io::ErrorKind::NotFound => return Some(hash.finalize()),
            Err(_) => return None,
        };
        hash.update(&meta.len().to_le_bytes());
        hash.update(
            &meta
                .modified()
                .ok()?
                .duration_since(UNIX_EPOCH)
                .ok()?
                .as_nanos()
                .to_le_bytes(),
        );
        #[cfg(unix)]
        {
            use std::os::unix::fs::MetadataExt;
            hash.update(&meta.dev().to_le_bytes());
            hash.update(&meta.ino().to_le_bytes());
            hash.update(&meta.ctime().to_le_bytes());
            hash.update(&meta.ctime_nsec().to_le_bytes());
        }
    }
    None
}

pub(crate) struct Sidecar {
    path: PathBuf,
    source: blake3::Hash,
    fingerprint: blake3::Hash,
}

impl Sidecar {
    pub(crate) fn new<P: CopperListTuple>(base: &Path, plan: &LogIndexPlan) -> Option<Self> {
        if !plan.closed {
            return None;
        }
        let mut path = base.as_os_str().to_owned();
        if plan.multiple_runs {
            path.push(format!(".run-{}", plan.run_id?));
        }
        path.push(".cuidx");
        let source = slabs(base)?;
        let mut hash = blake3::Hasher::new();
        hash.update(source.as_bytes());
        hash.update(&plan.total_bytes.to_le_bytes());
        for (pos, _, run) in &plan.layout {
            hash.update(&pos.0.to_le_bytes());
            hash.update(&run.to_le_bytes());
        }
        // Generated logreader and replay types can have different module paths.
        let specs = P::get_output_specs();
        if specs.is_empty() {
            hash.update(std::any::type_name::<P>().as_bytes());
        }
        for spec in specs {
            hash.update(spec.task_id.as_bytes()).update(&[0]);
            hash.update(spec.msg_type.as_bytes()).update(&[0]);
        }
        for offset in P::recorded_delivery_offsets() {
            hash.update(&offset.to_le_bytes());
        }
        Some(Self {
            path: path.into(),
            source,
            fingerprint: hash.finalize(),
        })
    }

    pub(crate) fn save(&self, base: &Path, index: &RecordedIndex, extra: &[u8]) -> io::Result<()> {
        let bytes = index
            .encode(extra)
            .ok_or_else(|| io::Error::other("Index exceeds format limits"))?;
        let mut file =
            tempfile::NamedTempFile::new_in(self.path.parent().unwrap_or(Path::new(".")))?;
        file.write_all(MAGIC)?;
        file.write_all(self.fingerprint.as_bytes())?;
        file.write_all(blake3::hash(&bytes).as_bytes())?;
        file.write_all(&bytes)?;
        if slabs(base) != Some(self.source) {
            return Err(io::Error::other("Log changed while indexing"));
        }
        file.persist(&self.path)?;
        Ok(())
    }

    pub(crate) fn load(
        &self,
        base: &Path,
        plan: &LogIndexPlan,
    ) -> Option<(RecordedIndex, Vec<u8>)> {
        let file = File::open(&self.path).ok()?;
        if !file.metadata().ok()?.is_file() {
            return None;
        }
        // SAFETY: sidecars are immutable. Refresh replaces the directory entry,
        // leaving existing readers mapped to their original file.
        let map = unsafe { memmap2::Mmap::map(&file) }.ok()?;
        let mut data = map
            .strip_prefix(MAGIC)?
            .strip_prefix(self.fingerprint.as_bytes())?;
        let checksum = data.split_off(..32)?;
        if blake3::hash(data).as_bytes() != checksum {
            return None;
        }
        let (mut index, extra) = RecordedIndex::decode(data, plan)?;
        let mut reader = None;
        for &(pos, kind, _) in &plan.layout {
            if kind == UnifiedLogType::FrozenTasks {
                if reader.is_none() {
                    reader = Some(build_read_logger(base).ok()?);
                }
                let (header, bytes) = read_section_at(reader.as_mut()?, pos).ok()?;
                if header.entry_type != kind {
                    return None;
                }
                read_keyframes(&bytes, &mut index.recovery).ok()?;
            }
        }
        index.recovery.keyframes.sort_by_key(|k| k.culistid);
        Some((index, extra))
    }
}

fn take<const N: usize>(data: &mut &[u8]) -> Option<[u8; N]> {
    data.split_off(..N)?.try_into().ok()
}

fn table<'a>(data: &mut &'a [u8], width: usize) -> Option<&'a [u8]> {
    let count = usize::try_from(u64::from_le_bytes(take(data)?)).ok()?;
    data.split_off(..count.checked_mul(width)?)
}

impl RecordedIndex {
    fn encode(&self, extra: &[u8]) -> Option<Vec<u8>> {
        let mut out = Vec::with_capacity(
            40 + self.sections.len() * 8
                + self.deliveries.len() * 24
                + self.ids.len() * 17
                + extra.len(),
        );
        out.extend((self.sections.len() as u64).to_le_bytes());
        for section in &self.sections {
            out.extend((section.len as u64).to_le_bytes());
        }
        out.extend((self.ids.len() as u64).to_le_bytes());
        for (&id, time) in self.ids.iter().zip(&self.times) {
            out.extend(id.to_le_bytes());
            out.push(time.is_some() as u8);
            out.extend(time.unwrap_or_default().as_nanos().to_le_bytes());
        }
        out.extend((self.deliveries.len() as u64).to_le_bytes());
        for d in &self.deliveries {
            out.extend(u32::try_from(d.receiver).ok()?.to_le_bytes());
            out.extend(u16::try_from(d.output).ok()?.to_le_bytes());
            out.extend(u16::try_from(d.sample).ok()?.to_le_bytes());
            if let Some(origin) = &d.origin {
                out.extend(1u16.to_le_bytes());
                out.extend(origin.subsystem_code.to_le_bytes());
                out.extend(origin.instance_id.to_le_bytes());
                out.extend(origin.cl_id.to_le_bytes());
            } else {
                out.extend([0; 16]);
            }
        }
        // Readers built without clock support can skip the correction table.
        #[cfg(feature = "clock-sync")]
        let clocks = bincode::encode_to_vec(&self.clocks, standard()).ok()?;
        #[cfg(not(feature = "clock-sync"))]
        let clocks = [0u8]; // bincode Option::None
        out.extend((clocks.len() as u64).to_le_bytes());
        out.extend(clocks);
        out.extend(extra);
        Some(out)
    }

    fn decode(mut data: &[u8], plan: &LogIndexPlan) -> Option<(Self, Vec<u8>)> {
        let counts = table(&mut data, 8)?;
        let entries = table(&mut data, 17)?;
        let deliveries = table(&mut data, 24)?;
        let _clocks = table(&mut data, 1)?;
        let mut index = Self::default();
        #[cfg(feature = "clock-sync")]
        {
            let (records, used) =
                bincode::decode_from_slice(_clocks, standard().with_limit::<67_108_864>()).ok()?;
            if used != _clocks.len() {
                return None;
            }
            index.clocks = records;
        }
        for row in entries.as_chunks::<17>().0 {
            let mut row = row.as_slice();
            let id = u64::from_le_bytes(take(&mut row)?);
            let [present] = take(&mut row)?;
            let ns = u64::from_le_bytes(take(&mut row)?);
            index.ids.push(id);
            index.recovery.record(id);
            index.times.push(match present {
                0 => None,
                1 => Some(CuTime::from_nanos(ns)),
                _ => return None,
            });
        }
        let mut start = 0usize;
        let mut positions = plan
            .layout
            .iter()
            .filter(|(_, kind, _)| *kind == UnifiedLogType::CopperList);
        for row in counts.as_chunks::<8>().0 {
            let len = usize::try_from(u64::from_le_bytes(*row)).ok()?;
            let end = start.checked_add(len)?;
            let times = index.times.get(start..end)?;
            if times.is_empty() {
                return None;
            }
            index.sections.push(SectionIndexEntry {
                pos: positions.next()?.0,
                start_idx: start,
                len,
                first_id: index.ids[start],
                last_id: index.ids[end - 1],
                first_ts: times.iter().flatten().next().copied(),
                last_ts: times.iter().flatten().next_back().copied(),
            });
            start = end;
        }
        if positions.next().is_some() || start != index.ids.len() {
            return None;
        }
        index.deliveries.reserve_exact(deliveries.len() / 24);
        for row in deliveries.as_chunks::<24>().0 {
            let mut row = row.as_slice();
            let receiver = u32::from_le_bytes(take(&mut row)?) as usize;
            if receiver >= start
                || index
                    .deliveries
                    .last()
                    .is_some_and(|last| last.receiver > receiver)
            {
                return None;
            }
            let output = u16::from_le_bytes(take(&mut row)?) as usize;
            let sample = u16::from_le_bytes(take(&mut row)?) as usize;
            let origin = match u16::from_le_bytes(take(&mut row)?) {
                0 => None,
                1 => Some(CuMsgOrigin {
                    subsystem_code: u16::from_le_bytes(take(&mut row)?),
                    instance_id: u32::from_le_bytes(take(&mut row)?),
                    cl_id: u64::from_le_bytes(take(&mut row)?),
                }),
                _ => return None,
            };
            index.deliveries.push(Delivery {
                receiver,
                output,
                sample,
                origin,
            });
        }
        Some((index, data.to_vec()))
    }
}
