#![cfg(feature = "mmap")]
use bincode::{config::standard, decode_from_slice, encode_into_slice};
use cu29_traits::{UnifiedLogType, WriteStream};
use cu29_unifiedlog::*;
use std::sync::{Arc, Mutex};
use tempfile::TempDir;

fn test_dir() -> TempDir {
    let path =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/unifiedlog-tests");
    std::fs::create_dir_all(&path).unwrap();
    TempDir::new_in(path).unwrap()
}
fn metadata() -> ApplicationMetadata {
    ApplicationMetadata {
        app_type: "Robot".into(),
        app_name: "test".into(),
        app_version: "1".into(),
        git_commit: None,
        git_dirty: None,
        subsystem_id: Some("robot".into()),
        subsystem_code: 7,
        effective_config_ron: "(tasks:[])".into(),
        missions: vec!["alpha".into(), "beta".into()],
    }
}
fn writer(
    path: &std::path::Path,
    slab: usize,
    capacity: usize,
    append: bool,
    policy: CapacityPolicy,
) -> UnifiedLoggerWrite {
    match UnifiedLoggerBuilder::new()
        .file_base_name(path)
        .preallocated_size(slab)
        .capacity(capacity as u64, policy)
        .write(true)
        .create(true)
        .append(append)
        .build()
        .unwrap()
    {
        UnifiedLogger::Write(logger) => logger,
        _ => unreachable!(),
    }
}
fn values(path: &std::path::Path) -> Vec<(SectionContext, u32)> {
    let mut reader = UnifiedLoggerRead::new(path).unwrap();
    let mut values = Vec::new();
    loop {
        let (header, data) = reader.raw_read_section().unwrap();
        if header.entry_type == UnifiedLogType::LastEntry {
            break;
        }
        if header.entry_type == UnifiedLogType::CopperList {
            let mut data = data.as_slice();
            while !data.is_empty() {
                let (value, used) = decode_from_slice::<u32, _>(data, standard()).unwrap();
                values.push((header.context, value));
                data = &data[used..];
            }
        }
    }
    values
}
#[test]
fn section_views_match_owned_reads_and_only_borrow_stable_contiguous_payloads() {
    use std::borrow::Cow;
    let dir = test_dir();
    for slab in [2048, 16384] {
        let path = dir.path().join(format!("view-{slab}.copper"));
        let mut logger = writer(&path, slab, 16384, false, CapacityPolicy::Grow);
        logger.seal_metadata::<()>(&metadata(), None).unwrap();
        let mut section = logger
            .add_section(UnifiedLogType::CopperList, 4096)
            .unwrap();
        section.append([42u8; 3000]).unwrap();
        logger.try_flush_section(&mut section).unwrap();
        let mut live = UnifiedLoggerRead::new(&path).unwrap();
        assert!(matches!(live.read_section_view().unwrap().1, Cow::Owned(_)));
        drop(live);
        drop(logger);

        let mut reader = UnifiedLoggerRead::new(&path).unwrap();
        let mut owned = UnifiedLoggerRead::new(&path).unwrap();
        let mut found = false;
        loop {
            let pos = reader.position();
            let (expected, bytes) = owned.raw_read_section().unwrap();
            let (header, view) = reader.read_section_view().unwrap();
            assert_eq!(header.entry_type, expected.entry_type);
            assert_eq!(&*view, bytes);
            if header.entry_type == UnifiedLogType::LastEntry {
                assert!(view.is_empty());
                break;
            }
            if header.entry_type == UnifiedLogType::CopperList {
                assert_eq!(matches!(view, Cow::Borrowed(_)), slab == 16384);
                reader.seek(pos).unwrap();
                assert_eq!(&*reader.read_section_view().unwrap().1, bytes);
                found = true;
            }
            assert_eq!(reader.position(), owned.position());
        }
        assert!(found);
    }
}

#[test]
fn sections_cross_backing_files_with_direct_native_encoding() {
    let dir = test_dir();
    let path = dir.path().join("cross.copper");
    let mut logger = writer(&path, 2048, 16384, false, CapacityPolicy::Grow);
    logger
        .seal_metadata(&metadata(), Some(&[9u8; 1800]))
        .unwrap();
    let context = logger.construction_context(3, 1).unwrap();
    let logger = Arc::new(Mutex::new(logger));
    let mut stream =
        LogStream::with_context(UnifiedLogType::CopperList, logger.clone(), 4096, context).unwrap();
    for value in 0..1300u32 {
        stream.log(&value).unwrap();
    }
    drop(stream);
    drop(logger);
    assert_eq!(
        values(&path),
        (0..1300).map(|value| (context, value)).collect::<Vec<_>>()
    );
    let mut reader = UnifiedLoggerRead::new(&path).unwrap();
    assert_eq!(
        reader.application_metadata().unwrap().unwrap().missions,
        ["alpha", "beta"]
    );
    assert!(
        reader
            .read_next_section_type(UnifiedLogType::ValueDecodeCatalog)
            .unwrap()
            .is_some()
    );
}
#[test]
fn repeated_wrap_rebinds_sparse_streams_and_preserves_metadata() {
    let dir = test_dir();
    let path = dir.path().join("ring.copper");
    let mut logger = writer(&path, 2048, 16384, false, CapacityPolicy::OverwriteOldest);
    logger
        .seal_metadata(&metadata(), Some(&[1u8; 100]))
        .unwrap();
    let context = logger.construction_context(5, 0).unwrap();
    let logger = Arc::new(Mutex::new(logger));
    let mut sparse = LogStream::with_context(
        UnifiedLogType::StructuredLogLine,
        logger.clone(),
        2048,
        context,
    )
    .unwrap();
    sparse.log(&100u32).unwrap();
    for value in 0..80u32 {
        let mut stream =
            LogStream::with_context(UnifiedLogType::CopperList, logger.clone(), 2048, context)
                .unwrap();
        stream.log(&value).unwrap();
        if value.is_multiple_of(13) {
            sparse.log(&value).unwrap();
        }
    }
    sparse.log(&999u32).unwrap();
    drop(sparse);
    let reserved = logger.lock().unwrap().status().total_used_space;
    drop(logger);
    let retained = values(&path);
    assert!(retained.len() < 80 && !retained.is_empty());
    assert_eq!(retained.last().unwrap().1, 79);
    assert!(retained.windows(2).all(|pair| pair[0].1 < pair[1].1));
    assert!(retained.iter().all(|(ctx, _)| *ctx == context));
    let mut reader = UnifiedLoggerRead::new(&path).unwrap();
    let saved = reader.application_metadata().unwrap().unwrap();
    assert_eq!(saved.effective_config_ron, metadata().effective_config_ron);
    let bytes = reader
        .read_next_section_type(UnifiedLogType::ValueDecodeCatalog)
        .unwrap()
        .unwrap();
    assert_eq!(
        decode_from_slice::<[u8; 100], _>(&bytes, standard())
            .unwrap()
            .0,
        [1; 100]
    );
    let mut reader = UnifiedLoggerRead::new(&path).unwrap();
    let mut allocated = reader.raw_main_header().page_size as usize;
    loop {
        let section = reader.raw_skip_section().unwrap();
        if section.entry_type == UnifiedLogType::LastEntry {
            break;
        }
        allocated += section.allocated as usize;
    }
    assert_eq!(reserved, allocated);
    assert!(reserved <= 16384);
    let reopened = writer(&path, 2048, 16384, true, CapacityPolicy::OverwriteOldest);
    assert_eq!(reopened.status().total_used_space, reserved);
}
#[test]
fn matching_append_changes_policy_and_allocates_new_run_ids() {
    let dir = test_dir();
    let path = dir.path().join("append.copper");
    let mut contexts = Vec::new();
    for (append, policy) in [
        (false, CapacityPolicy::OverwriteOldest),
        (true, CapacityPolicy::Grow),
        (true, CapacityPolicy::OverwriteOldest),
    ] {
        let mut logger = writer(&path, 2048, 16384, append, policy);
        logger
            .seal_metadata(&metadata(), Some(&[1u8; 100]))
            .unwrap();
        let context = logger.construction_context(5, 1).unwrap();
        contexts.push(context);
        let mut handle = logger
            .add_section_with_context(UnifiedLogType::CopperList, 2048, context)
            .unwrap();
        handle.append(42u32).unwrap();
        logger.flush_section(&mut handle);
    }
    assert_eq!(
        contexts.iter().map(|ctx| ctx.run_id).collect::<Vec<_>>(),
        [1, 2, 3]
    );
    assert_eq!(values(&path).len(), 3);
}

#[test]
fn grow_after_wrap_preserves_retained_records_and_reconstructs_geometry() {
    let dir = test_dir();
    for capacity in [8192, 16384] {
        for sections in [8, 9, 15] {
            let path = dir
                .path()
                .join(format!("wrapped-{capacity}-{sections}.copper"));
            {
                let mut logger = writer(
                    &path,
                    4096,
                    capacity,
                    false,
                    CapacityPolicy::OverwriteOldest,
                );
                logger.seal_metadata::<()>(&metadata(), None).unwrap();
                let context = logger.construction_context(5, 1).unwrap();
                for value in 0..sections {
                    let mut section = logger
                        .add_section_with_context(UnifiedLogType::CopperList, 2048, context)
                        .unwrap();
                    section.append(value).unwrap();
                    logger.try_flush_section(&mut section).unwrap();
                }
            }
            let mut expected = values(&path);
            assert!(!expected.is_empty());
            assert!(
                expected.len() < sections as usize,
                "the initial log must wrap"
            );
            // Reopen twice: the first append follows a low-address tail in a
            // wrapped chain; the second reconstructs a chain that grew past it.
            let mut append_capacity = capacity;
            for value in [100u32, 101] {
                let mut logger = writer(&path, 4096, append_capacity, true, CapacityPolicy::Grow);
                logger.seal_metadata::<()>(&metadata(), None).unwrap();
                let context = logger.construction_context(5, 1).unwrap();
                let mut section = logger
                    .add_section_with_context(UnifiedLogType::CopperList, 1536, context)
                    .unwrap();
                section.append(value).unwrap();
                logger.try_flush_section(&mut section).unwrap();
                append_capacity = logger.status().total_allocated_space;
                drop(logger);
                expected.push((context, value));
                assert_eq!(values(&path), expected);
            }
        }
    }
}
#[test]
fn mismatched_append_makes_no_header_or_payload_changes() {
    let dir = test_dir();
    let path = dir.path().join("mismatch.copper");
    {
        let mut logger = writer(&path, 16384, 16384, false, CapacityPolicy::Grow);
        logger.seal_metadata(&metadata(), Some(&42u32)).unwrap();
    }
    let before = std::fs::read(&path).unwrap();
    for catalog in [None, Some(43u32)] {
        let mut logger = writer(&path, 16384, 16384, true, CapacityPolicy::Grow);
        assert!(logger.seal_metadata(&metadata(), catalog.as_ref()).is_err());
        drop(logger);
        assert_eq!(std::fs::read(&path).unwrap(), before);
    }
    let mut changed = metadata();
    changed.app_version = "different".into();
    let mut logger = writer(&path, 16384, 16384, true, CapacityPolicy::Grow);
    assert!(logger.seal_metadata(&changed, Some(&42u32)).is_err());
    drop(logger);
    assert_eq!(std::fs::read(&path).unwrap(), before);
}
#[test]
fn oversized_entry_rolls_back_committed_bytes_and_cursor() {
    let dir = test_dir();
    let path = dir.path().join("rollback.copper");
    let logger = Arc::new(Mutex::new(writer(
        &path,
        16384,
        16384,
        false,
        CapacityPolicy::Grow,
    )));
    let mut stream = LogStream::new(UnifiedLogType::CopperList, logger.clone(), 2048).unwrap();
    assert!(stream.log(&[1u8; 2048]).is_err());
    stream.log(&11u32).unwrap();
    stream.log(&12u32).unwrap();
    drop(stream);
    drop(logger);
    assert_eq!(
        values(&path)
            .iter()
            .map(|(_, value)| *value)
            .collect::<Vec<_>>(),
        [11, 12]
    );
}
#[test]
fn incomplete_log_is_inspectable_but_append_is_read_only_failure() {
    let dir = test_dir();
    let path = dir.path().join("incomplete.copper");
    let mut logger = writer(&path, 16384, 16384, false, CapacityPolicy::Grow);
    let mut section = logger
        .add_section(UnifiedLogType::CopperList, 2048)
        .unwrap();
    section.append(7u32).unwrap();
    assert_eq!(values(&path).last().unwrap().1, 7);
    let before = std::fs::read(&path).unwrap();
    assert!(
        UnifiedLoggerBuilder::new()
            .file_base_name(&path)
            .preallocated_size(16384)
            .write(true)
            .create(true)
            .append(true)
            .build()
            .is_err()
    );
    assert_eq!(std::fs::read(&path).unwrap(), before);
    logger.flush_section(&mut section);
}

#[test]
fn allocation_during_an_encode_is_rejected_without_mutation() {
    struct Paused {
        entered: std::sync::mpsc::Sender<()>,
        resume: std::sync::mpsc::Receiver<()>,
    }
    impl bincode::Encode for Paused {
        fn encode<E: bincode::enc::Encoder>(
            &self,
            encoder: &mut E,
        ) -> Result<(), bincode::error::EncodeError> {
            self.entered.send(()).unwrap();
            self.resume.recv().unwrap();
            42u32.encode(encoder)
        }
    }
    let dir = test_dir();
    let path = dir.path().join("busy.copper");
    let mut logger = writer(&path, 4096, 4096, false, CapacityPolicy::OverwriteOldest);
    logger.seal_metadata::<()>(&metadata(), None).unwrap();
    let mut handle = logger
        .add_section(UnifiedLogType::CopperList, 2048)
        .unwrap();
    let before = std::fs::read(&path).unwrap();
    let (entered, entering) = std::sync::mpsc::channel();
    let (resume, resuming) = std::sync::mpsc::channel();
    let worker = std::thread::spawn(move || {
        handle
            .append(Paused {
                entered,
                resume: resuming,
            })
            .unwrap();
        handle
    });
    entering.recv().unwrap();
    assert!(
        logger
            .add_section(UnifiedLogType::CopperList, 2048)
            .is_err()
    );
    assert_eq!(std::fs::read(&path).unwrap(), before);
    resume.send(()).unwrap();
    let mut handle = worker.join().unwrap();
    logger.try_flush_section(&mut handle).unwrap();
    drop(logger);
    assert_eq!(values(&path)[0].1, 42);
}

#[test]
fn allocation_with_free_capacity_does_not_wait_for_an_encoder() {
    struct Paused {
        entered: std::sync::mpsc::Sender<()>,
        resume: std::sync::mpsc::Receiver<()>,
        outcome: u8,
    }
    impl bincode::Encode for Paused {
        fn encode<E: bincode::enc::Encoder>(
            &self,
            encoder: &mut E,
        ) -> Result<(), bincode::error::EncodeError> {
            self.entered.send(()).unwrap();
            self.resume
                .recv_timeout(std::time::Duration::from_secs(5))
                .unwrap();
            match self.outcome {
                0 => 42u32.encode(encoder),
                1 => Err(bincode::error::EncodeError::Other(
                    "injected encode failure",
                )),
                _ => panic!("injected encode panic"),
            }
        }
    }
    let dir = test_dir();
    for policy in [
        CapacityPolicy::Grow,
        CapacityPolicy::StopWhenFull,
        CapacityPolicy::OverwriteOldest,
    ] {
        for outcome in 0..3 {
            let path = dir.path().join(format!("free-{policy:?}-{outcome}.copper"));
            let mut logger = writer(&path, 16384, 16384, false, policy);
            logger.seal_metadata::<()>(&metadata(), None).unwrap();
            let mut first = logger
                .add_section(UnifiedLogType::CopperList, 2048)
                .unwrap();
            first.append(41u32).unwrap();
            let (entered, entering) = std::sync::mpsc::channel();
            let (resume, resuming) = std::sync::mpsc::channel();
            let worker = std::thread::spawn(move || {
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    first.append(Paused {
                        entered,
                        resume: resuming,
                        outcome,
                    })
                }));
                match outcome {
                    0 => assert!(result.unwrap().is_ok()),
                    1 => assert!(result.unwrap().is_err()),
                    _ => assert!(result.is_err()),
                }
                if outcome != 0 {
                    first.append(42u32).unwrap();
                }
                first
            });
            entering
                .recv_timeout(std::time::Duration::from_secs(5))
                .unwrap();
            // The first allocation links the active tail; the next traverses it.
            // Both finish before the paused encoder is allowed to resume.
            for value in [43u32, 44] {
                let mut next = logger
                    .add_section(UnifiedLogType::CopperList, 2048)
                    .unwrap();
                next.append(value).unwrap();
                logger.try_flush_section(&mut next).unwrap();
            }
            resume.send(()).unwrap();
            let mut first = worker.join().unwrap();
            logger.try_flush_section(&mut first).unwrap();
            drop(logger);
            assert_eq!(
                values(&path)
                    .iter()
                    .map(|(_, value)| *value)
                    .collect::<Vec<_>>(),
                [41, 42, 43, 44]
            );
            // Allocator-owned links survive reopening after concurrent encoding.
            drop(writer(&path, 16384, 16384, true, policy));
        }
    }
}

#[test]
fn concurrent_stream_rollover_preserves_every_record() {
    let dir = test_dir();
    let path = dir.path().join("concurrent.copper");
    let logger = Arc::new(Mutex::new(writer(
        &path,
        16384,
        16384,
        false,
        CapacityPolicy::Grow,
    )));
    let mut first = LogStream::new(UnifiedLogType::CopperList, logger.clone(), 2048).unwrap();
    let worker = std::thread::spawn(move || {
        for value in 0..2000u32 {
            first.log(&value).unwrap();
        }
    });
    for value in 2000..2200u32 {
        let mut stream = LogStream::new(UnifiedLogType::CopperList, logger.clone(), 2048).unwrap();
        stream.log(&value).unwrap();
    }
    worker.join().unwrap();
    drop(logger);
    let mut saved = values(&path)
        .iter()
        .map(|(_, value)| *value)
        .collect::<Vec<_>>();
    saved.sort_unstable();
    assert_eq!(saved, (0..2200).collect::<Vec<_>>());
}

#[test]
fn invalid_links_are_rejected_before_append_mutates_the_log() {
    let dir = test_dir();
    for corrupt in 0..7 {
        let path = dir.path().join(format!("invalid{corrupt}.copper"));
        {
            let mut logger = writer(&path, 4096, 4096, false, CapacityPolicy::Grow);
            logger.seal_metadata::<()>(&metadata(), None).unwrap();
            let mut handle = logger
                .add_section(UnifiedLogType::CopperList, 2048)
                .unwrap();
            handle.append(42u32).unwrap();
            logger.try_flush_section(&mut handle).unwrap();
        }
        let reader = UnifiedLoggerRead::new(&path).unwrap();
        let offset = reader.raw_main_header().head_section;
        drop(reader);
        let mut bytes = std::fs::read(&path).unwrap();
        #[derive(bincode::Encode, bincode::Decode)]
        struct Descriptor {
            magic: [u8; 2],
            block_size: u16,
            entry_type: UnifiedLogType,
            allocated: u64,
            next_section: u64,
            context: SectionContext,
            position: u64,
            generation: u64,
            next_generation: u64,
        }
        #[derive(bincode::Encode, bincode::Decode)]
        struct Commit {
            position: u64,
            generation: u64,
            used: u32,
            is_open: bool,
        }
        let (mut descriptor, _) =
            decode_from_slice::<Descriptor, _>(&bytes[offset as usize..], standard()).unwrap();
        let commit_offset = offset as usize + 512;
        let (mut commit, _) =
            decode_from_slice::<Commit, _>(&bytes[commit_offset..], standard()).unwrap();
        match corrupt {
            0 => descriptor.next_section = offset,
            1 => descriptor.next_section = u64::MAX,
            2 => commit.used = u32::MAX,
            3 => commit.generation += 1,
            4 => commit.position += 512,
            5 => descriptor.position += 512,
            _ => descriptor.block_size = 512,
        }
        encode_into_slice(
            &descriptor,
            &mut bytes[offset as usize..offset as usize + 512],
            standard(),
        )
        .unwrap();
        encode_into_slice(
            &commit,
            &mut bytes[commit_offset..commit_offset + 512],
            standard(),
        )
        .unwrap();
        std::fs::write(&path, &bytes).unwrap();
        assert!(
            UnifiedLoggerBuilder::new()
                .file_base_name(&path)
                .preallocated_size(4096)
                .write(true)
                .create(true)
                .append(true)
                .build()
                .is_err()
        );
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
    }
}

#[test]
fn rollover_first_encode_releases_allocator_lock_while_holding_writing_rights() {
    struct Paused {
        entered: std::sync::mpsc::Sender<()>,
        resume: std::sync::mpsc::Receiver<()>,
    }
    impl bincode::Encode for Paused {
        fn encode<E: bincode::enc::Encoder>(
            &self,
            encoder: &mut E,
        ) -> Result<(), bincode::error::EncodeError> {
            // The old section runs out of room before reaching the pause.
            [2u8; 900].encode(encoder)?;
            self.entered.send(()).unwrap();
            self.resume
                .recv_timeout(std::time::Duration::from_secs(5))
                .unwrap();
            42u32.encode(encoder)
        }
    }
    let dir = test_dir();
    for policy in [
        CapacityPolicy::Grow,
        CapacityPolicy::StopWhenFull,
        CapacityPolicy::OverwriteOldest,
    ] {
        let path = dir.path().join(format!("rollover-lock-{policy:?}.copper"));
        let logger = Arc::new(Mutex::new(writer(&path, 8192, 8192, false, policy)));
        let mut stream = LogStream::new(UnifiedLogType::CopperList, logger.clone(), 2048).unwrap();
        stream.log(&[1u8; 900]).unwrap();
        let (entered, entering) = std::sync::mpsc::channel();
        let (resume, resuming) = std::sync::mpsc::channel();
        let worker = std::thread::spawn(move || {
            stream
                .log(&Paused {
                    entered,
                    resume: resuming,
                })
                .unwrap()
        });
        entering
            .recv_timeout(std::time::Duration::from_secs(5))
            .unwrap();
        {
            let mut allocator = logger
                .try_lock()
                .expect("first rollover encode held the allocator mutex");
            let mut next = allocator
                .add_section(UnifiedLogType::CopperList, 2048)
                .unwrap();
            next.append(43u32).unwrap();
            allocator.try_flush_section(&mut next).unwrap();
            // In overwrite mode the next wrap would reclaim the active encoder;
            // it must fail before mutating the retained range or descriptor.
            if policy == CapacityPolicy::OverwriteOldest {
                assert!(
                    allocator
                        .add_section(UnifiedLogType::CopperList, 4096)
                        .is_err()
                );
            }
        }
        resume.send(()).unwrap();
        worker.join().unwrap();
        drop(logger);
        let mut reader = UnifiedLoggerRead::new(&path).unwrap();
        let mut saved = Vec::new();
        while let Some(bytes) = reader
            .read_next_section_type(UnifiedLogType::CopperList)
            .unwrap()
        {
            saved.extend(bytes);
        }
        let mut expected = bincode::encode_to_vec([1u8; 900], standard()).unwrap();
        expected.extend(bincode::encode_to_vec(([2u8; 900], 42u32, 43u32), standard()).unwrap());
        assert_eq!(saved, expected);
    }
}

#[test]
fn reads_v2_catalog_by_section_link_with_stale_embedded_offset() {
    // Copper 1.3 stores a single 512-byte header before each payload.
    let directory = test_dir();
    let path = directory.path().join("legacy.copper");
    let mut slab = vec![0; 2560];
    let main = MainHeader {
        magic: MAIN_MAGIC,
        format_version: 2,
        page_size: 512,
        metadata_offset: 512,
        sections_begin: 2560,
        sections_end: 2560,
        head_section: 0,
        tail_section: 0,
        clean_close: true,
    };
    encode_into_slice(main, &mut slab[..512], standard()).unwrap();
    // The trailing u64 was part of the v2 body. Its stale value points at metadata.
    let len = encode_into_slice((metadata(), 512u64), &mut slab[1024..1536], standard()).unwrap();
    let mut section = SectionHeader {
        block_size: 512,
        entry_type: UnifiedLogType::ApplicationMetadata,
        allocated: 1024,
        next_section: 1536,
        used: len as u32,
        is_open: false,
        ..Default::default()
    };
    encode_into_slice(&section, &mut slab[512..1024], standard()).unwrap();
    section.entry_type = UnifiedLogType::ValueDecodeCatalog;
    section.next_section = 0;
    section.used = 3;
    encode_into_slice(section, &mut slab[1536..2048], standard()).unwrap();
    slab[2048..2051].copy_from_slice(b"cat");
    std::fs::write(directory.path().join("legacy_0.copper"), slab).unwrap();
    let mut reader = UnifiedLoggerRead::new(&path).unwrap();
    assert_eq!(reader.application_metadata().unwrap(), Some(metadata()));
    assert_eq!(
        reader
            .read_next_section_type(UnifiedLogType::ValueDecodeCatalog)
            .unwrap()
            .unwrap(),
        b"cat"
    );
}

#[test]
fn append_uses_configured_stride_and_defers_tail_extension() {
    let dir = test_dir();
    let path = dir.path().join("short.copper");
    let slab = dir.path().join("short_0.copper");
    drop(writer(
        &path,
        8192,
        2048,
        false,
        CapacityPolicy::StopWhenFull,
    ));
    std::fs::OpenOptions::new()
        .write(true)
        .open(&slab)
        .unwrap()
        .set_len(2048)
        .unwrap();
    UnifiedLoggerRead::new(&path).unwrap().end_of_log().unwrap();
    let build = || {
        UnifiedLoggerBuilder::new()
            .file_base_name(&path)
            .preallocated_size(8192)
            .write(true)
            .create(true)
            .append(true)
            .build()
            .unwrap()
    };
    drop(build());
    assert_eq!(std::fs::metadata(&slab).unwrap().len(), 2048);
    let UnifiedLogger::Write(mut logger) = build() else {
        unreachable!()
    };
    let mut section = logger
        .add_section(UnifiedLogType::CopperList, 8192)
        .unwrap();
    section.append(17u32).unwrap();
    logger.try_flush_section(&mut section).unwrap();
    assert_eq!(std::fs::metadata(&slab).unwrap().len(), 8192);
    drop(section);
    drop(logger);
    assert_eq!(values(&path)[0].1, 17);
}

#[test]
fn growing_writer_trims_to_retained_extents_and_can_append_again() {
    let dir = test_dir();
    for (section_size, expected_lengths) in [
        (1536, vec![2048]),
        (3584, vec![4096]),
        (4096, vec![4096, 512]),
    ] {
        let path = dir.path().join("trim.copper");
        let mut logger = writer(&path, 4096, 16384, false, CapacityPolicy::Grow);
        let mut section = logger
            .add_section(UnifiedLogType::CopperList, section_size)
            .unwrap();
        section.append(11u32).unwrap();
        logger.try_flush_section(&mut section).unwrap();
        drop(section);
        drop(logger);
        for (index, &length) in expected_lengths.iter().enumerate() {
            assert_eq!(
                std::fs::metadata(dir.path().join(format!("trim_{index}.copper")))
                    .unwrap()
                    .len(),
                length
            );
        }
        assert!(
            !dir.path()
                .join(format!("trim_{}.copper", expected_lengths.len()))
                .exists()
        );
        assert_eq!(values(&path)[0].1, 11);

        let mut logger = writer(&path, 4096, 16384, true, CapacityPolicy::Grow);
        let mut section = logger
            .add_section(UnifiedLogType::CopperList, 4096)
            .unwrap();
        section.append(12u32).unwrap();
        logger.try_flush_section(&mut section).unwrap();
        drop(section);
        drop(logger);
        assert_eq!(
            values(&path).iter().map(|(_, v)| *v).collect::<Vec<_>>(),
            [11, 12]
        );
    }
}

#[test]
fn growing_writer_trims_when_a_stream_drops_the_last_logger_reference() {
    // Regression for #1754: the stream's mapped section must be released before
    // its logger reference, or Windows refuses to resize the still-mapped slab.
    let dir = test_dir();
    let path = dir.path().join("stream_trim.copper");
    let logger = Arc::new(Mutex::new(writer(
        &path,
        8192,
        16384,
        false,
        CapacityPolicy::Grow,
    )));
    let mut stream = LogStream::new(UnifiedLogType::CopperList, logger.clone(), 1536).unwrap();
    stream.log(&21u32).unwrap();
    drop(logger);
    drop(stream);
    assert_eq!(std::fs::metadata(&path).unwrap().len(), 2048);
    assert_eq!(values(&path)[0].1, 21);
}

#[test]
fn empty_growing_log_keeps_its_header_and_fixed_capacity_keeps_all_slabs() {
    let dir = test_dir();
    let path = dir.path().join("empty.copper");
    for policy in [
        CapacityPolicy::StopWhenFull,
        CapacityPolicy::OverwriteOldest,
        CapacityPolicy::Grow,
    ] {
        drop(writer(&path, 4096, 8192, false, policy));
        let growing = policy == CapacityPolicy::Grow;
        assert_eq!(
            std::fs::metadata(&path).unwrap().len(),
            if growing { 512 } else { 4096 }
        );
        assert_eq!(dir.path().join("empty_1.copper").exists(), !growing);
        UnifiedLoggerRead::new(&path).unwrap().end_of_log().unwrap();
    }
}

#[test]
fn active_reader_keeps_its_mapped_bounds_when_writer_exits() {
    let dir = test_dir();
    let path = dir.path().join("live.copper");
    let logger = writer(&path, 8192, 8192, false, CapacityPolicy::Grow);
    let reader = UnifiedLoggerRead::new(&path).unwrap();
    drop(logger);
    assert_eq!(reader.raw_main_header().sections_end, 8192);
    assert_eq!(std::fs::metadata(&path).unwrap().len(), 8192);
    drop(reader);
    UnifiedLoggerRead::new(&path).unwrap().end_of_log().unwrap();
}

#[cfg(windows)]
#[test]
fn sparse_volume_allocates_only_touched_ranges_while_writer_is_live() {
    use std::os::windows::{ffi::OsStrExt, fs::MetadataExt, io::AsRawHandle};
    use std::ptr::null_mut;
    use windows_sys::Win32::Storage::FileSystem::{
        FILE_ATTRIBUTE_SPARSE_FILE, GetCompressedFileSizeW, GetVolumeInformationByHandleW,
    };
    use windows_sys::Win32::System::SystemServices::FILE_SUPPORTS_SPARSE_FILES;

    let dir = test_dir();
    let path = dir.path().join("sparse.copper");
    let size = 16 * 1024 * 1024;
    let logger = writer(&path, size, 2 * size, false, CapacityPolicy::Grow);
    let file = std::fs::File::open(&path).unwrap();
    let mut flags = 0;
    // SAFETY: Only the volume flags are requested from this live file handle.
    assert_ne!(
        unsafe {
            GetVolumeInformationByHandleW(
                file.as_raw_handle(),
                null_mut(),
                0,
                null_mut(),
                null_mut(),
                &mut flags,
                null_mut(),
                0,
            )
        },
        0
    );
    if flags & FILE_SUPPORTS_SPARSE_FILES == 0 {
        return;
    }
    for index in 0..2 {
        let slab = dir.path().join(format!("sparse_{index}.copper"));
        let metadata = std::fs::metadata(&slab).unwrap();
        assert_eq!(metadata.len(), size as u64);
        assert_ne!(metadata.file_attributes() & FILE_ATTRIBUTE_SPARSE_FILE, 0);
        let wide: Vec<_> = slab.as_os_str().encode_wide().chain(Some(0)).collect();
        // SAFETY: The path is NUL-terminated. Both the logical and allocated
        // sizes fit in the low word for this test, so the high word is optional.
        let allocated = unsafe { GetCompressedFileSizeW(wide.as_ptr(), null_mut()) };
        assert!(allocated < size as u32, "allocated {allocated} bytes");
    }
    drop(logger);
}

#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
#[test]
fn sampled_totals_reconcile_after_rollover() {
    let dir = test_dir();
    let path = dir.path().join("counts.copper");
    let mut logger = writer(&path, 8192, 8192, false, CapacityPolicy::Grow);
    logger
        .seal_metadata(&metadata(), Some(&[7u8; 100]))
        .unwrap();
    let (clock, control) = cu29_clock::RobotClock::mock();
    control.set_value(123_000_000_000);
    let mut storage = io_stats::StorageProfile::default();
    storage.sustained_write_bytes_per_second = core::num::NonZeroU64::new(8 * 1024 * 1024);
    let stats = logger.monitor_io(&clock, &storage).unwrap();
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    while stats.latest().is_none() {
        assert!(std::time::Instant::now() < deadline);
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    let context = logger.construction_context(1, 1).unwrap();
    let logger = Arc::new(Mutex::new(logger));
    let mut stream =
        LogStream::with_context(UnifiedLogType::CopperList, logger.clone(), 2048, context).unwrap();
    for i in 0..2000u32 {
        stream.log(&i).unwrap();
    }
    control.increment(cu29_clock::CuDuration::from_secs(2));
    loop {
        if let Some(s) = stats.latest() {
            let cl = s.by_type[UnifiedLogType::CopperList as usize];
            if cl.records == 2000 {
                assert_eq!(s.time, clock.now());
                assert_eq!(
                    s.sustained_write_bytes_per_second,
                    storage.sustained_write_bytes_per_second
                );
                assert_eq!(cl.bytes_per_second, cl.bytes / 2);
                assert_eq!(cl.bytes, 251 + (2000 - 251) * 3);
                assert_eq!(
                    s.by_type[UnifiedLogType::ApplicationMetadata as usize].records,
                    1
                );
                assert_eq!(
                    s.by_type[UnifiedLogType::ValueDecodeCatalog as usize].records,
                    1
                );
                break;
            }
        }
        assert!(std::time::Instant::now() < deadline);
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
}

#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
#[test]
fn admission_can_use_the_configured_rate_before_the_first_checkpoint() {
    let dir = test_dir();
    let path = dir.path().join("startup.copper");
    let logger = writer(&path, 8192, 8192, false, CapacityPolicy::Grow);
    let (clock, _control) = cu29_clock::RobotClock::mock();
    let mut storage = io_stats::StorageProfile::default();
    let monitor = logger.monitor_io(&clock, &storage).unwrap();
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    let sample = loop {
        if let Some(sample) = monitor.latest() {
            break sample;
        }
        assert!(std::time::Instant::now() < deadline);
        std::thread::sleep(std::time::Duration::from_millis(10));
    };
    if sample.page_cache.is_none() {
        return;
    }
    assert!(sample.sustained_write_bytes_per_second.is_none());
    storage.sustained_write_bytes_per_second = core::num::NonZeroU64::new(80 << 20);
    let rebound = logger.monitor_io(&clock, &storage).unwrap();
    rebound.set_shedding_lag_target_ms(200);
    assert!(rebound.estimated_drain_ms().is_some());
}
