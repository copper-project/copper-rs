//! Exercise the task through graph slots and Copper keyframes.
use super::*;
use bincode::config::standard;
use bincode::de::{DecoderImpl, read::SliceReader};
use engine::protocol::{Message, MessageType};

type Node = Raft<u32, 16>;
type Output = <Node as CuTask>::Output<'static>;

fn node(id: u32) -> (CuContext, Node) {
    let ctx = CuContext::builder(RobotClock::new())
        .instance_id(id)
        .build();
    let mut cfg = ComponentConfig::default();
    cfg.set("voters", 3u32);
    cfg.set("heartbeat_ticks", 2u32);
    cfg.set("election_ticks", 6u32);
    let mut task = Node::new(Some(&cfg), ()).unwrap();
    task.start(&ctx).unwrap();
    (ctx, task)
}

fn checkpoint(task: &Node) -> Vec<u8> {
    bincode::encode_to_vec(BincodeAdapter(task), standard()).unwrap()
}

fn restore(id: u32, bytes: &[u8]) -> Node {
    let (_, mut task) = node(id);
    task.thaw(&mut DecoderImpl::new(
        SliceReader::new(bytes),
        standard(),
        (),
    ))
    .unwrap();
    task
}

#[test]
fn replicas_resume_elections_replication_and_heartbeats_from_keyframes() {
    for survivor in [0, 1] {
        reconfigure_and_replay(survivor);
    }
}

fn reconfigure_and_replay(survivor: u32) {
    let mut nodes = [0, 1, 2].map(node);
    let mut inboxes: [CuMsg<RaftInbox<16>>; 3] = Default::default();
    let mut applied: [Vec<u32>; 3] = Default::default();
    let mut sent = false;
    let mut status = [Leadership::default(); 3];
    let mut traffic = Vec::new();
    for tick in 0..50 {
        let mut next: [CuMsg<RaftInbox<16>>; 3] = Default::default();
        for (i, (ctx, task)) in nodes.iter_mut().enumerate() {
            let mut restored = restore(i as u32, &checkpoint(task));
            let proposal = CuMsg::new(match (tick, i) {
                (16, 0) => Some(Proposal::Append {
                    term: 1,
                    decision: 42,
                }),
                (22, 0) => Some(Proposal::Append {
                    term: 0,
                    decision: 99,
                }),
                (26, 0) => {
                    let mut voters = CuInstanceSet::default();
                    voters.set(survivor, true);
                    Some(Proposal::SetVoters { term: 1, voters })
                }
                _ => None,
            });
            let input = (&inboxes[i], &proposal);
            let mut output = Output::default();
            let mut replay = Output::default();
            task.process(ctx, &input, &mut output).unwrap();
            restored.process(ctx, &input, &mut replay).unwrap();
            assert_eq!(
                bincode::encode_to_vec(&output, standard()).unwrap(),
                bincode::encode_to_vec(&replay, standard()).unwrap(),
                "output {i} at tick {tick}"
            );
            assert_eq!(
                checkpoint(task),
                checkpoint(&restored),
                "state {i} at tick {tick}"
            );
            status[i] = *output.2.payload().unwrap();
            if let Some(batch) = output.0.payload() {
                for item in &batch.0 {
                    traffic.push(item.payload.kind);
                    for recipient in item.to.members(inboxes.len() as u32) {
                        let mut msg = CuMsg::new(Some(item.payload.clone()));
                        msg.metadata.set_origin(CuMsgOrigin {
                            subsystem_code: ctx.subsystem_code(),
                            instance_id: i as u32,
                            cl_id: tick,
                        });
                        next[recipient as usize]
                            .payload_mut()
                            .get_or_insert_default()
                            .0
                            .push(msg);
                    }
                }
            }
            if proposal.payload().is_some() {
                assert!(output.1.payload().is_none());
                sent = true;
            }
            if let Some(entries) = output.1.payload() {
                assert!(sent);
                for entry in &entries.0 {
                    applied[i].push(entry.decision);
                }
            }
        }
        inboxes = next;
    }
    let leader = status[survivor as usize];
    assert!(leader.ready);
    assert_eq!(status[0].ready, survivor == 0);
    assert_eq!(leader.voters.members().collect::<Vec<_>>(), vec![survivor]);
    assert!(traffic.contains(&RaftMessageKind::VoteResponse));
    assert!(traffic.contains(&RaftMessageKind::Heartbeat));
    assert_eq!(applied, [vec![42], vec![42], vec![42]]);
}

#[test]
fn isolated_replica_never_commits_and_mismatched_origins_are_ignored() {
    let (ctx, mut task) = node(0);
    let mut output = Output::default();
    for _ in 0..6 {
        task.process(&ctx, &(&CuMsg::default(), &CuMsg::default()), &mut output)
            .unwrap();
    }
    let request = output
        .0
        .payload()
        .unwrap()
        .0
        .iter()
        .find(|item| item.to == CuRecipients::One(1))
        .unwrap();
    let (peer_ctx, mut peer) = node(1);
    let mut sample = CuMsg::new(Some(request.payload.clone()));
    sample.metadata.set_origin(CuMsgOrigin {
        subsystem_code: ctx.subsystem_code(),
        instance_id: 2,
        cl_id: 42,
    });
    let mut incoming = RaftInbox::<16>::default();
    incoming.0.push(sample);
    peer.process(
        &peer_ctx,
        &(&CuMsg::new(Some(incoming)), &CuMsg::default()),
        &mut output,
    )
    .unwrap();
    assert!(output.0.payload().is_none());
    for _ in 0..30 {
        task.process(
            &ctx,
            &(
                &CuMsg::default(),
                &CuMsg::new(Some(Proposal::Append {
                    term: 1,
                    decision: 15,
                })),
            ),
            &mut output,
        )
        .unwrap();
        assert!(output.1.payload().is_none());
        assert!(!output.2.payload().unwrap().ready);
    }
}

#[test]
fn inventory_and_timeouts_are_checked_before_start() {
    let mut cfg = ComponentConfig::default();
    cfg.set("voters", 17u32);
    assert!(Node::new(Some(&cfg), ()).is_err());
    cfg.set("voters", 3u32);
    cfg.set("election_ticks", 8u32);
    assert!(Node::new(Some(&cfg), ()).is_err());
}

#[test]
fn zero_byte_decisions_are_distinct_from_election_barriers() {
    let ctx = CuContext::builder(RobotClock::new()).build();
    let mut cfg = ComponentConfig::default();
    cfg.set("voters", 1u32);
    let mut node = Raft::<(), 1>::new(Some(&cfg), ()).unwrap();
    node.start(&ctx).unwrap();
    let mut output = Default::default();
    for _ in 0..32 {
        node.process(&ctx, &(&CuMsg::default(), &CuMsg::default()), &mut output)
            .unwrap();
        assert!(output.1.payload().is_none());
    }
    let leader = output.2.payload().unwrap();
    assert!(leader.ready);
    let request = CuMsg::new(Some(Proposal::Append {
        term: leader.term,
        decision: (),
    }));
    node.process(&ctx, &(&CuMsg::default(), &request), &mut output)
        .unwrap();
    assert_eq!(output.1.payload().unwrap().0.len(), 1);
    node.process(&ctx, &(&CuMsg::default(), &CuMsg::default()), &mut output)
        .unwrap();
    assert!(output.1.payload().is_none());
}

#[test]
fn catch_up_spans_bounded_batches_without_losing_decisions() {
    let (ctx, mut follower) = node(1);
    let mut append = Message {
        from: 1,
        to: 2,
        term: 1,
        commit: 12,
        ..Default::default()
    };
    append.msg_type = MessageType::MsgAppend;
    for index in 1..=append.commit {
        append.entries.push(engine::protocol::Entry {
            term: 1,
            index,
            data: bincode::encode_to_vec(Some(index as u32), standard())
                .unwrap()
                .into(),
            ..Default::default()
        });
    }
    let mut msg = CuMsg::new(Some(RaftMessage::try_from(append).unwrap()));
    msg.metadata.set_origin(CuMsgOrigin {
        subsystem_code: ctx.subsystem_code(),
        instance_id: 0,
        cl_id: 13,
    });
    let mut batch = RaftInbox::<16>::default();
    batch.0.push(msg);
    let mut inbox = CuMsg::new(Some(batch));
    let mut applied = Vec::new();
    let mut output = Output::default();
    for _ in 0..6 {
        follower
            .process(&ctx, &(&inbox, &CuMsg::default()), &mut output)
            .unwrap();
        inbox.clear_payload();
        if let Some(entries) = output.1.payload() {
            for entry in &entries.0 {
                applied.push((entry.index, entry.decision));
            }
        }
        follower = restore(1, &checkpoint(&follower));
    }
    assert_eq!(applied, (1..=12).map(|i| (i, i as u32)).collect::<Vec<_>>());
}

#[test]
fn sparse_voters_campaign_by_rank_even_after_thaw() {
    // The engine reserves zero. Its IDs 192, 196, 200 correspond to Copper
    // instances 191, 195, 199. The middle voter is outgoing-only while joint.
    for (id, deadline) in [(191, 32), (195, 34), (199, 36)] {
        check_campaign(id, deadline, vec![200, 192, 196], vec![]);
        check_campaign(id, deadline, vec![200, 192], vec![192, 196, 200]);
    }
}

fn check_campaign(id: u32, deadline: usize, voters: Vec<u64>, voters_outgoing: Vec<u64>) {
    let ctx = CuContext::builder(RobotClock::new())
        .instance_id(id)
        .build();
    let mut cfg = ComponentConfig::default();
    cfg.set("voters", 200u32);
    let mut task = Raft::<u32, 200>::new(Some(&cfg), ()).unwrap();
    task.configure_instance(id);
    let store = MemStorage::new_with_conf_state(ConfState {
        voters,
        voters_outgoing,
        ..Default::default()
    });
    task.replica = Some(Replica::new(&task.config, store).unwrap());
    let mut out = Default::default();
    for _ in 1..deadline {
        task.process(&ctx, &(&CuMsg::default(), &CuMsg::default()), &mut out)
            .unwrap();
        assert!(out.0.payload().is_none());
    }
    let bytes = bincode::encode_to_vec(BincodeAdapter(&task), standard()).unwrap();
    task.thaw(&mut DecoderImpl::new(
        SliceReader::new(&bytes),
        standard(),
        (),
    ))
    .unwrap();
    task.process(&ctx, &(&CuMsg::default(), &CuMsg::default()), &mut out)
        .unwrap();
    assert_eq!(out.2.payload().unwrap().role, Role::PreCandidate);
    assert_eq!(out.0.payload().unwrap().0.len(), 2);
}
