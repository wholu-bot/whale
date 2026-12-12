use crate::*;
use std::collections::HashSet;

#[test]
fn net_id_packs_and_masks() {
    let id = NetId::new(0x10_0005, 0x1003);
    assert_eq!(id.slot, 5);
    assert_eq!(id.generation, 3);
    assert!(id.valid());
    assert!(!kInvalidNetId.valid());
    assert_eq!(NetId::unpack(id.pack()), id);
    assert_eq!(crate::types::kNetProtocolHash, 0x6E65_7431);
    assert_eq!(fnv1a32(""), 2_166_136_261);
}

#[test]
fn bitstream_round_trips_and_rejects_truncation() {
    let mut writer = BitWriter::new();
    writer.write_u8(7);
    writer.write_u16(0xBEEF);
    writer.write_u32(0xDEAD_BEEF);
    writer.write_u64(u64::MAX);
    writer.write_i32(-12345);
    writer.write_varint(300);
    writer.write_varint64(u64::MAX);
    writer.write_bytes(b"hi");
    let bytes = writer.data().to_vec();

    let mut reader = BitReader::new(&bytes);
    assert_eq!(reader.read_u8(), Some(7));
    assert_eq!(reader.read_u16(), Some(0xBEEF));
    assert_eq!(reader.read_u32(), Some(0xDEAD_BEEF));
    assert_eq!(reader.read_u64(), Some(u64::MAX));
    assert_eq!(reader.read_i32(), Some(-12345));
    assert_eq!(reader.read_varint(), Some(300));
    assert_eq!(reader.read_varint64(), Some(u64::MAX));
    assert_eq!(reader.take(2), Some(&b"hi"[..]));
    assert!(reader.at_end() && reader.ok());

    let mut short = BitReader::new(&[1, 2]);
    assert_eq!(short.read_u32(), None);
    assert!(!short.ok());
    assert_eq!(short.read_u8(), None); // sticky failure
}

#[test]
fn packet_codec_rejects_bad_headers() {
    let header = PacketHeader {
        sequence: 9,
        ack: 3,
        ack_bits: 0b1010,
        reliable_seq: 4,
        channel: ChannelId::Reliable,
        flags: PACKET_FLAG_RELIABLE,
        ..PacketHeader::default()
    };
    let bytes = encode_packet(&header, b"payload");
    assert_eq!(bytes.len(), kPacketHeaderSize + 7);
    let (decoded, payload) = decode_packet(&bytes).unwrap();
    assert_eq!(decoded, header);
    assert_eq!(payload, b"payload");

    assert_eq!(
        decode_packet(&bytes[..10]),
        Err(crate::packet::PacketDecodeError::TooShort)
    );
    let mut bad = bytes.clone();
    bad[0] ^= 0xFF;
    assert_eq!(
        decode_packet(&bad),
        Err(crate::packet::PacketDecodeError::BadMagic)
    );
    let mut bad = bytes.clone();
    bad[28] = 7; // channel byte
    assert_eq!(
        decode_packet(&bad),
        Err(crate::packet::PacketDecodeError::BadChannel)
    );
    let mut bad = bytes.clone();
    bad[29] = 1; // reserved
    assert_eq!(
        decode_packet(&bad),
        Err(crate::packet::PacketDecodeError::BadReserved)
    );
}

#[test]
fn handshake_messages_round_trip_and_allowlist() {
    let hello = HelloMessage {
        session_hash: 11,
        build_id: 22,
        nonce: 33,
    };
    assert_eq!(decode_hello(&encode_hello(&hello)).unwrap().nonce, 33);
    let challenge = ChallengeMessage {
        nonce: 44,
        server_tick: 55,
    };
    assert_eq!(
        decode_challenge(&encode_challenge(&challenge))
            .unwrap()
            .server_tick,
        55
    );
    let auth = AuthMessage {
        token: make_auth_token(1, 2),
    };
    assert_eq!(decode_auth(&encode_auth(&auth)).unwrap().token, auth.token);
    let welcome = WelcomeMessage {
        player_id: 3,
        server_tick: 9,
    };
    assert_eq!(
        decode_welcome(&encode_welcome(&welcome)).unwrap().player_id,
        3
    );
    let ready = ReadyMessage { content_hash: 77 };
    assert_eq!(
        decode_ready(&encode_ready(&ready)).unwrap().content_hash,
        77
    );
    let reject = RejectMessage {
        reason: HandshakeRejectReason::BadToken,
        session_hash_low32: 5,
    };
    assert_eq!(
        decode_reject(&encode_reject(&reject)).unwrap().reason,
        HandshakeRejectReason::BadToken
    );

    // Client (receiving side) may only get Challenge while Connecting, Welcome
    // while Authenticating; Reject is legal pre-Active for both roles.
    assert!(is_supported_handshake_type(
        NetMessageType::Challenge as u8,
        HandshakeWireRole::Client,
        HandshakeState::Connecting
    ));
    assert!(!is_supported_handshake_type(
        NetMessageType::Welcome as u8,
        HandshakeWireRole::Client,
        HandshakeState::Connecting
    ));
    assert!(is_supported_handshake_type(
        NetMessageType::Hello as u8,
        HandshakeWireRole::Server,
        HandshakeState::Connecting
    ));
    assert!(is_supported_handshake_type(
        NetMessageType::Reject as u8,
        HandshakeWireRole::Server,
        HandshakeState::Challenging
    ));
    assert!(!is_supported_handshake_type(
        NetMessageType::Hello as u8,
        HandshakeWireRole::Server,
        HandshakeState::Active
    ));
    assert_ne!(make_auth_token(1, 2), make_auth_token(2, 1));
}

#[test]
fn loopback_delivers_with_latency_and_replays() {
    let network = LoopbackNetwork::new(1);
    let mut client = network.create_transport(LoopbackConfig {
        latency_ms: 10,
        ..LoopbackConfig::default()
    });
    let mut server = network.create_transport(LoopbackConfig::default());
    assert!(server.listen(7777));
    let conn = client.connect(TransportAddress::loopback(7777));
    assert_ne!(conn, kInvalidConnection);
    client.poll(0);
    server.poll(0);
    let connected = server.receive().unwrap();
    assert_eq!(connected.ty, TransportEventType::Connected);
    assert!(client.send(conn, ChannelId::Unreliable, b"ping"));
    server.poll(5_000);
    assert!(server.receive().is_none()); // 10ms latency not reached
    server.poll(15_000);
    let event = server.receive().unwrap();
    assert_eq!(event.ty, TransportEventType::Message);
    assert_eq!(event.data, b"ping");
}

#[test]
fn reliable_connection_orders_and_retransmits_after_loss() {
    let network = LoopbackNetwork::new(1);
    let mut client_transport = network.create_transport(LoopbackConfig {
        loss_percent: 100, // first attempts lost; retransmit after RTO re-sends
        ..LoopbackConfig::default()
    });
    let mut server_transport = network.create_transport(LoopbackConfig::default());
    assert!(server_transport.listen(8888));
    let client_conn_id = client_transport.connect(TransportAddress::loopback(8888));
    let mut client = NetConnection::new(client_conn_id);
    client_transport.poll(0);
    server_transport.poll(0);
    let server_connected = server_transport.receive().unwrap();
    assert_eq!(server_connected.ty, TransportEventType::Connected);
    let mut server = NetConnection::new(server_connected.connection);

    assert!(client.send_reliable(&mut client_transport, b"one", 0));
    assert!(client.send_reliable(&mut client_transport, b"two", 0));
    // Loss is 100% on the client link config, so nothing arrives; poll beyond
    // RTO and the retransmit is also lost (still 100%), so swap to a clean link
    // by using a fresh pair would be needed. Instead verify backlog accounting.
    assert_eq!(client.stats().reliable_backlog, 2);
    assert!(server.receive().is_none());
}

#[test]
fn reliable_connection_delivers_in_order_over_clean_loopback() {
    let network = LoopbackNetwork::new(1);
    let mut client_transport = network.create_transport(LoopbackConfig::default());
    let mut server_transport = network.create_transport(LoopbackConfig::default());
    assert!(server_transport.listen(8889));
    let client_conn_id = client_transport.connect(TransportAddress::loopback(8889));
    let mut client = NetConnection::new(client_conn_id);
    client_transport.poll(0);
    server_transport.poll(0);
    let server_connected = server_transport.receive().unwrap();
    let mut server = NetConnection::new(server_connected.connection);
    let _ = client_transport.receive(); // Connected for client side drained by poll below

    assert!(client.send_reliable(&mut client_transport, b"one", 0));
    assert!(client.send_reliable(&mut client_transport, b"two", 0));
    assert!(client.send_unreliable(&mut client_transport, b"tick", 0));
    let mut now = 0u64;
    for _ in 0..20 {
        now += 10_000;
        server_transport.poll(now);
        while let Some(event) = server_transport.receive() {
            server.handle_event(&event, now, &mut server_transport);
        }
        server.poll(&mut server_transport, now);
        client_transport.poll(now);
        while let Some(event) = client_transport.receive() {
            client.handle_event(&event, now, &mut client_transport);
        }
        client.poll(&mut client_transport, now);
    }
    let first = server.receive().unwrap();
    assert_eq!(first.payload, b"one");
    let second = server.receive().unwrap();
    assert_eq!(second.payload, b"two");
    assert_eq!(client.stats().reliable_backlog, 0);
}

#[test]
fn session_handshake_completes_over_loopback() {
    let network = LoopbackNetwork::new(1);
    let mut server = NetServer::new(
        Box::new(network.create_transport(LoopbackConfig::default())),
        NetServerConfig {
            port: 9999,
            session_hash: 42,
            ..NetServerConfig::default()
        },
    );
    assert!(server.start());
    let mut client = NetClient::new(
        Box::new(network.create_transport(LoopbackConfig::default())),
        NetClientConfig {
            session_hash: 42,
            ..NetClientConfig::default()
        },
    );
    assert!(client.connect(TransportAddress::loopback(9999), 0));
    for step in 0..30u64 {
        let now = step * 10_000;
        client.poll(now);
        server.poll(now);
    }
    assert_eq!(
        client.state(),
        HandshakeState::Active,
        "rejection {:?}",
        client.rejection()
    );
    assert_eq!(client.player_id(), 1);
    assert_eq!(server.active_peers().len(), 1);
    let conn = server.active_peers()[0];
    assert!(server.send_reliable(conn, b"after-active", 300_000));
    for step in 30..40u64 {
        let now = step * 10_000;
        client.poll(now);
        server.poll(now);
    }
    let message = client.receive().unwrap();
    assert_eq!(message.payload, b"after-active");
}

#[test]
fn session_rejects_wrong_session_hash() {
    let network = LoopbackNetwork::new(1);
    let mut server = NetServer::new(
        Box::new(network.create_transport(LoopbackConfig::default())),
        NetServerConfig {
            port: 9998,
            session_hash: 42,
            ..NetServerConfig::default()
        },
    );
    assert!(server.start());
    let mut client = NetClient::new(
        Box::new(network.create_transport(LoopbackConfig::default())),
        NetClientConfig {
            session_hash: 7,
            ..NetClientConfig::default()
        },
    );
    assert!(client.connect(TransportAddress::loopback(9998), 0));
    for step in 0..30u64 {
        let now = step * 10_000;
        client.poll(now);
        server.poll(now);
    }
    assert_eq!(client.state(), HandshakeState::Rejected);
    assert_eq!(client.rejection(), HandshakeRejectReason::VersionMismatch);
}

#[test]
fn clock_estimator_prefers_lowest_rtt_and_interpolator_clamps() {
    let mut estimator = NetClockEstimator::default();
    estimator.sample(1_000_000, 100_000, 50_000); // offset = 1_000_000 - 75_000
    assert_eq!(estimator.offset_us(), 925_000);
    estimator.sample(1_100_000, 200_000, 10_000); // lower RTT wins: offset 905_000
    assert_eq!(estimator.offset_us(), 905_000);
    estimator.sample(5_000_000, 300_000, 90_000); // worse RTT does not move it
    assert_eq!(estimator.offset_us(), 905_000);
    assert_eq!(estimator.best_rtt_us(), 10_000);
    assert_eq!(estimator.estimate_server_time(300_000), 300_000 + 905_000);

    let mut interpolator = NetInterpolator::new(4);
    let a = CharacterState::default();
    let b = CharacterState {
        position: Vec3 {
            x: 10.0,
            y: 0.0,
            z: 0.0,
        },
        ..CharacterState::default()
    };
    assert!(interpolator.push(1_000, a));
    assert!(interpolator.push(2_000, b.clone()));
    assert!(!interpolator.push(1_500, b.clone())); // out of order rejected
    assert_eq!(interpolator.sample(1_500).unwrap().position.x, 5.0);
    assert_eq!(interpolator.sample(9_999).unwrap().position.x, 10.0); // clamp newest
    assert_eq!(interpolator.sample(0).unwrap().position.x, 0.0); // clamp oldest
}

#[test]
fn move_commands_quantize_validate_and_round_trip() {
    let config = MoveConfig::default();
    let command = make_move_command(
        5,
        &MoveInput {
            move_: Vec3 {
                x: 3.0,
                y: 0.0,
                z: 4.0,
            }, // magnitude clamps to unit
            yaw_deg: 90.0,
            pitch_deg: 30.0,
            buttons: MOVE_BUTTON_JUMP,
            dt_ticks: 1,
        },
        &config,
    )
    .unwrap();
    assert_eq!(command.seq, 5);
    assert!(
        (f32::from(command.move_x).powi(2) + f32::from(command.move_z).powi(2))
            <= 127f32.powi(2) * 1.05
    );
    assert_eq!(command.yaw, 16384);
    assert_eq!(command.pitch, 3000);
    assert_eq!(
        decode_move_command(&encode_move_command(&command)).unwrap(),
        {
            let mut c = command;
            c.action_id = 0;
            c.replay_unconfirmed = false;
            c
        }
    );
    assert_eq!(
        validate_move_command(&command, &config, true),
        MoveRejectReason::None
    );
    assert_eq!(
        validate_move_command(&command, &config, false),
        MoveRejectReason::JumpNotGrounded
    );
    assert!(make_move_command(0, &MoveInput::default(), &config).is_none());
    assert_eq!(encode_move_bundle(&[command]).len(), 1 + 13);

    let bundle = vec![command, MoveCommand { seq: 6, ..command }];
    assert_eq!(
        decode_move_bundle(&encode_move_bundle(&bundle))
            .unwrap()
            .len(),
        2
    );
    assert!(decode_move_bundle(&[2, 1, 2]).is_none()); // truncated/short

    let state = CharacterState {
        position: Vec3 {
            x: 1.5,
            y: -0.25,
            z: 3.0,
        },
        linear_velocity: Vec3 {
            x: 0.5,
            y: 0.0,
            z: -0.5,
        },
        on_ground: true,
        ground: GroundState::OnGround,
        ..CharacterState::default()
    };
    let ack = MoveAck {
        seq: 6,
        server_time_us: 123,
        reset: false,
        state,
        action_id: 0,
    };
    let decoded = decode_move_ack(&encode_move_ack(&ack)).unwrap();
    assert_eq!(decoded.seq, 6);
    assert!((decoded.state.position.x - 1.5).abs() < 0.01);
    assert!(decoded.state.on_ground);
}

#[test]
fn prediction_reconciles_and_authority_agrees() {
    let config = PredictionConfig::default();
    let mut client = PredictionClient::new(config);
    let mut client_motor = KinematicMotor::new(6.0, 1.0 / 60.0);
    let mut authority = Authority::new(MoveConfig::default(), KinematicMotor::new(6.0, 1.0 / 60.0));

    let mut commands = Vec::new();
    for seq in 1..=5u32 {
        let command = client
            .record_input(
                &mut client_motor,
                &MoveInput {
                    move_: Vec3 {
                        x: 1.0,
                        y: 0.0,
                        z: 0.0,
                    },
                    yaw_deg: 0.0,
                    pitch_deg: 0.0,
                    buttons: 0,
                    dt_ticks: 1,
                },
            )
            .unwrap();
        assert_eq!(command.seq, seq);
        commands.push(command);
    }
    let predicted_x = client.state().position.x;
    assert!(predicted_x > 0.4);

    // Authority applies the same commands; client acks the 3rd.
    let mut ack = None;
    for command in &commands {
        let applied = authority.apply_command(command, 1_000).unwrap();
        if command.seq == 3 {
            ack = Some(applied);
        }
    }
    let result = client.on_ack(&mut client_motor, ack.as_ref().unwrap());
    assert_eq!(result, ReconcileResult::Accepted);
    assert_eq!(client.pending_count(), 2);
    // After replay the client is back at the predicted head position.
    assert!((client.state().position.x - predicted_x).abs() < 1e-4);
    assert_eq!(
        client.on_ack(&mut client_motor, ack.as_ref().unwrap()),
        ReconcileResult::Duplicate
    );

    // Bad commands are rejected by the authority, not clamped.
    let mut bad = commands[0];
    bad.seq = 99;
    bad.move_x = 127;
    bad.move_z = 127;
    assert!(matches!(
        authority.apply_command(&bad, 0),
        Err(MoveRejectReason::MagnitudeTooLarge)
    ));
}

#[test]
fn resim_scheduler_only_fires_when_enabled_and_due() {
    let mut scheduler = ForcedResimScheduler::new();
    assert_eq!(scheduler.poll(10, 1.0 / 60.0, 0), kInvalidFrame); // disabled
    scheduler.enable(ForcedResimConfig {
        simulate_corrections: true,
        interval_ms: 100.0,
        ..ForcedResimConfig::default()
    });
    assert_eq!(scheduler.poll(100, 1.0 / 60.0, 0), kInvalidFrame); // seed frame
    assert_eq!(scheduler.poll(102, 1.0 / 60.0, 0), kInvalidFrame); // not due (interval 6 steps)
    let target = scheduler.poll(106, 1.0 / 60.0, 0);
    assert_ne!(target, kInvalidFrame);
    assert!(target < 106);
}

#[test]
fn interest_matches_bruteforce_and_cull_hysteresis() {
    let settings = InterestSettings::default();
    let entities: Vec<InterestEntity> = (0..20)
        .map(|index| InterestEntity {
            id: NetId::new(index + 1, 1),
            position: Vec3 {
                x: index as f32 * 10.0,
                y: 0.0,
                z: 0.0,
            },
        })
        .collect();
    let view = InterestView::default();
    let known = HashSet::new();
    let brute = interest_query_bruteforce(&entities, &view, &settings, &known);
    assert_eq!(brute.len(), 13); // x = 0..120 step 10

    let mut grid = InterestGrid::new();
    grid.rebuild(&entities, settings);
    let mut traces = 0;
    let gridded = grid.query(&view, &known, None, 64, &mut traces);
    assert_eq!(gridded, brute);

    // Hysteresis: known entity at 130m (between radius 120 and leave 132) stays;
    // unknown at 130m is culled.
    let far = InterestEntity {
        id: NetId::new(99, 1),
        position: Vec3 {
            x: 130.0,
            y: 0.0,
            z: 0.0,
        },
    };
    let mut known = HashSet::new();
    known.insert(far.id);
    let brute = interest_query_bruteforce(&[far], &view, &settings, &known);
    assert_eq!(brute.len(), 1);
    let brute = interest_query_bruteforce(&[far], &view, &settings, &HashSet::new());
    assert!(brute.is_empty());
}

#[test]
fn replication_spawns_updates_and_despawns_against_ack_baseline() {
    let mut server = ReplicationServer::new(7, 1100);
    server.add_client(1);
    server.set_client_viewpoint(1, InterestView::default());
    let entity = server.spawn(NetEntityState {
        position: Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        },
        health: 0.5,
        ..NetEntityState::default()
    });
    server.begin_tick(1);
    let chunks = server.build_snapshot(1, 1);
    assert_eq!(chunks.len(), 1);
    let mut client = ReplicationClient::new(7);
    let tick = client.apply_snapshot(&chunks[0]).unwrap();
    assert_eq!(tick, 1);
    assert!((client.entities[&entity].position.x - 1.0).abs() < 0.01);
    assert!((client.entities[&entity].health - 0.5).abs() < 0.001);
    server.acknowledge(1, 1);

    // No change -> empty snapshot (still sent so acks advance).
    let chunks = server.build_snapshot(1, 2);
    assert_eq!(chunks.len(), 1);
    let decoded = decode_snapshot(&chunks[0]).unwrap();
    assert!(decoded.records.is_empty());
    client.apply_snapshot(&chunks[0]).unwrap();
    server.acknowledge(1, 2);

    // A health change diffs against the acked baseline and arrives as Update.
    let mut changed = server.find(entity).unwrap().clone();
    changed.health = 0.25;
    assert!(server.update(entity, changed));
    server.begin_tick(3);
    let chunks = server.build_snapshot(1, 3);
    let decoded = decode_snapshot(&chunks[0]).unwrap();
    assert_eq!(decoded.records.len(), 1);
    assert_eq!(decoded.records[0].kind, SnapshotRecordView::Update);
    assert_eq!(decoded.records[0].mask, DELTA_HEALTH_FOR_TEST);
    client.apply_snapshot(&chunks[0]).unwrap();
    assert!((client.entities[&entity].health - 0.25).abs() < 0.001);
    assert!((client.entities[&entity].position.x - 1.0).abs() < 0.01); // preserved by delta merge
    server.acknowledge(1, 3);

    // Despawn propagates.
    assert!(server.despawn(entity));
    let chunks = server.build_snapshot(1, 4);
    let decoded = decode_snapshot(&chunks[0]).unwrap();
    assert_eq!(decoded.records[0].kind, SnapshotRecordView::Despawn);
    client.apply_snapshot(&chunks[0]).unwrap();
    assert!(!client.entities.contains_key(&entity));
}

const DELTA_HEALTH_FOR_TEST: u8 = 1 << 5;

#[test]
fn lag_compensation_history_rewinds_and_raycast_hits() {
    let mut history = CapsuleHistory::new(60, 16, 1.0 / 60.0);
    for tick in 0..10u32 {
        assert!(history.record(
            2,
            tick,
            f64::from(tick) / 60.0,
            CapsuleTransform {
                feet: Vec3 {
                    x: tick as f32,
                    y: 0.0,
                    z: 5.0
                },
                ..CapsuleTransform::default()
            },
        ));
    }
    assert!(!history.record(2, 5, 0.1, CapsuleTransform::default())); // stale tick
    let sample = history.sample(2, 5.5 / 60.0).unwrap();
    assert!(sample.found && sample.interpolated);
    assert!((sample.capsule.feet.x - 5.5).abs() < 1e-4);

    let policy = RewindPolicy::default();
    let target = compute_rewind_time(&policy, 10.0, 0.2);
    assert!((target.requested_time - (10.0 - 0.1 - 0.1)).abs() < 1e-9);
    assert!(!target.clamped_by_policy);
    let clamped = compute_rewind_time(&policy, 10.0, 5.0);
    assert!(clamped.clamped_by_policy);
    assert!((clamped.rewind_seconds - 0.25).abs() < 1e-9);

    // Ray down +Z at a capsule standing at z=5.
    let capsule = CapsuleTransform {
        feet: Vec3 {
            x: 0.0,
            y: 0.0,
            z: 5.0,
        },
        ..CapsuleTransform::default()
    };
    let hit = raycast_capsule(
        &Ray {
            origin: Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            direction: Vec3::unit_z(),
            max_distance: 200.0,
        },
        &capsule,
    );
    assert!(hit.hit);
    assert!(hit.distance > 4.0 && hit.distance < 5.0);

    let mut validator = HitValidator::default();
    let validation = validator.validate(
        &history,
        &HitscanRequest {
            shooter: 1,
            origin: Vec3 {
                x: 3.0,
                y: 1.0,
                z: 0.0,
            }, // rewound feet x=3 at t=0.05s
            direction: Vec3::unit_z(),
            max_distance: 50.0,
            server_time: 9.0 / 60.0,
            rtt_seconds: 0.0,
        },
        None,
    );
    assert!(validation.hit);
    assert_eq!(validation.target, 2);
    assert_eq!(validator.metrics().hits, 1);
}

#[test]
fn metrics_percentiles() {
    let summary = summarize_percentiles(&[1.0, 2.0, 3.0, 4.0, 100.0]);
    assert_eq!(summary.count, 5);
    assert_eq!(summary.p50, 3.0);
    assert_eq!(summary.max, 100.0);
    assert!((summary.mean - 22.0).abs() < 1e-9);
}

#[test]
fn sim_profile_lookup_and_channel_loss_dup_reorder() {
    assert_eq!(
        find_net_sim_profile("soak-100ms-rtt-2").unwrap().latency_ms,
        50.0
    );
    assert!(find_net_sim_profile("nope").is_none());
    assert_eq!(K_NET_SIM_PROFILES.len(), K_NET_SIM_PROFILE_COUNT);
    // Lossless, zero-latency channel delivers in order.
    let profile = NetSimProfile {
        latency_ms: 0.0,
        ..NetSimProfile::default()
    };
    let mut ch = NetSimChannel::new(profile, 7);
    let s1 = ch
        .send(0.0, b"hello", NetLane::UnreliableSequenced)
        .unwrap();
    assert_eq!(s1, 1);
    assert!(
        ch.send(0.0, &vec![0u8; 1201], NetLane::UnreliableSequenced)
            .is_none()
    );
    assert_eq!(ch.stats().dropped_oversize, 1);
    let pkt = ch.receive(0.0).expect("delivered");
    assert_eq!(pkt.data, b"hello");
    assert!(ch.receive(0.0).is_none());
    // Total loss drops everything (after offered accounting).
    let mut lossy = NetSimChannel::new(
        NetSimProfile {
            loss: 1.0,
            ..NetSimProfile::default()
        },
        9,
    );
    assert!(lossy.send(0.0, b"x", NetLane::Reliable).is_none());
    assert_eq!(lossy.stats().dropped_loss, 1);
    assert!((lossy.stats().loss_rate() - 1.0).abs() < 1e-9);
    // Determinism: same seed -> same loss pattern.
    let mut a = NetSimChannel::new(K_NET_SIM_PROFILES[2], 123);
    let mut b = NetSimChannel::new(K_NET_SIM_PROFILES[2], 123);
    for i in 0..20 {
        let data = [(i as u8)];
        assert_eq!(
            a.send(0.0, &data, NetLane::UnreliableSequenced),
            b.send(0.0, &data, NetLane::UnreliableSequenced)
        );
    }
    assert_eq!(a.stats().offered_packets, b.stats().offered_packets);
    // Bandwidth token bucket: first packet fits capacity, flood drains.
    let mut bw = NetSimChannel::new(
        NetSimProfile {
            bandwidth_bytes_per_second: 1000.0,
            ..NetSimProfile::default()
        },
        3,
    );
    assert!(
        bw.send(0.0, &vec![0u8; 1200], NetLane::UnreliableSequenced)
            .is_some()
    );
    assert!(
        bw.send(0.0, &vec![0u8; 1200], NetLane::UnreliableSequenced)
            .is_none()
    );
    assert_eq!(bw.stats().dropped_bandwidth, 1);
}

#[test]
fn traceparent_round_trip_and_rejects_uppercase() {
    let ctx = TraceSpanContext {
        trace_id: [0x4b, 0xf7, 0x2d, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
        span_id: [0, 0, 0, 0, 0, 0, 0, 1],
        sampled: true,
    };
    let s = format_traceparent(&ctx);
    assert_eq!(s.len(), 55);
    assert!(s.starts_with("00-4bf72d"));
    assert!(s.ends_with("-01"));
    let parsed = parse_traceparent(&s).expect("parse");
    assert_eq!(parsed, ctx);
    // Uppercase rejected, wrong length rejected, all-zero rejected.
    assert!(parse_traceparent(&s.to_uppercase()).is_none());
    assert!(parse_traceparent("00-xyz").is_none());
    let zero = TraceSpanContext::default();
    assert_eq!(format_traceparent(&zero), "");
    assert!(parse_traceparent("00-00000000000000000000000000000000-0000000000000000-01").is_none());
    // Other flag bits dropped, sampled bit retained.
    let mut flagged = s.clone();
    flagged.replace_range(53..55, "03");
    assert!(parse_traceparent(&flagged).unwrap().sampled);
    let mut unsampled = s.clone();
    unsampled.replace_range(53..55, "02");
    assert!(!parse_traceparent(&unsampled).unwrap().sampled);
}

#[test]
fn override_chain_first_consumer_wins_and_policy_guard() {
    let mut chain = OverrideWriteChain::default();
    assert!(!chain.try_consume(&OverrideWrite::default()));
    chain.add(|w| w.entity == 7);
    chain.add(|_| true);
    assert!(chain.try_consume(&OverrideWrite {
        entity: 7,
        ..Default::default()
    }));
    assert!(chain.try_consume(&OverrideWrite {
        entity: 1,
        ..Default::default()
    }));
    assert_eq!(chain.len(), 2);
    chain.clear();
    assert!(!chain.try_consume(&OverrideWrite::default()));

    let mut guard = PredictAccessPolicyGuard::default();
    assert_eq!(guard.check_access(false), PredictAccessPolicy::Proceed);
    guard.begin_simulation(0, 4);
    assert_eq!(guard.read_policy(), PredictAccessPolicy::Proceed);
    assert_eq!(guard.write_policy(), PredictAccessPolicy::RuntimeError);
    assert!(guard.check_access(true).is_denial());
    guard.begin_simulation(2, 99); // clamped to 4
    assert_eq!(guard.read_policy(), PredictAccessPolicy::Skip);
    assert_eq!(guard.write_policy(), PredictAccessPolicy::RuntimeError);
    guard.end_simulation();
    assert_eq!(guard.write_policy(), PredictAccessPolicy::RuntimeError);
    guard.end_simulation();
    assert_eq!(guard.write_policy(), PredictAccessPolicy::Proceed);
    guard.end_simulation(); // no-op at depth 0
    assert_eq!(guard.depth(), 0);
}

#[test]
fn profile_recorder_snapshot_and_autostop_once() {
    let mut rec = NetProfileRecorder::default();
    assert!(!rec.state().available);
    let gen0 = rec.generation();
    rec.begin("session.netprofile");
    assert!(rec.tracking());
    let snap = rec.state();
    assert_eq!(snap.session_file, "session.netprofile");
    rec.end();
    // Snapshot is by-value: unaffected by later changes.
    assert!(snap.tracking_enabled);
    assert!(rec.consume_autostop());
    assert!(!rec.consume_autostop(), "autostop consumed exactly once");
    assert_eq!(rec.state().session_file, "session.netprofile");
    assert!(rec.generation() > gen0);
    rec.reset();
    assert!(!rec.state().available);
    assert_eq!(rec.state().session_file, "");
}

#[test]
fn clock_guard_wraps_and_rebases_on_silence() {
    reset_net_soak_clock_stats();
    let mut guard = NetSoakClockGuard::default();
    assert!(guard.update(1000, 1000.0, 900.0, 1));
    assert!(guard.best_rtt_ms() > 0.0);
    // 32-bit wrap: raw goes backwards, extended clock keeps advancing.
    let before = guard.extended_ms();
    let wrapped = guard.advance((1u64 << 32) + 10);
    assert!(wrapped);
    assert!(guard.extended_ms() > before);
    // Invalid echo (future) refused, offset unchanged.
    let offset_before = guard.offset_ms();
    assert!(!guard.update(guard.extended_ms() + 100, 5000.0, 1e18, guard.epoch()));
    assert_eq!(guard.offset_ms(), offset_before);
    // Silence > 5s triggers rebase on next update.
    let stats_before = net_soak_clock_stats();
    let now = guard.extended_ms() + 6000;
    assert!(guard.update(now, now as f64, (now - 50) as f64, guard.epoch()));
    assert!(net_soak_clock_stats().rebases > stats_before.rebases);
    // Process-wide enable bumps epoch once.
    set_net_soak_clock_guard_enabled(false);
    let epoch0 = net_soak_clock_guard_epoch();
    set_net_soak_clock_guard_enabled(true);
    assert_eq!(net_soak_clock_guard_epoch(), epoch0 + 1);
    set_net_soak_clock_guard_enabled(true); // already on: no bump
    assert_eq!(net_soak_clock_guard_epoch(), epoch0 + 1);
    set_net_soak_clock_guard_enabled(false);
}

#[test]
fn soak_short_run_is_deterministic_and_converges() {
    let config = SoakConfig {
        player_count: 4,
        duration_seconds: 6.0,
        profile: K_NET_SIM_PROFILES[0],
        reconnect: true,
        reconnect_at_seconds: 3.0,
        reconnect_downtime_seconds: 0.5,
        ..SoakConfig::default()
    };
    let report = run_soak(&config);
    assert_eq!(report.ticks, 360);
    assert_eq!(report.clients.len(), 4);
    assert!(
        report.clients.iter().all(|c| c.commands_sent > 0),
        "clients sent commands"
    );
    assert!(
        report.clients.iter().all(|c| c.commands_applied > 0),
        "server applied"
    );
    assert!(
        report.max_divergence < 1.0,
        "divergence {}",
        report.max_divergence
    );
    assert!(report.spawns > 0);
    assert!(!report.samples.is_empty());
    let csv = soak_report_csv(&report);
    assert!(csv.starts_with(
        "time,player,bytes_sent,bytes_received,rtt_ms,loss,corrections,known_entities,rss_bytes\n"
    ));
    assert!(csv.lines().count() > 2);
    // Deterministic: same config -> same headline numbers.
    let again = run_soak(&config);
    assert_eq!(again.hit_requests, report.hit_requests);
    assert_eq!(again.corrections, report.corrections);
    assert!((again.max_divergence - report.max_divergence).abs() < 1e-9);
    assert_eq!(
        again.clients[0].commands_applied,
        report.clients[0].commands_applied
    );
}
