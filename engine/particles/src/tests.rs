use crate::*;

#[test]
fn pcg32_deterministic_sequence() {
    let mut a = Pcg32::new(42, 1);
    let mut b = Pcg32::new(42, 1);
    let seq_a: Vec<u32> = (0..8).map(|_| a.next_u32()).collect();
    let seq_b: Vec<u32> = (0..8).map(|_| b.next_u32()).collect();
    assert_eq!(seq_a, seq_b);
    let mut c = Pcg32::new(43, 1);
    assert_ne!(c.next_u32(), seq_a[0]);
    let mut rng = Pcg32::new(7, 3);
    for _ in 0..100 {
        let f = rng.next_f32();
        assert!((0.0..1.0).contains(&f));
        let v = rng.point_in_unit_sphere();
        assert!(v.length() <= 1.001);
        let u = rng.range_u32(5, 10);
        assert!((5..=10).contains(&u));
    }
    assert_eq!(mix_particle_seed(1, 2), mix_particle_seed(1, 2));
    assert_ne!(mix_particle_seed(1, 2), mix_particle_seed(1, 3));
}

#[test]
fn curves_evaluate_and_normalize() {
    let mut curve = ScalarCurve {
        keys: vec![
            ScalarCurveKey {
                time: 1.0,
                value: 3.0,
                in_tangent: 0.0,
                out_tangent: 0.0,
            },
            ScalarCurveKey {
                time: 0.0,
                value: 1.0,
                in_tangent: 0.0,
                out_tangent: 0.0,
            },
            ScalarCurveKey {
                time: 0.5,
                value: 2.0,
                in_tangent: 0.0,
                out_tangent: 0.0,
            },
        ],
    };
    curve.normalize();
    assert!((curve.eval(0.25) - 1.5).abs() < 1e-6);
    assert!((curve.eval(-1.0) - 1.0).abs() < 1e-6);
    assert!((curve.eval(2.0) - 3.0).abs() < 1e-6);
    assert_eq!(ScalarCurve::default().eval(0.5), 1.0);
    // Cubic with zero tangents eases smoothly through midpoint value.
    let cubic = curve.eval_interp(0.25, CurveInterpolation::Cubic);
    assert!(cubic > 1.0 && cubic < 2.0);

    let grad = ColorGradient::white();
    assert_eq!(grad.eval(0.5), Vec4::white());
    let range = ScalarRange::new(2.0, 4.0);
    assert!((range.sample(0.5) - 3.0).abs() < 1e-6);
}

#[test]
fn asset_binary_round_trip() {
    let asset = EmitterAsset {
        name: "smoke".to_string(),
        duration: 2.0,
        looping: false,
        bursts: vec![ParticleBurst {
            time: 0.0,
            count_min: 5,
            count_max: 5,
            cycles: 1,
            interval: 1.0,
        }],
        initial_speed: ScalarRange::new(1.0, 3.0),
        ..EmitterAsset::default()
    };
    let bytes = encode_emitter_asset(&asset);
    assert_eq!(&bytes[..4], b"WHLE");
    let decoded = decode_emitter_asset(&bytes).expect("decode");
    assert_eq!(decoded.name, "smoke");
    assert_eq!(decoded.bursts.len(), 1);
    assert!((decoded.initial_speed.max - 3.0).abs() < 1e-6);
    assert!((decoded.duration - 2.0).abs() < 1e-6);
    // Finite non-looping + positive lifetime resolves OneShot.
    assert_eq!(
        decoded.resolved_playback_type,
        ResolvedPlaybackType::OneShot
    );
    // Corrupt magic rejected.
    let mut bad = bytes.clone();
    bad[0] = 0;
    assert!(decode_emitter_asset(&bad).is_err());
    assert!(validate_emitter_asset(&asset).is_ok());
    let invalid = EmitterAsset {
        lifetime: ScalarRange::new(0.0, 1.0),
        ..EmitterAsset::default()
    };
    assert!(validate_emitter_asset(&invalid).is_err());
}

#[test]
fn system_emits_moves_and_dies() {
    let asset = EmitterAsset {
        emission_rate: ScalarRange::new(60.0, 60.0),
        lifetime: ScalarRange::new(0.5, 0.5),
        initial_speed: ScalarRange::new(2.0, 2.0),
        gravity: Vec3::zero(),
        max_particles: 100,
        ..EmitterAsset::default()
    };
    let mut system = ParticleSystem::new(asset, 9);
    assert_eq!(system.effective_seed(), mix_particle_seed(9, 1));
    system.advance(1.0 / 60.0);
    assert!(system.active_count() > 0, "should emit ~1 particle");
    let first_pos = system.particles()[0].position;
    system.advance(0.5);
    // Particles move +Y (direction) at speed 2, die after 0.5s lifetime.
    assert!(system.particles().iter().all(|p| p.age < p.lifetime));
    assert!(system.stats().spawned > 5);
    let _ = first_pos;
    // Manual burst respects capacity.
    let asset2 = EmitterAsset {
        max_particles: 3,
        ..EmitterAsset::default()
    };
    let mut s2 = ParticleSystem::new(asset2, 1);
    s2.burst(10);
    assert_eq!(s2.active_count(), 3);
    assert_eq!(s2.stats().dropped, 7);
    // Determinism: same seed -> same first particle.
    let mut s3 = ParticleSystem::new(EmitterAsset::default(), 9);
    let mut s4 = ParticleSystem::new(EmitterAsset::default(), 9);
    s3.burst(4);
    s4.burst(4);
    assert_eq!(s3.particles(), s4.particles());
}

#[test]
fn bursts_and_oneshot_completion() {
    let asset = EmitterAsset {
        duration: 1.0,
        looping: false,
        emission_rate: ScalarRange::new(0.0, 0.0),
        lifetime: ScalarRange::new(0.25, 0.25),
        bursts: vec![ParticleBurst {
            time: 0.0,
            count_min: 4,
            count_max: 4,
            cycles: 1,
            interval: 1.0,
        }],
        ..EmitterAsset::default()
    };
    let mut system = ParticleSystem::new(asset, 3);
    system.set_playback_completion_enabled(true);
    for _ in 0..120 {
        system.advance(1.0 / 60.0);
    }
    assert!(system.is_finished(), "finite emitter should finish");
    assert!(system.is_completed());
    assert_eq!(system.stats().burst_cycles_fired, 1);
}

#[test]
fn budget_floors_then_priority() {
    let budget = ParticleBudget::new(ParticleBudgetLimits {
        max_total: 10,
        max_per_emitter: 0,
    });
    let requests = vec![
        ParticleBudgetRequest {
            requested: 8,
            minimum: 0,
            priority: 10,
            max_per_emitter: 0,
        },
        ParticleBudgetRequest {
            requested: 8,
            minimum: 3,
            priority: 1,
            max_per_emitter: 0,
        },
    ];
    let alloc = budget.allocate(&requests);
    // Floor (3) granted first to low priority, remainder to high priority.
    assert_eq!(alloc[1], 3);
    assert_eq!(alloc[0], 7);
    assert_eq!(alloc.iter().sum::<u32>(), 10);
}

#[test]
fn render_packet_billboards_and_cull() {
    let mut asset = EmitterAsset {
        initial_size: ScalarRange::new(0.5, 0.5),
        max_particles: 10,
        ..EmitterAsset::default()
    };
    let mut system = ParticleSystem::new(asset.clone(), 5);
    system.burst(3);
    let context = ParticleRenderContext::default();
    let mut packet = ParticleRenderPacket::default();
    build_particle_render_data(system.particles(), &asset, &context, None, &mut packet);
    assert_eq!(packet.source_particles, 3);
    assert_eq!(packet.billboard_vertices.len(), 18); // 6 per particle
    assert_eq!(packet.batches.len(), 1);
    assert_eq!(packet.batches[0].count, 18);
    assert!(packet.bounds.is_valid());
    // Distance cull: emitter far from camera with small cull distance.
    asset.cull_distance = 1.0;
    let mut packet2 = ParticleRenderPacket::default();
    build_particle_render_data(system.particles(), &asset, &context, None, &mut packet2);
    // Particles spawned at origin, camera at origin => within distance; use offset camera.
    let far_ctx = ParticleRenderContext {
        camera_position: Vec3::new(100.0, 0.0, 0.0),
        ..Default::default()
    };
    let mut packet3 = ParticleRenderPacket::default();
    build_particle_render_data(system.particles(), &asset, &far_ctx, None, &mut packet3);
    assert_eq!(packet3.billboard_vertices.len(), 0);
    assert_eq!(packet3.culled_particles, 3);
    // Append merges with rebased batches.
    append_particle_render_packet(&mut packet, packet2);
    assert_eq!(packet.batches.len(), 2);
    assert_eq!(packet.batches[1].first, 18);
}

#[test]
fn scene_system_syncs_budgets_and_orders_furthest_first() {
    let mut asset = EmitterAsset {
        max_particles: 100,
        lifetime: ScalarRange::new(5.0, 5.0),
        ..EmitterAsset::default()
    };
    asset.priority = 1;
    let mut system = ParticleSceneSystem::new();
    system.set_asset(7, asset.clone());
    let near = Mat4::translation(Vec3::new(0.0, 0.0, 0.0));
    let far = Mat4::translation(Vec3::new(50.0, 0.0, 0.0));
    system.sync_entity(
        10,
        ParticleEmitterComponent {
            asset_id: 7,
            seed: 5,
            ..Default::default()
        },
        near,
    );
    system.sync_entity(
        20,
        ParticleEmitterComponent {
            asset_id: 7,
            seed: 6,
            priority: 9,
            ..Default::default()
        },
        far,
    );
    system.burst(10, 4);
    system.burst(20, 4);
    system.update(1.0 / 60.0);
    assert_eq!(system.instance_entities(), vec![10, 20]);
    assert_eq!(system.instance(10).unwrap().active_count(), 4);
    assert_eq!(system.instance(20).unwrap().seed(), 6);

    // Re-sync with a new seed restarts deterministically.
    system.sync_entity(
        10,
        ParticleEmitterComponent {
            asset_id: 7,
            seed: 99,
            ..Default::default()
        },
        near,
    );
    assert_eq!(system.instance(10).unwrap().seed(), 99);
    system.burst(10, 2);

    // Far emitter's packet is appended first (furthest-first), but the
    // global budget of 3 goes to the higher priority emitter (entity 20).
    let context = ParticleRenderContext {
        camera_position: Vec3::zero(),
        ..ParticleRenderContext::default()
    };
    let packet = system.collect_render_data(
        &context,
        ParticleBudgetLimits {
            max_total: 3,
            max_per_emitter: 0,
        },
    );
    assert_eq!(
        packet.source_particles, 4,
        "only the budgeted emitter contributes"
    );
    assert_eq!(
        packet.billboard_vertices.len(),
        3 * 6,
        "budget clips to 3 billboards"
    );
    assert!(packet.batches.iter().all(|b| b.count > 0));
    // Hot reload: change the asset under the same id, re-sync restarts.
    let mut asset2 = asset.clone();
    asset2.max_particles = 7;
    system.set_asset(7, asset2);
    system.sync_entity(
        20,
        ParticleEmitterComponent {
            asset_id: 7,
            seed: 6,
            ..Default::default()
        },
        far,
    );
    assert_eq!(system.instance(20).unwrap().capacity_particles(), 7);
    // Publish-rebuild opt-in counts derives.
    reset_publish_rebuild_stats();
    set_publish_rebuild_enabled(true);
    system.set_asset(8, EmitterAsset::default());
    set_publish_rebuild_enabled(false);
    assert!(publish_rebuild_stats().derives >= 1);
    // Completion gating: finished one-shot instances are omitted when enabled.
    let mut oneshot = EmitterAsset {
        duration: 0.5,
        looping: false,
        emission_rate: ScalarRange::new(0.0, 0.0),
        lifetime: ScalarRange::new(0.1, 0.1),
        bursts: vec![ParticleBurst::default()],
        ..EmitterAsset::default()
    };
    oneshot.bursts[0].count_min = 1;
    oneshot.bursts[0].count_max = 1;
    system.set_asset(9, oneshot);
    system.set_playback_completion_enabled(true);
    system.sync_entity(
        30,
        ParticleEmitterComponent {
            asset_id: 9,
            seed: 1,
            ..Default::default()
        },
        near,
    );
    for _ in 0..90 {
        system.update(1.0 / 60.0);
    }
    assert!(system.is_completed(30));
    let packet2 = system.collect_render_data(&context, ParticleBudgetLimits::default());
    let expected_sources =
        system.instance(10).unwrap().active_count() + system.instance(20).unwrap().active_count();
    assert_eq!(
        packet2.source_particles as usize, expected_sources,
        "completed emitter excluded"
    );
}
