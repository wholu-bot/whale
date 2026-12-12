use crate::*;

fn quat_identity() -> Quat {
    Quat::identity()
}
fn trs(x: f32, y: f32, z: f32) -> Transform {
    Transform {
        position: Vec3::new(x, y, z),
        rotation: quat_identity(),
        scale: Vec3::one(),
    }
}
fn test_skeleton() -> Skeleton {
    // hips root at origin; spine up 1; chest up 1; leg chain; arm chain.
    let descs = vec![
        BoneDesc::named("hips", K_INVALID_BONE, trs(0.0, 0.0, 0.0)),
        BoneDesc::named("spine", 0, trs(0.0, 1.0, 0.0)),
        BoneDesc::named("chest", 1, trs(0.0, 1.0, 0.0)),
        BoneDesc::named("left_thigh", 0, trs(0.2, 0.0, 0.0)),
        BoneDesc::named("left_calf", 3, trs(0.0, -1.0, 0.0)),
        BoneDesc::named("left_foot", 4, trs(0.0, -1.0, 0.0)),
        BoneDesc::named("left_upper_arm", 2, trs(0.3, 0.0, 0.0)),
        BoneDesc::named("left_forearm", 6, trs(0.0, -1.0, 0.0)),
        BoneDesc::named("left_hand", 7, trs(0.0, -1.0, 0.0)),
    ];
    let mut skel = Skeleton::new();
    assert!(skel.build(&descs), "skeleton build");
    skel
}

#[test]
fn hash_and_skeleton_validation() {
    assert_eq!(hash_name("hips"), hash_name("hips"));
    assert_ne!(hash_name("hips"), hash_name("spine"));
    let skel = test_skeleton();
    assert_eq!(skel.bone_count(), 9);
    assert_eq!(skel.root(), 0);
    assert_eq!(skel.find_bone(hash_name("chest")), 2);
    assert_eq!(skel.find_bone(hash_name("nope")), K_INVALID_BONE);
    // children linkage
    assert_eq!(skel.bones[0].first_child, 1);

    // Duplicate hash rejected, forward parent rejected, no root rejected.
    let mut bad = Skeleton::new();
    let dup = vec![
        BoneDesc::named("a", K_INVALID_BONE, trs(0.0, 0.0, 0.0)),
        BoneDesc::named("a", 0, trs(0.0, 1.0, 0.0)),
    ];
    assert!(!bad.build(&dup));
    assert!(bad.is_empty());
    let fwd = vec![
        BoneDesc::named("a", 1, trs(0.0, 0.0, 0.0)),
        BoneDesc::named("b", K_INVALID_BONE, trs(0.0, 1.0, 0.0)),
    ];
    assert!(!bad.build(&fwd));
}

#[test]
fn sampler_interpolates_and_wraps() {
    assert_eq!(wrap_clip_time(5.0, 2.0, true), 1.0);
    assert_eq!(wrap_clip_time(-0.5, 2.0, true), 1.5);
    assert_eq!(wrap_clip_time(5.0, 2.0, false), 2.0);
    assert_eq!(wrap_clip_time(1.0, 0.0, true), 0.0);

    let mut track = Track {
        bone: 0,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(0.0, 0.0, 0.0, 0.0), Vec4::new(2.0, 4.0, 6.0, 0.0)],
    };
    let v = sample_track(&track, 0.5);
    assert_eq!(v, Vec4::new(1.0, 2.0, 3.0, 0.0));
    track.interpolation = Interpolation::Step;
    assert_eq!(sample_track(&track, 0.5), Vec4::new(0.0, 0.0, 0.0, 0.0));

    // Rotation slerp halfway between identity and 180 yaw = 90 yaw.
    let q180 = Quat::from_axis_angle(Vec3::unit_y(), std::f32::consts::PI);
    let rot_track = Track {
        bone: 0,
        path: TrackPath::Rotation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![
            Vec4::new(0.0, 0.0, 0.0, 1.0),
            Vec4::new(q180.x, q180.y, q180.z, q180.w),
        ],
    };
    let r = sample_track(&rot_track, 0.5);
    let q = Quat::new(r.x, r.y, r.z, r.w);
    let rotated_z = q.rotate(Vec3::unit_z());
    assert!(
        rotated_z.x.abs() > 0.99 && rotated_z.z.abs() < 0.01,
        "{rotated_z:?}"
    );
}

#[test]
fn pose_blend_additive_and_palette() {
    let skel = test_skeleton();
    let mut a = Pose::from_bind(&skel);
    let mut b = Pose::from_bind(&skel);
    b.local[0].position = Vec3::new(2.0, 0.0, 0.0);
    let mid = blend_pose(&a, &b, 0.5);
    assert!((mid.local[0].position.x - 1.0).abs() < 1e-6);

    // Additive round trip: make delta then apply at 1 reconstructs src.
    a.local[0].position = Vec3::new(1.0, 2.0, 3.0);
    let bind = Pose::from_bind(&skel);
    let delta = make_additive(&a, &bind);
    let rebuilt = apply_additive(&bind, &delta, 1.0);
    assert!((rebuilt.local[0].position - a.local[0].position).length() < 1e-5);

    // Palette at bind pose = identity for every bone.
    let mut palette = vec![Mat4::identity(); 9];
    compose_palette(&bind, &skel, false, &mut palette);
    for m in &palette {
        for (i, v) in m.m.iter().enumerate() {
            let expect = if i % 5 == 0 { 1.0 } else { 0.0 };
            assert!(
                (v - expect).abs() < 1e-5,
                "palette not identity at {i}: {v}"
            );
        }
    }
    // Masked blend: mask 0 keeps a.
    let masked = blend_pose_masked(&bind, &b, 1.0, &[0.0]);
    assert_eq!(masked.local[0].position, bind.local[0].position);

    // Subtree mask.
    let mut mask = vec![0.0f32; 9];
    set_subtree_mask(&skel, 1, 1.0, &mut mask, true);
    assert_eq!(mask[1], 1.0);
    assert_eq!(mask[2], 1.0);
    assert_eq!(mask[0], 0.0);
}

#[test]
fn blend_spaces_evaluate() {
    let mut s1 = BlendSpace1D::default();
    s1.add(2.0, 20);
    s1.add(0.0, 10);
    assert_eq!(s1.evaluate(1.0), (10, 20, 0.5));
    assert_eq!(s1.evaluate(-1.0), (10, 10, 0.0));
    assert_eq!(s1.evaluate(5.0), (20, 20, 0.0));

    let mut s2 = BlendSpace2D::default();
    s2.add(0.0, 0.0, 1);
    s2.add(1.0, 0.0, 2);
    s2.add(0.0, 1.0, 3);
    s2.add(1.0, 1.0, 4);
    assert!(s2.triangulate());
    let center = s2.evaluate(0.5, 0.5);
    let sum: f32 = center.iter().map(|w| w.weight).sum();
    assert!((sum - 1.0).abs() < 1e-5, "weights sum {sum}");
    assert!(center.len() <= 3);
    // Outside folds to hull edge.
    let outside = s2.evaluate(2.0, 0.5);
    let osum: f32 = outside.iter().map(|w| w.weight).sum();
    assert!((osum - 1.0).abs() < 1e-5);
    assert!(outside.iter().all(|w| w.clip == 2 || w.clip == 4));
}

#[test]
fn events_notify_states_and_wrap() {
    let mut clip = Clip::new("test", 2.0);
    let h = hash_name("footstep");
    clip.events.push(AnimEvent::new(0.5, h));
    clip.events.push(AnimEvent::state(1.0, h, 0.5));
    let mut out = Vec::new();
    collect_events(&clip, 0.0, 1.2, &mut out);
    assert!(
        out.iter()
            .any(|e| e.kind == AnimEventKind::Notify && e.time == 0.5)
    );
    assert!(
        out.iter()
            .any(|e| e.kind == AnimEventKind::NotifyStateBegin)
    );
    assert!(out.iter().any(|e| e.kind == AnimEventKind::NotifyStateTick));
    assert!(!out.iter().any(|e| e.kind == AnimEventKind::NotifyStateEnd));
    out.clear();
    collect_events(&clip, 1.2, 1.6, &mut out);
    assert!(out.iter().any(|e| e.kind == AnimEventKind::NotifyStateEnd));
    // Wrap: event at 0.5 fires when crossing seam 1.9 -> 0.6 (looping).
    out.clear();
    collect_events(&clip, 1.9, 0.6, &mut out);
    assert!(
        out.iter()
            .any(|e| e.kind == AnimEventKind::Notify && e.time == 0.5)
    );
}

#[test]
fn sync_marker_mapping() {
    let h1 = hash_name("a");
    let h2 = hash_name("b");
    let mut leader = Clip::new("leader", 2.0);
    leader.sync_markers = vec![
        SyncMarker {
            time: 0.0,
            name_hash: h1,
        },
        SyncMarker {
            time: 1.0,
            name_hash: h2,
        },
    ];
    let mut target = Clip::new("target", 4.0);
    target.sync_markers = vec![
        SyncMarker {
            time: 0.0,
            name_hash: h1,
        },
        SyncMarker {
            time: 2.0,
            name_hash: h2,
        },
    ];
    // Leader at 0.5 (half of [0,1]) maps to target 1.0 (half of [0,2]).
    let mapped = sync_clip_time(&leader, 0.5, &target, SyncMethod::Marker);
    assert!((mapped - 1.0).abs() < 1e-6, "{mapped}");
}

#[test]
fn player_crossfade_root_motion_and_events() {
    let skel = test_skeleton();
    let mut clip_a = Clip::new("a", 1.0);
    clip_a.root_bone = 0;
    clip_a.tracks.push(Track {
        bone: 0,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(0.0, 0.0, 0.0, 0.0), Vec4::new(1.0, 0.0, 0.0, 0.0)],
    });
    clip_a.events.push(AnimEvent::new(0.5, hash_name("mid")));
    let clip_b = Clip::new("b", 1.0);
    let clips = vec![clip_a, clip_b];
    let mut player = Player::new();
    player.bind(Some(&skel), Some(&clips));
    player.set_root_motion_enabled(true);
    player.play(0, 0.0, false);
    player.update(0.4);
    assert!((player.current_time() - 0.4).abs() < 1e-6);
    let rm = player.take_root_motion();
    assert!(rm.has_motion);
    assert!((rm.translation.x - 0.4).abs() < 1e-5, "{rm:?}");
    player.update(0.2);
    assert!(
        player
            .events()
            .iter()
            .any(|e| e.name_hash == hash_name("mid"))
    );
    // Cross-fade to clip b.
    player.play(1, 0.2, false);
    assert!(player.fading());
    player.update(0.2);
    assert!(!player.fading());
    assert_eq!(player.current_clip(), 1);
    // Snapshot round trip.
    let snap = AnimationSnapshot::capture(&player, None);
    let mut p2 = Player::new();
    p2.bind(Some(&skel), Some(&clips));
    assert!(snap.restore(&mut p2, None));
    assert_eq!(p2.current_clip(), 1);
}

#[test]
fn state_machine_transitions() {
    let skel = test_skeleton();
    let clips = vec![Clip::new("idle", 1.0), Clip::new("walk", 1.0)];
    let sm = StateMachine {
        states: vec![
            State {
                name_hash: hash_name("idle"),
                clip: 0,
                speed: 1.0,
                loop_: true,
            },
            State {
                name_hash: hash_name("walk"),
                clip: 1,
                speed: 1.5,
                loop_: true,
            },
        ],
        transitions: vec![Transition {
            from: 0,
            to: 1,
            conditions: vec![Condition {
                parameter: hash_name("speed"),
                compare: CompareOp::Greater,
                value: 0.1,
            }],
            duration: 0.1,
            priority: 1,
            has_exit_time: false,
            exit_time: 0.0,
            reset_target: true,
            consume_trigger: false,
        }],
        default_state: 0,
    };
    let mut player = Player::new();
    player.bind(Some(&skel), Some(&clips));
    let mut params = ParameterSet::default();
    let mut runtime = StateMachineRuntime::default();
    assert!(!update_state_machine(
        &sm,
        &mut runtime,
        &mut params,
        &mut player,
        0.016
    ));
    assert_eq!(runtime.current, 0);
    params.set_float(hash_name("speed"), 1.0);
    assert!(update_state_machine(
        &sm,
        &mut runtime,
        &mut params,
        &mut player,
        0.016
    ));
    assert_eq!(runtime.current, 1);
    assert!((player.speed() - 1.5).abs() < 1e-6);
}

#[test]
fn ik_two_bone_reaches_target() {
    let skel = test_skeleton();
    let mut pose = Pose::from_bind(&skel);
    // Left leg: thigh(3) -> calf(4) -> foot(5). Target foot at (0.2, -1.4, 0.4) reachable (len 2).
    let target = Vec3::new(0.2, -1.4, 0.4);
    let ok = solve_two_bone(
        &mut pose,
        &skel,
        3,
        4,
        5,
        target,
        Vec3::new(0.2, 0.0, -1.0),
        1.0,
    );
    assert!(ok);
    let g = compose_global_transforms(&pose, &skel);
    let foot = g[5].position;
    assert!(
        (foot - target).length() < 1e-3,
        "foot {foot:?} target {target:?}"
    );

    // FABRIK arm chain shoulder(6)->forearm(7)->hand(8).
    let mut pose2 = Pose::from_bind(&skel);
    let hand_target = Vec3::new(0.6, 0.5, 0.5);
    let ok = solve_fabrik(
        &mut pose2,
        &skel,
        6,
        8,
        &ChainIkSettings {
            target: hand_target,
            ..Default::default()
        },
    );
    assert!(ok);
    let g2 = compose_global_transforms(&pose2, &skel);
    assert!(
        (g2[8].position - hand_target).length() < 0.05,
        "{:?}",
        g2[8].position
    );

    // CCD also converges on the leg.
    let mut pose3 = Pose::from_bind(&skel);
    let ok = solve_ccd(
        &mut pose3,
        &skel,
        3,
        5,
        &ChainIkSettings {
            target,
            max_iterations: 30,
            ..Default::default()
        },
    );
    assert!(ok);
    let g3 = compose_global_transforms(&pose3, &skel);
    assert!(
        (g3[5].position - target).length() < 0.05,
        "{:?}",
        g3[5].position
    );
}

#[test]
fn graph_layered_and_montage() {
    let skel = test_skeleton();
    let mut clip = Clip::new("base", 1.0);
    clip.tracks.push(Track {
        bone: 0,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(0.0, 0.0, 0.0, 0.0), Vec4::new(1.0, 0.0, 0.0, 0.0)],
    });
    let mut upper = Clip::new("upper", 1.0);
    upper.tracks.push(Track {
        bone: 2,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(9.0, 9.0, 9.0, 0.0), Vec4::new(9.0, 9.0, 9.0, 0.0)],
    });
    let clips = vec![clip, upper];
    let mut graph = AnimationGraph::new();
    graph.bind(Some(&skel), Some(&clips));
    let base = graph.add_clip(0, 1.0, true);
    let layer = graph.add_clip(1, 1.0, true);
    let mut mask = vec![0.0f32; 9];
    mask[2] = 1.0;
    let _out = graph.add_layered(base, layer, 1.0, &mask);
    let mut pose = Pose::default();
    graph.evaluate(0.5, &mut pose);
    assert!((pose.local[0].position.x - 0.5).abs() < 1e-5);
    assert!((pose.local[2].position.x - 9.0).abs() < 1e-5);
    assert!(graph.node_pose(base).is_some());

    // Montage slot on player.
    let mut player = Player::new();
    player.bind(Some(&skel), Some(&clips));
    player.play(0, 0.0, false);
    assert!(player.play_montage(1, 0.0, false, 1.0));
    // Upper-body mask from spine(1): chest gets montage, hips stay base.
    player.set_upper_body_montage_mask(&skel, 1, true);
    player.update(0.1);
    assert!(player.pose().local[2].position.x > 1.0);
}

#[test]
fn motion_bake_search_and_codec() {
    let skel = test_skeleton();
    let mut walk = Clip::new("walk", 1.0);
    walk.root_bone = 0;
    walk.tracks.push(Track {
        bone: 0,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(0.0, 0.0, 0.0, 0.0), Vec4::new(2.0, 0.0, 0.0, 0.0)],
    });
    let idle = Clip::new("idle", 1.0);
    let clips = vec![walk, idle];
    let schema = make_default_motion_schema(&skel);
    assert!(schema.dimension_count > 0);
    let db = bake_motion_database(&skel, &clips, &schema, &MotionBakeOptions::default());
    assert!(
        db.valid(),
        "poses={} assets={} sumw={}",
        db.pose_count(),
        db.assets.len(),
        db.schema.sum_weights
    );
    assert_eq!(db.pose_count(), 60); // 30+30 samples at 30Hz

    // Query at walk pose matches walk more than idle.
    let pose = pose_at_for_test(&clips[0], &skel, 0.5);
    let intent = MotionIntent {
        desired_velocity: Vec3::new(2.0, 0.0, 0.0),
        ..Default::default()
    };
    let query = build_motion_query(&db, &skel, &pose, &intent, None, 0.0);
    assert!(query.valid);
    let result = search_motion_database(&db, &query, &MotionSearchOptions::default());
    assert!(result.valid);
    let found_clip = db.assets[result.asset as usize].clip;
    assert_eq!(
        found_clip,
        clips.iter().position(|c| c.name == "walk").unwrap() as u16
    );

    // Codec round trip preserves hash.
    let bytes = encode_motion_database(&db);
    let decoded = decode_motion_database(&bytes).expect("decode");
    assert_eq!(motion_database_hash(&decoded), motion_database_hash(&db));
}

fn pose_at_for_test(clip: &Clip, skel: &Skeleton, t: f32) -> Pose {
    let mut p = Pose::from_bind(skel);
    sample_clip(clip, t, &mut p);
    p
}

#[test]
fn kd_tree_matches_bruteforce_and_survives_codec() {
    let skel = test_skeleton();
    let mut walk = Clip::new("walk", 1.0);
    walk.root_bone = 0;
    walk.tracks.push(Track {
        bone: 0,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(0.0, 0.0, 0.0, 0.0), Vec4::new(2.0, 0.0, 0.0, 0.0)],
    });
    let mut idle = Clip::new("idle", 1.0);
    idle.tracks.push(Track {
        bone: 0,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(0.5, 0.0, 0.0, 0.0), Vec4::new(0.5, 0.0, 0.0, 0.0)],
    });
    let clips = vec![walk, idle];
    let schema = make_default_motion_schema(&skel);
    let db = bake_motion_database(&skel, &clips, &schema, &MotionBakeOptions::default());
    assert!(
        !db.kd_nodes.is_empty(),
        "bake builds the KD tree by default"
    );
    assert_eq!(db.kd_indices.len(), db.poses.len());
    let pose = pose_at_for_test(&clips[0], &skel, 0.5);
    let intent = MotionIntent {
        desired_velocity: Vec3::new(2.0, 0.0, 0.0),
        ..Default::default()
    };
    let query = build_motion_query(&db, &skel, &pose, &intent, None, 0.0);
    let brute = search_motion_database_backend(
        &db,
        &query,
        &MotionSearchOptions::default(),
        MotionSearchBackend::BruteForce,
    );
    let kd = search_motion_database_backend(
        &db,
        &query,
        &MotionSearchOptions::default(),
        MotionSearchBackend::KdTree,
    );
    assert!(brute.valid && kd.valid);
    assert_eq!(kd.pose, brute.pose, "KD top-1 matches brute force");
    assert!((kd.cost - brute.cost).abs() < 1e-4);
    let (ranked_brute, _) = search_motion_database_ranked_backend(
        &db,
        &query,
        &MotionSearchOptions::default(),
        3,
        MotionSearchBackend::BruteForce,
    );
    let (ranked_kd, stats_kd) = search_motion_database_ranked_backend(
        &db,
        &query,
        &MotionSearchOptions::default(),
        3,
        MotionSearchBackend::KdTree,
    );
    assert_eq!(ranked_kd[0].pose, ranked_brute[0].pose);
    assert!(stats_kd.considered > 0);
    // Codec round trip preserves the tree and identical search result.
    let decoded = decode_motion_database(&encode_motion_database(&db)).expect("decode");
    assert_eq!(decoded.kd_nodes.len(), db.kd_nodes.len());
    let kd2 = search_motion_database_backend(
        &decoded,
        &query,
        &MotionSearchOptions::default(),
        MotionSearchBackend::KdTree,
    );
    assert_eq!(kd2.pose, kd.pose);
    // Continuing bias favors the continuing pose (no penalty), others pay it.
    let mut opts = MotionSearchOptions {
        continuing_pose: brute.pose,
        continuing_bias: 10.0,
        ..Default::default()
    };
    let biased = search_motion_database(&db, &query, &opts);
    assert_eq!(biased.pose, brute.pose);
    opts.max_speed_error = 0.0001;
    opts.continuing_pose = K_MOTION_INVALID_POSE;
    let filtered = search_motion_database(&db, &query, &opts);
    assert!(!filtered.valid || db.assets[filtered.asset as usize].speed > 0.0);
}

#[test]
fn mirror_map_and_clip_reflect_across_yz() {
    let skel = test_skeleton();
    let map = build_motion_mirror_map(&skel);
    assert_eq!(map.bone.len(), skel.bone_count());
    // test_skeleton has only left_* bones: partners stay self.
    for (i, &p) in map.bone.iter().enumerate() {
        assert_eq!(p as usize, i);
    }
    // Two-sided skeleton for a real pairing check.
    let descs = vec![
        BoneDesc::named("hips", K_INVALID_BONE, trs(0.0, 0.0, 0.0)),
        BoneDesc::named("thigh_l", 0, trs(0.2, 0.0, 0.0)),
        BoneDesc::named("thigh_r", 0, trs(-0.2, 0.0, 0.0)),
        BoneDesc::named("foot_l", 1, trs(0.0, -1.0, 0.0)),
        BoneDesc::named("foot_r", 2, trs(0.0, -1.0, 0.0)),
    ];
    let mut skel2 = Skeleton::new();
    assert!(skel2.build(&descs));
    let map2 = build_motion_mirror_map(&skel2);
    assert_eq!(map2.paired_count, 2);
    assert_eq!(map2.partner(1), 2);
    assert_eq!(map2.partner(4), 3);

    let mut clip = Clip::new("step", 1.0);
    clip.root_bone = 0;
    clip.tracks.push(Track {
        bone: 1,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(0.2, 0.0, 0.0, 0.0), Vec4::new(0.2, 0.4, 0.0, 0.0)],
    });
    clip.events.push(AnimEvent::new(0.25, hash_name("step")));
    let mirrored = mirror_motion_clip(&clip, &skel2, &map2).expect("mirror");
    assert_eq!(mirrored.events.len(), 1, "events ride along verbatim");
    assert!(
        mirrored.tracks.iter().any(|t| t.bone == 2),
        "right thigh track exists"
    );
    let right_track = mirrored
        .tracks
        .iter()
        .find(|t| t.bone == 2 && t.path == TrackPath::Translation)
        .unwrap();
    // Mirrored translation x is negated relative to the left bind.
    assert!(
        right_track.values.iter().all(|v| v.x < 0.0),
        "{:?}",
        right_track.values
    );
}

#[test]
fn motion_build_from_sources_tags_mirror_and_manifest() {
    let skel = test_skeleton();
    let mut walk = Clip::new("walk", 1.0);
    walk.root_bone = 0;
    walk.tracks.push(Track {
        bone: 0,
        path: TrackPath::Translation,
        interpolation: Interpolation::Linear,
        times: vec![0.0, 1.0],
        values: vec![Vec4::new(0.0, 0.0, 0.0, 0.0), Vec4::new(2.0, 0.0, 0.0, 0.0)],
    });
    let sources = vec![
        MotionClipSource {
            clip: walk.clone(),
            path: "anim/walk.fbx".to_string(),
            tag_mask: TAG_WALK,
            mirror: true,
            block_transition: false,
        },
        MotionClipSource {
            clip: walk.clone(),
            path: "anim/walk2.fbx".to_string(),
            tag_mask: 0,
            mirror: false,
            block_transition: true,
        },
    ];
    let schema = make_default_motion_schema(&skel);
    let result = bake_motion_database_from_sources(
        &skel,
        &sources,
        &schema,
        &MotionBakeOptions::default(),
        true,
    );
    assert!(result.ok, "{}", result.error);
    assert_eq!(result.clips.len(), 3, "walk + walk.mirror + second walk");
    assert!(result.clips.iter().any(|c| c.name == "walk.mirror"));
    assert_eq!(result.manifest.mirrored_asset_count, 1);
    assert!(
        result
            .manifest
            .assets
            .iter()
            .any(|a| a.mirrored && a.tag_mask & TAG_MIRROR != 0)
    );
    assert!(result.manifest.assets.iter().any(|a| a.block_transition));
    assert!(result.manifest_text.contains("\"format_version\": 1"));
    assert!(result.manifest_text.contains("\"kd_tree\": true"));
    assert!(!result.manifest.groups.is_empty());
    // Duplicate clip names uniquified deterministically.
    let names: Vec<&str> = result.clips.iter().map(|c| c.name.as_str()).collect();
    let mut dedup = names.clone();
    dedup.sort();
    dedup.dedup();
    assert_eq!(dedup.len(), names.len(), "clip names unique: {names:?}");
}

#[test]
fn foot_ground_field_traces() {
    let mut field = FootGroundField::new();
    assert!(field.add_plane(Vec3::new(0.0, 0.0, 0.0), Vec3::unit_y(), 0xFFFF_FFFF));
    let hit = field
        .trace(
            Vec3::new(1.0, 2.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
            5.0,
            0xFFFF_FFFF,
        )
        .expect("plane hit");
    assert!(hit.hit && (hit.point.y).abs() < 1e-6);
    assert!(
        field
            .trace(
                Vec3::new(0.0, 2.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                5.0,
                0xFFFF_FFFF
            )
            .is_none()
    );
    let mut field2 = FootGroundField::new();
    assert!(field2.add_sphere(Vec3::new(0.0, 0.0, 0.0), 1.0, 1));
    assert!(
        field2
            .trace(Vec3::new(0.0, 3.0, 0.0), Vec3::new(0.0, -1.0, 0.0), 5.0, 2)
            .is_none(),
        "mask mismatch"
    );
    let hit2 = field2
        .trace(Vec3::new(0.0, 3.0, 0.0), Vec3::new(0.0, -1.0, 0.0), 5.0, 1)
        .expect("sphere hit");
    assert!((hit2.point.y - 1.0).abs() < 1e-6);
    let mut field3 = FootGroundField::new();
    assert!(field3.add_box(
        Vec3::new(0.0, -0.5, 0.0),
        Vec3::new(2.0, 0.5, 2.0),
        0xFFFF_FFFF
    ));
    let hit3 = field3
        .trace(
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
            5.0,
            0xFFFF_FFFF,
        )
        .expect("box hit");
    assert!(hit3.point.y.abs() < 1e-6 && hit3.normal.y > 0.9);
    assert!(acceptable_normal(Vec3::unit_y(), 55.0));
    assert!(!acceptable_normal(Vec3::unit_x(), 55.0));
    assert!(!field2.add_sphere(Vec3::zero(), 0.0, 1));
}

fn foot_skeleton() -> Skeleton {
    let descs = vec![
        BoneDesc::named("hips", K_INVALID_BONE, trs(0.0, 1.0, 0.0)),
        BoneDesc::named("thigh_l", 0, trs(0.2, 0.0, 0.0)),
        BoneDesc::named("calf_l", 1, trs(0.0, -0.5, 0.0)),
        BoneDesc::named("foot_l", 2, trs(0.0, -0.5, 0.0)),
        BoneDesc::named("thigh_r", 0, trs(-0.2, 0.0, 0.0)),
        BoneDesc::named("calf_r", 4, trs(0.0, -0.5, 0.0)),
        BoneDesc::named("foot_r", 5, trs(0.0, -0.5, 0.0)),
    ];
    let mut skel = Skeleton::new();
    assert!(skel.build(&descs));
    skel
}

#[test]
fn foot_placement_solves_and_tracker_plants() {
    let skel = foot_skeleton();
    let mut placement = FootPlacement::new();
    assert!(placement.bind(&skel, &FootPlacementRig::default()));
    let pose = Pose::from_bind(&skel);
    let ground = FootGroundSample {
        hit: true,
        point: Vec3::new(0.2, -0.15, 0.0),
        normal: Vec3::unit_y(),
    };
    let miss = FootGroundSample::default();
    let report = placement.solve(
        &skel,
        &pose,
        &ground,
        &miss,
        &FootPlacementSettings::default(),
    );
    assert!(report.finite);
    assert!(report.left_hit);
    assert!(report.left_solved, "left foot IK solved");
    assert_eq!(report.solved_feet, 1);
    let g = compose_global_transforms(&report.pose, &skel);
    let foot_y = g[placement.left_foot_bone() as usize].position.y;
    assert!(
        (foot_y - 0.0).abs() < 0.2,
        "foot near sole height above -0.15 ground: {foot_y}"
    );

    // Tracker: stationary foot plants, then release on lift.
    let mut field = FootGroundField::new();
    assert!(field.add_plane(Vec3::new(0.0, -0.05, 0.0), Vec3::unit_y(), 0xFFFF_FFFF));
    let query = FootGroundQuery::from_field(std::rc::Rc::new(field));
    let mut tracker = FootPlantTracker::new();
    let settings = FootPlantSettings::default();
    let mut planted_once = false;
    for _ in 0..10 {
        let r = tracker.update(&skel, &placement, &pose, &query, 1.0 / 60.0, &settings);
        if r.left_state.locked {
            planted_once = true;
        }
    }
    assert!(planted_once, "slow foot near ground plants");
    assert!(tracker.left_state().locked);
}

#[test]
fn control_rig_two_bone_foot_and_parent_ops() {
    let skel = foot_skeleton();
    let mut asset = RigAsset::new();
    let leg = asset.add_chain("leg_l", &["thigh_l", "calf_l", "foot_l"]);
    let arm_like = asset.add_chain("leg_r", &["thigh_r", "calf_r", "foot_r"]);
    let _ = arm_like;
    asset.add_two_bone(
        leg,
        Vec3::new(0.2, 0.2, 0.4),
        Vec3::new(0.2, 1.0, -1.0),
        0.0,
        false,
        1.25,
        1.0,
    );
    asset.add_foot(
        leg,
        0,
        Vec3::new(0.0, 0.05, 0.0),
        Vec3::unit_y(),
        1.0,
        "hips",
        0.3,
        1.0,
    );
    asset.add_parent(
        "hips",
        "thigh_r",
        RigAxisFilter::All,
        RigAxisFilter::All,
        RigAxisFilter::All,
        0.0,
    );
    assert!(asset.finalize(&skel));
    assert!(asset.compatible(&skel));

    let mut rig = ControlRig::new();
    assert!(rig.bind(asset, skel.clone()));
    let mut pose = Pose::from_bind(&skel);
    assert!(rig.apply(&mut pose, 1.0 / 60.0));
    let g = compose_global_transforms(&pose, &skel);
    // Two-bone op ran first (foot target at (0.2,0.2,0.4)); foot op then
    // re-solves toward its own sample-less offset target only when a ground
    // query/target exists, so foot stays near the two-bone goal.
    let foot = g[3].position;
    assert!(
        foot.distance(Vec3::new(0.2, 0.2, 0.4)) < 0.6,
        "foot authored target-ish: {foot:?}"
    );
    // Rig target override + weight zero disables op.
    rig.set_weight(0, 0.0);
    let mut pose2 = Pose::from_bind(&skel);
    let before = pose2.local[1].rotation;
    let applied = rig.apply(&mut pose2, 1.0 / 60.0);
    assert_eq!(
        pose2.local[1].rotation, before,
        "weight 0 op skipped: {applied}"
    );
}

#[test]
fn retarget_normalized_and_ik_chain() {
    // Source with Mixamo-ish names, target with folded variants.
    let src_descs = vec![
        BoneDesc::named("mixamorig:Hips", K_INVALID_BONE, trs(0.0, 1.0, 0.0)),
        BoneDesc::named("mixamorig:LeftArm", 0, trs(0.3, 0.2, 0.0)),
        BoneDesc::named("mixamorig:LeftForeArm", 1, trs(0.3, 0.0, 0.0)),
        BoneDesc::named("mixamorig:LeftLeg", 0, trs(0.1, 0.0, 0.0)),
    ];
    let tgt_descs = vec![
        BoneDesc::named("pelvis", K_INVALID_BONE, trs(0.0, 0.9, 0.0)),
        BoneDesc::named("upper_arm_l", 0, trs(0.25, 0.1, 0.0)),
        BoneDesc::named("forearm_l", 1, trs(0.25, 0.0, 0.0)),
        BoneDesc::named("shin_l", 0, trs(0.1, 0.0, 0.0)),
    ];
    let mut source = Skeleton::new();
    assert!(source.build(&src_descs));
    let mut target = Skeleton::new();
    assert!(target.build(&tgt_descs));
    let mut map = RetargetMap::new();
    assert!(map.build_normalized(&source, &target));
    let report = map.build_report();
    assert_eq!(report.mapped, 4, "all bones mapped via folding: {report:?}");
    assert!(report.exact_name + report.normalized_name + report.hierarchy_fallback >= 4 - 1);

    // Apply a rotated source pose; target receives bind-relative rotation.
    let mut source_pose = Pose::from_bind(&source);
    source_pose.local[1].rotation = Quat::from_axis_angle(Vec3::unit_z(), 0.5);
    let mut target_pose = Pose::default();
    assert!(map.apply(
        &source_pose,
        &source,
        &mut target_pose,
        &target,
        &RetargetOptions::default(),
        &[]
    ));
    let expected = (Quat::from_axis_angle(Vec3::unit_z(), 0.5)
        * target.bones[1].bind_local.rotation)
        .normalized();
    assert!(target_pose.local[1].rotation.dot(expected).abs() > 0.999);

    // IK retargeter on the leg-like chain source 0->3 vs target 0->3 via names.
    let mut ik = IkRetargeter::new();
    let chain = IkRetargetChainPair::new("mixamorig:Hips", "mixamorig:LeftLeg", "pelvis", "shin_l");
    assert!(ik.build_normalized(&source, &target, &[chain]));
    let mut out = Pose::default();
    assert!(ik.apply(
        &source_pose,
        &source,
        &mut out,
        &target,
        &RetargetOptions::default(),
        &IkRetargetOptions::default(),
        &[]
    ));
    assert!(out.is_finite());

    // Folded-name unit checks.
    assert_eq!(folded_bone_name("mixamorig:LeftArm"), "upperarml");
    assert_eq!(folded_bone_name("LeftForeArm"), "lowerarml");
    assert_eq!(folded_bone_name("pelvis"), "hips");
    assert_eq!(folded_bone_name("ToeBase_r"), folded_bone_name("toe_r"));
}
