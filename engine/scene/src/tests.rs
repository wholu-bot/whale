use crate::*;

fn sample_scene() -> Scene {
    let mut scene = Scene::new();
    let root = scene.create_with_transform();
    scene.set_name(root, "root");
    scene.set_local_transform(
        root,
        Transform {
            position: Vec3::new(1.0, 2.0, 3.0),
            ..Transform::default()
        },
    );
    let child = scene.create_with_transform();
    scene.set_name(child, "child \"quoted\" \n newline");
    scene
        .add_component(
            child,
            DecalComponent {
                size: Vec3::new(2.0, 0.5, 2.0),
                ..DecalComponent::default()
            },
        )
        .then_some(())
        .unwrap();
    assert!(scene.add_component(child, VisibleTag));
    assert!(scene.set_parent(child, root));
    let lone = scene.create_with_transform();
    scene.set_name(lone, "lone");
    scene
}

#[test]
fn entity_packing_and_registry_lifecycle() {
    assert_eq!(entity_index(pack_entity(0x12345, 0xABC)), 0x12345);
    assert_eq!(entity_version(pack_entity(0x12345, 0xABC)), 0xABC);
    assert_eq!(
        next_entity_version(K_ENTITY_LAST_VERSION),
        K_ENTITY_FIRST_VERSION
    );
    let mut scene = Scene::new();
    let a = scene.create();
    let b = scene.create();
    assert!(scene.valid(a) && scene.valid(b));
    assert!(scene.destroy(a));
    assert!(!scene.valid(a));
    let c = scene.create();
    assert_eq!(entity_index(c), entity_index(a));
    assert_ne!(c, a); // generation advanced
    // Restore with exact handle.
    assert!(!scene.restore(a));
}

#[test]
fn hierarchy_preorder_and_cycle_reject() {
    let mut scene = Scene::new();
    let root = scene.create_with_transform();
    let a = scene.create_with_transform();
    let b = scene.create_with_transform();
    assert!(scene.set_parent(a, root));
    assert!(scene.set_parent(b, a));
    assert!(!scene.set_parent(root, b), "cycle must reject");
    assert!(!scene.set_parent(root, root));
    let order = scene.hierarchy_order();
    assert_eq!(order[0], root);
    assert!(order.iter().position(|e| *e == a) < order.iter().position(|e| *e == b));
    scene.destroy(a);
    // b orphaned to root level, not destroyed.
    assert!(scene.valid(b));
    assert_eq!(scene.parent_of(b), K_INVALID_ENTITY);
    assert!(!scene.valid(a));
}

#[test]
fn binary_round_trip_and_corruption_rejected() {
    let scene = sample_scene();
    let bytes = save_scene(&scene);
    assert_eq!(&bytes[..4], b"WHLS");
    // Deterministic: saving again yields identical bytes.
    assert_eq!(save_scene(&scene), bytes);

    let mut loaded = Scene::new();
    assert!(load_scene(&mut loaded, &bytes));
    assert_eq!(loaded.live_count(), 3);
    let names: Vec<String> = loaded
        .entities()
        .iter()
        .filter_map(|e| loaded.name_of(*e).map(|s| s.to_string()))
        .collect();
    assert!(names.iter().any(|n| n == "root"));
    // Hierarchy preserved: the child named with escapes has a parent.
    let child = loaded
        .entities()
        .iter()
        .copied()
        .find(|e| loaded.name_of(*e) == Some("child \"quoted\" \n newline"))
        .expect("child by name");
    assert_ne!(loaded.parent_of(child), K_INVALID_ENTITY);
    let decal = loaded.get::<DecalComponent>(child).expect("decal");
    assert!((decal.size.x - 2.0).abs() < 1e-6);
    assert!(loaded.has::<VisibleTag>(child));
    loaded.resolve_transforms();
    let root = loaded
        .entities()
        .iter()
        .copied()
        .find(|e| loaded.name_of(*e) == Some("root"))
        .expect("root");
    let t = loaded.get::<TransformComponent>(root).unwrap();
    assert!((t.local.position.y - 2.0).abs() < 1e-6);

    // Corrupt payload byte -> load fails, target untouched.
    let mut bad = bytes.clone();
    let n = bad.len();
    bad[n - 1] ^= 0xFF;
    let mut target = sample_scene();
    let before = save_scene(&target);
    assert!(!load_scene(&mut target, &bad));
    assert_eq!(save_scene(&target), before);
    // Truncated / bad magic.
    assert!(!load_scene(&mut target, &bytes[..bytes.len() - 3]));
    let mut bad_magic = bytes.clone();
    bad_magic[0] = b'X';
    assert!(!load_scene(&mut target, &bad_magic));
}

#[test]
fn json_round_trip_preserves_handles_and_hierarchy() {
    let scene = sample_scene();
    let options = SceneSerializationOptions::default();
    let json = save_scene_json(&scene, &options);
    assert!(json.contains("\"format\": \"whalescene\""));
    assert!(is_scene_json(&json));
    assert_eq!(count_scene_json_entities(&json), Some(3));
    assert!(!is_scene_json("{\"format\": \"whalescene\"}"));
    assert!(!is_scene_json(&json[..json.len() / 2]));

    let mut loaded = Scene::new();
    load_scene_json(&mut loaded, &json, &options).expect("load json");
    assert_eq!(loaded.live_count(), 3);
    // Packed handles restored exactly (non-additive load).
    for e in scene.entities() {
        assert!(loaded.valid(e), "handle {e} not restored");
    }
    let child = loaded
        .entities()
        .iter()
        .copied()
        .find(|e| loaded.name_of(*e) == Some("child \"quoted\" \n newline"))
        .expect("child");
    assert_eq!(loaded.name_of(loaded.parent_of(child)), Some("root"));

    // Bad document leaves scene untouched.
    let before = save_scene_json(&loaded, &options);
    let bad = json.replace("\"version\": 2", "\"version\": 99");
    assert!(load_scene_json(&mut loaded, &bad, &options).is_err());
    assert_eq!(save_scene_json(&loaded, &options), before);
}

#[test]
fn json_additive_handles_collision_and_extensions() {
    use std::cell::RefCell;
    let scene = sample_scene();
    let options = SceneSerializationOptions::default();
    let json = save_scene_json(&scene, &options);

    let mut target = Scene::new();
    // Pre-create an entity occupying the first saved handle slot line.
    let existing = target.create();
    let mut created = Vec::new();
    load_scene_json_additive(&mut target, &json, &options, Some(&mut created)).expect("additive");
    assert_eq!(created.len(), 3);
    assert!(target.valid(existing), "existing entity untouched");
    assert_eq!(target.live_count(), 4);

    // Extension round trip with rollback on a failing second extension.
    let log = RefCell::new(Vec::<String>::new());
    let ext_options = SceneSerializationOptions {
        extensions: vec![
            SceneTextExtension::new(
                "prefs",
                1,
                |to_serial| {
                    let root_serial = to_serial(1);
                    Some(format!("root={root_serial}"))
                },
                |version, text, from_serial| {
                    assert_eq!(version, 1);
                    assert!(text.starts_with("root="));
                    let _ = from_serial(0);
                    Ok(())
                },
            ),
            SceneTextExtension::new(
                "broken",
                1,
                |_| Some("x".to_string()),
                |_, _, _| Err("boom".to_string()),
            ),
        ],
        ..SceneSerializationOptions::default()
    };
    // Attach rollback to the first extension by rebuilding with shared log.
    let log2 = std::rc::Rc::new(log);
    let mut ext_options = ext_options;
    {
        let logc = log2.clone();
        ext_options.extensions[0].rollback = Some(Box::new(move || {
            logc.borrow_mut().push("rolled".to_string());
        }));
    }
    let with_ext = save_scene_json(&scene, &ext_options);
    assert!(with_ext.contains("\"extensions\""));
    let mut target2 = Scene::new();
    let result = load_scene_json(&mut target2, &with_ext, &ext_options);
    assert!(result.is_err(), "broken extension must fail the load");
    assert_eq!(log2.borrow().len(), 1, "first extension rolled back");
    assert_eq!(target2.live_count(), 0, "backup restored on failure");
}

#[test]
fn json_filtered_save_and_external_codec() {
    use std::cell::RefCell;
    let scene = sample_scene();
    let root = scene
        .entities()
        .iter()
        .copied()
        .find(|e| scene.name_of(*e) == Some("root"))
        .unwrap();
    let payloads = RefCell::new(Vec::<(Entity, Vec<u8>)>::new());
    let payloads2 = std::rc::Rc::new(payloads);
    let ext_payload = {
        let p = payloads2.clone();
        p.borrow();
        Vec::<u8>::new()
    };
    let _ = ext_payload;
    let pc = payloads2.clone();
    let mut options = SceneSerializationOptions {
        include_entity: Some(Box::new(move |e| e == root)),
        external_components: vec![SceneComponentCodec::new(
            "ExternalTag",
            3,
            move |e| if e == root { Some(vec![9, 8, 7]) } else { None },
            move |e, data| {
                pc.borrow_mut().push((e, data.to_vec()));
                true
            },
        )],
        ..SceneSerializationOptions::default()
    };
    options.external_components[0].validate = Some(Box::new(|_, data| data.len() == 3));
    let json = save_scene_json(&scene, &options);
    assert_eq!(count_scene_json_entities(&json), Some(1));
    assert!(json.contains("ExternalTag"));
    let mut loaded = Scene::new();
    // External codec load closure writes into the shared cell from options clone side:
    // (options moved into load by reference; closure captured Rc in test scope copy)
    load_scene_json(&mut loaded, &json, &options).expect("load filtered");
    assert_eq!(loaded.live_count(), 1);
    assert!(loaded.valid(root));
    assert_eq!(payloads2.borrow().len(), 1);
    assert_eq!(payloads2.borrow()[0].1, vec![9, 8, 7]);
}

#[test]
fn unknown_components_skipped_versions_checked() {
    let scene = sample_scene();
    let options = SceneSerializationOptions::default();
    let mut json = save_scene_json(&scene, &options);
    // Inject unknown component into first entity via string surgery on first components list end.
    json = json.replacen(
        "\"components\": [",
        "\"components\": [{\"name\": \"NoSuchComponent\", \"version\": 1, \"data\": \"00ff\"},",
        1,
    );
    let mut loaded = Scene::new();
    load_scene_json(&mut loaded, &json, &options).expect("unknown skipped");
    assert_eq!(loaded.live_count(), 3);
    // Wrong version for a known component: probe skipped, load succeeds without it.
    let mut json2 = save_scene_json(&scene, &options);
    json2 = json2.replacen("\"version\": 1, \"data\"", "\"version\": 42, \"data\"", 1);
    let mut loaded2 = Scene::new();
    load_scene_json(&mut loaded2, &json2, &options).expect("version mismatch skipped");
    assert_eq!(loaded2.live_count(), 3);
}

#[test]
fn sparse_set_swap_remove_and_generations() {
    let mut pool: SparseSet<u32> = SparseSet::new();
    let a = pack_entity(5, 1);
    let b = pack_entity(9, 2);
    let c = pack_entity(5, 2); // recycled slot, newer generation (after a leaves)
    pool.emplace(a, 10);
    pool.emplace(b, 20);
    assert!(pool.contains(a));
    assert!(!pool.contains(c), "stale-generation cell must not match");
    assert!(pool.remove(a));
    pool.emplace(c, 30);
    assert_eq!(pool.get(c), Some(&30));
    assert!(
        !pool.contains(a),
        "old generation invisible after slot reuse"
    );
    assert_eq!(pool.len(), 2);
    assert!(pool.remove(b));
    assert!(!pool.contains(b));
    assert_eq!(pool.get(c), Some(&30));
    assert_eq!(pool.index_of(b), crate::entity::K_ENTITY_NO_INDEX as usize);
    // Page boundary: index past one 4096-cell page.
    let far = pack_entity(5000, 1);
    pool.emplace(far, 99);
    assert_eq!(pool.get(far), Some(&99));
    assert!(pool.remove(far));
    assert!(!pool.contains(far));
    // Tags.
    let mut tags: TagSet = TagSet::new();
    tags.emplace(a, ());
    assert!(tags.contains(a));
    assert!(tags.remove(a));
}

#[test]
fn view_includes_excludes_and_stale_detection() {
    let mut scene = Scene::new();
    let a = scene.create_with_transform();
    scene.set_name(a, "a");
    let b = scene.create_with_transform();
    assert!(scene.add_component(b, VisibleTag));
    let c = scene.create_with_transform();
    assert!(scene.add_component(c, HiddenTag));
    let view = scene.view_all(&["TransformComponent", "NameComponent"]);
    assert_eq!(view.len(), 1);
    assert_eq!(view.entities()[0], a);
    assert!(!view.is_stale(&scene));
    let tagged = scene.view(&["TransformComponent"], &["HiddenTag"]);
    assert_eq!(tagged.len(), 2);
    assert!(!tagged.entities().contains(&c));
    let d = scene.create();
    assert!(view.is_stale(&scene), "structural change marks view stale");
    let _ = d;
    assert_eq!(scene.view_all(&["NoSuchComponent"]).len(), 0);
}

#[test]
fn scheduler_orders_batches_and_flushes_commands() {
    use std::cell::RefCell;
    use std::rc::Rc;
    let log = Rc::new(RefCell::new(Vec::<String>::new()));
    let mut scheduler = SystemScheduler::new();
    let mk = |log: &Rc<RefCell<Vec<String>>>,
              name: &'static str,
              stage: SystemStage,
              access: SystemAccess| {
        let log = log.clone();
        let mut desc = SystemDesc::new(name, stage, move |_scene, _cmds| {
            log.borrow_mut().push(name.to_string())
        });
        desc.access = access;
        desc
    };
    // a reads X, b writes X (conflict -> b after a), c independent reader of Y.
    scheduler.add_system(mk(
        &log,
        "a",
        SystemStage::FrameStart,
        SystemAccess::new().read("X"),
    ));
    scheduler.add_system(mk(
        &log,
        "b",
        SystemStage::FrameStart,
        SystemAccess::new().write("X"),
    ));
    scheduler.add_system(mk(
        &log,
        "c",
        SystemStage::FrameStart,
        SystemAccess::new().read("Y"),
    ));
    scheduler.build();
    assert_eq!(scheduler.batch_count(SystemStage::FrameStart), 2);
    assert_eq!(
        scheduler.batch_systems(SystemStage::FrameStart, 0).len(),
        2,
        "a and c batch together"
    );
    assert_eq!(scheduler.batch_systems(SystemStage::FrameStart, 1), &[1]);
    let mut scene = Scene::new();
    assert!(scene.create() != K_INVALID_ENTITY);
    scheduler.run(&mut scene);
    assert_eq!(log.borrow().len(), 3);

    // CommandBuffer: deferred destroy/add apply at flush, stale dropped.
    let victim = scene.create_with_transform();
    let mut cmds = CommandBuffer::new();
    let fresh = cmds.create(&mut scene);
    cmds.add::<NameComponent>(&scene, fresh, NameComponent::new("fresh"));
    cmds.destroy(victim);
    cmds.destroy(K_INVALID_ENTITY + 12345); // stale: dropped silently
    assert_eq!(cmds.len(), 3);
    cmds.flush(&mut scene);
    assert!(!scene.valid(victim));
    assert_eq!(scene.name_of(fresh), Some("fresh"));

    // Explicit after-edge ordering independent of registration.
    let log2 = Rc::new(RefCell::new(Vec::<String>::new()));
    let mut s2 = SystemScheduler::new();
    let mut second = SystemDesc::new("second", SystemStage::FrameEnd, {
        let l = log2.clone();
        move |_s, _c| l.borrow_mut().push("second".to_string())
    });
    second.after = vec!["first".to_string()];
    second.access = SystemAccess::new().read("Z");
    let mut first = SystemDesc::new("first", SystemStage::FrameEnd, {
        let l = log2.clone();
        move |_s, _c| l.borrow_mut().push("first".to_string())
    });
    first.access = SystemAccess::new().read("Z");
    s2.add_system(second);
    s2.add_system(first);
    let mut scene2 = Scene::new();
    s2.run(&mut scene2);
    assert_eq!(log2.borrow().as_slice(), ["first", "second"]);
}

#[test]
fn transform_system_incremental_resolve_and_decompose() {
    let mut scene = Scene::new();
    let root = scene.create_with_transform();
    let child = scene.create_with_transform();
    assert!(scene.set_parent(child, root));
    let mut ts = TransformSystem::new();
    ts.set_local(
        &mut scene,
        root,
        Transform {
            position: Vec3::new(10.0, 0.0, 0.0),
            ..Transform::default()
        },
    );
    ts.set_local(
        &mut scene,
        child,
        Transform {
            position: Vec3::new(0.0, 2.0, 0.0),
            ..Transform::default()
        },
    );
    ts.resolve_all(&mut scene);
    let child_world = ts.world_matrix(&scene, child);
    assert!((child_world.m[12] - 10.0).abs() < 1e-6);
    assert!((child_world.m[13] - 2.0).abs() < 1e-6);
    // Incremental: move root only, child world follows via dirty subtree.
    ts.set_local(
        &mut scene,
        root,
        Transform {
            position: Vec3::new(20.0, 0.0, 0.0),
            ..Transform::default()
        },
    );
    assert_eq!(ts.dirty_count(), 1);
    ts.resolve_dirty(&mut scene);
    let child_world = ts.world_matrix(&scene, child);
    assert!(
        (child_world.m[12] - 20.0).abs() < 1e-6,
        "child followed dirty root"
    );
    // decompose round trip (translation + scale, no rotation).
    let t = Transform {
        position: Vec3::new(1.0, 2.0, 3.0),
        scale: Vec3::new(2.0, 3.0, 4.0),
        ..Transform::default()
    };
    let back = decompose_matrix(t.matrix());
    assert!((back.position - t.position).length() < 1e-5);
    assert!((back.scale - t.scale).length() < 1e-5);
}

#[test]
fn extra_component_codecs_round_trip_through_binary_scene() {
    let mut scene = Scene::new();
    let a = scene.create_with_transform();
    scene.set_name(a, "a");
    let b = scene.create_with_transform();
    scene.set_name(b, "b");
    scene
        .add_component(
            a,
            AudioSourceComponent {
                clip_uri: "sfx/hit.wav".to_string(),
                gain_db: -6.0,
                pitch: 1.5,
                loop_: true,
                hrtf: true,
                ..Default::default()
            },
        )
        .then_some(())
        .unwrap();
    assert!(scene.add_component(
        a,
        AudioListenerComponent {
            gain_db: 3.0,
            priority: 2,
            active: true
        }
    ));
    assert!(scene.add_component(
        a,
        AudioReverbZoneComponent {
            radius: 20.0,
            ..Default::default()
        }
    ));
    let joint = JointComponent {
        body_a: a,
        body_b: b,
        settings: JointDesc {
            ty: JointType::Hinge,
            limit_min: -0.5,
            motor: JointMotorSettings {
                mode: JointMotorMode::Velocity,
                target_velocity: 2.0,
                ..Default::default()
            },
            ..Default::default()
        },
        ..Default::default()
    };
    assert!(scene.add_component(a, joint));
    assert!(scene.add_component(a, NavMeshComponent::new(42)));
    assert!(scene.add_component(
        a,
        NavAgentComponent {
            target: Vec3::new(1.0, 2.0, 3.0),
            has_target: true,
            ..Default::default()
        }
    ));
    assert!(scene.add_component(
        a,
        DestructibleComponent {
            asset_hash: 0xDEAD,
            health: 40.0,
            ..Default::default()
        }
    ));
    // Parent the joint's other body so serial remap is exercised.
    assert!(scene.set_parent(b, a));

    let bytes = save_scene(&scene);
    let mut loaded = Scene::new();
    assert!(
        load_scene(&mut loaded, &bytes),
        "binary round trip with extra codecs"
    );
    let la = loaded
        .entities()
        .iter()
        .copied()
        .find(|e| loaded.name_of(*e) == Some("a"))
        .expect("a");
    let src = loaded
        .get::<AudioSourceComponent>(la)
        .expect("audio source");
    assert_eq!(src.clip_uri, "sfx/hit.wav");
    assert!(src.loop_ && src.hrtf);
    assert!((src.gain_db + 6.0).abs() < 1e-6);
    assert_eq!(
        src.state,
        AudioState::Stopped,
        "runtime state reset on load"
    );
    assert_eq!(src.voice, K_INVALID_AUDIO_VOICE);
    let listener = loaded.get::<AudioListenerComponent>(la).expect("listener");
    assert_eq!(listener.priority, 2);
    let zone = loaded.get::<AudioReverbZoneComponent>(la).expect("zone");
    assert!((zone.radius - 20.0).abs() < 1e-6);
    assert!((zone.containment(Vec3::zero()) - 1.0).abs() < 1e-6);
    assert_eq!(zone.containment(Vec3::new(100.0, 0.0, 0.0)), 0.0);
    let joint = loaded.get::<JointComponent>(la).expect("joint");
    assert_eq!(joint.settings.ty, JointType::Hinge);
    assert_eq!(joint.settings.motor.mode, JointMotorMode::Velocity);
    assert!(loaded.valid(joint.body_a) && loaded.valid(joint.body_b));
    assert_eq!(joint.body_a, la, "entity refs remapped to loaded handles");
    let nav = loaded.get::<NavAgentComponent>(la).expect("nav agent");
    assert!(nav.has_target && nav.enabled);
    assert_eq!(nav.status, AgentStatus::Idle);
    let dest = loaded
        .get::<DestructibleComponent>(la)
        .expect("destructible");
    assert_eq!(dest.asset_hash, 0xDEAD);
    assert!((dest.health - 40.0).abs() < 1e-6);
    assert!(!dest.broken && dest.debris_count == 0);
    let mesh = loaded.get::<NavMeshComponent>(la).expect("nav mesh");
    assert_eq!(mesh.asset_id, 42);
    // JSON path carries the codecs too (version 2 destructible).
    let options = SceneSerializationOptions::default();
    let json = save_scene_json(&scene, &options);
    assert!(json.contains("DestructibleComponent"));
    let mut loaded2 = Scene::new();
    load_scene_json(&mut loaded2, &json, &options).expect("json round trip");
    assert_eq!(loaded2.live_count(), 2);
}

#[test]
fn pvs_occluder_portal_and_bsp() {
    let mut solver = PvsSolver::new();
    solver.add_occluder(Aabb {
        min: Vec3::new(-1.0, -1.0, -1.0),
        max: Vec3::new(1.0, 1.0, 1.0),
    });
    assert!(!solver.segment_visible(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0)));
    assert!(solver.segment_visible(Vec3::new(-5.0, 3.0, 0.0), Vec3::new(5.0, 3.0, 0.0)));
    assert_eq!(solver.occluder_count(), 1);

    let mut portal = PortalPvs::new();
    portal.reset(3);
    portal.add_portal(Portal {
        from: 0,
        to: 1,
        bounds: Aabb {
            min: Vec3::new(-1.0, -1.0, 0.0),
            max: Vec3::new(1.0, 1.0, 0.5),
        },
        normal: Vec3::new(0.0, 0.0, -1.0),
    });
    portal.add_portal(Portal {
        from: 1,
        to: 2,
        bounds: Aabb {
            min: Vec3::new(-1.0, -1.0, 5.0),
            max: Vec3::new(1.0, 1.0, 5.5),
        },
        normal: Vec3::unit_z(),
    });
    portal.finalize();
    assert_eq!(portal.visible_set(0, 0), vec![1, 0, 0]);
    assert_eq!(portal.visible_set(0, 1), vec![1, 1, 0]);
    assert_eq!(portal.visible_set(0, 8), vec![1, 1, 1]);
    // Viewer behind the portal (normal points back to cell 0 at -Z): from +Z
    // the 0->1 crossing is a back face.
    let dir = portal.visible_set_directional(Vec3::new(0.0, 0.0, 10.0), 0, 8);
    assert_eq!(dir[0], 1);
    let dir_from = portal.visible_set_directional(Vec3::new(0.0, 0.0, -10.0), 0, 8);
    assert_eq!(dir_from[1], 1, "viewer on from-side crosses");

    let mut bsp = BspPvs::new();
    let centers = vec![
        Vec3::new(-5.0, 0.0, 0.0),
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(5.0, 0.0, 0.0),
    ];
    bsp.build(
        &centers,
        &[BspPlane {
            axis: 0,
            position: 0.0,
        }],
    );
    assert_eq!(bsp.cell_count(), 4);
    assert_eq!(
        bsp.visible_set(0, 0),
        vec![1, 1, 0, 0],
        "depth 0 includes the whole start leaf"
    );
    assert_eq!(bsp.visible_set(0, 1), vec![1, 1, 1, 1]);
    assert_eq!(bsp.visible_set(0, 8), vec![1, 1, 1, 1]);
    let bdir = bsp.visible_set_directional(Vec3::new(-10.0, 0.0, 0.0), 0, 8);
    assert_eq!(bdir, vec![1, 1, 1, 1]);
}

#[test]
fn hlod_builder_and_handoff_fades() {
    let item = |id: u32, x: f32| HlodSourceItem {
        id,
        entity: id,
        mesh: id,
        material: 1,
        bounds: Aabb {
            min: Vec3::new(x, 0.0, 0.0),
            max: Vec3::new(x + 2.0, 2.0, 2.0),
        },
        dynamic: false,
    };
    let sources = vec![item(1, 0.0), item(2, 4.0), item(3, 300.0)];
    let proxies = build_hlod_proxies(&sources, &HlodBuildSettings::default());
    assert!(!proxies.is_empty());
    let near = proxies.iter().filter(|p| p.level == 0).count();
    let far = proxies.iter().filter(|p| p.level == 1).count();
    assert!(near >= 1 && far >= 1, "near={near} far={far}");
    assert!(
        proxies
            .iter()
            .filter(|p| p.level == 0)
            .all(|p| p.parent != K_INVALID_HLOD_ID || far == 0)
    );

    let proxies: Vec<HlodProxy> = proxies
        .into_iter()
        .map(|mut p| {
            p.resident = true;
            p
        })
        .collect();
    let mut handoff = HlodHandoff::new();
    assert!(handoff.set_scene(&sources, &proxies));
    // Camera far away: proxies engage after a fade step.
    for _ in 0..20 {
        handoff.update(Vec3::new(1000.0, 0.0, 0.0), 0.05);
    }
    let frame = handoff.frame().clone();
    assert!(
        frame.stats.rendered_far > 0 || frame.stats.rendered_near > 0,
        "far proxies rendered: {:?}",
        frame.stats
    );
    assert_eq!(frame.stats.source_items, 3);
    // Camera at the cluster: sources back in charge.
    for _ in 0..40 {
        handoff.update(Vec3::new(1.0, 1.0, 1.0), 0.05);
    }
    let frame2 = handoff.frame().clone();
    assert!(frame2.stats.rendered_sources >= 1);
    // Duplicate source id rejected, scene left empty.
    let dup = vec![item(1, 0.0), item(1, 5.0)];
    assert!(!handoff.set_scene(&dup, &proxies));
    assert!(!handoff.valid());
    // Rebuild preserves fade weight for identical proxy identity.
    let mut h2 = HlodHandoff::new();
    assert!(h2.set_scene(&sources, &proxies));
    for _ in 0..10 {
        h2.update(Vec3::new(1000.0, 0.0, 0.0), 0.05);
    }
    let w_before = proxies
        .iter()
        .map(|p| h2.proxy_weight(p.id))
        .fold(0.0f32, f32::max);
    assert!(h2.set_scene(&sources, &proxies));
    let w_after = proxies
        .iter()
        .map(|p| h2.proxy_weight(p.id))
        .fold(0.0f32, f32::max);
    assert!(
        (w_before - w_after).abs() < 1e-6 && w_before > 0.0,
        "fade preserved {w_before} vs {w_after}"
    );
}

#[test]
fn simulation_loop_accumulator_pause_and_order() {
    use std::cell::RefCell;
    use std::rc::Rc;
    let log = Rc::new(RefCell::new(Vec::<String>::new()));
    let mk = |name: &'static str| {
        let l = log.clone();
        Box::new(move |_s: &mut Scene, _dt: f32| l.borrow_mut().push(name.to_string()))
            as Box<dyn Fn(&mut Scene, f32)>
    };
    let phases = StepPhases {
        navigation: Some(mk("nav")),
        animation: Some(mk("anim")),
        sync_in: Some(mk("sync_in")),
        before_characters: Some(mk("before_chars")),
        characters: Some(mk("chars")),
        physics: Some(mk("physics")),
        sync_out: Some(mk("sync_out")),
        destruction: Some(mk("destruct")),
        behavior_tree: Some(mk("behavior")),
        ..StepPhases::default()
    };
    let mut scene = Scene::new();
    let mut sim = SimulationLoop::new(SimulationConfig {
        fixed_dt: 0.05,
        max_substeps: 4,
    });
    sim.tick(0.12, &mut scene, &phases);
    assert_eq!(sim.substep_count(), 2);
    assert!((sim.alpha() - 0.4).abs() < 1e-5);
    let order = log.borrow().clone();
    assert_eq!(
        &order[..9],
        &[
            "nav",
            "anim",
            "sync_in",
            "before_chars",
            "chars",
            "physics",
            "sync_out",
            "destruct",
            "behavior"
        ]
    );
    // Pause + single step.
    sim.pause();
    sim.tick(1.0, &mut scene, &phases);
    assert_eq!(sim.substep_count(), 2);
    sim.request_single_step();
    sim.tick(0.0, &mut scene, &phases);
    assert_eq!(sim.substep_count(), 3);
    sim.resume();
    // Huge frame clamps to max substeps then drops the rest.
    let before = sim.dropped_frame_count();
    sim.tick(10.0, &mut scene, &phases);
    assert_eq!(sim.dropped_frame_count(), before + 1);
    assert_eq!(sim.substep_count(), 3 + 4);
    // Non-finite / negative dt is a no-op.
    let n = sim.substep_count();
    sim.tick(f32::NAN, &mut scene, &phases);
    sim.tick(-1.0, &mut scene, &phases);
    assert_eq!(sim.substep_count(), n);
}

// ---- Fake backends for the sync systems ----

#[derive(Default)]
struct FakePhysics {
    bodies: std::collections::HashMap<PhysicsBodyHandle, BodyState>,
    user_data: std::collections::HashMap<PhysicsBodyHandle, u64>,
    next_body: u32,
    characters: std::collections::HashMap<CharacterHandle, CharacterState>,
    char_user: std::collections::HashMap<CharacterHandle, u64>,
    char_input: Vec<(Vec3, bool)>,
    vehicles: std::collections::HashMap<VehicleHandle, VehicleState>,
    vehicle_user: std::collections::HashMap<VehicleHandle, u64>,
    joints: std::collections::HashMap<PhysicsJointHandle, u64>,
    next_joint: u32,
    blocked_rays: bool,
    destroyed_bodies: Vec<PhysicsBodyHandle>,
    teleports: u32,
}

impl PhysicsBackend for FakePhysics {
    fn create_body(&mut self, desc: &BodyDesc) -> PhysicsBodyHandle {
        self.next_body += 1;
        let handle = PhysicsBodyHandle::new(self.next_body, 1);
        self.bodies.insert(
            handle,
            BodyState {
                position: desc.position,
                rotation: desc.rotation,
                linear_velocity: Vec3::zero(),
                angular_velocity: Vec3::zero(),
                active: true,
            },
        );
        self.user_data.insert(handle, desc.user_data);
        handle
    }
    fn destroy_body(&mut self, handle: PhysicsBodyHandle) {
        self.bodies.remove(&handle);
        self.destroyed_bodies.push(handle);
    }
    fn set_body_position(
        &mut self,
        handle: PhysicsBodyHandle,
        position: Vec3,
        rotation: Quat,
        _teleport: bool,
    ) {
        self.teleports += 1;
        if let Some(state) = self.bodies.get_mut(&handle) {
            state.position = position;
            state.rotation = rotation;
        }
    }
    fn move_kinematic(
        &mut self,
        handle: PhysicsBodyHandle,
        position: Vec3,
        rotation: Quat,
        _dt: f32,
    ) {
        if let Some(state) = self.bodies.get_mut(&handle) {
            state.position = position;
            state.rotation = rotation;
        }
    }
    fn get_body_state(&self, handle: PhysicsBodyHandle) -> BodyState {
        self.bodies.get(&handle).copied().unwrap_or_default()
    }
    fn set_body_linear_velocity(&mut self, handle: PhysicsBodyHandle, velocity: Vec3) {
        if let Some(state) = self.bodies.get_mut(&handle) {
            state.linear_velocity = velocity;
        }
    }
    fn body_slot_handles(&self) -> Vec<PhysicsBodyHandle> {
        self.bodies.keys().copied().collect()
    }
    fn body_user_data(&self, handle: PhysicsBodyHandle) -> u64 {
        self.user_data.get(&handle).copied().unwrap_or(0)
    }
    fn create_character(
        &mut self,
        desc: &CharacterDesc,
        position: Vec3,
        rotation: Quat,
    ) -> CharacterHandle {
        let handle = CharacterHandle::new(1, 1);
        self.characters.insert(
            handle,
            CharacterState {
                position,
                rotation,
                on_ground: true,
                on_steep_ground: false,
                active: true,
            },
        );
        self.char_user.insert(handle, desc.user_data);
        handle
    }
    fn destroy_character(&mut self, handle: CharacterHandle) {
        self.characters.remove(&handle);
    }
    fn set_character_input(
        &mut self,
        _handle: CharacterHandle,
        desired_velocity: Vec3,
        want_jump: bool,
    ) {
        self.char_input.push((desired_velocity, want_jump));
    }
    fn get_character_state(&self, handle: CharacterHandle) -> CharacterState {
        self.characters.get(&handle).copied().unwrap_or_default()
    }
    fn character_slot_handles(&self) -> Vec<CharacterHandle> {
        self.characters.keys().copied().collect()
    }
    fn character_user_data(&self, handle: CharacterHandle) -> u64 {
        self.char_user.get(&handle).copied().unwrap_or(0)
    }
    fn create_vehicle(&mut self, settings: &VehicleSettings) -> VehicleHandle {
        let handle = VehicleHandle::new(1, 1);
        self.vehicles.insert(
            handle,
            VehicleState {
                speed: 3.0,
                wheel_count: 4,
                active: true,
            },
        );
        self.vehicle_user.insert(handle, settings.user_data);
        handle
    }
    fn destroy_vehicle(&mut self, handle: VehicleHandle) {
        self.vehicles.remove(&handle);
    }
    fn set_vehicle_input(&mut self, _handle: VehicleHandle, _input: VehicleInput) {}
    fn get_vehicle_state(&self, handle: VehicleHandle) -> VehicleState {
        self.vehicles.get(&handle).copied().unwrap_or_default()
    }
    fn get_wheel_state(&self, _handle: VehicleHandle, _wheel: u32, out: &mut WheelState) -> bool {
        out.contact = true;
        true
    }
    fn vehicle_slot_handles(&self) -> Vec<VehicleHandle> {
        self.vehicles.keys().copied().collect()
    }
    fn vehicle_user_data(&self, handle: VehicleHandle) -> u64 {
        self.vehicle_user.get(&handle).copied().unwrap_or(0)
    }
    fn create_joint(&mut self, desc: &JointDesc) -> PhysicsJointHandle {
        self.next_joint += 1;
        let handle = PhysicsJointHandle::new(self.next_joint, 1);
        self.joints.insert(handle, desc.user_data);
        handle
    }
    fn destroy_joint(&mut self, handle: PhysicsJointHandle) {
        self.joints.remove(&handle);
    }
    fn joint_slot_handles(&self) -> Vec<PhysicsJointHandle> {
        self.joints.keys().copied().collect()
    }
    fn joint_user_data(&self, handle: PhysicsJointHandle) -> u64 {
        self.joints.get(&handle).copied().unwrap_or(0)
    }
    fn raycast_blocked(&self, _from: Vec3, _to: Vec3) -> bool {
        self.blocked_rays
    }
}

fn scene_with_runtime_components() -> Scene {
    let mut scene = Scene::new();
    register_runtime_components(&mut scene.components);
    register_animation_components(&mut scene.components);
    scene
}

#[test]
fn physics_sync_creates_writes_back_and_cleans_up() {
    let mut scene = scene_with_runtime_components();
    let entity = scene.create_with_transform();
    scene.set_local_transform(
        entity,
        Transform {
            position: Vec3::new(1.0, 0.0, 0.0),
            ..Default::default()
        },
    );
    assert!(scene.add_component(entity, RigidBodyComponent::default()));
    let mut sync = PhysicsSyncSystem::new(FakePhysics::default());
    sync.sync_in(&mut scene, 1.0 / 60.0);
    let handle = scene.get::<RigidBodyComponent>(entity).unwrap().body;
    assert!(handle.valid());
    // Simulate movement in the backend, then sync_out writes it back.
    sync.backend().bodies.get_mut(&handle).unwrap().position = Vec3::new(5.0, 0.0, 0.0);
    sync.sync_out(&mut scene);
    let transform = scene.get::<TransformComponent>(entity).unwrap();
    assert_eq!(transform.local.position, Vec3::new(5.0, 0.0, 0.0));
    // Character input forwarded.
    let character_entity = scene.create_with_transform();
    let character = CharacterComponent {
        desired_velocity: Vec3::new(0.0, 0.0, -2.0),
        ..Default::default()
    };
    assert!(scene.add_component(character_entity, character));
    sync.sync_in(&mut scene, 1.0 / 60.0);
    assert!(!sync.backend_ref().char_input.is_empty());
    sync.sync_out(&mut scene);
    assert!(
        scene
            .get::<CharacterComponent>(character_entity)
            .unwrap()
            .on_ground
    );
    // Destroying the entity queues backend destruction on sync_out.
    assert!(scene.destroy(entity));
    sync.sync_out(&mut scene);
    assert!(!sync.backend_ref().bodies.contains_key(&handle));
    assert!(sync.backend_ref().destroyed_bodies.contains(&handle));
}

#[test]
fn animation_system_root_motion_to_character_and_transform() {
    let mut scene = scene_with_runtime_components();
    let animated = scene.create_with_transform();
    let mut player_component = AnimationPlayerComponent {
        root_motion: true,
        clip_index: 0,
        ..Default::default()
    };
    player_component.player.set_root_motion_enabled(true);
    assert!(scene.add_component(animated, player_component));
    let character_entity = scene.create_with_transform();
    assert!(scene.add_component(
        character_entity,
        AnimationPlayerComponent {
            root_motion: true,
            ..Default::default()
        }
    ));
    assert!(scene.add_component(character_entity, CharacterComponent::default()));
    let mut system = AnimationSystem::new();
    system.set_library(AnimationLibrary {
        skeleton_bone_count: 4,
        clips: vec![AnimationClip {
            duration: 1.0,
            loop_: false,
            root_keys: vec![
                RootMotionKey {
                    time: 0.0,
                    position: Vec3::zero(),
                    rotation: Quat::identity(),
                },
                RootMotionKey {
                    time: 1.0,
                    position: Vec3::new(2.0, 0.0, 0.0),
                    rotation: Quat::identity(),
                },
            ],
        }],
    });
    assert!(system.ready());
    system.update(&mut scene, 0.5);
    // Pure animated root: local transform advanced by root delta.
    let transform = scene.get::<TransformComponent>(animated).unwrap();
    assert!(
        (transform.local.position.x - 1.0).abs() < 1e-6,
        "{:?}",
        transform.local.position
    );
    // Character: desired velocity carries delta/dt.
    let character = scene.get::<CharacterComponent>(character_entity).unwrap();
    assert!(
        (character.desired_velocity.x - 2.0).abs() < 1e-6,
        "{:?}",
        character.desired_velocity
    );
    // Paused player does not advance.
    let paused_entity = scene.create_with_transform();
    assert!(scene.add_component(
        paused_entity,
        AnimationPlayerComponent {
            paused: true,
            root_motion: true,
            ..Default::default()
        }
    ));
    system.update(&mut scene, 0.5);
    let paused_transform = scene.get::<TransformComponent>(paused_entity).unwrap();
    assert_eq!(paused_transform.local.position, Vec3::zero());
}

#[test]
fn navigation_system_follows_path_to_character_and_transform() {
    let mut scene = scene_with_runtime_components();
    let entity = scene.create_with_transform();
    let agent = NavAgentComponent {
        target: Vec3::new(10.0, 0.0, 0.0),
        has_target: true,
        speed: 5.0,
        acceleration: 1000.0,
        ..Default::default()
    };
    assert!(scene.add_component(entity, agent));
    assert!(scene.add_component(entity, CharacterComponent::default()));
    let mut system = NavigationSystem::<FakePhysics>::new();
    system.set_navmesh(NavMeshGraph {
        nodes: vec![
            Vec3::zero(),
            Vec3::new(5.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
        ],
        edges: vec![
            NavEdge {
                from: 0,
                to: 1,
                flags: 0xFFFF,
            },
            NavEdge {
                from: 1,
                to: 2,
                flags: 0xFFFF,
            },
        ],
    });
    assert!(system.has_navmesh());
    system.update(&mut scene, 0.1);
    let agent = scene.get::<NavAgentComponent>(entity).unwrap();
    assert_eq!(agent.status, AgentStatus::Moving);
    assert!(agent.desired_velocity.length() > 0.0);
    let character = scene.get::<CharacterComponent>(entity).unwrap();
    assert_eq!(character.desired_velocity, agent.desired_velocity);
    // Disabled agent resets to idle with no velocity.
    if let Some(agent) = scene.get_mut::<NavAgentComponent>(entity) {
        agent.enabled = false;
    }
    system.update(&mut scene, 0.1);
    let agent = scene.get::<NavAgentComponent>(entity).unwrap();
    assert_eq!(agent.status, AgentStatus::Idle);
    assert_eq!(agent.desired_velocity, Vec3::zero());
    // Debug lines include the target cross.
    let lines = system.debug_draw(&scene, NavDebugDrawOptions::default());
    assert!(!lines.is_empty());
}

#[test]
fn behavior_tree_system_moves_and_plays_animation() {
    let mut scene = scene_with_runtime_components();
    let entity = scene.create_with_transform();
    let agent = NavAgentComponent::default();
    assert!(scene.add_component(entity, agent));
    let tree = std::sync::Arc::new(BehaviorTree::new(BtNode::Sequence(vec![
        BtNode::Action(BtAction::MoveTo(Vec3::new(3.0, 0.0, 0.0))),
        BtNode::Action(BtAction::PlayAnimation("walk".to_string())),
    ])));
    let mut component = BehaviorTreeComponent::default();
    component.set_tree(Some(tree));
    assert!(scene.add_component(entity, component));
    let mut system = BehaviorTreeSystem::<FakePhysics>::new();
    system.update(&mut scene, 1.0 / 60.0);
    assert_eq!(system.last_agent_count(), 1);
    let agent = scene.get::<NavAgentComponent>(entity).unwrap();
    assert!(agent.has_target);
    assert_eq!(agent.target, Vec3::new(3.0, 0.0, 0.0));
    let component = scene.get::<BehaviorTreeComponent>(entity).unwrap();
    assert_eq!(component.last_status, BtStatus::Running);
    assert_eq!(component.tick_count, 1);
    // Sequence stops at Running MoveTo, so animation not requested yet.
    assert!(component.requested_animation.is_empty());
    // Arrived -> sequence proceeds to the animation leaf.
    if let Some(agent) = scene.get_mut::<NavAgentComponent>(entity) {
        agent.status = AgentStatus::Arrived;
    }
    system.update(&mut scene, 1.0 / 60.0);
    let component = scene.get::<BehaviorTreeComponent>(entity).unwrap();
    assert_eq!(component.last_status, BtStatus::Success);
    assert_eq!(component.requested_animation, "walk");
    // Wait node holds Running until its duration elapses.
    let wait_entity = scene.create_with_transform();
    let mut wait_component = BehaviorTreeComponent::default();
    wait_component.set_tree(Some(std::sync::Arc::new(BehaviorTree::new(
        BtNode::Action(BtAction::Wait(0.2)),
    ))));
    assert!(scene.add_component(wait_entity, wait_component));
    system.update(&mut scene, 0.1);
    assert_eq!(
        scene
            .get::<BehaviorTreeComponent>(wait_entity)
            .unwrap()
            .last_status,
        BtStatus::Running
    );
    system.update(&mut scene, 0.15);
    assert_eq!(
        scene
            .get::<BehaviorTreeComponent>(wait_entity)
            .unwrap()
            .last_status,
        BtStatus::Success
    );
}

#[derive(Default)]
struct FakeDestruction {
    assets: std::collections::HashMap<u64, u64>,
    wrappers: std::collections::HashMap<PhysicsDestructibleHandle, (u64, f32, f32, bool)>,
    next: u32,
    updated: u32,
}

impl DestructionBackend for FakeDestruction {
    type Asset = u64;
    fn find_asset(&self, hash: u64) -> Option<&u64> {
        self.assets.get(&hash)
    }
    fn create(
        &mut self,
        _body: PhysicsBodyHandle,
        _asset: &u64,
        settings: &DestructibleSettings,
        user_data: u64,
    ) -> PhysicsDestructibleHandle {
        self.next += 1;
        let handle = PhysicsDestructibleHandle::new(self.next, 1);
        self.wrappers
            .insert(handle, (user_data, settings.health, settings.health, false));
        handle
    }
    fn alive(&self, handle: PhysicsDestructibleHandle) -> bool {
        self.wrappers.contains_key(&handle)
    }
    fn apply_damage(&mut self, handle: PhysicsDestructibleHandle, damage: f32) -> bool {
        if let Some(wrapper) = self.wrappers.get_mut(&handle) {
            wrapper.1 = (wrapper.1 - damage).max(0.0);
            if wrapper.1 <= 0.0 {
                wrapper.3 = true;
            }
            true
        } else {
            false
        }
    }
    fn apply_impact(
        &mut self,
        handle: PhysicsDestructibleHandle,
        impulse: Vec3,
        _point: Vec3,
    ) -> bool {
        self.apply_damage(handle, impulse.length())
    }
    fn break_now(&mut self, handle: PhysicsDestructibleHandle, _point: Vec3) -> bool {
        if let Some(wrapper) = self.wrappers.get_mut(&handle) {
            wrapper.1 = 0.0;
            wrapper.3 = true;
            true
        } else {
            false
        }
    }
    fn update(&mut self, _dt: f32, _focus: Vec3) {
        self.updated += 1;
    }
    fn slot_handles(&self) -> Vec<PhysicsDestructibleHandle> {
        self.wrappers.keys().copied().collect()
    }
    fn user_data(&self, handle: PhysicsDestructibleHandle) -> u64 {
        self.wrappers.get(&handle).map(|w| w.0).unwrap_or(0)
    }
    fn health(&self, handle: PhysicsDestructibleHandle) -> f32 {
        self.wrappers.get(&handle).map(|w| w.1).unwrap_or(0.0)
    }
    fn max_health(&self, handle: PhysicsDestructibleHandle) -> f32 {
        self.wrappers.get(&handle).map(|w| w.2).unwrap_or(0.0)
    }
    fn is_broken(&self, handle: PhysicsDestructibleHandle) -> bool {
        self.wrappers.get(&handle).map(|w| w.3).unwrap_or(false)
    }
    fn debris_count(&self, _handle: PhysicsDestructibleHandle) -> u32 {
        0
    }
    fn live_debris_mass(&self, _handle: PhysicsDestructibleHandle) -> f32 {
        0.0
    }
    fn remove(&mut self, handle: PhysicsDestructibleHandle) -> bool {
        self.wrappers.remove(&handle).is_some()
    }
}

#[test]
fn destruction_sync_creates_drains_and_mirrors() {
    let mut scene = scene_with_runtime_components();
    let entity = scene.create_with_transform();
    assert!(scene.add_component(entity, RigidBodyComponent::default()));
    if let Some(body) = scene.get_mut::<RigidBodyComponent>(entity) {
        body.body = PhysicsBodyHandle::new(7, 1);
    }
    let destructible = DestructibleComponent {
        asset_hash: 42,
        health: 40.0,
        max_health: 100.0,
        pending_damage: 5.0,
        ..Default::default()
    };
    assert!(scene.add_component(entity, destructible));
    let mut backend = FakeDestruction::default();
    backend.assets.insert(42, 42);
    let mut system = DestructionSyncSystem::new(backend);
    system.update(&mut scene, 1.0 / 60.0);
    let component = scene.get::<DestructibleComponent>(entity).unwrap();
    assert!(component.destructible.index != 0 || component.destructible.generation != 0);
    // Authored health restore (100-40=60 damage) plus pending 5 -> 35, mirrored back.
    assert!(
        (component.health - 35.0).abs() < 1e-6,
        "{}",
        component.health
    );
    assert_eq!(component.pending_damage, 0.0);
    assert_eq!(system.backend_ref().updated, 1);
    // Vanished entity drops the wrapper on the mirror pass.
    assert!(scene.destroy(entity));
    system.update(&mut scene, 1.0 / 60.0);
    assert!(system.backend_ref().wrappers.is_empty());
}

struct NamedTestSystem {
    name: &'static str,
    phase: SystemPhase,
    runs: u32,
    succeed: bool,
    enabled: bool,
}
impl SceneSystem for NamedTestSystem {
    fn name(&self) -> &str {
        self.name
    }
    fn phase(&self) -> SystemPhase {
        self.phase
    }
    fn should_run(&self) -> bool {
        self.enabled
    }
    fn run(&mut self) -> bool {
        self.runs += 1;
        self.succeed
    }
}

#[test]
fn system_collection_orders_phases_and_reports_failures() {
    let mut collection = SystemCollection::new();
    assert!(collection.add(Box::new(NamedTestSystem {
        name: "tick-a",
        phase: SystemPhase::Tick,
        runs: 0,
        succeed: true,
        enabled: true
    })));
    assert!(
        !collection.add(Box::new(NamedTestSystem {
            name: "tick-a",
            phase: SystemPhase::Tick,
            runs: 0,
            succeed: true,
            enabled: true
        })),
        "duplicate name rejected"
    );
    assert!(collection.add(Box::new(NamedTestSystem {
        name: "pre",
        phase: SystemPhase::PrePhysics,
        runs: 0,
        succeed: false,
        enabled: true
    })));
    assert!(collection.add(Box::new(NamedTestSystem {
        name: "off",
        phase: SystemPhase::Render,
        runs: 0,
        succeed: true,
        enabled: false
    })));
    assert_eq!(collection.order(), vec!["tick-a", "pre", "off"]);
    assert_eq!(collection.size(SystemPhase::Tick), 1);
    let report = collection.run_frame();
    assert_eq!(report.ran, 2);
    assert_eq!(report.skipped, 1);
    assert_eq!(report.failed, 1);
    assert_eq!(report.failures, vec!["pre".to_string()]);
    assert_eq!(system_phase_name(SystemPhase::PostTick), "post-tick");
}
