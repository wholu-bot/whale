use crate::*;
use std::collections::HashMap;

#[test]
fn handles_layers_and_masks() {
    assert!(!K_INVALID_BODY.valid());
    assert!(BodyHandle::new(3, 1).valid());
    assert_eq!(K_LAYER_COUNT, 5);
    assert!(LayerMask::all().test(Layer::Debris));
    assert!(K_DEFAULT_QUERY_MASK.test(Layer::Static));
    assert!(!K_DEFAULT_QUERY_MASK.test(Layer::Sensor));
    assert!(K_DEFAULT_QUERY_MASK.any_moving());
    // Collision matrix spot checks from Layers.cpp.
    assert!(!layers_collide(Layer::Static, Layer::Static));
    assert!(layers_collide(Layer::Static, Layer::Dynamic));
    assert!(!layers_collide(Layer::Character, Layer::Character));
    assert!(!layers_collide(Layer::Sensor, Layer::Debris));
    assert!(layers_collide(Layer::Debris, Layer::Character));
    assert!(!layers_collide_u32(99, 0));
    // Debris user data round trip.
    let ud = make_debris_user_data(42);
    assert!(is_debris_user_data(ud));
    assert_eq!(debris_user_data_serial(ud), 42);
    assert!(!is_debris_user_data(7));
    // Query filter predicates.
    let f = QueryFilter::default();
    assert!(f.should_collide_broadphase(Layer::Static));
    assert!(!f.should_collide_broadphase(Layer::Sensor) || f.mask.any_moving());
    assert!(!f.should_collide_object_layer(Some(Layer::Sensor)));
    assert!(!f.should_collide_object_layer(None));
    assert!(f.should_collide_body(5, false));
    let f2 = QueryFilter {
        ignore_user_data: 5,
        ..QueryFilter::default()
    };
    assert!(!f2.should_collide_body(5, false));
    assert!(!f2.should_collide_body(9, true));
    // Contact canonicalization flips normal.
    let ev = ContactEvent {
        user_a: 9,
        user_b: 3,
        normal: Vec3::new(0.0, -1.0, 0.0),
        ..ContactEvent::default()
    }
    .canonical();
    assert_eq!(ev.user_a, 3);
    assert_eq!(ev.user_b, 9);
    assert!(ev.normal.y > 0.0);
}

#[test]
fn shape_registry_validation_and_cache() {
    let mut reg = ShapeRegistry::new();
    // Degenerate hull rejected (coplanar).
    let flat = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
    ];
    assert!(reg.add_convex_hull(&flat).is_err());
    let hull = vec![
        Vec3::new(-1.0, -1.0, -1.0),
        Vec3::new(1.0, -1.0, -1.0),
        Vec3::new(0.0, 1.0, -1.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    let gid = reg.add_convex_hull(&hull).expect("hull");
    assert!(reg.contains(gid));
    assert_eq!(reg.geometry_count(), 1);
    let desc = ShapeDesc::convex(gid);
    assert!(reg.validate(&desc).is_ok());
    assert!(reg.validate(&ShapeDesc::convex(999)).is_err());
    assert!(reg.validate(&ShapeDesc::box_(Vec3::zero())).is_err());
    assert!(reg.validate(&ShapeDesc::sphere(0.0)).is_err());
    // Mesh index validation.
    assert!(reg.add_mesh(&[Vec3::zero()], &[0, 1, 2]).is_err());
    let mesh_id = reg
        .add_mesh(&[Vec3::zero(), Vec3::unit_x(), Vec3::unit_y()], &[0, 1, 2])
        .expect("mesh");
    assert!(reg.is_mesh(mesh_id).unwrap());
    // Cache: same desc -> same id; different desc -> different id.
    let a = ShapeDesc::box_(Vec3::new(1.0, 2.0, 3.0));
    let id1 = reg.get_shape(&a, true).unwrap();
    let id2 = reg.get_shape(&a, true).unwrap();
    assert_eq!(id1, id2);
    let b = ShapeDesc::box_(Vec3::new(1.0, 2.0, 4.0));
    assert_ne!(reg.get_shape(&b, true).unwrap(), id1);
    // Mesh fallback: allow_mesh=false returns geometry id itself.
    let md = ShapeDesc::mesh(mesh_id);
    assert_eq!(reg.get_shape(&md, false).unwrap(), mesh_id);
    reg.release(mesh_id);
    assert!(!reg.contains(mesh_id));
    // Analytic volumes + mass.
    let sphere_mass = reg.shape_mass(&ShapeDesc::sphere(1.0), 1000.0);
    assert!((sphere_mass - 4188.79).abs() < 0.1, "{sphere_mass}");
    assert!((ShapeDesc::box_(Vec3::new(1.0, 1.0, 1.0)).analytic_volume() - 8.0).abs() < 1e-6);
}

#[derive(Default)]
struct FakeWorld {
    bodies: Vec<(BodyHandle, u64, BodyState, bool)>, // handle, user_data, state, alive
    joints: Vec<(JointHandle, u64, JointState, bool)>,
    activates: HashMap<u32, bool>,
}
impl FakeWorld {
    fn add_body(&mut self, user_data: u64, state: BodyState) {
        let idx = self.bodies.len() as u32;
        self.bodies
            .push((BodyHandle::new(idx, 1), user_data, state, true));
    }
    fn add_joint(&mut self, user_data: u64, state: JointState) {
        let idx = self.joints.len() as u32;
        self.joints
            .push((JointHandle::new(idx, 1), user_data, state, true));
    }
    fn body_state_mut(&mut self, handle: BodyHandle) -> Option<&mut BodyState> {
        self.bodies
            .iter_mut()
            .find(|(h, _, _, a)| *h == handle && *a)
            .map(|(_, _, s, _)| s)
    }
}
impl SnapshotWorld for FakeWorld {
    fn body_count(&self) -> u32 {
        self.bodies.len() as u32
    }
    fn body_handle_at(&self, slot: u32) -> BodyHandle {
        self.bodies
            .get(slot as usize)
            .map(|b| b.0)
            .unwrap_or(K_INVALID_BODY)
    }
    fn body_alive(&self, handle: BodyHandle) -> bool {
        self.bodies.iter().any(|(h, _, _, a)| *h == handle && *a)
    }
    fn body_user_data(&self, handle: BodyHandle) -> u64 {
        self.bodies
            .iter()
            .find(|(h, _, _, _)| *h == handle)
            .map(|b| b.1)
            .unwrap_or(0)
    }
    fn get_body_state(&self, handle: BodyHandle) -> BodyState {
        self.bodies
            .iter()
            .find(|(h, _, _, _)| *h == handle)
            .map(|b| b.2)
            .unwrap_or_default()
    }
    fn set_body_position(
        &mut self,
        handle: BodyHandle,
        position: Vec3,
        rotation: Quat,
        _active: bool,
    ) {
        if let Some(s) = self.body_state_mut(handle) {
            s.position = position;
            s.rotation = rotation;
        }
    }
    fn set_body_linear_velocity(&mut self, handle: BodyHandle, velocity: Vec3) {
        if let Some(s) = self.body_state_mut(handle) {
            s.linear_velocity = velocity;
        }
    }
    fn set_body_angular_velocity(&mut self, handle: BodyHandle, velocity: Vec3) {
        if let Some(s) = self.body_state_mut(handle) {
            s.angular_velocity = velocity;
        }
    }
    fn set_body_motion_type(&mut self, handle: BodyHandle, motion: MotionType) {
        if let Some(s) = self.body_state_mut(handle) {
            s.motion = motion;
        }
    }
    fn activate_body(&mut self, handle: BodyHandle) {
        self.activates.insert(handle.index, false);
        if let Some(s) = self.body_state_mut(handle) {
            s.active = true;
        }
    }
    fn deactivate_body(&mut self, handle: BodyHandle) {
        if let Some(s) = self.body_state_mut(handle) {
            s.active = false;
        }
    }
    fn joint_count(&self) -> u32 {
        self.joints.len() as u32
    }
    fn joint_handle_at(&self, slot: u32) -> JointHandle {
        self.joints
            .get(slot as usize)
            .map(|j| j.0)
            .unwrap_or(K_INVALID_JOINT)
    }
    fn joint_alive(&self, handle: JointHandle) -> bool {
        self.joints.iter().any(|(h, _, _, a)| *h == handle && *a)
    }
    fn joint_user_data(&self, handle: JointHandle) -> u64 {
        self.joints
            .iter()
            .find(|(h, _, _, _)| *h == handle)
            .map(|j| j.1)
            .unwrap_or(0)
    }
    fn get_joint_state(&self, handle: JointHandle) -> JointState {
        self.joints
            .iter()
            .find(|(h, _, _, _)| *h == handle)
            .map(|j| j.2)
            .unwrap_or_default()
    }
    fn set_joint_enabled(&mut self, handle: JointHandle, enabled: bool) {
        if let Some(j) = self.joints.iter_mut().find(|(h, _, _, _)| *h == handle) {
            j.2.enabled = enabled;
        }
    }
}

#[test]
fn snapshot_capture_restore_sorted_and_skips_missing() {
    let mut world = FakeWorld::default();
    world.add_body(
        77,
        BodyState {
            position: Vec3::new(1.0, 2.0, 3.0),
            linear_velocity: Vec3::new(0.0, -5.0, 0.0),
            active: true,
            ..BodyState::default()
        },
    );
    world.add_body(
        12,
        BodyState {
            position: Vec3::new(-1.0, 0.0, 0.0),
            active: false,
            ..BodyState::default()
        },
    );
    world.add_joint(
        55,
        JointState {
            enabled: false,
            ..JointState::default()
        },
    );
    let snap = PhysicsSnapshot::capture(&world);
    assert_eq!(snap.bodies.len(), 2);
    assert_eq!(snap.bodies[0].user_data, 12, "sorted by user_data");
    assert_eq!(snap.joints.len(), 1);
    // Mutate world, restore.
    world.bodies[0].2.position = Vec3::zero();
    world.bodies[0].2.linear_velocity = Vec3::zero();
    world.joints[0].2.enabled = true;
    let restored = snap.restore(&mut world);
    assert_eq!(restored, 2);
    assert!((world.bodies[0].2.position - Vec3::new(1.0, 2.0, 3.0)).length() < 1e-6);
    assert!(!world.joints[0].2.enabled);
    // Missing body skipped, others restored.
    let mut world2 = FakeWorld::default();
    world2.add_body(12, BodyState::default());
    assert_eq!(snap.restore(&mut world2), 1);
}

#[test]
fn fracture_slab_conserves_mass_and_hierarchy() {
    let params = FractureGenerationParams {
        half_extents: Vec3::new(0.5, 0.5, 0.5),
        seed: 42,
        chunk_budget: 8,
        density: 1000.0,
        ..FractureGenerationParams::default()
    };
    let result = generate_fracture(&params);
    assert!(result.ok, "{}", result.error);
    let asset = &result.asset;
    assert_eq!(asset.roots().len(), 8);
    assert!(
        (asset.total_mass - 1000.0).abs() < 1e-3,
        "{}",
        asset.total_mass
    );
    assert!(asset.hash != 0);
    // Deterministic.
    let again = generate_fracture(&params);
    assert_eq!(again.asset.hash, asset.hash);
    let different = generate_fracture(&FractureGenerationParams { seed: 43, ..params });
    assert_ne!(different.asset.hash, asset.hash);
    // Hierarchy: children partition parents.
    let params2 = FractureGenerationParams {
        hierarchy_children: 2,
        hierarchy_levels: 2,
        chunk_budget: 32,
        ..params
    };
    let hier = generate_fracture(&params2);
    assert!(hier.ok, "{}", hier.error);
    let mut checked = 0;
    for chunk in &hier.asset.chunks {
        if chunk.parent != K_NO_CHUNK_PARENT {
            let parent = hier.asset.chunk_by_id(chunk.parent).expect("parent");
            let child_sum: f32 = hier
                .asset
                .children_of(parent.id)
                .iter()
                .map(|c| c.mass)
                .sum();
            if checked == 0
                || hier.asset.chunk_by_id(chunk.parent).unwrap().id
                    != hier.asset.chunks[checked - 1].parent
            {
                assert!(
                    (child_sum - parent.mass).abs() < 1e-3,
                    "parent {} sum {child_sum} vs {}",
                    parent.id,
                    parent.mass
                );
            }
            checked += 1;
        }
    }
    assert!(checked > 0);
    assert!(hier.asset.max_depth >= 1);
    // Invalid params rejected.
    assert!(
        !generate_fracture(&FractureGenerationParams {
            half_extents: Vec3::zero(),
            ..params
        })
        .ok
    );
    assert!(
        !generate_fracture(&FractureGenerationParams {
            density: -1.0,
            ..params
        })
        .ok
    );
}

#[test]
fn fracture_voronoi_cells_are_valid() {
    let params = FractureGenerationParams {
        half_extents: Vec3::new(0.5, 0.5, 0.5),
        seed: 7,
        chunk_budget: 8,
        density: 500.0,
        pattern: FracturePattern::Voronoi,
        ..FractureGenerationParams::default()
    };
    let result = generate_fracture(&params);
    assert!(result.ok, "{}", result.error);
    let asset = &result.asset;
    assert!(!asset.chunks.is_empty());
    assert!(asset.chunks.len() <= 32);
    assert!(
        (asset.total_mass - 500.0).abs() < 1.0,
        "{}",
        asset.total_mass
    );
    assert!(asset.chunks.iter().all(|c| c.mass > 0.0));
    assert!(asset.chunks.iter().all(|c| !c.hull_points.is_empty()));
    let mut copy = asset.clone();
    assert!(validate_fracture_structure(&mut copy).is_ok());
}

#[test]
fn fracture_json_load_and_reject_bad_mass_partition() {
    let json = r#"{
      "format": "whale.fracture", "version": 1, "name": "crate", "break_threshold": 50,
      "chunks": [
        {"id": 0, "position": [0,0,0], "half_extents": [0.5,0.5,0.5], "mass": 10},
        {"id": 1, "parent": 0, "position": [-0.25,0,0], "half_extents": [0.25,0.5,0.5], "mass": 4},
        {"id": 2, "parent": 0, "position": [0.25,0,0], "half_extents": [0.25,0.5,0.5], "mass": 6}
      ]}"#;
    let asset = load_fracture_asset(json).expect("load");
    assert_eq!(asset.name, "crate");
    assert_eq!(asset.root_count, 1);
    assert_eq!(asset.max_depth, 1);
    assert!(asset.hash != 0);
    assert_eq!(asset.hash, fracture_asset_hash(&asset));
    // Bad partition.
    let bad = json.replace("\"mass\": 6", "\"mass\": 9");
    assert!(load_fracture_asset(&bad).is_err());
    // Points-derived extents.
    let pts = r#"{"name":"hull","chunks":[{"mass":2,"points":[[0,0,0],[1,0,0],[0,1,0],[0,0,1]]}]}"#;
    let asset2 = load_fracture_asset(pts).expect("points load");
    assert!((asset2.chunks[0].half_extents.x - 0.5).abs() < 1e-6);
    // Forward parent reference rejected.
    let fwd = r#"{"chunks":[{"id":0,"parent":1,"mass":1},{"id":1,"mass":1}]}"#;
    assert!(load_fracture_asset(fwd).is_err());
}

#[test]
fn destruction_damage_radial_and_eviction() {
    let settings = DestructibleSettings {
        impact_threshold: 10.0,
        damage_per_impulse: 2.0,
        ..DestructibleSettings::default()
    };
    assert_eq!(settings.damage_from_impulse(5.0), 0.0);
    assert!((settings.damage_from_impulse(20.0) - 20.0).abs() < 1e-6);
    assert_eq!(settings.effective_health(80.0), 80.0);
    assert_eq!(settings.effective_health(0.0), 0.0);
    assert_eq!(
        DestructibleSettings {
            health: 5.0,
            ..settings
        }
        .effective_health(80.0),
        5.0
    );

    let field = RadialField {
        center: Vec3::zero(),
        radius: 10.0,
        impulse: 100.0,
        ..RadialField::default()
    };
    assert!((field.falloff_at(Vec3::zero()) - 1.0).abs() < 1e-6);
    assert!((field.falloff_at(Vec3::new(5.0, 0.0, 0.0)) - 0.25).abs() < 1e-6);
    assert_eq!(field.falloff_at(Vec3::new(20.0, 0.0, 0.0)), 0.0);
    assert!((field.impulse_at(Vec3::zero()) - 100.0).abs() < 1e-4);
    let up_field = RadialField {
        upward_bias: 1.0,
        ..field
    };
    assert!(up_field.direction_at(Vec3::new(10.0, 0.0, 0.0)).y > 0.99);

    let candidates = [(5u64, 10.0f32), (2, 30.0), (9, 1.0)];
    assert_eq!(
        pick_eviction(&candidates, DebrisEvictionPolicy::OldestFirst),
        Some(2)
    );
    assert_eq!(
        pick_eviction(&candidates, DebrisEvictionPolicy::SmallestFirst),
        Some(9)
    );
    assert_eq!(pick_eviction(&[], DebrisEvictionPolicy::OldestFirst), None);

    let mut comp = DestructibleComponent::default();
    assert!(!comp.apply_damage(50.0));
    assert!(comp.apply_damage(60.0));
    assert!(comp.request_break);
    comp.reset_runtime();
    assert!(!comp.broken && comp.debris_count == 0 && comp.health == 0.0);
    // Vehicle defaults sanity.
    let body = default_vehicle_body();
    assert_eq!(body.mass, 900.0);
    assert!((body.center_of_mass_offset.y + 0.45).abs() < 1e-6);
    let vehicle = default_wheeled_vehicle();
    assert_eq!(vehicle.wheels.len(), 4);
    assert_eq!(vehicle.differentials.len(), 2);
    assert!(vehicle.wheels[0].max_steer_angle_deg > 0.0);
    assert_eq!(vehicle.wheels[2].max_steer_angle_deg, 0.0);
    assert_eq!(vehicle.effective_differentials().len(), 2);
}
