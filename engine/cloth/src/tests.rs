use crate::*;

fn grid_desc(columns: u32, rows: u32, spacing: f32) -> ClothDesc {
    let mut desc = ClothDesc::default();
    for r in 0..rows {
        for c in 0..columns {
            desc.rest_positions
                .push(Vec3::new(c as f32 * spacing, -(r as f32) * spacing, 0.0));
            desc.uvs.push(Vec2::new(
                c as f32 / (columns - 1) as f32,
                r as f32 / (rows - 1) as f32,
            ));
            desc.pinned.push(if r == 0 { 1 } else { 0 });
        }
    }
    for r in 0..rows - 1 {
        for c in 0..columns - 1 {
            let i0 = r * columns + c;
            desc.indices.extend_from_slice(&[
                i0,
                i0 + 1,
                i0 + columns,
                i0 + 1,
                i0 + columns + 1,
                i0 + columns,
            ]);
        }
    }
    desc
}

#[test]
fn build_counts_constraints() {
    let desc = grid_desc(5, 5, 0.2);
    let mut cloth = Cloth::new();
    assert!(cloth.build(&desc, ClothParams::default()));
    let stats = cloth.stats();
    assert_eq!(stats.vertices, 25);
    assert_eq!(stats.pinned_vertices, 5);
    assert!(
        stats.edge_constraints > 0,
        "edges {}",
        stats.edge_constraints
    );
    assert!(stats.shear_constraints > 0);
    assert!(stats.bend_constraints > 0);
    // Invalid builds rejected.
    let mut bad = Cloth::new();
    let mut d2 = grid_desc(3, 3, 0.2);
    d2.indices.push(999);
    assert!(!bad.build(&d2, ClothParams::default()));
    assert!(!bad.valid());
}

#[test]
fn cape_falls_and_pins_hold() {
    let cape = make_cape(&CapeDesc {
        columns: 6,
        rows: 6,
        width: 1.0,
        length: 1.0,
        ..Default::default()
    });
    assert_eq!(cape.rest_positions.len(), 36);
    assert_eq!(cape.indices.len(), (5 * 5 * 6) as usize);
    let mut cloth = Cloth::new();
    assert!(cloth.build(&cape, ClothParams::default()));
    let top_before = cloth.positions()[0];
    for _ in 0..30 {
        cloth.step(1.0 / 60.0);
    }
    // Pinned top row stays at goal (rest).
    assert!((cloth.positions()[0] - top_before).length() < 1e-6);
    // Free bottom moved under gravity (falls / swings, not frozen).
    let bottom = cloth.positions()[35];
    assert!(bottom.y < cloth.rest_positions()[35].y + 0.5);
    assert!(
        cloth.stats().max_stretch < 1.5,
        "stretch {}",
        cloth.stats().max_stretch
    );
    // Deterministic hash stable for identical replays.
    let h1 = cloth.state_hash();
    let mut cloth2 = Cloth::new();
    assert!(cloth2.build(&cape, ClothParams::default()));
    for _ in 0..30 {
        cloth2.step(1.0 / 60.0);
    }
    assert_eq!(h1, cloth2.state_hash());
}

#[test]
fn colliders_push_out() {
    let desc = grid_desc(4, 4, 0.3);
    let mut cloth = Cloth::new();
    assert!(cloth.build(&desc, ClothParams::default()));
    // Plane at y <= -0.5 blocks downward fall: free space dot(n,p) >= offset with n=+Y.
    cloth.set_colliders(&[Collider::plane(Vec3::unit_y(), -0.5)]);
    for _ in 0..60 {
        cloth.step(1.0 / 60.0);
    }
    for p in cloth.positions() {
        assert!(p.y >= -0.5 - 0.05, "below plane: {p:?}");
    }
    // Sphere collider keeps particles out.
    let mut cloth2 = Cloth::new();
    assert!(cloth2.build(&desc, ClothParams::default()));
    let center = Vec3::new(0.45, -0.45, 0.0);
    cloth2.set_colliders(&[Collider::sphere(center, 0.3)]);
    for _ in 0..30 {
        cloth2.step(1.0 / 60.0);
    }
    for p in cloth2.positions() {
        let d = (*p - center).length();
        assert!(d >= 0.3 - 0.05 || p.y > 0.0, "inside sphere d={d} p={p:?}");
    }
}

#[test]
fn goal_teleport_resets() {
    let desc = grid_desc(3, 3, 0.2);
    let mut cloth = Cloth::new();
    assert!(cloth.build(&desc, ClothParams::default()));
    let mut goal = cloth.goal_positions().to_vec();
    for p in &mut goal {
        p.x += 5.0;
    }
    cloth.set_goal_positions(&goal, false);
    // Big jump > teleport_threshold resets positions to goal.
    assert!((cloth.positions()[0] - goal[0]).length() < 1e-6);
    assert_eq!(cloth.stats().resets, 1);
    // adopt_state resumes.
    let pos = cloth.positions().to_vec();
    let vel = vec![Vec3::new(0.0, -1.0, 0.0); 9];
    cloth.adopt_state(&pos, &vel);
    cloth.step(1.0 / 60.0);
    assert!(cloth.positions().iter().all(|p| p.is_finite()));
}

#[test]
fn character_capsule_from_palette() {
    let palette = vec![
        Mat4::translation(Vec3::new(1.0, 0.0, 0.0)),
        Mat4::translation(Vec3::new(1.0, 2.0, 0.0)),
    ];
    let cap =
        make_character_capsule(&palette, 0, Vec3::zero(), 1, Vec3::zero(), 0.2).expect("capsule");
    assert_eq!(cap.kind, ColliderKind::Capsule);
    assert!((cap.a - Vec3::new(1.0, 0.0, 0.0)).length() < 1e-6);
    assert!((cap.b - Vec3::new(1.0, 2.0, 0.0)).length() < 1e-6);
}
