//! Scene-owned component payload codecs, ported from
//! `ComponentRegistry.cpp` (Transform, Name, Renderable, tags, Decal,
//! BehaviorTree). Audio/Joint/Nav/Destructible codecs live with their
//! owning modules and are not registered here; unknown sections are
//! skipped by the loaders like the C++.
//!
//! Payload layouts are byte-identical to the C++: finite-only loads,
//! sanitized (non-finite -> 0) saves.

use crate::binary::{BinaryReader, BinaryWriter};
use crate::components::{
    BehaviorTreeComponent, DecalComponent, HiddenTag, NameComponent, RenderableComponent,
    TransformComponent, VisibleTag,
};
use crate::math::{Mat4, Vec2, Vec3, Vec4};
use crate::registry::{CompLoadFn, CompSaveFn, ComponentRegistry, FromSerial, ToSerial};
use std::any::Any;

fn sanitize(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
}
fn wf(w: &mut BinaryWriter, v: f32) {
    w.write_f32(sanitize(v));
}
fn rf(r: &mut BinaryReader) -> Option<f32> {
    let v = r.read_f32()?;
    if v.is_finite() { Some(v) } else { None }
}
fn wv3(w: &mut BinaryWriter, v: Vec3) {
    wf(w, v.x);
    wf(w, v.y);
    wf(w, v.z);
}
fn rv3(r: &mut BinaryReader) -> Option<Vec3> {
    Some(Vec3::new(rf(r)?, rf(r)?, rf(r)?))
}
fn read_string_payload(r: &mut BinaryReader, payload_size: u32) -> Option<String> {
    if payload_size < 4 {
        return None;
    }
    let len = r.read_u32()? as usize;
    if len > payload_size as usize - 4 {
        return None;
    }
    let bytes = r.read_bytes(len)?;
    if bytes.contains(&0) {
        return None;
    }
    String::from_utf8(bytes.to_vec()).ok()
}

// ---- Transform ----
fn save_transform(value: &dyn Any, w: &mut BinaryWriter, _to_serial: ToSerial) {
    let t = value
        .downcast_ref::<TransformComponent>()
        .expect("TransformComponent");
    wf(w, t.local.position.x);
    wf(w, t.local.position.y);
    wf(w, t.local.position.z);
    wf(w, t.local.rotation.x);
    wf(w, t.local.rotation.y);
    wf(w, t.local.rotation.z);
    wf(w, t.local.rotation.w);
    wf(w, t.local.scale.x);
    wf(w, t.local.scale.y);
    wf(w, t.local.scale.z);
}
fn load_transform(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size != 40 {
        return false;
    }
    let out = value
        .downcast_mut::<TransformComponent>()
        .expect("TransformComponent");
    let mut local = crate::math::Transform::default();
    let ok = (|| {
        local.position = rv3(r)?;
        local.rotation = crate::math::Quat::new(rf(r)?, rf(r)?, rf(r)?, rf(r)?);
        local.scale = rv3(r)?;
        Some(())
    })();
    if ok.is_none() || !r.at_end() {
        return false;
    }
    out.local = local;
    out.local_matrix = local.matrix();
    out.local_dirty = false;
    out.world_dirty = true;
    true
}

// ---- Name ----
fn save_name(value: &dyn Any, w: &mut BinaryWriter, _to_serial: ToSerial) {
    let n = value
        .downcast_ref::<NameComponent>()
        .expect("NameComponent");
    w.write_string(&n.name);
}
fn load_name(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    match read_string_payload(r, payload_size) {
        Some(s) if r.at_end() => {
            value
                .downcast_mut::<NameComponent>()
                .expect("NameComponent")
                .name = s;
            true
        }
        _ => false,
    }
}

// ---- Tags ----
fn save_tag(_value: &dyn Any, _w: &mut BinaryWriter, _to_serial: ToSerial) {}
fn load_tag(
    _r: &mut BinaryReader,
    payload_size: u32,
    _value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    payload_size == 0
}

// ---- BehaviorTree ----
fn save_behavior_tree(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let b = value
        .downcast_ref::<BehaviorTreeComponent>()
        .expect("BehaviorTreeComponent");
    w.write_u64(b.tree_asset_id);
    w.write_u8(b.enabled as u8);
}
fn load_behavior_tree(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size < 9 {
        return false;
    }
    let out = value
        .downcast_mut::<BehaviorTreeComponent>()
        .expect("BehaviorTreeComponent");
    *out = BehaviorTreeComponent::default();
    let Some(id) = r.read_u64() else { return false };
    let Some(enabled) = r.read_u8() else {
        return false;
    };
    out.tree_asset_id = id;
    out.enabled = enabled != 0;
    true
}

// ---- Renderable ----
fn save_renderable(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let v = value
        .downcast_ref::<RenderableComponent>()
        .expect("RenderableComponent");
    w.write_u32(v.mesh);
    w.write_u32(v.material);
    wf(w, v.bounds.min.x);
    wf(w, v.bounds.min.y);
    wf(w, v.bounds.min.z);
    wf(w, v.bounds.max.x);
    wf(w, v.bounds.max.y);
    wf(w, v.bounds.max.z);
    w.write_u32(v.flags);
}
fn load_renderable(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size != 36 {
        return false;
    }
    let (Some(mesh), Some(material)) = (r.read_u32(), r.read_u32()) else {
        return false;
    };
    let parsed = (|| {
        Some(RenderableComponent {
            mesh,
            material,
            bounds: crate::math::Aabb {
                min: rv3(r)?,
                max: rv3(r)?,
            },
            flags: r.read_u32()?,
        })
    })();
    match parsed {
        Some(p) if r.at_end() => {
            *value
                .downcast_mut::<RenderableComponent>()
                .expect("RenderableComponent") = p;
            true
        }
        _ => false,
    }
}

// ---- Decal ----
fn save_decal(value: &dyn Any, w: &mut BinaryWriter, _t: ToSerial) {
    let d = value
        .downcast_ref::<DecalComponent>()
        .expect("DecalComponent");
    wv3(w, d.size);
    w.write_u32(d.volume);
    wf(w, d.tint.x);
    wf(w, d.tint.y);
    wf(w, d.tint.z);
    wf(w, d.tint.w);
    wf(w, d.atlas_offset.x);
    wf(w, d.atlas_offset.y);
    wf(w, d.atlas_scale.x);
    wf(w, d.atlas_scale.y);
    wf(w, d.roughness);
    wf(w, d.metallic);
    wf(w, d.normal_strength);
    wf(w, d.max_distance);
    wf(w, d.fade_distance);
    w.write_u32(d.sort_order);
    w.write_u8(d.visible as u8);
}
fn load_decal(
    r: &mut BinaryReader,
    payload_size: u32,
    value: &mut dyn Any,
    _ctx: FromSerial,
) -> bool {
    if payload_size != 73 {
        return false;
    }
    let parsed = (|| {
        Some(DecalComponent {
            size: rv3(r)?,
            volume: r.read_u32()?,
            tint: Vec4::new(rf(r)?, rf(r)?, rf(r)?, rf(r)?),
            atlas_offset: Vec2::new(rf(r)?, rf(r)?),
            atlas_scale: Vec2::new(rf(r)?, rf(r)?),
            roughness: rf(r)?,
            metallic: rf(r)?,
            normal_strength: rf(r)?,
            max_distance: rf(r)?,
            fade_distance: rf(r)?,
            sort_order: r.read_u32()?,
            visible: r.read_u8()? != 0,
        })
    })();
    match parsed {
        Some(d) if r.at_end() && d.volume <= 1 => {
            *value
                .downcast_mut::<DecalComponent>()
                .expect("DecalComponent") = d;
            true
        }
        _ => false,
    }
}

pub fn register_scene_components(registry: &mut ComponentRegistry) {
    let save_t: CompSaveFn = save_transform;
    let load_t: CompLoadFn = load_transform;
    registry.register::<TransformComponent>("TransformComponent", 1, false, save_t, load_t);
    registry.register::<NameComponent>("NameComponent", 1, false, save_name, load_name);
    registry.register::<RenderableComponent>(
        "RenderableComponent",
        1,
        false,
        save_renderable,
        load_renderable,
    );
    registry.register::<VisibleTag>("VisibleTag", 1, true, save_tag, load_tag);
    registry.register::<HiddenTag>("HiddenTag", 1, true, save_tag, load_tag);
    registry.register::<BehaviorTreeComponent>(
        "BehaviorTreeComponent",
        1,
        false,
        save_behavior_tree,
        load_behavior_tree,
    );
    registry.register::<DecalComponent>("DecalComponent", 1, false, save_decal, load_decal);
    crate::extra_components::register_extra_components(registry);
    let _ = Mat4::identity();
}
