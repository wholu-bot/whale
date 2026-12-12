//! C ABI bridge for the pure shape-description helpers: cache-key
//! construction and analytic volume. `ShapeFactory::make_key` delegates
//! here when `WHALE_PHYSICS_RUST_BRIDGE` is enabled; the Jolt-backed
//! registry itself stays C++ (the engine's physics backend is Jolt by
//! design, only this glue/data logic is bridged). Every entry point is
//! wrapped in `catch_unwind`.

#![allow(unsafe_code)]

use crate::math::{Quat, Vec3};
use crate::shapes::ShapeRegistry;
use crate::types::{ShapeDesc, ShapeType};
use std::panic::{AssertUnwindSafe, catch_unwind};

/// Plain-data mirror of `ShapeDesc` crossing the bridge.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct WhalePhysicsShapeDescView {
    pub ty: u8,
    pub half_extents: [f32; 3],
    pub radius: f32,
    pub half_height: f32,
    pub offset: [f32; 3],
    pub rotation: [f32; 4],
    pub geometry: u64,
}

/// Plain-data mirror of `ShapeKey`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct WhalePhysicsShapeKeyView {
    pub ty: u8,
    pub geometry: u64,
    pub values: [i32; 12],
}

fn desc_from_view(view: &WhalePhysicsShapeDescView) -> Option<ShapeDesc> {
    let ty = match view.ty {
        0 => ShapeType::Box,
        1 => ShapeType::Sphere,
        2 => ShapeType::Capsule,
        3 => ShapeType::ConvexHull,
        4 => ShapeType::Mesh,
        _ => return None,
    };
    Some(ShapeDesc {
        ty,
        half_extents: Vec3::new(
            view.half_extents[0],
            view.half_extents[1],
            view.half_extents[2],
        ),
        radius: view.radius,
        half_height: view.half_height,
        offset: Vec3::new(view.offset[0], view.offset[1], view.offset[2]),
        rotation: Quat {
            x: view.rotation[0],
            y: view.rotation[1],
            z: view.rotation[2],
            w: view.rotation[3],
        },
        geometry: view.geometry,
    })
}

/// Builds the cache key for a shape description. Returns false without
/// touching `out` for a null view/out or an unknown type tag.
#[unsafe(no_mangle)]
pub extern "C" fn whale_physics_shape_make_key(
    view: *const WhalePhysicsShapeDescView,
    out: *mut WhalePhysicsShapeKeyView,
) -> bool {
    fn make_key_impl(
        view: *const WhalePhysicsShapeDescView,
        out: *mut WhalePhysicsShapeKeyView,
    ) -> bool {
        if view.is_null() || out.is_null() {
            return false;
        }
        // SAFETY: the caller passes a valid view and a writable key slot.
        let Some(desc) = desc_from_view(unsafe { &*view }) else {
            return false;
        };
        let key = ShapeRegistry::make_key(&desc);
        // SAFETY: `out` was checked non-null above.
        unsafe {
            *out = WhalePhysicsShapeKeyView {
                ty: key.ty,
                geometry: key.geometry,
                values: key.values,
            };
        }
        true
    }

    catch_unwind(AssertUnwindSafe(|| make_key_impl(view, out))).unwrap_or(false)
}

/// Analytic (registry-free) volume of a shape description; 0 for a null
/// view or unknown type tag. ConvexHull/Mesh report 0 here, exactly as
/// `ShapeDesc::analytic_volume` does in the port.
fn analytic_volume_impl(view: *const WhalePhysicsShapeDescView) -> f32 {
    if view.is_null() {
        return 0.0;
    }
    // SAFETY: the caller passes a valid view for the call duration.
    desc_from_view(unsafe { &*view }).map_or(0.0, |desc| desc.analytic_volume())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_physics_shape_analytic_volume(
    view: *const WhalePhysicsShapeDescView,
) -> f32 {
    catch_unwind(AssertUnwindSafe(|| analytic_volume_impl(view))).unwrap_or(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_view() -> WhalePhysicsShapeDescView {
        WhalePhysicsShapeDescView {
            ty: ShapeType::Box as u8,
            half_extents: [0.5, 0.25, 1.0],
            radius: 0.0,
            half_height: 0.0,
            offset: [0.0, 0.0, 0.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
            geometry: 7,
        }
    }

    #[test]
    fn make_key_and_volume_match_the_port() {
        let view = box_view();
        let desc = desc_from_view(&view).unwrap();
        let expected = ShapeRegistry::make_key(&desc);

        let mut key = WhalePhysicsShapeKeyView {
            ty: 0,
            geometry: 0,
            values: [0; 12],
        };
        assert!(whale_physics_shape_make_key(&view, &mut key));
        assert_eq!(key.ty, expected.ty);
        assert_eq!(key.geometry, expected.geometry);
        assert_eq!(key.values, expected.values);

        assert_eq!(
            whale_physics_shape_analytic_volume(&view),
            desc.analytic_volume()
        );
        assert_eq!(whale_physics_shape_analytic_volume(&view), 1.0);

        assert!(!whale_physics_shape_make_key(std::ptr::null(), &mut key));
        assert!(!whale_physics_shape_make_key(&view, std::ptr::null_mut()));
        let mut bad = box_view();
        bad.ty = 99;
        assert!(!whale_physics_shape_make_key(&bad, &mut key));
        assert_eq!(whale_physics_shape_analytic_volume(&bad), 0.0);
        assert_eq!(whale_physics_shape_analytic_volume(std::ptr::null()), 0.0);
    }
}
