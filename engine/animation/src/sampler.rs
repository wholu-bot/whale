//! Sampler, ported from `Sampler.cpp`: wrap time, sample one track
//! (step/linear slerp/cubic Hermite), sample a clip into a bind-reset pose.

use crate::math::{Quat, Transform, Vec4, clamp};
use crate::pose::Pose;
use crate::skeleton::{Clip, Interpolation, K_INVALID_BONE, Skeleton, Track, TrackPath};

pub fn wrap_clip_time(time: f32, duration: f32, loop_: bool) -> f32 {
    if !(duration > 0.0) || !time.is_finite() {
        return 0.0;
    }
    if loop_ {
        let mut w = time % duration;
        if w < 0.0 {
            w += duration;
        }
        w
    } else {
        clamp(time, 0.0, duration)
    }
}

fn value_index(track: &Track, key: usize) -> usize {
    if track.interpolation == Interpolation::Cubic {
        key * 3 + 1
    } else {
        key
    }
}
fn track_value(track: &Track, key: usize) -> Vec4 {
    track
        .values
        .get(value_index(track, key))
        .copied()
        .unwrap_or_default()
}
fn cubic_element(track: &Track, key: usize, offset: usize) -> Vec4 {
    track
        .values
        .get(key * 3 + offset)
        .copied()
        .unwrap_or_default()
}
fn hermite(v0: Vec4, out0: Vec4, v1: Vec4, in1: Vec4, u: f32, dt: f32) -> Vec4 {
    let u2 = u * u;
    let u3 = u2 * u;
    let h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    let h10 = u3 - 2.0 * u2 + u;
    let h01 = -2.0 * u3 + 3.0 * u2;
    let h11 = u3 - u2;
    Vec4::new(
        h00 * v0.x + h10 * dt * out0.x + h01 * v1.x + h11 * dt * in1.x,
        h00 * v0.y + h10 * dt * out0.y + h01 * v1.y + h11 * dt * in1.y,
        h00 * v0.z + h10 * dt * out0.z + h01 * v1.z + h11 * dt * in1.z,
        h00 * v0.w + h10 * dt * out0.w + h01 * v1.w + h11 * dt * in1.w,
    )
}

pub fn sample_track(track: &Track, time: f32) -> Vec4 {
    let count = track.times.len();
    if count == 0 || track.values.is_empty() {
        return Vec4::default();
    }
    if count == 1 || time <= track.times[0] {
        return track_value(track, 0);
    }
    if time >= track.times[count - 1] {
        return track_value(track, count - 1);
    }
    let next = track.times.partition_point(|&t| t <= time);
    let key = next.saturating_sub(1);
    if key + 1 >= count {
        return track_value(track, count - 1);
    }
    let (t0, t1) = (track.times[key], track.times[key + 1]);
    let dt = t1 - t0;
    if !(dt > 0.0) {
        return track_value(track, key + 1);
    }
    let u = clamp((time - t0) / dt, 0.0, 1.0);
    match track.interpolation {
        Interpolation::Step => track_value(track, key),
        Interpolation::Cubic => {
            let v0 = cubic_element(track, key, 1);
            let out0 = cubic_element(track, key, 2);
            let in1 = cubic_element(track, key + 1, 0);
            let v1 = cubic_element(track, key + 1, 1);
            let result = hermite(v0, out0, v1, in1, u, dt);
            if track.path == TrackPath::Rotation {
                let r = Quat::new(result.x, result.y, result.z, result.w).normalized();
                Vec4::new(r.x, r.y, r.z, r.w)
            } else {
                result
            }
        }
        Interpolation::Linear => {
            let a = track_value(track, key);
            let b = track_value(track, key + 1);
            if track.path == TrackPath::Rotation {
                let r = Quat::slerp(
                    Quat::new(a.x, a.y, a.z, a.w).normalized(),
                    Quat::new(b.x, b.y, b.z, b.w).normalized(),
                    u,
                );
                Vec4::new(r.x, r.y, r.z, r.w)
            } else {
                Vec4::new(
                    a.x + (b.x - a.x) * u,
                    a.y + (b.y - a.y) * u,
                    a.z + (b.z - a.z) * u,
                    0.0,
                )
            }
        }
    }
}

fn apply_value(t: &mut Transform, path: TrackPath, v: Vec4) {
    match path {
        TrackPath::Translation => t.position = v.xyz(),
        TrackPath::Rotation => {
            let r = Quat::new(v.x, v.y, v.z, v.w);
            t.rotation = if r.length_squared() > 0.0 {
                r.normalized()
            } else {
                Quat::identity()
            };
        }
        TrackPath::Scale => t.scale = v.xyz(),
    }
}

/// Samples every track into `pose` (caller resets to bind first).
/// Time is clamped into [0, duration] unconditionally, like the C++.
pub fn sample_clip(clip: &Clip, time: f32, pose: &mut Pose) {
    let clamped = wrap_clip_time(time, clip.duration, false);
    for track in &clip.tracks {
        if track.bone == K_INVALID_BONE || track.bone as usize >= pose.local.len() {
            continue;
        }
        let v = sample_track(track, clamped);
        apply_value(&mut pose.local[track.bone as usize], track.path, v);
    }
}

pub fn sample_root(clip: &Clip, skeleton: &Skeleton, time: f32) -> Transform {
    if clip.root_bone == K_INVALID_BONE || clip.root_bone as usize >= skeleton.bone_count() {
        return Transform::default();
    }
    let mut result = skeleton.bones[clip.root_bone as usize].bind_local;
    let clamped = wrap_clip_time(time, clip.duration, false);
    for track in &clip.tracks {
        if track.bone != clip.root_bone {
            continue;
        }
        let v = sample_track(track, clamped);
        apply_value(&mut result, track.path, v);
    }
    result
}

pub fn sample_clip_pose(clip: &Clip, skeleton: &Skeleton, time: f32) -> Pose {
    let mut p = Pose::from_bind(skeleton);
    sample_clip(clip, time, &mut p);
    p
}
