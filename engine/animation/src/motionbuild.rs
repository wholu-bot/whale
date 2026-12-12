//! Motion build pipeline, ported from `MotionBuild.h/.cpp`: mirror map by
//! conventional name probing, mirrored clip resampling (YZ-plane reflection
//! with left/right bone swap), source-ordered bake with unique clip names,
//! tag/block-transition assignment and the deterministic JSON manifest.

use crate::math::{Quat, Transform, Vec3};
use crate::motion::{
    K_MOTION_SAMPLE_RATE, MotionBakeOptions, MotionDatabase, MotionSchema, bake_motion_database,
    motion_database_hash,
};
use crate::pose::{Pose, compose_global_transforms};
use crate::sampler::{sample_clip, wrap_clip_time};
use crate::skeleton::{Clip, K_INVALID_BONE, Skeleton, Track, TrackPath};
use std::collections::HashMap;

const MIRROR_SUFFIX: &str = ".mirror";

#[derive(Clone, Debug, Default)]
pub struct MotionMirrorMap {
    pub bone: Vec<u16>,
    pub paired_count: u32,
}
impl MotionMirrorMap {
    pub fn partner(&self, bone: u16) -> u16 {
        self.bone.get(bone as usize).copied().unwrap_or(bone)
    }
}

const MIRROR_BASES: &[&str] = &[
    "root",
    "pelvis",
    "hips",
    "spine",
    "spine1",
    "spine2",
    "chest",
    "neck",
    "head",
    "hand",
    "foot",
    "thigh",
    "calf",
    "shin",
    "upper_arm",
    "lower_arm",
    "forearm",
    "upperarm",
    "lowerarm",
    "shoulder",
    "clavicle",
    "toe",
    "ball",
    "ankle",
    "knee",
    "leg",
    "arm",
    "finger",
    "thumb",
    "eye",
];
const PATTERN_LEFT: [&str; 5] = ["_l", ".l", "_left", "left_", "Left"];
const PATTERN_RIGHT: [&str; 5] = ["_r", ".r", "_right", "right_", "Right"];

pub fn build_motion_mirror_map(skeleton: &Skeleton) -> MotionMirrorMap {
    let mut map = MotionMirrorMap {
        bone: (0..skeleton.bone_count() as u16).collect(),
        paired_count: 0,
    };
    if skeleton.is_empty() {
        return map;
    }
    for index in 0..skeleton.bone_count() as u16 {
        if map.bone[index as usize] != index {
            continue;
        }
        let bone_hash = skeleton.bones[index as usize].name_hash;
        let mut paired = false;
        for base in MIRROR_BASES {
            for pattern in 0..5 {
                if paired {
                    break;
                }
                let left = format!("{base}{}", PATTERN_LEFT[pattern]);
                if crate::skeleton::hash_name(&left) != bone_hash {
                    continue;
                }
                let right = format!("{base}{}", PATTERN_RIGHT[pattern]);
                let other = skeleton.find_bone(crate::skeleton::hash_name(&right));
                if other != K_INVALID_BONE && other != index {
                    map.bone[index as usize] = other;
                    map.bone[other as usize] = index;
                    map.paired_count += 1;
                    paired = true;
                }
            }
            if paired {
                break;
            }
        }
    }
    map
}

fn reflect_global(t: Transform) -> Transform {
    Transform {
        position: Vec3::new(-t.position.x, t.position.y, t.position.z),
        rotation: Quat::new(t.rotation.x, -t.rotation.y, -t.rotation.z, t.rotation.w),
        scale: t.scale,
    }
}
fn scale_safe(s: Vec3) -> bool {
    s.x.abs() > 1e-8 && s.y.abs() > 1e-8 && s.z.abs() > 1e-8
}
fn local_from_global(parent: Transform, child: Transform) -> Transform {
    let rotation = (parent.rotation.inverse() * child.rotation).normalized();
    let offset = child.position - parent.position;
    let scale = if scale_safe(parent.scale) {
        parent.scale
    } else {
        Vec3::one()
    };
    let rotated = parent.rotation.inverse().rotate(offset);
    Transform {
        position: Vec3::new(
            rotated.x / scale.x,
            rotated.y / scale.y,
            rotated.z / scale.z,
        ),
        rotation,
        scale: Vec3::new(
            child.scale.x / scale.x,
            child.scale.y / scale.y,
            child.scale.z / scale.z,
        ),
    }
}
fn clip_key_count(clip: &Clip, rate: f32) -> u32 {
    let duration = clip.duration.max(0.0);
    let exact = duration * rate;
    if clip.loop_ {
        (exact.round() as u32).max(1)
    } else {
        (exact.round() as u32 + 1).max(2)
    }
}

pub fn mirror_motion_clip(
    source: &Clip,
    skeleton: &Skeleton,
    map: &MotionMirrorMap,
) -> Result<Clip, String> {
    if skeleton.is_empty() {
        return Err("cannot mirror a clip without a skeleton".to_string());
    }
    if map.bone.len() != skeleton.bone_count() {
        return Err("mirror map does not match the skeleton".to_string());
    }
    let rate = K_MOTION_SAMPLE_RATE as f32;
    let duration = source.duration.max(0.0);
    let samples = clip_key_count(source, rate);
    let keys = if source.loop_ { samples + 1 } else { samples };
    let mut out = source.clone();
    out.tracks.clear();
    out.duration = duration;
    out.root_bone = map.partner(source.root_bone);

    let bone_count = skeleton.bone_count();
    let mut keyed: Vec<Transform> = vec![Transform::default(); keys as usize * bone_count];
    for key in 0..keys {
        let mut time = key as f32 / rate;
        if source.loop_ && key == samples {
            time = 0.0;
        }
        time = if source.loop_ {
            wrap_clip_time(time, duration, true)
        } else {
            time.clamp(0.0, duration)
        };
        let mut pose = Pose::from_bind(skeleton);
        sample_clip(source, time, &mut pose);
        let globals = compose_global_transforms(&pose, skeleton);
        let mut reflected: Vec<Transform> = vec![Transform::default(); bone_count];
        for bone in 0..bone_count {
            let target = map.partner(bone as u16) as usize;
            reflected[target] = reflect_global(globals[bone]);
        }
        for bone in 0..bone_count {
            let parent = skeleton.bones[bone].parent;
            let local = if parent == K_INVALID_BONE
                || (parent as usize) >= bone
                || !scale_safe(reflected[parent as usize].scale)
            {
                reflected[bone]
            } else {
                local_from_global(reflected[parent as usize], reflected[bone])
            };
            keyed[key as usize * bone_count + bone] = local;
        }
    }

    let last_time = duration;
    for bone in 0..bone_count as u16 {
        let bind = skeleton.bones[bone as usize].bind_local;
        let moved = (0..keys).any(|key| {
            let v = keyed[key as usize * bone_count + bone as usize];
            v.position != bind.position || v.rotation != bind.rotation || v.scale != bind.scale
        });
        if !moved {
            continue;
        }
        let mut tracks = [
            Track {
                bone,
                path: TrackPath::Translation,
                interpolation: crate::skeleton::Interpolation::Linear,
                ..Default::default()
            },
            Track {
                bone,
                path: TrackPath::Rotation,
                interpolation: crate::skeleton::Interpolation::Linear,
                ..Default::default()
            },
            Track {
                bone,
                path: TrackPath::Scale,
                interpolation: crate::skeleton::Interpolation::Linear,
                ..Default::default()
            },
        ];
        for key in 0..keys {
            let time = if key < samples {
                key as f32 / rate
            } else {
                last_time
            };
            let v = keyed[key as usize * bone_count + bone as usize];
            tracks[0].times.push(time);
            tracks[0].values.push(crate::math::Vec4::new(
                v.position.x,
                v.position.y,
                v.position.z,
                0.0,
            ));
            tracks[1].times.push(time);
            tracks[1].values.push(crate::math::Vec4::new(
                v.rotation.x,
                v.rotation.y,
                v.rotation.z,
                v.rotation.w,
            ));
            tracks[2].times.push(time);
            tracks[2]
                .values
                .push(crate::math::Vec4::new(v.scale.x, v.scale.y, v.scale.z, 0.0));
        }
        out.tracks.extend(tracks);
    }
    Ok(out)
}

#[derive(Clone, Debug, Default)]
pub struct MotionClipSource {
    pub clip: Clip,
    pub path: String,
    pub tag_mask: u32,
    pub mirror: bool,
    pub block_transition: bool,
}

#[derive(Clone, Debug, Default)]
pub struct MotionManifestGroup {
    pub kind: String,
    pub dimensions: u32,
    pub user_weight: f32,
    pub normalization_weight: f32,
}
#[derive(Clone, Debug, Default)]
pub struct MotionManifestAsset {
    pub name: String,
    pub path: String,
    pub tag_mask: u32,
    pub mirrored: bool,
    pub looping: bool,
    pub block_transition: bool,
    pub duration: f32,
    pub speed: f32,
    pub first_pose: u32,
    pub pose_count: u32,
    pub name_hash: u32,
    pub clip: u16,
}
#[derive(Clone, Debug, Default)]
pub struct MotionBuildManifest {
    pub format_version: u32,
    pub sample_rate: u16,
    pub skeleton_hash: u32,
    pub schema_hash: u32,
    pub baker_hash: u32,
    pub database_hash: u64,
    pub dimension_count: u32,
    pub pose_count: u32,
    pub asset_count: u32,
    pub unique_value_count: u32,
    pub mirrored_asset_count: u32,
    pub sum_weights: f32,
    pub kd_tree: bool,
    pub groups: Vec<MotionManifestGroup>,
    pub assets: Vec<MotionManifestAsset>,
}

pub struct MotionBuildResult {
    pub ok: bool,
    pub error: String,
    pub database: MotionDatabase,
    pub clips: Vec<Clip>,
    pub manifest: MotionBuildManifest,
    pub manifest_text: String,
    pub bake_ms: f64,
}
impl Default for MotionBuildResult {
    fn default() -> Self {
        Self {
            ok: false,
            error: String::new(),
            database: MotionDatabase::default(),
            clips: Vec::new(),
            manifest: MotionBuildManifest::default(),
            manifest_text: String::new(),
            bake_ms: 0.0,
        }
    }
}

fn unique_name(
    base: &str,
    owner: u32,
    reserved: &HashMap<String, u32>,
    assigned: &mut HashMap<String, u32>,
) -> String {
    let base = if base.is_empty() { "clip" } else { base };
    let available = |candidate: &str, assigned: &HashMap<String, u32>| {
        if assigned.contains_key(candidate) {
            return false;
        }
        match reserved.get(candidate) {
            None => true,
            Some(&o) => o == owner,
        }
    };
    let mut candidate = base.to_string();
    let mut suffix = 2u32;
    while !available(&candidate, assigned) {
        candidate = format!("{base}#{suffix}");
        suffix += 1;
    }
    assigned.insert(candidate.clone(), owner);
    candidate
}

fn kind_name(kind: crate::motion::MotionFeatureKind) -> &'static str {
    match kind {
        crate::motion::MotionFeatureKind::Trajectory => "trajectory",
        crate::motion::MotionFeatureKind::Pose => "pose",
        crate::motion::MotionFeatureKind::Foot => "foot",
        crate::motion::MotionFeatureKind::Velocity => "velocity",
    }
}

pub fn bake_motion_database_from_sources(
    skeleton: &Skeleton,
    sources: &[MotionClipSource],
    schema: &MotionSchema,
    options: &MotionBakeOptions,
    write_manifest: bool,
) -> MotionBuildResult {
    let mut result = MotionBuildResult::default();
    if skeleton.is_empty() {
        result.error = "motion bake needs a non-empty skeleton".to_string();
        return result;
    }
    if sources.is_empty() {
        result.error = "motion bake needs at least one clip source".to_string();
        return result;
    }
    let mut order: Vec<usize> = (0..sources.len()).collect();
    order.sort_by(|&a, &b| {
        sources[a]
            .clip
            .name
            .cmp(&sources[b].clip.name)
            .then_with(|| sources[a].path.cmp(&sources[b].path))
            .then_with(|| sources[b].mirror.cmp(&sources[a].mirror))
            .then_with(|| a.cmp(&b))
    });
    let mirror_map = build_motion_mirror_map(skeleton);
    let mut used_names: HashMap<String, u32> = HashMap::new();
    let mut reserved_names: HashMap<String, u32> = HashMap::new();
    for (i, s) in sources.iter().enumerate() {
        if !s.clip.name.is_empty() {
            reserved_names
                .entry(s.clip.name.clone())
                .or_insert(i as u32);
        }
    }
    struct ExpandedMeta {
        source: usize,
        mirrored: bool,
    }
    let mut meta: Vec<ExpandedMeta> = Vec::new();
    for &source_index in &order {
        let source = &sources[source_index];
        let mut clip = source.clip.clone();
        clip.name = unique_name(
            &clip.name.clone(),
            source_index as u32,
            &reserved_names,
            &mut used_names,
        );
        result.clips.push(clip);
        meta.push(ExpandedMeta {
            source: source_index,
            mirrored: false,
        });
        if source.mirror {
            match mirror_motion_clip(&source.clip, skeleton, &mirror_map) {
                Ok(mut mirrored) => {
                    mirrored.name = unique_name(
                        &format!("{}{}", source.clip.name, MIRROR_SUFFIX),
                        source_index as u32,
                        &reserved_names,
                        &mut used_names,
                    );
                    result.clips.push(mirrored);
                    meta.push(ExpandedMeta {
                        source: source_index,
                        mirrored: true,
                    });
                }
                Err(e) => {
                    result.error = format!("mirror bake failed for '{}': {e}", source.clip.name);
                    return result;
                }
            }
        }
    }
    result.database = bake_motion_database(skeleton, &result.clips, schema, options);
    if !result.database.valid() {
        result.error = "motion bake failed".to_string();
        return result;
    }
    for asset in result.database.assets.iter_mut() {
        let Some(expanded) = meta.get(asset.clip as usize) else {
            result.error = "baked asset references an unknown clip".to_string();
            return result;
        };
        let source = &sources[expanded.source];
        asset.tag_mask = source.tag_mask
            | if expanded.mirrored {
                crate::motion::TAG_MIRROR
            } else {
                0
            };
        asset.block_transition = source.block_transition;
    }
    let dim = result.database.schema.dimension_count.max(1) as usize;
    result.manifest.format_version = 1;
    result.manifest.sample_rate = result.database.schema.sample_rate;
    result.manifest.skeleton_hash = result.database.skeleton_hash;
    result.manifest.schema_hash = result.database.schema.source_hash;
    result.manifest.baker_hash = result.database.baker_hash;
    result.manifest.database_hash = motion_database_hash(&result.database);
    result.manifest.dimension_count = result.database.schema.dimension_count;
    result.manifest.pose_count = result.database.pose_count();
    result.manifest.asset_count = result.database.assets.len() as u32;
    result.manifest.unique_value_count = (result.database.values.len() / dim) as u32;
    result.manifest.sum_weights = result.database.schema.sum_weights;
    result.manifest.kd_tree = !result.database.kd_nodes.is_empty();
    for feature in &result.database.schema.features.clone() {
        let kind = kind_name(feature.kind).to_string();
        let pos = result
            .manifest
            .groups
            .iter()
            .position(|g| g.kind == kind)
            .unwrap_or_else(|| {
                result.manifest.groups.push(MotionManifestGroup::default());
                result.manifest.groups.len() - 1
            });
        let group = &mut result.manifest.groups[pos];
        // kind string set on creation path below via insert if new.
        if group.kind.is_empty() {
            group.kind = kind;
        }
        group.dimensions += feature.component_count as u32;
        group.user_weight += feature.user_weight * feature.component_count as f32;
        let mut normalization = 0.0f32;
        for c in 0..feature.component_count as usize {
            normalization += result
                .database
                .schema
                .feature_weight
                .get(feature.dimension as usize + c)
                .copied()
                .unwrap_or(0.0);
        }
        group.normalization_weight += normalization;
    }
    for asset in &result.database.assets {
        let expanded = &meta[asset.clip as usize];
        let source = &sources[expanded.source];
        result.manifest.assets.push(MotionManifestAsset {
            name: result.clips[asset.clip as usize].name.clone(),
            path: source.path.clone(),
            tag_mask: asset.tag_mask,
            mirrored: expanded.mirrored,
            looping: asset.looping,
            block_transition: asset.block_transition,
            duration: asset.duration,
            speed: asset.speed,
            first_pose: asset.first_pose,
            pose_count: asset.pose_count,
            name_hash: asset.name_hash,
            clip: asset.clip,
        });
        if expanded.mirrored {
            result.manifest.mirrored_asset_count += 1;
        }
    }
    if write_manifest {
        result.manifest_text = encode_motion_manifest(&result.manifest);
    }
    result.ok = true;
    result
}

fn json_escape(text: &str) -> String {
    let mut out = String::new();
    for ch in text.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out
}
fn number(value: f32) -> String {
    if !value.is_finite() {
        "0.000000".to_string()
    } else {
        format!("{value:.6}")
    }
}

pub fn encode_motion_manifest(manifest: &MotionBuildManifest) -> String {
    let mut out = String::from("{\n");
    out.push_str(&format!(
        "  \"format_version\": {},\n",
        manifest.format_version
    ));
    out.push_str(&format!("  \"sample_rate\": {},\n", manifest.sample_rate));
    out.push_str(&format!(
        "  \"skeleton_hash\": \"{:#010x}\",\n",
        manifest.skeleton_hash
    ));
    out.push_str(&format!(
        "  \"schema_hash\": \"{:#010x}\",\n",
        manifest.schema_hash
    ));
    out.push_str(&format!(
        "  \"baker_hash\": \"{:#010x}\",\n",
        manifest.baker_hash
    ));
    out.push_str(&format!(
        "  \"database_hash\": \"{:#018x}\",\n",
        manifest.database_hash
    ));
    out.push_str(&format!(
        "  \"dimension_count\": {},\n",
        manifest.dimension_count
    ));
    out.push_str(&format!("  \"pose_count\": {},\n", manifest.pose_count));
    out.push_str(&format!("  \"asset_count\": {},\n", manifest.asset_count));
    out.push_str(&format!(
        "  \"unique_value_count\": {},\n",
        manifest.unique_value_count
    ));
    out.push_str(&format!(
        "  \"mirrored_asset_count\": {},\n",
        manifest.mirrored_asset_count
    ));
    out.push_str(&format!(
        "  \"sum_weights\": {},\n",
        number(manifest.sum_weights)
    ));
    out.push_str(&format!(
        "  \"kd_tree\": {},\n",
        if manifest.kd_tree { "true" } else { "false" }
    ));
    out.push_str("  \"groups\": [\n");
    for (i, group) in manifest.groups.iter().enumerate() {
        out.push_str(&format!(
            "    {{\"kind\": \"{}\", \"dimensions\": {}, \"user_weight\": {}, \"normalization_weight\": {}}}",
            json_escape(&group.kind),
            group.dimensions,
            number(group.user_weight),
            number(group.normalization_weight)
        ));
        out.push_str(if i + 1 == manifest.groups.len() {
            "\n"
        } else {
            ",\n"
        });
    }
    out.push_str("  ],\n");
    out.push_str("  \"assets\": [\n");
    for (i, asset) in manifest.assets.iter().enumerate() {
        out.push_str(&format!(
            "    {{\"name\": \"{}\", \"path\": \"{}\", \"clip\": {}, \"name_hash\": \"{:#010x}\", \"tags\": \"{}\", \"tag_mask\": {}, \"mirrored\": {}, \"looping\": {}, \"block_transition\": {}, \"duration\": {}, \"speed\": {}, \"first_pose\": {}, \"pose_count\": {}}}",
            json_escape(&asset.name),
            json_escape(&asset.path),
            asset.clip,
            asset.name_hash,
            crate::motion::motion_tag_list(asset.tag_mask),
            asset.tag_mask,
            asset.mirrored,
            asset.looping,
            asset.block_transition,
            number(asset.duration),
            number(asset.speed),
            asset.first_pose,
            asset.pose_count
        ));
        out.push_str(if i + 1 == manifest.assets.len() {
            "\n"
        } else {
            ",\n"
        });
    }
    out.push_str("  ]\n}\n");
    out
}

pub fn save_motion_manifest(path: &str, manifest: &MotionBuildManifest) -> Result<(), String> {
    std::fs::write(path, encode_motion_manifest(manifest))
        .map_err(|e| format!("failed to write motion manifest: {path}: {e}"))
}
pub fn motion_manifest_path(database_path: &str) -> String {
    format!("{database_path}.manifest.json")
}
