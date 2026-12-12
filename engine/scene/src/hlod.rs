//! HLOD proxy building + handoff, ported from `Hlod.h/.cpp`: deterministic
//! XZ cell binning (64 m near / 256 m far tiers), union bounds, parent
//! links, then per-frame complementary fade weights with hysteresis and
//! optional nearest-point distance measurement. Fade/engaged state is
//! preserved across `set_scene` rebuilds when proxy identity matches.

use crate::math::{Aabb, Vec3};
use std::collections::{BTreeMap, HashMap};

pub const K_INVALID_HLOD_ID: u32 = 0xFFFF_FFFF;
const OPACITY_EPSILON: f32 = 1e-4;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct HlodSourceItem {
    pub id: u32,
    pub entity: u32,
    pub mesh: u32,
    pub material: u32,
    pub bounds: Aabb,
    pub dynamic: bool,
}
#[derive(Clone, Debug, PartialEq)]
pub struct HlodCollisionShape {
    pub bounds: Aabb,
    pub layer: u32,
    pub enabled: bool,
}
impl Default for HlodCollisionShape {
    fn default() -> Self {
        Self {
            bounds: Aabb::default(),
            layer: 0,
            enabled: true,
        }
    }
}
#[derive(Clone, Debug, PartialEq)]
pub struct HlodProxy {
    pub id: u32,
    pub level: u32,
    pub bounds: Aabb,
    pub mesh: u32,
    pub material: u32,
    pub transition_distance: f32,
    pub parent: u32,
    pub sources: Vec<u32>,
    pub collision: HlodCollisionShape,
    pub resident: bool,
}
impl Default for HlodProxy {
    fn default() -> Self {
        Self {
            id: 0,
            level: 0,
            bounds: Aabb::default(),
            mesh: 0,
            material: 0,
            transition_distance: 64.0,
            parent: K_INVALID_HLOD_ID,
            sources: Vec::new(),
            collision: HlodCollisionShape::default(),
            resident: false,
        }
    }
}

pub trait IHlodProxyProvider {
    fn proxies(&self) -> &[HlodProxy];
    fn proxy_resident(&self, _proxy_id: u32) -> bool {
        true
    }
}

#[derive(Clone, Copy, Debug)]
pub struct HlodBuildSettings {
    pub near_cell_size: f32,
    pub far_cell_size: f32,
    pub near_transition_distance: f32,
    pub far_transition_distance: f32,
    pub min_sources_per_proxy: u32,
    pub include_dynamic: bool,
}
impl Default for HlodBuildSettings {
    fn default() -> Self {
        Self {
            near_cell_size: 64.0,
            far_cell_size: 256.0,
            near_transition_distance: 64.0,
            far_transition_distance: 256.0,
            min_sources_per_proxy: 1,
            include_dynamic: false,
        }
    }
}

fn aabb_center(b: &Aabb) -> Vec3 {
    Vec3::new(
        (b.min.x + b.max.x) * 0.5,
        (b.min.y + b.max.y) * 0.5,
        (b.min.z + b.max.z) * 0.5,
    )
}
fn aabb_expand_into(target: &mut Aabb, source: &Aabb) {
    if !target.is_valid() {
        *target = *source;
        return;
    }
    target.min = target.min.component_min(source.min);
    target.max = target.max.component_max(source.max);
}
fn cell_index(coordinate: f32, cell_size: f32) -> i32 {
    let cell_size = if cell_size > 0.0 { cell_size } else { 1.0 };
    let scaled = coordinate / cell_size;
    if !scaled.is_finite() {
        return 0;
    }
    scaled.floor() as i32
}
fn approach(current: f32, target: f32, max_delta: f32) -> f32 {
    if max_delta.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) || current == target {
        return target;
    }
    if target > current {
        target.min(current + max_delta)
    } else {
        target.max(current - max_delta)
    }
}
fn cluster_distance(bounds: &Aabb, camera: Vec3) -> f32 {
    if !bounds.is_valid() {
        return 0.0;
    }
    aabb_center(bounds).distance(camera)
}
fn nearest_cluster_distance(bounds: &Aabb, camera: Vec3) -> f32 {
    if !bounds.is_valid() {
        return 0.0;
    }
    let nearest = Vec3::new(
        camera.x.clamp(bounds.min.x, bounds.max.x),
        camera.y.clamp(bounds.min.y, bounds.max.y),
        camera.z.clamp(bounds.min.z, bounds.max.z),
    );
    nearest.distance(camera)
}
fn update_engaged(
    engaged: bool,
    distance: f32,
    enter_distance: f32,
    release_fraction: f32,
) -> bool {
    let clamped = release_fraction.clamp(0.0, 0.99);
    let release_distance = enter_distance * (1.0 - clamped);
    if !engaged {
        distance >= enter_distance
    } else {
        distance > release_distance
    }
}
fn fade_step(dt: f32, fade_duration: f32) -> f32 {
    if fade_duration.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return 1.0;
    }
    dt.clamp(0.0, fade_duration) / fade_duration
}

#[derive(Clone, Default)]
struct CellBucket {
    bounds: Aabb,
    sources: Vec<u32>,
    far_key: (i32, i32),
}
fn make_proxy(id: u32, level: u32, bucket: &CellBucket, transition_distance: f32) -> HlodProxy {
    HlodProxy {
        id,
        level,
        bounds: bucket.bounds,
        transition_distance,
        sources: bucket.sources.clone(),
        collision: HlodCollisionShape {
            bounds: bucket.bounds,
            layer: level,
            enabled: bucket.bounds.is_valid(),
        },
        ..Default::default()
    }
}

pub fn build_hlod_proxies(
    sources: &[HlodSourceItem],
    settings: &HlodBuildSettings,
) -> Vec<HlodProxy> {
    let near_size = if settings.near_cell_size > 0.0 {
        settings.near_cell_size
    } else {
        64.0
    };
    let far_size = if settings.far_cell_size >= near_size {
        settings.far_cell_size
    } else {
        near_size
    };
    let min_sources = settings.min_sources_per_proxy.max(1);
    let mut near_buckets: BTreeMap<(i32, i32), CellBucket> = BTreeMap::new();
    let mut far_buckets: BTreeMap<(i32, i32), CellBucket> = BTreeMap::new();
    for source in sources {
        if source.dynamic && !settings.include_dynamic {
            continue;
        }
        if !source.bounds.is_valid() {
            continue;
        }
        let center = aabb_center(&source.bounds);
        let near_key = (
            cell_index(center.x, near_size),
            cell_index(center.z, near_size),
        );
        let far_key = (
            cell_index(center.x, far_size),
            cell_index(center.z, far_size),
        );
        {
            let bucket = near_buckets.entry(near_key).or_default();
            aabb_expand_into(&mut bucket.bounds, &source.bounds);
            bucket.sources.push(source.id);
            bucket.far_key = far_key;
        }
        {
            let bucket = far_buckets.entry(far_key).or_default();
            aabb_expand_into(&mut bucket.bounds, &source.bounds);
            bucket.sources.push(source.id);
            bucket.far_key = far_key;
        }
    }
    let mut near_proxies: Vec<HlodProxy> = Vec::new();
    let mut near_keys: Vec<(i32, i32)> = Vec::new();
    let mut next_id = 0u32;
    for (key, bucket) in &near_buckets {
        if bucket.sources.len() < min_sources as usize {
            continue;
        }
        near_proxies.push(make_proxy(
            next_id,
            0,
            bucket,
            settings.near_transition_distance,
        ));
        near_keys.push(*key);
        next_id += 1;
    }
    let mut far_proxies: Vec<HlodProxy> = Vec::new();
    let mut far_ids: HashMap<(i32, i32), u32> = HashMap::new();
    for (key, bucket) in &far_buckets {
        if bucket.sources.len() < min_sources as usize {
            continue;
        }
        far_proxies.push(make_proxy(
            next_id,
            1,
            bucket,
            settings.far_transition_distance,
        ));
        far_ids.insert(*key, next_id);
        next_id += 1;
    }
    for (index, proxy) in near_proxies.iter_mut().enumerate() {
        if let Some(bucket) = near_buckets.get(&near_keys[index]) {
            if let Some(&far_id) = far_ids.get(&bucket.far_key) {
                proxy.parent = far_id;
            }
        }
    }
    let mut result = near_proxies;
    result.extend(far_proxies);
    result
}

#[derive(Clone, Copy, Debug)]
pub struct HlodSwitchSettings {
    pub fade_duration: f32,
    pub release_fraction: f32,
}
impl Default for HlodSwitchSettings {
    fn default() -> Self {
        Self {
            fade_duration: 0.1,
            release_fraction: 0.1,
        }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum HlodTransitionMeasure {
    #[default]
    Centre,
    NearestPoint,
}

#[derive(Clone, Debug, Default)]
pub struct HlodDraw {
    pub proxy: bool,
    pub id: u32,
    pub entity: u32,
    pub mesh: u32,
    pub material: u32,
    pub bounds: Aabb,
    pub opacity: f32,
    pub level: u32,
}
#[derive(Clone, Debug, Default)]
pub struct HlodCollisionDraw {
    pub proxy_id: u32,
    pub bounds: Aabb,
    pub layer: u32,
    pub opacity: f32,
    pub level: u32,
    pub sources: Vec<u32>,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct HlodStats {
    pub source_items: u32,
    pub rendered_sources: u32,
    pub rendered_near: u32,
    pub rendered_far: u32,
    pub drawables: u32,
}
#[derive(Clone, Debug, Default)]
pub struct HlodFrame {
    pub draws: Vec<HlodDraw>,
    pub collisions: Vec<HlodCollisionDraw>,
    pub stats: HlodStats,
    pub frame: u64,
}

#[derive(Clone, Debug)]
struct ProxyIdentity {
    level: u32,
    minimum: Vec3,
    maximum: Vec3,
    sources: Vec<u32>,
}

#[derive(Clone, Debug, Default)]
pub struct HlodHandoff {
    sources: Vec<HlodSourceItem>,
    proxies: Vec<HlodProxy>,
    source_near: Vec<u32>,
    source_far: Vec<u32>,
    parent_index: Vec<u32>,
    resident: Vec<bool>,
    engaged: Vec<bool>,
    weight: Vec<f32>,
    source_by_id: HashMap<u32, u32>,
    proxy_by_id: HashMap<u32, u32>,
    switch_settings: HlodSwitchSettings,
    measure: HlodTransitionMeasure,
    frame: HlodFrame,
    valid: bool,
}
impl HlodHandoff {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self) {
        *self = Self::default();
    }
    pub fn set_switch_settings(&mut self, settings: HlodSwitchSettings) {
        self.switch_settings.fade_duration = settings.fade_duration.max(0.0);
        self.switch_settings.release_fraction = settings.release_fraction.clamp(0.0, 0.99);
    }
    pub fn set_transition_measure(&mut self, measure: HlodTransitionMeasure) {
        self.measure = measure;
    }
    pub fn transition_measure(&self) -> HlodTransitionMeasure {
        self.measure
    }
    fn clear_frame(&mut self) {
        self.frame.draws.clear();
        self.frame.collisions.clear();
        self.frame.stats = HlodStats {
            source_items: self.sources.len() as u32,
            ..Default::default()
        };
    }
    pub fn set_scene(&mut self, sources: &[HlodSourceItem], proxies: &[HlodProxy]) -> bool {
        // Preserve fade state for proxies whose identity survives the rebuild.
        let mut previous_identity: HashMap<u32, ProxyIdentity> = HashMap::new();
        let mut previous_weight: HashMap<u32, f32> = HashMap::new();
        let mut previous_engaged: std::collections::HashSet<u32> = Default::default();
        for (index, proxy) in self.proxies.iter().enumerate() {
            let mut sorted = proxy.sources.clone();
            sorted.sort();
            previous_identity.insert(
                proxy.id,
                ProxyIdentity {
                    level: proxy.level,
                    minimum: proxy.bounds.min,
                    maximum: proxy.bounds.max,
                    sources: sorted,
                },
            );
            previous_weight.insert(proxy.id, self.weight.get(index).copied().unwrap_or(0.0));
            if self.engaged.get(index).copied().unwrap_or(false) {
                previous_engaged.insert(proxy.id);
            }
        }
        let preserved_measure = self.measure;
        let preserved_settings = self.switch_settings;
        self.reset();
        self.measure = preserved_measure;
        self.switch_settings = preserved_settings;

        for (index, source) in sources.iter().enumerate() {
            if self.source_by_id.insert(source.id, index as u32).is_some() {
                self.reset();
                return false;
            }
        }
        self.sources = sources.to_vec();
        self.proxies = proxies.to_vec();
        self.source_near = vec![K_INVALID_HLOD_ID; sources.len()];
        self.source_far = vec![K_INVALID_HLOD_ID; sources.len()];
        self.parent_index = vec![K_INVALID_HLOD_ID; proxies.len()];
        self.resident = vec![false; proxies.len()];
        self.engaged = vec![false; proxies.len()];
        self.weight = vec![0.0; proxies.len()];
        for (index, proxy) in proxies.iter().enumerate() {
            if proxy.level > 1 {
                self.reset();
                return false;
            }
            if self.proxy_by_id.insert(proxy.id, index as u32).is_some() {
                self.reset();
                return false;
            }
        }
        for (proxy_index, proxy) in self.proxies.clone().iter().enumerate() {
            self.resident[proxy_index] = proxy.resident;
            let mut identity_sources = proxy.sources.clone();
            identity_sources.sort();
            let identity = ProxyIdentity {
                level: proxy.level,
                minimum: proxy.bounds.min,
                maximum: proxy.bounds.max,
                sources: identity_sources,
            };
            if previous_identity.get(&proxy.id) == Some(&identity) {
                self.weight[proxy_index] = previous_weight.get(&proxy.id).copied().unwrap_or(0.0);
                self.engaged[proxy_index] = previous_engaged.contains(&proxy.id);
            }
            if proxy.level == 0 && proxy.parent != K_INVALID_HLOD_ID {
                let Some(&parent_slot) = self.proxy_by_id.get(&proxy.parent) else {
                    self.reset();
                    return false;
                };
                if self.proxies[parent_slot as usize].level != 1 {
                    self.reset();
                    return false;
                }
                self.parent_index[proxy_index] = parent_slot;
            }
            for &source_id in &proxy.sources {
                let Some(&source_index) = self.source_by_id.get(&source_id) else {
                    self.reset();
                    return false;
                };
                let slot = if proxy.level == 0 {
                    &mut self.source_near
                } else {
                    &mut self.source_far
                };
                if slot[source_index as usize] != K_INVALID_HLOD_ID {
                    self.reset();
                    return false;
                }
                slot[source_index as usize] = proxy_index as u32;
            }
        }
        self.valid = true;
        self.clear_frame();
        true
    }
    pub fn set_scene_with_provider(
        &mut self,
        sources: &[HlodSourceItem],
        provider: &dyn IHlodProxyProvider,
    ) -> bool {
        let proxies: Vec<HlodProxy> = provider.proxies().to_vec();
        if !self.set_scene(sources, &proxies) {
            return false;
        }
        for proxy in &mut self.proxies {
            proxy.resident = proxy.resident || provider.proxy_resident(proxy.id);
        }
        for index in 0..self.proxies.len() {
            self.resident[index] = self.proxies[index].resident;
        }
        true
    }
    pub fn set_proxy_resident(&mut self, proxy_id: u32, resident: bool) -> bool {
        let Some(&idx) = self.proxy_by_id.get(&proxy_id) else {
            return false;
        };
        if !self.valid {
            return false;
        }
        self.resident[idx as usize] = resident;
        self.proxies[idx as usize].resident = resident;
        true
    }
    pub fn update(&mut self, camera_position: Vec3, dt: f32) {
        self.clear_frame();
        if !self.valid {
            return;
        }
        let step = fade_step(dt, self.switch_settings.fade_duration);
        for index in 0..self.proxies.len() {
            let proxy = self.proxies[index].clone();
            let distance = match self.measure {
                HlodTransitionMeasure::Centre => cluster_distance(&proxy.bounds, camera_position),
                HlodTransitionMeasure::NearestPoint => {
                    nearest_cluster_distance(&proxy.bounds, camera_position)
                }
            };
            self.engaged[index] = update_engaged(
                self.engaged[index],
                distance,
                proxy.transition_distance,
                self.switch_settings.release_fraction,
            );
            let target = if self.resident[index] && self.engaged[index] {
                1.0
            } else {
                0.0
            };
            self.weight[index] = approach(self.weight[index], target, step);
        }
        let mut source_opacity = vec![1.0f32; self.sources.len()];
        let mut near_opacity = vec![0.0f32; self.proxies.len()];
        for (index, proxy_ref) in self.proxies.iter().enumerate() {
            let proxy = proxy_ref.clone();
            if proxy.level != 0 {
                continue;
            }
            let near_weight = self.weight[index];
            near_opacity[index] = near_weight;
            for &source_id in &proxy.sources {
                if let Some(&si) = self.source_by_id.get(&source_id) {
                    source_opacity[si as usize] = 1.0 - near_weight;
                }
            }
            let parent = self.parent_index[index];
            if parent != K_INVALID_HLOD_ID {
                let remaining = 1.0 - self.weight[parent as usize];
                near_opacity[index] *= remaining;
                for &source_id in &proxy.sources {
                    if let Some(&si) = self.source_by_id.get(&source_id) {
                        source_opacity[si as usize] *= remaining;
                    }
                }
            }
        }
        for (opacity_slot, (&near_slot, &far_slot)) in source_opacity
            .iter_mut()
            .zip(self.source_near.iter().zip(self.source_far.iter()))
        {
            if near_slot != K_INVALID_HLOD_ID {
                continue;
            }
            *opacity_slot = if far_slot == K_INVALID_HLOD_ID {
                1.0
            } else {
                1.0 - self.weight[far_slot as usize]
            };
        }
        for (source, &opacity) in self.sources.clone().iter().zip(source_opacity.iter()) {
            if opacity <= OPACITY_EPSILON {
                continue;
            }
            self.frame.draws.push(HlodDraw {
                proxy: false,
                id: source.id,
                entity: source.entity,
                mesh: source.mesh,
                material: source.material,
                bounds: source.bounds,
                opacity,
                level: 0,
            });
        }
        for (proxy_ref, (&near_op, &weight)) in self
            .proxies
            .iter()
            .zip(near_opacity.iter().zip(self.weight.iter()))
        {
            let proxy = proxy_ref.clone();
            let opacity = if proxy.level == 0 { near_op } else { weight };
            if opacity <= OPACITY_EPSILON {
                continue;
            }
            self.frame.draws.push(HlodDraw {
                proxy: true,
                id: proxy.id,
                entity: 0,
                mesh: proxy.mesh,
                material: proxy.material,
                bounds: proxy.bounds,
                opacity,
                level: if proxy.level == 0 { 1 } else { 2 },
            });
        }
        for (proxy_ref, (&near_op, &weight)) in self
            .proxies
            .iter()
            .zip(near_opacity.iter().zip(self.weight.iter()))
        {
            let proxy = proxy_ref.clone();
            if !proxy.collision.enabled {
                continue;
            }
            let opacity = if proxy.level == 0 { near_op } else { weight };
            if opacity < 0.5 {
                continue;
            }
            self.frame.collisions.push(HlodCollisionDraw {
                proxy_id: proxy.id,
                bounds: proxy.collision.bounds,
                layer: proxy.collision.layer,
                opacity,
                level: if proxy.level == 0 { 1 } else { 2 },
                sources: proxy.sources.clone(),
            });
        }
        for draw in &self.frame.draws {
            if draw.proxy {
                if draw.level == 1 {
                    self.frame.stats.rendered_near += 1;
                } else {
                    self.frame.stats.rendered_far += 1;
                }
            } else {
                self.frame.stats.rendered_sources += 1;
            }
        }
        self.frame.stats.source_items = self.sources.len() as u32;
        self.frame.stats.drawables = self.frame.draws.len() as u32;
        self.frame.frame += 1;
    }
    pub fn frame(&self) -> &HlodFrame {
        &self.frame
    }
    pub fn proxy_count(&self) -> u32 {
        self.proxies.len() as u32
    }
    pub fn valid(&self) -> bool {
        self.valid
    }
    pub fn proxy_weight(&self, proxy_id: u32) -> f32 {
        if !self.valid {
            return 0.0;
        }
        self.proxy_by_id
            .get(&proxy_id)
            .map(|&i| self.weight[i as usize])
            .unwrap_or(0.0)
    }
}

impl PartialEq for ProxyIdentity {
    fn eq(&self, other: &Self) -> bool {
        self.level == other.level
            && self.minimum.x == other.minimum.x
            && self.minimum.y == other.minimum.y
            && self.minimum.z == other.minimum.z
            && self.maximum.x == other.maximum.x
            && self.maximum.y == other.maximum.y
            && self.maximum.z == other.maximum.z
            && self.sources == other.sources
    }
}
