//! Streaming sources: points of interest the Mosaic loads around.
//! Game code updates their transforms; the grid converts the authored
//! ranges in metres to cell radii.

use crate::math::Vec3;
use crate::mosaic::CellGrid;

#[derive(Clone, Debug, PartialEq)]
pub struct StreamingFocus {
    pub name: String,
    pub position: Vec3,
    pub velocity: Vec3,
    /// Position extrapolated by the configured prediction window. Load
    /// requests and priority sort use this point; the unload hysteresis
    /// still uses the current position so a fast actor cannot leave
    /// geometry behind.
    pub predicted: Vec3,
    pub load_radius: i32,
    pub unload_radius: i32,
    pub hlod_radius: i32,
    pub active: bool,
}
impl Default for StreamingFocus {
    fn default() -> Self {
        Self {
            name: String::new(),
            position: Vec3::zero(),
            velocity: Vec3::zero(),
            predicted: Vec3::zero(),
            load_radius: 2,
            unload_radius: 3,
            hlod_radius: 4,
            active: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum StreamingSourceKind {
    PlayerController = 0,
    Mosaic = 1,
    #[default]
    Custom = 2,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StreamingSourceConfig {
    /// Authored range in metres around the source. The controller
    /// default is a 640 m full-detail ring; the partition source is
    /// wider (a long view).
    pub load_range_m: f32,
    pub unload_range_m: f32,
    pub hlod_range_m: f32,
    /// Velocity look-ahead in seconds. 0 disables prediction.
    pub prediction_seconds: f32,
    /// Prediction distance cap. A teleport or a bad velocity cannot
    /// pull the streaming ring further than this in one update.
    pub max_prediction_distance_m: f32,
    /// Explicit cell radii override the range-derived values when >= 0.
    pub load_radius_override: i32,
    pub unload_radius_override: i32,
    pub hlod_radius_override: i32,
}
impl Default for StreamingSourceConfig {
    fn default() -> Self {
        Self {
            load_range_m: 640.0,
            unload_range_m: 896.0,
            hlod_range_m: 1152.0,
            prediction_seconds: 0.75,
            max_prediction_distance_m: 512.0,
            load_radius_override: -1,
            unload_radius_override: -1,
            hlod_radius_override: -1,
        }
    }
}

fn finite_non_negative(value: f32) -> f32 {
    if value.is_finite() && value > 0.0 {
        value
    } else {
        0.0
    }
}

fn normalize_velocity(velocity: Vec3) -> Vec3 {
    let finite = |value: f32| {
        if value.is_finite() {
            value
        } else {
            0.0
        }
    };
    Vec3::new(finite(velocity.x), finite(velocity.y), finite(velocity.z))
}

/// Converts an authored range in metres to a Chebyshev cell radius.
/// Includes the prediction distance so the look-ahead region is already
/// resident; rounds up to cover a partially covered cell.
pub fn streaming_radius_for_range(range_m: f32, prediction_distance_m: f32, cell_size_m: f32) -> i32 {
    let cell = if cell_size_m > 0.0 { cell_size_m } else { 256.0 };
    let total = finite_non_negative(range_m) + finite_non_negative(prediction_distance_m);
    if total <= 0.0 {
        return 0;
    }
    let cells = (total / cell).ceil();
    if cells >= 4096.0 {
        return 4096;
    }
    cells as i32
}

/// One point of interest the Mosaic loads around.
pub trait StreamingSource: Send + Sync {
    fn name(&self) -> &str;
    fn kind(&self) -> StreamingSourceKind;
    fn active(&self) -> bool;
    fn set_active(&mut self, active: bool);
    fn set_position(&mut self, position: Vec3);
    fn set_velocity(&mut self, velocity: Vec3);
    fn set_transform(&mut self, position: Vec3, velocity: Vec3) {
        self.set_position(position);
        self.set_velocity(velocity);
    }
    fn position(&self) -> Vec3;
    fn velocity(&self) -> Vec3;
    fn config(&self) -> &StreamingSourceConfig;
    fn set_config(&mut self, config: StreamingSourceConfig);

    /// Builds the focus for one update. `dt` is accepted so a future
    /// revision can smooth velocity; the current implementation keeps
    /// the caller's velocity and only uses it for the look-ahead.
    fn focus(&self, grid: &CellGrid, dt: f32) -> StreamingFocus;
}

/// Player controller source: position + velocity of the possessed pawn.
/// A Mosaic streaming source uses the same machinery with a wider
/// authored range; the distinction is visible to the editor panel and
/// tools.
pub struct PredictedStreamingSource {
    name: String,
    kind: StreamingSourceKind,
    config: StreamingSourceConfig,
    position: Vec3,
    velocity: Vec3,
    active: bool,
}

impl PredictedStreamingSource {
    pub fn new(name: String, kind: StreamingSourceKind, config: StreamingSourceConfig) -> Self {
        let mut source = Self {
            name,
            kind,
            config: StreamingSourceConfig::default(),
            position: Vec3::zero(),
            velocity: Vec3::zero(),
            active: true,
        };
        source.set_config(config);
        source
    }
}

impl StreamingSource for PredictedStreamingSource {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> StreamingSourceKind {
        self.kind
    }
    fn active(&self) -> bool {
        self.active
    }
    fn set_active(&mut self, active: bool) {
        self.active = active;
    }
    fn set_position(&mut self, position: Vec3) {
        self.position = position;
    }
    fn set_velocity(&mut self, velocity: Vec3) {
        self.velocity = velocity;
    }
    fn set_transform(&mut self, position: Vec3, velocity: Vec3) {
        self.position = position;
        self.velocity = velocity;
    }
    fn position(&self) -> Vec3 {
        self.position
    }
    fn velocity(&self) -> Vec3 {
        self.velocity
    }
    fn config(&self) -> &StreamingSourceConfig {
        &self.config
    }
    fn set_config(&mut self, config: StreamingSourceConfig) {
        let mut config = config;
        config.load_range_m = finite_non_negative(config.load_range_m);
        config.unload_range_m =
            finite_non_negative(config.unload_range_m).max(config.load_range_m);
        config.hlod_range_m = finite_non_negative(config.hlod_range_m).max(config.unload_range_m);
        config.prediction_seconds = config.prediction_seconds.clamp(0.0, 2.0);
        config.max_prediction_distance_m = finite_non_negative(config.max_prediction_distance_m);
        if config.load_radius_override >= 0 {
            config.unload_radius_override =
                config.unload_radius_override.max(config.load_radius_override);
            config.hlod_radius_override =
                config.hlod_radius_override.max(config.unload_radius_override);
        }
        self.config = config;
    }

    fn focus(&self, grid: &CellGrid, _dt: f32) -> StreamingFocus {
        let mut result = StreamingFocus {
            name: self.name.clone(),
            position: self.position,
            velocity: normalize_velocity(self.velocity),
            active: self.active,
            ..StreamingFocus::default()
        };

        let mut prediction_distance = 0.0f32;
        if self.config.prediction_seconds > 0.0 {
            let speed = result.velocity.length();
            prediction_distance = speed * self.config.prediction_seconds;
            if self.config.max_prediction_distance_m > 0.0 {
                prediction_distance = prediction_distance.min(self.config.max_prediction_distance_m);
            }
        }
        let direction = if result.velocity.length_squared() > 0.0 {
            result.velocity * (1.0 / result.velocity.length())
        } else {
            Vec3::zero()
        };
        result.predicted = result.position + direction * prediction_distance;

        let cell_size = grid.cell_size();
        if self.config.load_radius_override >= 0 {
            result.load_radius = self.config.load_radius_override;
            result.unload_radius = result.load_radius.max(self.config.unload_radius_override);
            result.hlod_radius = result.unload_radius.max(self.config.hlod_radius_override);
        } else {
            result.load_radius = streaming_radius_for_range(
                self.config.load_range_m,
                prediction_distance,
                cell_size,
            );
            result.unload_radius = streaming_radius_for_range(
                self.config.unload_range_m,
                prediction_distance,
                cell_size,
            )
            .max(result.load_radius);
            result.hlod_radius = streaming_radius_for_range(
                self.config.hlod_range_m,
                prediction_distance,
                cell_size,
            )
            .max(result.unload_radius);
        }
        if !self.active {
            result.load_radius = 0;
        }
        result
    }
}

/// Convenience factory names keep call sites readable and make the
/// source kind explicit in logs and the editor panel.
pub fn make_player_controller_source(name: String) -> PredictedStreamingSource {
    let config = StreamingSourceConfig {
        load_range_m: 640.0,
        unload_range_m: 896.0,
        hlod_range_m: 1152.0,
        ..StreamingSourceConfig::default()
    };
    PredictedStreamingSource::new(name, StreamingSourceKind::PlayerController, config)
}

pub fn make_mosaic_source(name: String) -> PredictedStreamingSource {
    let config = StreamingSourceConfig {
        load_range_m: 1024.0,
        unload_range_m: 1280.0,
        hlod_range_m: 1792.0,
        prediction_seconds: 1.0,
        max_prediction_distance_m: 768.0,
        ..StreamingSourceConfig::default()
    };
    PredictedStreamingSource::new(name, StreamingSourceKind::Mosaic, config)
}

/// Owns the active source list. Mosaic consumes the gathered focuses;
/// the manager itself is main-thread only.
#[derive(Default)]
pub struct StreamingSourceManager {
    sources: Vec<Box<dyn StreamingSource>>,
}

impl StreamingSourceManager {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add(&mut self, source: Box<dyn StreamingSource>) {
        self.sources.push(source);
    }
    pub fn remove(&mut self, name: &str) -> bool {
        let Some(at) = self.sources.iter().position(|source| source.name() == name) else {
            return false;
        };
        self.sources.remove(at);
        true
    }
    pub fn clear(&mut self) {
        self.sources.clear();
    }
    pub fn sources(&self) -> &[Box<dyn StreamingSource>] {
        &self.sources
    }
    pub fn find(&mut self, name: &str) -> Option<&mut (dyn StreamingSource + 'static)> {
        self.sources
            .iter_mut()
            .find(|source| source.name() == name)
            .map(|source| source.as_mut() as &mut (dyn StreamingSource + 'static))
    }
    pub fn gather(&self, grid: &CellGrid, dt: f32) -> Vec<StreamingFocus> {
        self.sources
            .iter()
            .filter(|source| source.active())
            .map(|source| source.focus(grid, dt))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mosaic::{CellGrid, CellGridConfig};

    #[test]
    fn radius_for_range_rounds_up_and_caps() {
        assert_eq!(streaming_radius_for_range(640.0, 0.0, 256.0), 3);
        assert_eq!(streaming_radius_for_range(512.0, 0.0, 256.0), 2);
        assert_eq!(streaming_radius_for_range(0.0, 0.0, 256.0), 0);
        assert_eq!(streaming_radius_for_range(-5.0, -1.0, 256.0), 0);
        assert_eq!(streaming_radius_for_range(1.0e7, 0.0, 256.0), 4096);
    }

    #[test]
    fn predicted_focus_applies_prediction_and_overrides() {
        let grid = CellGrid::new(CellGridConfig::default());
        let mut source = make_player_controller_source("Player".to_string());
        assert_eq!(source.kind(), StreamingSourceKind::PlayerController);
        source.set_transform(Vec3::new(100.0, 0.0, 0.0), Vec3::new(100.0, 0.0, 0.0));
        let focus = source.focus(&grid, 0.016);
        // 100 m/s * 0.75 s prediction = 75 m ahead (under the 512 m cap).
        assert!((focus.predicted.x - 175.0).abs() < 1e-4);
        assert!(focus.load_radius >= 3);

        source.set_active(false);
        let focus = source.focus(&grid, 0.016);
        assert_eq!(focus.load_radius, 0);
        assert!(!focus.active);
    }

    #[test]
    fn manager_gather_skips_inactive() {
        let grid = CellGrid::new(CellGridConfig::default());
        let mut manager = StreamingSourceManager::new();
        let mut player = make_player_controller_source("Player".to_string());
        player.set_position(Vec3::new(10.0, 0.0, 0.0));
        manager.add(Box::new(player));
        let mut idle = make_mosaic_source("Mosaic".to_string());
        idle.set_active(false);
        manager.add(Box::new(idle));

        let focuses = manager.gather(&grid, 0.016);
        assert_eq!(focuses.len(), 1);
        assert_eq!(focuses[0].name, "Player");

        assert!(manager.find("Mosaic").is_some());
        assert!(manager.remove("Player"));
        assert!(!manager.remove("Player"));
        assert_eq!(manager.sources().len(), 1);
    }
}
