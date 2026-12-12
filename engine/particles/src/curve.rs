//! Curves, ported from `ParticleCurve.cpp`.

use crate::math::{Vec4, clamp, lerp};

const CURVE_EPSILON: f32 = 1e-6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurveInterpolation {
    Constant = 0,
    Linear = 1,
    Cubic = 2,
}
pub fn curve_interpolation_valid(i: CurveInterpolation) -> bool {
    matches!(
        i,
        CurveInterpolation::Constant | CurveInterpolation::Linear | CurveInterpolation::Cubic
    )
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScalarCurveKey {
    pub time: f32,
    pub value: f32,
    pub in_tangent: f32,
    pub out_tangent: f32,
}
impl Default for ScalarCurveKey {
    fn default() -> Self {
        Self {
            time: 0.0,
            value: 0.0,
            in_tangent: 0.0,
            out_tangent: 0.0,
        }
    }
}

fn find_segment_start_times(times: &[f32], time: f32) -> usize {
    if times.len() < 2 {
        return 0;
    }
    let next = times.partition_point(|&t| t <= time);
    if next == 0 {
        return 0;
    }
    let mut index = next - 1;
    if index + 1 >= times.len() {
        index = times.len() - 2;
    }
    index
}
fn hermite(v0: f32, m0: f32, v1: f32, m1: f32, t: f32, duration: f32) -> f32 {
    let t2 = t * t;
    let t3 = t2 * t;
    let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
    let h10 = t3 - 2.0 * t2 + t;
    let h01 = -2.0 * t3 + 3.0 * t2;
    let h11 = t3 - t2;
    h00 * v0 + h10 * duration * m0 + h01 * v1 + h11 * duration * m1
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ScalarCurve {
    pub keys: Vec<ScalarCurveKey>,
}
impl ScalarCurve {
    pub fn constant(value: f32) -> Self {
        Self {
            keys: vec![ScalarCurveKey {
                time: 0.0,
                value,
                in_tangent: 0.0,
                out_tangent: 0.0,
            }],
        }
    }
    pub fn eval(&self, normalized_life: f32) -> f32 {
        self.eval_interp(normalized_life, CurveInterpolation::Linear)
    }
    pub fn eval_interp(&self, normalized_life: f32, interpolation: CurveInterpolation) -> f32 {
        if self.keys.is_empty() {
            return 1.0;
        }
        if self.keys.len() == 1 {
            return self.keys[0].value;
        }
        let time = clamp(normalized_life, 0.0, 1.0);
        if time <= self.keys[0].time {
            return self.keys[0].value;
        }
        if time >= self.keys.last().unwrap().time {
            return self.keys.last().unwrap().value;
        }
        let times: Vec<f32> = self.keys.iter().map(|k| k.time).collect();
        let start = find_segment_start_times(&times, time);
        let (a, b) = (self.keys[start], self.keys[start + 1]);
        let duration = b.time - a.time;
        if duration <= CURVE_EPSILON {
            return b.value;
        }
        let local = clamp((time - a.time) / duration, 0.0, 1.0);
        match interpolation {
            CurveInterpolation::Constant => a.value,
            CurveInterpolation::Cubic => hermite(
                a.value,
                a.out_tangent,
                b.value,
                b.in_tangent,
                local,
                duration,
            ),
            CurveInterpolation::Linear => lerp(a.value, b.value, local),
        }
    }
    pub fn normalize(&mut self) {
        self.keys.sort_by(|a, b| {
            a.time
                .partial_cmp(&b.time)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut deduped: Vec<ScalarCurveKey> = Vec::new();
        for key in &self.keys {
            if let Some(last) = deduped.last_mut() {
                if (last.time - key.time).abs() <= CURVE_EPSILON {
                    *last = *key;
                    continue;
                }
            }
            deduped.push(*key);
        }
        self.keys = deduped;
    }
    pub fn valid(&self) -> Result<(), String> {
        let mut prev = -1.0f32;
        for (i, key) in self.keys.iter().enumerate() {
            for (label, v) in [
                ("curve key time", key.time),
                ("curve key value", key.value),
                ("curve key in tangent", key.in_tangent),
                ("curve key out tangent", key.out_tangent),
            ] {
                if !v.is_finite() {
                    return Err(format!("{label} must be finite"));
                }
            }
            if key.time < 0.0 || key.time > 1.0 {
                return Err(format!("curve key {i} time {} is outside [0, 1]", key.time));
            }
            if i > 0 && key.time <= prev {
                return Err(format!(
                    "curve key {i} time {} is not strictly increasing",
                    key.time
                ));
            }
            prev = key.time;
        }
        Ok(())
    }
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }
    pub fn len(&self) -> usize {
        self.keys.len()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColorKey {
    pub time: f32,
    pub color: Vec4,
}
impl Default for ColorKey {
    fn default() -> Self {
        Self {
            time: 0.0,
            color: Vec4::white(),
        }
    }
}
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ColorGradient {
    pub keys: Vec<ColorKey>,
}
impl ColorGradient {
    pub fn constant(color: Vec4) -> Self {
        Self {
            keys: vec![ColorKey { time: 0.0, color }],
        }
    }
    pub fn white() -> Self {
        Self::constant(Vec4::white())
    }
    pub fn eval(&self, normalized_life: f32) -> Vec4 {
        if self.keys.is_empty() {
            return Vec4::white();
        }
        if self.keys.len() == 1 {
            return self.keys[0].color;
        }
        let time = clamp(normalized_life, 0.0, 1.0);
        if time <= self.keys[0].time {
            return self.keys[0].color;
        }
        if time >= self.keys.last().unwrap().time {
            return self.keys.last().unwrap().color;
        }
        let times: Vec<f32> = self.keys.iter().map(|k| k.time).collect();
        let start = find_segment_start_times(&times, time);
        let (a, b) = (self.keys[start], self.keys[start + 1]);
        let duration = b.time - a.time;
        if duration <= CURVE_EPSILON {
            return b.color;
        }
        let local = clamp((time - a.time) / duration, 0.0, 1.0);
        Vec4::new(
            lerp(a.color.x, b.color.x, local),
            lerp(a.color.y, b.color.y, local),
            lerp(a.color.z, b.color.z, local),
            lerp(a.color.w, b.color.w, local),
        )
    }
    pub fn normalize(&mut self) {
        self.keys.sort_by(|a, b| {
            a.time
                .partial_cmp(&b.time)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut deduped: Vec<ColorKey> = Vec::new();
        for key in &self.keys {
            if let Some(last) = deduped.last_mut() {
                if (last.time - key.time).abs() <= CURVE_EPSILON {
                    *last = *key;
                    continue;
                }
            }
            deduped.push(*key);
        }
        self.keys = deduped;
    }
    pub fn valid(&self) -> Result<(), String> {
        let mut prev = -1.0f32;
        for (i, key) in self.keys.iter().enumerate() {
            if !key.time.is_finite()
                || !key.color.x.is_finite()
                || !key.color.y.is_finite()
                || !key.color.z.is_finite()
                || !key.color.w.is_finite()
            {
                return Err("colour key must be finite".to_string());
            }
            if key.time < 0.0 || key.time > 1.0 {
                return Err(format!("colour key {i} time is outside [0, 1]"));
            }
            if i > 0 && key.time <= prev {
                return Err(format!("colour key {i} time is not strictly increasing"));
            }
            prev = key.time;
        }
        Ok(())
    }
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }
    pub fn len(&self) -> usize {
        self.keys.len()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ScalarRange {
    pub min: f32,
    pub max: f32,
    pub curve_enabled: bool,
    pub curve: ScalarCurve,
}
impl Default for ScalarRange {
    fn default() -> Self {
        Self {
            min: 1.0,
            max: 1.0,
            curve_enabled: false,
            curve: ScalarCurve::constant(1.0),
        }
    }
}
impl ScalarRange {
    pub fn new(min: f32, max: f32) -> Self {
        Self {
            min,
            max,
            ..Default::default()
        }
    }
    pub fn sample(&self, random01: f32) -> f32 {
        lerp(self.min, self.max, clamp(random01, 0.0, 1.0))
    }
    pub fn eval(&self, normalized_life: f32, random01: f32) -> f32 {
        let base = self.sample(random01);
        if self.curve_enabled {
            base * self.curve.eval(normalized_life)
        } else {
            base
        }
    }
}
