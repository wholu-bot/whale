//! Small vector value types and material value typing.
//! Ported from `whale/math/Vec.h` (only the shapes the material module uses)
//! and the `ValueType`/`ComponentMask` half of `MaterialGraph.h`.

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec4 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

impl Vec4 {
    #[must_use]
    pub fn new(x: f32, y: f32, z: f32, w: f32) -> Self {
        Self { x, y, z, w }
    }

    #[must_use]
    pub fn component(self, index: u32) -> f32 {
        match index {
            0 => self.x,
            1 => self.y,
            2 => self.z,
            _ => self.w,
        }
    }

    pub fn set_component(&mut self, index: u32, value: f32) {
        match index {
            0 => self.x = value,
            1 => self.y = value,
            2 => self.z = value,
            _ => self.w = value,
        }
    }

    #[must_use]
    pub fn to_array(self) -> [f32; 4] {
        [self.x, self.y, self.z, self.w]
    }
}

impl From<Vec3> for Vec4 {
    fn from(value: Vec3) -> Self {
        Self {
            x: value.x,
            y: value.y,
            z: value.z,
            w: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum ValueType {
    Invalid = 0,
    Bool = 1,
    Scalar = 2,
    Vector2 = 3,
    Vector3 = 4,
    Vector4 = 5,
    Texture = 6,
}

impl ValueType {
    #[must_use]
    pub fn component_count(self) -> u32 {
        match self {
            Self::Scalar => 1,
            Self::Vector2 => 2,
            Self::Vector3 => 3,
            Self::Vector4 => 4,
            Self::Invalid | Self::Bool | Self::Texture => 0,
        }
    }

    #[must_use]
    pub fn is_numeric(self) -> bool {
        matches!(
            self,
            Self::Scalar | Self::Vector2 | Self::Vector3 | Self::Vector4
        )
    }

    #[must_use]
    pub fn type_label(self) -> &'static str {
        match self {
            Self::Scalar => "scalar",
            Self::Vector2 => "vector2",
            Self::Vector3 => "vector3",
            Self::Vector4 => "vector4",
            Self::Texture => "texture",
            Self::Bool => "bool",
            Self::Invalid => "invalid",
        }
    }
}

/// Numeric widths promote by widening; textures and bools never mix.
#[must_use]
pub fn can_promote(from: ValueType, to: ValueType) -> bool {
    from == to || (from.is_numeric() && to.is_numeric())
}

#[must_use]
pub fn promote_numeric(a: ValueType, b: ValueType) -> ValueType {
    if !a.is_numeric() || !b.is_numeric() {
        return ValueType::Invalid;
    }
    match a.component_count().max(b.component_count()) {
        1 => ValueType::Scalar,
        2 => ValueType::Vector2,
        3 => ValueType::Vector3,
        _ => ValueType::Vector4,
    }
}

/// Numeric conversion shared by compiler folding, source emission and the
/// CPU evaluator: scalars splat, widened vectors zero-fill, narrowed truncate.
#[must_use]
pub fn convert_value(value: Vec4, from: ValueType, to: ValueType) -> Vec4 {
    if from == to {
        return value;
    }
    if !from.is_numeric() || !to.is_numeric() {
        return Vec4::default();
    }
    let from_count = from.component_count();
    let to_count = to.component_count();
    let mut out = Vec4::default();
    for index in 0..to_count {
        let component = if from_count == 1 {
            value.x
        } else if index < from_count {
            value.component(index)
        } else {
            0.0
        };
        out.set_component(index, component);
    }
    out
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum ComponentMask {
    RGBA = 0,
    R = 1,
    G = 2,
    B = 3,
    A = 4,
    RG = 5,
    GB = 6,
    RGB = 7,
}

pub const MASK_CHANNELS: [[u32; 4]; 8] = [
    [0, 1, 2, 3],
    [0, 0, 0, 0],
    [1, 1, 1, 1],
    [2, 2, 2, 2],
    [3, 3, 3, 3],
    [0, 1, 0, 0],
    [1, 2, 0, 0],
    [0, 1, 2, 0],
];

impl ComponentMask {
    #[must_use]
    pub fn component_count(self) -> u32 {
        match self {
            Self::RGBA => 4,
            Self::RGB => 3,
            Self::RG | Self::GB => 2,
            _ => 1,
        }
    }

    #[must_use]
    pub fn value_type(self) -> ValueType {
        match self.component_count() {
            1 => ValueType::Scalar,
            2 => ValueType::Vector2,
            3 => ValueType::Vector3,
            _ => ValueType::Vector4,
        }
    }

    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::RGBA => "rgba",
            Self::R => "r",
            Self::G => "g",
            Self::B => "b",
            Self::A => "a",
            Self::RG => "rg",
            Self::GB => "gb",
            Self::RGB => "rgb",
        }
    }

    #[must_use]
    pub fn parse(name: &str) -> Option<Self> {
        Some(match name {
            "rgba" => Self::RGBA,
            "rgb" => Self::RGB,
            "rg" => Self::RG,
            "gb" => Self::GB,
            "r" => Self::R,
            "g" => Self::G,
            "b" => Self::B,
            "a" => Self::A,
            _ => return None,
        })
    }
}
