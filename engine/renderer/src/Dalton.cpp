#include "whale/dalton/Dalton.h"

#include <algorithm>
#include <cmath>

namespace whale::dalton {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec3 clean_color(const Vec3& color) {
    return {finite_or_zero(color.x), finite_or_zero(color.y), finite_or_zero(color.z)};
}

// Severity is a fraction: 0 is typical vision, 1 the full anomaly. A
// non-finite severity reads as typical vision rather than as a wild zoom
// into the tables.
f32 clean_severity(f32 severity) {
    return std::clamp(finite_or_zero(severity), 0.0f, 1.0f);
}

Matrix3 identity_matrix() {
    return Matrix3{{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
}

Matrix3 zero_matrix() {
    return Matrix3{{{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}}};
}

// The simulation tables: eleven severity levels per deficiency kind, each
// level a 3x3 matrix in row-major layout (row i produces channel i). Every
// row of every matrix sums to one — white and grey survive any severity
// untouched — and level 0 is the identity for all three kinds.
constexpr Matrix3 kProtanomalyLevels[] = {
    {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    {{{0.856167f, 0.182038f, -0.038205f}, {0.029342f, 0.955115f, 0.015544f}, {-0.002880f, -0.001563f, 1.004443f}}},
    {{{0.734766f, 0.334872f, -0.069637f}, {0.051840f, 0.919198f, 0.028963f}, {-0.004928f, -0.004209f, 1.009137f}}},
    {{{0.630323f, 0.465641f, -0.095964f}, {0.069181f, 0.890046f, 0.040773f}, {-0.006308f, -0.007724f, 1.014032f}}},
    {{{0.539009f, 0.579343f, -0.118352f}, {0.082546f, 0.866121f, 0.051332f}, {-0.007136f, -0.011959f, 1.019095f}}},
    {{{0.458064f, 0.679578f, -0.137642f}, {0.092785f, 0.846313f, 0.060902f}, {-0.007494f, -0.016807f, 1.024301f}}},
    {{{0.385450f, 0.769005f, -0.154455f}, {0.100526f, 0.829802f, 0.069673f}, {-0.007442f, -0.022190f, 1.029632f}}},
    {{{0.319627f, 0.849633f, -0.169261f}, {0.106241f, 0.815969f, 0.077790f}, {-0.007025f, -0.028051f, 1.035076f}}},
    {{{0.259411f, 0.923008f, -0.182420f}, {0.110296f, 0.804340f, 0.085364f}, {-0.006276f, -0.034346f, 1.040622f}}},
    {{{0.203876f, 0.990338f, -0.194214f}, {0.112975f, 0.794542f, 0.092483f}, {-0.005222f, -0.041043f, 1.046265f}}},
    {{{0.152286f, 1.052583f, -0.204868f}, {0.114503f, 0.786281f, 0.099216f}, {-0.003882f, -0.048116f, 1.051998f}}},
};

constexpr Matrix3 kDeuteranomalyLevels[] = {
    {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    {{{0.866435f, 0.177704f, -0.044139f}, {0.049567f, 0.939063f, 0.011370f}, {-0.003453f, 0.007233f, 0.996220f}}},
    {{{0.760729f, 0.319078f, -0.079807f}, {0.090568f, 0.889315f, 0.020117f}, {-0.006027f, 0.013325f, 0.992702f}}},
    {{{0.675425f, 0.433850f, -0.109275f}, {0.125303f, 0.847755f, 0.026942f}, {-0.007950f, 0.018572f, 0.989378f}}},
    {{{0.605511f, 0.528560f, -0.134071f}, {0.155318f, 0.812366f, 0.032316f}, {-0.009376f, 0.023176f, 0.986200f}}},
    {{{0.547494f, 0.607765f, -0.155259f}, {0.181692f, 0.781742f, 0.036566f}, {-0.010410f, 0.027275f, 0.983136f}}},
    {{{0.498864f, 0.674741f, -0.173604f}, {0.205199f, 0.754872f, 0.039929f}, {-0.011131f, 0.030969f, 0.980162f}}},
    {{{0.457771f, 0.731899f, -0.189670f}, {0.226409f, 0.731012f, 0.042579f}, {-0.011595f, 0.034333f, 0.977261f}}},
    {{{0.422823f, 0.781057f, -0.203881f}, {0.245752f, 0.709602f, 0.044646f}, {-0.011843f, 0.037423f, 0.974421f}}},
    {{{0.392952f, 0.823610f, -0.216562f}, {0.263559f, 0.690210f, 0.046232f}, {-0.011910f, 0.040281f, 0.971630f}}},
    {{{0.367322f, 0.860646f, -0.227968f}, {0.280085f, 0.672501f, 0.047413f}, {-0.011820f, 0.042940f, 0.968881f}}},
};

constexpr Matrix3 kTritanomalyLevels[] = {
    {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    {{{0.926670f, 0.092514f, -0.019184f}, {0.021191f, 0.964503f, 0.014306f}, {0.008437f, 0.054813f, 0.936750f}}},
    {{{0.895720f, 0.133330f, -0.029050f}, {0.029997f, 0.945400f, 0.024603f}, {0.013027f, 0.104707f, 0.882266f}}},
    {{{0.905871f, 0.127791f, -0.033662f}, {0.026856f, 0.941251f, 0.031893f}, {0.013410f, 0.148296f, 0.838294f}}},
    {{{0.948035f, 0.089490f, -0.037526f}, {0.014364f, 0.946792f, 0.038844f}, {0.010853f, 0.193991f, 0.795156f}}},
    {{{1.017277f, 0.027029f, -0.044306f}, {-0.006113f, 0.958479f, 0.047634f}, {0.006379f, 0.248708f, 0.744913f}}},
    {{{1.104996f, -0.046633f, -0.058363f}, {-0.032137f, 0.971635f, 0.060503f}, {0.001336f, 0.317922f, 0.680742f}}},
    {{{1.193214f, -0.109812f, -0.083402f}, {-0.058496f, 0.979410f, 0.079086f}, {-0.002346f, 0.403492f, 0.598854f}}},
    {{{1.257728f, -0.139648f, -0.118081f}, {-0.078003f, 0.975409f, 0.102594f}, {-0.003316f, 0.501214f, 0.502102f}}},
    {{{1.278864f, -0.125333f, -0.153531f}, {-0.084748f, 0.957674f, 0.127074f}, {-0.000989f, 0.601151f, 0.399838f}}},
    {{{1.255528f, -0.076749f, -0.178779f}, {-0.078411f, 0.930809f, 0.147602f}, {0.004733f, 0.691367f, 0.303900f}}},
};

// The correction matrices, one per deficiency kind plus a shared one. Each
// routes the simulation error into the channels that remain distinguishable
// for that kind of vision.
constexpr Matrix3 kDaltonizeSingle = {{{0.0f, 0.7f, 0.7f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
constexpr Matrix3 kDaltonizeRedBlind = {{{0.5f, 1.0f, 1.0f}, {0.5f, 0.5f, 0.5f}, {0.5f, 0.5f, 0.5f}}};
constexpr Matrix3 kDaltonizeGreenBlind = {{{0.5f, 0.0f, 0.5f}, {1.0f, 0.0f, 1.0f}, {0.5f, 0.0f, 0.5f}}};
constexpr Matrix3 kDaltonizeBlueBlind = {{{0.5f, 0.5f, 0.5f}, {0.5f, 0.5f, 0.5f}, {1.0f, 1.0f, 0.5f}}};

Vec3 apply_matrix(const Matrix3& matrix, const Vec3& color) {
    return {matrix[0][0] * color.x + matrix[0][1] * color.y + matrix[0][2] * color.z,
            matrix[1][0] * color.x + matrix[1][1] * color.y + matrix[1][2] * color.z,
            matrix[2][0] * color.x + matrix[2][1] * color.y + matrix[2][2] * color.z};
}

// The simulation matrix at a fractional severity: the tabulated level at or
// below the position, blended towards the next level by the remainder.
// Blending two row-sum-one matrices keeps every row summing to one, so
// neutrals survive interpolation exactly as they survive the tables.
Matrix3 interpolated_matrix(DeficiencyKind kind, f32 severity01) {
    const f32 position = clean_severity(severity01) * 10.0f;
    const u32 lower = std::min(10u, static_cast<u32>(std::floor(position)));
    const f32 fraction = position - static_cast<f32>(lower);
    const Matrix3 low = deficiency_matrix(kind, lower);
    if (!(fraction > 0.0f) || lower >= 10u) {
        return low;
    }
    const Matrix3 high = deficiency_matrix(kind, lower + 1u);
    Matrix3 result{};
    for (u32 row = 0; row < 3; ++row) {
        for (u32 col = 0; col < 3; ++col) {
            result[row][col] = low[row][col] * (1.0f - fraction) + high[row][col] * fraction;
        }
    }
    return result;
}

} // namespace

Matrix3 deficiency_matrix(DeficiencyKind kind, u32 level) {
    const u32 clamped = std::min(level, kSeverityLevelCount - 1u);
    switch (kind) {
        case DeficiencyKind::Deuteranomaly:
            return kDeuteranomalyLevels[clamped];
        case DeficiencyKind::Protanomaly:
            return kProtanomalyLevels[clamped];
        case DeficiencyKind::Tritanomaly:
            return kTritanomalyLevels[clamped];
        case DeficiencyKind::Normal:
        default:
            return identity_matrix();
    }
}

Matrix3 daltonize_matrix(DeficiencyKind kind, bool single) {
    if (single) {
        return kDaltonizeSingle;
    }
    switch (kind) {
        case DeficiencyKind::Deuteranomaly:
            return kDaltonizeGreenBlind;
        case DeficiencyKind::Protanomaly:
            return kDaltonizeRedBlind;
        case DeficiencyKind::Tritanomaly:
            return kDaltonizeBlueBlind;
        case DeficiencyKind::Normal:
        default:
            return zero_matrix();
    }
}

Vec3 simulate_color(Vec3 color, DeficiencyKind kind, f32 severity01) {
    const Vec3 clean = clean_color(color);
    return apply_matrix(interpolated_matrix(kind, severity01), clean);
}

Vec3 daltonize_color(Vec3 color, DeficiencyKind kind, f32 severity01, bool single_matrix) {
    const Vec3 clean = clean_color(color);
    const Vec3 simulated = simulate_color(clean, kind, severity01);
    const Vec3 error = clean - simulated;
    const Vec3 correction = apply_matrix(daltonize_matrix(kind, single_matrix), error);
    return clean + correction;
}

Vec3 evaluate_color(Vec3 color, const Params& params) {
    if (!params.correct) {
        return simulate_color(color, params.kind, params.severity);
    }
    const Vec3 corrected = daltonize_color(color, params.kind, params.severity, params.single_matrix);
    if (!params.preview_corrected_with_deficiency) {
        return corrected;
    }
    return simulate_color(corrected, params.kind, params.severity);
}

bool is_identity(const Params& params) {
    return params.kind == DeficiencyKind::Normal || clean_severity(params.severity) <= 0.0f;
}

void apply_daltonize(std::vector<Vec3>& image, int width, int height, const Params& params) {
    if (width < 0 || height < 0) {
        return;
    }
    const std::size_t expected =
        static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    if (image.size() != expected) {
        return;
    }
    for (Vec3& pixel : image) {
        pixel = evaluate_color(pixel, params);
    }
}

} // namespace whale::dalton
