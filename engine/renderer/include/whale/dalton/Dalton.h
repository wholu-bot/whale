#pragma once

// Dalton: seeing the scene through another pair of eyes, and handing the
// colours back so they can be told apart again.
//
// Roughly one viewer in twelve has colour vision that merges channels a
// typical viewer keeps apart: reds and greens collapse into one another, or
// blues and greens do. A scene graded for the majority can therefore carry
// information — a red warning light against a green one, a team shirt
// against the pitch — that simply is not there for them.
//
// This module answers in two directions.
//
// The first is simulation: given a colour and the kind and severity of a
// deficiency, what does that colour become? The simulation is a per-kind
// family of 3x3 matrices in the Machado model tradition — eleven severity
// steps per deficiency kind, from none to full. Every matrix in the family
// keeps neutrals neutral: each row sums to one, so white stays white and
// grey stays grey at every severity, and only the chromatic content moves.
// Severity here is the fraction 0 (typical vision) to 1 (the full anomaly)
// and interpolates linearly between the tabulated steps, which keeps the
// map linear in the colour at any fixed severity — a property the tests
// lean on, and one a hard-stepped table would throw away.
//
// The second direction is correction, traditionally called daltonizing:
// shift the colour by its own simulation error, pushed through a second
// matrix that routes the lost contrast into channels the viewer can still
// separate. The goal is not fidelity — by construction the corrected colour
// is wrong in absolute terms — but separability: pairs of colours the
// simulation would merge come out of the correction still distinguishable
// through the same simulation. Which kinds that actually achieves depends
// on the correction matrix, and the tests measure it per kind rather than
// assuming it; green-blind correction is the honest success story, while
// the red-blind matrix mostly reshuffles the error. The module reports the
// transforms faithfully and lets the caller judge.
//
// Conventions. Colours are plain RGB triples, linear with no tone mapping
// or gamut assumption, and nothing in this module clamps: simulated and
// corrected colours may legitimately leave [0, 1], and keeping that range
// intact is what preserves linearity end to end. Clamping belongs to
// whichever stage eventually quantizes the image. A viewer with typical
// vision (`DeficiencyKind::Normal`, or severity 0) is the identity in every
// function. Non-finite inputs are read as zero, so a corrupt severity
// degrades to typical vision instead of poisoning the frame.

#include <array>
#include <vector>

#include "whale/core/Config.h"
#include "whale/math/Vec.h"

namespace whale::dalton {

// The kind of colour-vision deficiency. The numeric values are part of the
// contract — they let the same constants travel to a shader uniform if one
// is ever built: 0 typical vision, 1 green-blind (deuteranomaly), 2
// red-blind (protanomaly), 3 blue-blind (tritanomaly).
enum class DeficiencyKind : u32 {
    Normal = 0,
    Deuteranomaly = 1,
    Protanomaly = 2,
    Tritanomaly = 3,
};

// The number of tabulated severity steps per kind, from typical vision
// (level 0) to the full anomaly (level 10).
inline constexpr u32 kSeverityLevelCount = 11;

// A 3x3 colour matrix in row-major layout: row i produces output channel i
// as `row[i] . color`. Every simulation matrix preserves neutrals — each
// row sums to one.
using Matrix3 = std::array<std::array<f32, 3>, 3>;

// Everything `evaluate_color` needs: who is looking, how strongly, whether
// to correct instead of merely simulating, whether to preview the corrected
// image through the same deficiency, and which correction matrix family to
// use.
struct Params {
    DeficiencyKind kind = DeficiencyKind::Normal;
    f32 severity = 0.0f; // [0, 1]; the tabulated level is severity * 10
    bool correct = false; // true: daltonize; false: simulate only
    bool preview_corrected_with_deficiency = false; // only meaningful when correct
    bool single_matrix = false; // true: one shared correction matrix for every kind
};

// The simulation matrix for a kind at a tabulated level (0..10). Typical
// vision — and any level of it — is the identity. This is the only entry
// point that reads the tables.
[[nodiscard]] Matrix3 deficiency_matrix(DeficiencyKind kind, u32 level);

// The correction matrix for a kind. With `single` set, one shared matrix
// serves every kind. Typical vision has no correction matrix (the zero
// matrix) unless the shared one is requested.
[[nodiscard]] Matrix3 daltonize_matrix(DeficiencyKind kind, bool single = false);

// Simulates `color` for a viewer with the given deficiency: the deficiency
// matrix at the severity (interpolated between tabulated levels) applied to
// the colour. Linear in the colour, and the identity at severity 0.
[[nodiscard]] Vec3 simulate_color(Vec3 color, DeficiencyKind kind, f32 severity01);

// Corrects `color` for the deficiency: the colour plus its simulation error
// routed through the correction matrix, `color + D * (color - simulate)`.
// The result is meant to be read through the same deficiency, where the
// shifts restore distinctions the simulation would otherwise merge.
[[nodiscard]] Vec3 daltonize_color(Vec3 color, DeficiencyKind kind, f32 severity01,
                                   bool single_matrix = false);

// The full evaluation pipeline for a set of parameters: simulate, or
// correct — and if previewing, simulate the corrected colour as well, which
// is what a viewer with the deficiency would actually see of the fix.
[[nodiscard]] Vec3 evaluate_color(Vec3 color, const Params& params);

// True when the parameters are certainly the identity operation (typical
// vision, or a severity that sanitizes to zero), so a caller can skip the
// pass entirely.
[[nodiscard]] bool is_identity(const Params& params);

// Applies `evaluate_color` to every pixel of a row-major image. A size
// mismatch between the buffer and the declared dimensions leaves the buffer
// untouched.
void apply_daltonize(std::vector<Vec3>& image, int width, int height, const Params& params);

} // namespace whale::dalton
