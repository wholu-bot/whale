#pragma once

// Author: the seam between what an artist dials and what a simulation needs.
//
// A subsurface profile is authored as a *look*: one number, a falloff colour,
// that says how far the light bleeds from where it entered. A simulation cannot
// use that number. It needs the surface's albedo per channel, and the distance
// light travels inside the material -- and those are not the look, they are a
// fit to it. The fits here are the ones the reference profile format was built
// around, and they are the reason a profile authored in one tool survives being
// rendered by another.
//
// There are three conversions, and they are not interchangeable:
//
//   * falloff colour -> (albedo, diffuse mean free path). Two polynomial fits.
//     The albedo one is linear to five digits, and the path one is a quintic that
//     is accurate to a few parts in a hundred thousand across the range. Both are
//     fits, so both are documented as such: an authored number in, an approximate
//     physical number out, never the reverse.
//
//   * diffuse mean free path <-> simulation mean free path. The same distance
//     light travels, measured two ways: once as the diffusion length a filter
//     integrates over, and once as the mean free path a Monte Carlo path would
//     step. The conversion is a ratio of two fitted scalings times a constant
//     that is openly acknowledged as magic -- so this module keeps it as a named
//     parameter, defaults it, and never pretends it is derived. What it *does*
//     guarantee is that the two directions are exact inverses, which is the
//     property everything else is built on: convert up, convert back, get what
//     you started with.
//
//   * surface opacity -> path scale. An artist dials a mask to retract a profile
//     from a surface, and the honest reading of "the profile is now fifty percent
//     present" is a path fifty percent as long, not a filter at half strength.
//
// Everything here is graphics-independent, and the fits are pinned against
// closed forms in the tests rather than against each other.

#include "whale/core/Config.h"
#include "whale/math/Vec.h"
#include "whale/tap/Tap.h"

namespace whale::author {

// The reference's own constant for the diffuse-to-simulation path conversion. It
// is marked as a placeholder in the source it comes from, which is why it is a
// named default rather than a number buried in a formula.
constexpr f32 kPathMagicNumber = 0.6f;

// What an authored falloff colour says about the material.
struct FalloffParameters {
    // The surface's albedo, per channel, in [0, 1].
    Vec3 surface_albedo{0.0f, 0.0f, 0.0f};
    // The distance light travels inside the material, in millimetres. This is the
    // *diffuse* mean free path, in the units the projection module works in.
    Vec3 diffuse_mean_free_path_mm{0.0f, 0.0f, 0.0f};
};

// Turns one authored falloff colour into the parameters a simulation needs. A
// falloff of zero is a surface that absorbs everything, so the parameters it
// returns are a zero albedo and a zero path rather than the fits' own small
// negative excursion.
[[nodiscard]] FalloffParameters parameters_from_falloff(f32 falloff_colour);

// How much further light travels than the diffusion length says, for a surface of
// this albedo. It is the ratio of two fitted scalings -- light entering
// perpendicular to the surface against light entering along the searchlight's
// axis -- times the magic number.
[[nodiscard]] f32 path_multiplier(f32 surface_albedo, f32 magic_number = kPathMagicNumber);

// The simulation mean free path for an authored diffuse one. Multiply.
[[nodiscard]] f32 simulation_path(f32 diffuse_mean_free_path_mm, f32 surface_albedo,
                                  f32 magic_number = kPathMagicNumber);

// The authored diffuse mean free path for a simulation one. Divide -- and the
// exact inverse of `simulation_path`, for any albedo and any magic number.
[[nodiscard]] f32 diffuse_path(f32 mean_free_path_mm, f32 surface_albedo,
                               f32 magic_number = kPathMagicNumber);

// Per-channel forms, because a profile is three of everything.
[[nodiscard]] Vec3 path_multiplier(const Vec3& surface_albedo,
                                   f32 magic_number = kPathMagicNumber);
[[nodiscard]] Vec3 simulation_path(const Vec3& diffuse_mean_free_path_mm, const Vec3& surface_albedo,
                                   f32 magic_number = kPathMagicNumber);
[[nodiscard]] Vec3 diffuse_path(const Vec3& mean_free_path_mm, const Vec3& surface_albedo,
                                f32 magic_number = kPathMagicNumber);

// A surface mask retracts a profile from a surface, and the honest reading of
// "fifty percent present" is a path fifty percent as long. Zero is a
// fully-retracted profile, which is the same as no profile at all.
[[nodiscard]] f32 modulate_path(f32 path_mm, f32 surface_opacity);

} // namespace whale::author