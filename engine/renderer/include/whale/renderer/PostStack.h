#pragma once

#include "whale/core/Config.h"

#include <array>
#include <optional>
#include <span>
#include <string_view>
#include "whale/core/Array.h"
#include "whale/math/Vec.h"
#include <complex>
#include <cstddef>
#include <functional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace whale::renderer {

// Normative post-stack contract for R9.
//
// The execution order below is copied from `docs/design/renderer2-spec.md` section 3 ("Post
// stack"). It is the order the list executes in, which is not the order features were built:
// SSAO is first because it is the first post-GBuffer consumer even though it runs before
// lighting. Motion blur and DoF read depth/velocity and therefore sit *after* TAA, which is the
// only pass allowed to change the frame's reprojection history.
enum class PostPassStage : u8 {
    Ssao = 0,
    Lighting,
    Ssr,
    Taa,
    MotionBlur,
    DepthOfField,
    Exposure,
    Bloom,
    Grading,
    Tonemap,
    Count,
};

inline constexpr u32 kPostPassStageCount = static_cast<u32>(PostPassStage::Count);

[[nodiscard]] const char* post_pass_stage_name(PostPassStage stage);

// Every stage in execution order. The rendered sample graph is checked against this list so a
// pass inserted in the wrong place fails a test instead of silently changing the look.
[[nodiscard]] std::span<const PostPassStage> post_pass_order();

// GPU budget per stage in p95 milliseconds, from renderer2-spec section 6.3. These stages are a
// subset of the full 18-row table (shadow, prepass, GBuffer and cluster rows live in other
// lanes); with those added the columns sum to the MVP budget. A stage may not borrow time from
// another pass (renderer2-spec 6.2).
struct PostPassBudget {
    f32 ms_720p = 0.0f;
    f32 ms_1080p = 0.0f;
};

[[nodiscard]] PostPassBudget post_pass_budget(PostPassStage stage);

// The six effects owned by the post stack and exposed as golden toggles. Tonemap itself is not a
// toggle: the swapchain must always be written.
enum class PostStackEffect : u8 {
    MotionBlur = 0,
    DepthOfField,
    Grading,
    Vignette,
    FilmGrain,
    Sharpen,
    Count,
};

inline constexpr u32 kPostStackEffectCount = static_cast<u32>(PostStackEffect::Count);

[[nodiscard]] const char* post_stack_effect_name(PostStackEffect effect);

using PostEffectMask = u32;

[[nodiscard]] constexpr PostEffectMask post_effect_bit(PostStackEffect effect) {
    return 1u << static_cast<u32>(effect);
}

inline constexpr PostEffectMask kPostEffectAll =
    (1u << kPostStackEffectCount) - 1u;

[[nodiscard]] constexpr bool post_effect_enabled(PostEffectMask mask, PostStackEffect effect) {
    return (mask & post_effect_bit(effect)) != 0u;
}

// One entry of the golden toggle matrix. `enabled` is the mask applied before capture; the same
// scene/camera/frame/exposure as the reference capture is used, so only the effect changes.
struct PostToggleCase {
    std::string_view name;
    PostEffectMask enabled = 0;
};

// Canonical capture list: all off, each effect in isolation (per-effect golden), all on, and
// all-minus-one (interaction golden). 1 + 6 + 1 + 6 = 14 captures.
[[nodiscard]] std::span<const PostToggleCase> post_toggle_matrix();

// Settings for the six effects. Every effect defaults to off so enabling R9 does not change the
// existing golden image; the PBR sample turns them on with explicit flags.
struct PostStackSettings {
    PostEffectMask mask = 0;

    f32 motion_blur_shutter = 0.5f;         // fraction of a frame the shutter is open
    f32 motion_blur_max_pixels = 32.0f;     // clamp on screen-space velocity, in pixels

    f32 dof_focal_distance = 12.0f;         // metres
    f32 dof_focal_region = 3.0f;            // metres held in focus past the focal distance
    f32 dof_near_transition = 2.0f;         // metres
    f32 dof_far_transition = 10.0f;         // metres
    f32 dof_aperture = 0.5f;                // the reference depth-of-field scale
    f32 dof_focal_length_mm = 35.0f;
    f32 dof_max_coc_pixels = 8.0f;
 // DoF is skipped above this camera speed to avoid CoC conflicts with motion blur.
    f32 dof_max_camera_speed_m_per_frame = 0.5f;

    f32 grade_exposure = 1.0f;
    f32 grade_contrast = 1.0f;
    f32 grade_saturation = 1.0f;
    f32 grade_gamma = 1.0f;
    f32 grade_gain = 1.0f;
    f32 grade_white_balance_r = 1.0f;
    f32 grade_white_balance_g = 1.0f;
    f32 grade_white_balance_b = 1.0f;

    f32 vignette_intensity = 0.35f;
    f32 vignette_softness = 1.0f;

    f32 grain_shadows = 0.06f;
    f32 grain_midtones = 0.04f;
    f32 grain_highlights = 0.02f;
    f32 grain_shadows_max = 0.25f;
    f32 grain_highlights_min = 0.7f;
    f32 grain_highlights_max = 1.0f;
 // Opt-in grain shape (the reference's triangular deviate instead of the rectangular one). Same
 // excursion and zero mean, so switching it does not move the frame's exposure.
    bool grain_triangular = false;

    f32 sharpen = 0.5f;                     // 0..1, the reference tonemapper sharpen

    [[nodiscard]] bool enabled(PostStackEffect effect) const {
        return post_effect_enabled(mask, effect);
    }
};

// Per-stage measurement input for the budget gate. Missing stages are treated as 0 ms.
struct PostBudgetReport {
    std::array<f32, kPostPassStageCount> measured_ms{};
    std::array<bool, kPostPassStageCount> over_budget{};
    f32 total_ms = 0.0f;
    f32 limit_ms = 0.0f;
    bool ok = true;
    u32 overruns = 0;
};

// Evaluates stage timings at `width` x `height` against the normative budgets. Every stage is
// checked independently (renderer2-spec 6.2: an overrun consumes reserve and may not borrow
// from another pass), then the post subset is summed for the R3 "post <= 10.5 ms" gate.
[[nodiscard]] PostBudgetReport evaluate_post_budget(
    std::span<const f32> measured_ms, u32 width, u32 height, f32 tolerance_ratio = 1.0f);

// The nine stages that make up the R3 post budget, in execution order. Lighting is deliberately
// excluded: it is a deferred-lighting pass, not post. The R3 gate is that this subset stays at
// or below 10.5 ms.
[[nodiscard]] std::span<const PostPassStage> post_stack_stages();

// Maps a FrameGraph pass name (or prefix) to its budget stage. Returns nullopt for passes that
// are outside the post budget (shadow, prepass, GBuffer, cluster cull, sky, forward, UI). Used by
// the benchmark harness to fold per-pass p95 timings into the budget table.
[[nodiscard]] std::optional<PostPassStage> post_stage_for_pass_name(std::string_view pass_name);

inline constexpr f32 kPostBudgetLimitMs = 10.5f;

} // namespace whale::renderer

// ==== braid (merged into PostStack.h) ====

// Braid: a compact binary encoding for plain, tree-shaped values.
//
// A Braid stream encodes one value built from seven kinds: null, bool,
// signed integer, real (f64), text, byte blob, list, and table (string keys
// to values). The encoding is byte-oriented and self-delimiting:
//
//   0x00  null
//   0x01  bool, followed by one byte (0x00 = false, 0x01 = true)
//   0x02  integer, zigzag-mapped into an unsigned LEB128 varint
//   0x03  real, 8 bytes little-endian IEEE-754 double
//   0x04  text, varint byte length + UTF-8 bytes
//   0x05  blob, varint byte length + raw bytes
//   0x06  list, varint element count + that many values
//   0x07  table, varint pair count + pairs of (varint key length + key
//         bytes, value)
//
// Varints are always written in their shortest form, and table keys are
// written in ascending byte order, so encoding a value is canonical: two
// equal values produce identical bytes. Decoding is strict — overlong
// varints, invalid UTF-8, duplicate table keys, unknown tags, and values
// past the caller's depth/item budgets are all rejected with the offset of
// the offending byte. Nothing in the format names a host type, so streams
// stay readable across lanes and compilers.



namespace whale::braid {

enum class Kind : u8 {
    Null = 0,
    Bool,
    Int,
    Real,
    Text,
    Blob,
    List,
    Table,
};

// One plain value. Lists and tables own their children by value, so a Value
// is a self-contained tree that can be built, compared, and copied without
// any registry or arena.
class Value {
public:
    using Blob = std::vector<u8>;
    using List = std::vector<Value>;
    using Table = std::vector<std::pair<std::string, Value>>;

    Value() = default;

    [[nodiscard]] static Value null() { return Value{}; }
    [[nodiscard]] static Value boolean(bool value) { return Value(value); }
    [[nodiscard]] static Value integer(i64 value) { return Value(value); }
    [[nodiscard]] static Value real(f64 value) { return Value(value); }
    [[nodiscard]] static Value text(std::string value) { return Value(std::move(value)); }
    [[nodiscard]] static Value blob(Blob value) { return Value(std::move(value)); }
    [[nodiscard]] static Value list(List value) { return Value(std::move(value)); }
    [[nodiscard]] static Value table(Table value) { return Value(std::move(value)); }

    [[nodiscard]] Kind kind() const {
        switch (storage_.index()) {
            case 0: return Kind::Null;
            case 1: return Kind::Bool;
            case 2: return Kind::Int;
            case 3: return Kind::Real;
            case 4: return Kind::Text;
            case 5: return Kind::Blob;
            case 6: return Kind::List;
            default: return Kind::Table;
        }
    }

    [[nodiscard]] bool is_null() const { return kind() == Kind::Null; }
    [[nodiscard]] bool is_bool() const { return kind() == Kind::Bool; }
    [[nodiscard]] bool is_int() const { return kind() == Kind::Int; }
    [[nodiscard]] bool is_real() const { return kind() == Kind::Real; }
    [[nodiscard]] bool is_text() const { return kind() == Kind::Text; }
    [[nodiscard]] bool is_blob() const { return kind() == Kind::Blob; }
    [[nodiscard]] bool is_list() const { return kind() == Kind::List; }
    [[nodiscard]] bool is_table() const { return kind() == Kind::Table; }

    [[nodiscard]] bool as_bool() const { return std::get<bool>(storage_); }
    [[nodiscard]] i64 as_int() const { return std::get<i64>(storage_); }
    [[nodiscard]] f64 as_real() const { return std::get<f64>(storage_); }
    [[nodiscard]] const std::string& as_text() const { return std::get<std::string>(storage_); }
    [[nodiscard]] const Blob& as_blob() const { return std::get<Blob>(storage_); }
    [[nodiscard]] const List& as_list() const { return std::get<List>(storage_); }
    [[nodiscard]] const Table& as_table() const { return std::get<Table>(storage_); }
    // Mutable views for assembling a tree in place (callers must keep the
    // kind they actually hold; the const overloads above are the checked
    // read path).
    [[nodiscard]] List& as_list() { return std::get<List>(storage_); }
    [[nodiscard]] Table& as_table() { return std::get<Table>(storage_); }

    // Appends to a list value. Returns false (and changes nothing) for any
    // other kind.
    bool push(Value value);

    // Inserts or replaces a table entry, keeping keys in ascending order.
    // Returns false (and changes nothing) when this value is not a table.
    bool set(std::string key, Value value);

    // Table lookup; nullptr when this is not a table or the key is absent.
    [[nodiscard]] const Value* find(std::string_view key) const;
    [[nodiscard]] Value* find(std::string_view key);

    // Tables compare as maps: entry order is a storage detail (the encoder
    // canonicalises it), so two tables with the same keys and values are
    // equal regardless of the order they were built in. Lists stay ordered.
    bool operator==(const Value& other) const;
    bool operator!=(const Value& other) const { return !(*this == other); }

private:
    using Storage = std::variant<std::monostate, bool, i64, f64, std::string, Blob, List, Table>;

    explicit Value(bool value) : storage_(value) {}
    explicit Value(i64 value) : storage_(value) {}
    explicit Value(f64 value) : storage_(value) {}
    explicit Value(std::string value) : storage_(std::move(value)) {}
    explicit Value(Blob value) : storage_(std::move(value)) {}
    explicit Value(List value) : storage_(std::move(value)) {}
    explicit Value(Table value) : storage_(std::move(value)) {}

    Storage storage_;
};

enum class ErrorCode : u8 {
    None = 0,
    Truncated,     // input ended in the middle of a value
    BadTag,        // unknown tag byte, or a bool payload other than 0/1
    NonCanonical,  // overlong varint
    TooDeep,       // nesting past DecodeLimits::max_depth
    TooLarge,      // item/byte budgets in DecodeLimits exceeded
    DuplicateKey,  // a table carried the same key twice
    InvalidText,   // text bytes were not valid UTF-8
    NotFinite,     // a real value was NaN or infinite (encode side)
    TrailingData,  // extra bytes after the value (whole-buffer decode only)
};

struct Error {
    ErrorCode code = ErrorCode::None;
    usize offset = 0;

    [[nodiscard]] bool ok() const { return code == ErrorCode::None; }
};

struct DecodeLimits {
    u32 max_depth = 128;
    usize max_items = 1u << 20;
    usize max_input_bytes = 64u << 20;
};

// Encodes `value` in canonical form into `out` (cleared first). Returns
// false with `error` set when the value cannot be represented: a non-finite
// real, or a table with duplicate keys.
bool encode_value(const Value& value, Array<u8>& out, Error* error = nullptr);

// Decodes exactly one value spanning all of `input`. Trailing bytes are an
// error (ErrorCode::TrailingData) unless `consumed` is given, in which case
// the number of bytes the value occupied is reported through it and the
// caller owns any framing beyond the value.
bool decode_value(std::span<const u8> input, Value& out, const DecodeLimits& limits = {},
                  Error* error = nullptr, usize* consumed = nullptr);

} // namespace whale::braid


// ==== trail (merged into PostStack.h) ====

// Trail: a small path language for reaching into a braid value tree.
//
// Grammar (no whitespace is allowed anywhere):
//
//   path      := segment (('.' segment) | bracket)*
//   segment   := name | bracket
//   name      := [A-Za-z_][A-Za-z0-9_-]*
//   bracket   := '[' index ']'
//   index     := '-'? [0-9]+ | '*'
//
// Examples: "player.inventory[0].id", "matrix[1][*]", "[*].name", "a[-1]".
// The empty path addresses the root value itself.
//
// Names step into tables by key; indexes step into lists (a negative index
// counts back from the last element); a wildcard steps into every element
// of a list or every value of a table. Parsing is strict and reports the
// offset of the first offending byte, so a Path can be parsed once, cached,
// and resolved many times.
//
// resolve() follows a single chain and returns nullptr when any step does
// not apply (missing key, index out of range, wrong kind); a path that
// contains a wildcard has no single answer and resolves to nullptr.
// resolve_all() follows every branch a wildcard opens, pruning branches
// whose later steps do not apply, and returns the matches in traversal
// order.



namespace whale::trail {

enum class ErrorCode : u8 {
    None = 0,
    BadNameStart,        // segment did not start a name or '['
    EmptySegment,        // '.' was followed by '.' or end of input
    BadIndex,            // bracket contents were not an integer or '*'
    UnterminatedBracket, // input ended inside '[' ... ']'
    ExpectedSeparator,   // a name directly followed a bracket (missing '.')
};

struct Error {
    ErrorCode code = ErrorCode::None;
    usize offset = 0;

    [[nodiscard]] bool ok() const { return code == ErrorCode::None; }
};

class Path {
public:
    Path() = default;

    // Parses `text`. On failure returns std::nullopt and, when `error` is
    // given, records the first offending byte. The empty text is a valid
    // path addressing the root.
    [[nodiscard]] static std::optional<Path> parse(std::string_view text, Error* error = nullptr);

    [[nodiscard]] bool empty() const { return segments_.empty(); }
    [[nodiscard]] usize segment_count() const { return segments_.size(); }
    [[nodiscard]] const std::string& source() const { return source_; }
    [[nodiscard]] bool has_wildcard() const;

    // Single-chain resolution; see the module comment for the rules.
    [[nodiscard]] const braid::Value* resolve(const braid::Value& root) const;
    [[nodiscard]] braid::Value* resolve(braid::Value& root) const;

    // Every match a wildcard fans out to, in traversal order.
    [[nodiscard]] std::vector<const braid::Value*> resolve_all(const braid::Value& root) const;
    [[nodiscard]] std::vector<braid::Value*> resolve_all(braid::Value& root) const;

private:
    enum class SegmentKind : u8 { Name, Index, Wildcard };

    struct Segment {
        SegmentKind kind = SegmentKind::Name;
        std::string name;
        i64 index = 0;
    };

    std::string source_;
    std::vector<Segment> segments_;

    // One non-wildcard step down from `current`, or nullptr when the
    // segment does not apply. Templated so the const and mutable overloads
    // share one definition.
    template <typename ValueT>
    static ValueT* step_into(ValueT* current, const Segment& segment);

    // Recursive fan-out behind resolve_all: appends every value reachable
    // from `current` by following segments[index..], pruning dead ends.
    template <typename ValueT>
    static void collect_matches(const std::vector<Segment>& segments, usize index, ValueT* current,
                                std::vector<ValueT*>& out);
};

// Convenience one-shot lookup: parses `text` and resolves it against
// `root`, returning nullptr on a parse error or any failed step (including
// paths containing wildcards).
[[nodiscard]] const braid::Value* get(const braid::Value& root, std::string_view text);

} // namespace whale::trail


// ==== sway (merged into PostStack.h) ====

// Sway: easing curves for shaping motion over a normalized interval.
//
// A curve maps t in [0, 1] to progress. Every named curve here pins the
// ends exactly (0 at t = 0, 1 at t = 1); inputs outside the interval clamp,
// and a non-finite input reads as 0. Most curves are monotonic ("plain"
// curves); the Back, Elastic, and Bounce families deliberately overshoot
// or bounce past their target on the way in, which is the point of them.
//
// Curves come in directional families. An "In" curve starts slow, an "Out"
// curve ends slow, and an "InOut" curve does both. flip_curve derives an
// Out from any In-shaped function and inout_curve composes an In function
// into its InOut form, so custom shapes get the same treatment as the
// named ones without new code.



namespace whale::sway {

enum class Curve : u8 {
    Linear = 0,
    QuadraticIn,
    QuadraticOut,
    QuadraticInOut,
    CubicIn,
    CubicOut,
    CubicInOut,
    QuarticIn,
    QuarticOut,
    QuarticInOut,
    QuinticIn,
    QuinticOut,
    QuinticInOut,
    SineIn,
    SineOut,
    SineInOut,
    ExponentialIn,
    ExponentialOut,
    ExponentialInOut,
    CircularIn,
    CircularOut,
    CircularInOut,
    BackIn,
    BackOut,
    BackInOut,
    BounceIn,
    BounceOut,
    BounceInOut,
    ElasticIn,
    ElasticOut,
    ElasticInOut,
    Smoothstep,
    Count,
};

using Function = f64 (*)(f64);

// Every named curve, in enum order.
[[nodiscard]] std::span<const Curve> all_curves();

// Stable snake_case names, e.g. "cubic_in_out"; round-trips curve_from_name.
[[nodiscard]] std::string_view name_of(Curve curve);
[[nodiscard]] std::optional<Curve> curve_from_name(std::string_view name);

// Evaluates a named curve at t (clamped to [0, 1]; non-finite t reads as 0).
[[nodiscard]] f64 apply(Curve curve, f64 t);

// The Out form of an In-shaped function: 1 - f(1 - t).
[[nodiscard]] f64 flip_curve(Function function, f64 t);

// The InOut form of an In-shaped function: the first half plays f sped up
// and halved, the second half mirrors it.
[[nodiscard]] f64 inout_curve(Function function, f64 t);

} // namespace whale::sway


// ==== tween (merged into PostStack.h) ====

// Tween: a value travelling from `from` to `to` over `duration` seconds,
// shaped by a sway easing curve, after an optional `delay`.
//
// Tweener is the tiny manager around many tweens: add() registers one
// with update/complete callbacks, tick(dt) advances everything in
// insertion order. Callbacks may add or cancel tweens during a tick;
// cancellations take effect immediately (a cancelled tween neither
// updates nor completes), additions wait for the next tick. A tween
// reports finishing exactly once, on the tick it crosses the end.
//
// Times are caller-fed seconds; negative durations/delays clamp to 0 and
// a zero-duration tween finishes on its first tick after the delay.



namespace whale::tween {

struct Tween {
    f64 from = 0.0;
    f64 to = 1.0;
    f64 duration = 1.0;
    f64 delay = 0.0;
    sway::Curve curve = sway::Curve::Linear;
    f64 elapsed = 0.0;
    bool finished = false;

    [[nodiscard]] f64 value() const;
    // Advances by dt; returns true on the tick the tween finishes.
    bool tick(f64 dt);
};

class Tweener {
public:
    using Handle = u32;
    inline static constexpr Handle kInvalidHandle = 0;

    using UpdateCallback = std::function<void(f64)>;
    using CompleteCallback = std::function<void()>;

    [[nodiscard]] Handle add(Tween tween, UpdateCallback on_update,
                             CompleteCallback on_complete = {});
    // False when the handle is unknown or already finished/removed.
    bool cancel(Handle handle);
    // Advances every active tween; returns how many were updated.
    usize tick(f64 dt);
    void clear();

    [[nodiscard]] usize active_count() const { return entries_.size(); }

private:
    struct Entry {
        Handle id = 0;
        Tween tween;
        UpdateCallback on_update;
        CompleteCallback on_complete;
    };

    std::vector<Entry> entries_;
    Handle next_id_ = 1;
};

} // namespace whale::tween


// ==== meander (merged into PostStack.h) ====

// Meander: a smooth path through authored control points.
//
// The path is a uniform Catmull-Rom spline: it passes through every control
// point, with tangents at a point averaged from its neighbours, so authored
// points stay authoritative and the spans between them are smooth. Open
// paths phantom-duplicate their end points; closed paths wrap, treating the
// last point as flowing back into the first.
//
// Two parameterizations are offered:
//  - parameter t in [0, 1] walks the segments evenly by count, which is
//    convenient for authored timing but moves faster over long spans.
//  - distance walks a cached sample table built at construction, so travel
//    at constant speed is a lookup, not a search. The table also yields the
//    path length; it is the polyline length of 64 samples per segment,
//    deterministic for a given point set.
//
// Invalid inputs (too few points, a non-finite coordinate) produce an
// invalid path whose queries return zero vectors and a zero length. Query
// arguments outside their range clamp to the nearest end.



namespace whale::meander {

class Meander {
public:
    // `closed` paths need at least 3 points, open paths at least 2.
    Meander(std::vector<Vec3> points, bool closed = false);

    [[nodiscard]] bool is_valid() const { return valid_; }
    [[nodiscard]] bool is_closed() const { return closed_; }
    [[nodiscard]] usize point_count() const { return points_.size(); }
    [[nodiscard]] usize segment_count() const { return segments_; }

    // Polyline length over the construction sample table; 0 when invalid.
    [[nodiscard]] f32 length() const { return length_; }

    // Position at parameter t (clamped to [0, 1]).
    [[nodiscard]] Vec3 point_at_parameter(f32 t) const;
    // Unit tangent at parameter t; the zero vector where the path has no
    // measurable direction (invalid path or coincident points).
    [[nodiscard]] Vec3 tangent_at_parameter(f32 t) const;

    // Position at arc distance d (clamped to [0, length()]).
    [[nodiscard]] Vec3 point_at_distance(f32 distance) const;
    [[nodiscard]] Vec3 tangent_at_distance(f32 distance) const;

private:
    static constexpr usize kSamplesPerSegment = 64;

    [[nodiscard]] Vec3 control_point(isize index) const;
    [[nodiscard]] Vec3 evaluate(usize segment, f32 local_t) const;
    [[nodiscard]] Vec3 evaluate_derivative(usize segment, f32 local_t) const;
    // Parameter t corresponding to arc distance d, via the sample table.
    [[nodiscard]] f32 parameter_at_distance(f32 distance) const;

    std::vector<Vec3> points_;
    bool closed_ = false;
    bool valid_ = false;
    usize segments_ = 0;
    f32 length_ = 0.0f;
    // samples_[i] / cumulative_[i]: position and arc distance at the i-th
    // table sample. Both empty on an invalid path.
    std::vector<Vec3> samples_;
    std::vector<f32> cumulative_;
};

} // namespace whale::meander


// ==== weave (merged into PostStack.h) ====

// Weave: classic procedural surface patterns, one function each.
//
// All patterns return a scalar in [0, 1] (a mask to blend two colours
// with, or a value to feed a ramp). Coordinates are in pattern units:
// a checker `scale` of 2 makes 2-unit squares. Degenerate scales fall
// back to 1; noise-based patterns take an explicit seed so textures are
// reproducible:
//
//  - checkerboard: parity of the floored cell coordinates.
//  - stripes: bands along one direction, duty-controlled darkness.
//  - marble: sine veins warped by fBm turbulence (stone veining).
//  - wood_rings: sine of distance from a centre plus turbulence ( growth
//    rings around the axis point).


namespace whale::weave {

// 0 or 1 by cell parity at `scale` units per square.
[[nodiscard]] f32 checkerboard(f32 x, f32 y, f32 scale);

// Bands perpendicular to `direction` (normalized inside) with the given
// `period`; `duty` in [0, 1] is the dark fraction of each period, softened
// by `softness` in cell units. Zero direction yields vertical bands.
[[nodiscard]] f32 stripes(f32 x, f32 y, Vec2 direction, f32 period, f32 duty, f32 softness = 0.05f);

// Marble veins: 0.5 + 0.5*sin((x + turbulence * fbm) * frequency).
[[nodiscard]] f32 marble(f32 x, f32 y, f32 frequency, f32 turbulence, u32 seed);

// Wood rings around `center`: sine of (distance * frequency + turbulence
// * fbm), sharpened by `sharpness` (>1 concentrates the dark rings).
[[nodiscard]] f32 wood_rings(f32 x, f32 y, Vec2 center, f32 frequency, f32 turbulence,
                             f32 sharpness, u32 seed);

// Brickwork: 1 on brick faces, 0 in mortar. Bricks are `brick_w` x
// `brick_h` with alternating-row half offset; `mortar` is the total
// mortar thickness centred on the brick borders.
[[nodiscard]] f32 brick_pattern(f32 x, f32 y, f32 brick_w, f32 brick_h, f32 mortar);

// Plaid: two perpendicular stripe sets (period `period`, rotated by
// `angle_radians`) combined by max — warp and weft both darken.
[[nodiscard]] f32 plaid(f32 x, f32 y, f32 period, f32 angle_radians);

// Polka dots: 1 inside dots of `radius` on a `spacing` grid with
// alternating-row offsets, soft-edged by 10% of the radius.
[[nodiscard]] f32 polka_dots(f32 x, f32 y, f32 radius, f32 spacing);

// Hex tiles: 1 inside hexagonal cells of circumradius `size`, 0 on the
// grout lines of total width `line_width` between cells. Built from
// three line families at 60 degrees; the origin is a cell centre.
[[nodiscard]] f32 hex_tiles(f32 x, f32 y, f32 size, f32 line_width);

// Caustic web: bright ridges along Voronoi cell borders where the two
// nearest feature distances converge (F2 - F1 -> 0). `scale` is the
// falloff width of the ridge in units, `power` sharpens it (the classic
// caustic look is power ~4). Built on mottle's Voronoi distances.
[[nodiscard]] f32 caustics(f32 x, f32 y, u32 seed, f32 scale, f32 power);

// Chevron: V-shaped bands. Phase = fract(y/height + |fract(x/width)-0.5|),
// inked for the first half of each period. Symmetric about each period's
// centre column.
[[nodiscard]] f32 chevron(f32 x, f32 y, f32 width, f32 height);

// Basketweave: checker of cells; even cells carry horizontal strands,
// odd cells vertical ones (`strands` strands per cell, half-period duty).
[[nodiscard]] f32 basketweave(f32 x, f32 y, f32 cell, int strands);

// Graph-paper grid lines: 1 on lines, 0 in cells. `spacing` is the cell
// pitch; `line_width` the total line thickness (soft edge 25% of it).
[[nodiscard]] f32 grid_lines(f32 x, f32 y, f32 spacing, f32 line_width);

// Sunburst: `count` angular wedges around (center_x, center_y), inked
// for the first `duty` fraction of each wedge.
[[nodiscard]] f32 sunburst(f32 x, f32 y, f32 center_x, f32 center_y, f32 count, f32 duty);

} // namespace whale::weave


// ==== canopy (merged into PostStack.h) ====

// Canopy: light that passes *through* thin surfaces instead of bouncing
// off them — the backlit-leaf effect every foliage shader chases.
//
// Three pieces compose the term, each usable on its own:
//
//  - beer_attenuation: Beer-Lambert absorption through the sheet,
//    exp(-absorption * thickness) per channel. Chlorophyll-green leaves
//    pass green and swallow red/blue, which is why backlit foliage glows
//    green rather than white.
//  - backlight_factor: how aligned the view is with the light shining
//    through the surface, pow(saturate(dot(view, -light)), exponent). The
//    exponent is the softness of the glow around exact backlight.
//  - foliage_translucency: leaf colour times attenuation times that
//    alignment factor (a BRDF-shaped term; multiply by the light colour).
//
// shade_leaf adds the usual wrapped diffuse (leaves keep readable dark
// sides thanks to the wrap) to the translucency under one light colour.
// Inputs sanitize like the other shading helpers: non-finite reads as
// zero, thickness and absorption clamp at zero, cosines saturate.


namespace whale::canopy {

// exp(-absorption * thickness), component-wise. Absorption coefficients
// clamp to >= 0.
[[nodiscard]] Vec3 beer_attenuation(const Vec3& absorption, f32 thickness);

// pow(saturate(view_dot_neg_light), exponent); exponent clamps to [0, 32].
[[nodiscard]] f32 backlight_factor(f32 view_dot_neg_light, f32 exponent);

// leaf_translucency * beer_attenuation * backlight_factor, component-wise.
[[nodiscard]] Vec3 translucency_brdf(const Vec3& leaf_translucency, const Vec3& absorption,
                                     f32 thickness, f32 view_dot_neg_light, f32 exponent);

// Wrapped diffuse plus translucency, under one light colour:
//   light_color * (albedo * wrap(NdotL) / pi + translucency_brdf(...))
[[nodiscard]] Vec3 shade_leaf(const Vec3& albedo, const Vec3& light_color,
                              const Vec3& leaf_translucency, const Vec3& absorption, f32 thickness,
                              f32 ndl, f32 wrap, f32 view_dot_neg_light, f32 exponent);

} // namespace whale::canopy


// ==== resonance (merged into PostStack.h) ====

// Resonance: turning a buffer of samples into frequency-domain statements.
//
// The core is a classic iterative radix-2 FFT over double-precision complex
// values, in place, with the inverse transform carrying the usual 1/N
// scale. Around it sit the small analysis conveniences that come up
// whenever a tool wants to *look* at a signal rather than transform it:
//
//  - hann_window: the periodic Hann window (raised cosine), the standard
//    way to keep a non-coherent signal's edges from spraying energy across
//    the spectrum.
//  - magnitude_spectrum: zero-pads to the next power of two, optionally
//    windows first, and returns bins 0..N/2 with magnitudes divided by N —
//    so a coherent sine of amplitude A peaks at A/2, and a unit impulse
//    reads 1/N everywhere.
//  - peak_frequency: the strongest non-DC bin expressed in Hz.
//
// Lengths must be powers of two for fft() itself; the spectrum helpers pad
// internally so callers never have to. Everything is deterministic pure
// math over the input span: no state, no allocation surprises beyond the
// returned vectors.



namespace whale::resonance {

using Complex = std::complex<f64>;

[[nodiscard]] bool is_power_of_two(usize value);
[[nodiscard]] usize next_power_of_two(usize value);

// In-place forward FFT (inverse = true runs the conjugate transform with
// 1/N scaling, exactly undoing a forward pass). Returns false without
// touching `data` when its size is 0 or not a power of two.
bool fft(std::vector<Complex>& data, bool inverse = false);

// Periodic Hann window of length n: w[i] = 0.5 - 0.5*cos(2*pi*i/n).
// n == 0 yields an empty vector; n == 1 yields {1}.
[[nodiscard]] std::vector<f64> hann_window(usize n);

// Magnitudes of bins 0..N/2 of the zero-padded transform, scaled by 1/N
// (N = padded length). Empty input yields an empty spectrum.
[[nodiscard]] std::vector<f64> magnitude_spectrum(const std::vector<f64>& samples,
                                                   bool apply_hann = false);

// Frequency in Hz of the largest magnitude bin above DC, or nullopt when
// there is nothing to measure (empty input, a single sample, or a
// non-positive/non-finite sample rate).
[[nodiscard]] std::optional<f64> peak_frequency(const std::vector<f64>& samples, f64 sample_rate,
                                                bool apply_hann = false);

} // namespace whale::resonance


// ==== rush (merged into PostStack.h) ====

// Rush: radial blur, the speed-line smear behind anime action frames.
//
// For each pixel, samples are taken along the ray from the pixel toward
// the image centre (quadratically spaced, clustering near the pixel) and
// averaged. A bright feature therefore streaks outward along its ray —
// exactly the lines that converge on the vanishing point in a rush
// frame — while the centre itself stays put by construction.
//
// `length_px` bounds how far inward the samples reach; `steps` (clamped
// to [1, 16]) is the tap count. Zero length is the identity. Sampling is
// bilinear with clamped edges, from a snapshot of the input.



namespace whale::rush {

// Radially blurred sample at float pixel position (x, y).
[[nodiscard]] Vec3 radial_sample(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y,
                                 f32 length_px, int steps);

// Whole-image radial blur. A size mismatch leaves the buffer untouched.
void apply_radial_blur(std::vector<Vec3>& image, int width, int height, f32 length_px, int steps);

} // namespace whale::rush


// ==== streak (merged into PostStack.h) ====

// Streak: anamorphic streak bloom, the horizontal flare smear of
// cinema lenses.
//
// Bright pixels bleed sideways only — never up or down — because the
// anamorphic elements smear the aperture horizontally. The pass is two
// steps: a soft bright-pass extracts the highlights (soft knee from
// `threshold` to 1.0 on Rec.709 luminance, hue preserved by scaling),
// then a triangular-weighted horizontal blur spreads them along their
// row, added back at `strength`. Because the blur never leaves the row,
// vertical detail in bright areas stays crisp while lights acquire the
// camera's signature horizontal wings.
//
// Coordinates clamp at the borders. Everything runs from a snapshot of
// the input, so results do not depend on traversal order.



namespace whale::streak {

// Soft-knee bright pass: colour scaled by saturate((lum - threshold) /
// (1 - threshold)). Threshold clamps to [0, 1]; at 1 nothing passes.
[[nodiscard]] Vec3 bright_pass(const Vec3& color, f32 threshold);

// Streak contribution at pixel (x, y): triangular horizontal blur of the
// bright-passed row around x. `radius_px` clamps to [0, 256].
[[nodiscard]] Vec3 streak_at(const std::vector<Vec3>& image, int width, int height, int x, int y,
                             f32 threshold, int radius_px);

// Whole-image pass: image += strength * streak. A size mismatch leaves
// the buffer untouched.
void apply_anamorphic_streak(std::vector<Vec3>& image, int width, int height, f32 threshold,
                             int radius_px, f32 strength);

} // namespace whale::streak


// ==== chime (merged into PostStack.h) ====

// Chime: deterministic scheduling of one-shot and repeating callbacks over
// time the caller supplies.
//
// The scheduler owns no clock. The host drives it with tick(now) (or the
// advance(dt) convenience), feeding whatever time its simulation already
// has — scaled game time, fixed-step accumulator time, or a replay clock.
// Because the timeline is an input, schedules replay bit-for-bit: the same
// ticks produce the same firings in the same order, every run.
//
// Guarantees the implementation is built around:
//  - Handles are generation-checked. Cancelling or firing a timer retires
//    its handle immediately, and a recycled slot never validates an old
//    handle again.
//  - tick() snapshots the due set before firing. Timers scheduled from
//    inside a callback become eligible on the next tick; a timer cancelled
//    from inside an earlier callback in the same tick does not fire.
//  - Due timers fire in (deadline, creation order). Creation order is a
//    monotonically increasing sequence, so ties are stable.
//  - Repeating timers keep their phase: the next deadline is computed from
//    the previous deadline, never from the tick that happened to fire it.
//    If a tick jumps past several periods the timer fires once and skips
//    the missed beats instead of bursting to catch up.
//
// Time is monotonic from the scheduler's point of view: tick() with an
// earlier `now` leaves the clock where it was. Callbacks run on the
// caller's thread and their exceptions propagate out of tick().



namespace whale::chime {

// (slot, generation) pair. The default handle is the invalid one; a slot of
// 0 is never issued, so a default-constructed handle stays invalid forever.
struct Handle {
    u32 slot = 0;
    u32 generation = 0;

    [[nodiscard]] bool is_valid() const { return slot != 0; }
    bool operator==(const Handle& other) const { return slot == other.slot && generation == other.generation; }
    bool operator!=(const Handle& other) const { return !(*this == other); }
};

inline constexpr Handle kInvalidHandle{};

class Scheduler {
public:
    using Callback = std::function<void(Handle)>;

    Scheduler() = default;

    // Arms a one-shot timer `delay_seconds` from the current scheduler time.
    // A zero delay is due at the next tick. Negative or non-finite delays
    // and empty callbacks return kInvalidHandle.
    [[nodiscard]] Handle after(f64 delay_seconds, Callback callback);

    // Arms a repeating timer. The first firing is one interval from now;
    // later firings keep the phase described in the module comment.
    // Non-positive or non-finite intervals and empty callbacks return
    // kInvalidHandle.
    [[nodiscard]] Handle every(f64 interval_seconds, Callback callback);

    // Retires a timer. False when the handle is stale, already fired, or
    // already cancelled. A repeating timer cancelling itself from inside
    // its own callback returns true here and never fires again.
    bool cancel(Handle handle);

    // Re-arms a live timer to fire `delay_seconds` from now (one-shot and
    // repeating timers keep their kind; a repeating timer's phase resets
    // to the new deadline). False for stale handles or invalid delays.
    bool reset(Handle handle, f64 delay_seconds);

    [[nodiscard]] bool is_active(Handle handle) const;

    // Fires every timer due at `now_seconds`, in (deadline, creation)
    // order. Returns how many callbacks ran.
    u32 tick(f64 now_seconds);

    // Advances the scheduler clock by `delta_seconds` (must be finite and
    // nonnegative) and ticks. Returns how many callbacks ran.
    u32 advance(f64 delta_seconds);

    [[nodiscard]] f64 now() const { return now_; }
    [[nodiscard]] usize pending_count() const { return pending_; }

    // The earliest deadline among live timers, if any.
    [[nodiscard]] std::optional<f64> next_deadline() const;

    // Retires every timer. Handles issued before the clear stay invalid.
    void clear();

private:
    struct Entry {
        u32 generation = 0;
        u64 sequence = 0;
        f64 deadline = 0.0;
        f64 interval = 0.0; // 0 = one-shot
        Callback callback;
        bool active = false;
    };

    [[nodiscard]] Entry* find_entry(Handle handle);
    [[nodiscard]] const Entry* find_entry(Handle handle) const;
    Handle arm(f64 delay_seconds, f64 interval_seconds, Callback callback);

    // Slot storage is 1-based (index 0 is never a live slot) so the invalid
    // handle's slot 0 can never alias an entry.
    std::vector<Entry> entries_{Entry{}};
    std::vector<u32> free_slots_;
    u64 next_sequence_ = 1;
    f64 now_ = 0.0;
    usize pending_ = 0;
};

} // namespace whale::chime


// ==== flare (merged into PostStack.h) ====

// Flare: the analytic skeleton of a lens flare.
//
// Light bouncing between lens elements paints a family of artifacts on a
// predictable geometry: a broad halo around the source itself, and ghost
// images collinear with the source and the image centre (each reflection
// mirrors the source through the centre, scaled outward per bounce and
// dimmed). This module evaluates exactly those terms so a flare stacks
// correctly over any frame:
//
//   halo    = intensity * exp(-d^2 / (2 sigma^2))           at the source
//   ghost_k = intensity * decay^k * ghost_strength *
//             exp(-d_k^2 / (2 sigma_k^2))                   at centre +
//             (centre - source) * step^k * mirror_sign
//
// The terms are additive and unclamped (HDR-friendly); the caller owns
// tonemapping. Distances are in pixels. A non-positive sigma disables
// that term; non-finite input reads as zero.



namespace whale::flare {

// exp(-(dist/sigma)^2 / 2); 0 when sigma <= 0.
[[nodiscard]] f32 gaussian(f32 distance_px, f32 sigma_px);

// Position of ghost `index` (0 = first mirror) for a source at `source_uv`
// in [0, 1] UV space: centre + (centre - source) * step^(index+1). A step
// of 1 mirrors the source through the centre; larger steps push each
// successive ghost further along the same axis.
[[nodiscard]] Vec2 ghost_position(Vec2 source_uv, f32 step, int index);

// Flare contribution at pixel (x, y) of a width x height frame whose
// bright source sits at `source_uv`.
[[nodiscard]] Vec3 flare_at(int width, int height, int x, int y, Vec2 source_uv, f32 intensity,
                            const Vec3& tint, f32 halo_sigma_px, f32 ghost_strength, f32 ghost_step,
                            int ghost_count);

// Adds the flare over a row-major buffer in place. A size mismatch leaves
// the buffer untouched.
void apply_flare(std::vector<Vec3>& image, int width, int height, Vec2 source_uv, f32 intensity,
                 const Vec3& tint, f32 halo_sigma_px, f32 ghost_strength, f32 ghost_step,
                 int ghost_count);

} // namespace whale::flare


// ==== fringe (merged into PostStack.h) ====

// Fringe: chromatic aberration, the rainbow edge-splitting every real
// lens (and every cheap one) inflicts on bright/dark boundaries.
//
// Lateral chromatic aberration is a pure geometry effect: the lens bends
// each wavelength slightly differently, so the red image lands a hair
// larger than the green one and blue a hair smaller. The CPU model here
// samples the three channels at radially offset positions around the
// image centre — red pushed outward, blue pulled inward, green true —
// with the offset growing linearly with distance from the centre, which
// is the signature that separates it from a blur.
//
// `amount` is the fractional radial shift per pixel of radius: 0.01 moves
// edge samples by 5 px on a 500 px radius. The centre pixel never moves.
// Sampling is bilinear with clamped edges, from a snapshot of the input.



namespace whale::fringe {

// Chromatically shifted sample at float pixel position (x, y).
[[nodiscard]] Vec3 chromatic_sample(const std::vector<Vec3>& image, int width, int height, f32 x,
                                    f32 y, f32 amount);

// Whole-image pass. A size mismatch or non-finite amount leaves the image
// untouched (non-finite reads as 0).
void apply_chromatic_aberration(std::vector<Vec3>& image, int width, int height, f32 amount);

} // namespace whale::fringe


