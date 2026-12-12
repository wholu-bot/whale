#include "whale/renderer/PostStack.h"
#include "whale/renderer/ScreenSpace.h" // mottle declarations (meander bodies)

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <utility>

namespace whale::renderer {
namespace {

constexpr std::array<PostPassStage, kPostPassStageCount> kPassOrder = {
    PostPassStage::Ssao,         PostPassStage::Lighting, PostPassStage::Ssr,
    PostPassStage::Taa,          PostPassStage::MotionBlur, PostPassStage::DepthOfField,
    PostPassStage::Exposure,     PostPassStage::Bloom,    PostPassStage::Grading,
    PostPassStage::Tonemap,
};

constexpr std::array<PostPassStage, 9> kPostBudgetStages = {
    PostPassStage::Ssao,         PostPassStage::Ssr,       PostPassStage::Taa,
    PostPassStage::MotionBlur,   PostPassStage::DepthOfField, PostPassStage::Exposure,
    PostPassStage::Bloom,        PostPassStage::Grading,   PostPassStage::Tonemap,
};

constexpr std::array<PostPassBudget, kPostPassStageCount> kBudgets = {{
    {0.95f, 2.30f}, // Ssao
    {2.00f, 5.00f}, // Lighting
    {0.90f, 2.20f}, // Ssr
    {0.45f, 1.10f}, // Taa
    {0.25f, 0.65f}, // MotionBlur
    {0.30f, 0.75f}, // DepthOfField
    {0.05f, 0.05f}, // Exposure
    {0.40f, 0.85f}, // Bloom
    {0.25f, 0.55f}, // Grading
    {0.20f, 0.20f}, // Tonemap / UI composite row
}};

constexpr std::array<const char*, kPostPassStageCount> kPassNames = {
    "ssao", "lighting", "ssr", "taa", "motion_blur", "depth_of_field", "exposure", "bloom",
    "grading", "tonemap",
};

constexpr std::array<const char*, kPostStackEffectCount> kEffectNames = {
    "motion_blur", "depth_of_field", "grading", "vignette", "film_grain", "sharpen",
};

constexpr std::array<PostToggleCase, 14> kToggleMatrix = {{
    {"all_off", 0u},
    {"motion_blur_only", post_effect_bit(PostStackEffect::MotionBlur)},
    {"depth_of_field_only", post_effect_bit(PostStackEffect::DepthOfField)},
    {"grading_only", post_effect_bit(PostStackEffect::Grading)},
    {"vignette_only", post_effect_bit(PostStackEffect::Vignette)},
    {"film_grain_only", post_effect_bit(PostStackEffect::FilmGrain)},
    {"sharpen_only", post_effect_bit(PostStackEffect::Sharpen)},
    {"all_on", kPostEffectAll},
    {"all_on_minus_motion_blur", kPostEffectAll & ~post_effect_bit(PostStackEffect::MotionBlur)},
    {"all_on_minus_depth_of_field", kPostEffectAll & ~post_effect_bit(PostStackEffect::DepthOfField)},
    {"all_on_minus_grading", kPostEffectAll & ~post_effect_bit(PostStackEffect::Grading)},
    {"all_on_minus_vignette", kPostEffectAll & ~post_effect_bit(PostStackEffect::Vignette)},
    {"all_on_minus_film_grain", kPostEffectAll & ~post_effect_bit(PostStackEffect::FilmGrain)},
    {"all_on_minus_sharpen", kPostEffectAll & ~post_effect_bit(PostStackEffect::Sharpen)},
}};

// The UHD reference machine can only be validated at 720p and 1080p. A capture at any other
// size is evaluated against the nearer column so the harness still produces a meaningful
// verdict instead of skipping.
[[nodiscard]] bool is_1080p_budget(u32 width, u32 height) {
    const u64 pixels = static_cast<u64>(width) * static_cast<u64>(height);
    return pixels >= 1'500'000ull;
}

} // namespace

const char* post_pass_stage_name(PostPassStage stage) {
    const u32 index = static_cast<u32>(stage);
    return index < kPostPassStageCount ? kPassNames[index] : "unknown";
}

std::span<const PostPassStage> post_pass_order() {
    return kPassOrder;
}

PostPassBudget post_pass_budget(PostPassStage stage) {
    const u32 index = static_cast<u32>(stage);
    return index < kPostPassStageCount ? kBudgets[index] : PostPassBudget{};
}

const char* post_stack_effect_name(PostStackEffect effect) {
    const u32 index = static_cast<u32>(effect);
    return index < kPostStackEffectCount ? kEffectNames[index] : "unknown";
}

std::span<const PostToggleCase> post_toggle_matrix() {
    return kToggleMatrix;
}

std::span<const PostPassStage> post_stack_stages() {
    return kPostBudgetStages;
}

std::optional<PostPassStage> post_stage_for_pass_name(std::string_view pass_name) {
    struct Mapping {
        std::string_view prefix;
        PostPassStage stage;
    };
    // Order matters only where one prefix is a prefix of another; none are.
    static constexpr std::array<Mapping, 10> kMappings = {{
        {"ssao", PostPassStage::Ssao},
        {"lighting", PostPassStage::Lighting},
        {"ssr", PostPassStage::Ssr},
        {"taa", PostPassStage::Taa},
        {"motion_blur", PostPassStage::MotionBlur},
        {"dof", PostPassStage::DepthOfField},
        {"exposure", PostPassStage::Exposure},
        {"bloom", PostPassStage::Bloom},
        {"post.grade", PostPassStage::Grading},
        {"post.tonemap", PostPassStage::Tonemap},
    }};
    for (const Mapping& mapping : kMappings) {
        if (pass_name.starts_with(mapping.prefix)) {
            return mapping.stage;
        }
    }
    return std::nullopt;
}

PostBudgetReport evaluate_post_budget(std::span<const f32> measured_ms, u32 width, u32 height,
                                      f32 tolerance_ratio) {
    PostBudgetReport report;
    const bool wide = is_1080p_budget(width, height);
    report.limit_ms = kPostBudgetLimitMs;
    const f32 tolerance = tolerance_ratio > 0.0f ? tolerance_ratio : 1.0f;

    for (u32 index = 0; index < kPostPassStageCount; ++index) {
        report.measured_ms[index] = index < measured_ms.size() ? measured_ms[index] : 0.0f;
    }

    for (const PostPassStage stage : kPostBudgetStages) {
        const u32 index = static_cast<u32>(stage);
        const PostPassBudget budget = kBudgets[index];
        const f32 limit = (wide ? budget.ms_1080p : budget.ms_720p) * tolerance;
        const f32 measured = report.measured_ms[index];
        if (measured > limit + 1.0e-6f) {
            report.over_budget[index] = true;
            ++report.overruns;
        }
        report.total_ms += measured;
    }

    report.ok = report.overruns == 0 && report.total_ms <= kPostBudgetLimitMs * tolerance + 1.0e-6f;
    return report;
}

} // namespace whale::renderer
// ==== Braid.cpp (merged into PostStack) ====


namespace whale::braid {
namespace {

constexpr u8 kTagNull = 0x00;
constexpr u8 kTagBool = 0x01;
constexpr u8 kTagInt = 0x02;
constexpr u8 kTagReal = 0x03;
constexpr u8 kTagText = 0x04;
constexpr u8 kTagBlob = 0x05;
constexpr u8 kTagList = 0x06;
constexpr u8 kTagTable = 0x07;

// Deepest tree the encoder will walk. The decoder enforces the caller's own
// DecodeLimits; this bound only stops a pathological hand-built tree from
// recursing without limit on the encode side.
constexpr u32 kMaxEncodeDepth = 1024;

bool fail(Error* error, ErrorCode code, usize offset) {
    if (error != nullptr) {
        error->code = code;
        error->offset = offset;
    }
    return false;
}

void put_byte(Array<u8>& out, u8 byte) { out.push_back(byte); }

void put_varint(Array<u8>& out, u64 value) {
    do {
        u8 byte = static_cast<u8>(value & 0x7Fu);
        value >>= 7;
        if (value != 0) {
            byte = static_cast<u8>(byte | 0x80u);
        }
        put_byte(out, byte);
    } while (value != 0);
}

void put_bytes(Array<u8>& out, std::span<const u8> bytes) {
    for (const u8 byte : bytes) {
        put_byte(out, byte);
    }
}

bool encode_into(const Value& value, Array<u8>& out, u32 depth, Error* error) {
    if (depth > kMaxEncodeDepth) {
        return fail(error, ErrorCode::TooDeep, out.size());
    }
    switch (value.kind()) {
        case Kind::Null:
            put_byte(out, kTagNull);
            return true;
        case Kind::Bool:
            put_byte(out, kTagBool);
            put_byte(out, value.as_bool() ? u8{1} : u8{0});
            return true;
        case Kind::Int: {
            const i64 number = value.as_int();
            const u64 bits = static_cast<u64>(number);
            // Zigzag: nonnegative n -> 2n, negative n -> 2*|n| - 1. The
            // negative branch runs in unsigned arithmetic (~bits is |n| - 1)
            // so INT64_MIN stays exact instead of overflowing a signed type.
            const u64 zigzag = number >= 0 ? bits * 2u : (~bits) * 2u + 1u;
            put_byte(out, kTagInt);
            put_varint(out, zigzag);
            return true;
        }
        case Kind::Real: {
            const f64 number = value.as_real();
            if (!std::isfinite(number)) {
                return fail(error, ErrorCode::NotFinite, out.size());
            }
            u64 bits = 0;
            std::memcpy(&bits, &number, sizeof(bits));
            put_byte(out, kTagReal);
            for (u32 shift = 0; shift < 64; shift += 8) {
                put_byte(out, static_cast<u8>((bits >> shift) & 0xFFu));
            }
            return true;
        }
        case Kind::Text: {
            const std::string& text = value.as_text();
            put_byte(out, kTagText);
            put_varint(out, static_cast<u64>(text.size()));
            put_bytes(out, std::span<const u8>(reinterpret_cast<const u8*>(text.data()), text.size()));
            return true;
        }
        case Kind::Blob: {
            const Value::Blob& blob = value.as_blob();
            put_byte(out, kTagBlob);
            put_varint(out, static_cast<u64>(blob.size()));
            put_bytes(out, std::span<const u8>(blob.data(), blob.size()));
            return true;
        }
        case Kind::List: {
            const Value::List& list = value.as_list();
            put_byte(out, kTagList);
            put_varint(out, static_cast<u64>(list.size()));
            for (const Value& element : list) {
                if (!encode_into(element, out, depth + 1, error)) {
                    return false;
                }
            }
            return true;
        }
        case Kind::Table: {
            const Value::Table& table = value.as_table();
            // Canonical order: ascending keys. Sorting a view of pointers
            // keeps the caller's table untouched.
            std::vector<const std::pair<std::string, Value>*> entries;
            entries.reserve(table.size());
            for (const auto& entry : table) {
                entries.push_back(&entry);
            }
            std::sort(entries.begin(), entries.end(),
                      [](const auto* lhs, const auto* rhs) { return lhs->first < rhs->first; });
            for (usize index = 1; index < entries.size(); ++index) {
                if (entries[index]->first == entries[index - 1]->first) {
                    return fail(error, ErrorCode::DuplicateKey, out.size());
                }
            }
            put_byte(out, kTagTable);
            put_varint(out, static_cast<u64>(entries.size()));
            for (const auto* entry : entries) {
                put_varint(out, static_cast<u64>(entry->first.size()));
                put_bytes(out, std::span<const u8>(reinterpret_cast<const u8*>(entry->first.data()),
                                                   entry->first.size()));
                if (!encode_into(entry->second, out, depth + 1, error)) {
                    return false;
                }
            }
            return true;
        }
    }
    return fail(error, ErrorCode::BadTag, out.size());
}

bool is_valid_utf8(std::span<const u8> bytes) {
    usize index = 0;
    while (index < bytes.size()) {
        const u8 lead = bytes[index];
        if (lead < 0x80u) {
            ++index;
            continue;
        }
        u32 code_point = 0;
        usize extra = 0;
        u32 minimum = 0;
        if ((lead & 0xE0u) == 0xC0u) {
            code_point = lead & 0x1Fu;
            extra = 1;
            minimum = 0x80u;
        } else if ((lead & 0xF0u) == 0xE0u) {
            code_point = lead & 0x0Fu;
            extra = 2;
            minimum = 0x800u;
        } else if ((lead & 0xF8u) == 0xF0u) {
            code_point = lead & 0x07u;
            extra = 3;
            minimum = 0x10000u;
        } else {
            return false;
        }
        if (index + extra >= bytes.size()) {
            return false;
        }
        for (usize step = 1; step <= extra; ++step) {
            const u8 continuation = bytes[index + step];
            if ((continuation & 0xC0u) != 0x80u) {
                return false;
            }
            code_point = (code_point << 6) | static_cast<u32>(continuation & 0x3Fu);
        }
        // Reject overlong forms, UTF-16 surrogates, and values past U+10FFFF.
        if (code_point < minimum || code_point > 0x10FFFFu ||
            (code_point >= 0xD800u && code_point <= 0xDFFFu)) {
            return false;
        }
        index += extra + 1;
    }
    return true;
}

struct Decoder {
    std::span<const u8> input;
    const DecodeLimits& limits;
    Error* error = nullptr;
    usize pos = 0;
    usize items = 0;

    [[nodiscard]] usize remaining() const { return input.size() - pos; }

    bool fail_at(ErrorCode code, usize offset) const {
        if (error != nullptr) {
            error->code = code;
            error->offset = offset;
        }
        return false;
    }

    // Reads one unsigned LEB128 varint. Only the shortest form is accepted:
    // a value whose minimal encoding is shorter than the one present is
    // reported as NonCanonical at the varint's first byte.
    bool read_varint(u64& out) {
        const usize start = pos;
        u64 value = 0;
        u32 shift = 0;
        usize count = 0;
        while (true) {
            if (pos >= input.size()) {
                return fail_at(ErrorCode::Truncated, start);
            }
            const u8 byte = input[pos];
            ++pos;
            ++count;
            if (count == 10 && (byte & 0xFEu) != 0u && (byte & 0x80u) == 0u) {
                // The tenth byte may only contribute bit 63.
                if ((byte & 0x7Fu) > 1u) {
                    return fail_at(ErrorCode::NonCanonical, start);
                }
            }
            value |= static_cast<u64>(byte & 0x7Fu) << shift;
            shift += 7;
            if ((byte & 0x80u) == 0u) {
                break;
            }
            if (count >= 10) {
                return fail_at(ErrorCode::NonCanonical, start);
            }
        }
        usize minimal = 1;
        for (u64 rest = value; rest >= 0x80u; rest >>= 7) {
            ++minimal;
        }
        if (count != minimal) {
            return fail_at(ErrorCode::NonCanonical, start);
        }
        out = value;
        return true;
    }

    bool read_bytes(usize length, std::span<const u8>& out) {
        if (length > remaining()) {
            return fail_at(ErrorCode::Truncated, pos);
        }
        out = input.subspan(pos, length);
        pos += length;
        return true;
    }

    bool read_length(u64& out) {
        const usize start = pos;
        if (!read_varint(out)) {
            return false;
        }
        if (out > static_cast<u64>(std::numeric_limits<usize>::max())) {
            return fail_at(ErrorCode::TooLarge, start);
        }
        return true;
    }

    bool decode_into(Value& out, u32 depth) {
        const usize tag_offset = pos;
        if (pos >= input.size()) {
            return fail_at(ErrorCode::Truncated, tag_offset);
        }
        if (depth > limits.max_depth) {
            return fail_at(ErrorCode::TooDeep, tag_offset);
        }
        if (++items > limits.max_items) {
            return fail_at(ErrorCode::TooLarge, tag_offset);
        }
        const u8 tag = input[pos];
        ++pos;
        switch (tag) {
            case kTagNull:
                out = Value::null();
                return true;
            case kTagBool: {
                if (pos >= input.size()) {
                    return fail_at(ErrorCode::Truncated, pos);
                }
                const u8 payload = input[pos];
                if (payload > 1u) {
                    return fail_at(ErrorCode::BadTag, pos);
                }
                ++pos;
                out = Value::boolean(payload == 1u);
                return true;
            }
            case kTagInt: {
                u64 zigzag = 0;
                if (!read_varint(zigzag)) {
                    return false;
                }
                const u64 magnitude = zigzag >> 1;
                const i64 number =
                    (zigzag & 1u) != 0 ? -1 - static_cast<i64>(magnitude) : static_cast<i64>(magnitude);
                out = Value::integer(number);
                return true;
            }
            case kTagReal: {
                if (remaining() < 8) {
                    return fail_at(ErrorCode::Truncated, pos);
                }
                u64 bits = 0;
                for (u32 step = 0; step < 8; ++step) {
                    bits |= static_cast<u64>(input[pos + step]) << (step * 8);
                }
                pos += 8;
                f64 number = 0.0;
                std::memcpy(&number, &bits, sizeof(number));
                if (!std::isfinite(number)) {
                    return fail_at(ErrorCode::NotFinite, tag_offset);
                }
                out = Value::real(number);
                return true;
            }
            case kTagText: {
                u64 length = 0;
                if (!read_length(length)) {
                    return false;
                }
                const usize text_offset = pos;
                std::span<const u8> bytes;
                if (!read_bytes(static_cast<usize>(length), bytes)) {
                    return false;
                }
                if (!is_valid_utf8(bytes)) {
                    return fail_at(ErrorCode::InvalidText, text_offset);
                }
                out = Value::text(
                    std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size()));
                return true;
            }
            case kTagBlob: {
                u64 length = 0;
                if (!read_length(length)) {
                    return false;
                }
                std::span<const u8> bytes;
                if (!read_bytes(static_cast<usize>(length), bytes)) {
                    return false;
                }
                out = Value::blob(Value::Blob(bytes.begin(), bytes.end()));
                return true;
            }
            case kTagList: {
                u64 count = 0;
                if (!read_length(count)) {
                    return false;
                }
                // Every element occupies at least one byte, so a count
                // larger than what remains can never be satisfied.
                if (count > static_cast<u64>(remaining())) {
                    return fail_at(ErrorCode::Truncated, pos);
                }
                Value::List list;
                list.reserve(static_cast<usize>(count));
                for (u64 index = 0; index < count; ++index) {
                    Value element;
                    if (!decode_into(element, depth + 1)) {
                        return false;
                    }
                    list.push_back(std::move(element));
                }
                out = Value::list(std::move(list));
                return true;
            }
            case kTagTable: {
                u64 pairs = 0;
                if (!read_length(pairs)) {
                    return false;
                }
                if (pairs > static_cast<u64>(remaining())) {
                    return fail_at(ErrorCode::Truncated, pos);
                }
                Value::Table table;
                table.reserve(static_cast<usize>(pairs));
                std::vector<std::pair<std::string, usize>> key_offsets;
                key_offsets.reserve(static_cast<usize>(pairs));
                for (u64 index = 0; index < pairs; ++index) {
                    if (++items > limits.max_items) {
                        return fail_at(ErrorCode::TooLarge, pos);
                    }
                    const usize key_offset = pos;
                    u64 key_length = 0;
                    if (!read_length(key_length)) {
                        return false;
                    }
                    std::span<const u8> key_bytes;
                    if (!read_bytes(static_cast<usize>(key_length), key_bytes)) {
                        return false;
                    }
                    if (!is_valid_utf8(key_bytes)) {
                        return fail_at(ErrorCode::InvalidText, key_offset);
                    }
                    std::string key(reinterpret_cast<const char*>(key_bytes.data()), key_bytes.size());
                    Value element;
                    if (!decode_into(element, depth + 1)) {
                        return false;
                    }
                    key_offsets.emplace_back(key, key_offset);
                    table.emplace_back(std::move(key), std::move(element));
                }
                std::vector<std::pair<std::string, usize>> sorted = key_offsets;
                std::sort(sorted.begin(), sorted.end(),
                          [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });
                for (usize index = 1; index < sorted.size(); ++index) {
                    if (sorted[index].first == sorted[index - 1].first) {
                        return fail_at(ErrorCode::DuplicateKey, sorted[index].second);
                    }
                }
                out = Value::table(std::move(table));
                return true;
            }
            default:
                return fail_at(ErrorCode::BadTag, tag_offset);
        }
    }
};

} // namespace

bool Value::operator==(const Value& other) const {
    if (is_table() && other.is_table()) {
        const Table& mine = as_table();
        const Table& theirs = other.as_table();
        if (mine.size() != theirs.size()) {
            return false;
        }
        for (const auto& entry : mine) {
            const Value* match = other.find(entry.first);
            if (match == nullptr || *match != entry.second) {
                return false;
            }
        }
        return true;
    }
    return storage_ == other.storage_;
}

bool Value::push(Value value) {
    if (!is_list()) {
        return false;
    }
    std::get<List>(storage_).push_back(std::move(value));
    return true;
}

bool Value::set(std::string key, Value value) {
    if (!is_table()) {
        return false;
    }
    Table& table = std::get<Table>(storage_);
    for (auto& entry : table) {
        if (entry.first == key) {
            entry.second = std::move(value);
            return true;
        }
    }
    table.emplace_back(std::move(key), std::move(value));
    std::sort(table.begin(), table.end(),
              [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });
    return true;
}

const Value* Value::find(std::string_view key) const {
    if (!is_table()) {
        return nullptr;
    }
    for (const auto& entry : std::get<Table>(storage_)) {
        if (entry.first == key) {
            return &entry.second;
        }
    }
    return nullptr;
}

Value* Value::find(std::string_view key) {
    if (!is_table()) {
        return nullptr;
    }
    for (auto& entry : std::get<Table>(storage_)) {
        if (entry.first == key) {
            return &entry.second;
        }
    }
    return nullptr;
}

bool encode_value(const Value& value, Array<u8>& out, Error* error) {
    out.clear();
    if (error != nullptr) {
        *error = Error{};
    }
    // Encode into a scratch buffer so a refusal never leaves a partial
    // stream behind in the caller's buffer.
    Array<u8> scratch;
    if (!encode_into(value, scratch, 0, error)) {
        return false;
    }
    out = std::move(scratch);
    return true;
}

bool decode_value(std::span<const u8> input, Value& out, const DecodeLimits& limits, Error* error,
                  usize* consumed) {
    if (error != nullptr) {
        *error = Error{};
    }
    if (input.size() > limits.max_input_bytes) {
        return fail(error, ErrorCode::TooLarge, 0);
    }
    Decoder decoder{input, limits, error};
    Value decoded;
    if (!decoder.decode_into(decoded, 0)) {
        return false;
    }
    if (consumed != nullptr) {
        *consumed = decoder.pos;
    } else if (decoder.pos != input.size()) {
        return fail(error, ErrorCode::TrailingData, decoder.pos);
    }
    out = std::move(decoded);
    return true;
}

} // namespace whale::braid

// ==== Trail.cpp (merged into PostStack) ====


namespace whale::trail {
namespace {

bool is_name_start(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
}

bool is_name_char(char c) {
    return is_name_start(c) || (c >= '0' && c <= '9') || c == '-';
}

bool fail(Error* error, ErrorCode code, usize offset) {
    if (error != nullptr) {
        error->code = code;
        error->offset = offset;
    }
    return false;
}

} // namespace

std::optional<Path> Path::parse(std::string_view text, Error* error) {
    if (error != nullptr) {
        *error = Error{};
    }
    Path path;
    path.source_ = std::string(text);

    usize pos = 0;
    bool after_dot = false;
    while (pos < text.size()) {
        const char c = text[pos];
        if (c == '.') {
            if (after_dot || path.segments_.empty()) {
                fail(error, ErrorCode::EmptySegment, pos);
                return std::nullopt;
            }
            after_dot = true;
            ++pos;
            if (pos >= text.size()) {
                fail(error, ErrorCode::EmptySegment, pos);
                return std::nullopt;
            }
            continue;
        }
        if (c == '[') {
            const usize bracket_offset = pos;
            ++pos;
            if (pos >= text.size()) {
                fail(error, ErrorCode::UnterminatedBracket, bracket_offset);
                return std::nullopt;
            }
            Segment segment;
            if (text[pos] == '*') {
                segment.kind = SegmentKind::Wildcard;
                ++pos;
            } else {
                const bool negative = text[pos] == '-';
                if (negative) {
                    ++pos;
                }
                if (pos >= text.size() || text[pos] < '0' || text[pos] > '9') {
                    fail(error, ErrorCode::BadIndex, pos);
                    return std::nullopt;
                }
                u64 magnitude = 0;
                const u64 limit = negative
                                      ? static_cast<u64>(std::numeric_limits<i64>::max()) + 1u
                                      : static_cast<u64>(std::numeric_limits<i64>::max());
                while (pos < text.size() && text[pos] >= '0' && text[pos] <= '9') {
                    const u64 digit = static_cast<u64>(text[pos] - '0');
                    if (magnitude > (limit - digit) / 10u) {
                        fail(error, ErrorCode::BadIndex, pos);
                        return std::nullopt;
                    }
                    magnitude = magnitude * 10u + digit;
                    ++pos;
                }
                segment.kind = SegmentKind::Index;
                segment.index = negative ? -static_cast<i64>(magnitude - 1u) - 1
                                         : static_cast<i64>(magnitude);
            }
            if (pos >= text.size()) {
                fail(error, ErrorCode::UnterminatedBracket, bracket_offset);
                return std::nullopt;
            }
            if (text[pos] != ']') {
                fail(error, ErrorCode::BadIndex, pos);
                return std::nullopt;
            }
            ++pos;
            path.segments_.push_back(std::move(segment));
            after_dot = false;
            continue;
        }
        if (is_name_start(c)) {
            if (!path.segments_.empty() && !after_dot) {
                fail(error, ErrorCode::ExpectedSeparator, pos);
                return std::nullopt;
            }
            const usize start = pos;
            while (pos < text.size() && is_name_char(text[pos])) {
                ++pos;
            }
            Segment segment;
            segment.kind = SegmentKind::Name;
            segment.name = std::string(text.substr(start, pos - start));
            path.segments_.push_back(std::move(segment));
            after_dot = false;
            continue;
        }
        fail(error, ErrorCode::BadNameStart, pos);
        return std::nullopt;
    }
    return path;
}

bool Path::has_wildcard() const {
    for (const Segment& segment : segments_) {
        if (segment.kind == SegmentKind::Wildcard) {
            return true;
        }
    }
    return false;
}

template <typename ValueT>
ValueT* Path::step_into(ValueT* current, const Segment& segment) {
    switch (segment.kind) {
        case SegmentKind::Name:
            if (!current->is_table()) {
                return nullptr;
            }
            return current->find(segment.name);
        case SegmentKind::Index: {
            if (!current->is_list()) {
                return nullptr;
            }
            // as_list()/find() return mutable containers on a mutable Value
            // and const ones on a const Value, so this one body serves both
            // overloads.
            auto& list = current->as_list();
            const i64 size = static_cast<i64>(list.size());
            const i64 resolved = segment.index >= 0 ? segment.index : size + segment.index;
            if (resolved < 0 || resolved >= size) {
                return nullptr;
            }
            return &list[static_cast<usize>(resolved)];
        }
        case SegmentKind::Wildcard:
            return nullptr; // resolve_all's fan-out handles wildcards, never here.
    }
    return nullptr;
}

template <typename ValueT>
void Path::collect_matches(const std::vector<Segment>& segments, usize index, ValueT* current,
                           std::vector<ValueT*>& out) {
    if (index >= segments.size()) {
        out.push_back(current);
        return;
    }
    const Segment& segment = segments[index];
    if (segment.kind == SegmentKind::Wildcard) {
        if (current->is_list()) {
            for (auto& element : current->as_list()) {
                collect_matches<ValueT>(segments, index + 1, &element, out);
            }
        } else if (current->is_table()) {
            for (auto& entry : current->as_table()) {
                collect_matches<ValueT>(segments, index + 1, &entry.second, out);
            }
        }
        return;
    }
    ValueT* next = step_into<ValueT>(current, segment);
    if (next != nullptr) {
        collect_matches(segments, index + 1, next, out);
    }
}

const braid::Value* Path::resolve(const braid::Value& root) const {
    const braid::Value* current = &root;
    for (const Segment& segment : segments_) {
        if (segment.kind == SegmentKind::Wildcard) {
            return nullptr;
        }
        current = step_into(current, segment);
        if (current == nullptr) {
            return nullptr;
        }
    }
    return current;
}

braid::Value* Path::resolve(braid::Value& root) const {
    braid::Value* current = &root;
    for (const Segment& segment : segments_) {
        if (segment.kind == SegmentKind::Wildcard) {
            return nullptr;
        }
        current = step_into(current, segment);
        if (current == nullptr) {
            return nullptr;
        }
    }
    return current;
}

std::vector<const braid::Value*> Path::resolve_all(const braid::Value& root) const {
    std::vector<const braid::Value*> out;
    collect_matches<const braid::Value>(segments_, 0, &root, out);
    return out;
}

std::vector<braid::Value*> Path::resolve_all(braid::Value& root) const {
    std::vector<braid::Value*> out;
    collect_matches<braid::Value>(segments_, 0, &root, out);
    return out;
}

const braid::Value* get(const braid::Value& root, std::string_view text) {
    const std::optional<Path> path = Path::parse(text);
    if (!path.has_value()) {
        return nullptr;
    }
    return path->resolve(root);
}

} // namespace whale::trail

// ==== Sway.cpp (merged into PostStack) ====


namespace whale::sway {
namespace {

constexpr f64 kBackOvershoot = 1.70158;
constexpr f64 kBounceScale = 7.5625;
constexpr f64 kBounceDivisor = 2.75;

f64 clamp01(f64 t) {
    if (!std::isfinite(t)) {
        return 0.0;
    }
    return std::clamp(t, 0.0, 1.0);
}

f64 bounce_out(f64 t) {
    if (t < 1.0 / kBounceDivisor) {
        return kBounceScale * t * t;
    }
    if (t < 2.0 / kBounceDivisor) {
        const f64 shifted = t - 1.5 / kBounceDivisor;
        return kBounceScale * shifted * shifted + 0.75;
    }
    if (t < 2.5 / kBounceDivisor) {
        const f64 shifted = t - 2.25 / kBounceDivisor;
        return kBounceScale * shifted * shifted + 0.9375;
    }
    const f64 shifted = t - 2.625 / kBounceDivisor;
    return kBounceScale * shifted * shifted + 0.984375;
}

f64 identity(f64 t) { return t; }

// Evaluates one curve strictly inside (0, 1); apply() pins the ends.
f64 evaluate(Curve curve, f64 t) {
    switch (curve) {
        case Curve::Linear:
            return t;
        case Curve::QuadraticIn:
            return t * t;
        case Curve::QuadraticOut: {
            const f64 u = 1.0 - t;
            return 1.0 - u * u;
        }
        case Curve::QuadraticInOut: {
            if (t < 0.5) {
                return 2.0 * t * t;
            }
            const f64 u = -2.0 * t + 2.0;
            return 1.0 - u * u / 2.0;
        }
        case Curve::CubicIn:
            return t * t * t;
        case Curve::CubicOut: {
            const f64 u = 1.0 - t;
            return 1.0 - u * u * u;
        }
        case Curve::CubicInOut: {
            if (t < 0.5) {
                return 4.0 * t * t * t;
            }
            const f64 u = -2.0 * t + 2.0;
            return 1.0 - u * u * u / 2.0;
        }
        case Curve::QuarticIn: {
            const f64 t2 = t * t;
            return t2 * t2;
        }
        case Curve::QuarticOut: {
            const f64 u = 1.0 - t;
            const f64 u2 = u * u;
            return 1.0 - u2 * u2;
        }
        case Curve::QuarticInOut: {
            if (t < 0.5) {
                const f64 t2 = t * t;
                return 8.0 * t2 * t2;
            }
            const f64 u = -2.0 * t + 2.0;
            const f64 u2 = u * u;
            return 1.0 - u2 * u2 / 2.0;
        }
        case Curve::QuinticIn: {
            const f64 t2 = t * t;
            return t2 * t2 * t;
        }
        case Curve::QuinticOut: {
            const f64 u = 1.0 - t;
            const f64 u2 = u * u;
            return 1.0 - u2 * u2 * u;
        }
        case Curve::QuinticInOut: {
            if (t < 0.5) {
                const f64 t2 = t * t;
                return 16.0 * t2 * t2 * t;
            }
            const f64 u = -2.0 * t + 2.0;
            const f64 u2 = u * u;
            return 1.0 - u2 * u2 * u / 2.0;
        }
        case Curve::SineIn:
            return 1.0 - std::cos(std::numbers::pi * t / 2.0);
        case Curve::SineOut:
            return std::sin(std::numbers::pi * t / 2.0);
        case Curve::SineInOut:
            return -(std::cos(std::numbers::pi * t) - 1.0) / 2.0;
        case Curve::ExponentialIn:
            return std::pow(2.0, 10.0 * t - 10.0);
        case Curve::ExponentialOut:
            return 1.0 - std::pow(2.0, -10.0 * t);
        case Curve::ExponentialInOut: {
            if (t < 0.5) {
                return std::pow(2.0, 20.0 * t - 10.0) / 2.0;
            }
            return (2.0 - std::pow(2.0, -20.0 * t + 10.0)) / 2.0;
        }
        case Curve::CircularIn:
            return 1.0 - std::sqrt(1.0 - t * t);
        case Curve::CircularOut: {
            const f64 u = t - 1.0;
            return std::sqrt(1.0 - u * u);
        }
        case Curve::CircularInOut: {
            if (t < 0.5) {
                const f64 u = 2.0 * t;
                return (1.0 - std::sqrt(1.0 - u * u)) / 2.0;
            }
            const f64 u = 2.0 * t - 2.0;
            return (std::sqrt(1.0 - u * u) + 1.0) / 2.0;
        }
        case Curve::BackIn: {
            const f64 c3 = kBackOvershoot + 1.0;
            return c3 * t * t * t - kBackOvershoot * t * t;
        }
        case Curve::BackOut: {
            const f64 c3 = kBackOvershoot + 1.0;
            const f64 u = t - 1.0;
            return 1.0 + c3 * u * u * u + kBackOvershoot * u * u;
        }
        case Curve::BackInOut: {
            const f64 c2 = kBackOvershoot * 1.525;
            if (t < 0.5) {
                const f64 u = 2.0 * t;
                return (u * u * ((c2 + 1.0) * u - c2)) / 2.0;
            }
            const f64 u = 2.0 * t - 2.0;
            return (u * u * ((c2 + 1.0) * u + c2) + 2.0) / 2.0;
        }
        case Curve::BounceOut:
            return bounce_out(t);
        case Curve::BounceIn:
            return 1.0 - bounce_out(1.0 - t);
        case Curve::BounceInOut: {
            if (t < 0.5) {
                return (1.0 - bounce_out(1.0 - 2.0 * t)) / 2.0;
            }
            return (1.0 + bounce_out(2.0 * t - 1.0)) / 2.0;
        }
        case Curve::ElasticIn: {
            const f64 c4 = 2.0 * std::numbers::pi / 3.0;
            return -std::pow(2.0, 10.0 * t - 10.0) * std::sin((t * 10.0 - 10.75) * c4);
        }
        case Curve::ElasticOut: {
            const f64 c4 = 2.0 * std::numbers::pi / 3.0;
            return std::pow(2.0, -10.0 * t) * std::sin((t * 10.0 - 0.75) * c4) + 1.0;
        }
        case Curve::ElasticInOut: {
            const f64 c5 = 2.0 * std::numbers::pi / 4.5;
            if (t < 0.5) {
                return -(std::pow(2.0, 20.0 * t - 10.0) * std::sin((20.0 * t - 11.125) * c5)) / 2.0;
            }
            return (std::pow(2.0, -20.0 * t + 10.0) * std::sin((20.0 * t - 11.125) * c5)) / 2.0 + 1.0;
        }
        case Curve::Smoothstep:
            return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
        case Curve::Count:
            return t;
    }
    return t;
}

constexpr std::array<Curve, 32> kAllCurves = {
    Curve::Linear,          Curve::QuadraticIn,   Curve::QuadraticOut,   Curve::QuadraticInOut,
    Curve::CubicIn,         Curve::CubicOut,      Curve::CubicInOut,     Curve::QuarticIn,
    Curve::QuarticOut,      Curve::QuarticInOut,  Curve::QuinticIn,      Curve::QuinticOut,
    Curve::QuinticInOut,    Curve::SineIn,        Curve::SineOut,        Curve::SineInOut,
    Curve::ExponentialIn,   Curve::ExponentialOut, Curve::ExponentialInOut, Curve::CircularIn,
    Curve::CircularOut,     Curve::CircularInOut, Curve::BackIn,         Curve::BackOut,
    Curve::BackInOut,       Curve::BounceIn,      Curve::BounceOut,      Curve::BounceInOut,
    Curve::ElasticIn,       Curve::ElasticOut,    Curve::ElasticInOut,   Curve::Smoothstep,
};

constexpr std::array<std::string_view, 32> kNames = {
    "linear",          "quadratic_in",   "quadratic_out",   "quadratic_in_out",
    "cubic_in",        "cubic_out",      "cubic_in_out",    "quartic_in",
    "quartic_out",     "quartic_in_out", "quintic_in",      "quintic_out",
    "quintic_in_out",  "sine_in",        "sine_out",        "sine_in_out",
    "exponential_in",  "exponential_out", "exponential_in_out", "circular_in",
    "circular_out",    "circular_in_out", "back_in",        "back_out",
    "back_in_out",     "bounce_in",      "bounce_out",      "bounce_in_out",
    "elastic_in",      "elastic_out",    "elastic_in_out",  "smoothstep",
};

} // namespace

std::span<const Curve> all_curves() { return kAllCurves; }

std::string_view name_of(Curve curve) {
    const usize index = static_cast<usize>(curve);
    if (index >= kNames.size()) {
        return kNames.front();
    }
    return kNames[index];
}

std::optional<Curve> curve_from_name(std::string_view name) {
    for (const Curve curve : kAllCurves) {
        if (name_of(curve) == name) {
            return curve;
        }
    }
    return std::nullopt;
}

f64 apply(Curve curve, f64 t) {
    const f64 clamped = clamp01(t);
    if (clamped <= 0.0) {
        return 0.0;
    }
    if (clamped >= 1.0) {
        return 1.0;
    }
    return evaluate(curve, clamped);
}

f64 flip_curve(Function function, f64 t) {
    const f64 clamped = clamp01(t);
    const Function base = function != nullptr ? function : &identity;
    return 1.0 - base(1.0 - clamped);
}

f64 inout_curve(Function function, f64 t) {
    const f64 clamped = clamp01(t);
    const Function base = function != nullptr ? function : &identity;
    if (clamped < 0.5) {
        return base(clamped * 2.0) / 2.0;
    }
    return 1.0 - base((1.0 - clamped) * 2.0) / 2.0;
}

} // namespace whale::sway

// ==== Tween.cpp (merged into PostStack) ====


namespace whale::tween {
namespace {

f64 finite_or_zero(f64 value) { return std::isfinite(value) ? value : 0.0; }

f64 clamp01(f64 value) { return std::clamp(finite_or_zero(value), 0.0, 1.0); }

f64 non_negative(f64 value) { return std::max(finite_or_zero(value), 0.0); }

} // namespace

f64 Tween::value() const {
    const f64 start = finite_or_zero(from);
    const f64 end = finite_or_zero(to);
    const f64 local = finite_or_zero(elapsed) - non_negative(delay);
    if (local < 0.0) {
        return start;
    }
    const f64 span = non_negative(duration);
    if (span <= 0.0) {
        return end;
    }
    const f64 t = clamp01(local / span);
    return start + (end - start) * sway::apply(curve, t);
}

bool Tween::tick(f64 dt) {
    if (finished) {
        return false;
    }
    elapsed += non_negative(dt);
    const f64 span = non_negative(duration);
    if (finite_or_zero(elapsed) - non_negative(delay) >= span) {
        finished = true;
        return true;
    }
    return false;
}

Tweener::Handle Tweener::add(Tween tween, UpdateCallback on_update, CompleteCallback on_complete) {
    const Handle id = next_id_++;
    entries_.push_back(Entry{id, std::move(tween), std::move(on_update), std::move(on_complete)});
    return id;
}

bool Tweener::cancel(Handle handle) {
    for (usize i = 0; i < entries_.size(); ++i) {
        if (entries_[i].id == handle) {
            entries_.erase(entries_.begin() + static_cast<std::ptrdiff_t>(i));
            return true;
        }
    }
    return false;
}

usize Tweener::tick(f64 dt) {
    // Snapshot ids: callbacks may add/cancel; additions wait a tick,
    // cancellations are honored when their id comes up.
    std::vector<Handle> order;
    order.reserve(entries_.size());
    for (const Entry& entry : entries_) {
        order.push_back(entry.id);
    }

    usize updated = 0;
    for (const Handle id : order) {
        Entry* found = nullptr;
        for (Entry& entry : entries_) {
            if (entry.id == id) {
                found = &entry;
                break;
            }
        }
        if (found == nullptr) {
            continue;
        }
        // Copy callbacks out: on_update may mutate entries_ (add/cancel
        // reallocates), invalidating `found` while we call into it.
        UpdateCallback on_update = found->on_update;
        CompleteCallback on_complete = found->on_complete;
        const bool just_finished = found->tween.tick(dt);
        const f64 current = found->tween.value();
        if (on_update) {
            on_update(current);
        }
        ++updated;
        if (just_finished) {
            // Remove before completing so the callback observes the
            // tween as gone and may safely re-add. If the update callback
            // cancelled this tween itself, completion is suppressed.
            bool still_there = false;
            for (const Entry& entry : entries_) {
                still_there = still_there || entry.id == id;
            }
            if (still_there) {
                cancel(id);
                if (on_complete) {
                    on_complete();
                }
            }
        }
    }
    return updated;
}

void Tweener::clear() { entries_.clear(); }

} // namespace whale::tween

// ==== Meander.cpp (merged into PostStack) ====


namespace whale::meander {
namespace {

bool is_finite(const Vec3& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

Vec3 normalized_or_zero(const Vec3& value) {
    const f32 magnitude = length(value);
    if (!(magnitude > 1e-12f)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    return value / magnitude;
}

f32 clamp01(f64 value) {
    if (!std::isfinite(value)) {
        return 0.0f;
    }
    return static_cast<f32>(std::clamp(value, 0.0, 1.0));
}

} // namespace

Meander::Meander(std::vector<Vec3> points, bool closed)
    : points_(std::move(points)), closed_(closed) {
    const usize minimum = closed_ ? 3 : 2;
    valid_ = points_.size() >= minimum &&
             std::all_of(points_.begin(), points_.end(), is_finite);
    if (!valid_) {
        return;
    }
    segments_ = closed_ ? points_.size() : points_.size() - 1;

    const usize sample_count = segments_ * kSamplesPerSegment + 1;
    samples_.reserve(sample_count);
    cumulative_.reserve(sample_count);
    f32 travelled = 0.0f;
    for (usize segment = 0; segment < segments_; ++segment) {
        for (usize step = 0; step < kSamplesPerSegment; ++step) {
            const Vec3 point =
                evaluate(segment, static_cast<f32>(step) / static_cast<f32>(kSamplesPerSegment));
            if (!samples_.empty()) {
                travelled += whale::length(point - samples_.back());
            }
            samples_.push_back(point);
            cumulative_.push_back(travelled);
        }
    }
    const Vec3 end = evaluate(segments_ - 1, 1.0f);
    travelled += whale::length(end - samples_.back());
    samples_.push_back(end);
    cumulative_.push_back(travelled);
    length_ = travelled;
}

Vec3 Meander::control_point(isize index) const {
    const isize count = static_cast<isize>(points_.size());
    if (closed_) {
        isize wrapped = index % count;
        if (wrapped < 0) {
            wrapped += count;
        }
        return points_[static_cast<usize>(wrapped)];
    }
    // Open paths phantom-duplicate the end points.
    const isize clamped = std::clamp(index, isize{0}, count - 1);
    return points_[static_cast<usize>(clamped)];
}

Vec3 Meander::evaluate(usize segment, f32 local_t) const {
    const Vec3 p0 = control_point(static_cast<isize>(segment) - 1);
    const Vec3 p1 = control_point(static_cast<isize>(segment));
    const Vec3 p2 = control_point(static_cast<isize>(segment) + 1);
    const Vec3 p3 = control_point(static_cast<isize>(segment) + 2);
    const f32 t = local_t;
    const f32 t2 = t * t;
    const f32 t3 = t2 * t;
    return (p1 * 2.0f + (p2 - p0) * t + (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * t2 +
            (p1 * 3.0f - p0 - p2 * 3.0f + p3) * t3) *
           0.5f;
}

Vec3 Meander::evaluate_derivative(usize segment, f32 local_t) const {
    const Vec3 p0 = control_point(static_cast<isize>(segment) - 1);
    const Vec3 p1 = control_point(static_cast<isize>(segment));
    const Vec3 p2 = control_point(static_cast<isize>(segment) + 1);
    const Vec3 p3 = control_point(static_cast<isize>(segment) + 2);
    const f32 t = local_t;
    // d/dt of the position polynomial, without the leading 0.5 folded away.
    return ((p2 - p0) + (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * (2.0f * t) +
            (p1 * 3.0f - p0 - p2 * 3.0f + p3) * (3.0f * t * t)) *
           0.5f;
}

Vec3 Meander::point_at_parameter(f32 t) const {
    if (!valid_) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 clamped = clamp01(static_cast<f64>(t));
    const f32 scaled = clamped * static_cast<f32>(segments_);
    const usize segment = std::min(static_cast<usize>(scaled), segments_ - 1);
    return evaluate(segment, scaled - static_cast<f32>(segment));
}

Vec3 Meander::tangent_at_parameter(f32 t) const {
    if (!valid_) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 clamped = clamp01(static_cast<f64>(t));
    const f32 scaled = clamped * static_cast<f32>(segments_);
    const usize segment = std::min(static_cast<usize>(scaled), segments_ - 1);
    return normalized_or_zero(evaluate_derivative(segment, scaled - static_cast<f32>(segment)));
}

f32 Meander::parameter_at_distance(f32 distance) const {
    if (!valid_ || !(length_ > 0.0f)) {
        return 0.0f;
    }
    const f32 clamped = std::clamp(distance, 0.0f, length_);
    const auto upper = std::upper_bound(cumulative_.begin(), cumulative_.end(), clamped);
    if (upper == cumulative_.begin()) {
        return 0.0f;
    }
    if (upper == cumulative_.end()) {
        return 1.0f;
    }
    const usize index = static_cast<usize>(upper - cumulative_.begin());
    const f32 span = cumulative_[index] - cumulative_[index - 1];
    const f32 fraction = span > 0.0f ? (clamped - cumulative_[index - 1]) / span : 0.0f;
    const f32 sample_span = 1.0f / (static_cast<f32>(segments_) * static_cast<f32>(kSamplesPerSegment));
    return (static_cast<f32>(index - 1) + fraction) * sample_span;
}

Vec3 Meander::point_at_distance(f32 distance) const {
    if (!valid_) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    return point_at_parameter(parameter_at_distance(distance));
}

Vec3 Meander::tangent_at_distance(f32 distance) const {
    if (!valid_) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    return tangent_at_parameter(parameter_at_distance(distance));
}

} // namespace whale::meander

// ==== Weave.cpp (merged into PostStack) ====


namespace whale::weave {
namespace {

constexpr f32 kTwoPi = 2.0f * std::numbers::pi_v<f32>;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 smoothstep_down(f32 hi, f32 lo, f32 x) {
    if (hi == lo) {
        return x <= lo ? 1.0f : 0.0f;
    }
    const f32 t = std::clamp((x - hi) / (lo - hi), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

} // namespace

f32 checkerboard(f32 x, f32 y, f32 scale) {
    const f32 cell = std::max(finite_or_zero(scale), 1e-6f);
    const auto cx = static_cast<long long>(std::floor(finite_or_zero(x) / cell));
    const auto cy = static_cast<long long>(std::floor(finite_or_zero(y) / cell));
    const long long parity = ((cx + cy) % 2 + 2) % 2;
    return parity == 0 ? 0.0f : 1.0f;
}

f32 stripes(f32 x, f32 y, Vec2 direction, f32 period, f32 duty, f32 softness) {
    const f32 len = length(direction);
    Vec2 dir{1.0f, 0.0f};
    if (len > 1e-12f && std::isfinite(len)) {
        dir = direction / len;
    }
    const f32 safe_period = std::max(finite_or_zero(period), 1e-6f);
    const f32 safe_duty = saturate(duty);
    const f32 safe_soft = std::clamp(finite_or_zero(softness), 0.0f, 0.5f);
    const f32 along = finite_or_zero(x) * dir.x + finite_or_zero(y) * dir.y;
    f32 phase = std::fmod(along / safe_period, 1.0f);
    if (phase < 0.0f) {
        phase += 1.0f;
    }
    if (safe_soft <= 0.0f) {
        return phase < safe_duty ? 1.0f : 0.0f;
    }
    // 1 inside the band [0, duty], falling to 0 across `soft` past the
    // duty edge. The seam at phase 0/1 is the band's other edge and stays
    // hard, as in classic stripe functions.
    return smoothstep_down(safe_duty + safe_soft, safe_duty - safe_soft, phase);
}

f32 marble(f32 x, f32 y, f32 frequency, f32 turbulence, u32 seed) {
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const f32 warp = finite_or_zero(turbulence) * mottle::fbm(fx, fy, 4, 2.0f, 0.5f, seed);
    const f32 wave = std::sin((fx + warp) * finite_or_zero(frequency));
    return 0.5f + 0.5f * wave;
}

f32 wood_rings(f32 x, f32 y, Vec2 center, f32 frequency, f32 turbulence, f32 sharpness, u32 seed) {
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const f32 dist = length(Vec2{fx - finite_or_zero(center.x), fy - finite_or_zero(center.y)});
    const f32 warp = finite_or_zero(turbulence) * mottle::fbm(fx, fy, 4, 2.0f, 0.5f, seed);
    const f32 wave = 0.5f + 0.5f * std::sin((dist + warp) * finite_or_zero(frequency) * kTwoPi);
    const f32 exponent = std::max(finite_or_zero(sharpness), 0.05f);
    return std::pow(std::clamp(wave, 0.0f, 1.0f), exponent);
}

f32 brick_pattern(f32 x, f32 y, f32 brick_w, f32 brick_h, f32 mortar) {
    const f32 bw = finite_or_zero(brick_w);
    const f32 bh = finite_or_zero(brick_h);
    if (!(bw > 0.0f) || !(bh > 0.0f)) {
        return 0.0f;
    }
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const long long row = static_cast<long long>(std::floor(fy / bh));
    const bool odd_row = ((row % 2) + 2) % 2 == 1;
    const f32 offset = odd_row ? bw * 0.5f : 0.0f;
    f32 local_x = std::fmod((fx + offset) / bw, 1.0f);
    if (local_x < 0.0f) {
        local_x += 1.0f;
    }
    f32 local_y = std::fmod(fy / bh, 1.0f);
    if (local_y < 0.0f) {
        local_y += 1.0f;
    }
    const f32 edge = std::min(std::min(local_x, 1.0f - local_x) * bw, std::min(local_y, 1.0f - local_y) * bh);
    const f32 half_mortar = std::max(finite_or_zero(mortar), 0.0f) * 0.5f;
    return edge < half_mortar ? 0.0f : 1.0f;
}

f32 plaid(f32 x, f32 y, f32 period, f32 angle_radians) {
    const f32 angle = finite_or_zero(angle_radians);
    const Vec2 warp_dir{std::cos(angle), std::sin(angle)};
    const Vec2 weft_dir{-std::sin(angle), std::cos(angle)};
    const f32 warp = stripes(x, y, warp_dir, period, 0.5f, 0.05f);
    const f32 weft = stripes(x, y, weft_dir, period, 0.5f, 0.05f);
    return std::max(warp, weft);
}

f32 polka_dots(f32 x, f32 y, f32 radius, f32 spacing) {
    const f32 r = std::max(finite_or_zero(radius), 0.0f);
    const f32 s = finite_or_zero(spacing);
    if (!(r > 0.0f) || !(s > 0.0f)) {
        return 0.0f;
    }
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const long long row = static_cast<long long>(std::floor(fy / s));
    f32 best = std::numeric_limits<f32>::max();
    for (long long candidate = row - 1; candidate <= row + 1; ++candidate) {
        const bool odd = ((candidate % 2) + 2) % 2 == 1;
        const f32 offset = odd ? s * 0.5f : 0.0f;
        f32 local_x = std::fmod((fx + offset) / s, 1.0f);
        if (local_x < 0.0f) {
            local_x += 1.0f;
        }
        const f32 dx = local_x * s - s * 0.5f;
        const f32 dy = fy - (static_cast<f32>(candidate) + 0.5f) * s;
        best = std::min(best, std::sqrt(dx * dx + dy * dy));
    }
    return smoothstep_down(r * 1.1f, r * 0.9f, best);
}

f32 hex_tiles(f32 x, f32 y, f32 size, f32 line_width) {
    const f32 safe_size = std::max(finite_or_zero(size), 1e-6f);
    const f32 half_line = std::max(finite_or_zero(line_width), 0.0f) * 0.5f;
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);

    // Pointy-top axial coordinates, cube-rounded to the owning cell.
    const f32 sqrt3 = std::sqrt(3.0f);
    f32 q = (sqrt3 / 3.0f * fx - fy / 3.0f) / safe_size;
    f32 r = (2.0f / 3.0f * fy) / safe_size;
    f32 s = -q - r;
    auto round_half_away = [](f32 v) { return std::round(v); };
    f32 rq = round_half_away(q);
    f32 rr = round_half_away(r);
    f32 rs = round_half_away(s);
    const f32 q_diff = std::abs(rq - q);
    const f32 r_diff = std::abs(rr - r);
    const f32 s_diff = std::abs(rs - s);
    if (q_diff > r_diff && q_diff > s_diff) {
        rq = -rr - rs;
    } else if (r_diff > s_diff) {
        rr = -rq - rs;
    } else {
        rs = -rq - rr;
    }
    (void)rs;
    const f32 center_x = safe_size * sqrt3 * (rq + rr * 0.5f);
    const f32 center_y = safe_size * 1.5f * rr;
    const f32 local_x = fx - center_x;
    const f32 local_y = fy - center_y;

    // Pointy-top hexagon (circumradius = size): inside iff all three
    // strip projections stay within the inradius a = size*sqrt(3)/2.
    // Distance to the border is a - max|dot| over the three normals.
    const f32 a = safe_size * sqrt3 * 0.5f;
    const f32 m = std::max({std::abs(local_x), std::abs(0.5f * local_x + 0.866025404f * local_y),
                            std::abs(0.5f * local_x - 0.866025404f * local_y)});
    const f32 inside_distance = a - m;
    if (half_line <= 0.0f) {
        return 1.0f;
    }
    const f32 soft = half_line * 0.25f;
    // Rising ramp in the inside distance: 0 in the grout, 1 in the cell.
    return smoothstep_down(half_line - soft, half_line + soft, inside_distance);
}

f32 caustics(f32 x, f32 y, u32 seed, f32 scale, f32 power) {
    const f32 safe_scale = finite_or_zero(scale);
    if (!(safe_scale > 0.0f)) {
        return 0.0f;
    }
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const f32 edge = mottle::voronoi_second_distance(fx, fy, seed) - mottle::voronoi_distance(fx, fy, seed);
    const f32 base = std::clamp(1.0f - edge / safe_scale, 0.0f, 1.0f);
    const f32 exponent = std::max(finite_or_zero(power), 0.05f);
    return std::pow(base, exponent);
}

f32 chevron(f32 x, f32 y, f32 width, f32 height) {
    const f32 w = finite_or_zero(width);
    const f32 h = finite_or_zero(height);
    if (!(w > 0.0f) || !(h > 0.0f)) {
        return 0.0f;
    }
    f32 local_x = std::fmod(finite_or_zero(x) / w, 1.0f);
    if (local_x < 0.0f) {
        local_x += 1.0f;
    }
    f32 local_y = std::fmod(finite_or_zero(y) / h, 1.0f);
    if (local_y < 0.0f) {
        local_y += 1.0f;
    }
    const f32 center_distance = std::abs(local_x - 0.5f);
    const f32 level = std::fmod(local_y + center_distance, 1.0f);
    return level < 0.5f ? 1.0f : 0.0f;
}

f32 basketweave(f32 x, f32 y, f32 cell, int strands) {
    const f32 size = finite_or_zero(cell);
    if (!(size > 0.0f) || strands < 1) {
        return 0.0f;
    }
    const f32 fx = finite_or_zero(x);
    const f32 fy = finite_or_zero(y);
    const long long cx = static_cast<long long>(std::floor(fx / size));
    const long long cy = static_cast<long long>(std::floor(fy / size));
    const bool horizontal = (((cx + cy) % 2) + 2) % 2 == 0;
    const f32 pitch = size / static_cast<f32>(strands);
    const f32 along = horizontal ? fy : fx;
    f32 phase = std::fmod(along / pitch, 1.0f);
    if (phase < 0.0f) {
        phase += 1.0f;
    }
    return phase < 0.5f ? 1.0f : 0.0f;
}

f32 grid_lines(f32 x, f32 y, f32 spacing, f32 line_width) {
    const f32 pitch = std::max(finite_or_zero(spacing), 1e-6f);
    const f32 half = std::max(finite_or_zero(line_width), 0.0f) * 0.5f;
    const auto axis_distance = [&](f32 coordinate) {
        f32 phase = std::fmod(coordinate / pitch, 1.0f);
        if (phase < 0.0f) {
            phase += 1.0f;
        }
        return std::min(phase, 1.0f - phase) * pitch;
    };
    const f32 distance = std::min(axis_distance(finite_or_zero(x)), axis_distance(finite_or_zero(y)));
    if (half <= 0.0f) {
        return distance <= 0.0f ? 1.0f : 0.0f;
    }
    const f32 soft = half * 0.25f;
    return smoothstep_down(half + soft, half - soft, distance);
}

f32 sunburst(f32 x, f32 y, f32 center_x, f32 center_y, f32 count, f32 duty) {
    const f32 wedges = std::max(finite_or_zero(count), 1.0f);
    const f32 on_fraction = saturate(duty);
    const f32 dx = finite_or_zero(x) - finite_or_zero(center_x);
    const f32 dy = finite_or_zero(y) - finite_or_zero(center_y);
    if (dx == 0.0f && dy == 0.0f) {
        return 1.0f;
    }
    f32 angle = std::atan2(dy, dx);
    if (angle < 0.0f) {
        angle += 2.0f * std::numbers::pi_v<f32>;
    }
    const f32 phase = std::fmod(angle / (2.0f * std::numbers::pi_v<f32>) * wedges, 1.0f);
    return phase < on_fraction ? 1.0f : 0.0f;
}

} // namespace whale::weave

// ==== Canopy.cpp (merged into PostStack) ====


namespace whale::canopy {
namespace {

constexpr f32 kPi = std::numbers::pi_v<f32>;

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 non_negative(f32 value) { return std::max(finite_or_zero(value), 0.0f); }

f32 channel_attenuation(f32 absorption, f32 thickness) {
    return std::exp(-non_negative(absorption) * thickness);
}

} // namespace

Vec3 beer_attenuation(const Vec3& absorption, f32 thickness) {
    const f32 depth = non_negative(thickness);
    return Vec3{channel_attenuation(absorption.x, depth), channel_attenuation(absorption.y, depth),
                channel_attenuation(absorption.z, depth)};
}

f32 backlight_factor(f32 view_dot_neg_light, f32 exponent) {
    const f32 safe_exponent = std::clamp(finite_or_zero(exponent), 0.0f, 32.0f);
    return std::pow(saturate(view_dot_neg_light), safe_exponent);
}

Vec3 translucency_brdf(const Vec3& leaf_translucency, const Vec3& absorption, f32 thickness,
                       f32 view_dot_neg_light, f32 exponent) {
    const Vec3 attenuated = leaf_translucency * beer_attenuation(absorption, thickness);
    return attenuated * backlight_factor(view_dot_neg_light, exponent);
}

Vec3 shade_leaf(const Vec3& albedo, const Vec3& light_color, const Vec3& leaf_translucency,
                const Vec3& absorption, f32 thickness, f32 ndl, f32 wrap,
                f32 view_dot_neg_light, f32 exponent) {
    const f32 safe_wrap = std::clamp(finite_or_zero(wrap), 0.0f, 1.0f);
    const f32 wrapped = saturate((finite_or_zero(ndl) + safe_wrap) / (1.0f + safe_wrap));
    const Vec3 diffuse = albedo * (wrapped / kPi);
    const Vec3 transmitted =
        translucency_brdf(leaf_translucency, absorption, thickness, view_dot_neg_light, exponent);
    return light_color * (diffuse + transmitted);
}

} // namespace whale::canopy

// ==== Resonance.cpp (merged into PostStack) ====


namespace whale::resonance {
namespace {

constexpr f64 kTwoPi = 6.283185307179586476925286766559;

usize log2_of_power_of_two(usize value) {
    usize bits = 0;
    while ((usize{1} << bits) < value) {
        ++bits;
    }
    return bits;
}

} // namespace

bool is_power_of_two(usize value) { return value != 0 && (value & (value - 1)) == 0; }

usize next_power_of_two(usize value) {
    usize result = 1;
    while (result < value) {
        result <<= 1;
    }
    return result;
}

bool fft(std::vector<Complex>& data, bool inverse) {
    const usize n = data.size();
    if (!is_power_of_two(n)) {
        return false;
    }
    if (n == 1) {
        return true;
    }

    // Bit-reversed permutation: sample i lands at the index whose binary
    // form is i reversed over log2(n) bits.
    const usize bits = log2_of_power_of_two(n);
    for (usize i = 0; i < n; ++i) {
        usize reversed = 0;
        for (usize bit = 0; bit < bits; ++bit) {
            if ((i & (usize{1} << bit)) != 0) {
                reversed |= usize{1} << (bits - 1 - bit);
            }
        }
        if (reversed > i) {
            std::swap(data[i], data[reversed]);
        }
    }

    const f64 sign = inverse ? 1.0 : -1.0;
    for (usize length = 2; length <= n; length <<= 1) {
        const f64 angle = sign * kTwoPi / static_cast<f64>(length);
        const Complex step(std::cos(angle), std::sin(angle));
        const usize half = length / 2;
        for (usize base = 0; base < n; base += length) {
            Complex twiddle(1.0, 0.0);
            for (usize offset = 0; offset < half; ++offset) {
                const Complex even = data[base + offset];
                const Complex odd = data[base + offset + half] * twiddle;
                data[base + offset] = even + odd;
                data[base + offset + half] = even - odd;
                twiddle *= step;
            }
        }
    }

    if (inverse) {
        const f64 scale = 1.0 / static_cast<f64>(n);
        for (Complex& value : data) {
            value *= scale;
        }
    }
    return true;
}

std::vector<f64> hann_window(usize n) {
    if (n == 0) {
        return {};
    }
    if (n == 1) {
        return {1.0};
    }
    std::vector<f64> window(n);
    for (usize i = 0; i < n; ++i) {
        const f64 phase = kTwoPi * static_cast<f64>(i) / static_cast<f64>(n);
        window[i] = 0.5 - 0.5 * std::cos(phase);
    }
    return window;
}

std::vector<f64> magnitude_spectrum(const std::vector<f64>& samples, bool apply_hann) {
    if (samples.empty()) {
        return {};
    }
    const usize padded = next_power_of_two(samples.size());
    std::vector<Complex> data(padded, Complex(0.0, 0.0));
    if (apply_hann) {
        const std::vector<f64> window = hann_window(samples.size());
        for (usize i = 0; i < samples.size(); ++i) {
            data[i] = Complex(samples[i] * window[i], 0.0);
        }
    } else {
        for (usize i = 0; i < samples.size(); ++i) {
            data[i] = Complex(samples[i], 0.0);
        }
    }
    if (!fft(data, false)) {
        return {}; // Unreachable: padded is a power of two by construction.
    }
    const f64 scale = 1.0 / static_cast<f64>(padded);
    std::vector<f64> magnitudes(padded / 2 + 1);
    for (usize bin = 0; bin < magnitudes.size(); ++bin) {
        magnitudes[bin] = std::abs(data[bin]) * scale;
    }
    return magnitudes;
}

std::optional<f64> peak_frequency(const std::vector<f64>& samples, f64 sample_rate, bool apply_hann) {
    if (samples.empty() || !std::isfinite(sample_rate) || sample_rate <= 0.0) {
        return std::nullopt;
    }
    const std::vector<f64> magnitudes = magnitude_spectrum(samples, apply_hann);
    if (magnitudes.size() < 2) {
        return std::nullopt;
    }
    const usize padded = (magnitudes.size() - 1) * 2;
    usize best_bin = 1;
    for (usize bin = 2; bin < magnitudes.size(); ++bin) {
        if (magnitudes[bin] > magnitudes[best_bin]) {
            best_bin = bin;
        }
    }
    return static_cast<f64>(best_bin) * sample_rate / static_cast<f64>(padded);
}

} // namespace whale::resonance

// ==== Rush.cpp (merged into PostStack) ====


namespace whale::rush {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

Vec3 bilinear(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y) {
    const f32 fx = std::clamp(finite_or_zero(x), 0.0f, static_cast<f32>(width - 1));
    const f32 fy = std::clamp(finite_or_zero(y), 0.0f, static_cast<f32>(height - 1));
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const int x1 = std::min(x0 + 1, width - 1);
    const int y1 = std::min(y0 + 1, height - 1);
    const f32 tx = fx - static_cast<f32>(x0);
    const f32 ty = fy - static_cast<f32>(y0);
    const Vec3 top = texel(image, width, height, x0, y0) +
                     (texel(image, width, height, x1, y0) - texel(image, width, height, x0, y0)) * tx;
    const Vec3 bottom = texel(image, width, height, x0, y1) +
                        (texel(image, width, height, x1, y1) - texel(image, width, height, x0, y1)) * tx;
    return top + (bottom - top) * ty;
}

int clamped_steps(int steps) { return std::clamp(steps, 1, 16); }

} // namespace

Vec3 radial_sample(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y,
                   f32 length_px, int steps) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 clean_x = finite_or_zero(x);
    const f32 clean_y = finite_or_zero(y);
    const f32 length = std::max(finite_or_zero(length_px), 0.0f);
    const int taps = clamped_steps(steps);
    const f32 center_x = static_cast<f32>(width - 1) * 0.5f;
    const f32 center_y = static_cast<f32>(height - 1) * 0.5f;
    const f32 dir_x = clean_x - center_x;
    const f32 dir_y = clean_y - center_y;
    const f32 magnitude = std::sqrt(dir_x * dir_x + dir_y * dir_y);
    if (!(magnitude > 1e-9f) || length <= 0.0f || taps == 1) {
        return bilinear(image, width, height, clean_x, clean_y);
    }
    const f32 unit_x = dir_x / magnitude;
    const f32 unit_y = dir_y / magnitude;

    Vec3 sum{0.0f, 0.0f, 0.0f};
    for (int i = 0; i < taps; ++i) {
        const f32 t = taps == 1 ? 0.0f : static_cast<f32>(i) / static_cast<f32>(taps - 1);
        const f32 reach = length * t * t;
        sum += bilinear(image, width, height, clean_x - unit_x * reach, clean_y - unit_y * reach);
    }
    return sum / static_cast<f32>(taps);
}

void apply_radial_blur(std::vector<Vec3>& image, int width, int height, f32 length_px, int steps) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                radial_sample(source, width, height, static_cast<f32>(x), static_cast<f32>(y),
                              length_px, steps);
        }
    }
}

} // namespace whale::rush

// ==== Streak.cpp (merged into PostStack) ====


namespace whale::streak {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

f32 luminance_of(const Vec3& color) {
    return 0.2126f * finite_or_zero(color.x) + 0.7152f * finite_or_zero(color.y) +
           0.0722f * finite_or_zero(color.z);
}

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

int clamped_radius(int radius_px) { return std::clamp(radius_px, 0, 256); }

} // namespace

Vec3 bright_pass(const Vec3& color, f32 threshold) {
    const f32 knee = std::clamp(finite_or_zero(threshold), 0.0f, 1.0f);
    if (knee >= 1.0f) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const Vec3 clean{finite_or_zero(color.x), finite_or_zero(color.y), finite_or_zero(color.z)};
    const f32 factor = saturate((luminance_of(clean) - knee) / (1.0f - knee));
    return clean * factor;
}

Vec3 streak_at(const std::vector<Vec3>& image, int width, int height, int x, int y, f32 threshold,
               int radius_px) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const int radius = clamped_radius(radius_px);
    Vec3 sum{0.0f, 0.0f, 0.0f};
    f32 weight_total = 0.0f;
    for (int dx = -radius; dx <= radius; ++dx) {
        // Triangular kernel: brightest at the centre tap.
        const f32 weight = 1.0f - static_cast<f32>(dx < 0 ? -dx : dx) / static_cast<f32>(radius + 1);
        sum += bright_pass(texel(image, width, height, x + dx, y), threshold) * weight;
        weight_total += weight;
    }
    if (!(weight_total > 0.0f)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    return sum / weight_total;
}

void apply_anamorphic_streak(std::vector<Vec3>& image, int width, int height, f32 threshold,
                             int radius_px, f32 strength) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const f32 gain = std::max(finite_or_zero(strength), 0.0f);
    if (!(gain > 0.0f)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            Vec3& pixel = image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)];
            pixel += streak_at(source, width, height, x, y, threshold, radius_px) * gain;
        }
    }
}

} // namespace whale::streak

// ==== Chime.cpp (merged into PostStack) ====


namespace whale::chime {
namespace {

bool is_usable_delay(f64 value) { return std::isfinite(value) && value >= 0.0; }

} // namespace

Scheduler::Entry* Scheduler::find_entry(Handle handle) {
    if (!handle.is_valid() || handle.slot >= entries_.size()) {
        return nullptr;
    }
    Entry& entry = entries_[handle.slot];
    if (!entry.active || entry.generation != handle.generation) {
        return nullptr;
    }
    return &entry;
}

const Scheduler::Entry* Scheduler::find_entry(Handle handle) const {
    if (!handle.is_valid() || handle.slot >= entries_.size()) {
        return nullptr;
    }
    const Entry& entry = entries_[handle.slot];
    if (!entry.active || entry.generation != handle.generation) {
        return nullptr;
    }
    return &entry;
}

Handle Scheduler::arm(f64 delay_seconds, f64 interval_seconds, Callback callback) {
    u32 slot = 0;
    if (!free_slots_.empty()) {
        slot = free_slots_.back();
        free_slots_.pop_back();
    } else {
        slot = static_cast<u32>(entries_.size());
        entries_.push_back(Entry{});
    }
    Entry& entry = entries_[slot];
    entry.sequence = next_sequence_++;
    entry.deadline = now_ + delay_seconds;
    entry.interval = interval_seconds;
    entry.callback = std::move(callback);
    entry.active = true;
    ++pending_;
    return Handle{slot, entry.generation};
}

Handle Scheduler::after(f64 delay_seconds, Callback callback) {
    if (!is_usable_delay(delay_seconds) || !callback) {
        return kInvalidHandle;
    }
    return arm(delay_seconds, 0.0, std::move(callback));
}

Handle Scheduler::every(f64 interval_seconds, Callback callback) {
    if (!std::isfinite(interval_seconds) || interval_seconds <= 0.0 || !callback) {
        return kInvalidHandle;
    }
    return arm(interval_seconds, interval_seconds, std::move(callback));
}

bool Scheduler::cancel(Handle handle) {
    Entry* entry = find_entry(handle);
    if (entry == nullptr) {
        return false;
    }
    entry->active = false;
    entry->callback = nullptr;
    ++entry->generation; // Retires the handle even before the slot recycles.
    free_slots_.push_back(handle.slot);
    --pending_;
    return true;
}

bool Scheduler::reset(Handle handle, f64 delay_seconds) {
    if (!is_usable_delay(delay_seconds)) {
        return false;
    }
    Entry* entry = find_entry(handle);
    if (entry == nullptr) {
        return false;
    }
    entry->deadline = now_ + delay_seconds;
    entry->sequence = next_sequence_++;
    return true;
}

bool Scheduler::is_active(Handle handle) const { return find_entry(handle) != nullptr; }

u32 Scheduler::tick(f64 now_seconds) {
    if (!std::isfinite(now_seconds)) {
        return 0;
    }
    if (now_seconds > now_) {
        now_ = now_seconds;
    }

    // Snapshot the due set first: entries created by callbacks below are
    // not in it and wait for the next tick, while the per-entry re-check at
    // fire time still honours cancellations made later in this same tick.
    struct Due {
        f64 deadline;
        u64 sequence;
        Handle handle;
    };
    std::vector<Due> due;
    for (u32 slot = 1; slot < entries_.size(); ++slot) {
        const Entry& entry = entries_[slot];
        if (entry.active && entry.deadline <= now_) {
            due.push_back(Due{entry.deadline, entry.sequence, Handle{slot, entry.generation}});
        }
    }
    std::sort(due.begin(), due.end(), [](const Due& lhs, const Due& rhs) {
        if (lhs.deadline != rhs.deadline) {
            return lhs.deadline < rhs.deadline;
        }
        return lhs.sequence < rhs.sequence;
    });

    u32 fired = 0;
    for (const Due& slot_due : due) {
        // Copy what the callback needs before invoking it: the callback may
        // schedule timers, growing entries_ and invalidating references.
        Handle handle = slot_due.handle;
        Callback callback;
        f64 interval = 0.0;
        f64 deadline = 0.0;
        {
            Entry* entry = find_entry(handle);
            if (entry == nullptr || entry->deadline > now_) {
                continue;
            }
            callback = entry->callback;
            interval = entry->interval;
            deadline = entry->deadline;
            if (interval == 0.0) {
                // One-shot: retire before firing so the callback observes
                // its own handle as inactive.
                entry->active = false;
                entry->callback = nullptr;
                ++entry->generation;
                free_slots_.push_back(handle.slot);
                --pending_;
            }
        }
        callback(handle);
        ++fired;

        if (interval > 0.0) {
            Entry* entry = find_entry(handle);
            if (entry != nullptr) {
                // Drift-free phase: step the previous deadline forward by
                // whole intervals until it lands past now. Missed beats
                // from a large tick jump are skipped, never burst-fired.
                const f64 missed = std::floor((now_ - deadline) / interval) + 1.0;
                entry->deadline = deadline + missed * interval;
            }
        }
    }
    return fired;
}

u32 Scheduler::advance(f64 delta_seconds) {
    if (!is_usable_delay(delta_seconds)) {
        return 0;
    }
    return tick(now_ + delta_seconds);
}

std::optional<f64> Scheduler::next_deadline() const {
    std::optional<f64> earliest;
    for (const Entry& entry : entries_) {
        if (entry.active && (!earliest.has_value() || entry.deadline < *earliest)) {
            earliest = entry.deadline;
        }
    }
    return earliest;
}

void Scheduler::clear() {
    for (u32 slot = 1; slot < entries_.size(); ++slot) {
        Entry& entry = entries_[slot];
        if (entry.active) {
            entry.active = false;
            entry.callback = nullptr;
            ++entry.generation;
            free_slots_.push_back(slot);
        }
    }
    pending_ = 0;
}

} // namespace whale::chime

// ==== Flare.cpp (merged into PostStack) ====


namespace whale::flare {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

Vec2 clean_uv(Vec2 uv) { return Vec2{std::clamp(finite_or_zero(uv.x), 0.0f, 1.0f),
                                     std::clamp(finite_or_zero(uv.y), 0.0f, 1.0f)}; }

f32 distance_in_px(int width, int height, int x, int y, Vec2 uv) {
    const f32 dx = static_cast<f32>(x) + 0.5f - uv.x * static_cast<f32>(width);
    const f32 dy = static_cast<f32>(y) + 0.5f - uv.y * static_cast<f32>(height);
    return std::sqrt(dx * dx + dy * dy);
}

} // namespace

f32 gaussian(f32 distance_px, f32 sigma_px) {
    const f32 sigma = finite_or_zero(sigma_px);
    if (!(sigma > 0.0f)) {
        return 0.0f;
    }
    const f32 scaled = finite_or_zero(distance_px) / sigma;
    return std::exp(-0.5f * scaled * scaled);
}

Vec2 ghost_position(Vec2 source_uv, f32 step, int index) {
    const Vec2 source = clean_uv(source_uv);
    const f32 safe_step = finite_or_zero(step);
    const int clamped_index = std::max(index, 0);
    f32 scale = 1.0f;
    for (int bounce = 0; bounce <= clamped_index; ++bounce) {
        scale *= safe_step;
    }
    const Vec2 center{0.5f, 0.5f};
    return Vec2{center.x + (center.x - source.x) * scale, center.y + (center.y - source.y) * scale};
}

Vec3 flare_at(int width, int height, int x, int y, Vec2 source_uv, f32 intensity, const Vec3& tint,
              f32 halo_sigma_px, f32 ghost_strength, f32 ghost_step, int ghost_count) {
    if (width <= 0 || height <= 0) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 gain = std::max(finite_or_zero(intensity), 0.0f);
    if (!(gain > 0.0f)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const Vec2 source = clean_uv(source_uv);

    f32 total = gaussian(distance_in_px(width, height, x, y, source), halo_sigma_px);

    const f32 ghost_gain = std::max(finite_or_zero(ghost_strength), 0.0f);
    const int ghosts = std::clamp(ghost_count, 0, 8);
    const f32 ghost_sigma = std::max(finite_or_zero(halo_sigma_px) * 0.5f, 0.0f);
    f32 decay = 1.0f;
    for (int bounce = 0; bounce < ghosts; ++bounce) {
        decay *= 0.6f;
        const Vec2 ghost = ghost_position(source, ghost_step, bounce);
        // Ghosts outside the frame contribute only their Gaussian tail if
        // they fall near an edge; distance handles that naturally.
        total += ghost_gain * decay *
                 gaussian(distance_in_px(width, height, x, y, ghost), ghost_sigma > 0.0f ? ghost_sigma
                                                                                         : halo_sigma_px);
    }
    return tint * (gain * total);
}

void apply_flare(std::vector<Vec3>& image, int width, int height, Vec2 source_uv, f32 intensity,
                 const Vec3& tint, f32 halo_sigma_px, f32 ghost_strength, f32 ghost_step,
                 int ghost_count) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            Vec3& pixel = image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)];
            pixel += flare_at(width, height, x, y, source_uv, intensity, tint, halo_sigma_px,
                              ghost_strength, ghost_step, ghost_count);
        }
    }
}

} // namespace whale::flare

// ==== Fringe.cpp (merged into PostStack) ====


namespace whale::fringe {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

const Vec3& texel(const std::vector<Vec3>& image, int width, int height, int x, int y) {
    const int cx = std::clamp(x, 0, width - 1);
    const int cy = std::clamp(y, 0, height - 1);
    return image[static_cast<usize>(cy) * static_cast<usize>(width) + static_cast<usize>(cx)];
}

// Bilinear sample at float position with texel-centre convention.
Vec3 bilinear(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y) {
    const f32 fx = std::clamp(finite_or_zero(x), 0.0f, static_cast<f32>(width - 1));
    const f32 fy = std::clamp(finite_or_zero(y), 0.0f, static_cast<f32>(height - 1));
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const int x1 = std::min(x0 + 1, width - 1);
    const int y1 = std::min(y0 + 1, height - 1);
    const f32 tx = fx - static_cast<f32>(x0);
    const f32 ty = fy - static_cast<f32>(y0);
    const Vec3 top = texel(image, width, height, x0, y0) +
                     (texel(image, width, height, x1, y0) - texel(image, width, height, x0, y0)) * tx;
    const Vec3 bottom = texel(image, width, height, x0, y1) +
                        (texel(image, width, height, x1, y1) - texel(image, width, height, x0, y1)) * tx;
    return top + (bottom - top) * ty;
}

} // namespace

Vec3 chromatic_sample(const std::vector<Vec3>& image, int width, int height, f32 x, f32 y,
                      f32 amount) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return Vec3{0.0f, 0.0f, 0.0f};
    }
    const f32 clean_x = finite_or_zero(x);
    const f32 clean_y = finite_or_zero(y);
    const f32 safe_amount = finite_or_zero(amount);
    const f32 center_x = static_cast<f32>(width - 1) * 0.5f;
    const f32 center_y = static_cast<f32>(height - 1) * 0.5f;
    const f32 dir_x = clean_x - center_x;
    const f32 dir_y = clean_y - center_y;

    const Vec3 red = bilinear(image, width, height, clean_x + dir_x * safe_amount,
                              clean_y + dir_y * safe_amount);
    const Vec3 green = bilinear(image, width, height, clean_x, clean_y);
    const Vec3 blue = bilinear(image, width, height, clean_x - dir_x * safe_amount,
                               clean_y - dir_y * safe_amount);
    return Vec3{red.x, green.y, blue.z};
}

void apply_chromatic_aberration(std::vector<Vec3>& image, int width, int height, f32 amount) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const std::vector<Vec3> source = image;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            image[static_cast<usize>(y) * static_cast<usize>(width) + static_cast<usize>(x)] =
                chromatic_sample(source, width, height, static_cast<f32>(x), static_cast<f32>(y),
                                 amount);
        }
    }
}

} // namespace whale::fringe


