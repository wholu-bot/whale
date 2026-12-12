#include "whale/core/JsonText.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

// ==== Strutil.cpp (merged into JsonText) ====

namespace whale::strutil {
namespace {

bool is_space(char c) noexcept { return chclass::is_whitespace(c); }

bool char_in(char c, std::string_view set) noexcept {
    for (const char candidate : set) {
        if (candidate == c) {
            return true;
        }
    }
    return false;
}

char lower_of(char c) noexcept { return chclass::to_lower(c); }

bool equal_at(std::string_view text, std::size_t pos, std::string_view needle,
              bool case_insensitive) noexcept {
    if (needle.size() > text.size() - pos) {
        return false;
    }
    for (std::size_t i = 0; i < needle.size(); ++i) {
        const char a = text[pos + i];
        const char b = needle[i];
        if (case_insensitive ? lower_of(a) != lower_of(b) : a != b) {
            return false;
        }
    }
    return true;
}

std::size_t trim_start_count(std::string_view text, std::string_view chars,
                             bool use_whitespace) noexcept {
    std::size_t i = 0;
    while (i < text.size() && (use_whitespace ? is_space(text[i]) : char_in(text[i], chars))) {
        ++i;
    }
    return i;
}

std::size_t trim_end_count(std::string_view text, std::string_view chars,
                           bool use_whitespace) noexcept {
    std::size_t count = 0;
    while (count < text.size() &&
           (use_whitespace ? is_space(text[text.size() - 1 - count])
                           : char_in(text[text.size() - 1 - count], chars))) {
        ++count;
    }
    return count;
}

} // namespace

bool is_blank(std::string_view text) noexcept {
    for (const char c : text) {
        if (!is_space(c)) {
            return false;
        }
    }
    return true;
}

bool is_numeric_text(std::string_view text) noexcept {
    std::size_t i = 0;
    if (i < text.size() && (text[i] == '-' || text[i] == '+')) {
        ++i;
    }
    bool has_dot = false;
    for (; i < text.size(); ++i) {
        const char c = text[i];
        if (c == '.') {
            if (has_dot) {
                return false;
            }
            has_dot = true;
        } else if (!chclass::is_digit(c)) {
            return false;
        }
    }
    return true;
}

bool is_pure_ascii(std::string_view text) noexcept {
    for (const char c : text) {
        if (static_cast<unsigned char>(c) >= 128) {
            return false;
        }
    }
    return true;
}

std::string_view trim_start(std::string_view text) noexcept {
    return text.substr(trim_start_count(text, {}, true));
}
std::string_view trim_end(std::string_view text) noexcept {
    return text.substr(0, text.size() - trim_end_count(text, {}, true));
}
std::string_view trim(std::string_view text) noexcept { return trim_end(trim_start(text)); }

std::string_view trim_start_chars(std::string_view text, std::string_view chars) noexcept {
    return text.substr(trim_start_count(text, chars, false));
}
std::string_view trim_end_chars(std::string_view text, std::string_view chars) noexcept {
    return text.substr(0, text.size() - trim_end_count(text, chars, false));
}
std::string_view trim_chars(std::string_view text, std::string_view chars) noexcept {
    return trim_end_chars(trim_start_chars(text, chars), chars);
}

std::vector<std::string_view> split_delimiters(std::string_view text, std::string_view delimiters,
                                               bool cull_empty) {
    std::vector<std::string_view> out;
    std::size_t start = 0;
    for (std::size_t i = 0; i <= text.size(); ++i) {
        if (i == text.size() || char_in(text[i], delimiters)) {
            std::string_view piece = text.substr(start, i - start);
            if (!piece.empty() || !cull_empty) {
                out.push_back(piece);
            }
            start = i + 1;
        }
    }
    return out;
}

std::vector<std::string_view> split_whitespace(std::string_view text, bool cull_empty) {
    std::size_t i = 0;
    while (i < text.size() && is_space(text[i])) {
        ++i;
    }
    return split_delimiters(text, " \t\n\v\f\r", cull_empty);
}

std::vector<std::string_view> split_lines(std::string_view text, bool cull_empty) {
    std::vector<std::string_view> out;
    std::size_t start = 0;
    std::size_t i = 0;
    const auto emit = [&](std::size_t end) {
        std::string_view line = text.substr(start, end - start);
        if (!line.empty() && line.back() == '\r') {
            line.remove_suffix(1);
        }
        if (!line.empty() || !cull_empty) {
            out.push_back(line);
        }
    };
    while (i < text.size()) {
        const char c = text[i];
        if (c == '\n' || c == '\r') {
            emit(i);
            if (c == '\r' && i + 1 < text.size() && text[i + 1] == '\n') {
                ++i;
            }
            ++i;
            start = i;
        } else {
            ++i;
        }
    }
    if (start < text.size() || (!cull_empty && (text.empty() || text.back() == '\n' || text.back() == '\r'))) {
        emit(text.size());
    }
    return out;
}

std::vector<std::string_view> split_by_string(std::string_view text, std::string_view needle,
                                              bool cull_empty) {
    std::vector<std::string_view> out;
    if (needle.empty()) {
        if (!text.empty() || !cull_empty) {
            out.push_back(text);
        }
        return out;
    }
    std::size_t start = 0;
    for (std::size_t i = 0; i + needle.size() <= text.size(); ++i) {
        if (equal_at(text, i, needle, false)) {
            std::string_view piece = text.substr(start, i - start);
            if (!piece.empty() || !cull_empty) {
                out.push_back(piece);
            }
            start = i + needle.size();
            i = start - 1;
        }
    }
    std::string_view tail = text.substr(start);
    if (!tail.empty() || !cull_empty) {
        out.push_back(tail);
    }
    return out;
}

std::string replace_all(std::string_view text, std::string_view from, std::string_view to,
                        bool case_insensitive) {
    if (from.empty()) {
        return std::string{text};
    }
    std::string out;
    out.reserve(text.size());
    for (std::size_t i = 0; i < text.size();) {
        if (equal_at(text, i, from, case_insensitive)) {
            out.append(to);
            i += from.size();
        } else {
            out.push_back(text[i]);
            ++i;
        }
    }
    return out;
}

std::size_t count_occurrences(std::string_view text, std::string_view needle,
                              bool case_insensitive) {
    if (needle.empty()) {
        return 0;
    }
    std::size_t count = 0;
    for (std::size_t i = 0; i + needle.size() <= text.size();) {
        if (equal_at(text, i, needle, case_insensitive)) {
            ++count;
            i += needle.size();
        } else {
            ++i;
        }
    }
    return count;
}

bool contains_ignore_case(std::string_view text, std::string_view needle) noexcept {
    if (needle.empty()) {
        return true;
    }
    if (needle.size() > text.size()) {
        return false;
    }
    for (std::size_t i = 0; i + needle.size() <= text.size(); ++i) {
        if (equal_at(text, i, needle, true)) {
            return true;
        }
    }
    return false;
}

bool starts_with_ignore_case(std::string_view text, std::string_view prefix) noexcept {
    return equal_at(text, 0, prefix, true);
}

bool ends_with_ignore_case(std::string_view text, std::string_view suffix) noexcept {
    if (suffix.size() > text.size()) {
        return false;
    }
    return equal_at(text, text.size() - suffix.size(), suffix, true);
}

std::string to_lower_ascii(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    for (const char c : text) {
        out.push_back(chclass::to_lower(c));
    }
    return out;
}

std::string to_upper_ascii(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    for (const char c : text) {
        out.push_back(chclass::to_upper(c));
    }
    return out;
}

} // namespace whale::strutil

// ==== Natsort.cpp (merged into JsonText) ====


namespace whale::natsort {
namespace {

constexpr i64 kSaturatedNumber = std::numeric_limits<i64>::max();

int signum(i64 value) {
    if (value < 0) {
        return -1;
    }
    return value > 0 ? 1 : 0;
}

u32 code_of(char c) { return chclass::to_unsigned(c); }

// Consumes a digit run starting at pos (which must be a digit),
// returning its saturated value and advancing pos past the run.
i64 consume_number(std::string_view text, std::size_t& pos) {
    unsigned long long value = 0;
    bool saturated = false;
    while (pos < text.size() && chclass::is_digit(text[pos])) {
        const unsigned digit = static_cast<unsigned>(text[pos] - '0');
        if (!saturated) {
            const unsigned long long next = value * 10ull + digit;
            if (next > static_cast<unsigned long long>(kSaturatedNumber)) {
                saturated = true;
            } else {
                value = next;
            }
        }
        ++pos;
    }
    return saturated ? kSaturatedNumber : static_cast<i64>(value);
}

// Case-insensitive ASCII prefix compare used by the suffix variant.
int compare_prefix_ignore_case(std::string_view a, std::string_view b) {
    const std::size_t common = std::min(a.size(), b.size());
    for (std::size_t i = 0; i < common; ++i) {
        const u32 ca = chclass::to_unsigned(chclass::to_lower(a[i]));
        const u32 cb = chclass::to_unsigned(chclass::to_lower(b[i]));
        if (ca != cb) {
            return ca < cb ? -1 : 1;
        }
    }
    if (a.size() == b.size()) {
        return 0;
    }
    return a.size() < b.size() ? -1 : 1;
}

void split_numeric_suffix(std::string_view text, std::string_view& prefix, i64& suffix) {
    std::size_t digits = 0;
    while (digits < text.size() && chclass::is_digit(text[text.size() - 1 - digits])) {
        ++digits;
    }
    if (digits == 0 || digits > 19) {
        prefix = text;
        suffix = -1;
        return;
    }
    prefix = text.substr(0, text.size() - digits);
    i64 value = 0;
    for (std::size_t i = text.size() - digits; i < text.size(); ++i) {
        value = value * 10 + (text[i] - '0');
    }
    suffix = value;
}

} // namespace

int compare_natural_order(std::string_view a, std::string_view b) {
    std::size_t ia = 0;
    std::size_t ib = 0;
    while (true) {
        while (ia < a.size() && a[ia] == '_') {
            ++ia;
        }
        while (ib < b.size() && b[ib] == '_') {
            ++ib;
        }
        const bool end_a = ia >= a.size();
        const bool end_b = ib >= b.size();
        if (end_a && end_b) {
            if (a.size() == b.size()) {
                return 0;
            }
            return a.size() < b.size() ? -1 : 1;
        }
        if (end_a) {
            return -1;
        }
        if (end_b) {
            return 1;
        }
        const char ca = a[ia];
        const char cb = b[ib];
        if (chclass::is_digit(ca) && chclass::is_digit(cb)) {
            const i64 num_a = consume_number(a, ia);
            const i64 num_b = consume_number(b, ib);
            if (num_a != num_b) {
                return num_a < num_b ? -1 : 1;
            }
            continue;
        }
        if (ca == cb) {
            ++ia;
            ++ib;
            continue;
        }
        const u32 ua = code_of(ca);
        const u32 ub = code_of(cb);
        if (ua < 128u && ub < 128u) {
            const i64 diff = static_cast<i64>(chclass::to_unsigned(chclass::to_lower(ca))) -
                             static_cast<i64>(chclass::to_unsigned(chclass::to_lower(cb)));
            if (diff != 0) {
                return signum(diff);
            }
            ++ia;
            ++ib;
            continue;
        }
        return signum(static_cast<i64>(ua) - static_cast<i64>(ub));
    }
}

int compare_with_numeric_suffix(std::string_view a, std::string_view b) {
    std::string_view prefix_a;
    std::string_view prefix_b;
    i64 suffix_a = 0;
    i64 suffix_b = 0;
    split_numeric_suffix(a, prefix_a, suffix_a);
    split_numeric_suffix(b, prefix_b, suffix_b);
    const int prefix_result = compare_prefix_ignore_case(prefix_a, prefix_b);
    if (prefix_result != 0) {
        return prefix_result;
    }
    if (suffix_a != suffix_b) {
        return suffix_a < suffix_b ? -1 : 1;
    }
    return 0;
}

} // namespace whale::natsort

// ==== Asciiset.cpp (merged into JsonText) ====

// Header-only inline implementations; this translation unit exists
// so the library has a source file like its siblings and so the
// header is compiled standalone in TU isolation.

// ==== Utfconv.cpp (merged into JsonText) ====

namespace whale::utfconv {
namespace {

u8 byte_at(std::string_view text, std::size_t index) noexcept {
    return static_cast<u8>(text[index]);
}

bool is_continuation(u8 byte) noexcept { return (byte & 0xC0u) == 0x80u; }

// Outcome of trying to decode one code point at pos.
struct Decoded {
    u32 codepoint = 0;
    std::size_t consumed = 0; // bytes consumed (valid or maximal subpart)
    bool valid = false;
};

Decoded decode_utf8_at(std::string_view text, std::size_t pos) noexcept {
    const u8 first = byte_at(text, pos);
    const std::size_t remaining = text.size() - pos;
    if (first < 0x80u) {
        return Decoded{first, 1, true};
    }
    if (first < 0xC2u) {
        // Continuation byte alone, or overlong lead C0/C1.
        return Decoded{kReplacement, 1, false};
    }
    if (first < 0xE0u) {
        if (remaining < 2) {
            return Decoded{kReplacement, remaining, false};
        }
        const u8 second = byte_at(text, pos + 1);
        if (!is_continuation(second)) {
            return Decoded{kReplacement, 1, false};
        }
        const u32 cp = (static_cast<u32>(first & 0x1Fu) << 6u) | (second & 0x3Fu);
        return Decoded{cp, 2, true};
    }
    if (first < 0xF0u) {
        // 3-byte forms: second-byte ranges exclude overlongs and
        // UTF-8-encoded surrogates (ED A0..BF).
        u8 low = 0x80;
        u8 high = 0xBF;
        if (first == 0xE0u) {
            low = 0xA0;
        } else if (first == 0xEDu) {
            high = 0x9F;
        }
        if (remaining < 2) {
            return Decoded{kReplacement, remaining, false};
        }
        const u8 second = byte_at(text, pos + 1);
        if (second < low || second > high) {
            return Decoded{kReplacement, 1, false};
        }
        if (remaining < 3) {
            return Decoded{kReplacement, remaining, false};
        }
        const u8 third = byte_at(text, pos + 2);
        if (!is_continuation(third)) {
            return Decoded{kReplacement, 2, false};
        }
        const u32 cp = (static_cast<u32>(first & 0x0Fu) << 12u) |
                       (static_cast<u32>(second & 0x3Fu) << 6u) | (third & 0x3Fu);
        return Decoded{cp, 3, true};
    }
    if (first < 0xF5u) {
        u8 low = 0x80;
        u8 high = 0xBF;
        if (first == 0xF0u) {
            low = 0x90;
        } else if (first == 0xF4u) {
            high = 0x8F;
        }
        if (remaining < 2) {
            return Decoded{kReplacement, remaining, false};
        }
        const u8 second = byte_at(text, pos + 1);
        if (second < low || second > high) {
            return Decoded{kReplacement, 1, false};
        }
        if (remaining < 3) {
            return Decoded{kReplacement, remaining, false};
        }
        const u8 third = byte_at(text, pos + 2);
        if (!is_continuation(third)) {
            return Decoded{kReplacement, 2, false};
        }
        if (remaining < 4) {
            return Decoded{kReplacement, remaining, false};
        }
        const u8 fourth = byte_at(text, pos + 3);
        if (!is_continuation(fourth)) {
            return Decoded{kReplacement, 3, false};
        }
        const u32 cp = (static_cast<u32>(first & 0x07u) << 18u) |
                       (static_cast<u32>(second & 0x3Fu) << 12u) |
                       (static_cast<u32>(third & 0x3Fu) << 6u) | (fourth & 0x3Fu);
        return Decoded{cp, 4, true};
    }
    return Decoded{kReplacement, 1, false};
}

bool is_high_surrogate(u16 unit) noexcept { return unit >= 0xD800u && unit <= 0xDBFFu; }
bool is_low_surrogate(u16 unit) noexcept { return unit >= 0xDC00u && unit <= 0xDFFFu; }

void append_utf16(std::u16string& out, u32 codepoint) {
    u16 units[2] = {0, 0};
    const std::size_t written = encode_utf16(codepoint, units);
    for (std::size_t i = 0; i < written; ++i) {
        out.push_back(static_cast<char16_t>(units[i]));
    }
}

void append_utf8(std::string& out, u32 codepoint) {
    char bytes[4] = {};
    const std::size_t written = encode_utf8(codepoint, bytes);
    out.append(bytes, written);
}

} // namespace

bool is_valid_utf8(std::string_view text) noexcept {
    std::size_t pos = 0;
    while (pos < text.size()) {
        const Decoded decoded = decode_utf8_at(text, pos);
        if (!decoded.valid) {
            return false;
        }
        pos += decoded.consumed;
    }
    return true;
}

bool is_valid_utf16(std::u16string_view text) noexcept {
    for (std::size_t i = 0; i < text.size(); ++i) {
        const u16 unit = static_cast<u16>(text[i]);
        if (is_high_surrogate(unit)) {
            if (i + 1 >= text.size() || !is_low_surrogate(static_cast<u16>(text[i + 1]))) {
                return false;
            }
            ++i;
        } else if (is_low_surrogate(unit)) {
            return false;
        }
    }
    return true;
}

std::optional<std::u16string> utf8_to_utf16(std::string_view text) {
    std::u16string out;
    std::size_t pos = 0;
    while (pos < text.size()) {
        const Decoded decoded = decode_utf8_at(text, pos);
        if (!decoded.valid) {
            return std::nullopt;
        }
        append_utf16(out, decoded.codepoint);
        pos += decoded.consumed;
    }
    return out;
}

std::optional<std::string> utf16_to_utf8(std::u16string_view text) {
    std::string out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const u16 unit = static_cast<u16>(text[i]);
        if (is_high_surrogate(unit)) {
            if (i + 1 >= text.size() || !is_low_surrogate(static_cast<u16>(text[i + 1]))) {
                return std::nullopt;
            }
            const u32 cp = 0x10000u +
                           ((static_cast<u32>(unit) - 0xD800u) << 10u) +
                           (static_cast<u32>(static_cast<u16>(text[i + 1])) - 0xDC00u);
            append_utf8(out, cp);
            ++i;
        } else if (is_low_surrogate(unit)) {
            return std::nullopt;
        } else {
            append_utf8(out, unit);
        }
    }
    return out;
}

std::u16string utf8_to_utf16_replace(std::string_view text) {
    std::u16string out;
    std::size_t pos = 0;
    while (pos < text.size()) {
        const Decoded decoded = decode_utf8_at(text, pos);
        append_utf16(out, decoded.codepoint);
        pos += decoded.consumed;
    }
    return out;
}

std::string utf16_to_utf8_replace(std::u16string_view text) {
    std::string out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const u16 unit = static_cast<u16>(text[i]);
        if (is_high_surrogate(unit)) {
            if (i + 1 < text.size() && is_low_surrogate(static_cast<u16>(text[i + 1]))) {
                const u32 cp = 0x10000u +
                               ((static_cast<u32>(unit) - 0xD800u) << 10u) +
                               (static_cast<u32>(static_cast<u16>(text[i + 1])) - 0xDC00u);
                append_utf8(out, cp);
                ++i;
            } else {
                append_utf8(out, kReplacement);
            }
        } else if (is_low_surrogate(unit)) {
            append_utf8(out, kReplacement);
        } else {
            append_utf8(out, unit);
        }
    }
    return out;
}

std::optional<std::size_t> count_utf8_codepoints(std::string_view text) noexcept {
    std::size_t count = 0;
    std::size_t pos = 0;
    while (pos < text.size()) {
        const Decoded decoded = decode_utf8_at(text, pos);
        if (!decoded.valid) {
            return std::nullopt;
        }
        pos += decoded.consumed;
        ++count;
    }
    return count;
}

std::optional<std::size_t> count_utf16_codepoints(std::u16string_view text) noexcept {
    std::size_t count = 0;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const u16 unit = static_cast<u16>(text[i]);
        if (is_high_surrogate(unit)) {
            if (i + 1 >= text.size() || !is_low_surrogate(static_cast<u16>(text[i + 1]))) {
                return std::nullopt;
            }
            ++i;
        } else if (is_low_surrogate(unit)) {
            return std::nullopt;
        }
        ++count;
    }
    return count;
}

} // namespace whale::utfconv

// ==== Codepage.cpp (merged into JsonText) ====


namespace whale::codepage {
namespace {

// Code points for bytes 0x80..0x9F in Windows-1252; 0 marks an
// undefined byte (no valid mapping encodes to 0 here).
constexpr std::array<u32, 32> kCp1252High = {
    0x20AC, 0,      0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021,
    0x02C6, 0x2030, 0x0160, 0x2039, 0x0152, 0,      0x017D, 0,
    0,      0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014,
    0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0,      0x017E, 0x0178,
};

std::optional<u32> cp1252_decode_byte(u8 byte) {
    if (byte < 0x80u || byte >= 0xA0u) {
        return byte;
    }
    const u32 cp = kCp1252High[byte - 0x80u];
    if (cp == 0) {
        return std::nullopt;
    }
    return cp;
}

std::optional<u8> cp1252_encode_codepoint(u32 codepoint) {
    if (codepoint < 0x80u || (codepoint >= 0xA0u && codepoint <= 0xFFu)) {
        return static_cast<u8>(codepoint);
    }
    for (std::size_t i = 0; i < kCp1252High.size(); ++i) {
        if (kCp1252High[i] == codepoint) {
            return static_cast<u8>(0x80u + i);
        }
    }
    return std::nullopt;
}

void append_utf8(std::string& out, u32 codepoint) {
    char bytes[4] = {};
    const std::size_t written = utfconv::encode_utf8(codepoint, bytes);
    out.append(bytes, written);
}

// Iterates code points of a (possibly replacement-decoded) UTF-16
// buffer, combining surrogate pairs.
template <typename Fn>
void for_each_codepoint(std::u16string_view text, Fn&& fn) {
    for (std::size_t i = 0; i < text.size(); ++i) {
        const u32 unit = static_cast<u16>(text[i]);
        if (unit >= 0xD800u && unit <= 0xDBFFu && i + 1 < text.size()) {
            const u32 low = static_cast<u16>(text[i + 1]);
            if (low >= 0xDC00u && low <= 0xDFFFu) {
                fn(0x10000u + ((unit - 0xD800u) << 10u) + (low - 0xDC00u));
                ++i;
                continue;
            }
        }
        fn(unit);
    }
}

} // namespace

std::string latin1_to_utf8(std::string_view bytes) {
    std::string out;
    out.reserve(bytes.size());
    for (const char c : bytes) {
        append_utf8(out, static_cast<u8>(c));
    }
    return out;
}

std::optional<std::string> utf8_to_latin1(std::string_view text) {
    const auto utf16 = utfconv::utf8_to_utf16(text);
    if (!utf16.has_value()) {
        return std::nullopt;
    }
    std::string out;
    bool ok = true;
    for_each_codepoint(*utf16, [&](u32 cp) {
        if (cp > 0xFFu) {
            ok = false;
            return;
        }
        out.push_back(static_cast<char>(static_cast<u8>(cp)));
    });
    if (!ok) {
        return std::nullopt;
    }
    return out;
}

std::string utf8_to_latin1_replace(std::string_view text) {
    const std::u16string utf16 = utfconv::utf8_to_utf16_replace(text);
    std::string out;
    for_each_codepoint(utf16, [&](u32 cp) {
        out.push_back(cp <= 0xFFu ? static_cast<char>(static_cast<u8>(cp)) : '?');
    });
    return out;
}

std::optional<std::string> cp1252_to_utf8(std::string_view bytes) {
    std::string out;
    for (const char c : bytes) {
        const auto cp = cp1252_decode_byte(static_cast<u8>(c));
        if (!cp.has_value()) {
            return std::nullopt;
        }
        append_utf8(out, *cp);
    }
    return out;
}

std::string cp1252_to_utf8_replace(std::string_view bytes) {
    std::string out;
    for (const char c : bytes) {
        const auto cp = cp1252_decode_byte(static_cast<u8>(c));
        append_utf8(out, cp.has_value() ? *cp : utfconv::kReplacement);
    }
    return out;
}

std::optional<std::string> utf8_to_cp1252(std::string_view text) {
    const auto utf16 = utfconv::utf8_to_utf16(text);
    if (!utf16.has_value()) {
        return std::nullopt;
    }
    std::string out;
    bool ok = true;
    for_each_codepoint(*utf16, [&](u32 cp) {
        const auto byte = cp1252_encode_codepoint(cp);
        if (!byte.has_value()) {
            ok = false;
            return;
        }
        out.push_back(static_cast<char>(*byte));
    });
    if (!ok) {
        return std::nullopt;
    }
    return out;
}

std::string utf8_to_cp1252_replace(std::string_view text) {
    const std::u16string utf16 = utfconv::utf8_to_utf16_replace(text);
    std::string out;
    for_each_codepoint(utf16, [&](u32 cp) {
        const auto byte = cp1252_encode_codepoint(cp);
        out.push_back(byte.has_value() ? static_cast<char>(*byte) : '?');
    });
    return out;
}

} // namespace whale::codepage

// ==== Cltoken.cpp (merged into JsonText) ====

namespace whale::cltoken {
namespace {

bool is_delimiter(char c, char delimiter) noexcept {
    if (delimiter == '\0') {
        return chclass::is_whitespace(c);
    }
    return c == delimiter;
}

enum class ScanKind { Token, End, UnterminatedQuote };

struct ScanResult {
    ScanKind kind = ScanKind::End;
    std::string text;
};

ScanResult scan_token(std::string_view& rest, bool use_escape, char delimiter) {
    while (!rest.empty() && is_delimiter(rest.front(), delimiter)) {
        rest.remove_prefix(1);
    }
    if (rest.empty()) {
        return ScanResult{ScanKind::End, {}};
    }
    if (rest.front() == '"') {
        rest.remove_prefix(1);
        std::string out;
        while (!rest.empty()) {
            const char c = rest.front();
            rest.remove_prefix(1);
            if (c == '"') {
                return ScanResult{ScanKind::Token, std::move(out)};
            }
            if (c == '\\' && use_escape) {
                if (rest.empty()) {
                    break;
                }
                out.push_back(rest.front());
                rest.remove_prefix(1);
                continue;
            }
            out.push_back(c);
        }
        return ScanResult{ScanKind::UnterminatedQuote, {}};
    }
    std::string out;
    bool in_quote = false;
    while (!rest.empty()) {
        const char c = rest.front();
        if (!in_quote && is_delimiter(c, delimiter)) {
            break;
        }
        rest.remove_prefix(1);
        out.push_back(c);
        if (c == '\\' && use_escape && in_quote) {
            // Preserve the escape pair verbatim inside quotes; the
            // escaped character does not toggle quote state.
            if (!rest.empty()) {
                out.push_back(rest.front());
                rest.remove_prefix(1);
            }
            continue;
        }
        if (c == '"') {
            in_quote = !in_quote;
        }
    }
    return ScanResult{ScanKind::Token, std::move(out)};
}

} // namespace

std::optional<std::string> next_token(std::string_view& rest, bool use_escape, char delimiter) {
    ScanResult result = scan_token(rest, use_escape, delimiter);
    if (result.kind != ScanKind::Token) {
        return std::nullopt;
    }
    return std::move(result.text);
}

std::optional<std::string> alnum_token(std::string_view& rest) {
    while (!rest.empty() && chclass::is_whitespace(rest.front())) {
        rest.remove_prefix(1);
    }
    std::string out;
    while (!rest.empty() && chclass::is_identifier(rest.front())) {
        out.push_back(rest.front());
        rest.remove_prefix(1);
    }
    if (out.empty()) {
        return std::nullopt;
    }
    return out;
}

std::optional<std::vector<std::string>> tokenize_all(std::string_view text, bool use_escape,
                                                     char delimiter) {
    std::vector<std::string> out;
    std::string_view rest = text;
    while (true) {
        ScanResult result = scan_token(rest, use_escape, delimiter);
        if (result.kind == ScanKind::End) {
            return out;
        }
        if (result.kind == ScanKind::UnterminatedQuote) {
            return std::nullopt;
        }
        out.push_back(std::move(result.text));
    }
}

} // namespace whale::cltoken

// ==== Cmdline.cpp (merged into JsonText) ====

namespace whale::cmdline {
namespace {

bool is_switch_token(std::string_view token) noexcept {
    return token.size() > 1 && token[0] == '-';
}

// Splits "name=value" switch text; returns {name, value} with
// has_value=false for "=value" (empty name).
bool split_switch_equals(std::string_view text, std::string_view& name,
                         std::string_view& value) noexcept {
    const std::size_t eq = text.find('=');
    if (eq == std::string_view::npos) {
        name = text;
        value = {};
        return false;
    }
    name = text.substr(0, eq);
    value = text.substr(eq + 1);
    return true;
}

} // namespace

std::optional<Parsed> parse(std::string_view command_line) {
    auto tokens = cltoken::tokenize_all(command_line, false);
    if (!tokens.has_value()) {
        return std::nullopt;
    }
    Parsed out;
    for (std::string& token : *tokens) {
        if (is_switch_token(token)) {
            std::string stripped = token.substr(1);
            out.switches.push_back(stripped);
            out.tokens.push_back(std::move(stripped));
        } else {
            out.tokens.push_back(std::move(token));
        }
    }
    return out;
}

bool Parsed::has_param(std::string_view name) const {
    return get_param(name).has_value();
}

std::optional<std::string> Parsed::get_param(std::string_view name) const {
    // Find the occurrence index of the matching switch so the
    // positional lookahead aligns with the tokens list.
    std::size_t switch_ordinal = 0;
    std::size_t matched_ordinal = 0;
    bool found_switch = false;
    std::string_view matched_value;
    bool matched_has_equals = false;
    for (const std::string& sw : switches) {
        std::string_view sw_name;
        std::string_view sw_value;
        const bool has_equals = split_switch_equals(sw, sw_name, sw_value);
        if (sw_name == name) {
            matched_ordinal = switch_ordinal;
            matched_value = sw_value;
            matched_has_equals = has_equals;
            found_switch = true;
            break;
        }
        ++switch_ordinal;
    }
    if (!found_switch) {
        return std::nullopt;
    }
    if (matched_has_equals) {
        return std::string{matched_value};
    }
    // Bare switch: value is the following token when it is not
    // itself a switch. Switch-derived tokens appear in `tokens` in
    // the same order as `switches`, so walk both in lockstep
    // (a positional token spelled exactly like the next switch is
    // indistinguishable from it — the same ambiguity the engine's
    // dual-list representation has).
    std::size_t seen_switches = 0;
    for (std::size_t i = 0; i < tokens.size(); ++i) {
        const bool is_switch_position =
            seen_switches < switches.size() && tokens[i] == switches[seen_switches];
        if (!is_switch_position) {
            continue;
        }
        if (seen_switches == matched_ordinal) {
            if (i + 1 < tokens.size()) {
                const bool next_is_switch = seen_switches + 1 < switches.size() &&
                                            tokens[i + 1] == switches[seen_switches + 1];
                if (!next_is_switch) {
                    return tokens[i + 1];
                }
            }
            return std::string{"1"};
        }
        ++seen_switches;
    }
    return std::string{"1"};
}

std::size_t Parsed::count_param(std::string_view name) const {
    std::size_t count = 0;
    for (const std::string& sw : switches) {
        std::string_view sw_name;
        std::string_view sw_value;
        split_switch_equals(sw, sw_name, sw_value);
        if (sw_name == name) {
            ++count;
        }
    }
    return count;
}

std::string build_from_argv(std::span<const std::string> argv, std::string_view prefix,
                            std::string_view suffix) {
    std::string out;
    const auto append_piece = [&](std::string_view piece) {
        if (!out.empty()) {
            out.push_back(' ');
        }
        out.append(piece);
    };
    if (!prefix.empty()) {
        append_piece(prefix);
    }
    for (std::size_t arg_index = 1; arg_index < argv.size(); ++arg_index) {
        std::string arg = argv[arg_index];
        if (arg.find(' ') != std::string::npos && arg.find('"') == std::string::npos) {
            const std::size_t equals_at = arg.find('=');
            if (equals_at != std::string::npos && equals_at > 0 &&
                arg.find(' ') > equals_at) {
                std::string quoted = arg.substr(0, equals_at + 1);
                quoted.push_back('"');
                quoted.append(arg.substr(equals_at + 1));
                quoted.push_back('"');
                arg = std::move(quoted);
            } else {
                arg = "\"" + arg + "\"";
            }
        }
        append_piece(arg);
    }
    if (!suffix.empty()) {
        append_piece(suffix);
    }
    return out;
}

} // namespace whale::cmdline

// ==== Grammarcli.cpp (merged into JsonText) ====


namespace whale::grammarcli {
namespace {

struct Parser {
    std::string_view text;
    bool allow_quoted = true;
    std::size_t pos = 0;
    Result result;

    [[nodiscard]] bool at_end() const { return pos >= text.size(); }
    [[nodiscard]] char peek() const { return at_end() ? '\0' : text[pos]; }

    void skip_whitespace() {
        while (!at_end() && chclass::is_whitespace(text[pos])) {
            ++pos;
        }
    }

    bool fail(ParseError code, std::size_t at) {
        result.error = code;
        result.error_offset = at;
        return false;
    }

    // Parses a value at the cursor (after leading whitespace):
    // quoted (quotes stripped, no escapes) or a bare run of
    // non-whitespace, non-quote characters.
    std::optional<std::string> parse_value() {
        skip_whitespace();
        if (at_end()) {
            return std::string{};
        }
        if (peek() == '"') {
            const std::size_t quote_at = pos;
            ++pos;
            const std::size_t content_start = pos;
            while (!at_end() && peek() != '"') {
                ++pos;
            }
            if (at_end()) {
                fail(ParseError::UnbalancedQuote, quote_at);
                return std::nullopt;
            }
            std::string value{text.substr(content_start, pos - content_start)};
            ++pos; // closing quote
            return value;
        }
        const std::size_t start = pos;
        while (!at_end() && !chclass::is_whitespace(peek()) && peek() != '"') {
            ++pos;
        }
        return std::string{text.substr(start, pos - start)};
    }

    // Parses one item; returns false on error or at end of input.
    bool parse_cmd() {
        skip_whitespace();
        if (at_end()) {
            return false;
        }
        if (peek() == '"') {
            const std::size_t quote_at = pos;
            if (!allow_quoted) {
                fail(ParseError::DisallowedQuotedCommand, quote_at);
                return false;
            }
            ++pos;
            while (true) {
                skip_whitespace();
                if (at_end()) {
                    fail(ParseError::UnbalancedQuote, quote_at);
                    return false;
                }
                if (peek() == '"') {
                    ++pos;
                    return true;
                }
                if (!parse_cmd()) {
                    return false;
                }
            }
        }
        const std::size_t item_start = pos;
        // Optional sigil prefix.
        if (peek() == '/') {
            ++pos;
        } else if (peek() == '-') {
            ++pos;
            if (peek() == '-') {
                ++pos;
            }
        }
        const std::size_t ident_start = pos;
        if (!at_end() && (chclass::is_alpha(peek()) || peek() == '_')) {
            ++pos;
            while (!at_end() &&
                   (chclass::is_alphanumeric(peek()) || peek() == '_' || peek() == '.')) {
                ++pos;
            }
        }
        const std::string_view ident = text.substr(ident_start, pos - ident_start);
        if (ident.empty()) {
            // Bare value from the item start (sigil included).
            pos = item_start;
            auto value = parse_value();
            if (!value.has_value()) {
                return false;
            }
            if (value->empty()) {
                return false;
            }
            result.items.push_back(Item{std::string{}, std::move(*value)});
            return true;
        }
        skip_whitespace();
        if (!at_end() && peek() == '=') {
            ++pos;
            auto value = parse_value();
            if (!value.has_value()) {
                return false;
            }
            result.items.push_back(Item{std::string{ident}, std::move(*value)});
        } else {
            result.items.push_back(Item{std::string{ident}, std::string{}});
        }
        return true;
    }
};

} // namespace

Result parse_grammar_cli(std::string_view text, bool allow_quoted_commands) {
    Parser parser{text, allow_quoted_commands, 0, Result{}};
    while (true) {
        parser.skip_whitespace();
        if (parser.at_end()) {
            break;
        }
        if (!parser.parse_cmd()) {
            break;
        }
    }
    return std::move(parser.result);
}

} // namespace whale::grammarcli

// ==== Textfilter.cpp (merged into JsonText) ====


namespace whale::textfilter {
namespace {

bool is_space(char c) noexcept {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f';
}

bool is_break_char(char c) noexcept {
    return is_space(c) || c == '(' || c == ')' || c == '&' || c == '|' || c == '!';
}

char lower_of(char c) noexcept { return chclass::to_lower(c); }

bool contains_ignore_case(std::string_view haystack, std::string_view needle) noexcept {
    if (needle.empty()) {
        return true;
    }
    if (needle.size() > haystack.size()) {
        return false;
    }
    for (std::size_t i = 0; i + needle.size() <= haystack.size(); ++i) {
        bool match = true;
        for (std::size_t j = 0; j < needle.size(); ++j) {
            if (lower_of(haystack[i + j]) != lower_of(needle[j])) {
                match = false;
                break;
            }
        }
        if (match) {
            return true;
        }
    }
    return false;
}

bool starts_with_ignore_case(std::string_view text, std::string_view prefix) noexcept {
    if (prefix.size() > text.size()) {
        return false;
    }
    for (std::size_t i = 0; i < prefix.size(); ++i) {
        if (lower_of(text[i]) != lower_of(prefix[i])) {
            return false;
        }
    }
    return true;
}

bool ends_with_ignore_case(std::string_view text, std::string_view suffix) noexcept {
    if (suffix.size() > text.size()) {
        return false;
    }
    const std::size_t offset = text.size() - suffix.size();
    for (std::size_t i = 0; i < suffix.size(); ++i) {
        if (lower_of(text[offset + i]) != lower_of(suffix[i])) {
            return false;
        }
    }
    return true;
}

bool term_matches(const Node& node, std::string_view haystack) {
    bool result = false;
    switch (node.mode) {
        case CompareMode::Partial:
            result = contains_ignore_case(haystack, node.text);
            break;
        case CompareMode::Exact:
            result = haystack.size() == node.text.size() &&
                     contains_ignore_case(haystack, node.text);
            break;
        case CompareMode::StartsWith:
            result = starts_with_ignore_case(haystack, node.text);
            break;
        case CompareMode::EndsWith:
            result = ends_with_ignore_case(haystack, node.text);
            break;
    }
    return node.inverted ? !result : result;
}

bool evaluate(const Node& node, std::string_view haystack) {
    switch (node.kind) {
        case Node::Kind::Term:
            return term_matches(node, haystack);
        case Node::Kind::Not:
            return node.children.empty() ? true : !evaluate(node.children[0], haystack);
        case Node::Kind::And:
            for (const Node& child : node.children) {
                if (!evaluate(child, haystack)) {
                    return false;
                }
            }
            return true;
        case Node::Kind::Or:
            for (const Node& child : node.children) {
                if (evaluate(child, haystack)) {
                    return true;
                }
            }
            return false;
    }
    return false;
}

std::string unescape_quoted(std::string_view inner, char quote) {
    std::string out;
    out.reserve(inner.size());
    for (std::size_t i = 0; i < inner.size(); ++i) {
        if (inner[i] == '\\' && i + 1 < inner.size() && inner[i + 1] == quote) {
            out.push_back(quote);
            ++i;
        } else if (inner[i] == '\\' && i + 1 < inner.size() && inner[i + 1] == '\\') {
            out.push_back('\\');
            ++i;
        } else {
            out.push_back(inner[i]);
        }
    }
    return out;
}

// Converts a raw token into a term node, applying the prefix rules.
Node make_term(std::string_view raw) {
    Node node;
    node.kind = Node::Kind::Term;
    std::string_view text = raw;
    if (!text.empty() && text[0] == '+') {
        node.mode = CompareMode::Exact;
        text.remove_prefix(1);
    } else if (text.size() > 3 && text.substr(0, 3) == "...") {
        node.mode = CompareMode::EndsWith;
        text.remove_prefix(3);
    } else if (text.size() > 3 && text.substr(text.size() - 3) == "...") {
        node.mode = CompareMode::StartsWith;
        text.remove_suffix(3);
    }
    if (text.size() > 1 && text[0] == '-') {
        node.inverted = true;
        text.remove_prefix(1);
    }
    if (text.size() >= 2 && (text[0] == '"' || text[0] == '\'') && text.back() == text[0]) {
        node.text = unescape_quoted(text.substr(1, text.size() - 2), text[0]);
    } else {
        node.text = std::string{text};
    }
    return node;
}

enum class TokenKind { Term, And, Or, Not, LeftParen, RightParen, End };

struct Token {
    TokenKind kind = TokenKind::End;
    std::string_view text{};
};

std::vector<Token> tokenize(std::string_view text, std::string& error) {
    std::vector<Token> tokens;
    std::size_t i = 0;
    const auto starts_word_operator = [&](const char* word, std::size_t len) {
        if (text.substr(i, len) != word) {
            return false;
        }
        const std::size_t after = i + len;
        return after >= text.size() || is_space(text[after]) || text[after] == '(';
    };
    while (i < text.size()) {
        const char c = text[i];
        if (is_space(c)) {
            ++i;
            continue;
        }
        if (c == '(') {
            tokens.push_back(Token{TokenKind::LeftParen, {}});
            ++i;
            continue;
        }
        if (c == ')') {
            tokens.push_back(Token{TokenKind::RightParen, {}});
            ++i;
            continue;
        }
        if (c == '&') {
            i += (i + 1 < text.size() && text[i + 1] == '&') ? 2 : 1;
            tokens.push_back(Token{TokenKind::And, {}});
            continue;
        }
        if (c == '|') {
            i += (i + 1 < text.size() && text[i + 1] == '|') ? 2 : 1;
            tokens.push_back(Token{TokenKind::Or, {}});
            continue;
        }
        if (c == '!') {
            ++i;
            tokens.push_back(Token{TokenKind::Not, {}});
            continue;
        }
        if (starts_word_operator("AND", 3)) {
            i += 3;
            tokens.push_back(Token{TokenKind::And, {}});
            continue;
        }
        if (starts_word_operator("NOT", 3)) {
            i += 3;
            tokens.push_back(Token{TokenKind::Not, {}});
            continue;
        }
        if (starts_word_operator("OR", 2)) {
            i += 2;
            tokens.push_back(Token{TokenKind::Or, {}});
            continue;
        }
        // A term is a run of bare characters and/or quoted segments
        // (so -"exact phrase" tokenizes as one term).
        const std::size_t start = i;
        while (i < text.size()) {
            const char tc = text[i];
            if (is_break_char(tc)) {
                break;
            }
            if (tc == '"' || tc == '\'') {
                const char quote = tc;
                ++i;
                bool closed = false;
                while (i < text.size()) {
                    if (text[i] == '\\' && i + 1 < text.size()) {
                        i += 2;
                        continue;
                    }
                    if (text[i] == quote) {
                        ++i;
                        closed = true;
                        break;
                    }
                    ++i;
                }
                if (!closed) {
                    error = "unterminated quoted string";
                    return {};
                }
                continue;
            }
            ++i;
        }
        tokens.push_back(Token{TokenKind::Term, text.substr(start, i - start)});
    }
    tokens.push_back(Token{TokenKind::End, {}});
    return tokens;
}

struct Parser {
    const std::vector<Token>* tokens = nullptr;
    std::size_t pos = 0;
    std::string error;

    [[nodiscard]] const Token& peek() const { return (*tokens)[pos]; }
    const Token& take() { return (*tokens)[pos++]; }

    bool at_primary_start() const {
        const TokenKind kind = peek().kind;
        return kind == TokenKind::Term || kind == TokenKind::LeftParen || kind == TokenKind::Not;
    }

    std::optional<Node> parse_expression() {
        auto left = parse_and();
        if (!left.has_value()) {
            return std::nullopt;
        }
        if (peek().kind != TokenKind::Or) {
            return left;
        }
        Node node;
        node.kind = Node::Kind::Or;
        node.children.push_back(std::move(*left));
        while (peek().kind == TokenKind::Or) {
            take();
            auto right = parse_and();
            if (!right.has_value()) {
                return std::nullopt;
            }
            node.children.push_back(std::move(*right));
        }
        return node;
    }

    std::optional<Node> parse_and() {
        auto first = parse_unary();
        if (!first.has_value()) {
            return std::nullopt;
        }
        Node node;
        node.kind = Node::Kind::And;
        node.children.push_back(std::move(*first));
        while (true) {
            if (peek().kind == TokenKind::And) {
                take();
            } else if (!at_primary_start()) {
                break;
            }
            auto next = parse_unary();
            if (!next.has_value()) {
                return std::nullopt;
            }
            node.children.push_back(std::move(*next));
        }
        if (node.children.size() == 1) {
            return std::move(node.children[0]);
        }
        return node;
    }

    std::optional<Node> parse_unary() {
        if (peek().kind == TokenKind::Not) {
            take();
            auto inner = parse_unary();
            if (!inner.has_value()) {
                return std::nullopt;
            }
            Node node;
            node.kind = Node::Kind::Not;
            node.children.push_back(std::move(*inner));
            return node;
        }
        return parse_primary();
    }

    std::optional<Node> parse_primary() {
        if (peek().kind == TokenKind::LeftParen) {
            take();
            auto inner = parse_expression();
            if (!inner.has_value()) {
                return std::nullopt;
            }
            if (peek().kind != TokenKind::RightParen) {
                error = "missing closing parenthesis";
                return std::nullopt;
            }
            take();
            return inner;
        }
        if (peek().kind == TokenKind::Term) {
            const Token token = take();
            return make_term(token.text);
        }
        error = "expected a term";
        return std::nullopt;
    }
};

} // namespace

std::optional<Filter> Filter::parse(std::string_view text, std::string* error) {
    std::string local_error;
    const std::vector<Token> tokens = tokenize(text, local_error);
    if (!local_error.empty()) {
        if (error != nullptr) {
            *error = local_error;
        }
        return std::nullopt;
    }
    // Empty / whitespace-only filters match everything.
    bool only_end = tokens.size() == 1;
    if (only_end) {
        Filter filter;
        filter.is_empty_ = true;
        return filter;
    }
    Parser parser{&tokens, 0, {}};
    auto root = parser.parse_expression();
    if (!root.has_value()) {
        if (error != nullptr) {
            *error = parser.error.empty() ? "invalid filter expression" : parser.error;
        }
        return std::nullopt;
    }
    if (parser.peek().kind != TokenKind::End) {
        if (error != nullptr) {
            *error = "unexpected trailing input";
        }
        return std::nullopt;
    }
    Filter filter{std::move(*root)};
    filter.is_empty_ = false;
    return filter;
}

bool Filter::matches(std::string_view haystack) const {
    if (is_empty_) {
        return true;
    }
    return evaluate(root_, haystack);
}

bool matches_filter(std::string_view filter_text, std::string_view haystack) {
    const auto filter = Filter::parse(filter_text);
    return filter.has_value() && filter->matches(haystack);
}

} // namespace whale::textfilter

// ==== Wildcard.cpp (merged into JsonText) ====


namespace whale::wildcard {
namespace {

struct Matcher {
    std::string_view pattern;
    std::string_view text;
    // memo[(p * (text.size()+1)) + t]: -1 unknown, 0 no, 1 yes.
    std::vector<signed char> memo;

    [[nodiscard]] bool matches(usize p, usize t) {
        signed char& slot = memo[p * (text.size() + 1) + t];
        if (slot >= 0) {
            return slot == 1;
        }
        const bool result = compute(p, t);
        slot = result ? 1 : 0;
        return result;
    }

    // Reads one class member character (honoring backslash escapes).
    // Returns false at the closing bracket or end of pattern.
    bool class_char(usize& index, char& out) const {
        if (index >= pattern.size()) {
            return false;
        }
        if (pattern[index] == '\\' && index + 1 < pattern.size()) {
            out = pattern[index + 1];
            index += 2;
            return true;
        }
        out = pattern[index++];
        return true;
    }

    // Parses a [...] class starting at `open`; on success returns true,
    // sets matched/negated, and advances `next` past ']'. An unterminated
    // class returns false (caller treats '[' literally).
    bool parse_class(usize open, char c, bool& matched, usize& next) const {
        usize i = open + 1;
        bool negate = false;
        if (i < pattern.size() && (pattern[i] == '!' || pattern[i] == '^')) {
            negate = true;
            ++i;
        }
        bool hit = false;
        bool first = true;
        while (i < pattern.size()) {
            if (pattern[i] == ']' && !first) {
                matched = negate ? !hit : hit;
                next = i + 1;
                return true;
            }
            first = false;
            char lo = 0;
            if (!class_char(i, lo)) {
                break;
            }
            if (i < pattern.size() && pattern[i] == '-' && i + 1 < pattern.size() &&
                pattern[i + 1] != ']') {
                ++i; // consume '-'
                char hi = 0;
                if (!class_char(i, hi)) {
                    break;
                }
                if (lo <= c && c <= hi) {
                    hit = true;
                }
            } else if (c == lo) {
                hit = true;
            }
        }
        return false;
    }

    bool compute(usize p, usize t) {
        if (p >= pattern.size()) {
            return t >= text.size();
        }
        const char pc = pattern[p];
        if (pc == '*') {
            usize star = p;
            while (star < pattern.size() && pattern[star] == '*') {
                ++star;
            }
            if (star >= pattern.size()) {
                return true;
            }
            for (usize k = t; k <= text.size(); ++k) {
                if (matches(star, k)) {
                    return true;
                }
            }
            return false;
        }
        if (t >= text.size()) {
            return false;
        }
        if (pc == '?') {
            return matches(p + 1, t + 1);
        }
        if (pc == '\\') {
            if (p + 1 >= pattern.size()) {
                return text[t] == '\\' && matches(p + 1, t + 1);
            }
            return text[t] == pattern[p + 1] && matches(p + 2, t + 1);
        }
        if (pc == '[') {
            bool matched = false;
            usize next = p;
            if (parse_class(p, text[t], matched, next)) {
                return matched && matches(next, t + 1);
            }
            return text[t] == '[' && matches(p + 1, t + 1);
        }
        return text[t] == pc && matches(p + 1, t + 1);
    }
};

} // namespace

bool wildcard_match(std::string_view pattern, std::string_view text) {
    Matcher matcher;
    matcher.pattern = pattern;
    matcher.text = text;
    matcher.memo.assign((pattern.size() + 1) * (text.size() + 1), -1);
    return matcher.matches(0, 0);
}

} // namespace whale::wildcard

// ==== Pathname.cpp (merged into JsonText) ====


namespace whale::pathname {
namespace {

usize last_separator(std::string_view path) {
    for (usize i = path.size(); i > 0; --i) {
        if (is_separator(path[i - 1])) {
            return i - 1;
        }
    }
    return std::string_view::npos;
}

// Index of the extension dot in the filename part, or npos. A dot at the
// very start of the filename does not count.
usize extension_dot(std::string_view path) {
    const usize name_begin = last_separator(path) == std::string_view::npos
                                 ? 0
                                 : last_separator(path) + 1;
    for (usize i = path.size(); i > name_begin + 1; --i) {
        if (path[i - 1] == '.') {
            return i - 1;
        }
    }
    return std::string_view::npos;
}

bool is_drive_prefix(std::string_view path) {
    auto is_alpha = [](char c) {
        return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
    };
    return path.size() >= 2 && is_alpha(path[0]) && path[1] == ':';
}

} // namespace

bool is_separator(char c) { return c == '/' || c == '\\'; }

bool is_absolute(std::string_view path) {
    return (!path.empty() && is_separator(path.front())) || is_drive_prefix(path);
}

bool is_relative(std::string_view path) { return !is_absolute(path); }

std::string file_name(std::string_view path) {
    const usize sep = last_separator(path);
    if (sep == std::string_view::npos) {
        return std::string(path);
    }
    return std::string(path.substr(sep + 1));
}

std::string file_stem(std::string_view path) {
    const usize dot = extension_dot(path);
    if (dot == std::string_view::npos) {
        return file_name(path);
    }
    const usize sep = last_separator(path);
    const usize name_begin = sep == std::string_view::npos ? 0 : sep + 1;
    return std::string(path.substr(name_begin, dot - name_begin));
}

std::string parent_path(std::string_view path) {
    const usize sep = last_separator(path);
    if (sep == std::string_view::npos) {
        return {};
    }
    if (sep == 0) {
        return "/";
    }
    return std::string(path.substr(0, sep));
}

std::string extension(std::string_view path, bool include_dot) {
    const usize dot = extension_dot(path);
    if (dot == std::string_view::npos) {
        return {};
    }
    return include_dot ? std::string(path.substr(dot)) : std::string(path.substr(dot + 1));
}

std::string with_extension(std::string_view path, std::string_view ext) {
    if (!ext.empty() && ext.front() == '.') {
        ext.remove_prefix(1);
    }
    std::string base(path);
    if (const usize dot = extension_dot(path); dot != std::string_view::npos) {
        base.resize(dot);
    }
    if (!ext.empty()) {
        base.push_back('.');
        base.append(ext);
    }
    return base;
}

std::string normalize(std::string_view path) {
    std::string replaced(path);
    for (char& c : replaced) {
        if (c == '\\') {
            c = '/';
        }
    }
    const bool absolute = !replaced.empty() && replaced.front() == '/';
    std::vector<std::string_view> segments;
    std::string_view rest(replaced);
    while (!rest.empty()) {
        const usize slash = rest.find('/');
        const std::string_view segment =
            slash == std::string_view::npos ? rest : rest.substr(0, slash);
        if (segment == "..") {
            if (!segments.empty() && segments.back() != "..") {
                segments.pop_back();
            } else if (!absolute) {
                segments.push_back(segment);
            }
        } else if (!segment.empty() && segment != ".") {
            segments.push_back(segment);
        }
        if (slash == std::string_view::npos) {
            break;
        }
        rest = rest.substr(slash + 1);
    }

    std::string out;
    if (absolute) {
        out.push_back('/');
    }
    for (usize i = 0; i < segments.size(); ++i) {
        if (i > 0 || absolute) {
            // separator before every segment except a leading relative one
            if (i > 0) {
                out.push_back('/');
            }
        }
        out.append(segments[i]);
    }
    if (out.empty()) {
        return absolute ? "/" : ".";
    }
    return out;
}

std::string join(std::string_view a, std::string_view b) {
    if (b.empty()) {
        return normalize(a);
    }
    if (is_absolute(b)) {
        return normalize(b);
    }
    if (a.empty()) {
        return normalize(b);
    }
    std::string combined(a);
    combined.push_back('/');
    combined.append(b);
    return normalize(combined);
}

} // namespace whale::pathname

// ==== Strbuild.cpp (merged into JsonText) ====


namespace whale::strbuild {
namespace {

void append_padded(StringBuilder& builder, std::string_view rendered, int width, bool left_align,
                   bool numeric_zero_pad) {
    const auto size = static_cast<i64>(rendered.size());
    if (width <= size) {
        builder.append(rendered);
        return;
    }
    const std::size_t padding = static_cast<std::size_t>(width - size);
    if (left_align) {
        builder.append(rendered);
        builder.append_repeat(' ', padding);
        return;
    }
    if (numeric_zero_pad && !rendered.empty()) {
        if (rendered.front() == '-') {
            builder.append('-');
            builder.append_repeat('0', padding);
            builder.append(rendered.substr(1));
            return;
        }
        builder.append_repeat('0', padding);
        builder.append(rendered);
        return;
    }
    builder.append_repeat(' ', padding);
    builder.append(rendered);
}

std::string render_real(const FormatArg& arg, char conversion, int precision) {
    const int effective = precision < 0 ? 6 : precision;
    char wide_format[16];
    std::snprintf(wide_format, sizeof(wide_format), "%%.%d%c", effective, conversion);
    char buffer[512];
    const int written = std::snprintf(buffer, sizeof(buffer), wide_format, arg.real_value);
    if (written < 0) {
        return {};
    }
    const std::size_t length =
        std::min<std::size_t>(static_cast<std::size_t>(written), sizeof(buffer) - 1);
    return std::string(buffer, length);
}

i64 as_signed(const FormatArg& arg) {
    switch (arg.kind) {
        case FormatArg::Kind::Signed:
            return arg.signed_value;
        case FormatArg::Kind::Unsigned:
            return static_cast<i64>(arg.unsigned_value);
        case FormatArg::Kind::Real:
            return static_cast<i64>(arg.real_value);
        case FormatArg::Kind::Character:
            return static_cast<i64>(arg.char_value);
        case FormatArg::Kind::Text:
            return 0;
    }
    return 0;
}

u64 as_unsigned(const FormatArg& arg) {
    switch (arg.kind) {
        case FormatArg::Kind::Unsigned:
            return arg.unsigned_value;
        case FormatArg::Kind::Signed:
            return static_cast<u64>(arg.signed_value);
        case FormatArg::Kind::Real:
            return static_cast<u64>(arg.real_value);
        case FormatArg::Kind::Character:
            return static_cast<u64>(static_cast<unsigned char>(arg.char_value));
        case FormatArg::Kind::Text:
            return 0;
    }
    return 0;
}

} // namespace

StringBuilder& StringBuilder::append(std::string_view text) {
    buffer_.append(text);
    return *this;
}

StringBuilder& StringBuilder::append_repeat(char c, std::size_t count) {
    buffer_.append(count, c);
    return *this;
}

StringBuilder& StringBuilder::append_int(i64 value) {
    char buffer[24];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    buffer_.append(buffer, result.ptr);
    return *this;
}

StringBuilder& StringBuilder::append_uint(u64 value) {
    char buffer[24];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    buffer_.append(buffer, result.ptr);
    return *this;
}

StringBuilder& StringBuilder::append_hex(u64 value, bool upper_case, int min_width) {
    char reversed[16];
    int count = 0;
    u64 remaining = value;
    do {
        const unsigned digit = static_cast<unsigned>(remaining & 0xFull);
        reversed[count++] = static_cast<char>(digit < 10 ? '0' + digit
                                                         : (upper_case ? 'A' : 'a') + digit - 10);
        remaining >>= 4u;
    } while (remaining != 0);
    for (int i = count; i < min_width; ++i) {
        buffer_.push_back('0');
    }
    while (count > 0) {
        buffer_.push_back(reversed[--count]);
    }
    return *this;
}

StringBuilder& StringBuilder::append_double(f64 value, int precision) {
    char format[16];
    std::snprintf(format, sizeof(format), "%%.%dg", precision);
    char buffer[512];
    const int written = std::snprintf(buffer, sizeof(buffer), format, value);
    if (written > 0) {
        buffer_.append(buffer, std::min<std::size_t>(static_cast<std::size_t>(written),
                                                     sizeof(buffer) - 1));
    }
    return *this;
}

StringBuilder& StringBuilder::append_format(std::string_view fmt,
                                            std::span<const FormatArg> args) {
    std::size_t i = 0;
    std::size_t arg_index = 0;
    while (i < fmt.size()) {
        if (fmt[i] != '%') {
            buffer_.push_back(fmt[i]);
            ++i;
            continue;
        }
        ++i;
        if (i >= fmt.size()) {
            buffer_.push_back('%');
            break;
        }
        bool left_align = false;
        bool zero_pad = false;
        while (i < fmt.size() && (fmt[i] == '-' || fmt[i] == '0')) {
            if (fmt[i] == '-') {
                left_align = true;
            } else {
                zero_pad = true;
            }
            ++i;
        }
        int width = 0;
        while (i < fmt.size() && fmt[i] >= '0' && fmt[i] <= '9') {
            width = width * 10 + (fmt[i] - '0');
            ++i;
        }
        int precision = -1;
        if (i < fmt.size() && fmt[i] == '.') {
            ++i;
            precision = 0;
            while (i < fmt.size() && fmt[i] >= '0' && fmt[i] <= '9') {
                precision = precision * 10 + (fmt[i] - '0');
                ++i;
            }
        }
        if (i >= fmt.size()) {
            buffer_.push_back('%');
            break;
        }
        const char conversion = fmt[i];
        ++i;
        const bool supported = conversion == '%' || conversion == 'c' || conversion == 's' ||
                               conversion == 'd' || conversion == 'i' || conversion == 'u' ||
                               conversion == 'x' || conversion == 'X' || conversion == 'f' ||
                               conversion == 'e' || conversion == 'g';
        if (!supported) {
            buffer_.push_back('%');
            buffer_.push_back(conversion);
            continue;
        }
        if (conversion == '%') {
            append_padded(*this, "%", width, left_align, false);
            continue;
        }
        if (arg_index >= args.size()) {
            buffer_.push_back('%');
            buffer_.push_back(conversion);
            continue;
        }
        const FormatArg& arg = args[arg_index++];
        switch (conversion) {
            case 'd':
            case 'i': {
                StringBuilder number;
                number.append_int(as_signed(arg));
                append_padded(*this, number.view(), width, left_align, zero_pad);
                break;
            }
            case 'u': {
                StringBuilder number;
                number.append_uint(as_unsigned(arg));
                append_padded(*this, number.view(), width, left_align, zero_pad);
                break;
            }
            case 'x':
            case 'X': {
                StringBuilder number;
                number.append_hex(as_unsigned(arg), conversion == 'X');
                append_padded(*this, number.view(), width, left_align, zero_pad);
                break;
            }
            case 'f':
            case 'e':
            case 'g':
                append_padded(*this, render_real(arg, conversion, precision), width, left_align,
                              zero_pad);
                break;
            case 's': {
                std::string_view text =
                    arg.kind == FormatArg::Kind::Text ? arg.text_value : std::string_view{};
                if (precision >= 0 && static_cast<std::size_t>(precision) < text.size()) {
                    text = text.substr(0, static_cast<std::size_t>(precision));
                }
                append_padded(*this, text, width, left_align, false);
                break;
            }
            case 'c': {
                const char ch = arg.kind == FormatArg::Kind::Character
                                    ? arg.char_value
                                    : static_cast<char>(as_signed(arg));
                append_padded(*this, std::string_view{&ch, 1}, width, left_align, false);
                break;
            }
            default:
                break;
        }
    }
    return *this;
}

std::string join(std::string_view separator, std::span<const std::string_view> parts) {
    std::string out;
    for (std::size_t i = 0; i < parts.size(); ++i) {
        if (i != 0) {
            out.append(separator);
        }
        out.append(parts[i]);
    }
    return out;
}

} // namespace whale::strbuild

// ==== Ini.cpp (merged into JsonText) ====


namespace whale::ini {
namespace {

bool fail(Error* error, ErrorCode code, u32 line) {
    if (error != nullptr) {
        error->code = code;
        error->line = line;
    }
    return false;
}

std::string_view trim(std::string_view text) {
    while (!text.empty() && (text.front() == ' ' || text.front() == '\t')) {
        text.remove_prefix(1);
    }
    while (!text.empty()) {
        const char c = text.back();
        if (c != ' ' && c != '\t' && c != '\r') {
            break;
        }
        text.remove_suffix(1);
    }
    return text;
}

void put_value(Section& section, std::string key, std::string value) {
    for (auto& entry : section.entries) {
        if (entry.first == key) {
            entry.second = std::move(value);
            return;
        }
    }
    section.entries.emplace_back(std::move(key), std::move(value));
}

Section& ensure_section(Document& document, std::string_view name) {
    for (Section& section : document.sections) {
        if (section.name == name) {
            return section;
        }
    }
    document.sections.push_back(Section{std::string(name), {}});
    return document.sections.back();
}

} // namespace

const std::string* Section::find(std::string_view key) const {
    for (const auto& entry : entries) {
        if (entry.first == key) {
            return &entry.second;
        }
    }
    return nullptr;
}

const Section* Document::find_section(std::string_view name) const {
    for (const Section& section : sections) {
        if (section.name == name) {
            return &section;
        }
    }
    return nullptr;
}

std::optional<std::string> Document::get(std::string_view section, std::string_view key) const {
    const Section* found = find_section(section);
    if (found == nullptr) {
        return std::nullopt;
    }
    const std::string* value = found->find(key);
    if (value == nullptr) {
        return std::nullopt;
    }
    return *value;
}

void Document::set(std::string_view section, std::string key, std::string value) {
    Section& target = ensure_section(*this, section);
    put_value(target, std::move(key), std::move(value));
}

std::optional<Document> parse(std::string_view text, Error* error) {
    if (error != nullptr) {
        *error = Error{};
    }
    Document document;
    usize current_index = 0;
    bool have_section = false;

    u32 line_number = 0;
    usize start = 0;
    while (start <= text.size()) {
        const usize newline = text.find('\n', start);
        const std::string_view raw_line =
            newline == std::string_view::npos ? text.substr(start) : text.substr(start, newline - start);
        ++line_number;
        start = newline == std::string_view::npos ? text.size() + 1 : newline + 1;

        const std::string_view line = trim(raw_line);
        if (line.empty() || line.front() == ';' || line.front() == '#') {
            continue;
        }
        if (line.front() == '[') {
            if (line.size() < 2 || line.back() != ']') {
                fail(error, ErrorCode::BadSectionHeader, line_number);
                return std::nullopt;
            }
            const std::string_view name = trim(line.substr(1, line.size() - 2));
            if (name.empty()) {
                fail(error, ErrorCode::EmptySectionName, line_number);
                return std::nullopt;
            }
            (void)ensure_section(document, name);
            for (usize i = 0; i < document.sections.size(); ++i) {
                if (document.sections[i].name == name) {
                    current_index = i;
                    break;
                }
            }
            have_section = true;
            continue;
        }
        const usize equals = line.find('=');
        if (equals == std::string_view::npos) {
            fail(error, ErrorCode::MissingEquals, line_number);
            return std::nullopt;
        }
        const std::string_view key = trim(line.substr(0, equals));
        if (key.empty()) {
            fail(error, ErrorCode::EmptyKey, line_number);
            return std::nullopt;
        }
        std::string_view value = trim(line.substr(equals + 1));
        // Inline comment: whitespace followed by ';' ends the value.
        for (usize i = 1; i < value.size(); ++i) {
            if (value[i] == ';' && (value[i - 1] == ' ' || value[i - 1] == '\t')) {
                value = trim(value.substr(0, i));
                break;
            }
        }
        Section& target = have_section ? document.sections[current_index]
                                       : ensure_section(document, "");
        if (!have_section) {
            current_index = 0;
            for (usize i = 0; i < document.sections.size(); ++i) {
                if (document.sections[i].name.empty()) {
                    current_index = i;
                    break;
                }
            }
        }
        put_value(target, std::string(key), std::string(value));
    }
    return document;
}

std::string serialize(const Document& document) {
    std::string out;
    bool first_section = true;
    for (const Section& section : document.sections) {
        if (!section.name.empty()) {
            if (!first_section || !out.empty()) {
                out.push_back('\n');
            }
            out.push_back('[');
            out += section.name;
            out += "]\n";
        }
        first_section = false;
        for (const auto& entry : section.entries) {
            out += entry.first;
            out.push_back('=');
            out += entry.second;
            out.push_back('\n');
        }
    }
    return out;
}

} // namespace whale::ini

// ==== Csv.cpp (merged into JsonText) ====


namespace whale::csv {
namespace {

bool fail(Error* error, ErrorCode code, usize offset) {
    if (error != nullptr) {
        error->code = code;
        error->offset = offset;
    }
    return false;
}

} // namespace

std::optional<Table> parse(std::string_view text, char delimiter, Error* error) {
    if (error != nullptr) {
        *error = Error{};
    }
    if (delimiter == '"' || delimiter == '\n' || delimiter == '\r') {
        fail(error, ErrorCode::BareQuote, 0);
        return std::nullopt;
    }

    Table table;
    Row row;
    std::string field;
    bool pending = false;      // anything (char/delim/quote) seen for current row
    bool in_quotes = false;
    bool after_quote = false;  // just closed a quoted field
    usize quote_start = 0;

    const auto end_field = [&] {
        row.push_back(std::move(field));
        field.clear();
        after_quote = false;
    };
    const auto end_row = [&] {
        end_field();
        table.push_back(std::move(row));
        row.clear();
        pending = false;
    };

    for (usize i = 0; i < text.size();) {
        const char c = text[i];
        if (in_quotes) {
            if (c == '"') {
                if (i + 1 < text.size() && text[i + 1] == '"') {
                    field.push_back('"');
                    i += 2;
                } else {
                    in_quotes = false;
                    after_quote = true;
                    ++i;
                }
            } else {
                field.push_back(c);
                ++i;
            }
            continue;
        }
        if (after_quote) {
            if (c == delimiter) {
                end_field();
                pending = true;
                ++i;
                continue;
            }
            if (c == '\r' || c == '\n') {
                if (c == '\r' && i + 1 < text.size() && text[i + 1] == '\n') {
                    ++i;
                }
                ++i;
                end_row();
                continue;
            }
            fail(error, ErrorCode::CharAfterQuote, i);
            return std::nullopt;
        }
        if (c == '"' && field.empty()) {
            in_quotes = true;
            quote_start = i;
            pending = true;
            ++i;
            continue;
        }
        if (c == '"') {
            fail(error, ErrorCode::BareQuote, i);
            return std::nullopt;
        }
        if (c == delimiter) {
            end_field();
            pending = true;
            ++i;
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (c == '\r' && i + 1 < text.size() && text[i + 1] == '\n') {
                ++i;
            }
            ++i;
            end_row();
            continue;
        }
        field.push_back(c);
        pending = true;
        ++i;
    }
    if (in_quotes) {
        fail(error, ErrorCode::UnterminatedQuote, quote_start);
        return std::nullopt;
    }
    if (pending || !row.empty() || !field.empty()) {
        end_row();
    }
    return table;
}

std::string serialize(const Table& table, char delimiter) {
    std::string out;
    for (usize r = 0; r < table.size(); ++r) {
        if (r > 0) {
            out.push_back('\n');
        }
        const Row& row = table[r];
        for (usize c = 0; c < row.size(); ++c) {
            if (c > 0) {
                out.push_back(delimiter);
            }
            const std::string& field = row[c];
            bool needs_quotes = field.find(delimiter) != std::string::npos ||
                                field.find('"') != std::string::npos ||
                                field.find('\n') != std::string::npos ||
                                field.find('\r') != std::string::npos;
            if (!needs_quotes) {
                out += field;
            } else {
                out.push_back('"');
                for (const char ch : field) {
                    if (ch == '"') {
                        out.push_back('"');
                    }
                    out.push_back(ch);
                }
                out.push_back('"');
            }
        }
    }
    return out;
}

} // namespace whale::csv

// ==== Xml.cpp (merged into JsonText) ====


namespace whale::xml {
namespace {

bool fail(Error* error, ErrorCode code, usize offset) {
    if (error != nullptr) {
        error->code = code;
        error->offset = offset;
    }
    return false;
}

bool is_name_start(unsigned char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_' || c >= 0x80u;
}

bool is_name_char(unsigned char c) {
    return is_name_start(c) || (c >= '0' && c <= '9') || c == '-' || c == '.' || c == ':';
}

bool is_space(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }

void append_utf8(std::string& out, u32 code_point) {
    if (code_point < 0x80u) {
        out.push_back(static_cast<char>(code_point));
    } else if (code_point < 0x800u) {
        out.push_back(static_cast<char>(0xC0u | (code_point >> 6)));
        out.push_back(static_cast<char>(0x80u | (code_point & 0x3Fu)));
    } else if (code_point < 0x10000u) {
        out.push_back(static_cast<char>(0xE0u | (code_point >> 12)));
        out.push_back(static_cast<char>(0x80u | ((code_point >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (code_point & 0x3Fu)));
    } else {
        out.push_back(static_cast<char>(0xF0u | (code_point >> 18)));
        out.push_back(static_cast<char>(0x80u | ((code_point >> 12) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | ((code_point >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (code_point & 0x3Fu)));
    }
}

struct Parser {
    std::string_view text;
    Error* error = nullptr;
    usize pos = 0;
    u32 depth = 0;

    [[nodiscard]] bool at_end() const { return pos >= text.size(); }

    void skip_ws() {
        while (!at_end() && is_space(text[pos])) {
            ++pos;
        }
    }

    [[nodiscard]] bool starts_with(std::string_view prefix) const {
        return text.substr(pos, prefix.size()) == prefix;
    }

    bool parse_name(std::string& out) {
        if (at_end()) {
            return fail(error, ErrorCode::UnexpectedEnd, pos);
        }
        if (!is_name_start(static_cast<unsigned char>(text[pos]))) {
            return fail(error, ErrorCode::InvalidName, pos);
        }
        const usize start = pos;
        ++pos;
        while (!at_end() && is_name_char(static_cast<unsigned char>(text[pos]))) {
            ++pos;
        }
        out = std::string(text.substr(start, pos - start));
        return true;
    }

    bool parse_entity(std::string& out) {
        // Precondition: text[pos] == '&'.
        const usize start = pos;
        ++pos;
        if (at_end()) {
            return fail(error, ErrorCode::UnexpectedEnd, pos);
        }
        if (text[pos] == '#') {
            ++pos;
            bool hex = false;
            if (!at_end() && (text[pos] == 'x' || text[pos] == 'X')) {
                hex = true;
                ++pos;
            }
            u32 value = 0;
            bool any = false;
            while (!at_end() && text[pos] != ';') {
                const char c = text[pos++];
                u32 digit = 0;
                if (c >= '0' && c <= '9') {
                    digit = static_cast<u32>(c - '0');
                } else if (hex && c >= 'a' && c <= 'f') {
                    digit = static_cast<u32>(c - 'a' + 10);
                } else if (hex && c >= 'A' && c <= 'F') {
                    digit = static_cast<u32>(c - 'A' + 10);
                } else {
                    return fail(error, ErrorCode::InvalidEntity, start);
                }
                any = true;
                value = value * (hex ? 16u : 10u) + digit;
                if (value > 0x10FFFFu) {
                    return fail(error, ErrorCode::InvalidEntity, start);
                }
            }
            if (!any || at_end()) {
                return fail(error, ErrorCode::InvalidEntity, start);
            }
            ++pos; // ';'
            if (value == 0 || (value >= 0xD800u && value <= 0xDFFFu)) {
                return fail(error, ErrorCode::InvalidEntity, start);
            }
            append_utf8(out, value);
            return true;
        }
        const usize word_start = pos;
        while (!at_end() && ((text[pos] >= 'a' && text[pos] <= 'z') || (text[pos] >= 'A' && text[pos] <= 'Z'))) {
            ++pos;
        }
        if (at_end() || text[pos] != ';') {
            return fail(error, ErrorCode::InvalidEntity, start);
        }
        const std::string_view word = text.substr(word_start, pos - word_start);
        ++pos;
        if (word == "amp") {
            out.push_back('&');
        } else if (word == "lt") {
            out.push_back('<');
        } else if (word == "gt") {
            out.push_back('>');
        } else if (word == "quot") {
            out.push_back('"');
        } else if (word == "apos") {
            out.push_back('\'');
        } else {
            return fail(error, ErrorCode::InvalidEntity, start);
        }
        return true;
    }

    bool skip_comment() {
        const usize end = text.find("-->", pos + 4);
        if (end == std::string_view::npos) {
            return fail(error, ErrorCode::UnexpectedEnd, pos);
        }
        pos = end + 3;
        return true;
    }

    bool skip_pi() {
        const usize end = text.find("?>", pos + 2);
        if (end == std::string_view::npos) {
            return fail(error, ErrorCode::UnexpectedEnd, pos);
        }
        pos = end + 2;
        return true;
    }

    bool parse_attribute_value(std::string& out) {
        if (at_end() || (text[pos] != '"' && text[pos] != '\'')) {
            return fail(error, ErrorCode::BadAttribute, pos);
        }
        const char quote = text[pos++];
        while (true) {
            if (at_end()) {
                return fail(error, ErrorCode::UnexpectedEnd, pos);
            }
            const char c = text[pos];
            if (c == quote) {
                ++pos;
                return true;
            }
            if (c == '<') {
                return fail(error, ErrorCode::BadAttribute, pos);
            }
            if (c == '&') {
                if (!parse_entity(out)) {
                    return false;
                }
                continue;
            }
            out.push_back(c);
            ++pos;
        }
    }

    bool put_attribute(Element& element, std::string key, std::string value) {
        for (auto& entry : element.attributes) {
            if (entry.first == key) {
                entry.second = std::move(value);
                return true;
            }
        }
        element.attributes.emplace_back(std::move(key), std::move(value));
        return true;
    }

    bool parse_element(Element& out) {
        // Precondition: text[pos] == '<' and not a close/comment/PI/CDATA.
        const usize tag_offset = pos;
        ++pos;
        std::string name;
        if (!parse_name(name)) {
            return false;
        }
        out.name = name;

        while (true) {
            skip_ws();
            if (at_end()) {
                return fail(error, ErrorCode::UnexpectedEnd, pos);
            }
            if (text[pos] == '/') {
                ++pos;
                if (at_end() || text[pos] != '>') {
                    return fail(error, ErrorCode::UnexpectedChar, pos);
                }
                ++pos;
                return true; // self-closing
            }
            if (text[pos] == '>') {
                ++pos;
                break;
            }
            std::string attr_name;
            if (!parse_name(attr_name)) {
                return false;
            }
            skip_ws();
            if (at_end() || text[pos] != '=') {
                return fail(error, ErrorCode::BadAttribute, pos);
            }
            ++pos;
            skip_ws();
            std::string attr_value;
            if (!parse_attribute_value(attr_value)) {
                return false;
            }
            put_attribute(out, std::move(attr_name), std::move(attr_value));
        }

        if (depth >= kMaxParseDepth) {
            return fail(error, ErrorCode::TooDeep, tag_offset);
        }
        ++depth;
        while (true) {
            if (at_end()) {
                --depth;
                return fail(error, ErrorCode::UnexpectedEnd, pos);
            }
            if (starts_with("</")) {
                const usize close_offset = pos;
                pos += 2;
                std::string closing;
                if (!parse_name(closing)) {
                    --depth;
                    return false;
                }
                skip_ws();
                if (at_end() || text[pos] != '>') {
                    --depth;
                    return fail(error, ErrorCode::UnexpectedChar, pos);
                }
                ++pos;
                if (closing != out.name) {
                    --depth;
                    return fail(error, ErrorCode::MismatchedTag, close_offset);
                }
                --depth;
                return true;
            }
            if (starts_with("<!--")) {
                if (!skip_comment()) {
                    --depth;
                    return false;
                }
                continue;
            }
            if (starts_with("<![CDATA[")) {
                const usize end = text.find("]]>", pos + 9);
                if (end == std::string_view::npos) {
                    --depth;
                    return fail(error, ErrorCode::UnexpectedEnd, pos);
                }
                out.text.append(text.substr(pos + 9, end - (pos + 9)));
                pos = end + 3;
                continue;
            }
            if (starts_with("<?")) {
                if (!skip_pi()) {
                    --depth;
                    return false;
                }
                continue;
            }
            if (text[pos] == '<') {
                Element child;
                if (!parse_element(child)) {
                    --depth;
                    return false;
                }
                out.children.push_back(std::move(child));
                continue;
            }
            // Text run up to the next markup.
            while (!at_end() && text[pos] != '<') {
                if (text[pos] == '&') {
                    if (!parse_entity(out.text)) {
                        --depth;
                        return false;
                    }
                } else {
                    out.text.push_back(text[pos]);
                    ++pos;
                }
            }
        }
    }

    bool skip_misc() {
        while (true) {
            skip_ws();
            if (starts_with("<!--")) {
                if (!skip_comment()) {
                    return false;
                }
                continue;
            }
            if (starts_with("<?")) {
                if (!skip_pi()) {
                    return false;
                }
                continue;
            }
            if (starts_with("<!DOCTYPE") || starts_with("<!doctype")) {
                // Skip to '>' unless an internal subset opens first.
                usize scan = pos;
                while (scan < text.size() && text[scan] != '>' && text[scan] != '[') {
                    ++scan;
                }
                if (scan >= text.size()) {
                    return fail(error, ErrorCode::UnexpectedEnd, pos);
                }
                if (text[scan] == '[') {
                    return fail(error, ErrorCode::UnsupportedMarkup, pos);
                }
                pos = scan + 1;
                continue;
            }
            return true;
        }
    }
};

void write_text_escaped(std::string& out, std::string_view text) {
    for (const char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            default: out.push_back(c);
        }
    }
}

void write_attr_escaped(std::string& out, std::string_view text) {
    for (const char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '"': out += "&quot;"; break;
            case '\n': out += "&#10;"; break;
            case '\r': out += "&#13;"; break;
            case '\t': out += "&#9;"; break;
            default: out.push_back(c);
        }
    }
}

void write_element(std::string& out, const Element& element) {
    out.push_back('<');
    out += element.name;
    for (const auto& attr : element.attributes) {
        out.push_back(' ');
        out += attr.first;
        out += "=\"";
        write_attr_escaped(out, attr.second);
        out.push_back('"');
    }
    if (element.children.empty() && element.text.empty()) {
        out += "/>";
        return;
    }
    out.push_back('>');
    write_text_escaped(out, element.text);
    for (const Element& child : element.children) {
        write_element(out, child);
    }
    out += "</";
    out += element.name;
    out.push_back('>');
}

} // namespace

const std::string* Element::attribute(std::string_view name) const {
    for (const auto& entry : attributes) {
        if (entry.first == name) {
            return &entry.second;
        }
    }
    return nullptr;
}

const Element* Element::find_child(std::string_view name) const {
    for (const Element& child : children) {
        if (child.name == name) {
            return &child;
        }
    }
    return nullptr;
}

std::vector<const Element*> Element::children_named(std::string_view name) const {
    std::vector<const Element*> matches;
    for (const Element& child : children) {
        if (child.name == name) {
            matches.push_back(&child);
        }
    }
    return matches;
}

bool Element::operator==(const Element& other) const {
    return name == other.name && attributes == other.attributes && text == other.text &&
           children == other.children;
}

std::optional<Element> parse_document(std::string_view text, Error* error) {
    if (error != nullptr) {
        *error = Error{};
    }
    Parser parser{text, error};
    if (!parser.skip_misc()) {
        return std::nullopt;
    }
    if (parser.at_end()) {
        fail(error, ErrorCode::UnexpectedEnd, parser.pos);
        return std::nullopt;
    }
    if (text[parser.pos] != '<' || parser.starts_with("</")) {
        fail(error, ErrorCode::UnexpectedChar, parser.pos);
        return std::nullopt;
    }
    Element root;
    if (!parser.parse_element(root)) {
        return std::nullopt;
    }
    if (!parser.skip_misc()) {
        return std::nullopt;
    }
    if (!parser.at_end()) {
        fail(error, ErrorCode::TrailingData, parser.pos);
        return std::nullopt;
    }
    return root;
}

std::string serialize(const Element& root) {
    std::string out;
    write_element(out, root);
    return out;
}

} // namespace whale::xml

// ==== Args.cpp (merged into JsonText) ====


namespace whale::args {
namespace {

const FlagSpec* find_long(std::span<const FlagSpec> spec, std::string_view name) {
    for (const FlagSpec& flag : spec) {
        if (flag.name == name) {
            return &flag;
        }
    }
    return nullptr;
}

const FlagSpec* find_short(std::span<const FlagSpec> spec, char name) {
    for (const FlagSpec& flag : spec) {
        if (flag.short_name != 0 && flag.short_name == name) {
            return &flag;
        }
    }
    return nullptr;
}

} // namespace

Result parse_args(std::span<const std::string> argv, std::span<const FlagSpec> spec) {
    Result result;
    bool positional_only = false;

    for (usize i = 0; i < argv.size(); ++i) {
        const std::string& arg = argv[i];
        if (positional_only) {
            result.positional.push_back(arg);
            continue;
        }
        if (arg == "--") {
            positional_only = true;
            continue;
        }
        if (arg.size() > 2 && arg.starts_with("--")) {
            std::string_view body(arg.data() + 2, arg.size() - 2);
            std::string_view inline_value;
            bool has_inline = false;
            if (const usize eq = body.find('='); eq != std::string_view::npos) {
                inline_value = body.substr(eq + 1);
                body = body.substr(0, eq);
                has_inline = true;
            }
            const FlagSpec* flag = find_long(spec, body);
            if (flag == nullptr) {
                result.error = "unknown flag: --" + std::string(body);
                return result;
            }
            if (!flag->takes_value) {
                if (has_inline) {
                    result.error = "flag takes no value: --" + flag->name;
                    return result;
                }
                result.values[flag->name] = "";
                continue;
            }
            if (has_inline) {
                result.values[flag->name] = std::string(inline_value);
            } else if (i + 1 < argv.size()) {
                result.values[flag->name] = argv[++i];
            } else {
                result.error = "missing value for flag: --" + flag->name;
                return result;
            }
            continue;
        }
        if (arg.size() > 1 && arg.front() == '-') {
            for (usize j = 1; j < arg.size(); ++j) {
                const char short_name = arg[j];
                const FlagSpec* flag = find_short(spec, short_name);
                if (flag == nullptr) {
                    result.error = std::string("unknown flag: -") + short_name;
                    return result;
                }
                if (!flag->takes_value) {
                    result.values[flag->name] = "";
                    continue;
                }
                // Value-taking short: rest of token, or the next argv.
                std::string_view rest(arg.data() + j + 1, arg.size() - j - 1);
                if (!rest.empty() && rest.front() == '=') {
                    rest.remove_prefix(1);
                }
                if (!rest.empty()) {
                    result.values[flag->name] = std::string(rest);
                } else if (i + 1 < argv.size()) {
                    result.values[flag->name] = argv[++i];
                } else {
                    result.error = "missing value for flag: -" + std::string(1, short_name);
                    return result;
                }
                break;
            }
            continue;
        }
        result.positional.push_back(arg);
    }
    return result;
}

} // namespace whale::args

// ==== Exprcalc.cpp (merged into JsonText) ====


namespace whale::exprcalc {
namespace {

constexpr f64 kPi = 3.14159265358979323846;

struct Parser {
    std::string_view text;
    std::span<const Variable> variables;
    std::size_t pos = 0;
    std::string error;
    std::size_t error_offset = 0;

    [[nodiscard]] bool failed() const { return !error.empty(); }

    bool fail(std::string message, std::size_t at) {
        if (error.empty()) {
            error = std::move(message);
            error_offset = at;
        }
        return false;
    }

    void skip_space() {
        while (pos < text.size() && chclass::is_whitespace(text[pos])) {
            ++pos;
        }
    }

    [[nodiscard]] char peek() const { return pos < text.size() ? text[pos] : '\0'; }

    bool consume(char c) {
        skip_space();
        if (peek() == c) {
            ++pos;
            return true;
        }
        return false;
    }

    bool finite_or_fail(f64 value, std::size_t at, const char* what) {
        if (!std::isfinite(value)) {
            return fail(what, at);
        }
        return true;
    }

    // Decimal number: digits with optional fraction and exponent.
    std::optional<f64> parse_number() {
        skip_space();
        const std::size_t start = pos;
        long double value = 0.0L;
        bool any_digit = false;
        while (pos < text.size() && chclass::is_digit(text[pos])) {
            value = value * 10.0L + (text[pos] - '0');
            ++pos;
            any_digit = true;
        }
        if (peek() == '.') {
            ++pos;
            long double scale = 0.1L;
            while (pos < text.size() && chclass::is_digit(text[pos])) {
                value += (text[pos] - '0') * scale;
                scale *= 0.1L;
                ++pos;
                any_digit = true;
            }
        }
        if (!any_digit) {
            fail("expected a number", start);
            return std::nullopt;
        }
        if (peek() == 'e' || peek() == 'E') {
            const std::size_t exponent_at = pos;
            ++pos;
            bool negative = false;
            if (peek() == '+' || peek() == '-') {
                negative = peek() == '-';
                ++pos;
            }
            if (pos >= text.size() || !chclass::is_digit(text[pos])) {
                fail("malformed exponent", exponent_at);
                return std::nullopt;
            }
            int exponent = 0;
            while (pos < text.size() && chclass::is_digit(text[pos])) {
                exponent = exponent * 10 + (text[pos] - '0');
                if (exponent > 10000) {
                    fail("exponent too large", exponent_at);
                    return std::nullopt;
                }
                ++pos;
            }
            const long double factor = std::pow(10.0L, negative ? -exponent : exponent);
            value *= factor;
        }
        const f64 result = static_cast<f64>(value);
        if (!finite_or_fail(result, start, "numeric literal out of range")) {
            return std::nullopt;
        }
        return result;
    }

    std::optional<f64> lookup_variable(std::string_view name, std::size_t at) {
        for (const Variable& var : variables) {
            if (var.name == name) {
                return var.value;
            }
        }
        if (name == "pi") {
            return kPi;
        }
        if (name == "tau") {
            return 2.0 * kPi;
        }
        if (name == "e") {
            return 2.71828182845904523536;
        }
        fail("undefined variable '" + std::string{name} + "'", at);
        return std::nullopt;
    }

    std::optional<f64> apply_function(std::string_view name, std::vector<f64>& args,
                                      std::size_t at) {
        const auto need = [&](std::size_t expected) {
            if (args.size() != expected) {
                fail("function '" + std::string{name} + "' expects " + std::to_string(expected) +
                         " argument(s)",
                     at);
                return false;
            }
            return true;
        };
        f64 result = 0.0;
        if (name == "abs" && need(1)) {
            result = std::abs(args[0]);
        } else if (name == "min" && need(2)) {
            result = std::min(args[0], args[1]);
        } else if (name == "max" && need(2)) {
            result = std::max(args[0], args[1]);
        } else if (name == "clamp" && need(3)) {
            result = std::clamp(args[0], std::min(args[1], args[2]), std::max(args[1], args[2]));
        } else if (name == "sqrt" && need(1)) {
            if (args[0] < 0.0) {
                fail("sqrt of a negative number", at);
                return std::nullopt;
            }
            result = std::sqrt(args[0]);
        } else if (name == "pow" && need(2)) {
            result = std::pow(args[0], args[1]);
        } else if (name == "floor" && need(1)) {
            result = std::floor(args[0]);
        } else if (name == "ceil" && need(1)) {
            result = std::ceil(args[0]);
        } else if (name == "round" && need(1)) {
            result = std::round(args[0]);
        } else if (name == "sin" && need(1)) {
            result = std::sin(args[0]);
        } else if (name == "cos" && need(1)) {
            result = std::cos(args[0]);
        } else if (name == "tan" && need(1)) {
            result = std::tan(args[0]);
        } else if (name == "exp" && need(1)) {
            result = std::exp(args[0]);
        } else if (name == "ln" && need(1)) {
            if (args[0] <= 0.0) {
                fail("ln of a non-positive number", at);
                return std::nullopt;
            }
            result = std::log(args[0]);
        } else if (name == "log10" && need(1)) {
            if (args[0] <= 0.0) {
                fail("log10 of a non-positive number", at);
                return std::nullopt;
            }
            result = std::log10(args[0]);
        } else if (name == "lerp" && need(3)) {
            result = args[0] + (args[1] - args[0]) * args[2];
        } else {
            if (!failed()) {
                fail("unknown function '" + std::string{name} + "'", at);
            }
            return std::nullopt;
        }
        if (!finite_or_fail(result, at, "non-finite function result")) {
            return std::nullopt;
        }
        return result;
    }

    std::optional<f64> parse_primary() {
        skip_space();
        const std::size_t at = pos;
        if (at >= text.size()) {
            fail("unexpected end of expression", at);
            return std::nullopt;
        }
        const char c = peek();
        if (c == '(') {
            ++pos;
            auto inner = parse_expression();
            if (!inner.has_value()) {
                return std::nullopt;
            }
            skip_space();
            if (peek() != ')') {
                fail("expected ')'", pos);
                return std::nullopt;
            }
            ++pos;
            return inner;
        }
        if (chclass::is_digit(c) ||
            (c == '.' && pos + 1 < text.size() && chclass::is_digit(text[pos + 1]))) {
            return parse_number();
        }
        if (chclass::is_alpha(c) || c == '_') {
            const std::size_t name_start = pos;
            ++pos;
            while (pos < text.size() &&
                   (chclass::is_alphanumeric(text[pos]) || text[pos] == '_' || text[pos] == '.')) {
                ++pos;
            }
            const std::string_view name = text.substr(name_start, pos - name_start);
            // Remove trailing dots that belong to the next token's
            // punctuation? Identifiers may contain dots (a.b), so a
            // trailing dot stays part of the name (variables can use it).
            skip_space();
            if (peek() == '(') {
                ++pos;
                std::vector<f64> args;
                skip_space();
                if (peek() != ')') {
                    while (true) {
                        auto arg = parse_expression();
                        if (!arg.has_value()) {
                            return std::nullopt;
                        }
                        args.push_back(*arg);
                        skip_space();
                        if (peek() == ',') {
                            ++pos;
                            continue;
                        }
                        break;
                    }
                }
                skip_space();
                if (peek() != ')') {
                    fail("expected ')' after function arguments", pos);
                    return std::nullopt;
                }
                ++pos;
                return apply_function(name, args, name_start);
            }
            return lookup_variable(name, name_start);
        }
        fail("expected a number, variable, or '('", at);
        return std::nullopt;
    }

    std::optional<f64> parse_unary() {
        skip_space();
        if (peek() == '-') {
            const std::size_t at = pos;
            ++pos;
            auto inner = parse_unary();
            if (!inner.has_value()) {
                return std::nullopt;
            }
            const f64 result = -*inner;
            if (!finite_or_fail(result, at, "non-finite result")) {
                return std::nullopt;
            }
            return result;
        }
        if (peek() == '+') {
            ++pos;
            return parse_unary();
        }
        return parse_power();
    }

    std::optional<f64> parse_power() {
        auto base = parse_primary();
        if (!base.has_value()) {
            return std::nullopt;
        }
        skip_space();
        if (peek() == '^') {
            const std::size_t at = pos;
            ++pos;
            auto exponent = parse_unary(); // right-associative
            if (!exponent.has_value()) {
                return std::nullopt;
            }
            const f64 result = std::pow(*base, *exponent);
            if (!finite_or_fail(result, at, "non-finite power result")) {
                return std::nullopt;
            }
            return result;
        }
        return base;
    }

    std::optional<f64> parse_factor() {
        auto left = parse_unary();
        if (!left.has_value()) {
            return std::nullopt;
        }
        while (true) {
            skip_space();
            const char op = peek();
            if (op != '*' && op != '/' && op != '%') {
                break;
            }
            const std::size_t at = pos;
            ++pos;
            auto right = parse_unary();
            if (!right.has_value()) {
                return std::nullopt;
            }
            f64 result = 0.0;
            if (op == '*') {
                result = *left * *right;
            } else if (op == '/') {
                if (*right == 0.0) {
                    fail("division by zero", at);
                    return std::nullopt;
                }
                result = *left / *right;
            } else {
                if (*right == 0.0) {
                    fail("modulo by zero", at);
                    return std::nullopt;
                }
                result = std::fmod(*left, *right);
            }
            if (!finite_or_fail(result, at, "non-finite result")) {
                return std::nullopt;
            }
            left = result;
        }
        return left;
    }

    std::optional<f64> parse_expression() {
        auto left = parse_factor();
        if (!left.has_value()) {
            return std::nullopt;
        }
        while (true) {
            skip_space();
            const char op = peek();
            if (op != '+' && op != '-') {
                break;
            }
            const std::size_t at = pos;
            ++pos;
            auto right = parse_factor();
            if (!right.has_value()) {
                return std::nullopt;
            }
            const f64 result = op == '+' ? *left + *right : *left - *right;
            if (!finite_or_fail(result, at, "non-finite result")) {
                return std::nullopt;
            }
            left = result;
        }
        return left;
    }
};

} // namespace

EvalResult evaluate(std::string_view text, std::span<const Variable> variables) {
    Parser parser{text, variables, 0, {}, 0};
    auto value = parser.parse_expression();
    EvalResult out;
    if (parser.failed() || !value.has_value()) {
        out.ok = false;
        out.error = parser.error.empty() ? "invalid expression" : parser.error;
        out.error_offset = parser.error_offset;
        return out;
    }
    parser.skip_space();
    if (parser.pos < text.size()) {
        out.ok = false;
        out.error = "unexpected trailing input";
        out.error_offset = parser.pos;
        return out;
    }
    out.ok = true;
    out.value = *value;
    return out;
}

} // namespace whale::exprcalc

