#pragma once

#include "whale/core/Config.h"

#include "whale/math/Math.h"
#include <cstddef>
#include <functional>
#include <string>
#include <string_view>
#include <algorithm>
#include <bit>
#include <map>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

namespace whale::core::json {

// JSON text scanning shared by the engine's JSON readers.
//
// The `game` and `automation` modules each carried their own copy of these three
// routines - `append_utf8`, a four-hex-digit escape reader and the JSON string
// scanner - and the copies had drifted: the `automation` one rejects a lone low
// surrogate, the `game` one accepts it and emits it as a code point. Merging them
// here keeps both behaviours selectable at the call site instead of forcing one
// engine's policy on the other, and keeps the two scanners from drifting further.
//
// Both call sites pass their own failure reporter, so each module keeps its own
// error wording and its own "record the first failure" rule. Nothing in this
// header decides what an error message says.

// Appends `code_point` to `out` as UTF-8. A lone surrogate is encoded as a
// three-byte sequence; whether that is legal is the caller's decision (see
// reject_lone_low_surrogate below), because Whale's own JSON policy and the
// module's existing policy differ.
inline void append_utf8(std::string& out, u32 code_point) {
    if (code_point <= 0x7Fu) {
        out.push_back(static_cast<char>(code_point));
    } else if (code_point <= 0x7FFu) {
        out.push_back(static_cast<char>(0xC0u | (code_point >> 6)));
        out.push_back(static_cast<char>(0x80u | (code_point & 0x3Fu)));
    } else if (code_point <= 0xFFFFu) {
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

// Reads exactly four hex digits from `text` at `offset`, advancing `offset` past
// them. Returns false after calling `fail` when fewer than four characters remain
// or a character is not a hex digit; `offset` is left past whatever was consumed
// so a caller's reported byte position matches the byte it failed on.
inline bool scan_hex4(std::string_view text, usize& offset, u32& value,
                      const std::function<void(std::string_view)>& fail) {
    if (offset + 4 > text.size()) {
        fail("truncated unicode escape");
        return false;
    }
    value = 0;
    for (int digit = 0; digit < 4; ++digit) {
        const char character = text[offset++];
        u32 nibble = 0;
        if (character >= '0' && character <= '9') {
            nibble = static_cast<u32>(character - '0');
        } else if (character >= 'a' && character <= 'f') {
            nibble = static_cast<u32>(character - 'a' + 10);
        } else if (character >= 'A' && character <= 'F') {
            nibble = static_cast<u32>(character - 'A' + 10);
        } else {
            fail("invalid unicode escape");
            return false;
        }
        value = (value << 4u) | nibble;
    }
    return true;
}

// Scans the JSON string starting at `offset` (which must name the opening quote)
// into `out`, advancing `offset` past the closing quote. Returns false after
// calling `fail` on any malformed input.
//
// `reject_lone_low_surrogate` decides the one place the two callers' policies
// genuinely differ: a `\uDC00`-`\uDFFF` escape that does not follow a high
// surrogate. When true it is rejected, as JSON requires; when false it is encoded
// as a code point, which is what the `game` reader has always done.
inline bool scan_string(std::string_view text, usize& offset, std::string& out,
                        const std::function<void(std::string_view)>& fail,
                        bool reject_lone_low_surrogate) {
    if (offset >= text.size() || text[offset] != '"') {
        fail("expected a JSON string");
        return false;
    }
    ++offset;
    out.clear();
    while (offset < text.size()) {
        const char character = text[offset++];
        if (character == '"') {
            return true;
        }
        if (static_cast<unsigned char>(character) < 0x20u) {
            fail("control character in JSON string");
            return false;
        }
        if (character != '\\') {
            out.push_back(character);
            continue;
        }
        if (offset >= text.size()) {
            fail("truncated unicode escape");
            return false;
        }
        const char escape = text[offset++];
        switch (escape) {
        case '"':
        case '\\':
        case '/':
            out.push_back(escape);
            break;
        case 'b':
            out.push_back('\b');
            break;
        case 'f':
            out.push_back('\f');
            break;
        case 'n':
            out.push_back('\n');
            break;
        case 'r':
            out.push_back('\r');
            break;
        case 't':
            out.push_back('\t');
            break;
        case 'u': {
            u32 first = 0;
            if (!scan_hex4(text, offset, first, fail)) {
                return false;
            }
            u32 code_point = first;
            if (first >= 0xD800u && first <= 0xDBFFu) {
                if (offset + 2 > text.size() || text[offset] != '\\' || text[offset + 1] != 'u') {
                    fail("missing low surrogate in JSON string");
                    return false;
                }
                offset += 2;
                u32 second = 0;
                if (!scan_hex4(text, offset, second, fail)) {
                    return false;
                }
                if (second < 0xDC00u || second > 0xDFFFu) {
                    fail("invalid low surrogate in JSON string");
                    return false;
                }
                code_point = 0x10000u + ((first - 0xD800u) << 10u) + (second - 0xDC00u);
            } else if (reject_lone_low_surrogate && first >= 0xDC00u && first <= 0xDFFFu) {
                fail("unexpected low surrogate in JSON string");
                return false;
            }
            append_utf8(out, code_point);
            break;
        }
        default:
            fail("invalid JSON escape");
            return false;
        }
    }
    fail("unterminated JSON string");
    return false;
}

} // namespace whale::core::json


// ==== strutil (merged into JsonText.h) ====

// Strutil: everyday string surgery shared across the engine,
// modelled on the classic FString helpers. Whitespace means the
// ASCII set (space, tab, LF, VT, FF, CR). Split variants return
// views into the input (no copies) and optionally cull the empty
// pieces between/around delimiters, like ParseIntoArray.



namespace whale::strutil {

[[nodiscard]] bool is_blank(std::string_view text) noexcept;

// Optional sign, then digits with at most one dot — the classic
// CString check, quirks included: "", "-", "+" and "." all pass.
[[nodiscard]] bool is_numeric_text(std::string_view text) noexcept;
// Every byte below 128 (empty text passes).
[[nodiscard]] bool is_pure_ascii(std::string_view text) noexcept;

// Trims (views into the input).
[[nodiscard]] std::string_view trim_start(std::string_view text) noexcept;
[[nodiscard]] std::string_view trim_end(std::string_view text) noexcept;
[[nodiscard]] std::string_view trim(std::string_view text) noexcept;
[[nodiscard]] std::string_view trim_start_chars(std::string_view text,
                                                std::string_view chars) noexcept;
[[nodiscard]] std::string_view trim_end_chars(std::string_view text,
                                              std::string_view chars) noexcept;
[[nodiscard]] std::string_view trim_chars(std::string_view text, std::string_view chars) noexcept;

// Splits on any character in the delimiter set (ParseIntoArray-style).
[[nodiscard]] std::vector<std::string_view> split_delimiters(std::string_view text,
                                                             std::string_view delimiters,
                                                             bool cull_empty = true);
// Splits on runs of whitespace.
[[nodiscard]] std::vector<std::string_view> split_whitespace(std::string_view text,
                                                             bool cull_empty = true);
// Splits on line breaks (\n, \r\n or lone \r); '\r' is stripped.
[[nodiscard]] std::vector<std::string_view> split_lines(std::string_view text,
                                                        bool cull_empty = true);
// Splits on every occurrence of a substring (empty needle: whole
// text as one piece when culling empties would also yield it).
[[nodiscard]] std::vector<std::string_view> split_by_string(std::string_view text,
                                                            std::string_view needle,
                                                            bool cull_empty = true);

// Non-overlapping left-to-right replacement. Empty `from` returns
// the text unchanged.
[[nodiscard]] std::string replace_all(std::string_view text, std::string_view from,
                                      std::string_view to, bool case_insensitive = false);
[[nodiscard]] std::size_t count_occurrences(std::string_view text, std::string_view needle,
                                            bool case_insensitive = false);

// ASCII case-insensitive searches.
[[nodiscard]] bool contains_ignore_case(std::string_view text, std::string_view needle) noexcept;
[[nodiscard]] bool starts_with_ignore_case(std::string_view text, std::string_view prefix) noexcept;
[[nodiscard]] bool ends_with_ignore_case(std::string_view text, std::string_view suffix) noexcept;

// ASCII case conversion copies.
[[nodiscard]] std::string to_lower_ascii(std::string_view text);
[[nodiscard]] std::string to_upper_ascii(std::string_view text);

} // namespace whale::strutil


// ==== natsort (merged into JsonText.h) ====

// Natsort: human-friendly string ordering. compare_natural_order
// walks both strings together: underscores are skipped, digit runs
// compare by numeric value (saturating at INT64_MAX), ASCII letters
// compare case-insensitively, and everything compares equal only
// when the walks end together (shorter string first as tie-break).
// compare_with_numeric_suffix splits off one trailing digit run
// (up to 19 digits) and compares prefix (case-insensitive) then
// the suffix value, with "no suffix" sorting before any suffix.
// All comparers return -1, 0 or 1.



namespace whale::natsort {

[[nodiscard]] int compare_natural_order(std::string_view a, std::string_view b);
[[nodiscard]] int compare_with_numeric_suffix(std::string_view a, std::string_view b);

[[nodiscard]] inline bool natural_less(std::string_view a, std::string_view b) {
    return compare_natural_order(a, b) < 0;
}
[[nodiscard]] inline bool natural_equal(std::string_view a, std::string_view b) {
    return compare_natural_order(a, b) == 0;
}

// Sorts string-like elements (std::string / std::string_view) in
// natural order.
template <typename T>
void sort_natural(std::vector<T>& values) {
    std::sort(values.begin(), values.end(),
              [](const T& a, const T& b) { return natural_less(a, b); });
}

} // namespace whale::natsort


// ==== asciiset (merged into JsonText.h) ====

// Asciiset: sets of ASCII characters as two 64-bit masks (codes
// 0-63 in the low mask, 64-127 in the high), entirely constexpr.
// Characters at or above 128 are never members. The scan helpers
// mirror the classic parsing idioms: skip a run of members, find the
// first/last member, take prefixes/suffixes, and trim.



namespace whale::asciiset {

struct AsciiSet {
    u64 lo = 0; // codes 0..63
    u64 hi = 0; // codes 64..127

    constexpr AsciiSet() = default;
    constexpr AsciiSet(u64 lo_mask, u64 hi_mask) : lo(lo_mask), hi(hi_mask) {}
    constexpr explicit AsciiSet(char single) { add(single); }

    template <typename C, std::size_t N>
    constexpr AsciiSet(const C (&chars)[N]) {
        for (std::size_t i = 0; i + 1 < N; ++i) {
            add(chars[i]);
        }
    }
    constexpr AsciiSet(std::string_view chars) {
        for (const char c : chars) {
            add(c);
        }
    }

    [[nodiscard]] static constexpr AsciiSet from_bits(u64 lo_mask, u64 hi_mask) {
        return AsciiSet{lo_mask, hi_mask};
    }
    [[nodiscard]] static constexpr AsciiSet digits() {
        return AsciiSet{"0123456789"};
    }
    [[nodiscard]] static constexpr AsciiSet lower_letters() {
        AsciiSet out;
        for (char c = 'a'; c <= 'z'; ++c) {
            out.add(c);
        }
        return out;
    }
    [[nodiscard]] static constexpr AsciiSet upper_letters() {
        AsciiSet out;
        for (char c = 'A'; c <= 'Z'; ++c) {
            out.add(c);
        }
        return out;
    }
    [[nodiscard]] static constexpr AsciiSet letters() {
        return lower_letters() | upper_letters();
    }
    [[nodiscard]] static constexpr AsciiSet alphanumeric() { return letters() | digits(); }
    [[nodiscard]] static constexpr AsciiSet whitespace() {
        return AsciiSet{" \t\n\v\f\r"};
    }

    constexpr void add(int code) noexcept {
        if (code < 0 || code > 127) {
            return;
        }
        if (code < 64) {
            lo |= u64{1} << code;
        } else {
            hi |= u64{1} << (code - 64);
        }
    }

    template <typename C>
    [[nodiscard]] constexpr bool contains(C c) const noexcept {
        return test(static_cast<u32>(c));
    }
    [[nodiscard]] constexpr bool test(u32 code) const noexcept {
        if (code < 64) {
            return (lo >> code) & 1ull;
        }
        if (code < 128) {
            return (hi >> (code - 64)) & 1ull;
        }
        return false;
    }

    [[nodiscard]] constexpr int size() const noexcept {
        return std::popcount(lo) + std::popcount(hi);
    }
    [[nodiscard]] constexpr bool empty() const noexcept { return lo == 0 && hi == 0; }

    [[nodiscard]] constexpr AsciiSet operator+(int code) const noexcept {
        AsciiSet out = *this;
        out.add(code);
        return out;
    }
    [[nodiscard]] constexpr AsciiSet operator|(const AsciiSet& other) const noexcept {
        return AsciiSet{lo | other.lo, hi | other.hi};
    }
    [[nodiscard]] constexpr AsciiSet operator&(const AsciiSet& other) const noexcept {
        return AsciiSet{lo & other.lo, hi & other.hi};
    }
    // Complement within ASCII (including the NUL code, as in the
    // classic implementation).
    [[nodiscard]] constexpr AsciiSet operator~() const noexcept {
        return AsciiSet{~lo, ~hi};
    }
    constexpr AsciiSet& operator|=(const AsciiSet& other) noexcept {
        *this = *this | other;
        return *this;
    }
    constexpr AsciiSet& operator&=(const AsciiSet& other) noexcept {
        *this = *this & other;
        return *this;
    }

    friend constexpr bool operator==(const AsciiSet& a, const AsciiSet& b) noexcept {
        return a.lo == b.lo && a.hi == b.hi;
    }
    friend constexpr bool operator!=(const AsciiSet& a, const AsciiSet& b) noexcept {
        return !(a == b);
    }
};

// ---- C-string algorithms (never return null) ----

// First member character, or the terminating '\0'.
[[nodiscard]] inline const char* find_first_or_end(const char* str, AsciiSet set) noexcept {
    while (!set.test(static_cast<u32>(static_cast<unsigned char>(*str))) && *str != '\0') {
        ++str;
    }
    return str;
}
// Last member character, or the terminating '\0' when there is none.
[[nodiscard]] inline const char* find_last_or_end(const char* str, AsciiSet set) noexcept {
    const char* last = str;
    bool found = false;
    for (const char* p = str; *p != '\0'; ++p) {
        if (set.contains(*p)) {
            last = p;
            found = true;
        }
    }
    return found ? last : str + std::char_traits<char>::length(str);
}
// First character that is NOT a member (or the terminator).
[[nodiscard]] inline const char* skip(const char* str, AsciiSet set) noexcept {
    while (*str != '\0' && set.contains(*str)) {
        ++str;
    }
    return str;
}

[[nodiscard]] inline bool has_any(const char* str, AsciiSet set) noexcept {
    return *find_first_or_end(str, set) != '\0';
}
[[nodiscard]] inline bool has_none(const char* str, AsciiSet set) noexcept {
    return *find_first_or_end(str, set) == '\0';
}
[[nodiscard]] inline bool has_only(const char* str, AsciiSet set) noexcept {
    return *skip(str, set) == '\0';
}

// ---- string_view algorithms ----

[[nodiscard]] inline bool has_any(std::string_view str, AsciiSet set) noexcept {
    for (const char c : str) {
        if (set.contains(c)) {
            return true;
        }
    }
    return false;
}
[[nodiscard]] inline bool has_none(std::string_view str, AsciiSet set) noexcept {
    return !has_any(str, set);
}
[[nodiscard]] inline bool has_only(std::string_view str, AsciiSet set) noexcept {
    for (const char c : str) {
        if (!set.contains(c)) {
            return false;
        }
    }
    return true;
}

namespace detail {

inline std::size_t prefix_run(std::string_view str, AsciiSet set, bool want_members) noexcept {
    std::size_t i = 0;
    while (i < str.size() && set.contains(str[i]) == want_members) {
        ++i;
    }
    return i;
}

inline std::size_t suffix_run(std::string_view str, AsciiSet set, bool want_members) noexcept {
    std::size_t i = str.size();
    while (i > 0 && set.contains(str[i - 1]) == want_members) {
        --i;
    }
    return str.size() - i;
}

} // namespace detail

// Leading run of members / non-members.
[[nodiscard]] inline std::string_view find_prefix_with(std::string_view str,
                                                       AsciiSet set) noexcept {
    return str.substr(0, detail::prefix_run(str, set, true));
}
[[nodiscard]] inline std::string_view find_prefix_without(std::string_view str,
                                                          AsciiSet set) noexcept {
    return str.substr(0, detail::prefix_run(str, set, false));
}
// Trailing run of members / non-members.
[[nodiscard]] inline std::string_view find_suffix_with(std::string_view str,
                                                       AsciiSet set) noexcept {
    const std::size_t run = detail::suffix_run(str, set, true);
    return str.substr(str.size() - run);
}
[[nodiscard]] inline std::string_view find_suffix_without(std::string_view str,
                                                          AsciiSet set) noexcept {
    const std::size_t run = detail::suffix_run(str, set, false);
    return str.substr(str.size() - run);
}
// String with the leading run of members / non-members removed.
[[nodiscard]] inline std::string_view trim_prefix_with(std::string_view str,
                                                       AsciiSet set) noexcept {
    return str.substr(detail::prefix_run(str, set, true));
}
[[nodiscard]] inline std::string_view trim_prefix_without(std::string_view str,
                                                          AsciiSet set) noexcept {
    return str.substr(detail::prefix_run(str, set, false));
}
// String with the trailing run of members / non-members removed.
[[nodiscard]] inline std::string_view trim_suffix_with(std::string_view str,
                                                       AsciiSet set) noexcept {
    return str.substr(0, str.size() - detail::suffix_run(str, set, true));
}
[[nodiscard]] inline std::string_view trim_suffix_without(std::string_view str,
                                                          AsciiSet set) noexcept {
    return str.substr(0, str.size() - detail::suffix_run(str, set, false));
}

} // namespace whale::asciiset


// ==== utfconv (merged into JsonText.h) ====

// Utfconv: UTF-8 <-> UTF-16 conversion with validation policies.
//
// Strict mode rejects overlong forms, UTF-8-encoded surrogates,
// code points above U+10FFFF, truncated sequences, and unpaired
// UTF-16 surrogates. Replacement mode substitutes U+FFFD per the
// "maximal subpart" policy: an invalid leading byte costs one
// replacement, a truncated-but-valid-prefix sequence at end of
// input costs one, and a sequence broken by a bad continuation byte
// costs one for the consumed prefix before resynchronizing.
//
// BOMs are ordinary code points here (U+FEFF is preserved), and
// embedded NULs are valid code points in string_view inputs.



namespace whale::utfconv {

inline constexpr u32 kReplacement = 0xFFFDu;

// Encodes one code point; returns bytes written (0 for invalid
// code points: surrogates and values above U+10FFFF).
inline constexpr std::size_t encode_utf8(u32 codepoint, char out[4]) noexcept {
    if (codepoint > 0x10FFFFu || (codepoint >= 0xD800u && codepoint <= 0xDFFFu)) {
        return 0;
    }
    if (codepoint < 0x80u) {
        out[0] = static_cast<char>(codepoint);
        return 1;
    }
    if (codepoint < 0x800u) {
        out[0] = static_cast<char>(0xC0u | (codepoint >> 6u));
        out[1] = static_cast<char>(0x80u | (codepoint & 0x3Fu));
        return 2;
    }
    if (codepoint < 0x10000u) {
        out[0] = static_cast<char>(0xE0u | (codepoint >> 12u));
        out[1] = static_cast<char>(0x80u | ((codepoint >> 6u) & 0x3Fu));
        out[2] = static_cast<char>(0x80u | (codepoint & 0x3Fu));
        return 3;
    }
    out[0] = static_cast<char>(0xF0u | (codepoint >> 18u));
    out[1] = static_cast<char>(0x80u | ((codepoint >> 12u) & 0x3Fu));
    out[2] = static_cast<char>(0x80u | ((codepoint >> 6u) & 0x3Fu));
    out[3] = static_cast<char>(0x80u | (codepoint & 0x3Fu));
    return 4;
}

// Encodes one code point as UTF-16 units (1 for BMP, 2 for astral,
// 0 when invalid).
inline constexpr std::size_t encode_utf16(u32 codepoint, u16 out[2]) noexcept {
    if (codepoint > 0x10FFFFu || (codepoint >= 0xD800u && codepoint <= 0xDFFFu)) {
        return 0;
    }
    if (codepoint < 0x10000u) {
        out[0] = static_cast<u16>(codepoint);
        return 1;
    }
    const u32 adjusted = codepoint - 0x10000u;
    out[0] = static_cast<u16>(0xD800u + (adjusted >> 10u));
    out[1] = static_cast<u16>(0xDC00u + (adjusted & 0x3FFu));
    return 2;
}

[[nodiscard]] bool is_valid_utf8(std::string_view text) noexcept;
[[nodiscard]] bool is_valid_utf16(std::u16string_view text) noexcept;

// Strict conversions (nullopt on any invalid input).
[[nodiscard]] std::optional<std::u16string> utf8_to_utf16(std::string_view text);
[[nodiscard]] std::optional<std::string> utf16_to_utf8(std::u16string_view text);

// Replacement conversions (never fail; see the policy above).
[[nodiscard]] std::u16string utf8_to_utf16_replace(std::string_view text);
[[nodiscard]] std::string utf16_to_utf8_replace(std::u16string_view text);

// Code point counts (nullopt when the input is invalid).
[[nodiscard]] std::optional<std::size_t> count_utf8_codepoints(std::string_view text) noexcept;
[[nodiscard]] std::optional<std::size_t> count_utf16_codepoints(std::u16string_view text) noexcept;

} // namespace whale::utfconv


// ==== codepage (merged into JsonText.h) ====

// Codepage: deterministic single-byte legacy encodings. Latin-1
// maps bytes to identical code points. Windows-1252 follows the
// usual table: ASCII and the A0-FF range coincide with Latin-1,
// the 80-9F band holds punctuation, and five bytes (81, 8D, 8F, 90,
// 9D) are undefined.
//
// Strict conversions return nullopt on undefined bytes (from) or
// unmappable code points (to). Replacement conversions substitute
// U+FFFD when decoding and '?' when encoding. Invalid UTF-8 input
// to the encoding direction is handled with utfconv's replacement
// policy first, then mapped per code point.



namespace whale::codepage {

// Latin-1 bytes -> UTF-8 (total: every byte maps).
[[nodiscard]] std::string latin1_to_utf8(std::string_view bytes);
// UTF-8 -> Latin-1 bytes (nullopt when a code point exceeds U+00FF
// or the UTF-8 is invalid).
[[nodiscard]] std::optional<std::string> utf8_to_latin1(std::string_view text);
// Replacement variant: unmappable code points become '?'.
[[nodiscard]] std::string utf8_to_latin1_replace(std::string_view text);

// Windows-1252 bytes -> UTF-8 (nullopt on undefined bytes).
[[nodiscard]] std::optional<std::string> cp1252_to_utf8(std::string_view bytes);
[[nodiscard]] std::string cp1252_to_utf8_replace(std::string_view bytes);
// UTF-8 -> Windows-1252 bytes (nullopt when unmappable/invalid).
[[nodiscard]] std::optional<std::string> utf8_to_cp1252(std::string_view text);
[[nodiscard]] std::string utf8_to_cp1252_replace(std::string_view text);

} // namespace whale::codepage


// ==== cltoken (merged into JsonText.h) ====

// Cltoken: splitting a raw command-line string into tokens, in the
// spirit of the engine's FParse::Token. Rules:
//
//  - Leading delimiters are skipped. With no custom delimiter the
//    delimiters are whitespace; with one, only that exact character
//    delimits (whitespace becomes ordinary content).
//  - A token starting with '"' is quoted: it ends at the closing
//    quote, the quotes are stripped, and with use_escape a
//    backslash quotes the next character literally. An unterminated
//    quoted token is an error (nullopt) — stricter than the engine,
//    which silently returns the partial text.
//  - Any other token runs to the next delimiter outside embedded
//    quotes; embedded quoted sections stay in the token verbatim
//    (quotes kept), with backslash escapes preserved inside them.
//
// next_token() returns nullopt both at end of input and on an
// unterminated quote; tokenize_all() distinguishes nothing either
// (nullopt = malformed), prefer it when the whole stream matters.



namespace whale::cltoken {

// Hex digit value 0-15, or -1 when not a hex digit.
[[nodiscard]] inline constexpr i32 hex_digit_value(char c) noexcept {
    const i32 v =
        (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? c - 'a' + 10
        : (c >= 'A' && c <= 'F') ? c - 'A' + 10
                                 : -1;
    return v;
}

// Reads one token, advancing rest past it (and past any following
// delimiters-at-entry on the next call). Nullopt at end of input or
// on an unterminated quoted token.
[[nodiscard]] std::optional<std::string> next_token(std::string_view& rest,
                                                    bool use_escape = true,
                                                    char delimiter = '\0');

// Reads the next alphanumeric/underscore token, skipping leading
// whitespace. Nullopt when the next non-whitespace character is not
// alphanumeric (rest is still advanced past the whitespace).
[[nodiscard]] std::optional<std::string> alnum_token(std::string_view& rest);

// Tokenizes the whole stream; nullopt on an unterminated quote.
[[nodiscard]] std::optional<std::vector<std::string>> tokenize_all(
    std::string_view text, bool use_escape = true, char delimiter = '\0');

} // namespace whale::cltoken


// ==== cmdline (merged into JsonText.h) ====

// Cmdline: parsing a raw command-line string the engine way.
// Tokenization follows cltoken with escapes off. A token starting
// with '-' and longer than one character is a switch: it lands in
// both lists (switches and tokens) with the dash stripped, exactly
// like the engine's FCommandLine::Parse. A lone "-" stays a
// positional token.
//
// Parameter lookup over the parsed result:
//  -name=value   -> value after the first '='
//  -name value   -> the following token, when it is not a switch
//  -name         -> "1"
// Values keep any embedded quotes from the raw token.



namespace whale::cmdline {

struct Parsed {
    std::vector<std::string> tokens;
    std::vector<std::string> switches;

    [[nodiscard]] bool has_param(std::string_view name) const;
    [[nodiscard]] std::optional<std::string> get_param(std::string_view name) const;
    [[nodiscard]] std::size_t count_param(std::string_view name) const;
};

// Nullopt when the command line has an unterminated quote.
[[nodiscard]] std::optional<Parsed> parse(std::string_view command_line);

// Builds a command-line string from argv (argv[0] is skipped).
// Arguments containing spaces are quoted: only the part after '='
// when the argument looks like key=value, otherwise the whole
// argument. Arguments already containing a quote are left as-is.
[[nodiscard]] std::string build_from_argv(std::span<const std::string> argv,
                                          std::string_view prefix = {},
                                          std::string_view suffix = {});

} // namespace whale::cmdline


// ==== grammarcli (merged into JsonText.h) ====

// Grammarcli: the engine's grammar-based command-line format.
// A line is a sequence of items, separated by whitespace:
//
//   -Name=Value   /Name="quoted value"   --Flag   barevalue
//
// Keys are identifiers ([_A-Za-z][_A-Za-z0-9.]*) with an optional
// '/', '-' or '--' prefix (stripped in the result). An item without
// '=' gets an empty value; an item whose text does not start with
// an identifier is a bare value with an empty key. A quoted section
// at item position wraps nested items (the "quoted command" form)
// and is flattened into the same list. Quoted values keep no
// escapes — the next '"' ends them. Errors: unbalanced quotes, or
// a quoted command when allow_quoted_commands is false.



namespace whale::grammarcli {

enum class ParseError { None, UnbalancedQuote, DisallowedQuotedCommand };

struct Item {
    std::string key;
    std::string value;

    friend bool operator==(const Item& a, const Item& b) {
        return a.key == b.key && a.value == b.value;
    }
    friend bool operator!=(const Item& a, const Item& b) { return !(a == b); }
};

struct Result {
    std::vector<Item> items;
    ParseError error = ParseError::None;
    std::size_t error_offset = 0;

    [[nodiscard]] bool ok() const { return error == ParseError::None; }
};

[[nodiscard]] Result parse_grammar_cli(std::string_view text, bool allow_quoted_commands = true);

} // namespace whale::grammarcli


// ==== textfilter (merged into JsonText.h) ====

// Textfilter: the basic search-filter expression language used by
// search boxes. A filter is a boolean expression over text terms:
//
//   term term        implicit AND          "quoted phrase"
//   a AND b          a && b   a & b        a OR b   a || b   a | b
//   NOT a            !a                    (a OR b) parenthesised
//
// Term prefixes (before any quotes): '+' switches to exact-match,
// a leading "..." switches to ends-with, a trailing "..." switches
// to starts-with, and a leading '-' inverts the term. Matching is
// ASCII case-insensitive substring by default. An empty filter
// matches everything. Parse failures (unbalanced quotes/parens,
// dangling operators) are reported through the error out-parameter
// and yield no filter. Operator words AND/OR/NOT are uppercase-
// sensitive and must be followed by whitespace, '(' or the end.



namespace whale::textfilter {

enum class CompareMode { Partial, Exact, StartsWith, EndsWith };

struct Node {
    enum class Kind { Term, And, Or, Not };

    Kind kind = Kind::Term;
    std::string text;
    CompareMode mode = CompareMode::Partial;
    bool inverted = false;
    std::vector<Node> children;
};

class Filter {
public:
    Filter() = default;
    explicit Filter(Node root) : root_(std::move(root)) {}

    // Parses filter text; nullopt on malformed input (error filled
    // when non-null).
    [[nodiscard]] static std::optional<Filter> parse(std::string_view text,
                                                     std::string* error = nullptr);
    [[nodiscard]] bool matches(std::string_view haystack) const;
    [[nodiscard]] bool is_empty() const { return is_empty_; }
    [[nodiscard]] const Node* root() const { return is_empty_ ? nullptr : &root_; }

private:
    Node root_;
    bool is_empty_ = true;
};

// Convenience: parses and matches in one call (false on parse error).
[[nodiscard]] bool matches_filter(std::string_view filter_text, std::string_view haystack);

} // namespace whale::textfilter


// ==== wildcard (merged into JsonText.h) ====

// Wildcard: fnmatch-style pattern matching for paths, names, and filters.
//
// Syntax:
//   *        any run of characters (including empty)
//   ?        any single character
//   [abc]    one character from the set; [a-z] ranges; [!abc] negates
//   \x       literal x (escapes the next character anywhere)
//
// A ']' immediately after '[' or '[!' is a literal member, '-' between
// two characters is a range (literal at the ends), and an unterminated
// '[' matches a literal '['. Matching is memoized, so pathological
// patterns like "*a*a*b" stay fast on long strings.



namespace whale::wildcard {

[[nodiscard]] bool wildcard_match(std::string_view pattern, std::string_view text);

} // namespace whale::wildcard


// ==== pathname (merged into JsonText.h) ====

// Pathname: string path surgery in the spirit of the engine Paths
// helpers (GetExtension / GetBaseFilename / ChangeExtension /
// NormalizeFilename), as pure functions over string_views.
//
// Both '/' and '\\' count as separators everywhere. Rules worth knowing:
//  - A dot that starts the filename (dotfiles like ".gitignore") does
//    not start an extension.
//  - extension() is last-dot only (no compound ".tar.gz" handling).
//  - normalize() is lexical only: it never touches the filesystem,
//    collapses duplicate separators and "." segments, resolves ".."
//    against the previous segment, and keeps leading ".." on relative
//    paths. Results use '/' separators and drop trailing slashes
//    (except the root itself).



namespace whale::pathname {

[[nodiscard]] bool is_separator(char c);
[[nodiscard]] bool is_absolute(std::string_view path);
[[nodiscard]] bool is_relative(std::string_view path);

// Part after the last separator (whole string when there is none).
[[nodiscard]] std::string file_name(std::string_view path);
// file_name without its extension (dotfiles keep their name).
[[nodiscard]] std::string file_stem(std::string_view path);
// Part before the last separator ("" when none, "/" for "/file").
[[nodiscard]] std::string parent_path(std::string_view path);

// Extension without dot (or with, when include_dot), "" when none.
[[nodiscard]] std::string extension(std::string_view path, bool include_dot = false);
// Path with extension replaced/appended (leading dot on `ext` optional).
[[nodiscard]] std::string with_extension(std::string_view path, std::string_view ext);

// Lexical normalization as described above.
[[nodiscard]] std::string normalize(std::string_view path);
// join(a, b): absolute b wins; otherwise a + '/' + b, normalized.
[[nodiscard]] std::string join(std::string_view a, std::string_view b);

} // namespace whale::pathname


// ==== strbuild (merged into JsonText.h) ====

// Strbuild: build strings without a pile of temporaries. The
// builder owns one std::string whose capacity survives clear(), so
// a long-lived builder reuses its allocation across calls.
//
// append_format() is a deliberately small printf subset:
// conversions %%, %c, %s, %d, %i, %u, %x, %X, %f (and %e/%g via the
// same code path as %f with the given precision), with optional '-'
// left-align, '0' zero-pad (numbers), field width, and precision
// for floating conversions. Unsupported specifiers are emitted
// literally and do not consume an argument.



namespace whale::strbuild {

// One type-erased format argument (built by the variadic wrapper).
struct FormatArg {
    enum class Kind { Signed, Unsigned, Real, Text, Character };

    Kind kind = Kind::Signed;
    i64 signed_value = 0;
    u64 unsigned_value = 0;
    f64 real_value = 0.0;
    std::string_view text_value{};
    char char_value = '\0';

    FormatArg(int value) : kind(Kind::Signed), signed_value(value) {}
    FormatArg(long value) : kind(Kind::Signed), signed_value(value) {}
    FormatArg(long long value) : kind(Kind::Signed), signed_value(value) {}
    FormatArg(unsigned int value) : kind(Kind::Unsigned), unsigned_value(value) {}
    FormatArg(unsigned long value) : kind(Kind::Unsigned), unsigned_value(value) {}
    FormatArg(unsigned long long value) : kind(Kind::Unsigned), unsigned_value(value) {}
    FormatArg(double value) : kind(Kind::Real), real_value(value) {}
    FormatArg(float value) : kind(Kind::Real), real_value(static_cast<f64>(value)) {}
    FormatArg(char value) : kind(Kind::Character), char_value(value) {}
    FormatArg(const char* value) : kind(Kind::Text), text_value(value == nullptr ? "" : value) {}
    FormatArg(std::string_view value) : kind(Kind::Text), text_value(value) {}
    FormatArg(const std::string& value) : kind(Kind::Text), text_value(value) {}
};

class StringBuilder {
public:
    StringBuilder() = default;
    explicit StringBuilder(std::size_t capacity_hint) { buffer_.reserve(capacity_hint); }

    StringBuilder& append(std::string_view text);
    StringBuilder& append(char c) {
        buffer_.push_back(c);
        return *this;
    }
    StringBuilder& append(const char* text) {
        return append(text == nullptr ? std::string_view{} : std::string_view{text});
    }
    StringBuilder& append_repeat(char c, std::size_t count);
    StringBuilder& append_line(std::string_view text) {
        append(text);
        buffer_.push_back('\n');
        return *this;
    }

    StringBuilder& append_int(i64 value);
    StringBuilder& append_uint(u64 value);
    // Hex without prefix; zero-padded to at least min_width digits.
    StringBuilder& append_hex(u64 value, bool upper_case = false, int min_width = 0);
    // General-format double (snprintf %.*g semantics).
    StringBuilder& append_double(f64 value, int precision = 15);

    // The printf subset described in the header.
    StringBuilder& append_format(std::string_view fmt, std::span<const FormatArg> args);
    template <typename... Args>
    StringBuilder& append_format(std::string_view fmt, Args... args) {
        if constexpr (sizeof...(Args) == 0) {
            return append_format(fmt, std::span<const FormatArg>{});
        } else {
            const FormatArg packed[] = {FormatArg(args)...};
            return append_format(fmt, std::span<const FormatArg>{packed, sizeof...(Args)});
        }
    }

    void clear() { buffer_.clear(); }
    void reserve(std::size_t capacity) { buffer_.reserve(capacity); }

    [[nodiscard]] std::string_view view() const noexcept { return buffer_; }
    [[nodiscard]] const std::string& str() const noexcept { return buffer_; }
    [[nodiscard]] std::size_t size() const noexcept { return buffer_.size(); }
    [[nodiscard]] std::size_t length() const noexcept { return buffer_.size(); }
    [[nodiscard]] std::size_t capacity() const noexcept { return buffer_.capacity(); }
    [[nodiscard]] bool empty() const noexcept { return buffer_.empty(); }

private:
    std::string buffer_;
};

// Joins parts with sep between them (never leading/trailing).
[[nodiscard]] std::string join(std::string_view separator,
                               std::span<const std::string_view> parts);
[[nodiscard]] inline std::string join(std::string_view separator,
                                      std::span<const std::string> parts) {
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


// ==== ini (merged into JsonText.h) ====

// Ini: configuration documents in the INI format, parsed strictly and
// written back in canonical form.
//
// Grammar per line (after trimming surrounding whitespace):
//   ; comment          (# comments work too, full-line only)
//   key = value        (split at the first '='; both sides trimmed;
//                       whitespace + ';' starts an inline comment)
//   [section]          (named sections; keys before any header live in
//                       the default section named "")
//
// Duplicate keys keep the last value at the first key's position;
// repeated section headers merge. Malformed lines (a header without ']',
// an empty section name, a non-comment line without '=', an empty key)
// fail with the 1-based line number. Serialization writes the default
// section first, then sections in order, "key=value" per line.



namespace whale::ini {

struct Section {
    std::string name;
    std::vector<std::pair<std::string, std::string>> entries;

    [[nodiscard]] const std::string* find(std::string_view key) const;
};

struct Document {
    std::vector<Section> sections;

    [[nodiscard]] const Section* find_section(std::string_view name) const;
    [[nodiscard]] std::optional<std::string> get(std::string_view section,
                                                 std::string_view key) const;
    // Inserts section/entry or replaces the existing value in place.
    void set(std::string_view section, std::string key, std::string value);
};

enum class ErrorCode : u8 {
    None = 0,
    BadSectionHeader,
    EmptySectionName,
    MissingEquals,
    EmptyKey,
};

struct Error {
    ErrorCode code = ErrorCode::None;
    u32 line = 0; // 1-based

    [[nodiscard]] bool ok() const { return code == ErrorCode::None; }
};

[[nodiscard]] std::optional<Document> parse(std::string_view text, Error* error = nullptr);
[[nodiscard]] std::string serialize(const Document& document);

} // namespace whale::ini


// ==== csv (merged into JsonText.h) ====

// Csv: comma-separated documents, RFC 4180 flavour with strict errors.
//
// Grammar: rows separated by CRLF or LF (a lone CR also breaks a row),
// fields separated by `delimiter`, fields may be quoted with `quote`
// (embedded quote escapes as double quote; commas and newlines inside
// quotes are literal). Unlike lenient parsers this one rejects: a quote
// in the middle of an unquoted field, junk after a closing quote, and an
// unterminated quoted field — each with its byte offset. A trailing
// newline does not invent an extra row; ragged rows keep their length.
//
// Serialization quotes fields containing the delimiter, quote, CR, or LF
// and joins rows with LF.



namespace whale::csv {

using Row = std::vector<std::string>;
using Table = std::vector<Row>;

enum class ErrorCode : u8 {
    None = 0,
    UnterminatedQuote,
    CharAfterQuote,
    BareQuote,
};

struct Error {
    ErrorCode code = ErrorCode::None;
    usize offset = 0;

    [[nodiscard]] bool ok() const { return code == ErrorCode::None; }
};

[[nodiscard]] std::optional<Table> parse(std::string_view text, char delimiter = ',',
                                         Error* error = nullptr);
[[nodiscard]] std::string serialize(const Table& table, char delimiter = ',');

} // namespace whale::csv


// ==== xml (merged into JsonText.h) ====

// Xml: a deliberately small XML document model — elements, attributes,
// and text, with nothing else claiming to be a DOM.
//
// Supported: the XML declaration and processing instructions (skipped),
// comments (skipped), CDATA sections (kept as text), single- or
// double-quoted attributes, self-closing tags, the five predefined
// entities plus numeric character references, and duplicate attributes
// resolving last-wins. Text is accumulated onto the element in document
// order, but interleaving with children is *not* preserved through a
// serialize round trip (text reserializes before children) — this model
// targets config/data documents, not mixed-content prose. DOCTYPE
// declarations without an internal subset are skipped; an internal
// subset is UnsupportedMarkup. Element nesting caps at 256.
//
// Element equality is structural (name, attributes in order, text,
// children in order).



namespace whale::xml {

struct Element {
    std::string name;
    std::vector<std::pair<std::string, std::string>> attributes;
    std::string text;
    std::vector<Element> children;

    [[nodiscard]] const std::string* attribute(std::string_view name) const;
    [[nodiscard]] const Element* find_child(std::string_view name) const;
    [[nodiscard]] std::vector<const Element*> children_named(std::string_view name) const;

    bool operator==(const Element& other) const;
    bool operator!=(const Element& other) const { return !(*this == other); }
};

enum class ErrorCode : u8 {
    None = 0,
    UnexpectedEnd,
    UnexpectedChar,
    InvalidName,
    MismatchedTag,
    InvalidEntity,
    BadAttribute,
    TrailingData,
    UnsupportedMarkup,
    TooDeep,
};

struct Error {
    ErrorCode code = ErrorCode::None;
    usize offset = 0;

    [[nodiscard]] bool ok() const { return code == ErrorCode::None; }
};

inline constexpr u32 kMaxParseDepth = 256;

[[nodiscard]] std::optional<Element> parse_document(std::string_view text, Error* error = nullptr);
[[nodiscard]] std::string serialize(const Element& root);

} // namespace whale::xml


// ==== args (merged into JsonText.h) ====

// Args: command-line parsing against a small flag spec.
//
//   --name value | --name=value   long flags (bool flags take no value)
//   -abc                          combined short bool flags
//   -k value | -kvalue | -k=value short flags with values
//   --                            everything after is positional
//   -                             a positional ("stdin" convention)
//
// Unknown flags and missing values fail the whole parse with an error
// string; repeated value flags keep the last value. Result lookups are
// by long name; bool flags read true when present with any value.



namespace whale::args {

struct FlagSpec {
    std::string name;    // long name without dashes
    char short_name = 0; // '\0' for none
    bool takes_value = false;
};

struct Result {
    std::map<std::string, std::string, std::less<>> values; // long name -> value ("" for bools)
    std::vector<std::string> positional;
    std::string error; // empty when ok()

    [[nodiscard]] bool ok() const { return error.empty(); }
    [[nodiscard]] bool has(std::string_view name) const { return values.contains(std::string(name)); }
    [[nodiscard]] std::string value(std::string_view name) const {
        const auto it = values.find(std::string(name));
        return it == values.end() ? std::string{} : it->second;
    }
    [[nodiscard]] std::optional<std::string> value_opt(std::string_view name) const {
        const auto it = values.find(std::string(name));
        if (it == values.end()) {
            return std::nullopt;
        }
        return it->second;
    }
};

// Parses argv words (without the program name) against the spec.
[[nodiscard]] Result parse_args(std::span<const std::string> argv,
                                std::span<const FlagSpec> spec);

} // namespace whale::args


// ==== exprcalc (merged into JsonText.h) ====

// Exprcalc: evaluating arithmetic expression strings — the kind
// typed into numeric fields, debug consoles and data tables:
//
//   1 + 2 * (3 - x)          clamp(speed * 1.5, 0, 100)
//   pow(2, 10) + sqrt(angle) pi * radius * radius
//
// Grammar (precedence low to high): additive (+ -), multiplicative
// (* / %), power (^, right-associative), unary minus, primary.
// Primaries are numbers (decimal, optional fraction/exponent),
// variables resolved against the caller's table (constants pi, e
// and tau are predefined and shadowed by variables), parenthesised
// expressions, and calls to abs/min/max/clamp/sqrt/pow/floor/ceil/
// sin/cos/tan/exp/ln/log10/lerp. Division or modulo by zero and
// domain errors (sqrt of a negative, ln of a non-positive, ...)
// are reported as errors with the byte offset of the failure.



namespace whale::exprcalc {

struct Variable {
    std::string_view name;
    f64 value = 0.0;
};

struct EvalResult {
    bool ok = false;
    f64 value = 0.0;
    std::size_t error_offset = 0;
    std::string error;

    [[nodiscard]] constexpr explicit operator bool() const noexcept { return ok; }
};

[[nodiscard]] EvalResult evaluate(std::string_view text,
                                  std::span<const Variable> variables = {});

} // namespace whale::exprcalc

