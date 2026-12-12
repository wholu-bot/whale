#pragma once

// Float parsing with std::from_chars semantics, minus the macOS hole.
//
// The floating-point overloads of std::from_chars are only declared from
// macOS 26 in current SDKs, while the engine targets macOS 14+: on Apple
// targets below 26 the calls are hard errors. parse_float() is a drop-in
// replacement for the floating-point from_chars overloads (general format):
// it forwards to std::from_chars everywhere that exists, and falls back to
// strtod on Apple targets below 26. Callers have already validated the
// token shape (JSON numbers, lexer literals, asset fields), so strtod's
// wider grammar (hex floats, inf/nan) never comes into play; ERANGE maps
// to result_out_of_range exactly like from_chars.

#include "whale/core/Config.h"

#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <system_error>
#include <type_traits>

namespace whale {

struct FloatParseResult {
    std::errc ec = std::errc{};
    const char* ptr = nullptr;
};

#if defined(__APPLE__) && defined(__MAC_OS_X_VERSION_MIN_REQUIRED) && __MAC_OS_X_VERSION_MIN_REQUIRED < 260000
inline constexpr bool kFloatFromCharsUnavailable = true;
#else
inline constexpr bool kFloatFromCharsUnavailable = false;
#endif

template<typename T>
[[nodiscard]] FloatParseResult parse_float(const char* first, const char* last, T& value) {
    static_assert(std::is_same_v<T, f32> || std::is_same_v<T, f64>, "parse_float only supports f32/f64");
    if (first == nullptr || last == nullptr || last < first) {
        return {std::errc::invalid_argument, first};
    }
    if constexpr (kFloatFromCharsUnavailable) {
        const std::string buffer(first, last);
        errno = 0;
        char* end = nullptr;
        const double parsed = std::strtod(buffer.c_str(), &end);
        const char* consumed_end = first + (end - buffer.data());
        if (consumed_end == first) {
            return {std::errc::invalid_argument, first};
        }
        if (errno == ERANGE) {
            if (parsed == HUGE_VAL) {
                value = std::numeric_limits<T>::max();
            } else if (parsed == -HUGE_VAL) {
                value = std::numeric_limits<T>::lowest();
            } else {
                value = static_cast<T>(parsed);
            }
            return {std::errc::result_out_of_range, consumed_end};
        }
        value = static_cast<T>(parsed);
        return {std::errc{}, consumed_end};
    } else {
        const auto result = std::from_chars(first, last, value);
        return {result.ec, result.ptr};
    }
}

} // namespace whale
