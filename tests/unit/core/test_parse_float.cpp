// whale::parse_float must behave like the floating-point std::from_chars
// overloads (general format) on every target, including macOS below 26
// where those overloads are not declared at all.

#include "test_framework.h"
#include "whale/core/ParseFloat.h"

#include <limits>
#include <string_view>
#include <system_error>

using namespace whale;

namespace {

template<typename T> bool parse_full(std::string_view text, T& value) {
    const auto result = parse_float(text.data(), text.data() + text.size(), value);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
}

} // namespace

TEST_CASE(parse_float_parses_decimal_literals) {
    f64 value = 0.0;
    CHECK(parse_full("0", value) && value == 0.0);
    CHECK(parse_full("-1.5", value) && value == -1.5);
    CHECK(parse_full("3.25e2", value) && value == 325.0);
    CHECK(parse_full("1e-3", value) && value == 0.001);
    CHECK(parse_full(".5", value) && value == 0.5);

    f32 narrowed = 0.0f;
    CHECK(parse_full("2.5", narrowed) && narrowed == 2.5f);
}

TEST_CASE(parse_float_reports_partial_and_malformed_input) {
    f64 value = 0.0;
    const std::string_view partial = "12x";
    const auto partial_result = parse_float(partial.data(), partial.data() + partial.size(), value);
    CHECK(partial_result.ec == std::errc{});
    CHECK(partial_result.ptr == partial.data() + 2);

    const std::string_view garbage = "abc";
    const auto garbage_result = parse_float(garbage.data(), garbage.data() + garbage.size(), value);
    CHECK(garbage_result.ec != std::errc{});
    CHECK(garbage_result.ptr == garbage.data());

    f64 empty_value = 7.0;
    const auto empty_result = parse_float("", "", empty_value);
    CHECK(empty_result.ec != std::errc{});
}

TEST_CASE(parse_float_reports_out_of_range) {
    f64 value = 0.0;
    const std::string_view huge = "1e9999";
    const auto result = parse_float(huge.data(), huge.data() + huge.size(), value);
    CHECK(result.ec == std::errc::result_out_of_range);
    CHECK(result.ptr == huge.data() + huge.size());
    // The saturated value stored on overflow is STL-specific (max, inf, or
    // untouched); the contract callers rely on is ec + ptr, so do not pin it.

    const std::string_view tiny = "1e-9999";
    const auto tiny_result = parse_float(tiny.data(), tiny.data() + tiny.size(), value);
    CHECK(tiny_result.ec == std::errc::result_out_of_range);
}
