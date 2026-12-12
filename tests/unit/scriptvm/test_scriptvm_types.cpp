// Direct coverage for the pure helpers in Types.h/Types.cpp: the type
// name/tag conversions, the numeric/validity classifiers, and the
// value/string rendering used by diagnostics and the disassembler. These
// reached the suite only indirectly before (through compile_source and
// VM runs), so a rendering or classification regression could hide behind
// a passing end-to-end case.

#include "whale/scriptvm/Types.h"
#include "test_framework.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

using namespace whale;
using namespace whale::scriptvm;

namespace {

std::string two_digit_hex(unsigned value) {
    char buffer[3] = {};
    std::snprintf(buffer, sizeof(buffer), "%02x", value);
    return buffer;
}

} // namespace

TEST_CASE(scriptvm_type_name_and_from_name_round_trip) {
    struct Case {
        Type type;
        const char* name;
    };
    const Case cases[] = {
        {Type::Unit, "unit"},
        {Type::I32, "i32"},
        {Type::F32, "f32"},
        {Type::Bool, "bool"},
        {Type::String, "string"},
    };
    for (const Case& test_case : cases) {
        CHECK(std::string_view(type_name(test_case.type)) == test_case.name);
        Type parsed = Type::Bool; // preset so a stray write on failure is visible below
        CHECK(type_from_name(test_case.name, parsed));
        CHECK(parsed == test_case.type);
    }

    // Unknown tags render as "?" rather than reading out of bounds.
    CHECK(std::string_view(type_name(static_cast<Type>(5))) == "?");
    CHECK(std::string_view(type_name(static_cast<Type>(255))) == "?");

    // Names are exact and case-sensitive; a failed parse leaves `out`
    // untouched so callers can preset a fallback type.
    const char* bad_names[] = {"", "I32", "Int", "int", " i32", "i32 ", "i64", "boolean", "?", "unit\n"};
    for (const char* bad : bad_names) {
        Type out = Type::Bool;
        CHECK(!type_from_name(bad, out));
        CHECK(out == Type::Bool);
    }
}

TEST_CASE(scriptvm_is_valid_type_bounds) {
    for (u32 raw = 0; raw <= static_cast<u32>(Type::String); ++raw) {
        CHECK(is_valid_type(static_cast<u8>(raw)));
    }
    CHECK(!is_valid_type(5));
    CHECK(!is_valid_type(6));
    CHECK(!is_valid_type(127));
    CHECK(!is_valid_type(255));

    // Exactly the five declared tags are valid over the whole byte range.
    u32 valid = 0;
    for (u32 raw = 0; raw < 256; ++raw) {
        if (is_valid_type(static_cast<u8>(raw))) {
            ++valid;
        }
    }
    CHECK(valid == 5);
}

TEST_CASE(scriptvm_is_numeric_classification) {
    CHECK(is_numeric(Type::I32));
    CHECK(is_numeric(Type::F32));
    CHECK(!is_numeric(Type::Unit));
    CHECK(!is_numeric(Type::Bool));
    CHECK(!is_numeric(Type::String));
    // Smuggled-in tags are not numeric either.
    CHECK(!is_numeric(static_cast<Type>(5)));
    CHECK(!is_numeric(static_cast<Type>(255)));
}

TEST_CASE(scriptvm_quote_string_escapes) {
    CHECK(quote_string("") == "\"\"");
    CHECK(quote_string("plain text ~!") == "\"plain text ~!\"");
    CHECK(quote_string("it's") == "\"it's\"");

    // The six short escapes, individually and combined.
    CHECK(quote_string("\\") == "\"\\\\\"");
    CHECK(quote_string("\"") == "\"\\\"\"");
    CHECK(quote_string("\n") == "\"\\n\"");
    CHECK(quote_string("\r") == "\"\\r\"");
    CHECK(quote_string("\t") == "\"\\t\"");
    CHECK(quote_string(std::string("\0", 1)) == "\"\\0\"");
    CHECK(quote_string("a\nb\t\"c\"\\d") == "\"a\\nb\\t\\\"c\\\"\\\\d\"");

    // Every other non-printable byte is \xHH, byte by byte: a UTF-8 é
    // (0xC3 0xA9) quotes its two bytes separately, and a lone 0xFF byte is
    // escaped rather than passed through.
    CHECK(quote_string(std::string("\xC3\xA9", 2)) == "\"\\xc3\\xa9\"");
    CHECK(quote_string(std::string("\xFF", 1)) == "\"\\xff\"");

    // Exhaustive per-byte oracle: printable ASCII (0x20..=0x7E) passes
    // through except quote/backslash, the six escapes above win over the
    // printable/hex rules, and everything else is \xHH lowercase.
    for (u32 raw = 0; raw < 256; ++raw) {
        const std::string single(1, static_cast<char>(raw));
        const std::string quoted = quote_string(single);
        switch (raw) {
        case '\\':
            CHECK(quoted == "\"\\\\\"");
            break;
        case '"':
            CHECK(quoted == "\"\\\"\"");
            break;
        case '\n':
            CHECK(quoted == "\"\\n\"");
            break;
        case '\r':
            CHECK(quoted == "\"\\r\"");
            break;
        case '\t':
            CHECK(quoted == "\"\\t\"");
            break;
        case 0:
            CHECK(quoted == "\"\\0\"");
            break;
        default:
            if (raw >= 0x20 && raw < 0x7F) {
                CHECK(quoted == "\"" + single + "\"");
            } else {
                CHECK(quoted == "\"\\x" + two_digit_hex(raw) + "\"");
            }
            break;
        }
    }
}

TEST_CASE(scriptvm_value_to_string_scalars) {
    CHECK(value_to_string(Value::unit()) == "unit");
    // The tag decides, not the payload bits.
    CHECK(value_to_string(Value{Type::Unit, 42}) == "unit");

    CHECK(value_to_string(Value::i32_value(0)) == "0");
    CHECK(value_to_string(Value::i32_value(7)) == "7");
    CHECK(value_to_string(Value::i32_value(-7)) == "-7");
    CHECK(value_to_string(Value::i32_value(std::numeric_limits<i32>::max())) == "2147483647");
    CHECK(value_to_string(Value::i32_value(std::numeric_limits<i32>::min())) == "-2147483648");

    CHECK(value_to_string(Value::bool_value(true)) == "true");
    CHECK(value_to_string(Value::bool_value(false)) == "false");
    // as_bool() treats any nonzero payload as true, rendering does too.
    CHECK(value_to_string(Value{Type::Bool, 2}) == "true");

    // Finite f32 renders with 9 significant digits ({:.9g} of the f64 widening).
    CHECK(value_to_string(Value::f32_value(0.0f)) == "0");
    CHECK(value_to_string(Value::f32_value(-0.0f)) == "-0");
    CHECK(value_to_string(Value::f32_value(1.0f)) == "1");
    CHECK(value_to_string(Value::f32_value(1.5f)) == "1.5");
    CHECK(value_to_string(Value::f32_value(-2.5f)) == "-2.5");
    CHECK(value_to_string(Value::f32_value(100.0f)) == "100");
    CHECK(value_to_string(Value::f32_value(0.1f)) == "0.100000001");

    CHECK(value_to_string(Value::f32_value(std::numeric_limits<f32>::quiet_NaN())) == "nan");
    CHECK(value_to_string(Value::f32_bits(0x7FC00001u)) == "nan");
    CHECK(value_to_string(Value::f32_value(std::numeric_limits<f32>::infinity())) == "inf");
    CHECK(value_to_string(Value::f32_value(-std::numeric_limits<f32>::infinity())) == "-inf");
}

TEST_CASE(scriptvm_value_to_string_strings_and_invalid) {
    const std::vector<std::string> pool = {"", "main", "a\nb", std::string("x\0y", 3)};
    CHECK(value_to_string(Value::string_value(0), pool) == "\"\"");
    CHECK(value_to_string(Value::string_value(1), pool) == "\"main\"");
    CHECK(value_to_string(Value::string_value(2), pool) == "\"a\\nb\"");
    CHECK(value_to_string(Value::string_value(3), pool) == "\"x\\0y\"");

    // A missing pool, or an index past its end, renders the index instead of
    // reading out of bounds.
    CHECK(value_to_string(Value::string_value(0)) == "<string#0>");
    CHECK(value_to_string(Value::string_value(4), pool) == "<string#4>");
    CHECK(value_to_string(Value::string_value(99), pool) == "<string#99>");

    // Invalid tags fall through to the placeholder instead of formatting the
    // payload as some other type.
    CHECK(value_to_string(Value{static_cast<Type>(5), 7}) == "<invalid>");
    CHECK(value_to_string(Value{static_cast<Type>(255), 0}) == "<invalid>");
}

TEST_CASE(scriptvm_value_bit_patterns) {
    CHECK(Value::unit().type == Type::Unit);
    CHECK(Value::unit().data == 0);

    CHECK(Value::i32_value(-1).data == 0xFFFFFFFFu);
    CHECK(Value::i32_value(-1).as_i32() == -1);
    CHECK(Value::i32_value(0x12345678).as_i32() == 0x12345678);

    CHECK(Value::f32_value(1.5f).type == Type::F32);
    CHECK(Value::f32_value(1.5f).as_f32() == 1.5f);
    // f32_bits preserves the exact pattern, including a NaN payload.
    const Value nan_payload = Value::f32_bits(0x7FC00001u);
    CHECK(nan_payload.data == 0x7FC00001u);
    CHECK(std::isnan(nan_payload.as_f32()));

    CHECK(Value::bool_value(true).data == 1u);
    CHECK(Value::bool_value(false).data == 0u);
    CHECK((!Value{Type::Bool, 0}.as_bool()));
    CHECK((Value{Type::Bool, 0x80000000u}.as_bool()));

    CHECK(Value::string_value(17).as_string_index() == 17u);
    CHECK(sizeof(Value) == 8);
}
