// FFI smoke test for the Rust automation JSON bridge
// (WHALE_AUTOMATION_RUST_BRIDGE).
//
// Exercises the public C++ Json API only: with the bridge on, parse decodes
// in Rust and pulls the DOM back, dump ingests and encodes in Rust, and the
// strict-integer switch lives in the Rust staticlib. The same checks pass
// against the reference implementations when the bridge is off.

#include "whale/automation/Json.h"

#include <cstdio>
#include <string>

namespace {

int failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::fprintf(stderr, "ffi_smoke: check failed: %s\n", what);
        ++failures;
    }
}

} // namespace

int main() {
    using namespace whale::automation;

    const std::string text = "{\"a\":[1,true,\"x\"],\"b\":2.5}";
    std::string error;
    Json parsed = Json::parse(text, &error);
    check(error.empty(), "parse succeeds without error");
    check(parsed.is_object(), "root is an object");
    check(parsed.dump() == text, "dump round-trips the document");

    const Json* array = parsed.find("a");
    check(array != nullptr && array->is_array(), "find returns the array member");
    if (array != nullptr) {
        check(array->as_array().size() == 3, "array has three elements");
        if (array->as_array().size() == 3) {
            check(array->as_array()[0].as_i64() == 1, "first element is integer 1");
            check(array->as_array()[1].as_bool(), "second element is true");
            check(array->as_array()[2].as_string() == "x", "third element is the string");
        }
    }
    const Json* number = parsed.find("b");
    check(number != nullptr && number->is_number(), "find returns the number member");
    if (number != nullptr) {
        check(number->as_number() == 2.5, "number member decodes as 2.5");
    }
    check(parsed.find("missing") == nullptr, "missing key finds nothing");

    Json invalid = Json::parse("{", &error);
    check(invalid.is_null(), "truncated input parses to null");
    check(!error.empty(), "truncated input reports an error");

    Json built = Json::array();
    built.push(Json(1));
    built.push(Json("x"));
    check(built.dump() == "[1,\"x\"]", "built array dumps compactly");

    set_strict_integer_validation(true);
    check(strict_integer_validation_enabled(), "strict switch turns on");
    set_strict_integer_validation(false);
    check(!strict_integer_validation_enabled(), "strict switch turns back off");

    return failures == 0 ? 0 : 1;
}
