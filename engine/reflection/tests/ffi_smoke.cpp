// FFI smoke test for the Rust reflection bridge
// (WHALE_REFLECTION_RUST_BRIDGE): type-name hashing and the static
// kind/error name tables through the public C++ API.

#include "whale/reflection/Reflection.h"

#include <cstdint>
#include <cstdio>
#include <string_view>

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
    using namespace whale::reflection;

    // Independent FNV-1a walk (zero remapped to one, as documented).
    std::uint64_t expected = 14695981039346656037ull;
    for (const char c : std::string_view("Transform")) {
        expected ^= static_cast<std::uint64_t>(static_cast<std::uint8_t>(c));
        expected *= 1099511628211ull;
    }
    if (expected == 0) {
        expected = 1;
    }
    check(hash_type_name("Transform") == expected, "hash_type_name matches the FNV walk");
    check(hash_type_name("Transform") != 0, "hash is never the invalid id");
    check(hash_type_name("Transform") != hash_type_name("Mesh"), "distinct names hash apart");

    check(std::string_view(field_kind_name(FieldKind::Vec3)) == "vec3", "field kind name");
    check(std::string_view(field_kind_name(FieldKind::String)) == "string", "string kind name");
    check(std::string_view(field_kind_name(static_cast<FieldKind>(99))) == "unknown",
          "out-of-range kind is unknown");
    check(std::string_view(registration_error_name(RegistrationError::None)) == "none",
          "registration error name");
    check(std::string_view(registration_error_name(RegistrationError::DuplicateType)) == "duplicate-type",
          "duplicate-type error name");
    check(std::string_view(registration_error_name(static_cast<RegistrationError>(99))) == "unknown",
          "out-of-range error is unknown");

    return failures == 0 ? 0 : 1;
}
