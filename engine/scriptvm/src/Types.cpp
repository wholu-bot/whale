#include "whale/scriptvm/Types.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <format>

#if defined(WHALE_SCRIPTVM_RUST_BRIDGE) && WHALE_SCRIPTVM_RUST_BRIDGE
// Rust bridge (engine/scriptvm/src/ffi.rs): value formatting over an
// ingested string pool (see Bytecode.cpp for the full bridge pattern).
extern "C" {
void* whale_scriptvm_program_create();
bool whale_scriptvm_program_push_string(void* handle, const char* text);
void whale_scriptvm_free_program(void* handle);
void whale_scriptvm_free_string(char* text);
char* whale_scriptvm_value_to_string(std::uint8_t type_tag, std::uint32_t data, const void* handle);
const char* whale_scriptvm_type_name(std::uint8_t raw);
std::int32_t whale_scriptvm_type_from_name(const char* text);
bool whale_scriptvm_is_valid_type(std::uint8_t raw);
bool whale_scriptvm_is_numeric(std::uint8_t raw);
}
#endif

namespace whale::scriptvm {
namespace {

bool is_printable_ascii(unsigned char value) noexcept {
    return value >= 0x20 && value < 0x7F;
}

} // namespace

const char* type_name_reference(Type type) noexcept {
    switch (type) {
    case Type::Unit:
        return "unit";
    case Type::I32:
        return "i32";
    case Type::F32:
        return "f32";
    case Type::Bool:
        return "bool";
    case Type::String:
        return "string";
    }
    return "?";
}

bool type_from_name_reference(std::string_view name, Type& out) noexcept {
    if (name == "unit") {
        out = Type::Unit;
    } else if (name == "i32") {
        out = Type::I32;
    } else if (name == "f32") {
        out = Type::F32;
    } else if (name == "bool") {
        out = Type::Bool;
    } else if (name == "string") {
        out = Type::String;
    } else {
        return false;
    }
    return true;
}

bool is_valid_type_reference(u8 raw) noexcept {
    return raw <= static_cast<u8>(Type::String);
}

bool is_numeric_reference(Type type) noexcept {
    return type == Type::I32 || type == Type::F32;
}

std::string quote_string(std::string_view text) {
    std::string out;
    out.reserve(text.size() + 2);
    out.push_back('"');
    for (const char raw : text) {
        const auto value = static_cast<unsigned char>(raw);
        switch (raw) {
        case '\\':
            out += "\\\\";
            break;
        case '"':
            out += "\\\"";
            break;
        case '\n':
            out += "\\n";
            break;
        case '\r':
            out += "\\r";
            break;
        case '\t':
            out += "\\t";
            break;
        case '\0':
            out += "\\0";
            break;
        default:
            if (is_printable_ascii(value)) {
                out.push_back(raw);
            } else {
                out += std::format("\\x{:02x}", static_cast<unsigned>(value));
            }
            break;
        }
    }
    out.push_back('"');
    return out;
}

std::string value_to_string_reference(const Value& value, std::span<const std::string> strings) {
    switch (value.type) {
    case Type::Unit:
        return "unit";
    case Type::I32:
        return std::format("{}", value.as_i32());
    case Type::F32: {
        const f32 number = value.as_f32();
        if (std::isnan(number)) {
            return "nan";
        }
        if (std::isinf(number)) {
            return number < 0.0f ? "-inf" : "inf";
        }
        return std::format("{:.9g}", static_cast<f64>(number));
    }
    case Type::Bool:
        return value.as_bool() ? "true" : "false";
    case Type::String:
        if (value.as_string_index() < strings.size()) {
            return quote_string(strings[value.as_string_index()]);
        }
        return std::format("<string#{}>", value.as_string_index());
    }
    return "<invalid>";
}

std::string value_to_string(const Value& value, std::span<const std::string> strings) {
#if defined(WHALE_SCRIPTVM_RUST_BRIDGE) && WHALE_SCRIPTVM_RUST_BRIDGE
    struct ProgramGuard {
        explicit ProgramGuard(void* value) noexcept : handle(value) {}
        ~ProgramGuard() {
            if (handle != nullptr) {
                whale_scriptvm_free_program(handle);
            }
        }
        void* handle;
    };
    struct TextHolder {
        explicit TextHolder(char* value) noexcept : text(value) {}
        ~TextHolder() {
            if (text != nullptr) {
                whale_scriptvm_free_string(text);
            }
        }
        char* text;
    };

    if (void* raw = whale_scriptvm_program_create()) {
        const ProgramGuard guard(raw);
        bool ingest_ok = true;
        for (const std::string& text : strings) {
            if (text.find('\0') != std::string::npos ||
                !whale_scriptvm_program_push_string(raw, text.c_str())) {
                ingest_ok = false;
                break;
            }
        }
        if (ingest_ok) {
            if (char* raw_text =
                    whale_scriptvm_value_to_string(static_cast<u8>(value.type), value.data, raw)) {
                const TextHolder holder(raw_text);
                return std::string(raw_text);
            }
        }
    }
    // Ingest/bridge refused this value (e.g. an invalid enum tag smuggled
    // in, which the reference renders as "<invalid>"): reference stays
    // authoritative.
#endif
    return value_to_string_reference(value, strings);
}

const char* type_name(Type type) noexcept {
#if defined(WHALE_SCRIPTVM_RUST_BRIDGE) && WHALE_SCRIPTVM_RUST_BRIDGE
    return whale_scriptvm_type_name(static_cast<u8>(type));
#else
    return type_name_reference(type);
#endif
}

bool type_from_name(std::string_view name, Type& out) noexcept {
#if defined(WHALE_SCRIPTVM_RUST_BRIDGE) && WHALE_SCRIPTVM_RUST_BRIDGE
    const std::string buffer(name);
    const std::int32_t tag = whale_scriptvm_type_from_name(buffer.c_str());
    if (tag < 0) {
        return false;
    }
    out = static_cast<Type>(tag);
    return true;
#else
    return type_from_name_reference(name, out);
#endif
}

bool is_valid_type(u8 raw) noexcept {
#if defined(WHALE_SCRIPTVM_RUST_BRIDGE) && WHALE_SCRIPTVM_RUST_BRIDGE
    return whale_scriptvm_is_valid_type(raw);
#else
    return is_valid_type_reference(raw);
#endif
}

bool is_numeric(Type type) noexcept {
#if defined(WHALE_SCRIPTVM_RUST_BRIDGE) && WHALE_SCRIPTVM_RUST_BRIDGE
    return whale_scriptvm_is_numeric(static_cast<u8>(type));
#else
    return is_numeric_reference(type);
#endif
}

} // namespace whale::scriptvm
