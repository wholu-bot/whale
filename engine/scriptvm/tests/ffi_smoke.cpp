// FFI smoke test for the Rust scriptvm bridge (WHALE_SCRIPTVM_RUST_BRIDGE).
//
// Builds one small valid program through the public C++ API, serializes it,
// and deserializes it back. With the bridge on, the decode+verify half of
// that round trip runs in the Rust staticlib (engine/scriptvm/src/ffi.rs)
// and the plain data is pulled into the C++ Program; the checks below are
// written against the public API only, so the same source would pass against
// the reference implementation. Failure cases (truncation, bad checksum)
// must fail cleanly and leave the output program untouched.

#include "whale/scriptvm/Bytecode.h"

#include <bit>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::fprintf(stderr, "ffi_smoke: check failed: %s\n", what);
        ++failures;
    }
}

whale::scriptvm::Program sample_program() {
    using namespace whale::scriptvm;
    Program program;
    program.strings = {"", "main"};
    Function function;
    function.name = "main";
    function.local_types = {Type::Unit};
    function.return_type = Type::Unit;
    function.code = {Instruction{Op::PushI32, 0, 0, 42}, Instruction{Op::Return, 0, 0, 0}};
    function.lines = {7, 9};
    program.functions = {function};
    return program;
}

} // namespace

int main() {
    using namespace whale::scriptvm;

    const std::vector<std::uint8_t> bytes = serialize_program(sample_program());

    Program decoded;
    std::string error;
    check(deserialize_program(bytes, decoded, error), "round trip deserializes");
    check(decoded.verified, "decoded program is marked verified");
    check(decoded.strings.size() == 2 && decoded.strings[1] == "main", "string pool survives");
    check(decoded.functions.size() == 1, "one function survives");
    if (decoded.functions.size() == 1) {
        const Function& function = decoded.functions[0];
        check(function.name == "main", "function name survives");
        check(function.return_type == Type::Unit, "return type survives");
        check(function.parameters.empty(), "parameter list survives");
        check(function.local_types.size() == 1 && function.local_types[0] == Type::Unit,
              "local types survive");
        check(function.code.size() == 2, "instruction count survives");
        if (function.code.size() == 2) {
            check(function.code[0].op == Op::PushI32 && function.code[0].imm == 42,
                  "first instruction survives");
            check(function.code[1].op == Op::Return, "return instruction survives");
        }
        check(function.lines.size() == 2 && function.lines[0] == 7 && function.lines[1] == 9,
              "line table survives");
    }

    // Serialize/verify through the bridge (ingest direction): re-serializing
    // the decoded program must reproduce the original bytes exactly, and the
    // verifier must accept it while rejecting a program with no Return.
    check(serialize_program(decoded) == bytes, "bridge serialize round trip is byte-identical");
    check(verify_program(decoded, error), "bridge verify accepts the decoded program");
    Program no_return = sample_program();
    no_return.functions[0].code = {Instruction{Op::PushI32, 0, 0, 42}};
    no_return.functions[0].lines = {7};
    check(!verify_program(no_return, error), "bridge verify rejects a missing Return");
    check(!error.empty(), "bridge verify reports an error");

    // Disassemble through the bridge (ingest direction): the sample program
    // must render byte-identically to the reference layout, and the richer
    // operands (float, quoted string, host call) must survive ingest.
    const std::string expected_disassembly = "; Elan bytecode v1: 2 string(s), 1 function(s)\n"
                                             "fn main() -> unit locals=1\n"
                                             "     7  0000  push_i32      42\n"
                                             "     9  0001  return        \n"
                                             "\n";
    check(disassemble_program(decoded) == expected_disassembly,
          "bridge disassemble matches the reference layout");
    Program rich = sample_program();
    rich.strings.push_back("host_x");
    rich.functions[0].code = {Instruction{Op::PushF32, 0, 0, std::bit_cast<std::int32_t>(1.5f)},
                              Instruction{Op::PushString, 0, 0, 2}, Instruction{Op::CallHost, 0, 2, 2},
                              Instruction{Op::Return, 0, 0, 0}};
    rich.functions[0].lines = {1, 2, 3, 4};
    const std::string rich_text = disassemble_program(rich);
    check(rich_text.find("push_f32") != std::string::npos, "disassemble shows push_f32");
    check(rich_text.find("1.5") != std::string::npos, "disassemble formats the float");
    check(rich_text.find("\"host_x\" (2 args)") != std::string::npos,
          "disassemble quotes the host name with its arity");

    check(validation_input_hash(decoded) == validation_input_hash(sample_program()),
          "bridge validation hash matches the reference hash");
    check(std::string(op_name(Op::PushI32)) == "push_i32", "bridge op_name names push_i32");
    check(std::string(op_name(Op::Count)) == "?", "bridge op_name falls back to ?");
    check(value_to_string(Value::unit(), decoded.strings) == "unit", "value_to_string unit");
    check(value_to_string(Value::i32_value(-7), decoded.strings) == "-7", "value_to_string i32");
    check(value_to_string(Value::f32_value(1.5f), decoded.strings) == "1.5", "value_to_string f32");
    check(value_to_string(Value::bool_value(true), decoded.strings) == "true", "value_to_string bool");
    check(value_to_string(Value::string_value(1), decoded.strings) == "\"main\"", "value_to_string string");
    check(value_to_string(Value::string_value(99), decoded.strings) == "<string#99>",
          "value_to_string out-of-range string");
    check(std::string(type_name(Type::I32)) == "i32", "bridge type_name");
    check(std::string(type_name(static_cast<Type>(99))) == "?", "bridge type_name fallback");
    Type parsed_type = Type::Unit;
    check(type_from_name("f32", parsed_type) && parsed_type == Type::F32, "bridge type_from_name parses");
    check(!type_from_name("bogus", parsed_type), "bridge type_from_name rejects");
    check(is_valid_type(4) && !is_valid_type(99), "bridge is_valid_type");
    check(is_numeric(Type::F32) && !is_numeric(Type::Bool), "bridge is_numeric");

    // The validated-input cache seeding at the tail of deserialize_program
    // must survive whichever implementation decoded the bytes.
    set_validation_cache_enabled(true);
    Program cached;
    check(deserialize_program(bytes, cached, error), "cached round trip deserializes");
    check(cached.verified, "cached program is marked verified");
    check(cached.validation_cache_valid, "validation cache is seeded");
    check(cached.validation_program_hash == validation_input_hash(cached), "seeded hash matches the program");
    set_validation_cache_enabled(false);

    // Failure cases: rejected, with a message, and the output untouched.
    Program untouched = sample_program();
    std::string failure;
    const std::vector<std::uint8_t> truncated{0x45, 0x4C, 0x4E};
    check(!deserialize_program(truncated, untouched, failure), "truncated input is rejected");
    check(!failure.empty(), "truncated input reports an error");
    check(untouched.functions.size() == 1 && untouched.functions[0].name == "main",
          "failed decode leaves the output untouched");

    std::vector<std::uint8_t> corrupted = bytes;
    corrupted.back() = static_cast<std::uint8_t>(corrupted.back() ^ 0xFFu);
    check(!deserialize_program(corrupted, untouched, failure), "bad checksum is rejected");
    check(!failure.empty(), "bad checksum reports an error");

    return failures == 0 ? 0 : 1;
}
