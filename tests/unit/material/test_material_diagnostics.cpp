#include "test_framework.h"
#include "whale/material/MaterialCompiler.h"
#include "whale/material/MaterialDiagnostics.h"

#include <string>
#include <vector>

using namespace whale;
using namespace whale::material;

namespace {

MaterialDiagnostic diag(DiagnosticSeverity severity, DiagnosticCode code, NodeId node = kInvalidNode,
                        PinId pin = kInvalidPin, std::string message = {}) {
    MaterialDiagnostic diagnostic;
    diagnostic.severity = severity;
    diagnostic.code = code;
    diagnostic.node = node;
    diagnostic.pin = pin;
    diagnostic.message = std::move(message);
    return diagnostic;
}

usize count_newlines(const std::string& text) {
    usize count = 0;
    for (char character : text) {
        if (character == '\n') {
            ++count;
        }
    }
    return count;
}

} // namespace

// The severity/code tables are the stable text every log, editor pane, and Rust mirror reads,
// so there is deliberately no parse counterpart to round-trip through: the expected strings
// below are the contract, cross-checked against engine/material/src/diagnostics.rs.
TEST_CASE(material_diagnostics_severity_and_code_names_are_stable) {
    CHECK(std::string(diagnostic_severity_name(DiagnosticSeverity::Error)) == "error");
    CHECK(std::string(diagnostic_severity_name(DiagnosticSeverity::Warning)) == "warning");
    CHECK(std::string(diagnostic_severity_name(DiagnosticSeverity::Info)) == "info");
    CHECK(std::string(diagnostic_severity_name(static_cast<DiagnosticSeverity>(3))) == "unknown");
    CHECK(std::string(diagnostic_severity_name(static_cast<DiagnosticSeverity>(255))) == "unknown");

    struct CodeName {
        DiagnosticCode code;
        const char* expected;
    };
    const CodeName expected_codes[] = {
        {DiagnosticCode::None, "none"},
        {DiagnosticCode::InvalidGraph, "invalid_graph"},
        {DiagnosticCode::DuplicateNodeId, "duplicate_node_id"},
        {DiagnosticCode::UnknownNode, "unknown_node"},
        {DiagnosticCode::UnknownInput, "unknown_input"},
        {DiagnosticCode::Cycle, "cycle"},
        {DiagnosticCode::MissingInput, "missing_input"},
        {DiagnosticCode::TypeMismatch, "type_mismatch"},
        {DiagnosticCode::InvalidOutput, "invalid_output"},
        {DiagnosticCode::InvalidConstant, "invalid_constant"},
        {DiagnosticCode::ParameterTypeMismatch, "parameter_type_mismatch"},
        {DiagnosticCode::DuplicateParameter, "duplicate_parameter"},
        {DiagnosticCode::UnknownParameter, "unknown_parameter"},
        {DiagnosticCode::InvalidParameterName, "invalid_parameter_name"},
        {DiagnosticCode::StaticSwitchConflict, "static_switch_conflict"},
        {DiagnosticCode::StaticSwitchOverflow, "static_switch_overflow"},
        {DiagnosticCode::UnknownStaticSwitch, "unknown_static_switch"},
        {DiagnosticCode::UnknownCollection, "unknown_collection"},
        {DiagnosticCode::UnknownCollectionParameter, "unknown_collection_parameter"},
        {DiagnosticCode::ParameterBudgetExceeded, "parameter_budget_exceeded"},
        {DiagnosticCode::InvalidMask, "invalid_mask"},
        {DiagnosticCode::InvalidTextureInput, "invalid_texture_input"},
        {DiagnosticCode::UnusedNode, "unused_node"},
        {DiagnosticCode::EmptyGraph, "empty_graph"},
    };
    REQUIRE(sizeof(expected_codes) / sizeof(expected_codes[0]) == 24u);
    REQUIRE(static_cast<u32>(DiagnosticCode::EmptyGraph) == 23u);

    std::vector<std::string> seen;
    for (u32 index = 0; index < 24u; ++index) {
        // The enum is contiguous, so walking it by value catches a missing switch case
        // (which would fall through to the shared "unknown" sentinel) just as surely as a
        // renamed string.
        const auto code = static_cast<DiagnosticCode>(index);
        CHECK(code == expected_codes[index].code);
        const std::string name = diagnostic_code_name(code);
        CHECK(name == expected_codes[index].expected);
        CHECK(!name.empty());
        for (char character : name) {
            CHECK((character >= 'a' && character <= 'z') || character == '_');
        }
        for (const std::string& earlier : seen) {
            CHECK(earlier != name);
        }
        seen.push_back(name);
    }

    CHECK(std::string(diagnostic_code_name(static_cast<DiagnosticCode>(24))) == "unknown");
    CHECK(std::string(diagnostic_code_name(static_cast<DiagnosticCode>(200))) == "unknown");
    CHECK(std::string(diagnostic_code_name(static_cast<DiagnosticCode>(255))) == "unknown");
}

// Format contract from MaterialDiagnostics.h: "error[cycle] node 7 pin 22: ...". Each field
// is emitted independently: node and pin are dropped only at their kInvalidNode/kInvalidPin
// sentinels, and the ": " separator appears only for a non-empty message.
TEST_CASE(material_diagnostics_format_diagnostic_field_branches) {
    struct Case {
        MaterialDiagnostic diagnostic;
        const char* expected;
    };
    const Case cases[] = {
        // Every field present: the header example shape.
        {{DiagnosticSeverity::Error, DiagnosticCode::Cycle, 7, 22, "dependency cycle detected"},
         "error[cycle] node 7 pin 22: dependency cycle detected"},
        // Node and pin present, empty message: no trailing colon or space.
        {{DiagnosticSeverity::Warning, DiagnosticCode::UnusedNode, 2, kInvalidPin, {}},
         "warning[unused_node] node 2"},
        {{DiagnosticSeverity::Error, DiagnosticCode::MissingInput, 5, kInvalidPin,
          "input 'damage' is not connected"},
         "error[missing_input] node 5: input 'damage' is not connected"},
        // Pin present without a node is still printed; the two fields are independent.
        {{DiagnosticSeverity::Error, DiagnosticCode::UnknownInput, kInvalidNode, 9, "no such input"},
         "error[unknown_input] pin 9: no such input"},
        // Message present without node or pin.
        {{DiagnosticSeverity::Info, DiagnosticCode::None, kInvalidNode, kInvalidPin, "graph compiled"},
         "info[none]: graph compiled"},
        // Nothing present.
        {{DiagnosticSeverity::Warning, DiagnosticCode::UnusedNode, kInvalidNode, kInvalidPin, {}},
         "warning[unused_node]"},
        // Out-of-range enum values fall back to the name getters' "unknown" sentinel, and
        // ids print as plain decimal.
        {{static_cast<DiagnosticSeverity>(3), static_cast<DiagnosticCode>(200), 123456789ULL, 987654321ULL,
          "odd"},
         "unknown[unknown] node 123456789 pin 987654321: odd"},
        // The message is appended verbatim: no trimming, escaping, or newline handling.
        {{DiagnosticSeverity::Error, DiagnosticCode::InvalidGraph, kInvalidNode, kInvalidPin,
          "first: [second]\nthird"},
         "error[invalid_graph]: first: [second]\nthird"},
        {{DiagnosticSeverity::Info, DiagnosticCode::None, kInvalidNode, kInvalidPin, " "}, "info[none]:  "},
    };
    for (const Case& entry : cases) {
        CHECK(format_diagnostic(entry.diagnostic) == entry.expected);
    }

    // A default-constructed diagnostic is error[none] with no fields.
    const MaterialDiagnostic fallback;
    CHECK(format_diagnostic(fallback) == "error[none]");
    CHECK(format_diagnostic(fallback) ==
          format_diagnostic(diag(DiagnosticSeverity::Error, DiagnosticCode::None)));
}

// format_diagnostics joins with a single '\n' between entries, preserves order and
// duplicates, and never adds a trailing newline.
TEST_CASE(material_diagnostics_format_diagnostics_joins_with_single_newlines) {
    const std::vector<MaterialDiagnostic> empty;
    CHECK(format_diagnostics(empty).empty());

    const MaterialDiagnostic cycle =
        diag(DiagnosticSeverity::Error, DiagnosticCode::Cycle, 7, 22, "dependency cycle detected");
    const std::vector<MaterialDiagnostic> single{cycle};
    CHECK(format_diagnostics(single) == "error[cycle] node 7 pin 22: dependency cycle detected");
    CHECK(format_diagnostics(single) == format_diagnostic(cycle));
    CHECK(count_newlines(format_diagnostics(single)) == 0u);

    const MaterialDiagnostic unused = diag(DiagnosticSeverity::Warning, DiagnosticCode::UnusedNode, 2);
    const MaterialDiagnostic info =
        diag(DiagnosticSeverity::Info, DiagnosticCode::None, kInvalidNode, kInvalidPin, "graph compiled");
    const std::vector<MaterialDiagnostic> multiple{cycle, unused, info};
    const std::string joined = format_diagnostics(multiple);
    CHECK(joined == "error[cycle] node 7 pin 22: dependency cycle detected\nwarning[unused_node] node "
                    "2\ninfo[none]: graph "
                    "compiled");
    CHECK(count_newlines(joined) == 2u);
    CHECK(!joined.empty() && joined.back() != '\n');
    // The joined text is exactly the per-diagnostic formats in order.
    CHECK(joined ==
          format_diagnostic(cycle) + "\n" + format_diagnostic(unused) + "\n" + format_diagnostic(info));

    // Duplicates are repeated, not deduplicated.
    const std::vector<MaterialDiagnostic> repeated{cycle, cycle};
    CHECK(
        format_diagnostics(repeated) ==
        "error[cycle] node 7 pin 22: dependency cycle detected\nerror[cycle] node 7 pin 22: dependency cycle "
        "detected");
    CHECK(count_newlines(format_diagnostics(repeated)) == 1u);
}

TEST_CASE(material_diagnostics_has_errors_and_count_severity) {
    const std::vector<MaterialDiagnostic> empty;
    CHECK(!has_errors(empty));
    CHECK(count_severity(empty, DiagnosticSeverity::Error) == 0u);
    CHECK(count_severity(empty, DiagnosticSeverity::Warning) == 0u);
    CHECK(count_severity(empty, DiagnosticSeverity::Info) == 0u);

    const std::vector<MaterialDiagnostic> calm{
        diag(DiagnosticSeverity::Warning, DiagnosticCode::UnusedNode, 2),
        diag(DiagnosticSeverity::Info, DiagnosticCode::None),
        diag(DiagnosticSeverity::Warning, DiagnosticCode::InvalidConstant, 3, kInvalidPin, "nan constant"),
    };
    CHECK(!has_errors(calm));
    CHECK(count_severity(calm, DiagnosticSeverity::Error) == 0u);
    CHECK(count_severity(calm, DiagnosticSeverity::Warning) == 2u);
    CHECK(count_severity(calm, DiagnosticSeverity::Info) == 1u);

    // An error anywhere in the list, not only at the front, makes the list an error list.
    const std::vector<MaterialDiagnostic> error_last{
        diag(DiagnosticSeverity::Info, DiagnosticCode::None),
        diag(DiagnosticSeverity::Warning, DiagnosticCode::UnusedNode, 2),
        diag(DiagnosticSeverity::Error, DiagnosticCode::Cycle, 7, 22, "dependency cycle detected"),
    };
    CHECK(has_errors(error_last));
    CHECK(count_severity(error_last, DiagnosticSeverity::Error) == 1u);
    CHECK(count_severity(error_last, DiagnosticSeverity::Warning) == 1u);
    CHECK(count_severity(error_last, DiagnosticSeverity::Info) == 1u);

    const std::vector<MaterialDiagnostic> errors_only{
        diag(DiagnosticSeverity::Error, DiagnosticCode::EmptyGraph),
        diag(DiagnosticSeverity::Error, DiagnosticCode::InvalidGraph),
    };
    CHECK(has_errors(errors_only));
    CHECK(count_severity(errors_only, DiagnosticSeverity::Error) == 2u);
    CHECK(count_severity(errors_only, DiagnosticSeverity::Info) == 0u);

    // Severity matching is plain equality: an out-of-range severity is counted only when
    // asked for by that same value, and never counts as an error.
    const auto odd_severity = static_cast<DiagnosticSeverity>(99);
    const std::vector<MaterialDiagnostic> odd{diag(odd_severity, DiagnosticCode::None)};
    CHECK(!has_errors(odd));
    CHECK(count_severity(odd, DiagnosticSeverity::Error) == 0u);
    CHECK(count_severity(odd, odd_severity) == 1u);
}

// MaterialCompileResult::error_text() is an unconditional delegation to format_diagnostics:
// it formats warnings and infos too, and it does not consult `success`.
TEST_CASE(material_diagnostics_error_text_delegates_to_format_diagnostics) {
    MaterialCompileResult result;
    CHECK(result.error_text().empty());
    CHECK(!result.has_errors());
    CHECK(format_diagnostics(result.diagnostics).empty());

    result.diagnostics = {
        diag(DiagnosticSeverity::Error, DiagnosticCode::Cycle, 7, 22, "dependency cycle detected"),
        diag(DiagnosticSeverity::Warning, DiagnosticCode::UnusedNode, 2),
    };
    const std::string expected =
        "error[cycle] node 7 pin 22: dependency cycle detected\nwarning[unused_node] node 2";
    CHECK(result.error_text() == expected);
    CHECK(result.error_text() == format_diagnostics(result.diagnostics));
    CHECK(result.has_errors());
    CHECK(!result.success);

    // Flipping `success` alone does not change the text.
    result.success = true;
    CHECK(result.error_text() == expected);

    MaterialCompileResult info_only;
    info_only.diagnostics = {
        diag(DiagnosticSeverity::Info, DiagnosticCode::None, kInvalidNode, kInvalidPin, "graph compiled"),
    };
    CHECK(info_only.error_text() == "info[none]: graph compiled");
    CHECK(!info_only.has_errors());
}
