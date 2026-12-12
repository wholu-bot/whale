//! Compiler diagnostics. Ported from `MaterialDiagnostics.h/.cpp`.

use crate::graph::{NodeId, PinId, kInvalidNode, kInvalidPin};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiagnosticSeverity {
    Error,
    Warning,
    Info,
}

impl DiagnosticSeverity {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warning => "warning",
            Self::Info => "info",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiagnosticCode {
    None,
    InvalidGraph,
    DuplicateNodeId,
    UnknownNode,
    UnknownInput,
    Cycle,
    MissingInput,
    TypeMismatch,
    InvalidOutput,
    InvalidConstant,
    ParameterTypeMismatch,
    DuplicateParameter,
    UnknownParameter,
    InvalidParameterName,
    StaticSwitchConflict,
    StaticSwitchOverflow,
    UnknownStaticSwitch,
    UnknownCollection,
    UnknownCollectionParameter,
    ParameterBudgetExceeded,
    InvalidMask,
    InvalidTextureInput,
    UnusedNode,
    EmptyGraph,
}

impl DiagnosticCode {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::InvalidGraph => "invalid_graph",
            Self::DuplicateNodeId => "duplicate_node_id",
            Self::UnknownNode => "unknown_node",
            Self::UnknownInput => "unknown_input",
            Self::Cycle => "cycle",
            Self::MissingInput => "missing_input",
            Self::TypeMismatch => "type_mismatch",
            Self::InvalidOutput => "invalid_output",
            Self::InvalidConstant => "invalid_constant",
            Self::ParameterTypeMismatch => "parameter_type_mismatch",
            Self::DuplicateParameter => "duplicate_parameter",
            Self::UnknownParameter => "unknown_parameter",
            Self::InvalidParameterName => "invalid_parameter_name",
            Self::StaticSwitchConflict => "static_switch_conflict",
            Self::StaticSwitchOverflow => "static_switch_overflow",
            Self::UnknownStaticSwitch => "unknown_static_switch",
            Self::UnknownCollection => "unknown_collection",
            Self::UnknownCollectionParameter => "unknown_collection_parameter",
            Self::ParameterBudgetExceeded => "parameter_budget_exceeded",
            Self::InvalidMask => "invalid_mask",
            Self::InvalidTextureInput => "invalid_texture_input",
            Self::UnusedNode => "unused_node",
            Self::EmptyGraph => "empty_graph",
        }
    }
}

#[derive(Clone, Debug)]
pub struct MaterialDiagnostic {
    pub severity: DiagnosticSeverity,
    pub code: DiagnosticCode,
    pub node: NodeId,
    pub pin: PinId,
    pub message: String,
}

impl MaterialDiagnostic {
    pub fn error(
        code: DiagnosticCode,
        node: NodeId,
        pin: PinId,
        message: impl Into<String>,
    ) -> Self {
        Self {
            severity: DiagnosticSeverity::Error,
            code,
            node,
            pin,
            message: message.into(),
        }
    }

    pub fn warning(
        code: DiagnosticCode,
        node: NodeId,
        pin: PinId,
        message: impl Into<String>,
    ) -> Self {
        Self {
            severity: DiagnosticSeverity::Warning,
            code,
            node,
            pin,
            message: message.into(),
        }
    }
}

#[must_use]
pub fn format_diagnostic(diagnostic: &MaterialDiagnostic) -> String {
    let mut text = format!("{}[{}]", diagnostic.severity.name(), diagnostic.code.name());
    if diagnostic.node != kInvalidNode {
        text += &format!(" node {}", diagnostic.node);
    }
    if diagnostic.pin != kInvalidPin {
        text += &format!(" pin {}", diagnostic.pin);
    }
    if !diagnostic.message.is_empty() {
        text += &format!(": {}", diagnostic.message);
    }
    text
}

#[must_use]
pub fn format_diagnostics(diagnostics: &[MaterialDiagnostic]) -> String {
    diagnostics
        .iter()
        .map(format_diagnostic)
        .collect::<Vec<_>>()
        .join("\n")
}

#[must_use]
pub fn has_errors(diagnostics: &[MaterialDiagnostic]) -> bool {
    diagnostics
        .iter()
        .any(|d| d.severity == DiagnosticSeverity::Error)
}

#[must_use]
pub fn count_severity(diagnostics: &[MaterialDiagnostic], severity: DiagnosticSeverity) -> usize {
    diagnostics
        .iter()
        .filter(|d| d.severity == severity)
        .count()
}
