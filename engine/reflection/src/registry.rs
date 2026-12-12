//! Thread-safe type registry with validation and the rename-safe rebind
//! path. Ported from `Registry.cpp`.

use std::collections::{HashMap, HashSet};
use std::sync::{OnceLock, RwLock};

use crate::layout::{assign_abi_layout, compute_schema_hash, fixed_size_for_kind, hash_type_name};
use crate::types::{
    FieldFlags, FieldKind, RegistrationError, RegistrationResult, TYPE_CATEGORY_MASK, TypeFlags,
    TypeId, TypeInfo, kInvalidTypeId,
};

fn fail(error: RegistrationError, message: String) -> RegistrationResult {
    RegistrationResult {
        error,
        type_id: None,
        message,
    }
}

fn is_valid_field_kind(kind: FieldKind) -> bool {
    kind != FieldKind::Auto
}

/// Validates a type and resolves its id. Mirrors `validate_type` in C++.
fn validate_type(ty: &mut TypeInfo) -> Result<(), RegistrationResult> {
    if ty.name.is_empty() {
        return Err(fail(
            RegistrationError::InvalidName,
            "type name must not be empty".into(),
        ));
    }
    if ty.id == kInvalidTypeId {
        ty.id = hash_type_name(&ty.name);
    }
    if ty.id == kInvalidTypeId {
        return Err(fail(
            RegistrationError::InvalidName,
            "type id resolved to the invalid value".into(),
        ));
    }
    if ty.size == 0 {
        return Err(fail(
            RegistrationError::InvalidSize,
            format!("type '{}' has zero size", ty.name),
        ));
    }
    if !ty.alignment.is_power_of_two() {
        return Err(fail(
            RegistrationError::InvalidAlignment,
            format!(
                "type '{}' alignment {} is not a power of two",
                ty.name, ty.alignment
            ),
        ));
    }
    if ty.size % ty.alignment != 0 {
        return Err(fail(
            RegistrationError::InvalidAlignment,
            format!(
                "type '{}' size {} is not a multiple of alignment {}",
                ty.name, ty.size, ty.alignment
            ),
        ));
    }
    let categories = [TypeFlags::Struct, TypeFlags::Class, TypeFlags::Enum]
        .iter()
        .filter(|flag| ty.flags.contains(**flag))
        .count();
    if categories == 0 {
        return Err(fail(
            RegistrationError::InvalidFlags,
            format!("type '{}' must be a struct, class, or enum", ty.name),
        ));
    }
    if categories > 1 {
        return Err(fail(
            RegistrationError::InvalidFlags,
            format!("type '{}' has conflicting struct/class/enum flags", ty.name),
        ));
    }
    if ty.base_id == ty.id && ty.base_id != kInvalidTypeId {
        return Err(fail(
            RegistrationError::InvalidFlags,
            format!("type '{}' cannot be its own base", ty.name),
        ));
    }

    if ty.is_enum() {
        if !matches!(ty.size, 1 | 2 | 4 | 8) {
            return Err(fail(
                RegistrationError::InvalidEnum,
                format!("enum '{}' has unsupported size {}", ty.name, ty.size),
            ));
        }
        if !ty.fields.is_empty() {
            return Err(fail(
                RegistrationError::InvalidEnum,
                format!("enum '{}' must not declare fields", ty.name),
            ));
        }
        let mut names = HashSet::new();
        for entry in &ty.enumerators {
            if entry.name.is_empty() {
                return Err(fail(
                    RegistrationError::InvalidEnum,
                    format!("enum '{}' has an unnamed entry", ty.name),
                ));
            }
            if !names.insert(entry.name.as_str()) {
                return Err(fail(
                    RegistrationError::InvalidEnum,
                    format!("enum '{}' has duplicate entry '{}'", ty.name, entry.name),
                ));
            }
        }
    } else {
        if !ty.enumerators.is_empty() {
            return Err(fail(
                RegistrationError::InvalidEnum,
                format!("non-enum type '{}' declares enumerators", ty.name),
            ));
        }
        let mut names = HashSet::new();
        for field in &ty.fields {
            let at = format!("'{}::{}'", ty.name, field.name);
            if field.name.is_empty() {
                return Err(fail(
                    RegistrationError::InvalidField,
                    format!("type '{}' has an unnamed field", ty.name),
                ));
            }
            if !names.insert(field.name.as_str()) {
                return Err(fail(
                    RegistrationError::DuplicateField,
                    format!("type '{}' has duplicate field '{}'", ty.name, field.name),
                ));
            }
            if field.size == 0 {
                return Err(fail(
                    RegistrationError::InvalidField,
                    format!("field {at} has zero size"),
                ));
            }
            if field.element_count == 0 {
                return Err(fail(
                    RegistrationError::InvalidField,
                    format!("field {at} has zero elements"),
                ));
            }
            if !field.alignment.is_power_of_two() {
                return Err(fail(
                    RegistrationError::InvalidField,
                    format!(
                        "field {at} alignment {} is not a power of two",
                        field.alignment
                    ),
                ));
            }
            if !is_valid_field_kind(field.kind) {
                return Err(fail(
                    RegistrationError::InvalidField,
                    format!("field {at} has an invalid kind"),
                ));
            }
            let fixed = fixed_size_for_kind(field.kind);
            if fixed != 0 && field.size != fixed {
                return Err(fail(
                    RegistrationError::InvalidField,
                    format!(
                        "field {at} kind {} requires size {}, got {}",
                        field.kind.name(),
                        fixed,
                        field.size
                    ),
                ));
            }
            if field.kind == FieldKind::Enum && !matches!(field.size, 1 | 2 | 4 | 8) {
                return Err(fail(
                    RegistrationError::InvalidField,
                    format!("enum field {at} has unsupported size {}", field.size),
                ));
            }
            if field.flags.contains(FieldFlags::Range) && field.range_min > field.range_max {
                return Err(fail(
                    RegistrationError::InvalidRange,
                    format!(
                        "field {at} has an inverted range [{}, {}]",
                        field.range_min, field.range_max
                    ),
                ));
            }
            let total = u64::from(field.size) * u64::from(field.element_count);
            let offset = u64::from(field.offset);
            if offset > u64::from(ty.size) || total > u64::from(ty.size) - offset {
                return Err(fail(
                    RegistrationError::InvalidField,
                    format!(
                        "field {at} spans [{}, {}) outside type size {}",
                        offset,
                        offset + total,
                        ty.size
                    ),
                ));
            }
        }
    }
    Ok(())
}

#[derive(Default)]
struct Inner {
    types: Vec<TypeInfo>,
    by_name: HashMap<String, usize>,
    by_id: HashMap<TypeId, usize>,
}

pub struct Registry {
    inner: RwLock<Inner>,
}

impl Default for Registry {
    fn default() -> Self {
        Self::new()
    }
}

impl Registry {
    #[must_use]
    pub fn new() -> Self {
        Self {
            inner: RwLock::new(Inner::default()),
        }
    }

    pub fn register_type(&self, mut ty: TypeInfo) -> RegistrationResult {
        if let Err(result) = validate_type(&mut ty) {
            return result;
        }
        assign_abi_layout(&mut ty);
        ty.schema_hash = compute_schema_hash(&ty);
        let mut inner = self.inner.write().expect("registry lock poisoned");
        if let Some(&index) = inner.by_name.get(&ty.name) {
            let existing = &inner.types[index];
            if existing.id == ty.id && existing.schema_hash == ty.schema_hash {
                return RegistrationResult {
                    error: RegistrationError::None,
                    type_id: Some(existing.id),
                    message: String::new(),
                };
            }
            return fail(
                RegistrationError::DuplicateType,
                format!(
                    "type '{}' is already registered with a different layout or id",
                    ty.name
                ),
            );
        }
        if let Some(&index) = inner.by_id.get(&ty.id) {
            return fail(
                RegistrationError::TypeIdCollision,
                format!(
                    "type id {} for '{}' collides with '{}'",
                    ty.id, ty.name, inner.types[index].name
                ),
            );
        }
        let id = ty.id;
        let index = inner.types.len();
        inner.by_name.insert(ty.name.clone(), index);
        inner.by_id.insert(id, index);
        inner.types.push(ty);
        RegistrationResult {
            error: RegistrationError::None,
            type_id: Some(id),
            message: String::new(),
        }
    }

    /// Rename-safe rebind path. `previous` is the id of the binding being
    /// replaced, if any. Native descriptors are never renamed or duplicated.
    pub fn register_type_rebind(
        &self,
        mut ty: TypeInfo,
        previous: Option<TypeId>,
    ) -> RegistrationResult {
        if let Err(result) = validate_type(&mut ty) {
            return result;
        }
        assign_abi_layout(&mut ty);
        ty.schema_hash = compute_schema_hash(&ty);

        let mut inner = self.inner.write().expect("registry lock poisoned");
        let is_native = |flags: TypeFlags| flags.contains(TypeFlags::Native);

        if is_native(ty.flags) {
            if let Some(&index) = inner.by_name.get(&ty.name) {
                let existing = &inner.types[index];
                if existing.id == ty.id && existing.schema_hash == ty.schema_hash {
                    return RegistrationResult {
                        error: RegistrationError::None,
                        type_id: Some(existing.id),
                        message: String::new(),
                    };
                }
            }
            return fail(
                RegistrationError::InvalidFlags,
                format!("native type '{}' cannot be rebound", ty.name),
            );
        }

        let same =
            |candidate: &TypeInfo| candidate.id == ty.id && candidate.schema_hash == ty.schema_hash;
        if let Some(&index) = inner.by_name.get(&ty.name) {
            if same(&inner.types[index]) {
                return RegistrationResult {
                    error: RegistrationError::None,
                    type_id: Some(ty.id),
                    message: String::new(),
                };
            }
        }
        if let Some(&index) = inner.by_id.get(&ty.id) {
            if inner.types[index].name == ty.name && same(&inner.types[index]) {
                return RegistrationResult {
                    error: RegistrationError::None,
                    type_id: Some(ty.id),
                    message: String::new(),
                };
            }
        }

        let previous_index = previous.and_then(|id| inner.by_id.get(&id).copied());
        if let Some(index) = previous_index {
            if is_native(inner.types[index].flags) {
                let name = inner.types[index].name.clone();
                return fail(
                    RegistrationError::InvalidFlags,
                    format!("native type '{name}' cannot be renamed"),
                );
            }
        }
        if let Some(&index) = inner.by_name.get(&ty.name) {
            if Some(index) != previous_index && is_native(inner.types[index].flags) {
                return fail(
                    RegistrationError::DuplicateType,
                    format!(
                        "type '{}' is bound to native type '{}'",
                        ty.name, inner.types[index].name
                    ),
                );
            }
        }
        if let Some(&index) = inner.by_id.get(&ty.id) {
            if Some(index) != previous_index && is_native(inner.types[index].flags) {
                return fail(
                    RegistrationError::TypeIdCollision,
                    format!(
                        "type id {} for '{}' is bound to native type '{}'",
                        ty.id, ty.name, inner.types[index].name
                    ),
                );
            }
        }

        // Drop stale name+id bindings only; the stored metadata itself stays,
        // so snapshots handed out earlier remain coherent.
        let drop_bindings = |inner: &mut Inner, index: usize| {
            let owner = &inner.types[index];
            if is_native(owner.flags) {
                return;
            }
            if inner.by_name.get(&owner.name) == Some(&index) {
                inner.by_name.remove(&owner.name);
            }
            if inner.by_id.get(&owner.id) == Some(&index) {
                inner.by_id.remove(&owner.id);
            }
        };
        if let Some(&index) = inner.by_name.get(&ty.name) {
            if Some(index) != previous_index {
                drop_bindings(&mut inner, index);
            }
        }
        if let Some(&index) = inner.by_id.get(&ty.id) {
            if Some(index) != previous_index {
                drop_bindings(&mut inner, index);
            }
        }
        if let Some(index) = previous_index {
            drop_bindings(&mut inner, index);
        }

        let id = ty.id;
        let index = inner.types.len();
        inner.by_name.insert(ty.name.clone(), index);
        inner.by_id.insert(id, index);
        inner.types.push(ty);
        RegistrationResult {
            error: RegistrationError::None,
            type_id: Some(id),
            message: String::new(),
        }
    }

    #[must_use]
    pub fn find_type_by_name(&self, name: &str) -> Option<TypeInfo> {
        let inner = self.inner.read().expect("registry lock poisoned");
        inner
            .by_name
            .get(name)
            .map(|&index| inner.types[index].clone())
    }

    #[must_use]
    pub fn find_type_by_id(&self, id: TypeId) -> Option<TypeInfo> {
        let inner = self.inner.read().expect("registry lock poisoned");
        inner
            .by_id
            .get(&id)
            .map(|&index| inner.types[index].clone())
    }

    /// All registered types sorted by name, then id.
    #[must_use]
    pub fn types(&self) -> Vec<TypeInfo> {
        let mut types = self
            .inner
            .read()
            .expect("registry lock poisoned")
            .types
            .clone();
        types.sort_by(|left, right| left.name.cmp(&right.name).then(left.id.cmp(&right.id)));
        types
    }

    #[must_use]
    pub fn type_count(&self) -> usize {
        self.inner
            .read()
            .expect("registry lock poisoned")
            .types
            .len()
    }
}

/// Process-wide registry, mirroring `whale::reflection::registry()`.
#[must_use]
pub fn registry() -> &'static Registry {
    static REGISTRY: OnceLock<Registry> = OnceLock::new();
    REGISTRY.get_or_init(Registry::new)
}

// Keep the category mask referenced so category edits in types.rs stay the
// single source of truth for the validation rule above.
#[allow(dead_code)]
const CATEGORY_MASK: TypeFlags = TYPE_CATEGORY_MASK;
