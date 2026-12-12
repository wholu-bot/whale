use crate::*;

#[allow(dead_code)]
#[derive(Default)]
#[repr(C)]
struct AllKinds {
    flag: bool,
    int8_value: i8,
    uint8_value: u8,
    health: i32,
    float_value: f32,
    pos: Vec3,
    alias: String,
}

fn all_kinds_builder() -> TypeBuilder {
    // Layout is computed by hand because the string field's byte region is
    // sized explicitly in this port (see access::set_string).
    TypeBuilder::new("AllKinds", 48, 4)
        .flags(TypeFlags::Component | TypeFlags::Serializable)
        .field::<bool>("flag", 0, FieldOptions::default())
        .field::<i8>("int8_value", 1, FieldOptions::default())
        .field::<u8>("uint8_value", 2, FieldOptions::default())
        .field::<i32>(
            "health",
            4,
            FieldOptions::ranged(FieldFlags::Serialize | FieldFlags::Editor, 0.0, 100.0),
        )
        .field::<f32>("float_value", 8, FieldOptions::default())
        .field::<Vec3>("pos", 12, FieldOptions::default())
        .field_raw(
            "alias",
            24,
            24,
            1,
            FieldKind::String,
            FieldOptions::default(),
        )
}

fn register_all_kinds(registry: &Registry) -> TypeInfo {
    let result = registry.register_type(all_kinds_builder().build());
    assert!(result.ok(), "{}", result.message);
    registry.find_type_by_name("AllKinds").unwrap()
}

#[test]
fn registers_type_and_all_field_kinds() {
    let registry = Registry::new();
    let ty = register_all_kinds(&registry);
    assert_eq!(ty.id, hash_type_name("AllKinds"));
    assert_eq!(registry.find_type_by_id(ty.id).unwrap().name, "AllKinds");
    assert!(ty.has_flag(TypeFlags::Component));
    assert!(ty.has_flag(TypeFlags::Serializable));
    assert_eq!(ty.schema_hash, compute_schema_hash(&ty));

    let health = ty.find_field("health").unwrap();
    assert!(health.has_flag(FieldFlags::Serialize));
    assert!(health.has_flag(FieldFlags::Editor));
    assert!(health.has_flag(FieldFlags::Range));
    assert_eq!(health.kind, FieldKind::Int32);
    assert_eq!(ty.find_field("pos").unwrap().size, 12);
    assert!(ty.find_field("missing").is_none());
}

#[test]
fn abi_layout_caps_alignment_at_eight_and_packs_vec3() {
    let registry = Registry::new();
    let ty = register_all_kinds(&registry);
    // pos is a 12-byte Vec3 with field alignment 4.
    let pos = ty.find_field("pos").unwrap();
    assert_eq!(pos.abi_offset, 12);
    assert_eq!(pos.abi_size, 12);
    let alias = ty.find_field("alias").unwrap();
    assert_eq!(alias.abi_offset, 24);
    assert_eq!(alias.abi_size, 8); // scripting handle width, not the region
}

#[test]
fn builder_replaces_category() {
    let ty = TypeBuilder::new("ClassThing", 4, 4)
        .flags(TypeFlags::Class | TypeFlags::Abstract)
        .build();
    assert!(ty.has_flag(TypeFlags::Class));
    assert!(!ty.has_flag(TypeFlags::Struct));
    assert!(ty.has_flag(TypeFlags::Abstract));
}

#[test]
fn registers_enum_values() {
    let registry = Registry::new();
    let ty = TypeBuilder::with_flags("TestColor", 4, 4, TypeFlags::Enum)
        .enumerator("Red", 1)
        .enumerator("Green", 2)
        .enumerator("Blue", 7)
        .build();
    assert!(registry.register_type(ty).ok());
    let found = registry.find_type_by_name("TestColor").unwrap();
    assert!(found.is_enum());
    assert_eq!(found.find_enumerator("Blue").unwrap().value, 7);
}

#[test]
fn rejects_duplicates_invalid_metadata_and_collisions() {
    let registry = Registry::new();
    let first = register_all_kinds(&registry);
    let count = registry.type_count();

    // Identical re-registration is idempotent.
    let again = registry.register_type(all_kinds_builder().build());
    assert!(again.ok());
    assert_eq!(again.type_id, Some(first.id));
    assert_eq!(registry.type_count(), count);

    // Same name, different layout -> DuplicateType.
    let mut changed = all_kinds_builder().build();
    changed.size = 64;
    changed.alignment = 4;
    assert_eq!(
        registry.register_type(changed).error,
        RegistrationError::DuplicateType
    );

    // Empty name / duplicate field / out-of-bounds field / inverted range.
    let empty = TypeBuilder::new("", 4, 4).build();
    assert_eq!(
        registry.register_type(empty).error,
        RegistrationError::InvalidName
    );

    let dup_field = TypeBuilder::new("DupField", 8, 4)
        .field::<i32>("a", 0, FieldOptions::default())
        .field::<i32>("a", 4, FieldOptions::default())
        .build();
    assert_eq!(
        registry.register_type(dup_field).error,
        RegistrationError::DuplicateField
    );

    let outside = TypeBuilder::new("Outside", 4, 4)
        .field::<i32>("a", 4, FieldOptions::default())
        .build();
    assert_eq!(
        registry.register_type(outside).error,
        RegistrationError::InvalidField
    );

    let bad_range = TypeBuilder::new("BadRange", 4, 4)
        .field::<i32>(
            "a",
            0,
            FieldOptions::ranged(FieldFlags::Serialize, 10.0, 1.0),
        )
        .build();
    assert_eq!(
        registry.register_type(bad_range).error,
        RegistrationError::InvalidRange
    );

    let bad_enum = TypeBuilder::with_flags("BadEnum", 3, 1, TypeFlags::Enum)
        .enumerator("X", 0)
        .build();
    assert_eq!(
        registry.register_type(bad_enum).error,
        RegistrationError::InvalidEnum
    );
}

#[test]
fn setters_reject_values_that_do_not_fit() {
    let registry = Registry::new();
    let ty = register_all_kinds(&registry);
    let uint8 = ty.find_field("uint8_value").unwrap().clone();
    let int8 = ty.find_field("int8_value").unwrap().clone();
    let health = ty.find_field("health").unwrap().clone();
    let float_value = ty.find_field("float_value").unwrap().clone();

    let mut bytes = vec![0u8; 48];
    assert!(set_int(&mut bytes, &uint8, 7));
    assert!(!set_int(&mut bytes, &uint8, 300));
    assert_eq!(get_int(&bytes, &uint8), Some(7)); // untouched
    assert!(set_int(&mut bytes, &uint8, 255));

    assert!(set_int(&mut bytes, &int8, 5));
    assert!(!set_int(&mut bytes, &int8, 128));
    assert_eq!(get_int(&bytes, &int8), Some(5));
    assert!(set_int(&mut bytes, &int8, -128));

    assert!(set_int(&mut bytes, &health, 42));
    assert_eq!(get_int(&bytes, &health), Some(42));
    assert!(!set_float(&mut bytes, &float_value, 1.0e300)); // would saturate f32
    assert!(set_float(&mut bytes, &float_value, 0.5));
    assert_eq!(get_float(&bytes, &float_value), Some(0.5));
}

#[test]
fn field_access_round_trip_covers_kinds() {
    let registry = Registry::new();
    let ty = register_all_kinds(&registry);
    let field = |name: &str| ty.find_field(name).unwrap().clone();
    let mut bytes = vec![0u8; 48];

    assert!(set_bool(&mut bytes, &field("flag"), true));
    assert_eq!(get_bool(&bytes, &field("flag")), Some(true));
    assert!(set_vec3(&mut bytes, &field("pos"), Vec3([1.0, 2.0, 3.0])));
    assert_eq!(get_vec3(&bytes, &field("pos")), Some(Vec3([1.0, 2.0, 3.0])));
    assert!(set_string(&mut bytes, &field("alias"), "whale"));
    assert_eq!(
        get_string(&bytes, &field("alias")).as_deref(),
        Some("whale")
    );
    assert!(!set_string(
        &mut bytes,
        &field("alias"),
        &"x ćwiczenie".repeat(10)
    ));
    // Wrong-kind access is refused, not reinterpreted.
    assert_eq!(get_bool(&bytes, &field("health")), None);
    assert_eq!(get_vec3(&bytes, &field("health")), None);
}

#[test]
fn visit_fields_filters_in_order_and_stops_early() {
    let registry = Registry::new();
    let ty = register_all_kinds(&registry);
    let bytes = vec![0u8; 48];
    let mut names = Vec::new();
    let visited = visit_fields(&ty, &bytes, FieldFlags::None, &mut |_, field, _| {
        names.push(field.name.clone());
        true
    });
    assert_eq!(visited, 7);
    assert_eq!(names[0], "flag");
    assert_eq!(names[6], "alias");

    let mut stopped = Vec::new();
    let visited = visit_fields(&ty, &bytes, FieldFlags::Serialize, &mut |_, field, _| {
        stopped.push(field.name.clone());
        false // stop after the first field, which still counts
    });
    assert_eq!(visited, 1);
    assert_eq!(stopped, vec!["flag".to_string()]);

    // Only health carries Range, so a Range-filtered visit sees exactly one.
    let mut ranged = Vec::new();
    let visited = visit_fields(&ty, &bytes, FieldFlags::Range, &mut |_, field, _| {
        ranged.push(field.name.clone());
        true
    });
    assert_eq!(visited, 1);
    assert_eq!(ranged, vec!["health".to_string()]);
}

#[test]
fn iteration_is_sorted_and_lookup_is_thread_safe() {
    let registry = Registry::new();
    assert!(registry.register_type(all_kinds_builder().build()).ok());
    let types = registry.types();
    assert_eq!(types.len(), 1);
    assert_eq!(types[0].name, "AllKinds");

    let shared = std::sync::Arc::new(registry);
    std::thread::scope(|scope| {
        for _ in 0..4 {
            let registry = &shared;
            scope.spawn(move || {
                for _ in 0..50 {
                    assert!(registry.find_type_by_name("AllKinds").is_some());
                    assert!(!registry.types().is_empty());
                }
            });
        }
    });
}
