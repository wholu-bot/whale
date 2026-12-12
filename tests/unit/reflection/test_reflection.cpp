#include "whale/math/Quat.h"
#include "whale/math/Vec.h"
#include "whale/reflection/FieldAccess.h"
#include "whale/reflection/Reflect.h"
#include "whale/reflection/Reflection.h"
#include "test_framework.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace whale;
using namespace whale::reflection;

namespace {

struct CustomBlob {
    i32 tag = 0;
    f32 weight = 0.0f;
};

enum class TestColor : u8 {
    Red = 1,
    Green = 2,
    Blue = 7,
};

struct BaseThing {
    i32 base_value = 0;

    WHALE_REFLECT(BaseThing, WHALE_FIELD(BaseThing, base_value))
};

struct DerivedThing : BaseThing {
    f32 extra = 0.0f;

    WHALE_REFLECT(DerivedThing, WHALE_BASE(BaseThing), WHALE_FIELD(DerivedThing, extra))
};

// Class is a replacement for the builder's default Struct category.
struct ClassThing {
    i32 value = 0;

    WHALE_REFLECT(ClassThing, WHALE_TYPE_FLAGS(TypeFlags::Class | TypeFlags::Abstract),
                WHALE_FIELD(ClassThing, value))
};

// The explicit-offset escape hatch works without a default constructor.
struct NoDefaultThing {
    i32 value;
    explicit NoDefaultThing(i32 initial) : value(initial) {}

    WHALE_REFLECT(NoDefaultThing, WHALE_FIELD_OFFSET(NoDefaultThing, value, 0))
};

struct AllKinds {
    bool flag = false;
    i8 int8_value = 0;
    i16 int16_value = 0;
    i32 int32_value = 0;
    i64 int64_value = 0;
    u8 uint8_value = 0;
    u16 uint16_value = 0;
    u32 uint32_value = 0;
    u64 uint64_value = 0;
    f32 float_value = 0.0f;
    f64 double_value = 0.0;
    Vec2 vec2_value{};
    Vec3 vec3_value{};
    Vec4 vec4_value{};
    Quat quat_value = Quat::identity();
    Mat4 mat4_value = Mat4::identity();
    std::string text;
    u32 entity = 0;
    u64 asset = 0;
    CustomBlob custom{};
    TestColor color = TestColor::Red;
    i32 numbers[3] = {1, 2, 3};
    i32 health = 100;
    i32 editor_only = 0;

    WHALE_REFLECT(AllKinds, WHALE_TYPE_FLAGS(TypeFlags::Component | TypeFlags::Serializable),
                WHALE_FIELD(AllKinds, flag), WHALE_FIELD(AllKinds, int8_value), WHALE_FIELD(AllKinds, int16_value),
                WHALE_FIELD(AllKinds, int32_value), WHALE_FIELD(AllKinds, int64_value),
                WHALE_FIELD(AllKinds, uint8_value), WHALE_FIELD(AllKinds, uint16_value),
                WHALE_FIELD(AllKinds, uint32_value), WHALE_FIELD(AllKinds, uint64_value),
                WHALE_FIELD(AllKinds, float_value), WHALE_FIELD(AllKinds, double_value),
                WHALE_FIELD(AllKinds, vec2_value), WHALE_FIELD(AllKinds, vec3_value),
                WHALE_FIELD(AllKinds, vec4_value), WHALE_FIELD(AllKinds, quat_value),
                WHALE_FIELD(AllKinds, mat4_value), WHALE_FIELD(AllKinds, text),
                WHALE_FIELD_AS(AllKinds, entity, FieldKind::Entity),
                WHALE_FIELD_AS(AllKinds, asset, FieldKind::Asset), WHALE_FIELD_TYPE(AllKinds, custom, CustomBlob),
                WHALE_FIELD_TYPE(AllKinds, color, TestColor), WHALE_FIELD(AllKinds, numbers),
                WHALE_FIELD(AllKinds, health, FieldFlags::Serialize | FieldFlags::Editor | FieldFlags::Range,
                          0.0, 100.0),
                WHALE_FIELD(AllKinds, editor_only, FieldFlags::Editor | FieldFlags::ReadOnly))
};

} // namespace

WHALE_ENUM(TestColor, WHALE_ENUM_VALUE(TestColor, Red), WHALE_ENUM_VALUE(TestColor, Green),
         WHALE_ENUM_VALUE(TestColor, Blue));

WHALE_REGISTER_TYPE(BaseThing);
WHALE_REGISTER_TYPE(DerivedThing);
WHALE_REGISTER_TYPE(ClassThing);
WHALE_REGISTER_TYPE(NoDefaultThing);
WHALE_REGISTER_TYPE(AllKinds);

namespace {

template<typename T, typename M> usize offset_of(M T::* member) {
    T object{};
    return static_cast<usize>(reinterpret_cast<const std::byte*>(std::addressof(object.*member)) -
                              reinterpret_cast<const std::byte*>(std::addressof(object)));
}

FieldInfo raw_field(std::string name, u32 offset, u32 size, u32 alignment) {
    FieldInfo field;
    field.name = std::move(name);
    field.offset = offset;
    field.size = size;
    field.alignment = alignment;
    field.kind = FieldKind::Int32;
    field.flags = FieldFlags::Serialize;
    return field;
}

struct VisitCounts {
    usize all = 0;
    usize serialized = 0;
    usize editor = 0;
    bool saw_health = false;
};

bool count_field(void* context, const TypeInfo&, const FieldInfo& field, void* data) {
    auto& counts = *static_cast<VisitCounts*>(context);
    ++counts.all;
    if (field.has_flag(FieldFlags::Serialize)) {
        ++counts.serialized;
    }
    if (field.has_flag(FieldFlags::Editor)) {
        ++counts.editor;
    }
    if (field.name == "health" && data != nullptr) {
        counts.saw_health = true;
    }
    return true;
}

bool count_const_field(void* context, const TypeInfo&, const FieldInfo& field, const void* data) {
    auto& counts = *static_cast<VisitCounts*>(context);
    ++counts.all;
    if (field.name == "health" && data != nullptr) {
        counts.saw_health = true;
    }
    return true;
}

} // namespace

TEST_CASE(reflection_registers_type_and_all_field_kinds) {
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);
    CHECK(type->id == hash_type_name("AllKinds"));
    CHECK(registry().find_type(type->id) == type);
    CHECK(type->size == sizeof(AllKinds));
    CHECK(type->alignment == alignof(AllKinds));
    CHECK(type->has_flag(TypeFlags::Component));
    CHECK(type->has_flag(TypeFlags::Serializable));
    CHECK(type->schema_hash == compute_schema_hash(*type));

#define CHECK_MEMBER(member, expected_kind, expected_size, expected_count)                                   \
    do {                                                                                                     \
        const FieldInfo* field = type->find_field(#member);                                                  \
        REQUIRE(field != nullptr);                                                                           \
        CHECK(field->offset == offset_of(&AllKinds::member));                                                \
        CHECK(field->size == (expected_size));                                                               \
        CHECK(field->alignment == alignof(decltype(AllKinds::member)));                                      \
        CHECK(field->element_count == (expected_count));                                                     \
        CHECK(field->kind == (expected_kind));                                                               \
    } while (false)

    CHECK_MEMBER(flag, FieldKind::Bool, sizeof(bool), 1);
    CHECK_MEMBER(int8_value, FieldKind::Int8, sizeof(i8), 1);
    CHECK_MEMBER(int16_value, FieldKind::Int16, sizeof(i16), 1);
    CHECK_MEMBER(int32_value, FieldKind::Int32, sizeof(i32), 1);
    CHECK_MEMBER(int64_value, FieldKind::Int64, sizeof(i64), 1);
    CHECK_MEMBER(uint8_value, FieldKind::UInt8, sizeof(u8), 1);
    CHECK_MEMBER(uint16_value, FieldKind::UInt16, sizeof(u16), 1);
    CHECK_MEMBER(uint32_value, FieldKind::UInt32, sizeof(u32), 1);
    CHECK_MEMBER(uint64_value, FieldKind::UInt64, sizeof(u64), 1);
    CHECK_MEMBER(float_value, FieldKind::Float, sizeof(f32), 1);
    CHECK_MEMBER(double_value, FieldKind::Double, sizeof(f64), 1);
    CHECK_MEMBER(vec2_value, FieldKind::Vec2, sizeof(Vec2), 1);
    CHECK_MEMBER(vec3_value, FieldKind::Vec3, sizeof(Vec3), 1);
    CHECK_MEMBER(vec4_value, FieldKind::Vec4, sizeof(Vec4), 1);
    CHECK_MEMBER(quat_value, FieldKind::Quat, sizeof(Quat), 1);
    CHECK_MEMBER(mat4_value, FieldKind::Mat4, sizeof(Mat4), 1);
    CHECK_MEMBER(text, FieldKind::String, sizeof(std::string), 1);
    CHECK_MEMBER(entity, FieldKind::Entity, sizeof(u32), 1);
    CHECK_MEMBER(asset, FieldKind::Asset, sizeof(u64), 1);
    CHECK_MEMBER(custom, FieldKind::Custom, sizeof(CustomBlob), 1);
    CHECK_MEMBER(color, FieldKind::Enum, sizeof(TestColor), 1);
    CHECK_MEMBER(numbers, FieldKind::Int32, sizeof(i32), 3);
    CHECK_MEMBER(health, FieldKind::Int32, sizeof(i32), 1);
    CHECK_MEMBER(editor_only, FieldKind::Int32, sizeof(i32), 1);

#undef CHECK_MEMBER

    const FieldInfo* health = type->find_field("health");
    REQUIRE(health != nullptr);
    CHECK(health->has_flag(FieldFlags::Serialize));
    CHECK(health->has_flag(FieldFlags::Editor));
    CHECK(health->has_flag(FieldFlags::Range));
    CHECK_NEAR(health->range_min, 0.0, 1.0e-9);
    CHECK_NEAR(health->range_max, 100.0, 1.0e-9);

    const FieldInfo* editor_only = type->find_field("editor_only");
    REQUIRE(editor_only != nullptr);
    CHECK(editor_only->has_flag(FieldFlags::Editor));
    CHECK(editor_only->has_flag(FieldFlags::ReadOnly));
    CHECK(!editor_only->has_flag(FieldFlags::Serialize));

    CHECK(type->find_field("custom")->type_name == "CustomBlob");
    CHECK(type->find_field("color")->type_name == "TestColor");

    const TypeInfo* derived = registry().find_type("DerivedThing");
    REQUIRE(derived != nullptr);
    CHECK(derived->base_name == "BaseThing");
    CHECK(derived->base_id == hash_type_name("BaseThing"));
    const FieldInfo* extra = derived->find_field("extra");
    REQUIRE(extra != nullptr);
    CHECK(extra->offset == offset_of(&DerivedThing::extra));
}

TEST_CASE(reflection_builder_replaces_category_and_accepts_explicit_offsets) {
    const TypeInfo* class_type = registry().find_type("ClassThing");
    REQUIRE(class_type != nullptr);
    CHECK(class_type->has_flag(TypeFlags::Class));
    CHECK(!class_type->has_flag(TypeFlags::Struct));
    CHECK(class_type->has_flag(TypeFlags::Abstract));

    const TypeInfo* no_default = registry().find_type("NoDefaultThing");
    REQUIRE(no_default != nullptr);
    const FieldInfo* value = no_default->find_field("value");
    REQUIRE(value != nullptr);
    CHECK(value->offset == 0);
    CHECK(value->size == sizeof(i32));
}

TEST_CASE(reflection_registers_enum_values) {
    const TypeInfo* type = registry().find_type("TestColor");
    REQUIRE(type != nullptr);
    CHECK(type->is_enum());
    CHECK(type->size == sizeof(TestColor));
    CHECK(type->alignment == alignof(TestColor));
    REQUIRE(type->enumerators.size() == 3);
    CHECK(type->find_enumerator("Red")->value == 1);
    CHECK(type->find_enumerator("Green")->value == 2);
    CHECK(type->find_enumerator("Blue")->value == 7);
    CHECK(registry().find_type(type->id) == type);
}

TEST_CASE(reflection_rejects_duplicates_and_invalid_metadata) {
    TypeInfo duplicate;
    duplicate.name = "AllKinds";
    duplicate.size = 8;
    duplicate.alignment = 4;
    duplicate.flags = TypeFlags::Struct;
    const RegistrationResult duplicate_result = registry().register_type(std::move(duplicate));
    CHECK(duplicate_result.error == RegistrationError::DuplicateType);
    CHECK(!duplicate_result.ok());
    CHECK(duplicate_result.type == nullptr);

    TypeId collision_id = 0x123456789ABCDEF1ull;
    while (registry().find_type(collision_id) != nullptr) {
        ++collision_id;
    }

    TypeInfo collision_a;
    collision_a.name = "__reflection_collision_a";
    collision_a.id = collision_id;
    collision_a.size = 4;
    collision_a.alignment = 4;
    collision_a.flags = TypeFlags::Struct;
    const RegistrationResult collision_a_result = registry().register_type(std::move(collision_a));
    REQUIRE(collision_a_result.ok());

    TypeInfo collision_b;
    collision_b.name = "__reflection_collision_b";
    collision_b.id = collision_id;
    collision_b.size = 4;
    collision_b.alignment = 4;
    collision_b.flags = TypeFlags::Struct;
    const RegistrationResult collision_b_result = registry().register_type(std::move(collision_b));
    CHECK(collision_b_result.error == RegistrationError::TypeIdCollision);

    TypeInfo bad_name;
    bad_name.size = 4;
    bad_name.alignment = 4;
    bad_name.flags = TypeFlags::Struct;
    CHECK(registry().register_type(std::move(bad_name)).error == RegistrationError::InvalidName);

    TypeInfo bad_fields;
    bad_fields.name = "__reflection_bad_fields";
    bad_fields.size = 8;
    bad_fields.alignment = 4;
    bad_fields.flags = TypeFlags::Struct;
    bad_fields.fields.push_back(raw_field("value", 0, 4, 4));
    bad_fields.fields.push_back(raw_field("value", 4, 4, 4));
    CHECK(registry().register_type(std::move(bad_fields)).error == RegistrationError::DuplicateField);

    TypeInfo outside;
    outside.name = "__reflection_outside";
    outside.size = 8;
    outside.alignment = 4;
    outside.flags = TypeFlags::Struct;
    outside.fields.push_back(raw_field("value", 8, 4, 4));
    CHECK(registry().register_type(std::move(outside)).error == RegistrationError::InvalidField);

    TypeInfo bad_range;
    bad_range.name = "__reflection_bad_range";
    bad_range.size = 4;
    bad_range.alignment = 4;
    bad_range.flags = TypeFlags::Struct;
    FieldInfo ranged = raw_field("value", 0, 4, 4);
    ranged.kind = FieldKind::Float;
    ranged.flags = FieldFlags::Range;
    ranged.range_min = 10.0;
    ranged.range_max = 0.0;
    bad_range.fields.push_back(std::move(ranged));
    CHECK(registry().register_type(std::move(bad_range)).error == RegistrationError::InvalidRange);

    TypeInfo bad_enum;
    bad_enum.name = "__reflection_bad_enum";
    bad_enum.size = 3;
    bad_enum.alignment = 1;
    bad_enum.flags = TypeFlags::Enum;
    CHECK(registry().register_type(std::move(bad_enum)).error == RegistrationError::InvalidEnum);
}

TEST_CASE(reflection_duplicate_registration_is_idempotent) {
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);

    const usize before = registry().type_count();
    for (int iteration = 0; iteration < 128; ++iteration) {
        TypeInfo copy = *type;
        const RegistrationResult result = registry().register_type(std::move(copy));
        CHECK(result.ok());
        CHECK(result.type == type);
    }
    CHECK(registry().type_count() == before);
}

TEST_CASE(reflection_type_iteration_is_deterministic) {
    const std::vector<const TypeInfo*> first = registry().types();
    const std::vector<const TypeInfo*> second = registry().types();
    REQUIRE(first.size() == second.size());
    CHECK(!first.empty());
    CHECK(std::is_sorted(first.begin(), first.end(), [](const TypeInfo* left, const TypeInfo* right) {
        return left->name < right->name;
    }));
    for (usize index = 0; index < first.size(); ++index) {
        CHECK(first[index] == second[index]);
    }
}

TEST_CASE(reflection_lookup_is_thread_safe) {
    constexpr int thread_count = 8;
    constexpr int iterations = 2000;
    std::atomic<int> failures{0};
    std::vector<std::thread> threads;
    threads.reserve(thread_count);

    for (int thread_index = 0; thread_index < thread_count; ++thread_index) {
        threads.emplace_back([&failures] {
            for (int iteration = 0; iteration < iterations; ++iteration) {
                const TypeInfo* by_name = registry().find_type("AllKinds");
                const TypeInfo* by_id = registry().find_type(hash_type_name("AllKinds"));
                if (by_name == nullptr || by_name != by_id) {
                    ++failures;
                }
            }
            if (registry().type_count() == 0 || registry().types().empty()) {
                ++failures;
            }
        });
    }

    for (std::thread& thread : threads) {
        thread.join();
    }
    CHECK(failures.load() == 0);
}

TEST_CASE(reflection_registration_is_thread_safe) {
    constexpr int thread_count = 8;
    std::atomic<int> failures{0};
    std::vector<std::thread> threads;
    threads.reserve(thread_count);

    for (int thread_index = 0; thread_index < thread_count; ++thread_index) {
        threads.emplace_back([thread_index, &failures] {
            TypeInfo type;
            type.name = std::string("__reflection_concurrent_") + std::to_string(thread_index);
            type.size = 4;
            type.alignment = 4;
            type.flags = TypeFlags::Struct;
            const RegistrationResult result = registry().register_type(std::move(type));
            if (!result.ok()) {
                ++failures;
            }
        });
    }

    for (std::thread& thread : threads) {
        thread.join();
    }
    CHECK(failures.load() == 0);

    for (int thread_index = 0; thread_index < thread_count; ++thread_index) {
        const std::string name = std::string("__reflection_concurrent_") + std::to_string(thread_index);
        CHECK(registry().find_type(name) != nullptr);
    }
}

TEST_CASE(reflection_setters_reject_a_value_that_does_not_fit) {
    // A reflection setter is a public boundary for property panels, automation
    // bindings and serializer tables. Narrowing silently used to store 300 as 44 in
    // a u8 and -1 as 4294967295 in a u32, so the panel reported a value nobody
    // authored. Out-of-range input is refused and the member keeps its old value.
    AllKinds value;
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);
    const FieldInfo* int8_value = type->find_field("int8_value");
    const FieldInfo* uint8_value = type->find_field("uint8_value");
    const FieldInfo* uint16_value = type->find_field("uint16_value");
    const FieldInfo* int32_value = type->find_field("int32_value");
    const FieldInfo* uint32_value = type->find_field("uint32_value");
    const FieldInfo* uint64_value = type->find_field("uint64_value");
    const FieldInfo* float_value = type->find_field("float_value");
    REQUIRE(int8_value != nullptr);
    REQUIRE(uint8_value != nullptr);
    REQUIRE(uint16_value != nullptr);
    REQUIRE(int32_value != nullptr);
    REQUIRE(uint32_value != nullptr);
    REQUIRE(uint64_value != nullptr);
    REQUIRE(float_value != nullptr);

    value.uint8_value = 7u;
    CHECK(!set_int(&value, *uint8_value, 300));      // 300 does not fit a u8
    CHECK(value.uint8_value == 7u);                  // untouched
    CHECK(set_int(&value, *uint8_value, 255));       // the boundary itself fits
    CHECK(value.uint8_value == 255u);

    value.uint32_value = 11u;
    CHECK(!set_int(&value, *uint32_value, -1));      // no wrap to 4294967295
    CHECK(value.uint32_value == 11u);
    CHECK(set_int(&value, *uint32_value, 0));
    CHECK(value.uint32_value == 0u);

    value.int8_value = 5;
    CHECK(!set_int(&value, *int8_value, 128));
    CHECK(value.int8_value == 5);
    CHECK(set_int(&value, *int8_value, -128));
    CHECK(value.int8_value == -128);

    value.uint16_value = 65535u;
    CHECK(!set_uint64(&value, *uint16_value, 65536ull));
    CHECK(value.uint16_value == 65535u);
    CHECK(set_uint64(&value, *uint16_value, 65535ull));

    value.int32_value = 3;
    CHECK(!set_uint64(&value, *int32_value, 0x80000000ull)); // INT32_MAX + 1
    CHECK(value.int32_value == 3);

    value.uint64_value = 9u;
    CHECK(!set_int(&value, *uint64_value, -2));
    CHECK(value.uint64_value == 9u);
    CHECK(set_int(&value, *uint64_value, 0));
    CHECK(value.uint64_value == 0u);
    CHECK(set_uint64(&value, *uint64_value, 0xFFFFFFFFFFFFFFFFull)); // u64 -> u64 fits

    // A finite f64 beyond the f32 range saturates to infinity: refuse it too.
    value.float_value = 2.5f;
    CHECK(!set_float(&value, *float_value, 1.0e300));
    CHECK(value.float_value == 2.5f);
    CHECK(set_float(&value, *float_value, 0.5));
    CHECK(value.float_value == 0.5f);
    CHECK(set_float(&value, *float_value, std::numeric_limits<f64>::infinity()));
}

TEST_CASE(reflection_field_access_round_trip) {
    AllKinds value;
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);

    const FieldInfo* flag = type->find_field("flag");
    const FieldInfo* health = type->find_field("health");
    const FieldInfo* float_value = type->find_field("float_value");
    const FieldInfo* vec3_value = type->find_field("vec3_value");
    const FieldInfo* quat_value = type->find_field("quat_value");
    const FieldInfo* text = type->find_field("text");
    const FieldInfo* entity = type->find_field("entity");
    const FieldInfo* asset = type->find_field("asset");
    const FieldInfo* custom = type->find_field("custom");
    const FieldInfo* color = type->find_field("color");
    const FieldInfo* numbers = type->find_field("numbers");
    REQUIRE(flag != nullptr);
    REQUIRE(health != nullptr);
    REQUIRE(float_value != nullptr);
    REQUIRE(vec3_value != nullptr);
    REQUIRE(quat_value != nullptr);
    REQUIRE(text != nullptr);
    REQUIRE(entity != nullptr);
    REQUIRE(asset != nullptr);
    REQUIRE(custom != nullptr);
    REQUIRE(color != nullptr);
    REQUIRE(numbers != nullptr);

    bool bool_value = true;
    CHECK(get_bool(&value, *flag, bool_value));
    CHECK(!bool_value);
    CHECK(set_bool(&value, *flag, true));
    CHECK(get_bool(&value, *flag, bool_value));
    CHECK(bool_value);

    i64 int_value = 0;
    CHECK(set_int(&value, *health, 42));
    CHECK(get_int(&value, *health, int_value));
    CHECK(int_value == 42);
    CHECK(!get_bool(&value, *health, bool_value));

    f64 float_result = 0.0;
    CHECK(set_float(&value, *float_value, 1.5));
    CHECK(get_float(&value, *float_value, float_result));
    CHECK_NEAR(float_result, 1.5, 1.0e-6);

    CHECK(set_vec3(&value, *vec3_value, Vec3{1.0f, 2.0f, 3.0f}));
    Vec3 vec3_result{};
    CHECK(get_vec3(&value, *vec3_value, vec3_result));
    CHECK_NEAR(vec3_result.x, 1.0, 1.0e-6);
    CHECK_NEAR(vec3_result.y, 2.0, 1.0e-6);
    CHECK_NEAR(vec3_result.z, 3.0, 1.0e-6);

    const Quat expected_quat = Quat::from_axis_angle(Vec3::unit_y(), 0.75f);
    CHECK(set_quat(&value, *quat_value, expected_quat));
    Quat quat_result{};
    CHECK(get_quat(&value, *quat_value, quat_result));
    CHECK_NEAR(quat_result.x, expected_quat.x, 1.0e-6);
    CHECK_NEAR(quat_result.y, expected_quat.y, 1.0e-6);
    CHECK_NEAR(quat_result.z, expected_quat.z, 1.0e-6);
    CHECK_NEAR(quat_result.w, expected_quat.w, 1.0e-6);

    CHECK(set_string(&value, *text, "hello reflection"));
    std::string text_result;
    CHECK(get_string(&value, *text, text_result));
    CHECK(text_result == "hello reflection");

    CHECK(set_uint64(&value, *entity, 12345));
    u64 uint_result = 0;
    CHECK(get_uint64(&value, *entity, uint_result));
    CHECK(uint_result == 12345);

    CHECK(set_uint64(&value, *asset, 0xABCDEF0123456789ull));
    CHECK(get_uint64(&value, *asset, uint_result));
    CHECK(uint_result == 0xABCDEF0123456789ull);

    CHECK(set_uint64(&value, *color, 7));
    CHECK(get_uint64(&value, *color, uint_result));
    CHECK(uint_result == 7);

    auto* custom_pointer = static_cast<CustomBlob*>(field_address(&value, *custom));
    REQUIRE(custom_pointer != nullptr);
    CHECK(custom_pointer == &value.custom);
    custom_pointer->tag = 99;
    CHECK(value.custom.tag == 99);

    const auto* number_pointer = static_cast<const i32*>(field_address(&value, *numbers));
    REQUIRE(number_pointer != nullptr);
    CHECK(number_pointer[0] == 1);
    CHECK(number_pointer[1] == 2);
    CHECK(number_pointer[2] == 3);

    CHECK(!get_bool(nullptr, *flag, bool_value));
    CHECK(!get_bool(&value, *health, bool_value));
}

TEST_CASE(reflection_field_access_rejects_size_mismatch) {
    // FieldAccess is also a public boundary for hand-written serializer tables and generated
    // mirrors, not only for descriptors produced by TypeBuilder. A descriptor whose size
    // disagrees with its kind must be rejected; otherwise the accessor reads or writes past the
    // member it names.
    alignas(8) std::array<u8, 16> object{};
    object.fill(0x5a);

    FieldInfo field = raw_field("value", 0, 1, 1);
    field.kind = FieldKind::Int32;
    i64 int_value = 0;
    CHECK(!get_int(object.data(), field, int_value));
    CHECK(!set_int(object.data(), field, 0x7fffffff));

    field.kind = FieldKind::UInt64;
    field.size = 1;
    u64 uint_value = 0;
    CHECK(!get_uint64(object.data(), field, uint_value));
    CHECK(!set_uint64(object.data(), field, 0xFFFFFFFFFFFFFFFFull));

    field.kind = FieldKind::Float;
    field.size = 1;
    f64 float_value = 0.0;
    CHECK(!get_float(object.data(), field, float_value));
    CHECK(!set_float(object.data(), field, 1.0));

    for (const u8 byte : object) {
        CHECK(byte == 0x5a);
    }

    // The well-formed sizes still work through the same descriptor type.
    field.kind = FieldKind::UInt32;
    field.size = 4;
    CHECK(set_uint64(object.data(), field, 0x11223344u));
    CHECK(get_int(object.data(), field, int_value));
    CHECK(int_value == 0x11223344);
}

TEST_CASE(reflection_kind_predicates_cover_every_field_kind) {
    // Exhaustive table over FieldKind (Reflection.h): is_integer_kind covers
    // the eight fixed-width integer kinds, is_signed_integer_kind only the
    // signed four, and is_float_kind only Float/Double. Everything else -
    // including Auto, Bool, the vector/matrix kinds, String, Entity, Asset,
    // Enum and Custom - is in none of them. Note in particular that Enum,
    // Entity and Asset are NOT integer kinds here even though get_int /
    // get_uint64 accept some of them (FieldAccess.cpp:10-33).
    struct KindExpectation {
        FieldKind kind;
        bool integer;
        bool signed_integer;
        bool floating;
    };
    constexpr KindExpectation expectations[] = {
        {FieldKind::Auto, false, false, false},   {FieldKind::Bool, false, false, false},
        {FieldKind::Int8, true, true, false},     {FieldKind::Int16, true, true, false},
        {FieldKind::Int32, true, true, false},    {FieldKind::Int64, true, true, false},
        {FieldKind::UInt8, true, false, false},   {FieldKind::UInt16, true, false, false},
        {FieldKind::UInt32, true, false, false},  {FieldKind::UInt64, true, false, false},
        {FieldKind::Float, false, false, true},   {FieldKind::Double, false, false, true},
        {FieldKind::Vec2, false, false, false},   {FieldKind::Vec3, false, false, false},
        {FieldKind::Vec4, false, false, false},   {FieldKind::Quat, false, false, false},
        {FieldKind::Mat4, false, false, false},   {FieldKind::String, false, false, false},
        {FieldKind::Entity, false, false, false}, {FieldKind::Asset, false, false, false},
        {FieldKind::Enum, false, false, false},   {FieldKind::Custom, false, false, false},
    };
    for (const KindExpectation& expectation : expectations) {
        CHECK(is_integer_kind(expectation.kind) == expectation.integer);
        CHECK(is_signed_integer_kind(expectation.kind) == expectation.signed_integer);
        CHECK(is_float_kind(expectation.kind) == expectation.floating);
    }

    // FieldKind is a u8 enum, so out-of-domain values can be formed by cast;
    // the predicates fall through to false for every one of them.
    for (const unsigned raw : {22u, 23u, 100u, 255u}) {
        const FieldKind kind = static_cast<FieldKind>(static_cast<u8>(raw));
        CHECK(!is_integer_kind(kind));
        CHECK(!is_signed_integer_kind(kind));
        CHECK(!is_float_kind(kind));
    }

    // The signed kinds are a subset of the integer kinds and the float kinds
    // are disjoint from both, over the whole u8 domain.
    for (unsigned raw = 0; raw <= 255u; ++raw) {
        const FieldKind kind = static_cast<FieldKind>(static_cast<u8>(raw));
        CHECK(!is_signed_integer_kind(kind) || is_integer_kind(kind));
        CHECK(!(is_float_kind(kind) && is_integer_kind(kind)));
    }

    // The same answers through the AllKinds fixture descriptors.
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);
    const FieldInfo* health = type->find_field("health");
    const FieldInfo* int8_value = type->find_field("int8_value");
    const FieldInfo* uint8_value = type->find_field("uint8_value");
    const FieldInfo* float_value = type->find_field("float_value");
    const FieldInfo* double_value = type->find_field("double_value");
    const FieldInfo* entity = type->find_field("entity");
    const FieldInfo* asset = type->find_field("asset");
    const FieldInfo* color = type->find_field("color");
    const FieldInfo* vec2_value = type->find_field("vec2_value");
    REQUIRE(health != nullptr);
    REQUIRE(int8_value != nullptr);
    REQUIRE(uint8_value != nullptr);
    REQUIRE(float_value != nullptr);
    REQUIRE(double_value != nullptr);
    REQUIRE(entity != nullptr);
    REQUIRE(asset != nullptr);
    REQUIRE(color != nullptr);
    REQUIRE(vec2_value != nullptr);
    CHECK(is_integer_kind(health->kind));
    CHECK(is_integer_kind(int8_value->kind));
    CHECK(is_signed_integer_kind(int8_value->kind));
    CHECK(is_integer_kind(uint8_value->kind));
    CHECK(!is_signed_integer_kind(uint8_value->kind));
    CHECK(is_float_kind(float_value->kind));
    CHECK(is_float_kind(double_value->kind));
    CHECK(!is_integer_kind(entity->kind));
    CHECK(!is_integer_kind(asset->kind));
    CHECK(!is_integer_kind(color->kind));
    CHECK(!is_integer_kind(vec2_value->kind));
    CHECK(!is_float_kind(vec2_value->kind));
}

TEST_CASE(reflection_vec2_vec4_mat4_round_trip) {
    // get/set_vec2, get/set_vec4 and get/set_mat4 are the typed siblings of
    // get/set_vec3: get_typed/set_typed (FieldAccess.cpp) check kind and
    // element size, then memcpy sizeof(T) bytes at field.offset. Unlike
    // set_float there is no finiteness rejection, so NaN and infinities
    // round-trip bit-exactly.
    AllKinds value;
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);
    const FieldInfo* vec2_value = type->find_field("vec2_value");
    const FieldInfo* vec4_value = type->find_field("vec4_value");
    const FieldInfo* mat4_value = type->find_field("mat4_value");
    REQUIRE(vec2_value != nullptr);
    REQUIRE(vec4_value != nullptr);
    REQUIRE(mat4_value != nullptr);

    // Sentinels in the neighbouring members: a write to one field must not
    // bleed into the next.
    const Vec4 vec4_sentinel{-9.0f, -8.0f, -7.0f, -6.0f};
    Mat4 mat4_sentinel{};
    for (usize index = 0; index < 16; ++index) {
        mat4_sentinel.m[index] = static_cast<f32>(index) + 100.0f;
    }
    value.vec4_value = vec4_sentinel;
    value.mat4_value = mat4_sentinel;

    CHECK(set_vec2(&value, *vec2_value, Vec2{-1.25f, 3.5f}));
    CHECK(value.vec2_value.x == -1.25f);
    CHECK(value.vec2_value.y == 3.5f);
    Vec2 vec2_result{};
    CHECK(get_vec2(&value, *vec2_value, vec2_result));
    CHECK(vec2_result.x == -1.25f);
    CHECK(vec2_result.y == 3.5f);
    CHECK(static_cast<Vec2*>(field_address(&value, *vec2_value)) == &value.vec2_value);
    CHECK(std::memcmp(&value.vec4_value, &vec4_sentinel, sizeof(Vec4)) == 0);
    CHECK(std::memcmp(&value.mat4_value, &mat4_sentinel, sizeof(Mat4)) == 0);

    const Vec2 vec2_keep = value.vec2_value;
    const Vec4 expected_vec4{1.5f, -2.25f, 3.75f, -4.125f};
    CHECK(set_vec4(&value, *vec4_value, expected_vec4));
    CHECK(std::memcmp(&value.vec4_value, &expected_vec4, sizeof(Vec4)) == 0);
    Vec4 vec4_result{};
    CHECK(get_vec4(&value, *vec4_value, vec4_result));
    CHECK(std::memcmp(&vec4_result, &expected_vec4, sizeof(Vec4)) == 0);
    CHECK(static_cast<Vec4*>(field_address(&value, *vec4_value)) == &value.vec4_value);
    CHECK(std::memcmp(&value.vec2_value, &vec2_keep, sizeof(Vec2)) == 0);
    CHECK(std::memcmp(&value.mat4_value, &mat4_sentinel, sizeof(Mat4)) == 0);

    // Sixteen distinct elements catch a transposed or off-by-one copy.
    Mat4 expected_mat4{};
    for (usize index = 0; index < 16; ++index) {
        expected_mat4.m[index] = static_cast<f32>(index) * 0.5f - 3.0f;
    }
    CHECK(set_mat4(&value, *mat4_value, expected_mat4));
    for (usize index = 0; index < 16; ++index) {
        CHECK(value.mat4_value.m[index] == expected_mat4.m[index]);
    }
    Mat4 mat4_result{};
    CHECK(get_mat4(&value, *mat4_value, mat4_result));
    CHECK(std::memcmp(&mat4_result, &expected_mat4, sizeof(Mat4)) == 0);
    CHECK(static_cast<Mat4*>(field_address(&value, *mat4_value)) == &value.mat4_value);

    // Zero and identity overwrite cleanly in the other direction.
    CHECK(set_vec2(&value, *vec2_value, Vec2{}));
    CHECK(get_vec2(&value, *vec2_value, vec2_result));
    CHECK(vec2_result.x == 0.0f);
    CHECK(vec2_result.y == 0.0f);
    const Mat4 identity = Mat4::identity();
    CHECK(set_mat4(&value, *mat4_value, identity));
    CHECK(get_mat4(&value, *mat4_value, mat4_result));
    CHECK(std::memcmp(&mat4_result, &identity, sizeof(Mat4)) == 0);

    // Non-finite components are stored verbatim: these memcpy accessors
    // never inspect the float values (contrast set_float's saturation guard).
    const f32 nan = std::numeric_limits<f32>::quiet_NaN();
    const f32 inf = std::numeric_limits<f32>::infinity();

    const Vec2 nonfinite_vec2{nan, inf};
    CHECK(set_vec2(&value, *vec2_value, nonfinite_vec2));
    CHECK(get_vec2(&value, *vec2_value, vec2_result));
    CHECK(std::isnan(vec2_result.x));
    CHECK(std::isinf(vec2_result.y));
    CHECK(vec2_result.y > 0.0f);
    CHECK(std::memcmp(&vec2_result, &nonfinite_vec2, sizeof(Vec2)) == 0);

    const Vec4 nonfinite_vec4{-inf, nan, inf, -0.0f};
    CHECK(set_vec4(&value, *vec4_value, nonfinite_vec4));
    CHECK(get_vec4(&value, *vec4_value, vec4_result));
    CHECK(std::isinf(vec4_result.x));
    CHECK(vec4_result.x < 0.0f);
    CHECK(std::isnan(vec4_result.y));
    CHECK(std::isinf(vec4_result.z));
    CHECK(std::signbit(vec4_result.w));
    CHECK(std::memcmp(&vec4_result, &nonfinite_vec4, sizeof(Vec4)) == 0);

    Mat4 nonfinite_mat4 = Mat4::identity();
    nonfinite_mat4.m[0] = nan;
    nonfinite_mat4.m[5] = -inf;
    nonfinite_mat4.m[10] = -0.0f;
    nonfinite_mat4.m[15] = inf;
    CHECK(set_mat4(&value, *mat4_value, nonfinite_mat4));
    CHECK(get_mat4(&value, *mat4_value, mat4_result));
    CHECK(std::isnan(mat4_result.m[0]));
    CHECK(std::isinf(mat4_result.m[5]));
    CHECK(mat4_result.m[5] < 0.0f);
    CHECK(std::signbit(mat4_result.m[10]));
    CHECK(std::isinf(mat4_result.m[15]));
    CHECK(std::memcmp(&mat4_result, &nonfinite_mat4, sizeof(Mat4)) == 0);

    // Finite extremes round-trip too.
    const Vec2 extremes{std::numeric_limits<f32>::max(), std::numeric_limits<f32>::lowest()};
    CHECK(set_vec2(&value, *vec2_value, extremes));
    CHECK(get_vec2(&value, *vec2_value, vec2_result));
    CHECK(std::memcmp(&vec2_result, &extremes, sizeof(Vec2)) == 0);
}

TEST_CASE(reflection_vec_mat_accessors_reject_wrong_kind_and_size) {
    // The documented contract (FieldAccess.h generic-access note) is that a
    // kind or element-size mismatch returns false before any byte is touched:
    // neither the object through a setter nor the out-parameter through a
    // getter changes. Same-size wrong kinds (Quat vs Vec4, both 16 bytes)
    // isolate the kind check from the size check.
    AllKinds value;
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);
    const FieldInfo* vec2_value = type->find_field("vec2_value");
    const FieldInfo* vec3_value = type->find_field("vec3_value");
    const FieldInfo* vec4_value = type->find_field("vec4_value");
    const FieldInfo* quat_value = type->find_field("quat_value");
    const FieldInfo* mat4_value = type->find_field("mat4_value");
    REQUIRE(vec2_value != nullptr);
    REQUIRE(vec3_value != nullptr);
    REQUIRE(vec4_value != nullptr);
    REQUIRE(quat_value != nullptr);
    REQUIRE(mat4_value != nullptr);

    const Vec2 vec2_sentinel{11.0f, 12.0f};
    const Vec3 vec3_sentinel{13.0f, 14.0f, 15.0f};
    const Vec4 vec4_sentinel{16.0f, 17.0f, 18.0f, 19.0f};
    const Quat quat_sentinel{0.25f, -0.5f, 0.75f, -1.0f};
    Mat4 mat4_sentinel{};
    for (usize index = 0; index < 16; ++index) {
        mat4_sentinel.m[index] = static_cast<f32>(index) + 1.0f;
    }
    value.vec2_value = vec2_sentinel;
    value.vec3_value = vec3_sentinel;
    value.vec4_value = vec4_sentinel;
    value.quat_value = quat_sentinel;
    value.mat4_value = mat4_sentinel;

    Vec2 out_vec2{777.0f, 888.0f};
    Vec4 out_vec4{777.0f, 888.0f, 999.0f, 111.0f};
    Mat4 out_mat4{};
    for (usize index = 0; index < 16; ++index) {
        out_mat4.m[index] = static_cast<f32>(index) + 555.0f;
    }
    const Vec2 out_vec2_before = out_vec2;
    const Vec4 out_vec4_before = out_vec4;
    const Mat4 out_mat4_before = out_mat4;

    // Wrong kind through the fixture descriptors (getters leave out alone).
    CHECK(!get_vec2(&value, *vec4_value, out_vec2));
    CHECK(!get_vec2(&value, *vec3_value, out_vec2));
    CHECK(!get_vec2(&value, *quat_value, out_vec2));
    CHECK(!get_vec2(&value, *mat4_value, out_vec2));
    CHECK(!get_vec4(&value, *vec2_value, out_vec4));
    CHECK(!get_vec4(&value, *quat_value, out_vec4));
    CHECK(!get_vec4(&value, *mat4_value, out_vec4));
    CHECK(!get_mat4(&value, *vec2_value, out_mat4));
    CHECK(!get_mat4(&value, *vec4_value, out_mat4));
    CHECK(!get_mat4(&value, *quat_value, out_mat4));

    // Wrong kind through the fixture descriptors (setters leave object alone).
    CHECK(!set_vec2(&value, *vec4_value, Vec2{1.0f, 2.0f}));
    CHECK(!set_vec2(&value, *vec3_value, Vec2{1.0f, 2.0f}));
    CHECK(!set_vec2(&value, *quat_value, Vec2{1.0f, 2.0f}));
    CHECK(!set_vec2(&value, *mat4_value, Vec2{1.0f, 2.0f}));
    CHECK(!set_vec4(&value, *vec2_value, Vec4{1.0f, 2.0f, 3.0f, 4.0f}));
    CHECK(!set_vec4(&value, *quat_value, Vec4{1.0f, 2.0f, 3.0f, 4.0f}));
    CHECK(!set_vec4(&value, *mat4_value, Vec4{1.0f, 2.0f, 3.0f, 4.0f}));
    CHECK(!set_mat4(&value, *vec2_value, Mat4::identity()));
    CHECK(!set_mat4(&value, *vec4_value, Mat4::identity()));
    CHECK(!set_mat4(&value, *quat_value, Mat4::identity()));

    CHECK(std::memcmp(&value.vec2_value, &vec2_sentinel, sizeof(Vec2)) == 0);
    CHECK(std::memcmp(&value.vec3_value, &vec3_sentinel, sizeof(Vec3)) == 0);
    CHECK(std::memcmp(&value.vec4_value, &vec4_sentinel, sizeof(Vec4)) == 0);
    CHECK(std::memcmp(&value.quat_value, &quat_sentinel, sizeof(Quat)) == 0);
    CHECK(std::memcmp(&value.mat4_value, &mat4_sentinel, sizeof(Mat4)) == 0);
    CHECK(std::memcmp(&out_vec2, &out_vec2_before, sizeof(Vec2)) == 0);
    CHECK(std::memcmp(&out_vec4, &out_vec4_before, sizeof(Vec4)) == 0);
    CHECK(std::memcmp(&out_mat4, &out_mat4_before, sizeof(Mat4)) == 0);

    // Null object: every accessor refuses and the out-parameter is untouched.
    CHECK(!get_vec2(nullptr, *vec2_value, out_vec2));
    CHECK(!set_vec2(nullptr, *vec2_value, Vec2{1.0f, 2.0f}));
    CHECK(!get_vec4(nullptr, *vec4_value, out_vec4));
    CHECK(!set_vec4(nullptr, *vec4_value, Vec4{1.0f, 2.0f, 3.0f, 4.0f}));
    CHECK(!get_mat4(nullptr, *mat4_value, out_mat4));
    CHECK(!set_mat4(nullptr, *mat4_value, Mat4::identity()));
    CHECK(std::memcmp(&out_vec2, &out_vec2_before, sizeof(Vec2)) == 0);
    CHECK(std::memcmp(&out_vec4, &out_vec4_before, sizeof(Vec4)) == 0);
    CHECK(std::memcmp(&out_mat4, &out_mat4_before, sizeof(Mat4)) == 0);

    // Correct kind with a wrong declared element size on a raw buffer, plus
    // wrong kind at a size that would be right for the accessor. The 0xA5
    // sentinel must survive all of it byte for byte.
    alignas(16) std::array<u8, 64> object{};
    object.fill(0xA5);
    const std::array<u8, 64> untouched = object;

    FieldInfo field = raw_field("value", 0, 4, 4);
    field.kind = FieldKind::Vec2;
    CHECK(!get_vec2(object.data(), field, out_vec2));
    CHECK(!set_vec2(object.data(), field, Vec2{1.0f, 2.0f}));
    field.size = 12;
    CHECK(!get_vec2(object.data(), field, out_vec2));
    CHECK(!set_vec2(object.data(), field, Vec2{1.0f, 2.0f}));
    field.size = 0;
    CHECK(!get_vec2(object.data(), field, out_vec2));
    CHECK(!set_vec2(object.data(), field, Vec2{1.0f, 2.0f}));

    field.kind = FieldKind::Vec4;
    field.size = 8;
    CHECK(!get_vec4(object.data(), field, out_vec4));
    CHECK(!set_vec4(object.data(), field, Vec4{1.0f, 2.0f, 3.0f, 4.0f}));
    field.size = 12;
    CHECK(!get_vec4(object.data(), field, out_vec4));
    CHECK(!set_vec4(object.data(), field, Vec4{1.0f, 2.0f, 3.0f, 4.0f}));
    field.size = 64;
    CHECK(!get_vec4(object.data(), field, out_vec4));
    CHECK(!set_vec4(object.data(), field, Vec4{1.0f, 2.0f, 3.0f, 4.0f}));
    field.kind = FieldKind::Quat;
    field.size = 16;
    CHECK(!get_vec4(object.data(), field, out_vec4));
    CHECK(!set_vec4(object.data(), field, Vec4{1.0f, 2.0f, 3.0f, 4.0f}));

    field.kind = FieldKind::Mat4;
    field.size = 16;
    CHECK(!get_mat4(object.data(), field, out_mat4));
    CHECK(!set_mat4(object.data(), field, Mat4::identity()));
    field.size = 32;
    CHECK(!get_mat4(object.data(), field, out_mat4));
    CHECK(!set_mat4(object.data(), field, Mat4::identity()));
    field.size = 63;
    CHECK(!get_mat4(object.data(), field, out_mat4));
    CHECK(!set_mat4(object.data(), field, Mat4::identity()));
    field.size = 0;
    CHECK(!get_mat4(object.data(), field, out_mat4));
    CHECK(!set_mat4(object.data(), field, Mat4::identity()));

    CHECK(std::memcmp(object.data(), untouched.data(), object.size()) == 0);
    CHECK(std::memcmp(&out_vec2, &out_vec2_before, sizeof(Vec2)) == 0);
    CHECK(std::memcmp(&out_vec4, &out_vec4_before, sizeof(Vec4)) == 0);
    CHECK(std::memcmp(&out_mat4, &out_mat4_before, sizeof(Mat4)) == 0);

    // Positive control on the same raw-descriptor shape: a correct kind and
    // size at a nonzero offset reads and writes exactly that window.
    alignas(16) std::array<u8, 80> shifted{};
    shifted.fill(0x3C);
    FieldInfo vec2_at_16 = raw_field("value", 16, 8, 4);
    vec2_at_16.kind = FieldKind::Vec2;
    const Vec2 shifted_vec2{6.5f, -7.5f};
    CHECK(set_vec2(shifted.data(), vec2_at_16, shifted_vec2));
    Vec2 shifted_out{};
    CHECK(get_vec2(shifted.data(), vec2_at_16, shifted_out));
    CHECK(std::memcmp(&shifted_out, &shifted_vec2, sizeof(Vec2)) == 0);
    CHECK(std::memcmp(shifted.data() + 16, &shifted_vec2, sizeof(Vec2)) == 0);
    for (usize index = 0; index < 16; ++index) {
        CHECK(shifted[index] == 0x3C);
    }
    for (usize index = 24; index < shifted.size(); ++index) {
        CHECK(shifted[index] == 0x3C);
    }

    FieldInfo mat4_at_16 = raw_field("value", 16, 64, 4);
    mat4_at_16.kind = FieldKind::Mat4;
    Mat4 shifted_mat4{};
    for (usize index = 0; index < 16; ++index) {
        shifted_mat4.m[index] = static_cast<f32>(index) * -0.25f;
    }
    CHECK(set_mat4(shifted.data(), mat4_at_16, shifted_mat4));
    Mat4 shifted_mat4_out{};
    CHECK(get_mat4(shifted.data(), mat4_at_16, shifted_mat4_out));
    CHECK(std::memcmp(&shifted_mat4_out, &shifted_mat4, sizeof(Mat4)) == 0);
    CHECK(std::memcmp(shifted.data() + 16, &shifted_mat4, sizeof(Mat4)) == 0);
    for (usize index = 0; index < 16; ++index) {
        CHECK(shifted[index] == 0x3C);
    }
}

TEST_CASE(reflection_field_iteration_hooks) {
    AllKinds value;
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);

    VisitCounts all_counts;
    const usize all_visited = visit_fields(*type, &value, &all_counts, count_field);
    CHECK(all_visited == type->fields.size());
    CHECK(all_counts.all == type->fields.size());
    CHECK(all_counts.saw_health);

    usize expected_serialized = 0;
    usize expected_editor = 0;
    for (const FieldInfo& field : type->fields) {
        if (field.has_flag(FieldFlags::Serialize)) {
            ++expected_serialized;
        }
        if (field.has_flag(FieldFlags::Editor)) {
            ++expected_editor;
        }
    }
    CHECK(all_counts.serialized == expected_serialized);
    CHECK(all_counts.editor == expected_editor);

    VisitCounts serialized_counts;
    const usize serialized_visited =
        visit_fields(*type, &value, &serialized_counts, count_field, FieldFlags::Serialize);
    CHECK(serialized_visited == expected_serialized);
    CHECK(serialized_counts.serialized == expected_serialized);

    VisitCounts editor_counts;
    const usize editor_visited = visit_fields(*type, &value, &editor_counts, count_field, FieldFlags::Editor);
    CHECK(editor_visited == expected_editor);
    CHECK(editor_counts.editor == expected_editor);

    const AllKinds& const_value = value;
    VisitCounts const_counts;
    const usize const_visited =
        visit_fields(*type, static_cast<const void*>(&const_value), &const_counts, count_const_field);
    CHECK(const_visited == type->fields.size());
    CHECK(const_counts.saw_health);

    usize template_visited = 0;
    const usize template_count =
        for_each_field(*type, &value, [&template_visited](const FieldInfo&, void*) { ++template_visited; });
    CHECK(template_count == type->fields.size());
    CHECK(template_visited == type->fields.size());
}

namespace {

// Minimal well-formed descriptor for the rebind cases. No fields, no base,
// one category flag: validation accepts it and the schema hash is stable.
TypeInfo plain_rebind_type(std::string name, TypeId id = kInvalidTypeId,
                           TypeFlags flags = TypeFlags::Struct) {
    TypeInfo type;
    type.name = std::move(name);
    type.id = id;
    type.size = 4;
    type.alignment = 4;
    type.flags = flags;
    return type;
}

TypeId unused_rebind_id(TypeId seed) {
    TypeId id = seed;
    while (registry().find_type(id) != nullptr) {
        ++id;
    }
    return id;
}

} // namespace



// ordinary register_type() path used by the gameplay registration chain.

TEST_CASE(reflection_rebind_normal_rename_drops_old_bindings) {
    const std::string old_name = "__rebind_normal_old";
    const std::string new_name = "__rebind_normal_new";
    const TypeId old_id = hash_type_name(old_name);
    const TypeId new_id = hash_type_name(new_name);

    const RegistrationResult original = registry().register_type(plain_rebind_type(old_name, old_id));
    REQUIRE(original.ok());
    const TypeInfo* old_pointer = original.type;

    const RegistrationResult rebound =
        registry().register_type_rebind(plain_rebind_type(new_name, new_id), old_pointer);
    REQUIRE(rebound.ok());
    const TypeInfo* new_pointer = rebound.type;

    CHECK(registry().find_type(old_name) == nullptr);
    CHECK(registry().find_type(old_id) == nullptr);
    CHECK(registry().find_type(new_name) == new_pointer);
    CHECK(registry().find_type(new_id) == new_pointer);
    CHECK(new_pointer != nullptr);

    // Enums go through the same registry, so the coupled rules apply to them too.
    const std::string old_enum = "__rebind_normal_old_enum";
    const std::string new_enum = "__rebind_normal_new_enum";
    TypeInfo enum_type;
    enum_type.name = old_enum;
    enum_type.size = 1;
    enum_type.alignment = 1;
    enum_type.flags = TypeFlags::Enum;
    enum_type.enumerators.push_back(EnumEntry{"First", 1});
    const RegistrationResult enum_registered = registry().register_type(enum_type);
    REQUIRE(enum_registered.ok());
    const TypeInfo* enum_pointer = enum_registered.type;

    enum_type.name = new_enum;
    const RegistrationResult enum_rebound = registry().register_type_rebind(enum_type, enum_pointer);
    REQUIRE(enum_rebound.ok());
    CHECK(registry().find_type(old_enum) == nullptr);
    CHECK(registry().find_type(hash_type_name(old_enum)) == nullptr);
    CHECK(registry().find_type(new_enum) == enum_rebound.type);
    CHECK(registry().find_type(hash_type_name(new_enum)) == enum_rebound.type);
}

TEST_CASE(reflection_rebind_retirement_drops_live_owner_bindings) {
    const std::string name = "__rebind_retire_name";
    const TypeId owner_id = hash_type_name(name);
    const RegistrationResult first = registry().register_type(plain_rebind_type(name, owner_id));
    REQUIRE(first.ok());
    const TypeInfo* retired = first.type;

    const TypeId incoming_id = unused_rebind_id(owner_id + 0x1000ull);
    const RegistrationResult second =
        registry().register_type_rebind(plain_rebind_type(name, incoming_id), nullptr);
    REQUIRE(second.ok());

    CHECK(registry().find_type(name) == second.type);
    CHECK(registry().find_type(retired->id) == nullptr);
    CHECK(registry().find_type(incoming_id) == second.type);
    CHECK(second.type->id == incoming_id);

    // A native/builtin owner is never renamed or duplicated: its lookups stay.
    const std::string native_name = "__rebind_retire_native";
    const TypeId native_id = hash_type_name(native_name);
    const RegistrationResult native_registered = registry().register_type(
        plain_rebind_type(native_name, native_id, TypeFlags::Struct | TypeFlags::Native));
    REQUIRE(native_registered.ok());
    const TypeInfo* native = native_registered.type;

    const RegistrationResult blocked = registry().register_type_rebind(
        plain_rebind_type(native_name, unused_rebind_id(native_id + 0x2000ull)), nullptr);
    CHECK(!blocked.ok());
    CHECK(registry().find_type(native_name) == native);
    CHECK(registry().find_type(native_id) == native);
}

TEST_CASE(reflection_rebind_same_type_is_no_op) {
    const std::string name = "__rebind_idempotent";
    const RegistrationResult original = registry().register_type(plain_rebind_type(name));
    REQUIRE(original.ok());
    const TypeInfo* bound = original.type;

    const usize count_before = registry().type_count();
    const TypeInfo* unrelated = registry().find_type("AllKinds");
    REQUIRE(unrelated != nullptr);
    CHECK(registry().find_type(unrelated->id) == unrelated);

    // Same descriptor with and without an explicit previous pointer.
    const RegistrationResult with_previous = registry().register_type_rebind(plain_rebind_type(name), bound);
    REQUIRE(with_previous.ok());
    CHECK(with_previous.type == bound);
    const RegistrationResult without_previous =
        registry().register_type_rebind(plain_rebind_type(name), nullptr);
    REQUIRE(without_previous.ok());
    CHECK(without_previous.type == bound);

    CHECK(registry().type_count() == count_before);
    CHECK(registry().find_type(name) == bound);
    CHECK(registry().find_type(bound->id) == bound);
    CHECK(registry().find_type("AllKinds") == unrelated);
    CHECK(registry().find_type(unrelated->id) == unrelated);
}

TEST_CASE(reflection_ordinary_registration_keeps_opt_out_parity) {
    const std::string name = "__rebind_parity_duplicate";
    const RegistrationResult first = registry().register_type(plain_rebind_type(name));
    REQUIRE(first.ok());

    TypeInfo different_layout = plain_rebind_type(name);
    different_layout.size = 8;
    CHECK(registry().register_type(std::move(different_layout)).error == RegistrationError::DuplicateType);
    CHECK(registry().find_type(name) == first.type);

    const TypeId collision_id = unused_rebind_id(hash_type_name("__rebind_parity_collision_seed"));
    const RegistrationResult id_owner =
        registry().register_type(plain_rebind_type("__rebind_parity_id_a", collision_id));
    REQUIRE(id_owner.ok());
    const RegistrationResult collision =
        registry().register_type(plain_rebind_type("__rebind_parity_id_b", collision_id));
    CHECK(collision.error == RegistrationError::TypeIdCollision);
    CHECK(collision.type == nullptr);
    CHECK(registry().find_type(collision_id) == id_owner.type);

    // An exact repeat still takes the ordinary idempotent path.
    const RegistrationResult repeat = registry().register_type(plain_rebind_type(name));
    CHECK(repeat.ok());
    CHECK(repeat.type == first.type);
}

TEST_CASE(reflection_rebind_preserves_type_info_pointers) {
    const std::string old_name = "__rebind_stability_old";
    const std::string new_name = "__rebind_stability_new";
    const RegistrationResult first = registry().register_type(plain_rebind_type(old_name));
    REQUIRE(first.ok());
    const TypeInfo* captured = first.type;
    const std::string captured_name = captured->name;
    const u32 captured_size = captured->size;
    const usize count_before = registry().type_count();

    const RegistrationResult second = registry().register_type_rebind(plain_rebind_type(new_name), captured);
    REQUIRE(second.ok());

    CHECK(registry().find_type(old_name) == nullptr);
    CHECK(captured->name == captured_name);
    CHECK(captured->size == captured_size);
    CHECK(captured->id == hash_type_name(old_name));
    CHECK(registry().type_count() >= count_before);
    CHECK(registry().type_count() == count_before + 1);

    // A second rebind only adds a descriptor; ownership never shrinks.
    const usize count_mid = registry().type_count();
    const RegistrationResult third = registry().register_type_rebind(plain_rebind_type(new_name), nullptr);
    REQUIRE(third.ok());
    CHECK(registry().type_count() >= count_mid);
    CHECK(registry().types().size() == registry().type_count());
    CHECK(captured->name == captured_name);
}

// The remaining Reflect.h / Reflection.h names: field_options overloads,
// field_options_with_kind/type, make_field_info, TypeBuilder::add_field,
// register_type_or_log, register_reflected_enum, WHALE_DETAIL_CONCAT,
// TypeInfo::is_struct, assign_abi_layout, field_kind_name and
// registration_error_name. Grep of tests/ before this block found none of
// them exercised directly (they were only reached transitively through the
// WHALE_FIELD / WHALE_REGISTER_TYPE macros and TypeBuilder::build()).

TEST_CASE(reflection_field_options_builders) {
    // field_options() with no arguments is exactly the FieldOptions defaults
    // (Reflect.h:100-113): Serialize, Auto (builder deduces from the member
    // type), no type name, zero range, element_count 0 meaning "one element".
    const FieldOptions defaults = field_options();
    CHECK(defaults.flags == FieldFlags::Serialize);
    CHECK(defaults.kind == FieldKind::Auto);
    CHECK(defaults.type_name.empty());
    CHECK(defaults.range_min == 0.0);
    CHECK(defaults.range_max == 0.0);
    CHECK(defaults.element_count == 0u);

    // field_options(FieldOptions) is a verbatim copy of every member.
    FieldOptions source;
    source.flags = FieldFlags::Editor | FieldFlags::Transient;
    source.kind = FieldKind::Vec4;
    source.type_name = "Thing";
    source.range_min = -1.5;
    source.range_max = 2.5;
    source.element_count = 7u;
    const FieldOptions copied = field_options(source);
    CHECK(copied.flags == source.flags);
    CHECK(copied.kind == source.kind);
    CHECK(copied.type_name == source.type_name);
    CHECK(copied.range_min == -1.5);
    CHECK(copied.range_max == 2.5);
    CHECK(copied.element_count == 7u);

    // The copy is by value: mutating it does not touch the source.
    FieldOptions mutated = field_options(source);
    mutated.flags = FieldFlags::None;
    mutated.type_name = "Other";
    CHECK(source.flags == (FieldFlags::Editor | FieldFlags::Transient));
    CHECK(source.type_name == "Thing");

    // field_options(FieldFlags) sets only the flags; everything else stays at
    // the defaults, including None (which must not collapse to Serialize).
    const FieldOptions none_flags = field_options(FieldFlags::None);
    CHECK(none_flags.flags == FieldFlags::None);
    CHECK(none_flags.kind == FieldKind::Auto);
    CHECK(none_flags.type_name.empty());
    CHECK(none_flags.range_min == 0.0);
    CHECK(none_flags.range_max == 0.0);
    CHECK(none_flags.element_count == 0u);

    const FieldOptions editor_readonly = field_options(FieldFlags::Editor | FieldFlags::ReadOnly);
    CHECK(editor_readonly.flags == (FieldFlags::Editor | FieldFlags::ReadOnly));
    CHECK(editor_readonly.kind == FieldKind::Auto);
    CHECK(editor_readonly.element_count == 0u);

    // field_options(flags, min, max) additionally ORs in Range and stores the
    // bounds verbatim. It does not validate or clamp them (registry
    // validation is what rejects an inverted range) and it does not touch
    // kind / type_name / element_count.
    const FieldOptions ranged = field_options(FieldFlags::Serialize, -2.5, 7.5);
    CHECK(ranged.flags == (FieldFlags::Serialize | FieldFlags::Range));
    CHECK(ranged.range_min == -2.5);
    CHECK(ranged.range_max == 7.5);
    CHECK(ranged.kind == FieldKind::Auto);
    CHECK(ranged.type_name.empty());
    CHECK(ranged.element_count == 0u);

    const FieldOptions ranged_from_none = field_options(FieldFlags::None, 10.0, 0.0);
    CHECK(ranged_from_none.flags == FieldFlags::Range);
    CHECK(ranged_from_none.range_min == 10.0);
    CHECK(ranged_from_none.range_max == 0.0);

    // Equal bounds are stored as given.
    const FieldOptions equal_bounds = field_options(FieldFlags::Editor, 3.25, 3.25);
    CHECK(equal_bounds.flags == (FieldFlags::Editor | FieldFlags::Range));
    CHECK(equal_bounds.range_min == 3.25);
    CHECK(equal_bounds.range_max == 3.25);
}

TEST_CASE(reflection_field_options_with_kind_and_type) {
    // field_options_with_kind(kind, options) overwrites only the kind and
    // preserves every other member of the incoming options.
    FieldOptions base;
    base.flags = FieldFlags::Editor | FieldFlags::Range;
    base.kind = FieldKind::Auto;
    base.type_name = "KeepMe";
    base.range_min = -1.0;
    base.range_max = 9.0;
    base.element_count = 3u;

    const FieldOptions with_kind = field_options_with_kind(FieldKind::Entity, base);
    CHECK(with_kind.kind == FieldKind::Entity);
    CHECK(with_kind.flags == base.flags);
    CHECK(with_kind.type_name == base.type_name);
    CHECK(with_kind.range_min == base.range_min);
    CHECK(with_kind.range_max == base.range_max);
    CHECK(with_kind.element_count == base.element_count);

    // An explicit kind replaces a previously set one, it does not combine.
    const FieldOptions replaced = field_options_with_kind(FieldKind::Asset, with_kind);
    CHECK(replaced.kind == FieldKind::Asset);
    CHECK(replaced.flags == base.flags);
    CHECK(replaced.type_name == "KeepMe");

    // Even Auto can be written explicitly; the builder treats it as "deduce".
    CHECK(field_options_with_kind(FieldKind::Auto, base).kind == FieldKind::Auto);

    // field_options_with_type(type_name, options) overwrites only type_name.
    const FieldOptions with_type = field_options_with_type("CustomBlob", base);
    CHECK(with_type.type_name == "CustomBlob");
    CHECK(with_type.flags == base.flags);
    CHECK(with_type.kind == base.kind);
    CHECK(with_type.range_min == base.range_min);
    CHECK(with_type.range_max == base.range_max);
    CHECK(with_type.element_count == base.element_count);

    // The incoming options are passed by value: the caller's copy is unchanged.
    CHECK(base.kind == FieldKind::Auto);
    CHECK(base.type_name == "KeepMe");

    // An empty type name clears a previously set one.
    CHECK(field_options_with_type("", with_type).type_name.empty());
    CHECK(field_options_with_type(std::string_view{}, with_type).type_name.empty());

    // The name comes from the string_view's size, not from a NUL terminator:
    // a non-terminated view yields exactly the viewed substring.
    const std::string backing = "CustomBlobXYZ";
    const FieldOptions from_view = field_options_with_type(std::string_view(backing).substr(0, 10), base);
    CHECK(from_view.type_name == "CustomBlob");

    // The two wrappers compose in either order and the field_options(...)
    // overloads feed them, which is the WHALE_FIELD_AS / WHALE_FIELD_TYPE shape.
    const FieldOptions kind_then_type = field_options_with_type(
        "TestColor", field_options_with_kind(FieldKind::Enum, field_options(FieldFlags::Serialize)));
    CHECK(kind_then_type.kind == FieldKind::Enum);
    CHECK(kind_then_type.type_name == "TestColor");
    CHECK(kind_then_type.flags == FieldFlags::Serialize);

    const FieldOptions type_then_kind = field_options_with_kind(
        FieldKind::Enum, field_options_with_type("TestColor", field_options(FieldFlags::Serialize)));
    CHECK(type_then_kind.kind == FieldKind::Enum);
    CHECK(type_then_kind.type_name == "TestColor");
    CHECK(type_then_kind.flags == FieldFlags::Serialize);

    const FieldOptions ranged_custom = field_options_with_type(
        "CustomBlob", field_options_with_kind(FieldKind::Custom, field_options(FieldFlags::Editor, 0.0, 1.0)));
    CHECK(ranged_custom.kind == FieldKind::Custom);
    CHECK(ranged_custom.type_name == "CustomBlob");
    CHECK(ranged_custom.flags == (FieldFlags::Editor | FieldFlags::Range));
    CHECK(ranged_custom.range_min == 0.0);
    CHECK(ranged_custom.range_max == 1.0);
}

TEST_CASE(reflection_make_field_info_maps_options) {
    // make_field_info(name, offset, size, alignment, kind, options) copies:
    // name, type_name (from options), offset/size/alignment, element_count
    // (0 becomes 1, everything else verbatim), the kind *parameter*, and
    // flags/range (from options). It does not validate and it does not fill
    // abi_offset/abi_size (assign_abi_layout owns those).
    FieldOptions options;
    options.flags = FieldFlags::Editor | FieldFlags::Range;
    options.kind = FieldKind::Float; // must be ignored: the parameter wins
    options.type_name = "CustomBlob";
    options.range_min = -2.5;
    options.range_max = 7.5;
    options.element_count = 5u;

    const FieldInfo info = make_field_info("probe", 24, 4, 4, FieldKind::Int32, options);
    CHECK(info.name == "probe");
    CHECK(info.type_name == "CustomBlob");
    CHECK(info.offset == 24u);
    CHECK(info.size == 4u);
    CHECK(info.alignment == 4u);
    CHECK(info.element_count == 5u);
    CHECK(info.kind == FieldKind::Int32);
    CHECK(info.flags == (FieldFlags::Editor | FieldFlags::Range));
    CHECK(info.range_min == -2.5);
    CHECK(info.range_max == 7.5);
    CHECK(info.abi_offset == 0u);
    CHECK(info.abi_size == 0u);
    CHECK(info.byte_size() == 20u);

    // element_count 0 in the options means a scalar: exactly 1 in the info.
    FieldOptions scalar_options = options;
    scalar_options.element_count = 0u;
    const FieldInfo scalar = make_field_info("scalar", 0, 8, 8, FieldKind::Double, scalar_options);
    CHECK(scalar.element_count == 1u);
    CHECK(scalar.byte_size() == 8u);

    // An explicit element_count of 1 stays 1, and defaults flow through.
    const FieldInfo defaulted = make_field_info("plain", 8, 1, 1, FieldKind::Bool, field_options());
    CHECK(defaulted.element_count == 1u);
    CHECK(defaulted.flags == FieldFlags::Serialize);
    CHECK(defaulted.type_name.empty());
    CHECK(defaulted.range_min == 0.0);
    CHECK(defaulted.range_max == 0.0);
    CHECK(defaulted.kind == FieldKind::Bool);

    // Distinct parameters land in distinct slots (guards against a swapped
    // offset/size/alignment in the mapping).
    const FieldInfo distinct = make_field_info("distinct", 100, 12, 4, FieldKind::Vec3, field_options());
    CHECK(distinct.offset == 100u);
    CHECK(distinct.size == 12u);
    CHECK(distinct.alignment == 4u);
    CHECK(distinct.kind == FieldKind::Vec3);

    // No validation: an empty name is stored as given (registration rejects it).
    CHECK(make_field_info("", 0, 4, 4, FieldKind::Int32, field_options()).name.empty());
}

TEST_CASE(reflection_add_field_builds_descriptor_locally) {
    // TypeBuilder is the purely local builder: add_field appends in call
    // order and returns *this for chaining; build() hashes the name when no
    // explicit id was set, copies the fields verbatim, then fills the ABI
    // layout and the schema hash. Nothing here touches the global registry.
    TypeBuilder builder("LocalAddFieldProbe", 16, 4, TypeFlags::Struct);
    CHECK(builder.name() == "LocalAddFieldProbe");
    CHECK(builder.field_count() == 0u);

    const TypeInfo empty_build = builder.build();
    CHECK(empty_build.name == "LocalAddFieldProbe");
    CHECK(empty_build.id == hash_type_name("LocalAddFieldProbe"));
    CHECK(empty_build.size == 16u);
    CHECK(empty_build.alignment == 4u);
    CHECK(empty_build.flags == TypeFlags::Struct);
    CHECK(empty_build.fields.empty());
    CHECK(empty_build.enumerators.empty());
    CHECK(empty_build.schema_hash == compute_schema_hash(empty_build));
    CHECK(registry().find_type("LocalAddFieldProbe") == nullptr);

    const FieldInfo first = make_field_info("first", 12, 1, 1, FieldKind::UInt8, field_options());
    const FieldInfo second = make_field_info("second", 0, 4, 4, FieldKind::Int32,
                                             field_options_with_type("i32thing", field_options(FieldFlags::Editor)));

    TypeBuilder& returned = builder.add_field(first);
    CHECK(&returned == &builder);
    CHECK(builder.field_count() == 1u);

    builder.add_field(second).add_field(make_field_info("third", 4, 4, 4, FieldKind::Float, field_options()));
    CHECK(builder.field_count() == 3u);

    const TypeInfo built = builder.build();
    REQUIRE(built.fields.size() == 3u);
    CHECK(built.fields[0].name == "first");
    CHECK(built.fields[1].name == "second");
    CHECK(built.fields[2].name == "third");

    // Native layout is copied verbatim, even when it is not in ABI order.
    CHECK(built.fields[0].offset == 12u);
    CHECK(built.fields[0].size == 1u);
    CHECK(built.fields[0].alignment == 1u);
    CHECK(built.fields[0].kind == FieldKind::UInt8);
    CHECK(built.fields[0].flags == FieldFlags::Serialize);
    CHECK(built.fields[0].element_count == 1u);
    CHECK(built.fields[1].offset == 0u);
    CHECK(built.fields[1].type_name == "i32thing");
    CHECK(built.fields[1].flags == FieldFlags::Editor);
    CHECK(built.fields[2].kind == FieldKind::Float);

    // build() ran assign_abi_layout in declaration order: u8 at 0 (width 1),
    // i32 aligned up to 4, f32 right after it at 8.
    CHECK(built.fields[0].abi_offset == 0u);
    CHECK(built.fields[0].abi_size == 1u);
    CHECK(built.fields[1].abi_offset == 4u);
    CHECK(built.fields[1].abi_size == 4u);
    CHECK(built.fields[2].abi_offset == 8u);
    CHECK(built.fields[2].abi_size == 4u);

    CHECK(built.id == hash_type_name("LocalAddFieldProbe"));
    CHECK(built.schema_hash == compute_schema_hash(built));
    CHECK(built.is_struct());

    // An explicit builder id replaces the name hash in build().
    TypeBuilder identified("LocalAddFieldProbeId", 4, 4);
    identified.id(0x123456789ABCDEF0ull);
    CHECK(identified.build().id == 0x123456789ABCDEF0ull);
    CHECK(identified.build().name == "LocalAddFieldProbeId");
}

TEST_CASE(reflection_register_type_or_log_global_unique_name) {
    // register_type_or_log has no Registry&-taking overload: it always goes
    // through the process-wide registry() (Reflect.cpp:90-97) and there is no
    // unregister, so the entry cannot be removed again. The existing tests in
    // this file already rely on exactly that (unique "__reflection_*" names);
    // the failures below leave no entry at all.
    const std::string name = "__reflection_register_type_or_log_probe";
    const auto make_probe_builder = [&name](usize size) {
        TypeBuilder builder(name, size, 4, TypeFlags::Struct);
        builder.add_field(make_field_info("first", 0, 4, 4, FieldKind::Int32, field_options()));
        builder.add_field(make_field_info("second", 4, 4, 4, FieldKind::Int32, field_options(FieldFlags::Editor)));
        return builder;
    };

    const usize count_before = registry().type_count();
    const TypeInfo* registered = register_type_or_log(make_probe_builder(8));
    REQUIRE(registered != nullptr);
    CHECK(registry().type_count() == count_before + 1u);
    CHECK(registered == registry().find_type(name));
    CHECK(registered == registry().find_type(hash_type_name(name)));
    CHECK(registered->name == name);
    CHECK(registered->id == hash_type_name(name));
    CHECK(registered->size == 8u);
    CHECK(registered->alignment == 4u);
    CHECK(registered->is_struct());
    REQUIRE(registered->fields.size() == 2u);
    CHECK(registered->fields[0].name == "first");
    CHECK(registered->fields[0].abi_offset == 0u);
    CHECK(registered->fields[1].name == "second");
    CHECK(registered->fields[1].flags == FieldFlags::Editor);
    CHECK(registered->fields[1].abi_offset == 4u);
    CHECK(registered->schema_hash == compute_schema_hash(*registered));

    // Re-registering an identical builder is idempotent: same pointer, no growth.
    const TypeInfo* again = register_type_or_log(make_probe_builder(8));
    CHECK(again == registered);
    CHECK(registry().type_count() == count_before + 1u);

    // Same name, different layout: logs the error, returns nullptr, and the
    // live descriptor is untouched.
    CHECK(register_type_or_log(make_probe_builder(16)) == nullptr);
    CHECK(registry().find_type(name) == registered);
    CHECK(registered->size == 8u);
    CHECK(registry().type_count() == count_before + 1u);

    // An invalid (empty-name) builder registers nothing.
    TypeBuilder unnamed("", 4, 4, TypeFlags::Struct);
    CHECK(register_type_or_log(unnamed) == nullptr);
    CHECK(registry().find_type("") == nullptr);
    CHECK(registry().type_count() == count_before + 1u);
}

TEST_CASE(reflection_register_reflected_enum_global_unique_name) {
    // register_reflected_enum<E> builds a TypeFlags::Enum TypeBuilder with
    // sizeof(E)/alignof(E) and forwards to register_type_or_log, so like that
    // function it only exists against the global registry (Reflect.h:222-227).
    // Unique names isolate it; failures register nothing.
    enum class ProbeColor : i32 {
        Crimson = -3,
        Emerald = 0,
        Azure = 42,
    };
    enum class ProbeSmall : u8 {
        None = 0,
        One = 1,
    };

    const std::string name = "__reflection_register_reflected_enum_probe";
    const std::vector<EnumEntry> entries = {
        {"Crimson", static_cast<i64>(ProbeColor::Crimson)},
        {"Emerald", static_cast<i64>(ProbeColor::Emerald)},
        {"Azure", static_cast<i64>(ProbeColor::Azure)},
    };

    const usize count_before = registry().type_count();
    const TypeInfo* registered = register_reflected_enum<ProbeColor>(name, entries);
    REQUIRE(registered != nullptr);
    CHECK(registry().type_count() == count_before + 1u);
    CHECK(registered == registry().find_type(name));
    CHECK(registered == registry().find_type(hash_type_name(name)));
    CHECK(registered->id == hash_type_name(name));
    CHECK(registered->size == sizeof(ProbeColor));
    CHECK(registered->alignment == alignof(ProbeColor));
    CHECK(registered->is_enum());
    CHECK(!registered->is_struct());
    CHECK(registered->has_flag(TypeFlags::Enum));
    CHECK(!registered->has_flag(TypeFlags::Struct));
    CHECK(registered->fields.empty());
    REQUIRE(registered->enumerators.size() == 3u);
    CHECK(registered->enumerators[0].name == "Crimson");
    CHECK(registered->enumerators[0].value == -3);
    CHECK(registered->enumerators[1].name == "Emerald");
    CHECK(registered->enumerators[1].value == 0);
    CHECK(registered->enumerators[2].name == "Azure");
    CHECK(registered->enumerators[2].value == 42);
    REQUIRE(registered->find_enumerator("Crimson") != nullptr);
    CHECK(registered->find_enumerator("Crimson")->value == -3);
    CHECK(registered->find_enumerator("Missing") == nullptr);

    // Identical re-registration is idempotent.
    CHECK(register_reflected_enum<ProbeColor>(name, entries) == registered);
    CHECK(registry().type_count() == count_before + 1u);

    // Same name with different entries: nullptr, original descriptor intact.
    CHECK(register_reflected_enum<ProbeColor>(name, {{"Crimson", -3}}) == nullptr);
    CHECK(registry().find_type(name) == registered);
    CHECK(registered->enumerators.size() == 3u);
    CHECK(registry().type_count() == count_before + 1u);

    // A one-byte underlying type propagates its own size/alignment.
    const std::string small_name = "__reflection_register_reflected_enum_small";
    const TypeInfo* small = register_reflected_enum<ProbeSmall>(
        small_name, {{"None", static_cast<i64>(ProbeSmall::None)}, {"One", static_cast<i64>(ProbeSmall::One)}});
    REQUIRE(small != nullptr);
    CHECK(small->size == sizeof(ProbeSmall));
    CHECK(small->size == 1u);
    CHECK(small->alignment == 1u);
    REQUIRE(small->enumerators.size() == 2u);
    CHECK(small->enumerators[1].value == 1);

    // Duplicate entry names are rejected and register nothing.
    const std::string dup_name = "__reflection_register_reflected_enum_dup";
    CHECK(register_reflected_enum<ProbeColor>(dup_name, {{"A", 1}, {"A", 2}}) == nullptr);
    CHECK(registry().find_type(dup_name) == nullptr);

    // An empty name is rejected and registers nothing.
    CHECK(register_reflected_enum<ProbeColor>("", entries) == nullptr);
    CHECK(registry().find_type("") == nullptr);
}

TEST_CASE(reflection_is_struct_flag_matrix) {
    // TypeInfo::is_struct() (Reflection.h:174-178) is a pure OR over three
    // flags: Struct, Class or Component. Every other flag bit - including a
    // second category - does not change the answer beyond that OR.
    for (u32 raw = 0; raw <= 255u; ++raw) {
        TypeInfo type;
        type.flags = static_cast<TypeFlags>(raw);
        const bool expected = (raw & ((1u << 0) | (1u << 1) | (1u << 3))) != 0u;
        CHECK(type.is_struct() == expected);
    }

    const auto is_struct_with = [](TypeFlags flags) {
        TypeInfo type;
        type.flags = flags;
        return type.is_struct();
    };
    CHECK(!is_struct_with(TypeFlags::None));
    CHECK(!is_struct_with(TypeFlags::Enum));
    CHECK(!is_struct_with(TypeFlags::Enum | TypeFlags::Serializable));
    CHECK(!is_struct_with(TypeFlags::Serializable | TypeFlags::EditorOnly | TypeFlags::Abstract |
                          TypeFlags::Native));
    CHECK(is_struct_with(TypeFlags::Struct));
    CHECK(is_struct_with(TypeFlags::Class));
    CHECK(is_struct_with(TypeFlags::Component));
    CHECK(is_struct_with(TypeFlags::Class | TypeFlags::Abstract));
    CHECK(is_struct_with(TypeFlags::Component | TypeFlags::Serializable));
    // Even an (invalid at registration) double category still reads as struct-like.
    CHECK(is_struct_with(TypeFlags::Struct | TypeFlags::Enum));

    // The same answers through the registered fixtures.
    const TypeInfo* all_kinds = registry().find_type("AllKinds");
    const TypeInfo* class_thing = registry().find_type("ClassThing");
    const TypeInfo* derived = registry().find_type("DerivedThing");
    const TypeInfo* color = registry().find_type("TestColor");
    REQUIRE(all_kinds != nullptr);
    REQUIRE(class_thing != nullptr);
    REQUIRE(derived != nullptr);
    REQUIRE(color != nullptr);
    CHECK(all_kinds->is_struct());
    CHECK(class_thing->is_struct());
    CHECK(derived->is_struct());
    CHECK(!color->is_struct());
    CHECK(color->is_enum());
}

TEST_CASE(reflection_assign_abi_layout_hand_oracle) {
    // assign_abi_layout walks the fields in declaration order (Registry.cpp,
    // assign_abi_layout): portable width is the fixed-width table for its
    // kind (String is the 8-byte scripting handle, not sizeof(std::string)),
    // falling back to the declared native size for Custom/Enum, alignment is
    // the field alignment capped at 8, the running offset is aligned up to
    // it, and each field advances the offset by width * element_count.
    // Hand-computed expectation for the table below:
    //   tiny    u8     w=1  a=1        -> off 0,   next 1
    //   word    i32    w=4  a=4        -> off 4,   next 8
    //   text    string w=8  a=8        -> off 8,   next 16
    //   vec     vec3   w=12 a=4        -> off 16,  next 28
    //   samples f32x3  w=4  a=4        -> off 28,  next 28+12=40
    //   blob    custom w=6  a=2 (size) -> off 40,  next 40+12=52
    //   mode    enum   w=2  a=2 (size) -> off 52,  next 54
    //   big     f64    w=8  a=16->8    -> off 56,  next 64
    //   tail    bool   w=1  a=1        -> off 64,  next 65
    const auto abi_field = [](const char* field_name, FieldKind kind, u32 size, u32 alignment, u32 count,
                              u32 native_offset) {
        FieldInfo field;
        field.name = field_name;
        field.kind = kind;
        field.size = size;
        field.alignment = alignment;
        field.element_count = count;
        field.offset = native_offset;
        field.abi_offset = 7777u; // sentinel: must be overwritten
        field.abi_size = 8888u;
        return field;
    };

    TypeInfo type;
    type.fields.push_back(abi_field("tiny", FieldKind::UInt8, 1, 1, 1, 99));
    type.fields.push_back(abi_field("word", FieldKind::Int32, 4, 4, 1, 0));
    type.fields.push_back(abi_field("text", FieldKind::String, static_cast<u32>(sizeof(std::string)),
                                    static_cast<u32>(alignof(std::string)), 1, 8));
    type.fields.push_back(abi_field("vec", FieldKind::Vec3, 12, 4, 1, 16));
    type.fields.push_back(abi_field("samples", FieldKind::Float, 4, 4, 3, 28));
    type.fields.push_back(abi_field("blob", FieldKind::Custom, 6, 2, 2, 40));
    type.fields.push_back(abi_field("mode", FieldKind::Enum, 2, 2, 1, 52));
    type.fields.push_back(abi_field("big", FieldKind::Double, 8, 16, 1, 56));
    type.fields.push_back(abi_field("tail", FieldKind::Bool, 1, 1, 1, 64));

    assign_abi_layout(type);

    const struct {
        u32 abi_offset;
        u32 abi_size;
    } expected[] = {
        {0u, 1u}, {4u, 4u}, {8u, 8u}, {16u, 12u}, {28u, 4u}, {40u, 6u}, {52u, 2u}, {56u, 8u}, {64u, 1u},
    };
    REQUIRE(type.fields.size() == 9u);
    for (usize index = 0; index < type.fields.size(); ++index) {
        CHECK(type.fields[index].abi_offset == expected[index].abi_offset);
        CHECK(type.fields[index].abi_size == expected[index].abi_size);
    }

    // Native offset/size are left alone, and the array field keeps its
    // per-element abi_size (the count only moves the running offset).
    CHECK(type.fields[0].offset == 99u);
    CHECK(type.fields[0].size == 1u);
    CHECK(type.fields[2].size == static_cast<u32>(sizeof(std::string)));
    CHECK(type.fields[4].size == 4u);
    CHECK(type.fields[4].element_count == 3u);
    CHECK(type.fields[4].abi_size == 4u);

    // Re-running recomputes the same layout from scratch.
    assign_abi_layout(type);
    for (usize index = 0; index < type.fields.size(); ++index) {
        CHECK(type.fields[index].abi_offset == expected[index].abi_offset);
        CHECK(type.fields[index].abi_size == expected[index].abi_size);
    }

    // A field-less type is a no-op.
    TypeInfo empty;
    assign_abi_layout(empty);
    CHECK(empty.fields.empty());

    // Fixed-width kinds use their portable width even if the declared native
    // size disagrees: a Vec3 declared with size 99 still lays out as 12 bytes.
    TypeInfo mismatched;
    mismatched.fields.push_back(abi_field("vec", FieldKind::Vec3, 99, 4, 1, 0));
    mismatched.fields.push_back(abi_field("next", FieldKind::UInt8, 1, 1, 1, 99));
    assign_abi_layout(mismatched);
    REQUIRE(mismatched.fields.size() == 2u);
    CHECK(mismatched.fields[0].abi_size == 12u);
    CHECK(mismatched.fields[1].abi_offset == 12u);
}

TEST_CASE(reflection_field_kind_and_error_names) {
    // field_kind_name covers every FieldKind with a stable lowercase token
    // (Registry.cpp reference table; the standalone build links that table
    // directly with the Rust bridge off).
    const struct {
        FieldKind kind;
        const char* name;
    } kinds[] = {
        {FieldKind::Auto, "auto"},     {FieldKind::Bool, "bool"},     {FieldKind::Int8, "int8"},
        {FieldKind::Int16, "int16"},   {FieldKind::Int32, "int32"},   {FieldKind::Int64, "int64"},
        {FieldKind::UInt8, "uint8"},   {FieldKind::UInt16, "uint16"}, {FieldKind::UInt32, "uint32"},
        {FieldKind::UInt64, "uint64"}, {FieldKind::Float, "float"},   {FieldKind::Double, "double"},
        {FieldKind::Vec2, "vec2"},     {FieldKind::Vec3, "vec3"},     {FieldKind::Vec4, "vec4"},
        {FieldKind::Quat, "quat"},     {FieldKind::Mat4, "mat4"},     {FieldKind::String, "string"},
        {FieldKind::Entity, "entity"}, {FieldKind::Asset, "asset"},   {FieldKind::Enum, "enum"},
        {FieldKind::Custom, "custom"},
    };
    for (const auto& entry : kinds) {
        const char* actual = field_kind_name(entry.kind);
        CHECK(actual != nullptr && std::strcmp(actual, entry.name) == 0);
        CHECK(field_kind_name(entry.kind) == actual);
    }
    for (usize left = 0; left < sizeof(kinds) / sizeof(kinds[0]); ++left) {
        for (usize right = left + 1; right < sizeof(kinds) / sizeof(kinds[0]); ++right) {
            CHECK(std::strcmp(kinds[left].name, kinds[right].name) != 0);
        }
    }

    // Out-of-domain kinds fall through to "unknown".
    for (const unsigned raw : {22u, 23u, 64u, 255u}) {
        const FieldKind kind = static_cast<FieldKind>(static_cast<u8>(raw));
        const char* actual = field_kind_name(kind);
        CHECK(actual != nullptr && std::strcmp(actual, "unknown") == 0);
    }

    // registration_error_name covers every RegistrationError the same way.
    const struct {
        RegistrationError error;
        const char* name;
    } errors[] = {
        {RegistrationError::None, "none"},
        {RegistrationError::InvalidName, "invalid-name"},
        {RegistrationError::InvalidSize, "invalid-size"},
        {RegistrationError::InvalidAlignment, "invalid-alignment"},
        {RegistrationError::InvalidFlags, "invalid-flags"},
        {RegistrationError::InvalidField, "invalid-field"},
        {RegistrationError::DuplicateField, "duplicate-field"},
        {RegistrationError::DuplicateType, "duplicate-type"},
        {RegistrationError::TypeIdCollision, "type-id-collision"},
        {RegistrationError::InvalidEnum, "invalid-enum"},
        {RegistrationError::InvalidRange, "invalid-range"},
    };
    for (const auto& entry : errors) {
        const char* actual = registration_error_name(entry.error);
        CHECK(actual != nullptr && std::strcmp(actual, entry.name) == 0);
        CHECK(registration_error_name(entry.error) == actual);
    }
    for (usize left = 0; left < sizeof(errors) / sizeof(errors[0]); ++left) {
        for (usize right = left + 1; right < sizeof(errors) / sizeof(errors[0]); ++right) {
            CHECK(std::strcmp(errors[left].name, errors[right].name) != 0);
        }
    }
    for (const unsigned raw : {11u, 12u, 64u, 255u}) {
        const RegistrationError error = static_cast<RegistrationError>(static_cast<u8>(raw));
        const char* actual = registration_error_name(error);
        CHECK(actual != nullptr && std::strcmp(actual, "unknown") == 0);
    }

    // The tables agree with the descriptors the fixtures registered.
    const TypeInfo* type = registry().find_type("AllKinds");
    REQUIRE(type != nullptr);
    const FieldInfo* health = type->find_field("health");
    const FieldInfo* text = type->find_field("text");
    REQUIRE(health != nullptr);
    REQUIRE(text != nullptr);
    CHECK(std::strcmp(field_kind_name(health->kind), "int32") == 0);
    CHECK(std::strcmp(field_kind_name(text->kind), "string") == 0);
    CHECK(std::strcmp(registration_error_name(RegistrationError::DuplicateType), "duplicate-type") == 0);
}

TEST_CASE(reflection_whale_detail_concat_expands_arguments) {
    // WHALE_DETAIL_CONCAT is the two-level paste (Reflect.h:231-232): the
    // inner macro makes sure both arguments are fully macro-expanded before
    // ## runs. A pasted identifier can only be named afterwards by its
    // expanded spelling, so these declarations fail to compile if the
    // arguments are pasted unexpanded.
    int WHALE_DETAIL_CONCAT(concat_probe_, 41) = 41;
    CHECK(concat_probe_41 == 41);
    concat_probe_41 = 7;
    CHECK(concat_probe_41 == 7);

    // Right-hand argument arriving through another macro expands to digits.
#define WHALE_TEST_CONCAT_SUFFIX 97
    int WHALE_DETAIL_CONCAT(concat_expanded_, WHALE_TEST_CONCAT_SUFFIX) = 97;
    CHECK(concat_expanded_97 == 97);
#undef WHALE_TEST_CONCAT_SUFFIX

    // Left-hand argument arriving through another macro expands too.
#define WHALE_TEST_CONCAT_PREFIX concat_fragment_
    int WHALE_DETAIL_CONCAT(WHALE_TEST_CONCAT_PREFIX, 5) = 5;
    CHECK(concat_fragment_5 == 5);
#undef WHALE_TEST_CONCAT_PREFIX

    // Types can be formed the same way.
    struct WHALE_DETAIL_CONCAT(ConcatProbe, 7) {
        i32 marker = 3;
    };
    ConcatProbe7 probe{};
    CHECK(probe.marker == 3);

    // The __LINE__ spelling is exercised by WHALE_REGISTER_TYPE /
    // WHALE_ENUM at the top of this file; the types they registered under
    // pasted names are the proof it expanded to a valid identifier there.
    CHECK(registry().find_type("AllKinds") != nullptr);
    CHECK(registry().find_type("TestColor") != nullptr);
}
