#include "whale/math/Mat4.h"
#include <algorithm>
#include <array>
#include <cmath>

// ==== Doublefloat.cpp (merged into Math) ====

namespace whale::doublefloat {
namespace {

// Exercise the common shapes in this TU so the header is also
// compiled standalone.
[[maybe_unused]] const bool kDoublefloatInstantiated = [] {
    const DfScalar value = DfScalar::from_f64(1.0 + 0x1p-30);
    return value.high == 1.0f && value.low > 0.0f;
}();

} // namespace
} // namespace whale::doublefloat

