#include "whale/core/Array.h"
#include <string>
#include <vector>

// ==== Rbmap.cpp (merged into Array) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Sortset.cpp (merged into Array) ====

namespace whale::sortset {
namespace {

// Instantiate the common shapes in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kSortsetInstantiated = [] {
    SortedSet<int> values{3, 1, 2, 1};
    return values.size() == 3 && *values.begin() == 1;
}();

} // namespace
} // namespace whale::sortset

// ==== Sortmap.cpp (merged into Array) ====


namespace whale::sortmap {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kSortmapInstantiated = [] {
    SortedMap<int, std::string> scores{{2, "b"}, {1, "a"}, {2, "bb"}};
    const std::string* top = scores.find(2);
    return scores.size() == 2 && top != nullptr && *top == "bb";
}();

} // namespace
} // namespace whale::sortmap

// ==== Binheap.cpp (merged into Array) ====

namespace whale::binheap {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kBinheapInstantiated = [] {
    IndexedHeap<int> heap;
    heap.add(3, 0);
    heap.add(1, 1);
    heap.add(2, 2);
    const auto top = heap.top();
    return top.has_value() && *top == 1;
}();

} // namespace
} // namespace whale::binheap

// ==== Chunked.cpp (merged into Array) ====

namespace whale::chunked {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kChunkedInstantiated = [] {
    ChunkedArray<int, 64> values;
    values.add_element(3);
    values.emplace(4);
    return values.size() == 2 && values[1] == 4;
}();

} // namespace
} // namespace whale::chunked

// ==== Deque.cpp (merged into Array) ====

namespace whale::deque {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kDequeInstantiated = [] {
    Deque<int> values{3, 1, 2};
    values.push_first(0);
    return values.size() == 4 && values[0] == 0 && values[3] == 2;
}();

} // namespace
} // namespace whale::deque

// ==== Dirtree.cpp (merged into Array) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Mru.cpp (merged into Array) ====

namespace whale::mru {
namespace {

// Instantiate the common shape in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kMruInstantiated = [] {
    MruArray<int> recent{2};
    recent.add(1);
    recent.add(2);
    recent.add(3);
    return recent.size() == 2 && recent[0] == 3;
}();

} // namespace
} // namespace whale::mru

// ==== Reviter.cpp (merged into Array) ====

namespace whale::reviter {
namespace {

// Instantiate the common shapes in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kReviterInstantiated = [] {
    int values[] = {1, 2, 3};
    int sum = 0;
    for (const int value : reversed(values)) {
        sum += value;
    }
    return sum == 6;
}();

} // namespace
} // namespace whale::reviter

// ==== Strideview.cpp (merged into Array) ====


namespace whale::strideview {
namespace {

struct Sample {
    float x = 0.0F;
    float y = 0.0F;
    int tag = 0;
};

// Instantiate the common shapes in this TU so the header is also
// exercised standalone.
[[maybe_unused]] const bool kStrideviewInstantiated = [] {
    std::vector<Sample> samples{{1.0F, 2.0F, 7}, {3.0F, 4.0F, 8}};
    float total = 0.0F;
    for (const float value : member_view(samples, &Sample::x)) {
        total += value;
    }
    return total == 4.0F;
}();

} // namespace
} // namespace whale::strideview

// ==== Enumerate.cpp (merged into Array) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

