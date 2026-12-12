// Stopgap bridge, not a design. See the note at the bottom of this file.
#include "whale/visage/Morph.h"

#include <unordered_set>

namespace whale::anim {

// The morph set validator, on the C++ side of the asset importer. The rules are
// the ones the module has always documented: a bounded target count, a name that
// is present and matches its own hash, a unique hash per target, a vertex range
// that stays inside the set, and finite deltas everywhere.
//
// This is deliberately written against the C++ structures and the C++ hash, so a
// caller on the C++ side gets the answer for the data it actually built. It does
// not reach into the Rust side of the module.
bool validate_morph_set(const MorphSet& morphs, std::string* error) {
    if (morphs.targets.size() > kMorphMaxTargets) {
        if (error != nullptr) {
            *error = "morph target count exceeds kMorphMaxTargets";
        }
        return false;
    }
    std::unordered_set<u32> hashes;
    hashes.reserve(morphs.targets.size());
    for (const MorphTarget& target : morphs.targets) {
        if (target.name.empty()) {
            if (error != nullptr) {
                *error = "morph target has an empty name";
            }
            return false;
        }
        if (target.name_hash != hash_name(target.name)) {
            if (error != nullptr) {
                *error = "morph target name hash does not match its name";
            }
            return false;
        }
        if (!hashes.insert(target.name_hash).second) {
            if (error != nullptr) {
                *error = "duplicate morph target name '" + target.name + "'";
            }
            return false;
        }
        const u64 range_end =
            static_cast<u64>(target.vertex_offset) + static_cast<u64>(target.deltas.size());
        if (range_end > static_cast<u64>(morphs.vertex_count)) {
            if (error != nullptr) {
                *error = "morph target '" + target.name + "' exceeds the vertex range";
            }
            return false;
        }
        for (const MorphDelta& delta : target.deltas) {
            if (!morph_delta_finite(delta)) {
                if (error != nullptr) {
                    *error = "morph target '" + target.name + "' contains a non-finite delta";
                }
                return false;
            }
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Stopgap, and how to remove it
// ---------------------------------------------------------------------------
// The Rust side of this module now owns the morph logic, and it exports a
// Rust-shaped validator (a `Result<(), String>` behind a mangled name), while the
// C++ callers -- the asset importer among them -- need a `bool` plus an out
// param. That gap is what stops `whale_tests` from linking at all, which means
// nothing in the suite can be checked.
//
// So this file fills the gap with the C++ implementation above. It is a stopgap
// with two known consequences, both of which belong to whoever finishes the
// bridge rather than to this file:
//
//   * it is a *second* implementation of the same rules. If the Rust rules
//     change, this does not follow them. The two agree today because both were
//     transcribed from the same documented list;
//   * when the Rust side eventually exports the C++ ABI, this definition becomes
//     a duplicate symbol and the link fails loudly. That failure is the intended
//     end state: delete this file and delete the `src/MorphBridge.cpp` line from
//     engine/animation/CMakeLists.txt, and nothing else needs to change.
//
// There is no way to make the bridge delegate to the Rust validator as things
// stand, because the Rust export does not take the C++ structures. Fixing that
// is a design decision about the FFI, not a gap this file should guess at.

} // namespace whale::anim