// Stopgap bridge, not a design. See the note at the bottom of this file.
#include "whale/visage/Morph.h"

#include <utility>

namespace whale::anim {

// Half-open vertex-range overlap between a morph target's deltas and a
// submesh. Empty ranges never reach. The u64 ranges keep a sum near
// u32::MAX from wrapping. Mirrors morph_reaches_submesh in
// engine/animation/src/morph.rs.
bool morph_reaches_submesh(const MorphTarget& target, const MorphSubmeshRange& submesh) {
    if (target.deltas.empty() || submesh.vertex_count == 0) {
        return false;
    }
    const u64 morph_begin = static_cast<u64>(target.vertex_offset);
    const u64 morph_end = morph_begin + static_cast<u64>(target.deltas.size());
    const u64 submesh_begin = static_cast<u64>(submesh.vertex_offset);
    const u64 submesh_end = submesh_begin + static_cast<u64>(submesh.vertex_count);
    return morph_begin < submesh_end && submesh_begin < morph_end;
}

// Records the mesh configuration and probe, then forgets any sections,
// pending, decided materials and stats from a previous configuration (see
// clear()). Mirrors MorphMaterialFallback::configure in morph.rs, where the
// Rust closure probe becomes the C++ function pointer plus opaque context.
void MorphMaterialFallback::configure(MorphMaterialFallbackConfig config, MorphUsageProbe probe,
                                      void* context) {
    config_ = std::move(config);
    probe_ = probe;
    context_ = context;
    clear();
}

// Forgets sections, pending and decided materials, and zeroes the stats.
// The configured default material, probe and context are kept: this is the
// mesh-switch reset, not a reconfiguration. Mirrors
// MorphMaterialFallback::clear in morph.rs.
void MorphMaterialFallback::clear() {
    sections_.clear();
    pending_.clear();
    resolved_.clear();
    stats_ = MorphMaterialFallbackStats{};
}

// Prepares the pending set for this frame: every section reached by an
// active morph whose material has not already been checked. With no active
// targets this is a no-op with an empty pending set (and the tracked
// sections are left as they were). A decided material is never re-checked;
// a material backing several sections is queued once. Mirrors
// MorphMaterialFallback::begin_update in morph.rs.
void MorphMaterialFallback::begin_update(std::span<const u32> active_targets,
                                         const MorphSet& morphs,
                                         std::span<const MorphMaterialSection> sections) {
    pending_.clear();
    stats_.pending_sections = 0;
    if (active_targets.empty()) {
        return;
    }

    sections_.assign(sections.begin(), sections.end());
    for (usize section_index = 0; section_index < sections_.size(); ++section_index) {
        const MorphMaterialSection& section = sections_[section_index];
        const std::string material = section.material;
        const MorphSubmeshRange range = section.range;
        const u32 material_slot = section.material_slot;

        if (resolved_.contains(material)) {
            continue;
        }
        bool reached = false;
        for (const u32 target_index : active_targets) {
            if (static_cast<usize>(target_index) < morphs.targets.size() &&
                morph_reaches_submesh(morphs.targets[target_index], range)) {
                reached = true;
                break;
            }
        }
        if (!reached) {
            continue;
        }
        bool already_pending = false;
        for (const Pending& entry : pending_) {
            if (entry.material == material) {
                already_pending = true;
                break;
            }
        }
        if (already_pending) {
            continue;
        }
        pending_.push_back(Pending{static_cast<u32>(section_index), material_slot, material});
    }
    stats_.pending_sections = static_cast<u32>(pending_.size());
}

// ---------------------------------------------------------------------------
// Stopgap, and how to remove it
// ---------------------------------------------------------------------------
// The Rust side of this module owns the morph-affected material fallback
// logic (engine/animation/src/morph.rs), but it does not export a C++ ABI
// for the four declarations defined above, while C++ callers -- the draw
// path's opt-in seam and the unit tests among them -- need them
// out-of-line. That gap is what stops whale_tests from linking at all,
// which means nothing in the suite can be checked.
//
// So this file fills the gap with the C++ implementations above. It is a
// stopgap with two known consequences, both of which belong to whoever
// finishes the bridge rather than to this file:
//
//   * it is a *second* implementation of the same rules. If the Rust
//     rules change, this does not follow them. The two agree today
//     because both were transcribed from the same documented list;
//   * when the Rust side eventually exports the C++ ABI, these definitions
//     become duplicate symbols and the link fails loudly. That failure is
//     the intended end state: delete this file and delete the
//     `src/MorphFallbackBridge.cpp` line from engine/animation/
//     CMakeLists.txt, and nothing else needs to change.
//
// There is no way to make the bridge delegate to the Rust state machine as
// things stand, because the Rust export does not take the C++ structures
// (and its probe is a Rust closure, not the C++ function pointer plus
// context above). Fixing that is a design decision about the FFI, not a
// gap this file should guess at.

} // namespace whale::anim
