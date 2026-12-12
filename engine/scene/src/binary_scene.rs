//! Binary scene format, ported from `Serialization.cpp`:
//! header `{ "WHLS", u32 version=1, u32 entity_count, u32 section_count }`,
//! entities `{ u32 serial }*`, hierarchy `{ u32 pair_count, (child,parent)* }`,
//! sections `{ u32 name_len, name, u32 type_version, u32 record_count }`,
//! records `{ u32 serial, u32 payload_len, payload }`.
//!
//! Load is two-pass like the C++ (scratch first, then the real scene);
//! this port additionally keeps the target untouched when the second
//! pass would fail, instead of clearing it.

use crate::binary::{BinaryReader, BinaryWriter, read_numeric_array};
use crate::entity::{
    Entity, K_ENTITY_MAX_INDEX, K_INVALID_ENTITY, K_INVALID_SERIAL_ENTITY, pack_entity,
};
use crate::registry::Scene;
use std::collections::HashMap;

pub const K_SCENE_FORMAT_VERSION: u32 = 1;
const K_MAX_SCENE_SECTIONS: u32 = 4096;
pub const K_SCENE_MAGIC: [u8; 4] = *b"WHLS";

fn serial_map(scene: &Scene) -> (Vec<Entity>, HashMap<Entity, u32>) {
    let mut serial: HashMap<Entity, u32> = HashMap::new();
    let mut next = 0u32;
    for e in scene.hierarchy_order() {
        if scene.valid(e) {
            if let std::collections::hash_map::Entry::Vacant(slot) = serial.entry(e) {
                slot.insert(next);
                next += 1;
            }
        }
    }
    for e in scene.entities() {
        if let std::collections::hash_map::Entry::Vacant(slot) = serial.entry(e) {
            slot.insert(next);
            next += 1;
        }
    }
    let mut ordered = vec![K_INVALID_ENTITY; serial.len()];
    for (e, s) in &serial {
        ordered[*s as usize] = *e;
    }
    (ordered, serial)
}

pub fn save_scene(scene: &Scene) -> Vec<u8> {
    let (_ordered, serial) = serial_map(scene);
    let entity_count = serial.len() as u32;
    let mut writer = BinaryWriter::new();
    writer.write_bytes(&K_SCENE_MAGIC);
    writer.write_u32(K_SCENE_FORMAT_VERSION);
    let entity_count_offset = writer.size();
    writer.write_u32(0);
    let section_count_offset = writer.size();
    writer.write_u32(0);
    for i in 0..entity_count {
        writer.write_u32(i);
    }
    let mut parent_pairs: Vec<(u32, u32)> = Vec::new();
    for e in scene.entities() {
        let parent = scene.parent_of(e);
        if parent != K_INVALID_ENTITY {
            if let (Some(cs), Some(ps)) = (serial.get(&e), serial.get(&parent)) {
                parent_pairs.push((*cs, *ps));
            }
        }
    }
    parent_pairs.sort();
    writer.write_u32(parent_pairs.len() as u32);
    for (c, p) in &parent_pairs {
        writer.write_u32(*c);
        writer.write_u32(*p);
    }
    let to_serial =
        |e: Entity| -> u32 { serial.get(&e).copied().unwrap_or(K_INVALID_SERIAL_ENTITY) };
    let mut section_count = 0u32;
    for info_idx in scene.components.sorted_indices() {
        let info = scene.components.info(info_idx).clone();
        let mut records: Vec<(u32, Entity)> = Vec::new();
        for e in scene.pool_entities(info_idx) {
            if let Some(s) = serial.get(&e) {
                records.push((*s, e));
            }
        }
        if records.is_empty() {
            continue;
        }
        records.sort();
        writer.write_u32(info.name.len() as u32);
        writer.write_bytes(info.name.as_bytes());
        writer.write_u32(info.version);
        writer.write_u32(records.len() as u32);
        for (serial_id, entity) in &records {
            let mut payload = BinaryWriter::new();
            if let (Some(save), Some(value)) = (info.save, scene.value(info_idx, *entity)) {
                save(value, &mut payload, &to_serial);
            }
            writer.write_u32(*serial_id);
            writer.write_u32(payload.size() as u32);
            writer.write_bytes(payload.data());
        }
        section_count += 1;
    }
    writer.patch_u32(entity_count_offset, entity_count);
    writer.patch_u32(section_count_offset, section_count);
    writer.into_data()
}

pub(crate) struct SectionData {
    pub(crate) name: String,
    pub(crate) version: u32,
    pub(crate) records: Vec<(u32, Vec<u8>)>,
}
pub(crate) struct Document {
    pub(crate) entity_count: u32,
    pub(crate) parent_pairs: Vec<(u32, u32)>,
    pub(crate) sections: Vec<SectionData>,
}

pub(crate) fn parse_document(bytes: &[u8]) -> Option<Document> {
    let mut r = BinaryReader::new(bytes);
    if r.read_bytes(4)? != K_SCENE_MAGIC {
        return None;
    }
    if r.read_u32()? != K_SCENE_FORMAT_VERSION {
        return None;
    }
    let entity_count = r.read_u32()?;
    let section_count = r.read_u32()?;
    if entity_count > K_ENTITY_MAX_INDEX + 1
        || entity_count as usize > r.remaining() / 4
        || section_count > K_MAX_SCENE_SECTIONS
        || section_count as usize > r.remaining() / 12
    {
        return None;
    }
    let mut serial_seen = vec![false; entity_count as usize];
    if !read_numeric_array(&mut r, entity_count as usize, |serial_id| {
        if serial_id >= entity_count || serial_seen[serial_id as usize] {
            return false;
        }
        serial_seen[serial_id as usize] = true;
        true
    }) {
        return None;
    }
    let pair_count = r.read_u32()?;
    if pair_count as usize > r.remaining() / 8 {
        return None;
    }
    let mut parent_pairs = Vec::new();
    let mut child_seen = vec![false; entity_count as usize];
    let mut pending_child = 0u32;
    let mut element_index = 0usize;
    if !read_numeric_array(&mut r, pair_count as usize * 2, |value| {
        if element_index % 2 == 0 {
            pending_child = value;
        } else {
            let (child, parent) = (pending_child, value);
            if child >= entity_count
                || parent >= entity_count
                || child == parent
                || child_seen[child as usize]
            {
                return false;
            }
            child_seen[child as usize] = true;
            parent_pairs.push((child, parent));
        }
        element_index += 1;
        true
    }) {
        return None;
    }
    let mut sections = Vec::new();
    for _ in 0..section_count {
        let name_len = r.read_u32()? as usize;
        if name_len > r.remaining() {
            return None;
        }
        let name_bytes = r.take(name_len);
        if name_bytes.len() != name_len || name_bytes.contains(&0) {
            return None;
        }
        let name = String::from_utf8(name_bytes.to_vec()).ok()?;
        let version = r.read_u32()?;
        let record_count = r.read_u32()?;
        if record_count as usize > r.remaining() / 8 {
            return None;
        }
        let mut records = Vec::new();
        for _ in 0..record_count {
            let serial_id = r.read_u32()?;
            let payload_size = r.read_u32()? as usize;
            if payload_size > r.remaining() {
                return None;
            }
            let payload = r.take(payload_size).to_vec();
            if payload.len() != payload_size || serial_id >= entity_count {
                return None;
            }
            records.push((serial_id, payload));
        }
        sections.push(SectionData {
            name,
            version,
            records,
        });
    }
    if !r.at_end() {
        return None;
    }
    Some(Document {
        entity_count,
        parent_pairs,
        sections,
    })
}

pub(crate) fn build_into(scene: &mut Scene, doc: &Document) -> bool {
    let mut remap: Vec<Entity> = Vec::with_capacity(doc.entity_count as usize);
    for _ in 0..doc.entity_count {
        remap.push(scene.create());
    }
    let from_serial = |serial_id: u32| -> Option<Entity> {
        remap
            .get(serial_id as usize)
            .copied()
            .filter(|e| *e != K_INVALID_ENTITY)
    };
    for section in &doc.sections {
        let Some(info_idx) = scene.components.find_index(&section.name) else {
            continue;
        };
        let info = scene.components.info(info_idx).clone();
        if info.version != section.version || info.load.is_none() {
            continue;
        }
        for (serial_id, payload) in &section.records {
            let entity = remap[*serial_id as usize];
            if !scene.valid(entity) || scene.has_info(info_idx, entity) {
                return false;
            }
            let mut value = info.make_default();
            let mut reader = BinaryReader::new(payload);
            let load = info.load.unwrap();
            if !load(
                &mut reader,
                payload.len() as u32,
                value.as_mut(),
                &from_serial,
            ) || !reader.at_end()
            {
                return false;
            }
            scene.add_value(info_idx, entity, value);
        }
    }
    for &(child_s, parent_s) in &doc.parent_pairs {
        if !scene.set_parent(remap[child_s as usize], remap[parent_s as usize]) {
            return false;
        }
    }
    scene.resolve_transforms();
    true
}

pub fn load_scene(scene: &mut Scene, bytes: &[u8]) -> bool {
    let Some(doc) = parse_document(bytes) else {
        return false;
    };
    // Pass 1: scratch scene (validates payloads without touching target).
    let mut scratch = scene.scratch_like();
    if !build_into(&mut scratch, &doc) {
        return false;
    }
    // Pass 2: the real scene. Scratched entities get fresh handles in pass 1;
    // rebuild in the target so serial remap is local to this document.
    let mut rebuilt = scene.scratch_like();
    if !build_into(&mut rebuilt, &doc) {
        return false;
    }
    // Keep target registrations (they may include more than the scratch
    // copy captured above — identical by construction), swap contents.
    let mut rebuilt_contents = rebuilt;
    scene.swap_contents(&mut rebuilt_contents);
    true
}

/// Pack helper kept public for tests/tools mirroring `pack_entity`.
pub fn pack(e_index: u32, version: u32) -> Entity {
    pack_entity(e_index, version)
}
