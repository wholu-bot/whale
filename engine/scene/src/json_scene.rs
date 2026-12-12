//! JSON scene format (`whalescene` v1/v2), ported from
//! `SceneSerialization.cpp`: deterministic pretty writer, full-parse
//! header validation, prepared-scene apply with payload probing,
//! external component codecs and text extensions with rollback.

use crate::binary::BinaryReader;
use crate::components::TransformComponent;
use crate::entity::{Entity, K_INVALID_ENTITY, K_INVALID_SERIAL_ENTITY};
use crate::json::{
    JsonValue, append_escaped, append_f32, append_hex, append_i32, append_u32, number_as_i32,
    number_as_u32, parse_hex, parse_json,
};
use crate::math::{Quat, Transform, Vec3};
use crate::registry::Scene;
use std::collections::{HashMap, HashSet};

pub const K_SCENE_JSON_VERSION: u32 = 2;
pub const K_SCENE_JSON_MIN_VERSION: u32 = 1;
pub const K_SCENE_JSON_FORMAT: &str = "whalescene";

// ---- Options ----
pub type ExternalSaveFn = dyn Fn(Entity) -> Option<Vec<u8>>;
pub type ExternalLoadFn = dyn Fn(Entity, &[u8]) -> bool;
pub type ExtensionSaveFn = dyn Fn(&dyn Fn(Entity) -> u32) -> Option<String>;
pub type ExtensionLoadFn = dyn Fn(u32, &str, &dyn Fn(u32) -> Option<Entity>) -> Result<(), String>;

pub struct SceneComponentCodec {
    pub name: String,
    pub version: u32,
    pub save: Box<ExternalSaveFn>,
    pub load: Box<ExternalLoadFn>,
    pub validate: Option<Box<ExternalLoadFn>>,
}
impl SceneComponentCodec {
    pub fn new(
        name: &str,
        version: u32,
        save: impl Fn(Entity) -> Option<Vec<u8>> + 'static,
        load: impl Fn(Entity, &[u8]) -> bool + 'static,
    ) -> Self {
        Self {
            name: name.to_string(),
            version,
            save: Box::new(save),
            load: Box::new(load),
            validate: None,
        }
    }
}

pub struct SceneTextExtension {
    pub name: String,
    pub version: u32,
    pub save: Box<ExtensionSaveFn>,
    pub load: Box<ExtensionLoadFn>,
    pub reset: Option<Box<dyn Fn()>>,
    pub rollback: Option<Box<dyn Fn()>>,
}
impl SceneTextExtension {
    pub fn new(
        name: &str,
        version: u32,
        save: impl Fn(&dyn Fn(Entity) -> u32) -> Option<String> + 'static,
        load: impl Fn(u32, &str, &dyn Fn(u32) -> Option<Entity>) -> Result<(), String> + 'static,
    ) -> Self {
        Self {
            name: name.to_string(),
            version,
            save: Box::new(save),
            load: Box::new(load),
            reset: None,
            rollback: None,
        }
    }
}

#[derive(Default)]
pub struct SceneSerializationOptions {
    pub external_components: Vec<SceneComponentCodec>,
    pub include_entity: Option<Box<dyn Fn(Entity) -> bool>>,
    pub extensions: Vec<SceneTextExtension>,
}

fn serial_assignment(
    scene: &Scene,
    options: &SceneSerializationOptions,
) -> (Vec<Entity>, HashMap<Entity, u32>) {
    let include = |e: Entity| -> bool {
        scene.valid(e)
            && options
                .include_entity
                .as_ref()
                .map(|f| f(e))
                .unwrap_or(true)
    };
    let mut serial: HashMap<Entity, u32> = HashMap::new();
    let mut next = 0u32;
    for e in scene.hierarchy_order() {
        if include(e) {
            if let std::collections::hash_map::Entry::Vacant(slot) = serial.entry(e) {
                slot.insert(next);
                next += 1;
            }
        }
    }
    for e in scene.entities() {
        if include(e) {
            if let std::collections::hash_map::Entry::Vacant(slot) = serial.entry(e) {
                slot.insert(next);
                next += 1;
            }
        }
    }
    let mut ordered = vec![K_INVALID_ENTITY; serial.len()];
    for (e, s) in &serial {
        ordered[*s as usize] = *e;
    }
    (ordered, serial)
}

pub fn save_scene_json(scene: &Scene, options: &SceneSerializationOptions) -> String {
    let (ordered, serial) = serial_assignment(scene, options);
    let to_serial =
        |e: Entity| -> u32 { serial.get(&e).copied().unwrap_or(K_INVALID_SERIAL_ENTITY) };

    struct Emitted {
        name: String,
        version: u32,
        text: String,
    }
    let mut emitted: Vec<Emitted> = Vec::new();
    for ext in &options.extensions {
        if ext.name.is_empty() {
            continue;
        }
        if let Some(text) = (ext.save)(&to_serial) {
            emitted.push(Emitted {
                name: ext.name.clone(),
                version: ext.version,
                text,
            });
        }
    }

    let mut out = String::with_capacity(1024 + ordered.len() * 256);
    out.push_str("{\n  \"format\": \"");
    out.push_str(K_SCENE_JSON_FORMAT);
    out.push_str("\",\n  \"version\": ");
    append_u32(&mut out, K_SCENE_JSON_VERSION);
    out.push_str(",\n  \"entities\": [\n");

    for (index, entity) in ordered.iter().enumerate() {
        let entity = *entity;
        if entity == K_INVALID_ENTITY {
            continue;
        }
        out.push_str("    {\n      \"id\": ");
        append_u32(&mut out, serial[&entity]);
        out.push_str(",\n      \"entity\": ");
        append_u32(&mut out, entity);
        let parent = scene.parent_of(entity);
        let parent_serial = serial.get(&parent);
        out.push_str(",\n      \"parent\": ");
        match parent_serial {
            Some(s) if parent != K_INVALID_ENTITY => append_i32(&mut out, *s as i32),
            _ => append_i32(&mut out, -1),
        }
        out.push_str(",\n      \"parent_entity\": ");
        append_u32(
            &mut out,
            if parent != K_INVALID_ENTITY && parent_serial.is_some() {
                parent
            } else {
                K_INVALID_ENTITY
            },
        );
        out.push_str(",\n      \"name\": ");
        match scene.name_of(entity) {
            Some(n) => append_escaped(&mut out, n),
            None => out.push_str("null"),
        }
        out.push_str(",\n      \"transform\": ");
        match scene.get::<TransformComponent>(entity) {
            Some(t) => {
                let local = t.local;
                out.push_str("{\"position\": [");
                append_f32(&mut out, local.position.x);
                out.push_str(", ");
                append_f32(&mut out, local.position.y);
                out.push_str(", ");
                append_f32(&mut out, local.position.z);
                out.push_str("], \"rotation\": [");
                append_f32(&mut out, local.rotation.x);
                out.push_str(", ");
                append_f32(&mut out, local.rotation.y);
                out.push_str(", ");
                append_f32(&mut out, local.rotation.z);
                out.push_str(", ");
                append_f32(&mut out, local.rotation.w);
                out.push_str("], \"scale\": [");
                append_f32(&mut out, local.scale.x);
                out.push_str(", ");
                append_f32(&mut out, local.scale.y);
                out.push_str(", ");
                append_f32(&mut out, local.scale.z);
                out.push_str("]}");
            }
            None => out.push_str("null"),
        }
        out.push_str(",\n      \"components\": [");
        let mut first = true;
        let append_component =
            |out: &mut String, first: &mut bool, name: &str, version: u32, payload: &[u8]| {
                out.push_str(if *first { "\n" } else { ",\n" });
                *first = false;
                out.push_str("        {\"name\": ");
                append_escaped(out, name);
                out.push_str(", \"version\": ");
                append_u32(out, version);
                out.push_str(", \"data\": ");
                append_hex(out, payload);
                out.push('}');
            };
        for info_idx in scene.components.sorted_indices() {
            if !scene.has_info(info_idx, entity) {
                continue;
            }
            let info = scene.components.info(info_idx);
            let mut payload = crate::binary::BinaryWriter::new();
            if let (Some(save), Some(value)) = (info.save, scene.value(info_idx, entity)) {
                save(value, &mut payload, &to_serial);
            }
            let (name, version) = (info.name.clone(), info.version);
            append_component(&mut out, &mut first, &name, version, payload.data());
        }
        for codec in &options.external_components {
            if codec.name.is_empty() {
                continue;
            }
            let Some(payload) = (codec.save)(entity) else {
                continue;
            };
            if let Some(validate) = &codec.validate {
                if !validate(entity, &payload) {
                    continue;
                }
            }
            append_component(
                &mut out,
                &mut first,
                &codec.name.clone(),
                codec.version,
                &payload,
            );
        }
        out.push_str(if first { "]\n" } else { "\n      ]\n" });
        out.push_str("    }");
        if index + 1 < ordered.len() {
            out.push(',');
        }
        out.push('\n');
    }

    out.push_str("  ]");
    if !emitted.is_empty() {
        out.push_str(",\n  \"extensions\": {\n");
        for (i, ext) in emitted.iter().enumerate() {
            out.push_str("    ");
            append_escaped(&mut out, &ext.name);
            out.push_str(": {\"version\": ");
            append_u32(&mut out, ext.version);
            out.push_str(", \"data\": ");
            append_escaped(&mut out, &ext.text);
            out.push('}');
            out.push_str(if i + 1 < emitted.len() { ",\n" } else { "\n" });
        }
        out.push_str("  }\n}\n");
    } else {
        out.push_str("\n}\n");
    }
    out
}

// ---- Loading ----
fn header_ok(root: &JsonValue) -> Result<(), String> {
    let JsonValue::Object(_) = root else {
        return Err("invalid scene JSON: root is not an object".to_string());
    };
    match root.find("format").and_then(|v| v.as_str()) {
        Some(f) if f == K_SCENE_JSON_FORMAT => {}
        _ => return Err("not an whalescene document".to_string()),
    }
    let version = number_as_u32(root.find("version"))
        .ok_or_else(|| "scene version is missing or invalid".to_string())?;
    if !(K_SCENE_JSON_MIN_VERSION..=K_SCENE_JSON_VERSION).contains(&version) {
        return Err(format!(
            "unsupported scene version {version} (supported: {K_SCENE_JSON_MIN_VERSION}..{K_SCENE_JSON_VERSION})"
        ));
    }
    match root.find("entities") {
        Some(JsonValue::Array(_)) => Ok(()),
        _ => Err("scene JSON has no entities array".to_string()),
    }
}

pub fn is_scene_json(json: &str) -> bool {
    match parse_json(json) {
        Ok(root) => header_ok(&root).is_ok(),
        Err(_) => false,
    }
}
pub fn count_scene_json_entities(json: &str) -> Option<u32> {
    let root = parse_json(json).ok()?;
    header_ok(&root).ok()?;
    root.find("entities")?.as_array().map(|a| a.len() as u32)
}

fn read_json_vec3(value: Option<&JsonValue>) -> Option<Vec3> {
    let arr = value?.as_array()?;
    if arr.len() < 3 {
        return None;
    }
    let mut out = [0f32; 3];
    for (i, el) in arr[..3].iter().enumerate() {
        let JsonValue::Number(n) = el else {
            return None;
        };
        if !n.is_finite() || n.abs() > f32::MAX as f64 {
            return None;
        }
        out[i] = *n as f32;
    }
    Some(Vec3::new(out[0], out[1], out[2]))
}

fn read_json_transform(value: &JsonValue) -> Result<Transform, String> {
    if value.as_object().is_none() {
        return Err("scene transform is not an object".to_string());
    }
    let mut local = Transform {
        position: read_json_vec3(value.find("position")).ok_or_else(|| {
            "scene transform position is missing, non-finite, or out of range".to_string()
        })?,
        scale: read_json_vec3(value.find("scale")).ok_or_else(|| {
            "scene transform scale is missing, non-finite, or out of range".to_string()
        })?,
        ..Transform::default()
    };
    if let Some(rotation) = value.find("rotation") {
        let arr = rotation
            .as_array()
            .ok_or_else(|| "scene transform rotation is malformed".to_string())?;
        if arr.len() < 4 {
            return Err("scene transform rotation is malformed".to_string());
        }
        let mut q = [0f64; 4];
        for (i, el) in arr[..4].iter().enumerate() {
            let JsonValue::Number(n) = el else {
                return Err("scene transform rotation is not finite".to_string());
            };
            if !n.is_finite() || n.abs() > f32::MAX as f64 {
                return Err("scene transform rotation is not finite".to_string());
            }
            q[i] = *n;
        }
        local.rotation = Quat::new(q[0] as f32, q[1] as f32, q[2] as f32, q[3] as f32);
    }
    Ok(local)
}

pub struct PreparedScene {
    root: JsonValue,
}
impl PreparedScene {
    pub fn entity_count(&self) -> u32 {
        self.root
            .find("entities")
            .and_then(|v| v.as_array())
            .map(|a| a.len() as u32)
            .unwrap_or(0)
    }
    pub fn apply(
        &self,
        scene: &mut Scene,
        options: &SceneSerializationOptions,
        additive: bool,
        mut created_entities: Option<&mut Vec<Entity>>,
    ) -> Result<(), String> {
        let entities = self
            .root
            .find("entities")
            .and_then(|v| v.as_array())
            .ok_or_else(|| "scene JSON has no entities array".to_string())?
            .clone();

        struct Record {
            id: u32,
            entity: Entity,
            parent_id: i32,
            parent_entity: Entity,
            node_index: usize,
        }
        let mut records: Vec<Record> = Vec::new();
        let mut used_ids: HashSet<u32> = HashSet::new();
        let mut used_entities: HashSet<Entity> = HashSet::new();
        let probe_from_serial = |_: u32| -> Option<Entity> { None };

        for (node_index, node) in entities.iter().enumerate() {
            if node.as_object().is_none() {
                return Err("scene entity is not an object".to_string());
            }
            let id = number_as_u32(node.find("id"))
                .filter(|id| used_ids.insert(*id))
                .ok_or_else(|| "scene entity id is missing or duplicated".to_string())?;
            let mut record_entity = K_INVALID_ENTITY;
            if let Some(raw) = number_as_u32(node.find("entity")) {
                if raw != K_INVALID_ENTITY {
                    if !used_entities.insert(raw) {
                        return Err("scene entity handle is duplicated".to_string());
                    }
                    record_entity = raw;
                }
            }
            let mut parent_id = -1i32;
            if node.find("parent").is_some() {
                parent_id = number_as_i32(node.find("parent"))
                    .ok_or_else(|| "scene entity parent id is invalid".to_string())?;
            }
            let parent_entity =
                number_as_u32(node.find("parent_entity")).unwrap_or(K_INVALID_ENTITY);

            // Validate registered component payloads with a probe decode.
            if let Some(list) = node.find("components").and_then(|v| v.as_array()) {
                for component in list {
                    if component.as_object().is_none() {
                        return Err("scene component record is not an object".to_string());
                    }
                    let data = component
                        .find("data")
                        .and_then(|v| v.as_str())
                        .ok_or_else(|| "scene component record has no data".to_string())?;
                    let payload = parse_hex(data)
                        .map_err(|_| "scene component data is not valid hex".to_string())?;
                    let (Some(name), Some(version)) = (
                        component.find("name").and_then(|v| v.as_str()),
                        number_as_u32(component.find("version")),
                    ) else {
                        continue;
                    };
                    let Some(info_idx) = scene.components.find_index(name) else {
                        continue;
                    };
                    let info = scene.components.info(info_idx).clone();
                    if info.version != version || info.load.is_none() {
                        continue;
                    }
                    let mut probe = info.make_default();
                    let mut reader = BinaryReader::new(&payload);
                    let load = info.load.unwrap();
                    if !load(
                        &mut reader,
                        payload.len() as u32,
                        probe.as_mut(),
                        &probe_from_serial,
                    ) || !reader.at_end()
                    {
                        return Err(format!("scene component payload is invalid for '{name}'"));
                    }
                }
            }
            if let Some(transform) = node.find("transform") {
                if *transform != JsonValue::Null {
                    read_json_transform(transform)?;
                }
            }
            records.push(Record {
                id,
                entity: record_entity,
                parent_id,
                parent_entity,
                node_index,
            });
        }

        let mut by_id: HashMap<u32, Entity> = HashMap::new();
        for record in &records {
            let entity = if record.entity != K_INVALID_ENTITY
                && !scene.valid(record.entity)
                && scene.restore(record.entity)
            {
                record.entity
            } else {
                scene.create()
            };
            by_id.insert(record.id, entity);
            if additive {
                if let Some(created) = created_entities.as_deref_mut() {
                    created.push(entity);
                }
            }
        }
        let from_serial = |serial_id: u32| -> Option<Entity> { by_id.get(&serial_id).copied() };

        for record in &records {
            let entity = by_id[&record.id];
            if !scene.valid(entity) {
                continue;
            }
            let node = &entities[record.node_index];
            if let Some(name) = node.find("name").and_then(|v| v.as_str()) {
                let _ = scene.set_name(entity, name);
            }
            if let Some(list) = node.find("components").and_then(|v| v.as_array()) {
                for component in list {
                    let (Some(name), Some(version)) = (
                        component.find("name").and_then(|v| v.as_str()),
                        number_as_u32(component.find("version")),
                    ) else {
                        continue;
                    };
                    let data = component
                        .find("data")
                        .and_then(|v| v.as_str())
                        .unwrap_or("");
                    let Ok(payload) = parse_hex(data) else {
                        continue;
                    };
                    if let Some(info_idx) = scene.components.find_index(name) {
                        let info = scene.components.info(info_idx).clone();
                        if info.version != version || info.load.is_none() {
                            continue;
                        }
                        if scene.has_info(info_idx, entity) {
                            continue;
                        }
                        let mut value = info.make_default();
                        let mut reader = BinaryReader::new(&payload);
                        let load = info.load.unwrap();
                        if !load(
                            &mut reader,
                            payload.len() as u32,
                            value.as_mut(),
                            &from_serial,
                        ) || !reader.at_end()
                        {
                            return Err(format!("scene component payload is invalid for '{name}'"));
                        }
                        scene.add_value(info_idx, entity, value);
                        continue;
                    }
                    let Some(codec) = options.external_components.iter().find(|c| c.name == name)
                    else {
                        continue;
                    };
                    if codec.version != version {
                        continue;
                    }
                    let _ = (codec.load)(entity, &payload);
                }
            }
            if let Some(transform) = node.find("transform") {
                if *transform != JsonValue::Null {
                    let local = read_json_transform(transform)?;
                    if !scene.has::<TransformComponent>(entity) {
                        scene.add_transform(entity);
                    }
                    scene.set_local_transform(entity, local);
                }
            }
        }

        for record in &records {
            let child = by_id[&record.id];
            let mut parent = K_INVALID_ENTITY;
            if record.parent_id >= 0 {
                if let Some(p) = by_id.get(&(record.parent_id as u32)) {
                    parent = *p;
                }
            } else if record.parent_entity != K_INVALID_ENTITY && scene.valid(record.parent_entity)
            {
                parent = record.parent_entity;
            }
            if parent == K_INVALID_ENTITY || parent == child || !scene.valid(parent) {
                continue;
            }
            if !scene.has::<TransformComponent>(child) {
                scene.add_transform(child);
            }
            if !scene.has::<TransformComponent>(parent) {
                scene.add_transform(parent);
            }
            let _ = scene.set_parent(child, parent);
        }

        // Extensions with reverse-order rollback on failure.
        if let Some(extensions) = self.root.find("extensions") {
            if !options.extensions.is_empty() {
                let Some(ext_obj) = extensions.as_object() else {
                    return Err("scene extensions are not an object".to_string());
                };
                let mut applied: Vec<usize> = Vec::new();
                let rollback = |scene_options: &SceneSerializationOptions, applied: &[usize]| {
                    for &i in applied.iter().rev() {
                        if let Some(rb) = &scene_options.extensions[i].rollback {
                            rb();
                        }
                    }
                };
                for (i, ext) in options.extensions.iter().enumerate() {
                    if ext.name.is_empty() {
                        continue;
                    }
                    let Some(record) = ext_obj.iter().find(|(k, _)| *k == ext.name).map(|(_, v)| v)
                    else {
                        continue;
                    };
                    if record.as_object().is_none() {
                        rollback(options, &applied);
                        return Err(format!("scene extension '{}' is not an object", ext.name));
                    }
                    let version = number_as_u32(record.find("version"));
                    let data = record.find("data").and_then(|v| v.as_str());
                    let (Some(version), Some(data)) = (version, data) else {
                        rollback(options, &applied);
                        return Err(format!("scene extension '{}' is malformed", ext.name));
                    };
                    if let Err(e) = (ext.load)(version, data, &from_serial) {
                        rollback(options, &applied);
                        return Err(if e.is_empty() {
                            format!("scene extension '{}' failed to load", ext.name)
                        } else {
                            e
                        });
                    }
                    applied.push(i);
                }
            }
        }

        scene.resolve_transforms();
        Ok(())
    }
}

pub fn prepare_scene(json: &str) -> Result<PreparedScene, String> {
    let root = parse_json(json).map_err(|e| format!("invalid scene JSON: {e}"))?;
    header_ok(&root)?;
    Ok(PreparedScene { root })
}

pub fn load_scene_json(
    scene: &mut Scene,
    json: &str,
    options: &SceneSerializationOptions,
) -> Result<(), String> {
    for ext in &options.extensions {
        if let Some(reset) = &ext.reset {
            reset();
        }
    }
    let prepared = prepare_scene(json)?;
    let backup = scene.deep_clone();
    scene.clear();
    match prepared.apply(scene, options, false, None) {
        Ok(()) => Ok(()),
        Err(e) => {
            let mut backup = backup;
            scene.swap_contents(&mut backup);
            Err(e)
        }
    }
}

pub fn load_scene_json_additive(
    scene: &mut Scene,
    json: &str,
    options: &SceneSerializationOptions,
    mut created_entities: Option<&mut Vec<Entity>>,
) -> Result<(), String> {
    if let Some(created) = created_entities.as_deref_mut() {
        created.clear();
    }
    for ext in &options.extensions {
        if let Some(reset) = &ext.reset {
            reset();
        }
    }
    let prepared = prepare_scene(json)?;
    prepared.apply(scene, options, true, created_entities)
}
