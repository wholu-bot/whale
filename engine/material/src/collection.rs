//! Shared parameter collections (one 4 KB std140 block). Ported from
//! `MaterialParameterCollection.h/.cpp`.

use crate::hash::{hash_f32, hash_string, hash_u32, hash_u64, kMaterialHashOffset};
use crate::types::Vec4;

pub const kParameterCollectionBlockBytes: u32 = 4096;
pub const kMaxCollectionScalars: usize = 128;
pub const kMaxCollectionVectors: usize = 128;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CollectionLayout {
    pub scalar_count: u32,
    pub vector_count: u32,
    pub scalar_vector_count: u32,
    pub vector_offset: u32,
}

impl CollectionLayout {
    #[must_use]
    pub fn scalar_field_offset(&self, index: u32) -> u32 {
        (index / 4) * 16 + (index % 4) * 4
    }

    #[must_use]
    pub fn vector_field_offset(&self, index: u32) -> u32 {
        self.vector_offset + index * 16
    }

    #[must_use]
    pub fn bytes(&self) -> u32 {
        self.vector_offset + self.vector_count * 16
    }
}

#[derive(Clone, Debug, Default)]
pub struct CollectionParameter {
    pub name: String,
    pub value: Vec4,
}

#[derive(Clone, Debug, Default)]
pub struct MaterialCollectionDesc {
    pub id: u64,
    pub name: String,
    pub layout: CollectionLayout,
    pub content_hash: u64,
    pub scalar_names: Vec<String>,
    pub vector_names: Vec<String>,
}

impl MaterialCollectionDesc {
    #[must_use]
    pub fn scalar_index(&self, name: &str) -> Option<usize> {
        self.scalar_names.iter().position(|entry| entry == name)
    }

    #[must_use]
    pub fn vector_index(&self, name: &str) -> Option<usize> {
        self.vector_names.iter().position(|entry| entry == name)
    }
}

#[derive(Clone, Debug)]
pub struct ParameterCollection {
    name: String,
    id: u64,
    scalars: Vec<CollectionParameter>,
    vectors: Vec<CollectionParameter>,
    version: u32,
    layout_generation: u32,
}

impl ParameterCollection {
    #[must_use]
    pub fn new(name: impl Into<String>, id: u64) -> Self {
        Self {
            name: name.into(),
            id,
            scalars: Vec::new(),
            vectors: Vec::new(),
            version: 1,
            layout_generation: 1,
        }
    }

    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    #[must_use]
    pub fn id(&self) -> u64 {
        self.id
    }

    pub fn set_id(&mut self, id: u64) {
        self.id = id;
    }

    #[must_use]
    pub fn version(&self) -> u32 {
        self.version
    }

    #[must_use]
    pub fn layout_generation(&self) -> u32 {
        self.layout_generation
    }

    fn bump(&mut self, layout_changed: bool) {
        self.version = self.version.wrapping_add(1);
        if layout_changed {
            self.layout_generation = self.layout_generation.wrapping_add(1);
        }
    }

    fn name_in_use(&self, name: &str) -> bool {
        self.scalars
            .iter()
            .chain(self.vectors.iter())
            .any(|entry| entry.name == name)
    }

    pub fn add_scalar(&mut self, name: impl Into<String>, default_value: f32) -> bool {
        let name = name.into();
        if name.is_empty() || self.name_in_use(&name) || self.scalars.len() >= kMaxCollectionScalars
        {
            return false;
        }
        self.scalars.push(CollectionParameter {
            name,
            value: Vec4::new(default_value, 0.0, 0.0, 0.0),
        });
        self.bump(true);
        true
    }

    pub fn add_vector(&mut self, name: impl Into<String>, default_value: Vec4) -> bool {
        let name = name.into();
        if name.is_empty() || self.name_in_use(&name) || self.vectors.len() >= kMaxCollectionVectors
        {
            return false;
        }
        self.vectors.push(CollectionParameter {
            name,
            value: default_value,
        });
        self.bump(true);
        true
    }

    pub fn remove_scalar(&mut self, name: &str) -> bool {
        let before = self.scalars.len();
        self.scalars.retain(|entry| entry.name != name);
        if self.scalars.len() == before {
            return false;
        }
        self.bump(true);
        true
    }

    pub fn remove_vector(&mut self, name: &str) -> bool {
        let before = self.vectors.len();
        self.vectors.retain(|entry| entry.name != name);
        if self.vectors.len() == before {
            return false;
        }
        self.bump(true);
        true
    }

    pub fn set_scalar(&mut self, name: &str, value: f32) -> bool {
        let Some(index) = self.scalar_index(name) else {
            return false;
        };
        self.scalars[index].value = Vec4::new(value, 0.0, 0.0, 0.0);
        self.bump(false);
        true
    }

    pub fn set_vector(&mut self, name: &str, value: Vec4) -> bool {
        let Some(index) = self.vector_index(name) else {
            return false;
        };
        self.vectors[index].value = value;
        self.bump(false);
        true
    }

    #[must_use]
    pub fn find_scalar(&self, name: &str) -> Option<&CollectionParameter> {
        self.scalars.iter().find(|entry| entry.name == name)
    }

    #[must_use]
    pub fn find_vector(&self, name: &str) -> Option<&CollectionParameter> {
        self.vectors.iter().find(|entry| entry.name == name)
    }

    #[must_use]
    pub fn scalar_index(&self, name: &str) -> Option<usize> {
        self.scalars.iter().position(|entry| entry.name == name)
    }

    #[must_use]
    pub fn vector_index(&self, name: &str) -> Option<usize> {
        self.vectors.iter().position(|entry| entry.name == name)
    }

    #[must_use]
    pub fn scalars(&self) -> &[CollectionParameter] {
        &self.scalars
    }

    #[must_use]
    pub fn vectors(&self) -> &[CollectionParameter] {
        &self.vectors
    }

    #[must_use]
    pub fn layout(&self) -> CollectionLayout {
        let scalar_vector_count = self.scalars.len().div_ceil(4) as u32;
        CollectionLayout {
            scalar_count: self.scalars.len() as u32,
            vector_count: self.vectors.len() as u32,
            scalar_vector_count,
            // One vec4 is always reserved for the scalar array in generated
            // source, so the vector offset is stable even with no scalars.
            vector_offset: if scalar_vector_count == 0 {
                1
            } else {
                scalar_vector_count
            } * 16,
        }
    }

    #[must_use]
    pub fn content_hash(&self) -> u64 {
        let mut hash = hash_string(kMaterialHashOffset, "whale.material.collection.v1");
        hash = hash_u64(hash, self.id);
        hash = hash_string(hash, &self.name);
        hash = hash_u32(hash, self.version);
        hash = hash_u32(hash, self.layout_generation);
        hash = hash_u64(hash, self.scalars.len() as u64);
        for entry in &self.scalars {
            hash = hash_string(hash, &entry.name);
            hash = hash_f32(hash, entry.value.x);
        }
        hash = hash_u64(hash, self.vectors.len() as u64);
        for entry in &self.vectors {
            hash = hash_string(hash, &entry.name);
            hash = hash_f32(hash, entry.value.x);
            hash = hash_f32(hash, entry.value.y);
            hash = hash_f32(hash, entry.value.z);
            hash = hash_f32(hash, entry.value.w);
        }
        hash
    }

    #[must_use]
    pub fn describe(&self) -> MaterialCollectionDesc {
        MaterialCollectionDesc {
            id: self.id,
            name: self.name.clone(),
            layout: self.layout(),
            content_hash: self.content_hash(),
            scalar_names: self
                .scalars
                .iter()
                .map(|entry| entry.name.clone())
                .collect(),
            vector_names: self
                .vectors
                .iter()
                .map(|entry| entry.name.clone())
                .collect(),
        }
    }

    /// std140 bytes for the collection UBO: always exactly 4096 bytes.
    #[must_use]
    pub fn build_block(&self) -> Vec<u8> {
        let mut block = vec![0u8; kParameterCollectionBlockBytes as usize];
        let layout = self.layout();
        if layout.bytes() > kParameterCollectionBlockBytes {
            return block;
        }
        for (index, entry) in self.scalars.iter().enumerate() {
            let offset = layout.scalar_field_offset(index as u32) as usize;
            block[offset..offset + 4].copy_from_slice(&entry.value.x.to_le_bytes());
        }
        for (index, entry) in self.vectors.iter().enumerate() {
            let offset = layout.vector_field_offset(index as u32) as usize;
            for (component, value) in entry.value.to_array().iter().enumerate() {
                let at = offset + component * 4;
                block[at..at + 4].copy_from_slice(&value.to_le_bytes());
            }
        }
        block
    }
}
