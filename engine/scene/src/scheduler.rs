//! Deferred structural mutations + deterministic stage/batch scheduler,
//! ported from `CommandBuffer.h` and `SystemScheduler.h/.cpp`.
//!
//! Commands apply in submission order at batch flush; a command whose
//! entity went stale is dropped. `create` stays immediate. Access
//! conflicts are declared by component *name* in this port (the C++ uses
//! process-local type ids, which are never serialized).

use crate::entity::Entity;
use crate::registry::Scene;
use std::any::Any;

enum Command {
    Destroy(Entity),
    Add {
        info_idx: usize,
        entity: Entity,
        value: Box<dyn Any + Send>,
    },
    Remove {
        info_idx: usize,
        entity: Entity,
    },
}

#[derive(Default)]
pub struct CommandBuffer {
    commands: Vec<Command>,
}
impl CommandBuffer {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn create(&mut self, scene: &mut Scene) -> Entity {
        scene.create()
    }
    pub fn destroy(&mut self, entity: Entity) {
        self.commands.push(Command::Destroy(entity));
    }
    pub fn add<T: Clone + Default + Send + 'static>(
        &mut self,
        scene: &Scene,
        entity: Entity,
        value: T,
    ) -> bool {
        let Some(info_idx) = scene.components.index_for_type::<T>() else {
            return false;
        };
        self.commands.push(Command::Add {
            info_idx,
            entity,
            value: Box::new(value),
        });
        true
    }
    pub fn add_value(&mut self, info_idx: usize, entity: Entity, value: Box<dyn Any + Send>) {
        self.commands.push(Command::Add {
            info_idx,
            entity,
            value,
        });
    }
    pub fn remove<T: 'static>(&mut self, scene: &Scene, entity: Entity) -> bool {
        let Some(info_idx) = scene.components.index_for_type::<T>() else {
            return false;
        };
        self.commands.push(Command::Remove { info_idx, entity });
        true
    }
    pub fn remove_info(&mut self, info_idx: usize, entity: Entity) {
        self.commands.push(Command::Remove { info_idx, entity });
    }
    pub fn clear(&mut self) {
        self.commands.clear();
    }
    pub fn len(&self) -> usize {
        self.commands.len()
    }
    pub fn is_empty(&self) -> bool {
        self.commands.is_empty()
    }
    pub fn size(&self) -> usize {
        self.commands.len()
    }
    pub fn flush(&mut self, scene: &mut Scene) {
        let commands = std::mem::take(&mut self.commands);
        for command in commands {
            match command {
                Command::Destroy(entity) => {
                    if scene.valid(entity) {
                        scene.destroy(entity);
                    }
                }
                Command::Add {
                    info_idx,
                    entity,
                    value,
                } => {
                    if scene.valid(entity) {
                        scene.add_value(info_idx, entity, value);
                    }
                }
                Command::Remove { info_idx, entity } => {
                    if scene.valid(entity) {
                        scene.remove_info(info_idx, entity);
                    }
                }
            }
        }
    }
}

// ---- Scheduler ----
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SystemStage {
    FrameStart = 0,
    PrePhysics = 1,
    DuringPhysics = 2,
    PostPhysics = 3,
    FrameEnd = 4,
}
impl SystemStage {
    pub fn index(&self) -> usize {
        *self as usize
    }
    pub fn name(&self) -> &'static str {
        match self {
            SystemStage::FrameStart => "FrameStart",
            SystemStage::PrePhysics => "PrePhysics",
            SystemStage::DuringPhysics => "DuringPhysics",
            SystemStage::PostPhysics => "PostPhysics",
            SystemStage::FrameEnd => "FrameEnd",
        }
    }
}
pub const K_SYSTEM_STAGE_COUNT: usize = 5;

#[derive(Clone, Debug, Default)]
pub struct SystemAccess {
    pub reads: Vec<String>,
    pub writes: Vec<String>,
    pub exclusive: bool,
}
impl SystemAccess {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn read(mut self, name: &str) -> Self {
        self.reads.push(name.to_string());
        self
    }
    pub fn write(mut self, name: &str) -> Self {
        self.writes.push(name.to_string());
        self
    }
    pub fn exclusive(mut self) -> Self {
        self.exclusive = true;
        self
    }
    pub fn is_exclusive(&self) -> bool {
        self.exclusive || (self.reads.is_empty() && self.writes.is_empty())
    }
    pub fn conflicts_with(&self, other: &SystemAccess) -> bool {
        if self.is_exclusive() || other.is_exclusive() {
            return true;
        }
        for w in &self.writes {
            if other.writes.contains(w) || other.reads.contains(w) {
                return true;
            }
        }
        for w in &other.writes {
            if self.reads.contains(w) {
                return true;
            }
        }
        false
    }
}

pub type SystemRunFn = Box<dyn Fn(&mut Scene, &mut CommandBuffer)>;
pub type SystemHasWorkFn = Box<dyn Fn() -> bool>;

pub struct SystemDesc {
    pub name: String,
    pub stage: SystemStage,
    pub access: SystemAccess,
    pub after: Vec<String>,
    pub before: Vec<String>,
    pub run: Option<SystemRunFn>,
    pub has_work: Option<SystemHasWorkFn>,
}
impl SystemDesc {
    pub fn new(
        name: &str,
        stage: SystemStage,
        run: impl Fn(&mut Scene, &mut CommandBuffer) + 'static,
    ) -> Self {
        Self {
            name: name.to_string(),
            stage,
            access: SystemAccess::default(),
            after: Vec::new(),
            before: Vec::new(),
            run: Some(Box::new(run)),
            has_work: None,
        }
    }
}

#[derive(Default)]
pub struct SystemScheduler {
    systems: Vec<SystemDesc>,
    batches: Vec<Vec<Vec<u32>>>,
    built: bool,
}
impl SystemScheduler {
    pub fn new() -> Self {
        Self {
            systems: Vec::new(),
            batches: vec![Vec::new(); K_SYSTEM_STAGE_COUNT],
            built: false,
        }
    }
    pub fn add_system(&mut self, desc: SystemDesc) -> u32 {
        debug_assert!(!desc.name.is_empty(), "a system needs a name");
        debug_assert!(desc.run.is_some(), "a system needs a body");
        debug_assert!(
            self.find_system(&desc.name).is_none(),
            "duplicate system name"
        );
        let index = self.systems.len() as u32;
        self.systems.push(desc);
        self.built = false;
        index
    }
    pub fn clear(&mut self) {
        self.systems.clear();
        for stage in &mut self.batches {
            stage.clear();
        }
        self.built = false;
    }
    fn find_system(&self, name: &str) -> Option<u32> {
        self.systems
            .iter()
            .position(|s| s.name == name)
            .map(|i| i as u32)
    }
    pub fn system_count(&self) -> usize {
        self.systems.len()
    }
    pub fn system(&self, index: u32) -> &SystemDesc {
        &self.systems[index as usize]
    }
    pub fn batch_count(&self, stage: SystemStage) -> usize {
        self.batches[stage.index()].len()
    }
    pub fn batch_systems(&self, stage: SystemStage, batch: usize) -> &[u32] {
        &self.batches[stage.index()][batch]
    }
    pub fn build(&mut self) {
        if self.built {
            return;
        }
        self.built = true;
        for stage in &mut self.batches {
            stage.clear();
        }
        for stage_value in 0..K_SYSTEM_STAGE_COUNT {
            let stage = match stage_value {
                0 => SystemStage::FrameStart,
                1 => SystemStage::PrePhysics,
                2 => SystemStage::DuringPhysics,
                3 => SystemStage::PostPhysics,
                _ => SystemStage::FrameEnd,
            };
            let group: Vec<u32> = self
                .systems
                .iter()
                .enumerate()
                .filter(|(_, s)| s.stage == stage)
                .map(|(i, _)| i as u32)
                .collect();
            let count = group.len();
            if count == 0 {
                continue;
            }
            let mut edges = vec![vec![false; count]; count];
            let mut indegree = vec![0u32; count];
            let add_edge =
                |edges: &mut Vec<Vec<bool>>, indegree: &mut Vec<u32>, from: usize, to: usize| {
                    if from != to && !edges[from][to] {
                        edges[from][to] = true;
                        indegree[to] += 1;
                    }
                };
            let local_index = |name: &str| -> Option<usize> {
                group
                    .iter()
                    .position(|&g| self.systems[g as usize].name == name)
            };
            for (local, &global) in group.iter().enumerate() {
                let desc = &self.systems[global as usize];
                for before in &desc.before {
                    if let Some(target) = local_index(before) {
                        add_edge(&mut edges, &mut indegree, local, target);
                    }
                }
                for after in &desc.after {
                    if let Some(source) = local_index(after) {
                        add_edge(&mut edges, &mut indegree, source, local);
                    }
                }
            }
            for earlier in 0..count {
                for later in (earlier + 1)..count {
                    if self.systems[group[earlier] as usize]
                        .access
                        .conflicts_with(&self.systems[group[later] as usize].access)
                    {
                        add_edge(&mut edges, &mut indegree, earlier, later);
                    }
                }
            }
            let mut done = vec![false; count];
            let mut batch_of = vec![0u32; count];
            let mut max_batch = 0u32;
            for _step in 0..count {
                let mut pick: Option<usize> = None;
                for local in 0..count {
                    if done[local] || indegree[local] != 0 {
                        continue;
                    }
                    match pick {
                        None => pick = Some(local),
                        Some(cur) => {
                            let pick_exclusive =
                                self.systems[group[cur] as usize].access.is_exclusive();
                            let cand_exclusive =
                                self.systems[group[local] as usize].access.is_exclusive();
                            if pick_exclusive != cand_exclusive {
                                if !cand_exclusive {
                                    pick = Some(local);
                                }
                            } else if group[local] < group[cur] {
                                pick = Some(local);
                            }
                        }
                    }
                }
                let pick = match pick {
                    Some(p) => p,
                    None => {
                        // Cycle: break at earliest remaining registration.
                        let p = (0..count).find(|&l| !done[l]).unwrap();
                        indegree[p] = 0;
                        p
                    }
                };
                let mut batch = 0u32;
                for pred in 0..count {
                    if edges[pred][pick] {
                        batch = batch.max(batch_of[pred] + 1);
                    }
                }
                batch_of[pick] = batch;
                max_batch = max_batch.max(batch);
                done[pick] = true;
                for succ in 0..count {
                    if edges[pick][succ] && indegree[succ] > 0 {
                        indegree[succ] -= 1;
                    }
                }
            }
            let mut staged: Vec<Vec<u32>> = vec![Vec::new(); (max_batch + 1) as usize];
            for local in 0..count {
                staged[batch_of[local] as usize].push(group[local]);
            }
            self.batches[stage_value] = staged;
        }
    }
    pub fn run(&mut self, scene: &mut Scene) {
        self.build();
        // Take batches out to satisfy the borrow rules while systems run.
        let batches = std::mem::take(&mut self.batches);
        for stage in &batches {
            for batch in stage {
                let mut commands = CommandBuffer::new();
                let indices: Vec<u32> = batch.clone();
                for index in indices {
                    let skip = match &self.systems[index as usize].has_work {
                        Some(f) => !f(),
                        None => false,
                    };
                    if skip {
                        continue;
                    }
                    if let Some(run) = &self.systems[index as usize].run {
                        run(scene, &mut commands);
                    }
                }
                commands.flush(scene);
            }
        }
        self.batches = batches;
    }
}
