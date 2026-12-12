//! Deferred structural mutations ported from
//! `engine/ecs/{include,src}/CommandBuffer.*`.

use std::thread::ThreadId;

use crate::manager::EntityManager;
use crate::observer::{ObservedOperation, ObserverManager};
use crate::types::{EntityHandle, TypeId, kInvalidType};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    CreateEntity = 0,
    DestroyEntity = 1,
    AddFragment = 2,
    RemoveFragment = 3,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Command {
    pub kind: Kind,
    pub entity: EntityHandle,
    pub ty: TypeId,
    pub chunk_memory: u32,
    pub fragments: Vec<TypeId>,
}

impl Default for Command {
    fn default() -> Self {
        Self {
            kind: Kind::CreateEntity,
            entity: EntityHandle::default(),
            ty: kInvalidType,
            chunk_memory: 0,
            fragments: Vec::new(),
        }
    }
}

pub struct CommandBuffer<'a> {
    commands: Vec<Command>,
    manager: &'a mut EntityManager,
    observers: Option<&'a ObserverManager>,
    owner: ThreadId,
    flushing: bool,
    last_executed: u32,
    last_aborted: u32,
    rejected: u32,
}

impl<'a> CommandBuffer<'a> {
    #[must_use]
    pub fn new(manager: &'a mut EntityManager, observers: Option<&'a ObserverManager>) -> Self {
        Self {
            commands: Vec::new(),
            manager,
            observers,
            owner: std::thread::current().id(),
            flushing: false,
            last_executed: 0,
            last_aborted: 0,
            rejected: 0,
        }
    }

    fn accepts_push(&self) -> bool {
        !self.flushing && std::thread::current().id() == self.owner
    }

    fn notify(&self, operation: ObservedOperation, types: &[TypeId], entity: EntityHandle) {
        if let Some(observers) = self.observers {
            observers.notify(operation, types, entity);
        }
    }

    fn reject(&mut self) {
        self.rejected += 1;
    }

    fn already_pending(&self, kind: Kind, entity: EntityHandle, ty: TypeId) -> bool {
        self.commands
            .iter()
            .any(|command| command.kind == kind && command.entity == entity && command.ty == ty)
    }

    pub fn push_create(&mut self, fragments: &[TypeId], chunk_memory: u32) {
        if !self.accepts_push() {
            self.reject();
            return;
        }
        self.commands.push(Command {
            kind: Kind::CreateEntity,
            fragments: fragments.to_vec(),
            chunk_memory,
            ..Command::default()
        });
        self.notify(
            ObservedOperation::CreateEntity,
            &[],
            EntityHandle::default(),
        );
    }

    pub fn push_destroy(&mut self, entity: EntityHandle) {
        if !self.accepts_push() {
            self.reject();
            return;
        }
        self.commands.push(Command {
            kind: Kind::DestroyEntity,
            entity,
            ..Command::default()
        });
        self.notify(ObservedOperation::DestroyEntity, &[], entity);
    }

    pub fn push_add(&mut self, entity: EntityHandle, ty: TypeId) {
        if !self.accepts_push() {
            self.reject();
            return;
        }
        if self.manager.has_fragment(entity, ty)
            || self.already_pending(Kind::AddFragment, entity, ty)
        {
            return;
        }
        self.commands.push(Command {
            kind: Kind::AddFragment,
            entity,
            ty,
            ..Command::default()
        });
        self.notify(ObservedOperation::AddFragment, &[ty], entity);
    }

    pub fn push_remove(&mut self, entity: EntityHandle, ty: TypeId) {
        if !self.accepts_push() {
            self.reject();
            return;
        }
        if !self.manager.has_fragment(entity, ty)
            || self.already_pending(Kind::RemoveFragment, entity, ty)
        {
            return;
        }
        self.commands.push(Command {
            kind: Kind::RemoveFragment,
            entity,
            ty,
            ..Command::default()
        });
        self.notify(ObservedOperation::RemoveFragment, &[ty], entity);
    }

    /// The caller registers component columns for every type a create command
    /// may introduce, mirroring the C++ `fragment_type<T>() registration.
    pub fn flush_with(
        &mut self,
        max_iterations: u32,
        register: &dyn Fn(&mut EntityManager, u32),
    ) -> bool {
        self.last_executed = 0;
        self.last_aborted = 0;
        if self.commands.is_empty() {
            return false;
        }
        self.flushing = true;
        let mut iterations = 0;
        while !self.commands.is_empty() && iterations < max_iterations {
            iterations += 1;
            let batch = std::mem::take(&mut self.commands);
            let new_commands = self.commands.len();
            for command in &batch {
                match command.kind {
                    Kind::CreateEntity => {
                        let fragments = command.fragments.clone();
                        let chunk_memory = command.chunk_memory;
                        let _ = self.manager.create_entity_with(
                            &fragments,
                            chunk_memory,
                            |manager, id| register(manager, id),
                        );
                    }
                    Kind::DestroyEntity => {
                        let _ = self.manager.destroy_entity(command.entity);
                    }
                    Kind::AddFragment => {
                        let entity = command.entity;
                        let ty = command.ty;
                        let _ = self
                            .manager
                            .move_to_archetype_with(entity, ty, true, register);
                    }
                    Kind::RemoveFragment => {
                        let entity = command.entity;
                        let ty = command.ty;
                        let _ = self
                            .manager
                            .move_to_archetype_with(entity, ty, false, register);
                    }
                }
                self.last_executed += 1;
            }
            if self.commands.len() > new_commands {
                self.last_aborted = self.commands.len() as u32 - new_commands as u32;
            }
        }
        self.flushing = false;
        self.last_executed > 0 || !self.commands.is_empty()
    }

    #[must_use]
    pub fn pending_count(&self) -> u32 {
        self.commands.len() as u32
    }

    #[must_use]
    pub fn is_flushing(&self) -> bool {
        self.flushing
    }

    #[must_use]
    pub fn last_flush_executed(&self) -> u32 {
        self.last_executed
    }

    #[must_use]
    pub fn last_flush_aborted(&self) -> u32 {
        self.last_aborted
    }

    #[must_use]
    pub fn rejected_pushes(&self) -> u32 {
        self.rejected
    }

    #[must_use]
    pub fn stream_fingerprint(&self) -> String {
        let mut out = String::with_capacity(self.commands.len() * 24);
        for command in &self.commands {
            out.push_str(&format!(
                "{}:{}.{}.{};",
                command.kind as u8, command.entity.index, command.entity.serial, command.ty
            ));
        }
        out
    }

    #[must_use]
    pub fn take_commands(&mut self) -> Vec<Command> {
        std::mem::take(&mut self.commands)
    }

    pub fn adopt_commands(&mut self, commands: Vec<Command>) {
        if self.flushing {
            self.reject();
            return;
        }
        self.commands.extend(commands);
    }

    pub fn append_from(&mut self, other: &mut Self) {
        if std::ptr::eq(self, other) {
            return;
        }
        let commands = other.take_commands();
        self.adopt_commands(commands);
        other.last_executed = 0;
    }
}
