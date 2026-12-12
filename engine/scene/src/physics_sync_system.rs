//! Physics sync system, ported from `PhysicsSyncSystem.cpp`:
//! copies gameplay state into the physics backend before a fixed
//! step and writes simulated transforms back afterwards. Root
//! entities only; destroyed entities queue body destruction at the
//! next step boundary (sync_out slot sweep).

use crate::entity::{K_INVALID_ENTITY, entity_index};
use crate::extra_components::{DestructibleComponent, JointComponent};
use crate::math::{Quat, Vec3};
use crate::physics_components::{
    BodyDesc, CharacterDesc, Layer, MotionType, PhysicsBackend, RigidBodyComponent,
    is_debris_user_data,
};
use crate::registry::Scene;

fn joint_scene_valid(handle: crate::extra_components::JointHandle) -> bool {
    !(handle.index == u32::MAX || (handle.index == 0 && handle.generation == 0))
}
fn joint_to_backend(
    handle: crate::extra_components::JointHandle,
) -> crate::physics_components::JointHandle {
    crate::physics_components::JointHandle::new(handle.index, handle.generation)
}
fn joint_from_backend(
    handle: crate::physics_components::JointHandle,
) -> crate::extra_components::JointHandle {
    crate::extra_components::JointHandle {
        index: handle.index,
        generation: handle.generation,
    }
}

fn same_position(a: Vec3, b: Vec3) -> bool {
    (a - b).length_squared() <= 1.0e-8
}
fn same_rotation(a: Quat, b: Quat) -> bool {
    (a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w).abs() >= 1.0 - 1.0e-6
}

fn make_body_desc(
    entity: u64,
    body: &RigidBodyComponent,
    position: Vec3,
    rotation: Quat,
) -> BodyDesc {
    BodyDesc {
        shape: body.shape,
        motion: body.motion,
        layer: body.layer,
        position,
        rotation,
        user_data: entity,
        mass: body.mass,
        center_of_mass_offset: body.center_of_mass_offset,
        friction: body.friction,
        restitution: body.restitution,
        linear_damping: body.linear_damping,
        angular_damping: body.angular_damping,
        allow_sleep: body.allow_sleep,
        ccd: body.ccd,
        sensor: body.sensor,
        allow_motion_change: body.allow_motion_change,
    }
}

fn make_character_desc(
    entity: u64,
    character: &crate::physics_components::CharacterComponent,
) -> CharacterDesc {
    CharacterDesc {
        radius: character.radius,
        half_height: character.half_height,
        max_slope_deg: character.max_slope_deg,
        step_height: character.step_height,
        mass: character.mass,
        max_strength: character.max_strength,
        jump_speed: character.jump_speed,
        gravity_scale: character.gravity_scale,
        inner_body: character.inner_body,
        layer: Layer::Character,
        user_data: entity,
    }
}

pub struct PhysicsSyncSystem<B: PhysicsBackend> {
    backend: B,
    pub parented_skips: u32,
}

impl<B: PhysicsBackend> PhysicsSyncSystem<B> {
    #[must_use]
    pub fn new(backend: B) -> Self {
        Self {
            backend,
            parented_skips: 0,
        }
    }
    #[must_use]
    pub fn backend(&mut self) -> &mut B {
        &mut self.backend
    }
    #[must_use]
    pub fn backend_ref(&self) -> &B {
        &self.backend
    }

    pub fn sync_in(&mut self, scene: &mut Scene, fixed_dt: f32) {
        let entities = scene.entities();
        for entity in entities {
            // ---- Rigid body ----
            let parented = scene.parent_of(entity) != K_INVALID_ENTITY;
            if scene.has::<RigidBodyComponent>(entity) {
                let Some(transform) = scene
                    .get::<crate::components::TransformComponent>(entity)
                    .copied()
                else {
                    continue;
                };
                if parented {
                    self.parented_skips += 1;
                    continue;
                }
                if let Some(destructible) = scene.get::<DestructibleComponent>(entity) {
                    if destructible.broken {
                        if let Some(body) = scene.get_mut::<RigidBodyComponent>(entity) {
                            body.body = crate::physics_components::K_INVALID_BODY;
                        }
                        continue;
                    }
                }
                let local = transform.local;
                let body_component = scene
                    .get::<RigidBodyComponent>(entity)
                    .expect("body")
                    .clone();
                if !body_component.body.valid() {
                    let desc = make_body_desc(
                        u64::from(entity),
                        &body_component,
                        local.position,
                        local.rotation,
                    );
                    let handle = self.backend.create_body(&desc);
                    if let Some(body) = scene.get_mut::<RigidBodyComponent>(entity) {
                        body.body = handle;
                        body.prev_position = local.position;
                        body.curr_position = local.position;
                        body.prev_rotation = local.rotation;
                        body.curr_rotation = local.rotation;
                    }
                } else if body_component.teleport_requested {
                    self.backend.set_body_position(
                        body_component.body,
                        local.position,
                        local.rotation,
                        true,
                    );
                    if let Some(body) = scene.get_mut::<RigidBodyComponent>(entity) {
                        body.teleport_requested = false;
                        body.prev_position = local.position;
                        body.curr_position = local.position;
                        body.prev_rotation = local.rotation;
                        body.curr_rotation = local.rotation;
                    }
                } else {
                    match body_component.motion {
                        MotionType::Dynamic => {
                            if let Some(body) = scene.get_mut::<RigidBodyComponent>(entity) {
                                body.prev_position = body.curr_position;
                                body.prev_rotation = body.curr_rotation;
                            }
                        }
                        MotionType::Kinematic => {
                            if let Some(body) = scene.get_mut::<RigidBodyComponent>(entity) {
                                body.prev_position = body.curr_position;
                                body.prev_rotation = body.curr_rotation;
                            }
                            self.backend.move_kinematic(
                                body_component.body,
                                local.position,
                                local.rotation,
                                fixed_dt,
                            );
                        }
                        MotionType::Static => {
                            if !same_position(local.position, body_component.curr_position)
                                || !same_rotation(local.rotation, body_component.curr_rotation)
                            {
                                self.backend.set_body_position(
                                    body_component.body,
                                    local.position,
                                    local.rotation,
                                    true,
                                );
                                if let Some(body) = scene.get_mut::<RigidBodyComponent>(entity) {
                                    body.prev_position = local.position;
                                    body.curr_position = local.position;
                                    body.prev_rotation = local.rotation;
                                    body.curr_rotation = local.rotation;
                                }
                            }
                        }
                    }
                }
            }

            // ---- Character ----
            if scene.has::<crate::physics_components::CharacterComponent>(entity) {
                let Some(transform) = scene
                    .get::<crate::components::TransformComponent>(entity)
                    .copied()
                else {
                    continue;
                };
                if parented {
                    self.parented_skips += 1;
                    continue;
                }
                let character = scene
                    .get::<crate::physics_components::CharacterComponent>(entity)
                    .expect("character")
                    .clone();
                if !character.character.valid() {
                    let desc = make_character_desc(u64::from(entity), &character);
                    let handle = self.backend.create_character(
                        &desc,
                        transform.local.position,
                        transform.local.rotation,
                    );
                    if let Some(c) =
                        scene.get_mut::<crate::physics_components::CharacterComponent>(entity)
                    {
                        c.character = handle;
                    }
                }
                let character = scene
                    .get::<crate::physics_components::CharacterComponent>(entity)
                    .expect("character")
                    .clone();
                if character.character.valid() {
                    self.backend.set_character_input(
                        character.character,
                        character.desired_velocity,
                        character.want_jump,
                    );
                }
            }

            // ---- Vehicle ----
            if scene.has::<crate::physics_components::VehicleComponent>(entity) {
                let body_component = scene.get::<RigidBodyComponent>(entity).cloned();
                let invalid_setup = body_component.is_none()
                    || !body_component.as_ref().expect("body").body.valid()
                    || body_component.as_ref().expect("body").motion != MotionType::Dynamic;
                if invalid_setup {
                    let vehicle = scene
                        .get_mut::<crate::physics_components::VehicleComponent>(entity)
                        .expect("vehicle");
                    if vehicle.vehicle.valid() {
                        let handle = vehicle.vehicle;
                        vehicle.vehicle = crate::physics_components::K_INVALID_VEHICLE;
                        self.backend.destroy_vehicle(handle);
                    }
                    vehicle.state = Default::default();
                    vehicle.wheel_count = 0;
                    continue;
                }
                let body_handle = body_component.expect("body").body;
                let mut vehicle = scene
                    .get_mut::<crate::physics_components::VehicleComponent>(entity)
                    .expect("vehicle")
                    .clone();
                if vehicle.vehicle.valid() && vehicle.settings.body != body_handle {
                    let handle = vehicle.vehicle;
                    vehicle.vehicle = crate::physics_components::K_INVALID_VEHICLE;
                    self.backend.destroy_vehicle(handle);
                    if let Some(v) =
                        scene.get_mut::<crate::physics_components::VehicleComponent>(entity)
                    {
                        v.vehicle = crate::physics_components::K_INVALID_VEHICLE;
                    }
                }
                if !vehicle.vehicle.valid() {
                    vehicle.settings.body = body_handle;
                    vehicle.settings.user_data = u64::from(entity);
                    let handle = self.backend.create_vehicle(&vehicle.settings);
                    vehicle.vehicle = handle;
                    if let Some(v) =
                        scene.get_mut::<crate::physics_components::VehicleComponent>(entity)
                    {
                        v.settings = vehicle.settings;
                        v.vehicle = handle;
                    }
                }
                if vehicle.vehicle.valid() {
                    self.backend
                        .set_vehicle_input(vehicle.vehicle, vehicle.input);
                }
            }
        }

        // ---- Second pass: joints need both body handles. ----
        for entity in scene.entities() {
            let Some(component) = scene.get::<JointComponent>(entity).cloned() else {
                continue;
            };
            let resolve = |scene: &Scene,
                           e: crate::entity::Entity|
             -> Option<crate::physics_components::BodyHandle> {
                let body = scene.get::<RigidBodyComponent>(e)?;
                if !body.body.valid() {
                    None
                } else {
                    Some(body.body)
                }
            };
            let destroy_current =
                |this: &mut Self, scene: &mut Scene, entity: crate::entity::Entity| {
                    if let Some(c) = scene.get::<JointComponent>(entity) {
                        if joint_scene_valid(c.joint) {
                            let handle = joint_to_backend(c.joint);
                            this.backend.destroy_joint(handle);
                            if let Some(c) = scene.get_mut::<JointComponent>(entity) {
                                c.joint =
                                    joint_from_backend(crate::physics_components::K_INVALID_JOINT);
                            }
                        }
                    }
                };
            let body_a = if component.body_a == K_INVALID_ENTITY {
                None
            } else {
                resolve(scene, component.body_a)
            };
            let Some(body_a) = body_a else {
                destroy_current(self, scene, entity);
                continue;
            };
            let body_b = if component.body_b == K_INVALID_ENTITY {
                Some(crate::physics_components::K_INVALID_BODY)
            } else {
                match resolve(scene, component.body_b) {
                    Some(handle) => Some(handle),
                    None => {
                        destroy_current(self, scene, entity);
                        continue;
                    }
                }
            };
            let body_b = body_b.expect("body_b");
            let settings = component.settings;
            let handles_changed = !joint_scene_valid(component.joint)
                || settings.body_a.index != body_a.index
                || settings.body_a.generation != body_a.generation
                || settings.body_b.index != body_b.index
                || settings.body_b.generation != body_b.generation;
            if !handles_changed {
                continue;
            }
            destroy_current(self, scene, entity);
            let mut desc = settings;
            desc.body_a = crate::extra_components::BodyHandle {
                index: body_a.index,
                generation: body_a.generation,
            };
            desc.body_b = crate::extra_components::BodyHandle {
                index: body_b.index,
                generation: body_b.generation,
            };
            desc.user_data = u64::from(entity);
            let handle = self.backend.create_joint(&desc);
            if let Some(c) = scene.get_mut::<JointComponent>(entity) {
                c.joint = joint_from_backend(handle);
                c.settings.body_a = desc.body_a;
                c.settings.body_b = desc.body_b;
                c.settings.user_data = desc.user_data;
            }
        }
        let _ = entity_index(K_INVALID_ENTITY);
    }

    pub fn sync_out(&mut self, scene: &mut Scene) {
        // Bodies.
        for handle in self.backend.body_slot_handles() {
            if !handle.valid() {
                continue;
            }
            let user_data = self.backend.body_user_data(handle);
            if is_debris_user_data(user_data) {
                continue;
            }
            let entity = user_data as crate::entity::Entity;
            if !scene.valid(entity)
                || !scene.has::<RigidBodyComponent>(entity)
                || !scene.has::<crate::components::TransformComponent>(entity)
            {
                self.backend.destroy_body(handle);
                continue;
            }
            let motion = scene
                .get::<RigidBodyComponent>(entity)
                .expect("body")
                .motion;
            if motion == MotionType::Static {
                continue;
            }
            let state = self.backend.get_body_state(handle);
            {
                let body = scene.get_mut::<RigidBodyComponent>(entity).expect("body");
                if !state.active {
                    body.prev_position = state.position;
                    body.curr_position = state.position;
                    body.prev_rotation = state.rotation;
                    body.curr_rotation = state.rotation;
                } else {
                    body.curr_position = state.position;
                    body.curr_rotation = state.rotation;
                }
            }
            let scale = scene
                .get::<crate::components::TransformComponent>(entity)
                .expect("transform")
                .local
                .scale;
            let _ = scene.set_local_transform(
                entity,
                crate::math::Transform {
                    position: state.position,
                    rotation: state.rotation,
                    scale,
                },
            );
        }

        // Joints.
        for handle in self.backend.joint_slot_handles() {
            if !handle.valid() {
                continue;
            }
            let entity = self.backend.joint_user_data(handle) as crate::entity::Entity;
            if !scene.valid(entity) || !scene.has::<JointComponent>(entity) {
                self.backend.destroy_joint(handle);
                continue;
            }
            if joint_to_backend(scene.get::<JointComponent>(entity).expect("joint").joint) != handle
            {
                self.backend.destroy_joint(handle);
            }
        }

        // Characters.
        for handle in self.backend.character_slot_handles() {
            if !handle.valid() {
                continue;
            }
            let entity = self.backend.character_user_data(handle) as crate::entity::Entity;
            if !scene.valid(entity)
                || !scene.has::<crate::physics_components::CharacterComponent>(entity)
                || !scene.has::<crate::components::TransformComponent>(entity)
            {
                self.backend.destroy_character(handle);
                continue;
            }
            let state = self.backend.get_character_state(handle);
            {
                let character = scene
                    .get_mut::<crate::physics_components::CharacterComponent>(entity)
                    .expect("character");
                character.on_ground = state.on_ground;
                character.on_steep_ground = state.on_steep_ground;
            }
            let scale = scene
                .get::<crate::components::TransformComponent>(entity)
                .expect("transform")
                .local
                .scale;
            let _ = scene.set_local_transform(
                entity,
                crate::math::Transform {
                    position: state.position,
                    rotation: state.rotation,
                    scale,
                },
            );
        }

        // Vehicles.
        for handle in self.backend.vehicle_slot_handles() {
            if !handle.valid() {
                continue;
            }
            let entity = self.backend.vehicle_user_data(handle) as crate::entity::Entity;
            if !scene.valid(entity)
                || !scene.has::<crate::physics_components::VehicleComponent>(entity)
                || !scene.has::<RigidBodyComponent>(entity)
            {
                self.backend.destroy_vehicle(handle);
                continue;
            }
            let current = scene
                .get::<crate::physics_components::VehicleComponent>(entity)
                .expect("vehicle")
                .vehicle;
            if current != handle {
                self.backend.destroy_vehicle(handle);
                continue;
            }
            let state = self.backend.get_vehicle_state(handle);
            let wheel_count = state
                .wheel_count
                .min(crate::physics_components::K_MAX_VEHICLE_WHEELS as u32);
            let mut wheels = [crate::physics_components::WheelState::default();
                crate::physics_components::K_MAX_VEHICLE_WHEELS];
            for (slot, ws) in wheels.iter_mut().enumerate().take(wheel_count as usize) {
                let mut state = crate::physics_components::WheelState::default();
                if self
                    .backend
                    .get_wheel_state(handle, slot as u32, &mut state)
                {
                    *ws = state;
                }
            }
            let vehicle = scene
                .get_mut::<crate::physics_components::VehicleComponent>(entity)
                .expect("vehicle");
            vehicle.state = state;
            vehicle.wheel_count = wheel_count;
            vehicle.wheels = wheels;
        }
    }
}
