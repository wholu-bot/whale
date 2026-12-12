//! Body snapshot capture/restore, ported from `PhysicsSnapshot.h`.
//! The C++ code talks to the Jolt-backed `PhysicsWorld`; here it talks to
//! the `SnapshotWorld` trait with the same method surface, so the capture
//! ordering (by user_data) and restore semantics (skip missing bodies,
//! restore only settable state) are identical.

use crate::math::{Quat, Vec3};
use crate::types::{BodyHandle, BodyState, JointHandle, JointState, MotionType};

pub trait SnapshotWorld {
    fn body_count(&self) -> u32;
    fn body_handle_at(&self, slot: u32) -> BodyHandle;
    fn body_alive(&self, handle: BodyHandle) -> bool;
    fn body_user_data(&self, handle: BodyHandle) -> u64;
    fn get_body_state(&self, handle: BodyHandle) -> BodyState;
    fn set_body_position(
        &mut self,
        handle: BodyHandle,
        position: Vec3,
        rotation: Quat,
        active: bool,
    );
    fn set_body_linear_velocity(&mut self, handle: BodyHandle, velocity: Vec3);
    fn set_body_angular_velocity(&mut self, handle: BodyHandle, velocity: Vec3);
    fn set_body_motion_type(&mut self, handle: BodyHandle, motion: MotionType);
    fn activate_body(&mut self, handle: BodyHandle);
    fn deactivate_body(&mut self, handle: BodyHandle);

    fn joint_count(&self) -> u32;
    fn joint_handle_at(&self, slot: u32) -> JointHandle;
    fn joint_alive(&self, handle: JointHandle) -> bool;
    fn joint_user_data(&self, handle: JointHandle) -> u64;
    fn get_joint_state(&self, handle: JointHandle) -> JointState;
    fn set_joint_enabled(&mut self, handle: JointHandle, enabled: bool);
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodySnapshot {
    pub user_data: u64,
    pub state: BodyState,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointSnapshot {
    pub user_data: u64,
    pub state: JointState,
}

#[derive(Clone, Debug, Default)]
pub struct PhysicsSnapshot {
    pub bodies: Vec<BodySnapshot>,
    pub joints: Vec<JointSnapshot>,
}
impl PhysicsSnapshot {
    pub fn capture(world: &dyn SnapshotWorld) -> Self {
        let mut result = Self::default();
        let count = world.body_count();
        for slot in 0..count {
            let handle = world.body_handle_at(slot);
            if !handle.valid() || !world.body_alive(handle) {
                continue;
            }
            result.bodies.push(BodySnapshot {
                user_data: world.body_user_data(handle),
                state: world.get_body_state(handle),
            });
        }
        result.bodies.sort_by_key(|b| b.user_data);
        let joint_count = world.joint_count();
        for slot in 0..joint_count {
            let handle = world.joint_handle_at(slot);
            if !handle.valid() || !world.joint_alive(handle) {
                continue;
            }
            result.joints.push(JointSnapshot {
                user_data: world.joint_user_data(handle),
                state: world.get_joint_state(handle),
            });
        }
        result.joints.sort_by_key(|j| j.user_data);
        result
    }
    pub fn restore(&self, world: &mut dyn SnapshotWorld) -> u32 {
        let mut restored = 0u32;
        let count = world.body_count();
        for record in &self.bodies {
            for slot in 0..count {
                let handle = world.body_handle_at(slot);
                if !handle.valid()
                    || !world.body_alive(handle)
                    || world.body_user_data(handle) != record.user_data
                {
                    continue;
                }
                world.set_body_position(handle, record.state.position, record.state.rotation, true);
                world.set_body_linear_velocity(handle, record.state.linear_velocity);
                world.set_body_angular_velocity(handle, record.state.angular_velocity);
                world.set_body_motion_type(handle, record.state.motion);
                if record.state.active {
                    world.activate_body(handle);
                } else {
                    world.deactivate_body(handle);
                }
                restored += 1;
                break;
            }
        }
        let joint_count = world.joint_count();
        for record in &self.joints {
            for slot in 0..joint_count {
                let handle = world.joint_handle_at(slot);
                if !handle.valid()
                    || !world.joint_alive(handle)
                    || world.joint_user_data(handle) != record.user_data
                {
                    continue;
                }
                world.set_joint_enabled(handle, record.state.enabled);
                break;
            }
        }
        restored
    }
    pub fn is_empty(&self) -> bool {
        self.bodies.is_empty() && self.joints.is_empty()
    }
    pub fn joint_count(&self) -> u32 {
        self.joints.len() as u32
    }
}
