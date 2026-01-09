use nalgebra::Vector2;
use rapier2d_f64::{
    dynamics::{
        CCDSolver, ImpulseJointSet, IntegrationParameters, IslandManager, MultibodyJointSet,
        RigidBodyHandle, RigidBodySet,
    },
    geometry::{BroadPhaseBvh, ColliderSet, DefaultBroadPhase, NarrowPhase},
    pipeline::PhysicsPipeline,
};

use crate::physics::Real;

pub struct RapierInfo {
    pub parameters: IntegrationParameters,
    pub gravity: Vector2<Real>,
    pub rigid_bodies: RigidBodySet,
    pub colliders: ColliderSet,
    pub impulse_joints: ImpulseJointSet,
    pub multibody_joints: MultibodyJointSet,
    pub physics_pipeline: PhysicsPipeline,
    pub island_manager: IslandManager,
    pub broad_phase: BroadPhaseBvh,
    pub narrow_phase: NarrowPhase,
    pub ccd_solver: CCDSolver,
}

impl RapierInfo {
    pub fn new(parameters: IntegrationParameters, gravity: Vector2<Real>) -> Self {
        Self {
            parameters,
            gravity,
            rigid_bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            physics_pipeline: PhysicsPipeline::new(),
            island_manager: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::new(),
            ccd_solver: CCDSolver::new(),
        }
    }

    pub fn step(&mut self) {
        self.physics_pipeline.step(
            self.gravity.into(),
            &self.parameters,
            &mut self.island_manager,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.rigid_bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.ccd_solver,
            &(),
            &(),
        );
    }

    pub fn remove(&mut self, handle: RigidBodyHandle, remove_attatched_colliders: bool) {
        self.rigid_bodies.remove(
            handle,
            &mut self.island_manager,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            remove_attatched_colliders,
        );
    }
}
