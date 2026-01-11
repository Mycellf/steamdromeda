pub mod bounding_box;
pub mod entity;
pub mod rapier_info;

use nalgebra::{Vector2, vector};
use rapier2d_f64::prelude::{IntegrationParameters, SpringCoefficients};
use slotmap::SlotMap;

use crate::{
    UPDATE_DT,
    physics::{
        entity::{Entity, EntityKey, tile::TileKindSet},
        rapier_info::RapierInfo,
    },
};

pub type Real = f64;

pub const PIXELS_PER_METER: Real = TILE_SIZE_PIXELS;
pub const TILE_SIZE_PIXELS: Real = 8.0;

pub const GRAVITY: Vector2<Real> = vector![0.0, -9.8 * PIXELS_PER_METER];

pub struct Physics {
    pub entities: SlotMap<EntityKey, Entity>,
    pub rapier: RapierInfo,

    pub tiles: TileKindSet,
}

impl Physics {
    pub fn new() -> Self {
        Self {
            entities: SlotMap::default(),
            rapier: RapierInfo::new(
                IntegrationParameters {
                    dt: UPDATE_DT,
                    length_unit: PIXELS_PER_METER,
                    num_solver_iterations: 12,
                    num_internal_pgs_iterations: 3,
                    num_internal_stabilization_iterations: 3,
                    max_ccd_substeps: 4,
                    contact_softness: SpringCoefficients {
                        natural_frequency: 100.0,
                        damping_ratio: 5.0,
                    },
                    ..Default::default()
                },
                GRAVITY,
            ),

            tiles: TileKindSet::default(),
        }
    }

    pub fn step(&mut self) {
        for (_, entity) in &mut self.entities {
            entity.step_before(&mut self.rapier, &self.tiles);
        }

        self.rapier.step();

        for (_, entity) in &mut self.entities {
            entity.step_after(&mut self.rapier, &self.tiles);
        }
    }
}
