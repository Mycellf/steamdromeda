pub mod bounding_box;
pub mod entity;
pub mod rapier_info;

use nalgebra::{Point2, Vector2, vector};
use rapier2d_f64::prelude::IntegrationParameters;
use slotmap::SlotMap;

use crate::{
    UPDATE_DT,
    physics::{
        entity::{Entity, EntityKey, EntityKind, tile::palette::TilePalette},
        rapier_info::RapierInfo,
    },
};

pub type Real = f64;

pub const PIXELS_PER_METER: Real = TILE_SIZE_PIXELS;
pub const TILE_SIZE_PIXELS: Real = 8.0;
pub const COLLIDER_PADDING: Real = 0.01;

pub const GRAVITY: Vector2<Real> = vector![0.0, -9.8 * PIXELS_PER_METER];

pub struct Physics {
    pub entities: SlotMap<EntityKey, Entity>,
    pub rapier: RapierInfo,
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
                    ..Default::default()
                },
                GRAVITY,
            ),
        }
    }

    pub fn step(&mut self, tiles: &TilePalette) {
        for (_, entity) in &mut self.entities {
            entity.step_before(&mut self.rapier, tiles);
        }

        self.rapier.step();

        self.update_display_positions();

        for (_, entity) in &mut self.entities {
            entity.step_after(&mut self.rapier, tiles);
        }
    }

    pub fn update_display_positions(&mut self) {
        for (_, entity) in &mut self.entities {
            entity.display_position = self.rapier.rigid_bodies[entity.rigid_body]
                .translation()
                .into();
            entity.corrected_display_position = entity.display_position;
            entity.connected_mass = entity.mass;
        }

        let contact_pairs = self.rapier.narrow_phase.contact_pairs().collect::<Vec<_>>();

        for _ in 0..10 {
            let mut contact_pairs = contact_pairs.clone();
            while !contact_pairs.is_empty() {
                let contact_pair = contact_pairs
                    .swap_remove(macroquad::rand::gen_range(0, contact_pairs.len() - 1));

                let Some(rigid_body1) = self.rapier.colliders[contact_pair.collider1].parent()
                else {
                    continue;
                };
                let Some(rigid_body2) = self.rapier.colliders[contact_pair.collider2].parent()
                else {
                    continue;
                };

                let entity_1 = unsafe {
                    std::mem::transmute::<u64, EntityKey>(
                        self.rapier.rigid_bodies[rigid_body1].user_data as u64,
                    )
                };

                let entity_2 = unsafe {
                    std::mem::transmute::<u64, EntityKey>(
                        self.rapier.rigid_bodies[rigid_body2].user_data as u64,
                    )
                };

                let Some([entity_1, entity_2]) =
                    self.entities.get_disjoint_mut([entity_1, entity_2])
                else {
                    continue;
                };

                if entity_1.kind == EntityKind::Fixed || entity_2.kind == EntityKind::Fixed {
                    continue;
                }

                let (heaviest, lightest) = if entity_1.connected_mass > entity_2.connected_mass {
                    (entity_1, entity_2)
                } else {
                    (entity_2, entity_1)
                };

                heaviest.connected_mass += lightest.mass;
                lightest.connected_mass = heaviest.connected_mass;

                for manifold in &contact_pair.manifolds {
                    if manifold
                        .data
                        .solver_contacts
                        .iter()
                        .all(|contact| contact.dist > 0.5)
                    {
                        continue;
                    }

                    let normal = Vector2::from(manifold.data.normal);

                    let reference = Point2::from(heaviest.corrected_display_position);
                    let position = Point2::from(lightest.display_position);

                    let difference = position - reference;

                    let rounded = reference
                        + Vector2::from_fn(|i, _| {
                            if normal[i] <= Real::EPSILON {
                                difference[i].round()
                            } else {
                                difference[i]
                            }
                        });

                    lightest.corrected_display_position = rounded;
                }
            }
        }
    }

    pub fn remove_entity_recursive(&mut self, key: EntityKey) {
        let mut stack = vec![key];

        while let Some(key) = stack.pop() {
            if let Some(entity) = self.entities.remove(key) {
                for connection in entity.tiles.connections {
                    stack.push(connection.target_entity);
                }
            }
        }
    }
}
