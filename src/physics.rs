pub mod bounding_box;
pub mod entity;
pub mod rapier_info;

use crate::physics::entity::tile::{TileElementKind, TileFunctionKind};
use miscellaneous_grids::multi_tile_grid::IndexedTileMut;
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
pub const COLLIDER_PADDING: Real = 0.001;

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
                    ..Default::default()
                },
                GRAVITY,
            ),
        }
    }

    pub fn step(&mut self, tiles: &TilePalette, root_entity: Option<EntityKey>) {
        for (_, entity) in &mut self.entities {
            entity.step_before(&mut self.rapier, tiles);
        }

        self.rapier.step();

        self.update_entity_collisions(tiles, root_entity);

        for (_, entity) in &mut self.entities {
            entity.step_after(&mut self.rapier, tiles);
        }
    }

    pub fn update_entity_collisions(
        &mut self,
        tiles: &TilePalette,
        root_entity: Option<EntityKey>,
    ) {
        for (_, entity) in &mut self.entities {
            entity.display_position = self.rapier.rigid_bodies[entity.rigid_body]
                .translation()
                .into();
            entity.corrected_display_position = entity.display_position;
            entity.connected_mass = entity.mass;
        }

        if let Some(root_key) = root_entity
            && let Some(root) = self.entities.get_mut(root_key)
        {
            root.connected_mass = f64::INFINITY;
            let root_position = root.corrected_display_position;

            let mut stack = root
                .tiles
                .connections
                .iter()
                .map(|(_, connection)| {
                    (
                        connection.target_entity,
                        root_key,
                        connection.target_index,
                        root.local_point_to_world(
                            &self.rapier,
                            (connection.target_index.map(|x| x as Real) + vector![0.5, 0.5])
                                * TILE_SIZE_PIXELS,
                        ),
                    )
                })
                .collect::<Vec<_>>();

            while let Some((key, source_key, source_index, position)) = stack.pop() {
                let [target, source] = self
                    .entities
                    .get_disjoint_mut([key, source_key])
                    .expect("keys should be valid");
                let target_index = (target.world_point_to_local(&self.rapier, position)
                    / TILE_SIZE_PIXELS)
                    .map(|x| x.floor() as isize);

                let IndexedTileMut {
                    tile: tile_2,
                    shape: shape_2,
                    origin: _,
                } = source
                    .tiles
                    .inner
                    .get_tile_mut(source_index)
                    .expect("tile should be present");

                if tiles.kinds[shape_2.tile_kind]
                    .functions
                    .iter()
                    .any(|function| matches!(function, TileFunctionKind::PistonFerring { .. }))
                    && let Some(IndexedTileMut {
                        tile: tile_1,
                        shape: _,
                        origin: _,
                    }) = target.tiles.inner.get_tile_mut(target_index)
                {
                    let transfer = Entity::thermal_transfer(tile_2.temperature, tile_1.temperature);

                    tile_1.temperature = tile_1.temperature.saturating_add_signed(transfer);
                    tile_2.temperature = tile_2.temperature.saturating_sub_signed(transfer);
                }

                if target.connected_mass.is_infinite() {
                    continue;
                }

                target.connected_mass = f64::INFINITY;
                target.corrected_display_position = Self::get_corrected_display_position(
                    root_position,
                    target.display_position,
                    None,
                );

                for (_, connection) in &target.tiles.connections {
                    stack.push((
                        connection.target_entity,
                        key,
                        connection.target_index,
                        target.local_point_to_world(
                            &self.rapier,
                            (connection.target_index.map(|x| x as Real) + vector![0.5, 0.5])
                                * TILE_SIZE_PIXELS,
                        ),
                    ));
                }
            }
        }

        let contact_pairs = self.rapier.narrow_phase.contact_pairs().collect::<Vec<_>>();

        for i in 0..10 {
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
                    let user_data = self.rapier.rigid_bodies[rigid_body1].user_data as u64;

                    if user_data as u32 == 0 {
                        continue;
                    }

                    std::mem::transmute::<u64, EntityKey>(user_data)
                };

                let entity_2 = unsafe {
                    let user_data = self.rapier.rigid_bodies[rigid_body2].user_data as u64;

                    if user_data as u32 == 0 {
                        continue;
                    }

                    std::mem::transmute::<u64, EntityKey>(user_data)
                };

                let Some([entity_1, entity_2]) =
                    self.entities.get_disjoint_mut([entity_1, entity_2])
                else {
                    continue;
                };

                if i == 0 {
                    for manifold in &contact_pair.manifolds {
                        let origin_1 = entity_1.collider_tiles[manifold.subshape1 as usize];
                        let origin_2 = entity_2.collider_tiles[manifold.subshape2 as usize];

                        let IndexedTileMut {
                            tile: tile_1,
                            shape: shape_1,
                            origin: _,
                        } = entity_1
                            .tiles
                            .inner
                            .get_tile_mut(origin_1)
                            .expect("tile should be present");

                        let IndexedTileMut {
                            tile: tile_2,
                            shape: shape_2,
                            origin: _,
                        } = entity_2
                            .tiles
                            .inner
                            .get_tile_mut(origin_2)
                            .expect("tile should be present");

                        let transfer =
                            Entity::thermal_transfer(tile_2.temperature, tile_1.temperature);

                        tile_1.temperature = tile_1.temperature.saturating_add_signed(transfer);
                        tile_2.temperature = tile_2.temperature.saturating_sub_signed(transfer);

                        if manifold.subshape1 == tile_1.collider_start as u32
                            && manifold.subshape2 == tile_2.collider_start as u32
                        {
                            let tile_kind_1 = &tiles.kinds[shape_1.tile_kind];
                            if !tile_kind_1.contains_function(TileFunctionKind::PipeConnector) {
                                continue;
                            }

                            let tile_kind_2 = &tiles.kinds[shape_2.tile_kind];
                            if !tile_kind_2.contains_function(TileFunctionKind::PipeConnector) {
                                continue;
                            }

                            let Some(flow_key_1) = tile_1.fluids[0] else {
                                continue;
                            };

                            let Some(flow_key_2) = tile_2.fluids[0] else {
                                continue;
                            };

                            let flow_1 = &mut entity_1.tiles.flows[flow_key_1];
                            let flow_2 = &mut entity_2.tiles.flows[flow_key_2];

                            if flow_1.fluid_kind.is_none()
                                || flow_2.fluid_kind.is_none()
                                || flow_1.fluid_kind == flow_2.fluid_kind
                            {
                                let total_capacity = flow_1.fluid_capacity + flow_2.fluid_capacity;
                                let total_amount = flow_1.fluid_amount + flow_2.fluid_amount;
                                let fluid_kind = flow_1.fluid_kind.or(flow_2.fluid_kind);

                                flow_1.fluid_amount = (total_amount as u64
                                    * flow_1.fluid_capacity as u64
                                    / total_capacity as u64)
                                    as u32;
                                flow_1.fluid_amount =
                                    flow_1.fluid_amount.min(flow_1.fluid_capacity);
                                flow_2.fluid_amount = total_amount - flow_1.fluid_amount;

                                flow_1.fluid_kind = fluid_kind;
                                flow_2.fluid_kind = fluid_kind;
                            }

                            for (tile, tile_kind) in [(tile_1, tile_kind_1), (tile_2, tile_kind_2)]
                            {
                                if let Some(element) = tile_kind.elements.iter().find(|element| {
                                    matches!(element.kind, TileElementKind::Plunger)
                                }) {
                                    tile.set_animation_state(
                                        element.data_start,
                                        element.kind.num_animation_bits(),
                                        1,
                                    );
                                }
                            }
                        }
                    }
                }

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
                    lightest.corrected_display_position = Self::get_corrected_display_position(
                        heaviest.corrected_display_position.into(),
                        lightest.display_position.into(),
                        Some(manifold.data.normal.into()),
                    );
                }
            }
        }
    }

    pub fn get_corrected_display_position(
        heaviest: Point2<Real>,
        lightest: Point2<Real>,
        normal: Option<Vector2<Real>>,
    ) -> Point2<Real> {
        let difference = lightest - heaviest;

        heaviest
            + Vector2::from_fn(|i, _| {
                if normal.is_none_or(|normal| normal[i] <= Real::EPSILON) {
                    difference[i].round()
                } else {
                    difference[i]
                }
            })
    }

    pub fn remove_entity_recursive(&mut self, key: EntityKey) {
        let mut stack = vec![key];

        while let Some(key) = stack.pop() {
            if let Some(entity) = self.entities.remove(key) {
                self.rapier.remove(entity.rigid_body, true);
                for connection in entity.tiles.connections {
                    stack.push(connection.target_entity);
                }
            }
        }
    }
}
