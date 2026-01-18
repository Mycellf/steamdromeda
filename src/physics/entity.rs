pub mod tile;

use macroquad::{
    color::Color,
    input::KeyCode,
    math::Rect,
    prelude::Material,
    texture::{DrawTextureParams, Texture2D},
};
use miscellaneous_grids::{
    TileIndex,
    multi_tile_grid::{IndexedTile, IndexedTileMut, MultiTileGrid, TileShape},
    tile_grid::TileGrid,
    tile_rect::TileRect,
};
use nalgebra::{Isometry2, Point2, UnitComplex, Vector2, point, vector};
use rapier2d_f64::prelude::{
    ColliderBuilder, ColliderHandle, ImpulseJointHandle, MassProperties, RigidBodyBuilder,
    RigidBodyHandle, RigidBodyType, SharedShape,
};
use serde::Deserialize;
use slotmap::{SecondaryMap, new_key_type};
use small_slot_map::{ReuseEmptySlots, SmallSlotMap, new_small_key_type};

use crate::{
    UPDATES_PER_SECOND,
    physics::{
        PIXELS_PER_METER, Real, TILE_SIZE_PIXELS,
        bounding_box::BoundingBox,
        entity::tile::{
            EntityTileData, EntityTileShape, TileConnection, TileDirection, TileElement,
            TileElementKind, TileFunctionKind, TileMaterial, palette::TilePalette,
        },
        rapier_info::RapierInfo,
    },
};

pub const TEMPERATURE_UNITS_PER_KELVIN: u16 = 128;

pub const TEMPERATURE_TRANSFER_DIVIDEND: u16 = 196;

pub const TEMPERATURE_DECAY_NUMERATOR: u16 = TEMPERATURE_DECAY_DENOMINATOR - 1;
pub const TEMPERATURE_DECAY_DENOMINATOR: u16 = 32 * TEMPERATURE_UNITS_PER_KELVIN;
pub const TEMPERATURE_DECAY_TARGET: u16 =
    (22315 * TEMPERATURE_UNITS_PER_KELVIN as u32 / 100) as u16;

pub const MINIMUM_OPERATING_TEMPERATURE: u16 =
    (24815 * TEMPERATURE_UNITS_PER_KELVIN as u32 / 100) as u16;

#[derive(Debug)]
pub struct Entity {
    pub display_position: Point2<Real>,
    pub corrected_display_position: Point2<Real>,

    pub tiles: EntityTiles,
    pub kind: EntityKind,

    pub rigid_body: RigidBodyHandle,
    pub collider: Option<ColliderHandle>,
    pub collider_tiles: Vec<TileIndex>,

    /// Units = kilograms
    pub mass: Real,
    pub connected_mass: Real,

    pub controllable: bool,
}

new_key_type! {
    pub struct EntityKey;
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum EntityKind {
    Fixed,
    Dynamic,
}

impl Entity {
    /// It's ok to pass `EntityKey::null()` as it's simply passed back to the color function
    pub fn draw_group<'a>(
        tiles: &TilePalette,
        tile_atlas: &Texture2D,
        mut color: impl FnMut(EntityKey, &EntityTiles) -> Color,
        debug: bool,
        draw_elements: bool,
        fluid_shader: Option<&Material>,
        entities: impl Iterator<Item = (Point2<Real>, EntityKey, &'a EntityTiles)> + Clone,
    ) {
        for layer in [0, 1, 3, 2] {
            if layer == 3 {
                if let Some(fluid_shader) = fluid_shader {
                    macroquad::material::gl_use_material(fluid_shader);
                } else {
                    continue;
                }
            }

            for (position, key, entity) in entities.clone() {
                entity.draw(
                    tiles,
                    tile_atlas,
                    debug,
                    layer,
                    color(key, entity),
                    draw_elements,
                    position,
                );
            }

            if layer == 3 {
                macroquad::material::gl_use_default_material();
            }
        }
    }

    pub fn new(
        key: EntityKey,
        rapier: &mut RapierInfo,
        tiles: &TilePalette,
        kind: EntityKind,
        position: Point2<Real>,
        entity_tiles: EntityTiles,
        controllable: bool,
    ) -> Self {
        let rigid_body = rapier.rigid_bodies.insert(
            match kind {
                EntityKind::Fixed => RigidBodyBuilder::fixed(),
                EntityKind::Dynamic => RigidBodyBuilder::dynamic(),
            }
            .translation(position.into())
            .lock_rotations()
            .linear_damping(0.1),
        );

        rapier.rigid_bodies[rigid_body].user_data =
            unsafe { std::mem::transmute::<EntityKey, u64>(key) as u128 };

        let mass = entity_tiles.get_mass(tiles);

        let mut new_entity = Self {
            display_position: position,
            corrected_display_position: position,

            tiles: entity_tiles,
            kind,

            rigid_body,
            collider: None,
            collider_tiles: Vec::new(),

            mass,
            connected_mass: 0.0,

            controllable,
        };

        new_entity.update_colliders(rapier, tiles);

        new_entity
    }

    pub fn step_before(&mut self, rapier: &mut RapierInfo, tiles: &TilePalette) {
        let rigid_body = &mut rapier.rigid_bodies[self.rigid_body];

        rigid_body.reset_forces(false);

        for (_, flow) in &mut self.tiles.flows {
            if flow.fluid_amount == 0 {
                flow.fluid_kind = None;
            }
        }

        for IndexedTileMut {
            tile,
            shape:
                EntityTileShape {
                    tile_kind: kind,
                    direction: tile_direction,
                    ..
                },
            origin: _,
        } in &mut self.tiles.inner
        {
            let Some(tile_kind) = tiles.kinds.get(*kind) else {
                continue;
            };

            let mut active = false;

            for function in &tile_kind.functions {
                match function {
                    TileFunctionKind::Core => (),
                    TileFunctionKind::Booster {
                        force,
                        direction: function_direction,
                        fuel,
                        burn_speed,
                        heat_speed,
                    } => {
                        let Some(flow_key) = tile.fluids[0] else {
                            continue;
                        };
                        let flow = &mut self.tiles.flows[flow_key];

                        if flow.fluid_amount < *burn_speed
                            || flow.fluid_kind != Some(*fuel)
                            || tile.temperature < MINIMUM_OPERATING_TEMPERATURE
                        {
                            continue;
                        }

                        let direction = function_direction.rotate_by(*tile_direction);

                        if !self.controllable
                            || macroquad::input::is_key_down(match direction {
                                TileDirection::Default => KeyCode::D,
                                TileDirection::CounterClockwise => KeyCode::W,
                                TileDirection::Flipped => KeyCode::A,
                                TileDirection::Clockwise => KeyCode::S,
                            })
                        {
                            let force = direction.offset::<Real>() * *force * PIXELS_PER_METER;

                            rigid_body.add_force(force.into(), true);
                            active = true;
                            tile.temperature = tile.temperature.saturating_add(*heat_speed);
                            flow.fluid_amount -= *burn_speed;
                        }
                    }
                    TileFunctionKind::PistonFerring { .. } => (),
                    TileFunctionKind::PistonRodAttachment => (),
                    TileFunctionKind::PistonRodMiddle => (),
                    TileFunctionKind::PistonRodEnd => (),
                    TileFunctionKind::Heater {
                        fuel,
                        burn_speed,
                        heat_speed,
                    } => {
                        let Some(flow_key) = tile.fluids[0] else {
                            continue;
                        };
                        let flow = &mut self.tiles.flows[flow_key];

                        if flow.fluid_amount < *burn_speed || flow.fluid_kind != Some(*fuel) {
                            continue;
                        }

                        if !self.controllable || macroquad::input::is_key_down(KeyCode::E) {
                            active = true;
                            tile.temperature = tile.temperature.saturating_add(*heat_speed);
                            flow.fluid_amount -= *burn_speed;
                        }
                    }
                    TileFunctionKind::Boiler {
                        min_temp,
                        heat_consumption,
                        input,
                        input_speed,
                        product,
                        product_speed,
                    } => {
                        if tile.temperature < *min_temp {
                            continue;
                        }

                        let Some(input_flow_key) = tile.fluids[0] else {
                            continue;
                        };
                        let input_flow = &self.tiles.flows[input_flow_key];

                        if input_flow.fluid_amount < *input_speed
                            || input_flow.fluid_kind != Some(*input)
                        {
                            continue;
                        }

                        let Some(product_flow_key) = tile.fluids[1] else {
                            continue;
                        };
                        let product_flow = &self.tiles.flows[product_flow_key];

                        if product_flow.fluid_amount + *product_speed > product_flow.fluid_capacity
                            || product_flow.fluid_kind.is_some()
                                && product_flow.fluid_kind != Some(*product)
                        {
                            continue;
                        }

                        tile.temperature -= heat_consumption;
                        self.tiles.flows[input_flow_key].fluid_amount -= input_speed;
                        let product_flow = &mut self.tiles.flows[product_flow_key];
                        product_flow.fluid_kind = Some(*product);
                        product_flow.fluid_amount += product_speed;
                    }
                    &TileFunctionKind::InfiniteFluidSource { fluid } => {
                        for flow_key in tile.fluids.into_iter().flatten() {
                            let flow = &mut self.tiles.flows[flow_key];
                            if flow.fluid_kind.is_none() {
                                flow.fluid_kind = Some(fluid);
                            }

                            if flow.fluid_kind == Some(fluid) {
                                flow.fluid_amount = flow.fluid_capacity;
                            }
                        }
                    }
                    TileFunctionKind::PipeConnector => (),
                }
            }

            for TileElement {
                position: _,
                kind,
                data_start,
            } in &tile_kind.elements
            {
                match kind {
                    TileElementKind::FanBlade {
                        radius: _,
                        turn_speed,
                        direction: element_direction,
                        drag,
                    } => {
                        const SPEED_MULTIPLE: u32 = 120u32.div_ceil(UPDATES_PER_SECOND as u32);

                        let direction = element_direction.rotate_by(*tile_direction);
                        let mut motion = -Vector2::from(rigid_body.linvel())
                            .dot(&direction.offset())
                            * *drag as Real
                            / 100.0
                            / PIXELS_PER_METER;

                        let turn_speed = (*turn_speed as u32 * SPEED_MULTIPLE) as Real;

                        motion = motion.clamp(-turn_speed * 0.5, turn_speed * 0.5);

                        if active {
                            motion = motion.max(0.0);
                            motion += turn_speed;
                        }

                        motion -= if active {
                            macroquad::rand::gen_range(0.0, 1.0)
                        } else {
                            macroquad::rand::gen_range(0.0, 0.05)
                        };

                        let random_state = macroquad::rand::gen_range(1, 100);
                        let mut integer_part = motion.abs().floor() as u32;
                        let fractional_part = motion.abs().rem_euclid(1.0);
                        if (fractional_part * 100.0) as u32 >= random_state {
                            integer_part += 1;
                        }

                        let mut state =
                            tile.get_animation_state(*data_start, kind.num_animation_bits());

                        state += kind.num_animation_states();

                        if motion > 0.0 {
                            state += integer_part;
                        } else {
                            state -= integer_part;
                        }

                        state %= kind.num_animation_states();

                        tile.set_animation_state(*data_start, kind.num_animation_bits(), state);
                    }
                    TileElementKind::Pins { .. } => (),
                    TileElementKind::Plunger => {
                        tile.set_animation_state(*data_start, kind.num_animation_bits(), 0);
                    }
                }
            }
        }
    }

    pub fn step_after(&mut self, _rapier: &mut RapierInfo, tiles: &TilePalette) {
        let mut temperature_scratch_space = TileGrid::default();

        for IndexedTile {
            tile,
            shape,
            origin,
        } in &self.tiles.inner
        {
            let tile_kind = &tiles.kinds[shape.tile_kind];
            let corner = origin + shape.shape_kind.offset();

            let mut new_temperature = tile.temperature;

            for (offset, connections) in &tile_kind.connections[shape.direction].inner {
                let index = corner + offset.coords;

                for (direction, connection) in connections.into_iter() {
                    if connection.is_none_or(|connection| !connection.connects_tiles()) {
                        continue;
                    }

                    let other_index = index + direction.offset();
                    let other_connection =
                        self.tiles
                            .get_tile_connection(tiles, direction.flip(), other_index);

                    if other_connection.is_none_or(|connection| !connection.connects_tiles()) {
                        continue;
                    }

                    let IndexedTile {
                        tile: other_tile,
                        shape: _,
                        origin: _,
                    } = self
                        .tiles
                        .inner
                        .get_tile(other_index)
                        .expect("tile should be present as it has a connection");

                    new_temperature = new_temperature.saturating_add_signed(
                        Self::thermal_transfer(other_tile.temperature, tile.temperature),
                    );
                }
            }

            if !matches!(tile.material, TileMaterial::Steel) {
                new_temperature = ((new_temperature as i32 - TEMPERATURE_DECAY_TARGET as i32)
                    * TEMPERATURE_DECAY_NUMERATOR as i32
                    / TEMPERATURE_DECAY_DENOMINATOR as i32
                    + TEMPERATURE_DECAY_TARGET as i32) as u16;
            }

            if new_temperature != tile.temperature {
                temperature_scratch_space[origin] = Some(new_temperature);
            }
        }

        for (index, new_temperature) in temperature_scratch_space {
            self.tiles
                .inner
                .get_tile_mut(index)
                .expect("tile should still exist at the same index")
                .tile
                .temperature =
                new_temperature.expect("TileGrid iterator should only return Some values");
        }
    }

    pub fn thermal_transfer(source: u16, target: u16) -> i16 {
        let temperature_difference = source as i32 - target as i32;

        (temperature_difference / TEMPERATURE_TRANSFER_DIVIDEND as i32) as i16
    }

    pub fn set_kind(&mut self, rapier: &mut RapierInfo, kind: EntityKind) {
        self.kind = kind;

        rapier.rigid_bodies[self.rigid_body].set_body_type(
            match kind {
                EntityKind::Fixed => RigidBodyType::Fixed,
                EntityKind::Dynamic => RigidBodyType::Dynamic,
            },
            true,
        );
    }

    pub fn update_colliders(&mut self, rapier: &mut RapierInfo, tiles: &TilePalette) {
        let mut shapes = Vec::new();
        self.collider_tiles.clear();

        for IndexedTileMut {
            tile,
            shape,
            origin,
        } in &mut self.tiles.inner
        {
            let Some(tile_kind) = tiles.kinds.get(shape.tile_kind) else {
                continue;
            };

            let origin = origin + shape.shape_kind.offset();
            let local_origin = origin.map(|x| x as Real * TILE_SIZE_PIXELS);
            let tile_bounds = shape
                .shape_kind
                .bounds()
                .size
                .map(|x| x as Real * TILE_SIZE_PIXELS);

            let mut transform = Isometry2::from_parts(
                local_origin.into(),
                UnitComplex::from_cos_sin_unchecked(1.0, 0.0),
            );

            transform *= shape
                .direction
                .transform_of_rotation_into_bounds(tile_bounds);

            tile.collider_start = shapes.len().try_into().expect("Too many colliders");

            for &(shape_origin, cuboid) in &tile_kind.colliders {
                let shape_transform = Isometry2::from_parts(
                    shape_origin.into(),
                    UnitComplex::from_cos_sin_unchecked(1.0, 0.0),
                );

                shapes.push((
                    (transform * shape_transform).into(),
                    SharedShape::new(cuboid),
                ));
                self.collider_tiles.push(origin);
            }
        }

        if let Some(collider) = self.collider {
            rapier.colliders.remove(
                collider,
                &mut rapier.island_manager,
                &mut rapier.rigid_bodies,
                true,
            );
        }

        if shapes.is_empty() {
            self.collider = None;
        } else {
            let new_collider = ColliderBuilder::compound(shapes)
                .mass_properties(MassProperties::new(point![0.0, 0.0].into(), 0.0, 0.0));

            self.collider = Some(rapier.colliders.insert_with_parent(
                new_collider,
                self.rigid_body,
                &mut rapier.rigid_bodies,
            ));
        }

        let rigid_body = &mut rapier.rigid_bodies[self.rigid_body];
        rigid_body.set_additional_mass(self.mass, true);
        rigid_body.recompute_mass_properties_from_colliders(&rapier.colliders);
    }

    pub fn world_bounding_box(&self, rapier: &RapierInfo) -> BoundingBox {
        self.local_bounding_box_to_world(rapier, self.local_bounding_box())
    }

    pub fn local_bounding_box(&self) -> BoundingBox {
        self.tile_rect_to_local(self.tiles.inner.bounds())
    }

    pub fn tile_rect_to_local(&self, tile_rect: TileRect) -> BoundingBox {
        BoundingBox::new(
            tile_rect.min_corner().map(|x| x as Real) * TILE_SIZE_PIXELS,
            tile_rect.size.map(|x| x as Real) * TILE_SIZE_PIXELS,
        )
    }

    pub fn tile_rect_to_world(&self, rapier: &RapierInfo, tile_bounds: TileRect) -> BoundingBox {
        self.local_bounding_box_to_world(rapier, self.tile_rect_to_local(tile_bounds))
    }

    pub fn world_bounding_box_to_local(
        &self,
        rapier: &RapierInfo,
        bounding_box: BoundingBox,
    ) -> BoundingBox {
        bounding_box.map_corners_unchecked(|corner| self.world_point_to_local(rapier, corner))
    }

    pub fn local_bounding_box_to_world(
        &self,
        rapier: &RapierInfo,
        bounding_box: BoundingBox,
    ) -> BoundingBox {
        bounding_box.map_corners_unchecked(|corner| self.local_point_to_world(rapier, corner))
    }

    pub fn world_point_to_local(&self, rapier: &RapierInfo, point: Point2<Real>) -> Point2<Real> {
        point - Vector2::from(rapier.rigid_bodies[self.rigid_body].translation())
    }

    pub fn local_point_to_world(&self, rapier: &RapierInfo, point: Point2<Real>) -> Point2<Real> {
        point + Vector2::from(rapier.rigid_bodies[self.rigid_body].translation())
    }
}

#[derive(Clone, Default, Debug)]
pub struct EntityTiles {
    pub inner: MultiTileGrid<EntityTileData, EntityTileShape>,
    pub flows: SmallSlotMap<FlowKey, Flow, ReuseEmptySlots>,
    pub connections: SmallSlotMap<EntityConnectionKey, EntityConnection, ReuseEmptySlots>,
}

impl EntityTiles {
    pub fn get_tile_connection(
        &self,
        tiles: &TilePalette,
        direction: TileDirection,
        index: TileIndex,
    ) -> Option<TileConnection> {
        let IndexedTile {
            tile: _,
            shape,
            origin,
        } = self.inner.get_tile(index)?;

        let tile_index = origin + shape.shape_kind.offset();
        let tile_kind = &tiles.kinds[shape.tile_kind];

        let connection_index = index - tile_index.coords;

        tile_kind.connections[shape.direction].inner[connection_index][direction]
    }

    pub fn get_mass(&self, tiles: &TilePalette) -> Real {
        self.inner
            .iter()
            .map(
                |IndexedTile {
                     tile,
                     shape,
                     origin: _,
                 }| {
                    tiles.kinds[shape.tile_kind].mass * tile.material.mass_multiplier()
                },
            )
            .sum()
    }

    pub fn draw(
        &self,
        tiles: &TilePalette,
        tile_atlas: &Texture2D,
        debug: bool,
        layer: u8,
        color: Color,
        draw_elements: bool,
        position: Point2<Real>,
    ) {
        let position = position.map(|x| x.round());

        for IndexedTile {
            tile: tile_data,
            shape:
                shape_data @ &EntityTileShape {
                    tile_kind: kind,
                    shape_kind: shape,
                    direction: tile_direction,
                    ..
                },
            origin,
        } in &self.inner
        {
            let tile_position = position + origin.coords.map(|x| x as Real) * TILE_SIZE_PIXELS;

            let Some(tile_kind) = tiles.kinds.get(kind) else {
                if layer != 1 {
                    continue;
                };

                // This tile's kind is invalid, so just draw a rectangle over each of its tiles
                for offset in shape.offsets() {
                    let corner = tile_position + offset.map(|x| x as Real);

                    macroquad::shapes::draw_rectangle(
                        corner.x as f32,
                        corner.y as f32,
                        TILE_SIZE_PIXELS as f32,
                        TILE_SIZE_PIXELS as f32,
                        Color::new(1.0, 0.0, 0.0, 0.75),
                    );
                }

                continue;
            };

            let thermal_color = if layer != 3 {
                const FREEZING: u16 = (27315 * TEMPERATURE_UNITS_PER_KELVIN as u32 / 100) as u16;
                const BOILING: u16 = (37315 * TEMPERATURE_UNITS_PER_KELVIN as u32 / 100) as u16;

                const SCALE: f32 = 1.0 / 128.0 / 100.0;

                match tile_data.temperature {
                    temp @ ..FREEZING => {
                        let t = (FREEZING - temp) as f32 * SCALE;
                        Color::new(1.0 - t, 1.0 - t, 1.0, 1.0)
                    }
                    temp @ BOILING.. => {
                        let t = (temp - BOILING) as f32 * SCALE;
                        Color::new(1.0, 1.0 - t, 1.0 - t, 1.0)
                    }
                    FREEZING..BOILING => Color::new(1.0, 1.0, 1.0, 1.0),
                }
            } else {
                Color::new(1.0, 1.0, 1.0, 1.0)
            };

            let color = mul_colors(color, thermal_color);

            if layer == tile_kind.layer || layer == 3 {
                tile_kind.draw(
                    tile_atlas,
                    tile_position,
                    *tile_data,
                    *shape_data,
                    color,
                    debug && layer != 3,
                    (layer == 3).then_some(&self.flows),
                    origin,
                );
            }

            if !draw_elements {
                continue;
            }

            for TileElement {
                position,
                kind,
                data_start,
            } in &tile_kind.elements
            {
                match kind {
                    TileElementKind::FanBlade {
                        radius: max_radius,
                        turn_speed: _,
                        direction: element_direction,
                        drag: _,
                    } => {
                        if layer != 2 {
                            continue;
                        }

                        let state = tile_data
                            .get_animation_state(*data_start, kind.num_animation_bits())
                            / TileElementKind::FAN_MOTION_SUBSTEPS;

                        let progress = if state < *max_radius as u32 {
                            *max_radius as u32 - state - 1
                        } else {
                            state - *max_radius as u32
                        };

                        let radius = (progress + 1) as Real;

                        let direction = element_direction.rotate_by(tile_direction);
                        let bounds = BoundingBox {
                            min: point![position.x, position.y - radius],
                            max: point![position.x + 1.0, position.y + radius],
                        }
                        .map_corners(|corner| {
                            direction.rotate_point_into_bounds(shape.pixel_size(), corner)
                        })
                        .translate(tile_position.coords);

                        macroquad::shapes::draw_rectangle(
                            bounds.min.x as f32,
                            bounds.min.y as f32,
                            bounds.size().x as f32,
                            bounds.size().y as f32,
                            mul_colors(kind.color(), color),
                        );
                    }
                    TileElementKind::Pins { protrusion } => {
                        if layer != 0 {
                            continue;
                        }

                        let short_protrusion = protrusion.saturating_sub(1) as i8;
                        let protrusion = *protrusion as i8;

                        for (corner, size) in [
                            (point![2, 8], vector![1, protrusion]),
                            (point![5, 8], vector![1, short_protrusion]),
                            (point![8, 5], vector![protrusion, 1]),
                            (point![8, 2], vector![short_protrusion, 1]),
                            (point![5, -protrusion], vector![1, protrusion]),
                            (point![2, -short_protrusion], vector![1, short_protrusion]),
                            (point![-protrusion, 2], vector![protrusion, 1]),
                            (point![-short_protrusion, 5], vector![short_protrusion, 1]),
                        ] {
                            let corner =
                                corner.map(|x| x as Real) + position.coords + tile_position.coords;

                            macroquad::shapes::draw_rectangle(
                                corner.x as f32,
                                corner.y as f32,
                                size.x as f32,
                                size.y as f32,
                                mul_colors(kind.color(), color),
                            );
                        }
                    }
                    TileElementKind::Plunger => {
                        if layer != 2 {
                            continue;
                        }

                        let connected = tile_data
                            .get_animation_state(*data_start, kind.num_animation_bits())
                            != 0;

                        let mut position = *position;

                        if !connected {
                            position += tile_direction.offset();
                        }

                        let size = shape.pixel_size();

                        let texture_size = tile_direction.inverse().rotate_bounds(size);

                        let texture_origin = tile_kind.textures[tile_direction]
                            .unwrap_or_else(|| tile_kind.textures[TileDirection::Default].unwrap())
                            + vector![size.x, 0.0];

                        let corner = position
                            + tile_position.coords
                            + tile_direction
                                .rotate_point_into_bounds(size, point![0.0, 0.0])
                                .coords;

                        let mut texture_origin = texture_origin;
                        texture_origin.y += texture_size.y
                            * tile_kind.materials[tile_data.material].unwrap_or_default() as Real;

                        let bounds = Rect {
                            x: texture_origin.x as f32,
                            y: texture_origin.y as f32,
                            w: texture_size.x as f32,
                            h: texture_size.y as f32,
                        };

                        macroquad::texture::draw_texture_ex(
                            tile_atlas,
                            corner.x as f32,
                            corner.y as f32,
                            mul_colors(kind.color(), color),
                            DrawTextureParams {
                                source: Some(bounds),
                                rotation: tile_direction.angle() as f32,
                                pivot: Some(corner.map(|x| x as f32).into()),
                                flip_y: true,
                                ..Default::default()
                            },
                        );
                    }
                }
            }
        }
    }

    pub fn rotate_counter_clockwise(&self) -> Self {
        let mut rotated = EntityTiles::default();

        let bounds = self.inner.bounds();
        let rotated_bounds = TileRect {
            origin: point![-bounds.max_y(), bounds.min_x()],
            size: vector![bounds.size.y, bounds.size.x],
        };

        rotated.inner.expand_to_fit_bounds(rotated_bounds);

        for IndexedTile {
            tile,
            shape,
            origin,
        } in &self.inner
        {
            let rotated_tile = *tile;
            let bounds_before = shape
                .shape_kind
                .bounds()
                .translate(origin.coords + shape.shape_kind.offset());
            let rotated_shape = shape.rotate_counter_clockwise();
            let rotated_corner = point![-bounds_before.max_y(), bounds_before.min_x()];
            let rotated_origin = rotated_corner - shape.shape_kind.offset();

            rotated
                .inner
                .insert_tile(rotated_origin, rotated_tile, rotated_shape)
                .expect("Rotated tiles shouldn't overlap");
        }

        rotated.flows = self.flows.clone();

        rotated.connections = self.connections.clone();
        for (_, connection) in &mut rotated.connections {
            connection.target_index = point![-connection.target_index.y, connection.target_index.x];
        }

        rotated
    }

    pub fn update_flows(&mut self, tiles: &TilePalette) {
        for IndexedTileMut { tile, .. } in &mut self.inner {
            tile.clear_flows();
        }
        self.flows.clear();

        let mut stack = self
            .inner
            .iter()
            .map(|IndexedTile { origin, .. }| (origin, None))
            .collect::<Vec<_>>();

        'outer: while let Some(&(source_index, flow)) = stack.last() {
            let Some(IndexedTileMut {
                tile,
                shape,
                origin,
            }) = self.inner.get_tile_mut(source_index)
            else {
                stack.pop();
                continue;
            };

            let tile_kind = &tiles.kinds[shape.tile_kind];
            if tile_kind.fluid_capacity == [0, 0] {
                stack.pop();
                continue;
            }
            let flow: Option<(FlowKey, TileDirection)> = flow;

            for (i, fluid_data) in tile.fluids.iter_mut().enumerate() {
                if tile_kind.fluid_capacity[i] == 0 || fluid_data.is_some() {
                    continue;
                }

                let flow = if let Some((source_flow, source_direction)) = flow {
                    let source_flow_data = &mut self.flows[source_flow];

                    let connection_index = source_index;
                    let connection_direction = source_direction.flip();

                    let local_connection_index =
                        connection_index - (origin.coords + shape.shape_kind.offset());

                    let connection = tile_kind.connections[shape.direction].inner
                        [local_connection_index][connection_direction];

                    let j = match connection {
                        Some(TileConnection::Fluid) => 0,
                        Some(TileConnection::AlternateFluid) => 1,
                        _ => {
                            break;
                        }
                    };

                    if i != j {
                        continue;
                    }

                    source_flow_data.fluid_capacity += tile_kind.fluid_capacity[i] as u32;
                    source_flow_data.connected_tiles += 1;

                    source_flow
                } else {
                    self.flows.insert(Flow {
                        fluid_kind: None,
                        fluid_amount: 0,
                        fluid_capacity: tile_kind.fluid_capacity[i] as u32,
                        connected_tiles: 1,
                    })
                };

                *fluid_data = Some(flow);

                for (index, &connection) in &tile_kind.connections[shape.direction].inner {
                    let index = index + (origin.coords + shape.shape_kind.offset());

                    for (direction, connection) in connection.into_iter() {
                        let j = match connection {
                            Some(TileConnection::Fluid) => 0,
                            Some(TileConnection::AlternateFluid) => 1,
                            _ => continue,
                        };

                        if j != i {
                            continue;
                        }

                        stack.push((index + direction.offset(), Some((flow, direction))))
                    }
                }

                continue 'outer;
            }

            stack.pop();
        }
    }

    pub fn update_connection_targets(&mut self, changes: &SecondaryMap<EntityKey, EntityKey>) {
        for (_, connection) in &mut self.connections {
            if let Some(&new_key) = changes.get(connection.target_entity) {
                connection.target_entity = new_key;
            };
        }
    }
}

fn mul_colors(lhs: Color, rhs: Color) -> Color {
    Color::new(lhs.r * rhs.r, lhs.g * rhs.g, lhs.b * rhs.b, lhs.a * rhs.a)
}

#[derive(Clone, Copy, PartialEq, Eq, Deserialize, Debug)]
pub enum FluidKind {
    Steam,
    Water,
    Fuel,
    Flux,
}

impl FluidKind {
    pub fn color(self) -> Color {
        match self {
            FluidKind::Steam => Color::new(1.0, 1.0, 1.0, 1.0),
            FluidKind::Water => Color::new(0.0, 0.357, 0.71, 1.0),
            FluidKind::Fuel => Color::new(1.0, 0.229, 0.114, 1.0),
            FluidKind::Flux => Color::new(0.0, 0.0, 1.0, 1.0),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Flow {
    pub fluid_kind: Option<FluidKind>,
    pub fluid_amount: u32,
    pub fluid_capacity: u32,
    pub connected_tiles: u32,
}

new_small_key_type! {
    pub struct FlowKey(u16);
}

#[derive(Clone, Copy, Debug)]
pub struct EntityConnection {
    pub target_entity: EntityKey,
    pub target_index: TileIndex,
    pub joint: Option<ImpulseJointHandle>,
}

new_small_key_type! {
    pub struct EntityConnectionKey(u16);
}
