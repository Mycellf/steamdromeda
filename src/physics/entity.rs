pub mod tile;

use macroquad::{
    color::Color,
    input::KeyCode,
    math::Rect,
    texture::{DrawTextureParams, Texture2D},
};
use miscellaneous_grids::{
    multi_tile_grid::{IndexedTile, IndexedTileMut, MultiTileGrid, TileShape},
    tile_rect::TileRect,
};
use nalgebra::{Isometry2, Point2, UnitComplex, Vector2, point};
use rapier2d_f64::prelude::{
    ColliderBuilder, ColliderHandle, MassProperties, RigidBodyBuilder, RigidBodyHandle, SharedShape,
};
use slotmap::new_key_type;

use crate::{
    UPDATES_PER_SECOND,
    physics::{
        PIXELS_PER_METER, Real, TILE_SIZE_PIXELS, TileKindSet,
        bounding_box::BoundingBox,
        entity::tile::{
            EntityTileData, EntityTileShape, TileDirection, TileElement, TileElementKind,
            TileFunctionKind,
        },
        rapier_info::RapierInfo,
    },
};

#[derive(Debug)]
pub struct Entity {
    pub display_position: Point2<Real>,
    pub corrected_display_position: Point2<Real>,

    pub tiles: EntityTiles,
    pub kind: EntityKind,

    pub rigid_body: RigidBodyHandle,
    pub collider: Option<ColliderHandle>,

    /// Units = kilograms
    pub mass: Real,
    pub connected_mass: Real,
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
    pub fn new(
        key: EntityKey,
        rapier: &mut RapierInfo,
        kind: EntityKind,
        position: Point2<Real>,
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

        Self {
            display_position: position,
            corrected_display_position: position,

            tiles: EntityTiles::default(),
            kind,

            rigid_body,
            collider: None,

            mass: 0.0,
            connected_mass: 0.0,
        }
    }

    pub fn step_before(&mut self, rapier: &mut RapierInfo, tiles: &TileKindSet) {
        let rigid_body = &mut rapier.rigid_bodies[self.rigid_body];

        rigid_body.reset_forces(false);

        for IndexedTileMut {
            tile,
            shape:
                EntityTileShape {
                    kind,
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
                    TileFunctionKind::Booster {
                        force,
                        direction: function_direction,
                    } => {
                        let direction = function_direction.rotate_by(*tile_direction);

                        if macroquad::input::is_key_down(match direction {
                            TileDirection::Default => KeyCode::D,
                            TileDirection::CounterClockwise => KeyCode::W,
                            TileDirection::Flipped => KeyCode::A,
                            TileDirection::Clockwise => KeyCode::S,
                        }) {
                            let force = direction.offset::<Real>() * *force * PIXELS_PER_METER;

                            rigid_body.add_force(force.into(), true);
                            active = true;
                        }
                    }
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
                }
            }
        }
    }

    pub fn step_after(&mut self, _rapier: &mut RapierInfo, _tiles: &TileKindSet) {}

    pub fn update_colliders(&mut self, rapier: &mut RapierInfo, tiles: &TileKindSet) {
        let mut shapes = Vec::new();
        self.mass = 0.0;

        for IndexedTileMut {
            tile,
            shape,
            origin,
        } in &mut self.tiles.inner
        {
            let Some(tile_kind) = tiles.kinds.get(shape.kind) else {
                continue;
            };

            self.mass += tile_kind.mass;

            let origin = origin - shape.shape.offset();
            let local_origin = origin.map(|x| x as Real * TILE_SIZE_PIXELS);
            let tile_bounds = shape
                .shape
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
}

impl EntityTiles {
    pub fn draw(
        &self,
        tiles: &TileKindSet,
        tile_atlas: &Texture2D,
        debug: bool,
        layer: u8,
        color: Color,
        position: Point2<Real>,
    ) {
        for IndexedTile {
            tile: tile @ EntityTileData { material, .. },
            shape:
                EntityTileShape {
                    kind,
                    shape,
                    direction: tile_direction,
                    ..
                },
            origin,
        } in &self.inner
        {
            let world_origin = position + origin.coords.map(|x| x as Real) * TILE_SIZE_PIXELS;

            let Some(tile_kind) = tiles.kinds.get(*kind) else {
                // This tile's kind is invalid, so just draw a rectangle over each of its tiles
                for offset in shape.offsets() {
                    let corner = world_origin + offset.map(|x| x as Real);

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

            if tile_kind.layer != layer {
                continue;
            }

            let collider = &tile_kind.colliders;

            let size = shape.pixel_size();

            let texture_size = if tile_kind.rotate_textures {
                tile_direction.inverse().rotate_bounds(size)
            } else {
                size
            };

            let mut texture_origin = tile_kind.textures[*tile_direction]
                .unwrap_or_else(|| tile_kind.textures[TileDirection::Default].unwrap());

            texture_origin.y +=
                texture_size.y * tile_kind.materials[*material].unwrap_or_default() as Real;

            let bounds = Rect {
                x: texture_origin.x as f32,
                y: texture_origin.y as f32,
                w: texture_size.x as f32,
                h: texture_size.y as f32,
            };

            let corner = world_origin
                + if tile_kind.rotate_textures {
                    tile_direction.rotate_point_into_bounds(size, point![0.0, 0.0])
                } else {
                    point![0.0, 0.0]
                }
                .coords;

            macroquad::texture::draw_texture_ex(
                tile_atlas,
                corner.x as f32,
                corner.y as f32,
                color,
                DrawTextureParams {
                    source: Some(bounds),
                    rotation: tile_kind
                        .rotate_textures
                        .then(|| tile_direction.angle() as f32)
                        .unwrap_or_default(),
                    pivot: Some(corner.map(|x| x as f32).into()),
                    flip_y: true,
                    ..Default::default()
                },
            );

            if debug {
                for (i, &(offset, cuboid)) in collider.iter().enumerate().rev() {
                    let half_extents =
                        tile_direction.rotate_bounds(Vector2::from(cuboid.half_extents));

                    let min_corner = world_origin
                        + tile_direction.rotate_point_into_bounds(size, offset).coords
                        - half_extents;
                    let size = half_extents * 2.0;
                    let t = (i % 4) as f32 / 4.0;
                    macroquad::shapes::draw_rectangle_lines(
                        min_corner.x as f32,
                        min_corner.y as f32,
                        size.x as f32,
                        size.y as f32,
                        2.0,
                        Color::new(1.0 - t, 0.0, 1.0, 1.0),
                    );
                }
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
                        let state = tile
                            .get_animation_state(*data_start, kind.num_animation_bits())
                            / TileElementKind::FAN_MOTION_SUBSTEPS;

                        let progress = if state < *max_radius as u32 {
                            *max_radius as u32 - state - 1
                        } else {
                            state - *max_radius as u32
                        };

                        let radius = (progress + 1) as Real;

                        let direction = element_direction.rotate_by(*tile_direction);
                        let bounds = BoundingBox {
                            min: point![position.x, position.y - radius],
                            max: point![position.x + 1.0, position.y + radius],
                        }
                        .map_corners(|corner| direction.rotate_point_into_bounds(size, corner))
                        .translate(world_origin.coords);

                        macroquad::shapes::draw_rectangle(
                            bounds.min.x as f32,
                            bounds.min.y as f32,
                            bounds.size().x as f32,
                            bounds.size().y as f32,
                            mul_colors(kind.color(), color),
                        );
                    }
                }
            }
        }
    }
}

fn mul_colors(lhs: Color, rhs: Color) -> Color {
    Color::new(lhs.r * rhs.r, lhs.g * rhs.g, lhs.b * rhs.b, lhs.a * rhs.a)
}
