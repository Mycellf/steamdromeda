use macroquad::{
    color::Color,
    input::{KeyCode, MouseButton},
    prelude::Material,
    texture::Texture2D,
};
use miscellaneous_grids::{
    TileIndex,
    multi_tile_grid::{IndexedTile, RemovedTile, TileShape},
    tile_rect::TileRect,
};
use nalgebra::{Point2, Vector2, point, vector};
use slotmap::{SecondaryMap, SlotMap};

use crate::{
    UPDATE_DT,
    physics::{
        Real, TILE_SIZE_PIXELS,
        entity::{
            Entity, EntityKey, EntityTiles,
            tile::{EntityTileData, EntityTileShape, TileDirection, TileKindSet, TileMaterial},
        },
    },
};

#[derive(Debug)]
pub struct Editor {
    pub origin: Point2<Real>,
    pub size: Vector2<usize>,

    pub mouse_position: Point2<Real>,
    pub cursor: Option<Cursor>,

    pub add_tile: bool,

    pub root_entity: EntityKey,
    pub entities: SlotMap<EntityKey, EntityTiles>,
}

#[derive(Clone, Debug)]
pub struct Cursor {
    pub entities: SecondaryMap<EntityKey, EntityTiles>,
    pub offset: Vector2<Real>,
    pub original_position: Option<TileIndex>,
    pub rotation_offset: TileDirection,

    pub target_position: Option<TileIndex>,
    pub returning: bool,
}

impl Cursor {
    pub fn set_target_position(
        &mut self,
        mouse_position: Point2<Real>,
        target_position: TileIndex,
    ) {
        let position = self.get_position(mouse_position);

        self.target_position = Some(target_position);
        self.offset = position - target_position.map(|x| x as Real) * TILE_SIZE_PIXELS;
    }

    pub fn get_position(&self, mouse_position: Point2<Real>) -> Point2<Real> {
        if let Some(old_target_position) = self.target_position {
            old_target_position.map(|x| x as Real) * TILE_SIZE_PIXELS + self.offset
        } else {
            mouse_position + self.offset
        }
    }

    pub fn get_potential_tile_position(&self, mouse_position: Point2<Real>) -> TileIndex {
        if let Some(target_position) = self.target_position {
            target_position
        } else {
            (self.get_position(mouse_position) / TILE_SIZE_PIXELS).map(|x| x.round() as isize)
        }
    }

    pub fn rotate_by(&mut self, direction: TileDirection) {
        for _ in 0..direction as usize {
            self.rotate_counter_clockwise();
        }
    }

    pub fn rotate_counter_clockwise(&mut self) {
        for (_, entity) in &mut self.entities {
            *entity = entity.rotate_counter_clockwise();
        }
        self.offset = vector![-self.offset.y - TILE_SIZE_PIXELS, self.offset.x];
        self.rotation_offset = self
            .rotation_offset
            .rotate_by(TileDirection::CounterClockwise);
    }

    pub fn undo_rotation_offset(&mut self) {
        self.rotate_by(self.rotation_offset.inverse());
        self.rotation_offset = TileDirection::Default;
    }
}

impl Editor {
    pub fn new(origin: Point2<Real>, size: Vector2<usize>) -> Self {
        let mut entities = SlotMap::default();
        let root_entity = entities.insert(EntityTiles::default());

        Self {
            origin,
            size,

            mouse_position: point![0.0, 0.0],
            cursor: None,

            add_tile: true,

            root_entity,
            entities,
        }
    }

    pub fn step(&mut self, tiles: &TileKindSet) {
        if self.add_tile {
            self.add_tile = false;

            let root_entity = &mut self.entities[self.root_entity];

            for (position, name) in [
                (point![0, 0], "hull"),
                (point![0, 1], "big_fan"),
                (point![0, 2], "small_fan"),
                (point![0, 3], "big_hull"),
                (point![0, 4], "tank"),
                (point![0, 6], "cross_pipe"),
                (point![0, 7], "passover_pipe"),
                (point![0, 8], "tee_pipe"),
                (point![1, 6], "straight_pipe"),
                (point![1, 7], "corner_pipe"),
                (point![1, 8], "core"),
            ] {
                root_entity
                    .inner
                    .insert_tile(
                        position,
                        EntityTileData::new(TileMaterial::Copper),
                        tiles
                            .get_tile_shape(tiles.names[name], TileDirection::Default)
                            .unwrap(),
                    )
                    .expect("tiles shouldn't overlap");
            }

            root_entity.update_flows(tiles);
        }

        if let Some(cursor) = &self.cursor
            && let Some(target_position) = cursor.target_position
            && let Some(cursor) = &mut self.cursor
        {
            if cursor.offset.iter().all(|x| x.abs() < 0.5) {
                let cursor = self.cursor.take().expect("cursor should be Some");

                for (key, entity) in cursor.entities {
                    let destination_entity = &mut self.entities[key];

                    for RemovedTile {
                        tile,
                        shape,
                        origin,
                    } in entity.inner
                    {
                        destination_entity
                            .inner
                            .insert_tile(origin + target_position.coords, tile, shape)
                            .expect("The placement area should be valid");
                    }

                    destination_entity.update_flows(tiles);
                }
            } else {
                cursor
                    .offset
                    .apply(|x| *x = exp_decay(*x, 0.0, 50.0, UPDATE_DT));
            }
        }
    }

    pub fn mouse_down(&mut self, tiles: &TileKindSet, input: MouseButton, position: Point2<Real>) {
        self.mouse_position = position;

        if input == MouseButton::Left && self.cursor.is_none() {
            let mouse_index =
                ((position - self.origin.coords) / TILE_SIZE_PIXELS).map(|x| x.floor() as isize);

            let root_entity = &mut self.entities[self.root_entity];

            if (macroquad::input::is_key_down(KeyCode::LeftAlt)
                || macroquad::input::is_key_down(KeyCode::RightAlt))
                && let Some(IndexedTile {
                    tile,
                    shape,
                    origin,
                }) = root_entity.inner.get_tile(mouse_index)
            {
                let mut cursor_tiles = EntityTiles::default();
                let mut tile = *tile;
                tile.clear_flows();
                cursor_tiles
                    .inner
                    .insert_tile(origin, tile, *shape)
                    .expect("tiles should be empty");

                let mut entities = SecondaryMap::default();
                entities.insert(self.root_entity, cursor_tiles);

                self.cursor = Some(Cursor {
                    entities,
                    offset: self.origin - self.mouse_position,
                    original_position: None,
                    rotation_offset: TileDirection::Default,

                    target_position: None,
                    returning: false,
                });
            } else if let Some(RemovedTile {
                mut tile,
                shape,
                origin,
            }) = root_entity.inner.remove_tile(mouse_index)
            {
                let mut cursor_tiles = EntityTiles::default();
                tile.clear_flows();
                cursor_tiles
                    .inner
                    .insert_tile(origin, tile, shape)
                    .expect("tiles should be empty");

                let mut entities = SecondaryMap::default();
                entities.insert(self.root_entity, cursor_tiles);

                self.cursor = Some(Cursor {
                    entities,
                    offset: self.origin - self.mouse_position,
                    original_position: Some(point![0, 0]),
                    rotation_offset: TileDirection::Default,

                    target_position: None,
                    returning: false,
                });

                root_entity.update_flows(tiles);
            }
        }
    }

    pub fn mouse_up(&mut self, _tiles: &TileKindSet, _input: MouseButton, position: Point2<Real>) {
        self.mouse_position = position;

        if let Some(cursor) = &self.cursor
            && cursor.target_position.is_none()
        {
            if self.mouse_position.x - self.origin.x < -24.0 {
                self.cursor = None;
            } else if self.is_cursor_valid()
                && let Some(cursor) = &mut self.cursor
            {
                cursor.set_target_position(
                    self.mouse_position,
                    cursor.get_potential_tile_position(self.mouse_position),
                );
            } else if let Some(cursor) = &mut self.cursor {
                cursor.undo_rotation_offset();

                if let Some(cursor) = &self.cursor
                    && let Some(original_position) = cursor.original_position
                    && self.is_cursor_valid_with_position(&cursor, original_position)
                    && let Some(cursor) = &mut self.cursor
                {
                    cursor.set_target_position(self.mouse_position, original_position);
                    cursor.returning = true;
                } else {
                    self.cursor = None;
                }
            }
        }
    }

    pub fn key_down(&mut self, input: KeyCode) {
        match input {
            KeyCode::Q => {
                if let Some(cursor) = &mut self.cursor
                    && !cursor.returning
                {
                    cursor.rotate_counter_clockwise();
                }
            }
            KeyCode::E => {
                if let Some(cursor) = &mut self.cursor
                    && !cursor.returning
                {
                    cursor.rotate_by(TileDirection::Clockwise);
                }
            }
            _ => (),
        }
    }

    pub fn is_cursor_valid(&self) -> bool {
        if let Some(cursor) = &self.cursor {
            cursor.target_position.is_some()
                || self.is_cursor_valid_with_position(
                    cursor,
                    cursor.get_potential_tile_position(self.mouse_position),
                )
        } else {
            false
        }
    }

    pub fn is_cursor_valid_with_position(
        &self,
        cursor: &Cursor,
        cursor_position: TileIndex,
    ) -> bool {
        cursor
            .entities
            .iter()
            .map(|(_, entity)| &entity.inner)
            .flatten()
            .all(
                |IndexedTile {
                     tile: _,
                     shape,
                     origin,
                 }| self.can_insert_tile(origin + cursor_position.coords, *shape),
            )
    }

    pub fn mouse_moved(&mut self, position: Point2<Real>) {
        self.mouse_position = position;
    }

    pub fn draw(
        &self,
        tiles: &TileKindSet,
        tile_atlas: &Texture2D,
        fluid_material: &Material,
        debug: bool,
    ) {
        macroquad::shapes::draw_rectangle(
            self.origin.x as f32,
            self.origin.y as f32,
            (self.size.x as Real * TILE_SIZE_PIXELS) as f32,
            (self.size.y as Real * TILE_SIZE_PIXELS) as f32,
            Color::new(0.5, 0.5, 1.0, 0.5),
        );

        for x in 0..self.size.x {
            for y in 0..self.size.y {
                if (x + y) % 2 != 0 {
                    continue;
                }

                macroquad::shapes::draw_rectangle(
                    (self.origin.x + x as Real * TILE_SIZE_PIXELS) as f32,
                    (self.origin.y + y as Real * TILE_SIZE_PIXELS) as f32,
                    TILE_SIZE_PIXELS as f32,
                    TILE_SIZE_PIXELS as f32,
                    Color::new(0.5, 0.5, 1.0, 0.25),
                );
            }
        }

        Entity::draw_group(
            tiles,
            tile_atlas,
            Color::new(1.0, 1.0, 1.0, 1.0),
            debug,
            true,
            Some(fluid_material),
            self.entities
                .iter()
                .map(|(_, entity)| (self.origin, entity)),
        );

        if let Some(cursor) = &self.cursor {
            let cursor_position = cursor.get_position(self.mouse_position);

            if self.is_cursor_valid() && !cursor.returning {
                let rounded_cursor_position = cursor
                    .get_potential_tile_position(self.mouse_position)
                    .map(|x| x as Real)
                    * TILE_SIZE_PIXELS;

                Entity::draw_group(
                    tiles,
                    tile_atlas,
                    Color::new(0.0, 0.0, 0.0, 1.0),
                    false,
                    false,
                    None,
                    cursor
                        .entities
                        .iter()
                        .map(|(_, entity)| (rounded_cursor_position, entity)),
                );
            }

            Entity::draw_group(
                tiles,
                tile_atlas,
                Color::new(1.0, 1.0, 1.0, 1.0),
                debug,
                true,
                None,
                cursor
                    .entities
                    .iter()
                    .map(|(_, entity)| (cursor_position, entity)),
            );
        }
    }

    pub fn can_insert_tile(&self, origin: TileIndex, shape: EntityTileShape) -> bool {
        if let Some(bounds) = shape.bounds_hint() {
            if !self.grid_contains_bounds(bounds.translate(origin.coords)) {
                return false;
            }
        } else {
            for offset in shape.offsets() {
                let index = origin + offset;

                if !self.grid_contains_index(index) {
                    return false;
                }
            }
        }

        for (_, entity) in &self.entities {
            if !entity.inner.can_insert_tile(origin, shape) {
                return false;
            }
        }

        true
    }

    pub fn grid_contains_bounds(&self, bounds: TileRect) -> bool {
        bounds.origin.x >= 0
            && bounds.origin.y >= 0
            && bounds.origin.x <= (self.size.x - bounds.size.x) as isize
            && bounds.origin.y <= (self.size.y - bounds.size.y) as isize
    }

    pub fn grid_contains_index(&self, index: TileIndex) -> bool {
        index.x >= 0
            && index.y >= 0
            && index.x < self.size.x as isize
            && index.y < self.size.y as isize
    }

    pub fn size_pixels(&self) -> Vector2<Real> {
        self.size.map(|x| x as Real) * TILE_SIZE_PIXELS
    }

    pub fn camera_center(&self) -> Point2<Real> {
        self.origin + self.size_pixels() / 2.0
    }
}

/// CREDIT: Freya Holmér: <https://www.youtube.com/watch?v=LSNQuFEDOyQ>
#[must_use]
pub fn exp_decay(a: Real, b: Real, decay: Real, dt: Real) -> Real {
    b + (a - b) * (-decay * dt).exp()
}
