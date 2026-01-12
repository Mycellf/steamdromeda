use macroquad::{color::Color, texture::Texture2D};
use miscellaneous_grids::TileIndex;
use nalgebra::{Point2, Vector2, point};
use slotmap::SlotMap;

use crate::physics::{
    Real, TILE_SIZE_PIXELS,
    entity::{
        EntityKey, EntityTiles,
        tile::{EntityTileShape, TileKindSet},
    },
};

#[derive(Debug)]
pub struct Editor {
    pub origin: Point2<Real>,
    pub size: Vector2<usize>,

    pub mouse_position: Point2<Real>,
    pub cursor: EntityTiles,
    pub cursor_offset: Option<Vector2<Real>>,

    pub root_entity: EntityKey,
    pub entities: SlotMap<EntityKey, EntityTiles>,
    pub disconnected: EntityTiles,
}

impl Editor {
    pub fn new(origin: Point2<Real>, size: Vector2<usize>) -> Self {
        let mut entities = SlotMap::default();
        let root_entity = entities.insert(EntityTiles::default());

        Self {
            origin,
            size,

            mouse_position: point![0.0, 0.0],
            cursor: EntityTiles::default(),
            cursor_offset: None,

            root_entity,
            entities,
            disconnected: EntityTiles::default(),
        }
    }

    pub fn draw(&self, tiles: &TileKindSet, tile_atlas: &Texture2D) {
        for layer in 0..3 {
            for (_, entity) in &self.entities {
                entity.draw(
                    tiles,
                    tile_atlas,
                    false,
                    layer,
                    Color::new(1.0, 1.0, 1.0, 1.0),
                    self.origin,
                );
            }
        }

        if let Some(offset) = self.cursor_offset {
            for layer in 0..3 {
                self.cursor.draw(
                    tiles,
                    tile_atlas,
                    false,
                    layer,
                    Color::new(1.0, 1.0, 1.0, 1.0),
                    self.mouse_position + offset,
                )
            }
        }
    }

    pub fn can_insert_tile(&self, origin: TileIndex, shape: EntityTileShape) -> bool {
        if !self.disconnected.inner.can_insert_tile(origin, shape) {
            return false;
        }

        for (_, entity) in &self.entities {
            if !entity.inner.can_insert_tile(origin, shape) {
                return false;
            }
        }

        true
    }

    pub fn pixel_size(&self) -> Vector2<Real> {
        self.size.map(|x| x as Real) * TILE_SIZE_PIXELS
    }

    pub fn mouse_moved(&mut self, position: Point2<Real>) {
        self.mouse_position = position;
    }
}
