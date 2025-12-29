use std::sync::Arc;

use miscellaneous_grids::{
    TileIndexOffset,
    multi_tile_grid::{MultiTileGrid, TileShape},
    tile_grid::{Empty, TileGrid},
    tile_rect::TileRect,
};
use nalgebra::{Point2, Vector2};
use slotmap::{SlotMap, new_key_type};
use small_slot_map::{InvalidateEmptySlots, SmallSlotMap, new_small_key_type};

use crate::UPDATE_DT;

pub type Real = f64;

pub struct Physics {
    pub entities: SlotMap<EntityKey, Entity>,
    chunks: TileGrid<Vec<EntityKey>>,

    pub tiles: SmallSlotMap<TileKindKey, TileKind, InvalidateEmptySlots>,
}

pub const TILE_SIZE: Real = 8.0;

pub struct Entity {
    pub tiles: MultiTileGrid<EntityTile, EntityTileShape>,

    pub position: Point2<Real>,
    pub velocity: Vector2<Real>,

    pub force: Vector2<Real>,
    pub impulse: Vector2<Real>,
}

new_key_type! {
    pub struct EntityKey;
}

#[derive(Clone, Copy, Debug)]
pub struct EntityTile {
    pub kind: TileKindKey,
    pub data: Option<TileData>,
}

#[derive(Clone, Debug)]
pub struct EntityTileShape {
    pub bounding_boxes: Arc<TileGrid<TileBounds>>,
}

pub struct TileKind {
    /// Ordered default, ccw, flipped, cw
    pub shape_rotations: [Arc<TileGrid<TileBounds>>; 4],
}

new_small_key_type! {
    pub struct TileKindKey(u16);
}

#[derive(Clone, Copy, Debug)]
pub enum TileData {}

impl TileShape for EntityTileShape {
    fn offsets(&self) -> impl Iterator<Item = TileIndexOffset> {
        self.bounding_boxes.iter().map(|(offset, _)| offset.coords)
    }

    fn bounds_hint(&self) -> Option<TileRect> {
        Some(self.bounding_boxes.bounds())
    }
}

#[derive(Clone, Debug)]
pub struct TileBounds {
    pub bounding_boxes: Vec<BoundingBox>,
}

impl TileBounds {
    pub const fn new() -> Self {
        Self {
            bounding_boxes: Vec::new(),
        }
    }
}

impl Default for TileBounds {
    fn default() -> Self {
        Self::new()
    }
}

impl Empty for TileBounds {
    fn empty() -> &'static Self {
        const { &Self::new() }
    }

    fn is_empty(&self) -> bool {
        self.bounding_boxes.is_empty()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct BoundingBox {
    pub min_corner: Point2<Real>,
    pub max_corner: Point2<Real>,
}

impl BoundingBox {
    pub fn new(min_corner: Point2<Real>, size: Vector2<Real>) -> Self {
        Self {
            min_corner,
            max_corner: min_corner + size,
        }
    }
}

impl Entity {
    pub fn bounding_box(&self) -> BoundingBox {
        let tile_bounds = self.tiles.bounds();
        BoundingBox::new(
            self.position + tile_bounds.min_corner().coords.map(|x| x as Real) * TILE_SIZE,
            tile_bounds.size.map(|x| x as Real) * TILE_SIZE,
        )
    }

    pub fn predicted_displacement(&self) -> Vector2<Real> {
        self.velocity * UPDATE_DT
    }
}

impl Physics {}
