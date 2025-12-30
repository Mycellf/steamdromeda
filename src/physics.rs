use std::sync::Arc;

use miscellaneous_grids::{
    TileIndexOffset,
    multi_tile_grid::{MultiTileGrid, TileShape},
    tile_grid::{Empty, TileGrid},
    tile_rect::TileRect,
};
use nalgebra::{Point2, Vector2, point};
use slotmap::{SlotMap, new_key_type};
use small_slot_map::{InvalidateEmptySlots, SmallSlotMap, new_small_key_type};

use crate::UPDATE_DT;

pub type Real = f64;

pub struct Physics {
    pub entities: SlotMap<EntityKey, Entity>,
    /// TODO: Keep this from using too much memory when objects get very far apart
    chunks: TileGrid<Vec<EntityKey>>,

    pub tiles: SmallSlotMap<TileKindKey, TileKind, InvalidateEmptySlots>,
}

pub const TILE_SIZE_PIXELS: Real = 8.0;
pub const CHUNK_SIZE_TILES: Real = 16.0;
pub const CHUNK_SIZE_PIXELS: Real = CHUNK_SIZE_TILES * TILE_SIZE_PIXELS;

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
    pub animation_frame: u8,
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

impl Entity {
    pub fn world_bounding_box(&self) -> BoundingBox {
        self.world_bounding_box_to_local(self.local_bounding_box())
    }

    pub fn local_bounding_box(&self) -> BoundingBox {
        let tile_bounds = self.tiles.bounds();
        BoundingBox::new(
            tile_bounds.min_corner().map(|x| x as Real) * TILE_SIZE_PIXELS,
            tile_bounds.size.map(|x| x as Real) * TILE_SIZE_PIXELS,
        )
    }

    pub fn world_bounding_box_to_local(&self, bounding_box: BoundingBox) -> BoundingBox {
        bounding_box.map_corners(|corner| self.world_point_to_local(corner))
    }

    pub fn local_bounding_box_to_world(&self, bounding_box: BoundingBox) -> BoundingBox {
        bounding_box.map_corners(|corner| self.local_point_to_world(corner))
    }

    pub fn world_point_to_local(&self, point: Point2<Real>) -> Point2<Real> {
        point - self.position.coords
    }

    pub fn local_point_to_world(&self, point: Point2<Real>) -> Point2<Real> {
        point + self.position.coords
    }

    pub fn predicted_displacement(&self) -> Vector2<Real> {
        self.velocity * UPDATE_DT
    }

    pub fn predicted_swept_volume(&self, axis: usize) -> BoundingBox {
        self.world_bounding_box()
            .expand_by(axis, self.predicted_displacement()[axis])
    }
}

impl Physics {
    pub fn update_chunks(&mut self, axis: usize) {
        for (_, chunk) in &mut self.chunks {
            chunk.clear();
        }

        for (key, entity) in &mut self.entities {
            for index in entity
                .predicted_swept_volume(axis)
                .into_tiles_inclusive(CHUNK_SIZE_PIXELS)
                .indices()
            {
                self.chunks[index].push(key);
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct BoundingBox {
    pub min: Point2<Real>,
    pub max: Point2<Real>,
}

impl BoundingBox {
    pub fn new(min_corner: Point2<Real>, size: Vector2<Real>) -> Self {
        Self {
            min: min_corner,
            max: min_corner + size,
        }
    }

    pub fn map_corners(&self, mut function: impl FnMut(Point2<Real>) -> Point2<Real>) -> Self {
        Self {
            min: function(self.min),
            max: function(self.max),
        }
    }

    pub fn intersects(&self, other: Self) -> bool {
        self.min.x < other.max.x
            && self.min.y < other.max.y
            && other.min.x < self.max.x
            && other.min.y < self.max.y
    }

    pub fn contains(&self, other: Self) -> bool {
        self.min.x <= other.min.x
            && self.max.x >= other.max.x
            && self.min.y <= other.min.y
            && self.max.y >= other.max.y
    }

    pub fn intersection(&self, other: Self) -> Option<Self> {
        self.intersects(other).then(|| Self {
            min: point![self.min.x.max(other.min.x), self.min.y.max(other.min.y)],
            max: point![self.max.x.min(other.max.x), self.max.y.min(other.max.y)],
        })
    }

    pub fn combined_bounding_box(&self, other: Self) -> Self {
        Self {
            min: point![self.min.x.min(other.min.x), self.min.y.min(other.min.y)],
            max: point![self.max.x.max(other.max.x), self.max.y.max(other.max.y)],
        }
    }

    pub fn left(&self) -> Real {
        self.min.x
    }

    pub fn right(&self) -> Real {
        self.max.x
    }

    pub fn top(&self) -> Real {
        self.min.y
    }

    pub fn bottom(&self) -> Real {
        self.max.y
    }

    pub fn into_tiles_inclusive(&self, tile_size: Real) -> TileRect {
        self.into_tiles(tile_size, Real::floor, Real::ceil)
    }

    pub fn into_tiles_exclusive(&self, tile_size: Real) -> TileRect {
        self.into_tiles(tile_size, Real::ceil, Real::floor)
    }

    pub fn into_tiles_round_to_min(&self, tile_size: Real) -> TileRect {
        self.into_tiles(tile_size, Real::floor, Real::floor)
    }

    fn into_tiles(
        &self,
        tile_size: Real,
        min_fn: impl Fn(Real) -> Real,
        max_fn: impl Fn(Real) -> Real,
    ) -> TileRect {
        let scaled = self.scale(1.0 / tile_size);

        let min_corner = point![
            min_fn(scaled.left()) as isize,
            min_fn(scaled.top()) as isize
        ];
        let max_corner = point![
            max_fn(scaled.right()) as isize,
            max_fn(scaled.bottom()) as isize
        ];

        TileRect {
            origin: min_corner,
            size: (max_corner - min_corner).map(|x| x.max(0) as usize),
        }
    }

    pub fn scale(&self, scale: Real) -> Self {
        self.map_corners(|corner| corner * scale)
    }

    pub fn translate(&self, translation: Vector2<Real>) -> Self {
        self.map_corners(|corner| corner + translation)
    }

    pub fn expand_by(&self, axis: usize, translation: Real) -> Self {
        let mut result = *self;

        if translation > 0.0 {
            result.max[axis] += translation;
        } else {
            result.min[axis] += translation;
        }

        result
    }
}
