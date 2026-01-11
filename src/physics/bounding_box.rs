use miscellaneous_grids::tile_rect::TileRect;
use nalgebra::{Point2, Vector2, point};

use crate::physics::{Real, entity::tile::TileDirection};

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

    pub fn size(&self) -> Vector2<Real> {
        self.max - self.min
    }

    pub fn center(&self) -> Point2<Real> {
        self.min + self.size() / 2.0
    }

    pub fn map_corners(&self, function: impl FnMut(Point2<Real>) -> Point2<Real>) -> Self {
        self.map_corners_unchecked(function).check_min_max()
    }

    pub fn map_corners_unchecked(
        &self,
        mut function: impl FnMut(Point2<Real>) -> Point2<Real>,
    ) -> Self {
        Self {
            min: function(self.min),
            max: function(self.max),
        }
    }

    pub fn check_min_max(&self) -> Self {
        Self {
            min: point![self.min.x.min(self.max.x), self.min.y.min(self.max.y)],
            max: point![self.min.x.max(self.max.x), self.min.y.max(self.max.y)],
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

    pub fn bottom(&self) -> Real {
        self.min.y
    }

    pub fn top(&self) -> Real {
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
            min_fn(scaled.bottom()) as isize
        ];
        let max_corner = point![
            max_fn(scaled.right()) as isize,
            max_fn(scaled.top()) as isize
        ];

        TileRect {
            origin: min_corner,
            size: (max_corner - min_corner).map(|x| x.max(0) as usize),
        }
    }

    pub fn scale(&self, scale: Real) -> Self {
        self.map_corners_unchecked(|corner| corner * scale)
    }

    pub fn translate(&self, translation: Vector2<Real>) -> Self {
        self.map_corners_unchecked(|corner| corner + translation)
    }

    pub fn rotate_point_counter_clockwise(&self, point: Point2<Real>) -> Point2<Real> {
        let point = point - self.min.coords;
        let rotated_point = point![self.size().y - point.y, point.x];
        rotated_point + self.min.coords
    }

    pub fn rotate_point_by(&self, point: Point2<Real>, direction: TileDirection) -> Point2<Real> {
        let mut point_acc = point;
        for _ in 0..direction as usize {
            point_acc = self.rotate_point_counter_clockwise(point_acc);
        }

        point_acc
    }

    pub fn rotate_counter_clockwise_within(&self, bounds: BoundingBox) -> Self {
        self.map_corners(|corner| bounds.rotate_point_counter_clockwise(corner))
    }

    pub fn rotate_within_by(&self, bounds: BoundingBox, direction: TileDirection) -> Self {
        let mut bounds_acc = *self;
        for _ in 0..direction as usize {
            bounds_acc = bounds_acc.rotate_counter_clockwise_within(bounds);
        }

        bounds_acc
    }
}
