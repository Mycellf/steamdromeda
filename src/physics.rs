use macroquad::color::Color;
use miscellaneous_grids::{
    TileIndexOffset,
    multi_tile_grid::{IndexedTile, MultiTileGrid, TileShape},
    tile_rect::TileRect,
};
use nalgebra::{Isometry2, Point2, UnitComplex, Vector2, point, vector};
use rapier2d_f64::prelude::{
    ColliderBuilder, ColliderHandle, Cuboid, IntegrationParameters, MassProperties,
    RigidBodyBuilder, RigidBodyHandle, SharedShape,
};
use slotmap::{SlotMap, new_key_type};
use small_slot_map::{InvalidateEmptySlots, SmallSlotMap, new_small_key_type};

use crate::{UPDATE_DT, rapier_info::RapierInfo};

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
                    ..Default::default()
                },
                GRAVITY,
            ),

            tiles: TileKindSet::default(),
        }
    }

    pub fn step(&mut self) {
        self.rapier.step();
    }
}

#[derive(Debug)]
pub struct Entity {
    pub tiles: MultiTileGrid<EntityTileData, EntityTileShape>,
    pub kind: EntityKind,

    pub rigid_body: RigidBodyHandle,
    pub collider: Option<ColliderHandle>,

    /// Units = kilograms
    pub mass: Real,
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
        rapier: &mut RapierInfo,
        kind: EntityKind,
        position: Point2<Real>,
        mass: Real,
    ) -> Self {
        Self {
            tiles: MultiTileGrid::default(),
            kind,

            rigid_body: rapier.rigid_bodies.insert(
                match kind {
                    EntityKind::Fixed => RigidBodyBuilder::fixed(),
                    EntityKind::Dynamic => RigidBodyBuilder::dynamic(),
                }
                .translation(position.into())
                .additional_mass(mass)
                .lock_rotations(),
            ),
            collider: None,

            mass,
        }
    }

    pub fn step_before(&mut self) {}

    pub fn step_after(&mut self) {}

    pub fn update_colliders(&mut self, rapier: &mut RapierInfo, tiles: &TileKindSet) {
        let mut shapes = Vec::new();

        for IndexedTile { shape, origin, .. } in self.tiles.iter() {
            let Some(tile_kind) = tiles.inner.get(shape.kind) else {
                continue;
            };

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
    }

    pub fn world_bounding_box(&self, rapier: &RapierInfo) -> BoundingBox {
        self.local_bounding_box_to_world(rapier, self.local_bounding_box())
    }

    pub fn local_bounding_box(&self) -> BoundingBox {
        self.tile_rect_to_local(self.tiles.bounds())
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

    pub fn draw(&self, rapier: &RapierInfo, tiles: &TileKindSet) {
        for IndexedTile {
            tile: _,
            shape:
                EntityTileShape {
                    kind,
                    shape,
                    direction,
                    ..
                },
            origin,
        } in &self.tiles
        {
            let world_origin = Point2::from(rapier.rigid_bodies[self.rigid_body].translation())
                + origin.coords.map(|x| x as Real) * TILE_SIZE_PIXELS;

            let Some(kind) = tiles.inner.get(*kind) else {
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

            let collider = &kind.colliders;

            let size = shape.bounds().size.map(|x| x as Real * TILE_SIZE_PIXELS);

            for (i, &(offset, cuboid)) in collider.iter().enumerate() {
                let half_extents = direction.rotate_bounds(Vector2::from(cuboid.half_extents));

                let min_corner = world_origin
                    + direction.rotate_point_into_bounds(size, offset).coords
                    - half_extents;
                let size = half_extents * 2.0;
                let t = (i % 4) as f32 / 4.0;
                let color = match self.kind {
                    EntityKind::Dynamic => Color::new(1.0 - t, 0.0, 1.0, 1.0),
                    EntityKind::Fixed => Color::new(0.0, 1.0 - t, 1.0, 1.0),
                };
                macroquad::shapes::draw_rectangle_lines(
                    min_corner.x as f32,
                    min_corner.y as f32,
                    size.x as f32,
                    size.y as f32,
                    2.0,
                    color,
                );
            }
        }
    }
}

pub const _ENTRY_SIZE: usize = std::mem::size_of::<_EntryReference>();

enum _EntryReference {
    Empty,
    Origin((EntityTileData, EntityTileShape)),
    Offset(Vector2<i8>),
}

#[derive(Clone, Copy, Debug)]
pub struct EntityTileData {
    // Units are degrees kelvin
    pub temperature: u16,
    pub material: TileMaterial,
    pub animation_frame: u8,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct EntityTileShape {
    pub kind: TileKindKey,
    pub shape: TileShapeKind,
    pub direction: TileDirection,
}

/// Because the properties of these are not physically accurate, their names should not be visible
/// to the player.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TileMaterial {
    /// The most abundant material, parts made with it cannot be placed on kinetic components.
    Copper,
    /// The third most abundant material, parts made with it can be placed on kinetic components
    /// but have a worse cold tolerance.
    Brass,
    /// Used in place of bronze in some cases to indicate that a part can transfer flux in some
    /// cases but not all.
    ElectrumTransition,
    /// The least abundant material, parts made with it can be placed on kinetic components and
    /// transfer flux to any other parts they touch.
    Electrum,
    /// THe second most abundant material, parts made with it cannot be placed on kinetic
    /// components and are much heavier but also retain heat far better.
    Steel,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TileDirection {
    Default = 0,
    CounterClockwise,
    Flipped,
    Clockwise,
}

impl TileDirection {
    pub fn rotate_point_about_origin(self, point: Point2<Real>) -> Point2<Real> {
        match self {
            TileDirection::Default => point,
            TileDirection::CounterClockwise => point![-point.y, point.x],
            TileDirection::Flipped => -point,
            TileDirection::Clockwise => point![point.y, -point.x],
        }
    }

    /// Rotates a point within a rectangle with origin at 0, 0 extending in the positive
    /// directions. The given size is the size of the area before the rotation.
    pub fn rotate_point_within_bounds(
        self,
        bounds: Vector2<Real>,
        point: Point2<Real>,
    ) -> Point2<Real> {
        match self {
            TileDirection::Default => point,
            TileDirection::CounterClockwise => point![-point.y + bounds.y, point.x],
            TileDirection::Flipped => -point + bounds,
            TileDirection::Clockwise => point![point.y, -point.x + bounds.x],
        }
    }

    /// Like `TileDirection::rotate_point_within_bounds` but takes the already rotated size.
    pub fn rotate_point_into_bounds(
        self,
        bounds: Vector2<Real>,
        point: Point2<Real>,
    ) -> Point2<Real> {
        match self {
            TileDirection::Default => point,
            TileDirection::CounterClockwise => point![-point.y + bounds.x, point.x],
            TileDirection::Flipped => -point + bounds,
            TileDirection::Clockwise => point![point.y, -point.x + bounds.y],
        }
    }

    pub fn rotate_bounds(self, size: Vector2<Real>) -> Vector2<Real> {
        match self {
            TileDirection::Default | TileDirection::Flipped => size,
            TileDirection::CounterClockwise | TileDirection::Clockwise => vector![size.y, size.x],
        }
    }

    pub fn into_rotation(self) -> UnitComplex<Real> {
        match self {
            TileDirection::Default => UnitComplex::from_cos_sin_unchecked(1.0, 0.0),
            TileDirection::CounterClockwise => UnitComplex::from_cos_sin_unchecked(0.0, 1.0),
            TileDirection::Flipped => UnitComplex::from_cos_sin_unchecked(-1.0, 0.0),
            TileDirection::Clockwise => UnitComplex::from_cos_sin_unchecked(0.0, -1.0),
        }
    }

    pub fn transform_of_rotation_within_bounds(self, size: Vector2<Real>) -> Isometry2<Real> {
        let rotation = self.into_rotation();
        let translation = match self {
            TileDirection::Default => vector![0.0, 0.0],
            TileDirection::CounterClockwise => vector![size.y, 0.0],
            TileDirection::Flipped => size,
            TileDirection::Clockwise => vector![0.0, size.x],
        };

        Isometry2::from_parts(translation.into(), rotation)
    }

    /// Like `TileDirection::transform_of_rotation_within_bounds` but takes the already rotated size.
    pub fn transform_of_rotation_into_bounds(self, size: Vector2<Real>) -> Isometry2<Real> {
        let rotation = self.into_rotation();
        let translation = match self {
            TileDirection::Default => vector![0.0, 0.0],
            TileDirection::CounterClockwise => vector![size.x, 0.0],
            TileDirection::Flipped => size,
            TileDirection::Clockwise => vector![0.0, size.y],
        };

        Isometry2::from_parts(translation.into(), rotation)
    }
}

// The constructor for rectangles uses std::mem::transmute,
// so dead code analysis will miss most of them.
#[allow(unused)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub enum TileShapeKind {
    Rect1x1 = 0,
    Rect2x1,
    Rect3x1,
    Rect4x1,
    Rect1x2,
    Rect2x2,
    Rect3x2,
    Rect4x2,
    Rect1x3,
    Rect2x3,
    Rect3x3,
    Rect4x3,
    Rect1x4,
    Rect2x4,
    Rect3x4,
    Rect4x4,
}

impl TileShapeKind {
    pub fn is_unit(self) -> bool {
        self == Self::Rect1x1
    }

    pub fn is_rect(self) -> bool {
        (self as usize) < 16
    }

    pub fn size(self) -> Vector2<usize> {
        if self.is_rect() {
            const WIDTH_MASK: u8 = 0b0011;
            const HEIGHT_MASK: u8 = 0b1100;

            const HEIGHT_OFFSET: usize = 2;

            vector![
                (self as u8 & WIDTH_MASK) as usize + 1,
                ((self as u8 & HEIGHT_MASK) >> HEIGHT_OFFSET) as usize + 1,
            ]
        } else {
            todo!()
        }
    }

    pub fn pixel_size(self) -> Vector2<Real> {
        self.size().map(|x| x as Real) * TILE_SIZE_PIXELS
    }

    pub fn offset(self) -> Vector2<isize> {
        if self.is_rect() {
            vector![0, 0]
        } else {
            todo!()
        }
    }

    pub fn pixel_offset(self) -> Vector2<Real> {
        self.offset().map(|x| x as Real) * TILE_SIZE_PIXELS
    }

    pub fn pixel_bounds(self) -> BoundingBox {
        BoundingBox::new(Point2::from(self.pixel_offset()), self.pixel_size())
    }

    pub fn bounds(self) -> TileRect {
        TileRect {
            origin: -Point2::from(self.offset()),
            size: self.size(),
        }
    }

    pub fn area(self) -> usize {
        if self.is_rect() {
            self.size().product()
        } else {
            todo!()
        }
    }

    pub fn rotate_by(mut self, rotation: TileDirection) -> Self {
        for _ in 0..rotation as u8 {
            self = self.rotate_counter_clockwise();
        }

        self
    }

    pub fn rotate_counter_clockwise(self) -> Self {
        if self.is_rect() {
            let size = self.size();
            Self::rect_from_size(vector![size.y, size.x])
                .expect("Existing bounds should be valid when flipped")
        } else {
            todo!()
        }
    }

    pub fn rect_from_size(size: Vector2<usize>) -> Option<Self> {
        const HEIGHT_OFFSET: usize = 2;

        if size.x == 0 || size.x > 4 || size.y == 0 || size.y > 4 {
            return None;
        }

        let width = size.x as u8 - 1;
        let height = size.y as u8 - 1;

        // SAFETY: All values within 0..=0xf are valid, which are exactly the values width and
        // height will cover when compressed
        Some(unsafe { std::mem::transmute::<u8, TileShapeKind>(width | (height << HEIGHT_OFFSET)) })
    }
}

#[derive(Clone, Debug)]
pub struct TileShapeOffsets {
    shape: TileShapeKind,
    index: u8,
}

impl Iterator for TileShapeOffsets {
    type Item = TileIndexOffset;

    fn next(&mut self) -> Option<Self::Item> {
        if self.index as usize + 1 < self.shape.area() {
            let offset = if self.shape.is_rect() {
                self.shape
                    .bounds()
                    .linear_index_to_tile_index(self.index as usize + 1)
                    .expect("Linear index should be within the bounds of the shape")
                    .coords
            } else {
                todo!()
            };

            self.index += 1;

            Some(offset)
        } else {
            None
        }
    }
}

impl TileShape for TileShapeKind {
    fn offsets(&self) -> impl Iterator<Item = TileIndexOffset> {
        TileShapeOffsets {
            shape: *self,
            index: 0,
        }
    }

    fn bounds_hint(&self) -> Option<TileRect> {
        Some(self.bounds())
    }
}

impl TileShape for EntityTileShape {
    fn offsets(&self) -> impl Iterator<Item = TileIndexOffset> {
        self.shape.offsets()
    }

    fn bounds_hint(&self) -> Option<TileRect> {
        self.shape.bounds_hint()
    }
}

#[derive(Clone, Debug)]
pub struct TileKindSet {
    pub inner: SmallSlotMap<TileKindKey, TileKind, InvalidateEmptySlots>,
}

impl Default for TileKindSet {
    fn default() -> Self {
        Self {
            inner: SmallSlotMap::default(),
        }
    }
}

impl TileKindSet {
    pub fn get_tile_shape(
        &self,
        key: TileKindKey,
        direction: TileDirection,
    ) -> Option<EntityTileShape> {
        let kind = self.inner.get(key)?;

        Some(kind.tile_shape(key, direction))
    }
}

#[derive(Clone, Debug)]
pub struct TileKind {
    pub shape: TileShapeKind,
    /// Ordered default, ccw, flipped, cw
    pub colliders: Vec<(Point2<Real>, Cuboid)>,
}

new_small_key_type! {
    pub struct TileKindKey(u16);
}

impl TileKind {
    pub fn new(shape: TileShapeKind, colliders: Vec<(Point2<Real>, Cuboid)>) -> Self {
        Self { shape, colliders }
    }

    pub fn tile_shape(&self, key: TileKindKey, direction: TileDirection) -> EntityTileShape {
        EntityTileShape {
            kind: key,
            shape: self.shape.rotate_by(direction),
            direction,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ConstraintSet {
    pub keep_greater: Vec<Constraint>,
    pub keep_less: Vec<Constraint>,
}

impl Default for ConstraintSet {
    fn default() -> Self {
        Self::new()
    }
}

impl ConstraintSet {
    pub const fn new() -> Self {
        Self {
            keep_greater: Vec::new(),
            keep_less: Vec::new(),
        }
    }

    pub const fn is_empty(&self) -> bool {
        self.keep_greater.is_empty() && self.keep_less.is_empty()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Constraint {
    pub target: EntityKey,
    pub offset: Real,
}

impl Constraint {
    pub fn inverse(&self, key_to_source: EntityKey) -> Self {
        Self {
            target: key_to_source,
            offset: -self.offset,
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

    pub fn size(&self) -> Vector2<Real> {
        self.max - self.min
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

    pub fn rotate_counter_clockwise_within(&self, bounds: BoundingBox) -> Self {
        self.map_corners(|corner| bounds.rotate_point_counter_clockwise(corner))
    }
}
