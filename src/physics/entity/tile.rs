pub mod deserialize;
pub mod palette;

use std::{
    cell::Cell,
    ops::{Index, IndexMut},
};

use macroquad::{
    color::Color,
    math::Rect,
    texture::{DrawTextureParams, Texture2D},
};
use miscellaneous_grids::{
    TileIndex, TileIndexOffset,
    multi_tile_grid::TileShape,
    tile_grid::{Empty, TileGrid},
    tile_rect::TileRect,
};
use nalgebra::{Isometry2, Point2, Scalar, UnitComplex, Vector2, point, vector};
use rapier2d_f64::prelude::Cuboid;
use serde::Deserialize;
use slotmap::SlotMap;
use small_slot_map::{ReuseEmptySlots, SmallSlotMap, new_small_key_type};

use crate::{
    physics::{
        Real, TILE_SIZE_PIXELS,
        bounding_box::BoundingBox,
        entity::{
            EntityConnection, EntityConnectionKey, EntityKey, EntityTiles, Flow, FlowKey,
            FluidKind, TEMPERATURE_UNITS_PER_KELVIN,
            tile::palette::{GroupKey, PalettePlacement, TilePalette},
        },
    },
    tooltip::TooltipLine,
};

#[derive(Clone, Debug, Deserialize)]
#[serde(try_from = "deserialize::TileKindDeserialize")]
pub struct TileKind {
    pub name: String,
    pub display: String,
    pub tooltip: Vec<TooltipLine>,

    pub palette_placement: Option<PalettePlacement>,

    pub layer: u8,

    pub rotate_textures: bool,
    pub textures: TileDirectionSet<Option<Point2<Real>>>,
    pub fluid_textures_start: u8,

    pub materials: TileMaterialSet<Option<u8>>,
    pub mass: Real,

    pub fluid_capacity: [u32; 2],
    pub functions: Vec<TileFunctionKind>,

    pub shape: TileShapeKind,
    pub elements: Vec<TileElement>,
    pub colliders: Vec<(Point2<Real>, Cuboid)>,

    pub connections: TileDirectionSet<TileConnectionSet>,

    pub constructor: SlotMap<EntityKey, EntityTiles>,
}

new_small_key_type! {
    pub struct TileKindKey(u16);
}

impl TileKind {
    pub const DEFAULT_LAYER: u8 = 1;

    pub fn get_tile_shape(&self, key: TileKindKey, direction: TileDirection) -> EntityTileShape {
        EntityTileShape {
            tile_kind: key,
            shape_kind: self.shape.rotate_by(direction),
            direction,
        }
    }

    pub fn contains_function(&self, function: TileFunctionKind) -> bool {
        self.functions.iter().any(|kind| kind.matches(&function))
    }

    pub fn is_piston_rod(&self) -> bool {
        self.functions.iter().any(|kind| {
            matches!(
                kind,
                TileFunctionKind::PistonRodEnd
                    | TileFunctionKind::PistonRodMiddle
                    | TileFunctionKind::PistonRodAttachment
            )
        })
    }

    pub fn draw(
        &self,
        tile_atlas: &Texture2D,
        position: Point2<Real>,
        EntityTileData {
            material, fluids, ..
        }: EntityTileData,
        EntityTileShape {
            shape_kind: shape,
            direction: tile_direction,
            ..
        }: EntityTileShape,
        color: Color,
        debug: bool,
        draw_fluids: Option<&SmallSlotMap<FlowKey, Flow, ReuseEmptySlots>>,
        index: TileIndex,
    ) {
        let collider = &self.colliders;

        let size = shape.pixel_size();

        let texture_size = if self.rotate_textures {
            tile_direction.inverse().rotate_bounds(size)
        } else {
            size
        };

        let texture_origin = self.textures[tile_direction]
            .unwrap_or_else(|| self.textures[TileDirection::Default].unwrap());

        let corner = position
            + if self.rotate_textures {
                tile_direction.rotate_point_into_bounds(size, point![0.0, 0.0])
            } else {
                point![0.0, 0.0]
            }
            .coords;

        let draw_texture = |offset: u8, texture_color: Color, uv_offset: TileIndex| {
            let mut texture_origin = texture_origin;
            texture_origin.y += texture_size.y * offset as Real;

            let bounds = Rect {
                x: texture_origin.x as f32 + uv_offset.x as f32 * tile_atlas.width(),
                y: texture_origin.y as f32 + uv_offset.y as f32 * tile_atlas.height(),
                w: texture_size.x as f32,
                h: texture_size.y as f32,
            };

            macroquad::texture::draw_texture_ex(
                tile_atlas,
                corner.x as f32,
                corner.y as f32,
                super::mul_colors(color, texture_color),
                DrawTextureParams {
                    source: Some(bounds),
                    rotation: self
                        .rotate_textures
                        .then(|| tile_direction.angle() as f32)
                        .unwrap_or_default(),
                    pivot: Some(corner.map(|x| x as f32).into()),
                    flip_y: true,
                    ..Default::default()
                },
            );
        };

        if let Some(flows) = draw_fluids {
            for i in 0..2 {
                let capacity = self.fluid_capacity[i];

                if capacity == 0 {
                    continue;
                }

                let Some(flow_key) = fluids[i] else {
                    continue;
                };
                let flow = &flows[flow_key];

                if flow.fluid_amount <= 100 {
                    continue;
                }

                draw_texture(
                    self.fluid_textures_start + i as u8,
                    Color {
                        a: flow.fluid_amount as f32 / flow.fluid_capacity as f32,
                        ..flow.fluid_kind.unwrap_or(FluidKind::Steam).color()
                    },
                    index,
                );
            }
        } else {
            draw_texture(
                self.materials[material].unwrap_or_default(),
                Color::new(1.0, 1.0, 1.0, 1.0),
                point![0, 0],
            );
        }

        if !debug {
            return;
        }

        for (i, &(offset, cuboid)) in collider.iter().enumerate().rev() {
            let half_extents = tile_direction.rotate_bounds(Vector2::from(cuboid.half_extents));

            let min_corner = position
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

        let connections = &self.connections[tile_direction];

        for (index, &connection) in &connections.inner {
            let position =
                position + index.map(|x| x as Real * TILE_SIZE_PIXELS).coords + vector![4.0, 4.0];

            for (direction, connection) in connection.into_iter() {
                let Some(connection) = connection else {
                    continue;
                };

                let start = position + direction.offset::<Real>() * 4.0;
                let end = start + direction.offset::<Real>();

                macroquad::shapes::draw_line(
                    start.x as f32,
                    start.y as f32,
                    end.x as f32,
                    end.y as f32,
                    4.0,
                    match connection {
                        TileConnection::Generic => Color::new(0.0, 1.0, 0.0, 1.0),
                        TileConnection::Forced => Color::new(0.5, 1.0, 0.5, 1.0),
                        TileConnection::Fluid => Color::new(0.0, 0.0, 1.0, 1.0),
                        TileConnection::AlternateFluid => Color::new(0.75, 0.75, 1.0, 1.0),
                        TileConnection::FanOutput => Color::new(1.0, 1.0, 1.0, 1.0),
                        TileConnection::JetOutput => Color::new(1.0, 0.75, 0.75, 1.0),
                        TileConnection::RocketOutput => Color::new(1.0, 0.0, 0.0, 1.0),
                    },
                );
            }
        }
    }

    pub fn initialize_constructor(&mut self, tiles: &TilePalette, key: TileKindKey) {
        self.constructor = SlotMap::default();

        let mut base_entity = EntityTiles::default();

        let base_origin = (-self.shape.offset()).into();

        base_entity
            .inner
            .insert_tile(
                base_origin,
                EntityTileData::new(self.default_material()),
                self.get_tile_shape(key, TileDirection::Default),
            )
            .expect("entity should be empty");

        if let Some(TileFunctionKind::PistonFerring {
            attachment,
            middle,
            end,
        }) = self
            .functions
            .iter()
            .find(|&function| matches!(function, TileFunctionKind::PistonFerring { .. }))
        {
            assert_eq!(
                self.shape,
                TileShapeKind::Rect1x1,
                "piston components must be 1x1 tiles"
            );

            let mut rod_entity = EntityTiles::default();

            for (key, position) in [
                (tiles.get_key(attachment), point![0, 0]),
                (tiles.get_key(middle), point![-1, 0]),
                (tiles.get_key(end), point![-2, 0]),
            ] {
                let tile_kind = &tiles.kinds[key];

                assert_eq!(
                    tile_kind.shape,
                    TileShapeKind::Rect1x1,
                    "piston components must be 1x1 tiles"
                );

                let material = if tile_kind.materials[TileMaterial::Brass].is_some() {
                    TileMaterial::Brass
                } else {
                    tile_kind.default_material()
                };

                rod_entity
                    .inner
                    .insert_tile(
                        position,
                        EntityTileData::new(material),
                        tile_kind.get_tile_shape(key, TileDirection::Default),
                    )
                    .expect("tiles should not overlap");
            }

            let ferring = self.constructor.insert(base_entity);
            let rod = self.constructor.insert(rod_entity);

            let [ferring_entity, rod_entity] = self
                .constructor
                .get_disjoint_mut([ferring, rod])
                .expect("keys that were just inserted should still be valid");

            let target_index = point![0, 0];

            let connection = ferring_entity.connections.insert(EntityConnection {
                target_entity: rod,
                target_index,
                joint: None,
            });
            ferring_entity
                .inner
                .get_tile_mut(target_index)
                .expect("a tile should be present at 0, 0")
                .tile
                .connection = Some(connection);

            let connection = rod_entity.connections.insert(EntityConnection {
                target_entity: ferring,
                target_index,
                joint: None,
            });
            rod_entity
                .inner
                .get_tile_mut(target_index)
                .expect("a tile should be present at 0, 0")
                .tile
                .connection = Some(connection);
        } else {
            self.constructor.insert(base_entity);
        }
    }

    pub fn default_material(&self) -> TileMaterial {
        unsafe {
            let material = self
                .materials
                .0
                .iter()
                .position(Option::is_some)
                .unwrap_or_default() as u8;
            std::mem::transmute::<u8, TileMaterial>(material)
        }
    }
}

#[derive(Clone, Default, Debug)]
pub struct TileConnectionSet {
    pub inner: TileGrid<TileDirectionSet<Option<TileConnection>>>,
}

impl TileConnectionSet {
    pub fn rotate_counter_clockwise(&self) -> Self {
        let mut rotated = TileConnectionSet::default();

        let bounds = self.inner.bounds();
        let rotated_bounds = TileRect {
            origin: point![-bounds.max_y(), bounds.min_x()],
            size: vector![bounds.size.y, bounds.size.x],
        };

        rotated.inner.expand_to_fit_bounds(rotated_bounds);

        for (index, connections) in &self.inner {
            let rotated_connections = connections.rotate_by(TileDirection::CounterClockwise);
            let rotated_index = point![-index.y, index.x];

            rotated.inner[rotated_index] = rotated_connections;
        }

        rotated
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
pub enum TileConnection {
    Generic,
    Forced,
    Fluid,
    AlternateFluid,
    FanOutput,
    JetOutput,
    RocketOutput,
}

impl TileConnection {
    pub fn connects_tiles(self) -> bool {
        match self {
            TileConnection::Generic
            | TileConnection::Forced
            | TileConnection::Fluid
            | TileConnection::AlternateFluid => true,
            TileConnection::FanOutput
            | TileConnection::JetOutput
            | TileConnection::RocketOutput => false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TileElement {
    pub position: Point2<Real>,
    pub kind: TileElementKind,
    pub data_start: u8,
}

#[derive(Clone, Copy, Debug, Deserialize)]
pub enum TileElementKind {
    FanBlade {
        radius: u8,
        turn_speed: u8,
        direction: TileDirection,
        drag: u8,
    },
    Pins {
        protrusion: u8,
    },
    Plunger,
}

#[derive(Clone, Debug, Deserialize)]
pub enum TileFunctionKind {
    Core,
    Booster {
        /// Units = N
        force: Real,
        direction: TileDirection,
        fuel: FluidKind,
        burn_speed: u32,
        heat_speed: u16,
    },
    PistonFerring {
        attachment: TileKeyWithName,
        middle: TileKeyWithName,
        end: TileKeyWithName,
    },
    PistonRodAttachment,
    PistonRodMiddle,
    PistonRodEnd,
    Heater {
        fuel: FluidKind,
        burn_speed: u32,
        heat_speed: u16,
    },
    Boiler {
        min_temp: u16,
        heat_consumption: u16,
        input: FluidKind,
        input_speed: u32,
        product: FluidKind,
        product_speed: u32,
    },
    InfiniteFluidSource {
        fluid: FluidKind,
    },
    PipeConnector,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(from = "String")]
pub struct TileKeyWithName {
    pub key: Cell<Option<TileKindKey>>,
    pub name: String,
}

impl From<String> for TileKeyWithName {
    fn from(name: String) -> Self {
        TileKeyWithName {
            key: Cell::new(None),
            name,
        }
    }
}

impl TileFunctionKind {
    pub fn matches(&self, rhs: &Self) -> bool {
        std::mem::discriminant(self) == std::mem::discriminant(rhs)
    }
}

impl TileElementKind {
    pub const FAN_MOTION_SUBSTEPS: u32 = 16;

    pub fn num_animation_bits(&self) -> u8 {
        match self {
            TileElementKind::FanBlade { .. } => {
                bits_to_represent(self.num_animation_states() as u64)
            }
            TileElementKind::Pins { .. } => 0,
            TileElementKind::Plunger => 1,
        }
    }

    pub fn num_animation_states(&self) -> u32 {
        match self {
            TileElementKind::FanBlade { radius, .. } => {
                *radius as u32 * Self::FAN_MOTION_SUBSTEPS * 2
            }
            TileElementKind::Pins { .. } => 1,
            TileElementKind::Plunger => 2,
        }
    }

    pub fn color(&self) -> Color {
        match self {
            TileElementKind::FanBlade { .. } => Color::from_hex(0x2c333c),
            TileElementKind::Pins { .. } => Color::from_hex(0xffc85c),
            TileElementKind::Plunger => Color::new(1.0, 1.0, 1.0, 1.0),
        }
    }
}

fn bits_to_represent(value: u64) -> u8 {
    u8::try_from(value.saturating_sub(1).checked_ilog2().unwrap_or_default())
        .expect("Log base 2 of any 64 bit value should be less than or equal to 64")
        + 1
}

enum _EntryReference {
    Empty,
    Origin((EntityTileData, EntityTileShape)),
    Offset(Vector2<i8>),
}

#[derive(Clone, Copy, Debug)]
pub struct EntityTileData {
    pub material: TileMaterial,
    /// Units are degrees kelvin * 128
    pub temperature: u16,
    pub animation_state: u32,
    pub collider_start: u16,

    pub fluids: [Option<FlowKey>; 2],
    pub connection: Option<EntityConnectionKey>,
}

impl EntityTileData {
    pub fn new(material: TileMaterial) -> Self {
        EntityTileData {
            material,
            temperature: 300 * TEMPERATURE_UNITS_PER_KELVIN,
            animation_state: 0,
            collider_start: 0,

            fluids: Default::default(),
            connection: None,
        }
    }

    pub fn clear_flows(&mut self) {
        self.fluids = [None; 2];
    }

    pub fn get_animation_state(&self, start: u8, bits: u8) -> u32 {
        let mask = u32::MAX >> (u32::BITS as u8 - bits);
        (self.animation_state >> start) & mask
    }

    pub fn set_animation_state(&mut self, start: u8, bits: u8, state: u32) {
        let mask = u32::MAX >> (u32::BITS as u8 - bits);

        self.animation_state &= !(mask << start);
        self.animation_state |= state << start;
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct EntityTileShape {
    pub tile_kind: TileKindKey,
    pub shape_kind: TileShapeKind,
    pub direction: TileDirection,
}

impl EntityTileShape {
    pub fn rotate_counter_clockwise(self) -> Self {
        Self {
            tile_kind: self.tile_kind,
            shape_kind: self.shape_kind.rotate_counter_clockwise(),
            direction: self.direction.rotate_counter_clockwise(),
        }
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct TileMaterialSet<T>(pub [T; 6]);

impl<T> Index<TileMaterial> for TileMaterialSet<T> {
    type Output = T;

    fn index(&self, index: TileMaterial) -> &Self::Output {
        &self.0[index as usize]
    }
}

impl<T> IndexMut<TileMaterial> for TileMaterialSet<T> {
    fn index_mut(&mut self, index: TileMaterial) -> &mut Self::Output {
        &mut self.0[index as usize]
    }
}

/// Because the properties of these are not physically accurate, their names should not be visible
/// to the player.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
pub enum TileMaterial {
    /// The most abundant material, parts made with it cannot be placed on kinetic components.
    Copper,
    /// The third most abundant material, parts made with it can be placed on kinetic components
    /// but have a worse cold tolerance.
    Brass,
    /// The least abundant material, parts made with it can be placed on kinetic components and
    /// transfer flux to any other parts they touch.
    Electrum,
    /// The second most abundant material, parts made with it cannot be placed on kinetic
    /// components and are much heavier but also retain heat far better. (other materials have a
    /// strong dropoff in stored heat as they get warmer)
    ///
    /// Steel components can also reach higher temperatures before they stop working.
    Steel,
    /// Used in place of brass in some cases to indicate that a part can transfer flux in some
    /// cases but not by physics contact.
    ElectrumCopperTransition,
    /// Used in place of brass in some cases to indicate that a part can transfer flux in some
    /// cases but not by physics contact.
    ElectrumBrassTransition,
}

impl TileMaterial {
    pub fn transfers_flux(self) -> bool {
        matches!(
            self,
            TileMaterial::Electrum | TileMaterial::ElectrumBrassTransition,
        )
    }

    pub fn can_be_moved(self) -> bool {
        matches!(
            self,
            TileMaterial::Electrum | TileMaterial::ElectrumBrassTransition | TileMaterial::Brass,
        )
    }

    pub fn mass_multiplier(self) -> Real {
        match self {
            TileMaterial::Copper | TileMaterial::ElectrumCopperTransition => 1.0,
            TileMaterial::Brass | TileMaterial::ElectrumBrassTransition => 1.0,
            TileMaterial::Electrum => 1.0,
            TileMaterial::Steel => 2.0,
        }
    }

    pub fn matches(self, rhs: TileMaterial) -> bool {
        match self {
            TileMaterial::Copper | TileMaterial::ElectrumCopperTransition => matches!(
                rhs,
                TileMaterial::Copper | TileMaterial::ElectrumCopperTransition,
            ),
            TileMaterial::Brass | TileMaterial::ElectrumBrassTransition => matches!(
                rhs,
                TileMaterial::Brass | TileMaterial::ElectrumBrassTransition,
            ),
            TileMaterial::Electrum => matches!(rhs, TileMaterial::Electrum),
            TileMaterial::Steel => matches!(rhs, TileMaterial::Steel),
        }
    }

    pub fn convert_to(self, target: TileMaterial) -> Self {
        match target {
            TileMaterial::Copper | TileMaterial::ElectrumCopperTransition => match self {
                TileMaterial::Copper
                | TileMaterial::Brass
                | TileMaterial::Electrum
                | TileMaterial::Steel => TileMaterial::Copper,
                TileMaterial::ElectrumCopperTransition | TileMaterial::ElectrumBrassTransition => {
                    TileMaterial::ElectrumCopperTransition
                }
            },
            TileMaterial::Brass | TileMaterial::ElectrumBrassTransition => match self {
                TileMaterial::Copper
                | TileMaterial::Brass
                | TileMaterial::Electrum
                | TileMaterial::Steel => TileMaterial::Brass,
                TileMaterial::ElectrumCopperTransition | TileMaterial::ElectrumBrassTransition => {
                    TileMaterial::ElectrumBrassTransition
                }
            },
            TileMaterial::Electrum => TileMaterial::Electrum,
            TileMaterial::Steel => TileMaterial::Steel,
        }
    }

    pub fn without_transition(self) -> Self {
        match self {
            TileMaterial::ElectrumCopperTransition => TileMaterial::Copper,
            TileMaterial::ElectrumBrassTransition => TileMaterial::Brass,
            other => other,
        }
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct TileDirectionSet<T>(pub [T; 4]);

impl<T: 'static> Empty for TileDirectionSet<Option<T>> {
    fn empty() -> &'static Self {
        &Self([None, None, None, None])
    }

    fn is_empty(&self) -> bool {
        self.0.iter().all(Option::is_none)
    }
}

impl<T: Clone> TileDirectionSet<T> {
    pub fn rotate_by(&self, direction: TileDirection) -> Self {
        let mut rotated = self.clone();
        rotated.0.rotate_right(direction as usize);
        rotated
    }
}

impl<T> TileDirectionSet<T> {
    /// TODO: Make a propper iterator implementation
    pub fn into_iter(self) -> impl Iterator<Item = (TileDirection, T)> {
        self.0
            .into_iter()
            .enumerate()
            .map(|(i, value)| (TileDirection::from_usize(i), value))
    }

    /// TODO: Make a propper iterator implementation
    pub fn iter(&self) -> impl Iterator<Item = (TileDirection, &T)> {
        self.0
            .iter()
            .enumerate()
            .map(|(i, value)| (TileDirection::from_usize(i), value))
    }

    /// TODO: Make a propper iterator implementation
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (TileDirection, &mut T)> {
        self.0
            .iter_mut()
            .enumerate()
            .map(|(i, value)| (TileDirection::from_usize(i), value))
    }
}

impl<T> Index<TileDirection> for TileDirectionSet<T> {
    type Output = T;

    fn index(&self, index: TileDirection) -> &Self::Output {
        &self.0[index as usize]
    }
}

impl<T> IndexMut<TileDirection> for TileDirectionSet<T> {
    fn index_mut(&mut self, index: TileDirection) -> &mut Self::Output {
        &mut self.0[index as usize]
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
pub enum TileDirection {
    Default = 0,
    CounterClockwise,
    Flipped,
    Clockwise,
}

impl TileDirection {
    pub fn rotate_by(self, rhs: TileDirection) -> Self {
        match rhs {
            TileDirection::Default => self,
            TileDirection::CounterClockwise => self.rotate_counter_clockwise(),
            TileDirection::Flipped => self.flip(),
            TileDirection::Clockwise => self.rotate_clockwise(),
        }
    }

    pub fn rotate_counter_clockwise(self) -> Self {
        match self {
            TileDirection::Default => TileDirection::CounterClockwise,
            TileDirection::CounterClockwise => TileDirection::Flipped,
            TileDirection::Flipped => TileDirection::Clockwise,
            TileDirection::Clockwise => TileDirection::Default,
        }
    }

    pub fn flip(self) -> Self {
        match self {
            TileDirection::Default => TileDirection::Flipped,
            TileDirection::CounterClockwise => TileDirection::Clockwise,
            TileDirection::Flipped => TileDirection::Default,
            TileDirection::Clockwise => TileDirection::CounterClockwise,
        }
    }

    pub fn inverse(self) -> Self {
        match self {
            TileDirection::Default => TileDirection::Default,
            TileDirection::CounterClockwise => TileDirection::Clockwise,
            TileDirection::Flipped => TileDirection::Flipped,
            TileDirection::Clockwise => TileDirection::CounterClockwise,
        }
    }

    pub fn rotate_clockwise(self) -> Self {
        match self {
            TileDirection::Default => TileDirection::Clockwise,
            TileDirection::CounterClockwise => TileDirection::Default,
            TileDirection::Flipped => TileDirection::CounterClockwise,
            TileDirection::Clockwise => TileDirection::Flipped,
        }
    }

    pub fn rotate_point_about_origin(self, point: Point2<Real>) -> Point2<Real> {
        match self {
            TileDirection::Default => point,
            TileDirection::CounterClockwise => point![-point.y, point.x],
            TileDirection::Flipped => -point,
            TileDirection::Clockwise => point![point.y, -point.x],
        }
    }

    pub fn offset<T: From<i8> + Scalar>(self) -> Vector2<T> {
        match self {
            TileDirection::Default => vector![1, 0],
            TileDirection::CounterClockwise => vector![0, 1],
            TileDirection::Flipped => vector![-1, 0],
            TileDirection::Clockwise => vector![0, -1],
        }
        .map(|x| x.into())
    }

    pub fn angle(self) -> Real {
        use std::f64::consts::PI;

        match self {
            TileDirection::Default => 0.0,
            TileDirection::CounterClockwise => 0.5 * PI,
            TileDirection::Flipped => PI,
            TileDirection::Clockwise => 1.5 * PI,
        }
    }

    pub fn from_usize(value: usize) -> Self {
        unsafe { std::mem::transmute::<u8, TileDirection>(value as u8 % 4) }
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
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug, Deserialize)]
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
            origin: Point2::from(self.offset()),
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
        self.shape_kind.offsets()
    }

    fn bounds_hint(&self) -> Option<TileRect> {
        self.shape_kind.bounds_hint()
    }
}
