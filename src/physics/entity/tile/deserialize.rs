use std::fmt::Display;

use macroquad::color::Color;
use miscellaneous_grids::{TileIndex, tile_grid::Empty, tile_rect::TileRect};
use nalgebra::{Point2, Vector2, point, vector};
use rapier2d_f64::prelude::Cuboid;
use serde::Deserialize;
use slotmap::{Key, SlotMap};

use crate::{
    physics::{
        COLLIDER_PADDING, Real,
        entity::tile::{
            GroupKey, TileConnection, TileConnectionSet, TileDirectionSet, TileElement,
            TileElementKind, TileFunctionKind, TileKind, TileMaterial, TileMaterialSet,
            TileShapeKind, palette::PalettePlacement,
        },
    },
    tooltip::TooltipLine,
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TileGroupsDeserialize {
    pub texture: TileGroupsTextureDeserialize,

    #[serde(rename = "group")]
    pub groups: Option<Vec<GroupDeserialize>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TileGroupsTextureDeserialize {
    pub background: TileGroupsBackgroundDeserialize,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TileGroupsBackgroundDeserialize {
    pub origin: [usize; 2],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroupDeserialize {
    pub name: String,
    #[serde(default)]
    pub sort: i32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TileKindDeserialize {
    name: String,
    display: String,
    shape: TileShapeKind,

    palette: Option<PalettePlacementDeserialize>,

    layer: Option<u8>,
    texture: TextureDeserialize,

    materials: Vec<TileMaterial>,
    mass: Real,

    fluid_capacity: Option<u32>,
    alternate_fluid_capacity: Option<u32>,
    #[serde(rename = "function")]
    functions: Option<Vec<TileFunctionDeserialize>>,

    #[serde(rename = "element")]
    elements: Option<Vec<TileElementDeserialize>>,

    #[serde(rename = "collider")]
    colliders: Vec<ColliderDeserialize>,

    connections: Vec<ConnectionsDeserialize>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct PalettePlacementDeserialize {
    #[serde(default)]
    expand_size: PalleteSizeExpansionDeserialize,
    group: String,
    #[serde(default)]
    sort: i32,
}

#[derive(Default, Deserialize, Debug)]
#[serde(deny_unknown_fields)]
struct PalleteSizeExpansionDeserialize {
    #[serde(default)]
    right: u8,
    #[serde(default)]
    up: u8,
    #[serde(default)]
    left: u8,
    #[serde(default)]
    down: u8,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TextureDeserialize {
    #[serde(default = "bool_true")]
    rotate: bool,
    origin: [usize; 2],
    ccw: Option<[usize; 2]>,
    flipped: Option<[usize; 2]>,
    cw: Option<[usize; 2]>,
}

fn bool_true() -> bool {
    true
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ColliderDeserialize {
    min: [i64; 2],
    size: [i64; 2],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ConnectionsDeserialize {
    tile: [isize; 2],
    right: Option<TileConnection>,
    up: Option<TileConnection>,
    left: Option<TileConnection>,
    down: Option<TileConnection>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TileFunctionDeserialize {
    kind: TileFunctionKind,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TileElementDeserialize {
    position: [i64; 2],
    kind: TileElementKind,
}

impl TryFrom<TileKindDeserialize> for TileKind {
    type Error = TileKindDeserializeError;

    fn try_from(deserialized: TileKindDeserialize) -> Result<Self, Self::Error> {
        let tooltip = vec![TooltipLine {
            color: Color::new(1.0, 1.0, 1.0, 1.0),
            text: deserialized.display.clone(),
        }];

        let palette_placement = deserialized.palette.map(|placement| {
            let bounds = TileRect {
                origin: -point![
                    placement.expand_size.left as isize,
                    placement.expand_size.down as isize,
                ],
                size: deserialized.shape.size()
                    + vector![
                        placement.expand_size.left as usize + placement.expand_size.right as usize,
                        placement.expand_size.down as usize + placement.expand_size.up as usize,
                    ],
            };

            PalettePlacement {
                bounds,

                group_name: placement.group,
                group_key: GroupKey::null(),
                sort: placement.sort,
            }
        });

        let textures = TileDirectionSet(
            [
                Some(deserialized.texture.origin),
                deserialized.texture.ccw,
                deserialized.texture.flipped,
                deserialized.texture.cw,
            ]
            .map(|x| x.map(|origin| Point2::from(origin).map(|x| x as Real))),
        );

        let mut materials = TileMaterialSet::<Option<u8>>::default();
        let num_materials = deserialized.materials.len();

        for (i, material) in deserialized.materials.into_iter().enumerate() {
            if materials[material].is_some() {
                return Err(TileKindDeserializeError::DuplicateMaterial(material));
            } else {
                materials[material] = Some(
                    i.try_into()
                        .expect("There are fewer than 256 materials in this game"),
                );
            }
        }

        let functions = deserialized
            .functions
            .unwrap_or_default()
            .into_iter()
            .map(|TileFunctionDeserialize { kind }| kind)
            .collect::<Vec<_>>();

        for i in 1..functions.len() {
            for j in 0..i {
                if functions[i].matches(&functions[j]) {
                    let error = match (&functions[i], &functions[j]) {
                        (
                            TileFunctionKind::Heater { fuel: fuel_1, .. },
                            TileFunctionKind::Heater { fuel: fuel_2, .. },
                        ) => fuel_1 == fuel_2,
                        _ => true,
                    };

                    if error {
                        return Err(TileKindDeserializeError::DuplicateFunction(
                            functions[j].clone(),
                        ));
                    }
                }
            }
        }

        let deserialized_elements = deserialized.elements.unwrap_or_default();
        let mut elements = Vec::with_capacity(deserialized_elements.len());

        let mut consumed_bits = 0u32;

        for TileElementDeserialize { position, kind } in deserialized_elements {
            elements.push(TileElement {
                position: Point2::from(position).map(|x| x as Real),
                kind,
                data_start: consumed_bits as u8,
            });

            consumed_bits = consumed_bits.saturating_add(kind.num_animation_bits() as u32);
        }

        if consumed_bits > u32::BITS {
            return Err(TileKindDeserializeError::TooManyAnimationBitsUsed(
                consumed_bits,
            ));
        }

        let mut colliders = Vec::with_capacity(deserialized.colliders.len());

        for collider in deserialized.colliders {
            let Some(entry) = collider.into_cuboid_with_padding(-COLLIDER_PADDING) else {
                return Err(TileKindDeserializeError::InvalidColliderSize(collider.size));
            };
            colliders.push(entry);
        }

        let mut default_connections = TileConnectionSet::default();

        for connection in deserialized.connections {
            let index = TileIndex::from(connection.tile);
            if !default_connections.inner[index].is_empty() {
                return Err(TileKindDeserializeError::OverlappingConnectionsDefinition(
                    connection.tile,
                ));
            }

            default_connections.inner[index] = TileDirectionSet([
                connection.right,
                connection.up,
                connection.left,
                connection.down,
            ]);
        }

        default_connections.inner.shrink_to_fit();

        let bounds = deserialized.shape.bounds();

        let mut counter_clockwise_connections = default_connections.rotate_counter_clockwise();
        counter_clockwise_connections
            .inner
            .shift(vector![bounds.size.y as isize - 1, 0]);

        let mut flipped_connections = counter_clockwise_connections.rotate_counter_clockwise();
        flipped_connections
            .inner
            .shift(vector![bounds.size.x as isize - 1, 0]);

        let mut clockwise_connections = flipped_connections.rotate_counter_clockwise();
        clockwise_connections
            .inner
            .shift(vector![bounds.size.y as isize - 1, 0]);

        let connections = TileDirectionSet([
            default_connections,
            counter_clockwise_connections,
            flipped_connections,
            clockwise_connections,
        ]);

        Ok(TileKind {
            name: deserialized.name,
            display: deserialized.display,
            tooltip,

            palette_placement,

            layer: deserialized.layer.unwrap_or(TileKind::DEFAULT_LAYER),

            rotate_textures: deserialized.texture.rotate,
            textures,
            fluid_textures_start: num_materials as u8,

            materials,
            mass: deserialized.mass,

            fluid_capacity: [
                deserialized.fluid_capacity.unwrap_or_default(),
                deserialized.alternate_fluid_capacity.unwrap_or_default(),
            ],
            functions,

            shape: deserialized.shape,
            elements,
            colliders,

            connections,

            constructor: SlotMap::default(),
        })
    }
}

pub enum TileKindDeserializeError {
    DuplicateMaterial(TileMaterial),
    DuplicateFunction(TileFunctionKind),
    TooManyAnimationBitsUsed(u32),
    InvalidColliderSize([i64; 2]),
    OverlappingConnectionsDefinition([isize; 2]),
}

impl Display for TileKindDeserializeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Error deserializing tile: ")?;

        match self {
            TileKindDeserializeError::DuplicateMaterial(material) => {
                write!(f, "Duplicate definition of material: {material:?}")
            }
            TileKindDeserializeError::DuplicateFunction(function) => {
                write!(f, "Duplicate definition of function: {function:?}")
            }
            TileKindDeserializeError::TooManyAnimationBitsUsed(used) => {
                write!(
                    f,
                    "Too many animation bits used ({used}, max is {})",
                    u32::BITS,
                )
            }
            TileKindDeserializeError::InvalidColliderSize(size) => {
                write!(f, "Invalid collider size: {size:?}")
            }
            TileKindDeserializeError::OverlappingConnectionsDefinition(index) => {
                write!(f, "Overlapping connections definition: {index:?}")
            }
        }
    }
}

impl ColliderDeserialize {
    pub fn into_cuboid(&self) -> Option<(Point2<Real>, Cuboid)> {
        if self.size[0] >= 1 && self.size[1] >= 1 {
            let half_extents = Vector2::from(self.size).map(|x| x as Real) / 2.0;
            let center = Point2::from(self.min).map(|x| x as Real) + half_extents;

            Some((center, Cuboid::new(half_extents.into())))
        } else {
            None
        }
    }

    pub fn into_cuboid_with_padding(&self, padding: Real) -> Option<(Point2<Real>, Cuboid)> {
        let (center, mut cuboid) = self.into_cuboid()?;

        cuboid.half_extents.x += padding * 2.0;
        cuboid.half_extents.y += padding * 2.0;

        Some((center, cuboid))
    }
}
