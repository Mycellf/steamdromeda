use std::ffi::OsStr;

use include_dir::{Dir, include_dir};
use macroquad::{
    color::Color,
    math::Rect,
    texture::{DrawTextureParams, Texture2D},
};
use miscellaneous_grids::tile_rect::TileRect;
use nalgebra::{Point2, point, vector};
use rapier2d_f64::parry::utils::hashmap::HashMap;
use slotmap::{SlotMap, new_key_type};
use small_slot_map::{InvalidateEmptySlots, SmallSlotMap};

use crate::physics::{
    Real, TILE_SIZE_PIXELS,
    bounding_box::BoundingBox,
    entity::{
        Entity,
        tile::{
            EntityTileShape, TileDirection, TileKeyWithName, TileKind, TileKindKey,
            deserialize::TileGroupsDeserialize,
        },
    },
};

pub const GROUP_PADDING: Real = 4.0;
pub const MAX_PALETTE_WIDTH: Real = 28.0;

static TILES: Dir = include_dir!("steamdromeda/resources/tiles");
static GROUPS: &str = include_str!("../../../../resources/palette.toml");

#[derive(Clone, Debug)]
pub struct TilePalette {
    pub kinds: SmallSlotMap<TileKindKey, TileKind, InvalidateEmptySlots>,
    pub names: HashMap<String, TileKindKey>,

    pub groups: SlotMap<GroupKey, Group>,
    pub group_names: HashMap<String, GroupKey>,

    pub height: Real,
    pub background_texture_origin: Point2<Real>,
}

impl Default for TilePalette {
    fn default() -> Self {
        let groups = match toml::de::from_str::<TileGroupsDeserialize>(GROUPS) {
            Ok(groups) => groups,
            Err(error) => {
                panic!("Error parsing palette:\n{error}");
            }
        };

        let mut tile_palette = Self {
            kinds: SmallSlotMap::default(),
            names: HashMap::default(),

            groups: SlotMap::default(),
            group_names: HashMap::default(),

            height: 0.0,
            background_texture_origin: groups.texture.background.origin.map(|x| x as Real).into(),
        };

        for deserialized in groups.groups.unwrap_or_default() {
            tile_palette.insert_group(Group {
                name: deserialized.name,
                sort: deserialized.sort,
                occupants: Vec::new(),
                height: 0.0,
                position: 0.0,
            });
        }

        for entry in TILES.files() {
            if entry.path().extension() == Some(OsStr::new("toml")) {
                match toml::de::from_str(
                    entry
                        .contents_utf8()
                        .expect("Contents of toml files should be valid utf8"),
                ) {
                    Ok(tile) => {
                        tile_palette.insert_tile_kind(tile);
                    }
                    Err(error) => {
                        panic!("Error parsing {:?}:\n{error}", entry.path());
                    }
                }
            }
        }

        for (_, group) in &mut tile_palette.groups {
            group.update_tile_positions(&tile_palette.kinds);
        }

        let mut group_ordering = tile_palette.groups.keys().collect::<Vec<_>>();
        group_ordering.sort_by_key(|&group| tile_palette.groups[group].sort);

        let mut position = 0.0;

        for group in group_ordering {
            let group = &mut tile_palette.groups[group];
            group.position = position;
            position -= group.height + GROUP_PADDING;
        }

        tile_palette.height = position.abs() - GROUP_PADDING;

        for (_, &key) in &tile_palette.names {
            let mut tile = tile_palette.kinds[key].clone();
            tile.initialize_constructor(&tile_palette, key);
            tile_palette.kinds[key] = tile;
        }

        tile_palette
    }
}

impl TilePalette {
    pub fn draw(&self, tile_atlas: &Texture2D, origin: Point2<Real>, debug: bool) {
        let corner = origin - vector![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS] / 4.0;

        let size = vector![4, (self.height / TILE_SIZE_PIXELS).ceil() as i32 + 1];

        for x in 0..size.x {
            for y in 0..size.y {
                let position = corner + vector![x, -y].map(|x| x as Real) * TILE_SIZE_PIXELS;

                let offset = vector![
                    if x == 0 {
                        0
                    } else if x == size.x - 1 {
                        2
                    } else {
                        1
                    },
                    if y == 0 {
                        0
                    } else if y == size.y - 1 {
                        2
                    } else {
                        1
                    }
                ];

                macroquad::texture::draw_texture_ex(
                    tile_atlas,
                    position.x as f32,
                    position.y as f32,
                    Color::new(1.0, 1.0, 1.0, 1.0),
                    DrawTextureParams {
                        source: Some(Rect {
                            x: (self.background_texture_origin.x
                                + offset.x as Real * TILE_SIZE_PIXELS)
                                as f32,
                            y: (self.background_texture_origin.y
                                + offset.y as Real * TILE_SIZE_PIXELS)
                                as f32,
                            w: TILE_SIZE_PIXELS as f32,
                            h: TILE_SIZE_PIXELS as f32,
                        }),
                        flip_y: true,
                        ..Default::default()
                    },
                );
            }
        }

        for (position, _, tile_kind) in self.iter_tile_palette(origin) {
            Entity::draw_group(
                self,
                tile_atlas,
                |_, _| Color::new(1.0, 1.0, 1.0, 1.0),
                debug,
                true,
                None,
                tile_kind
                    .constructor
                    .iter()
                    .map(|(key, entity)| (position, key, entity)),
            );
        }
    }

    pub fn iter_tile_palette(
        &self,
        origin: Point2<Real>,
    ) -> impl Iterator<Item = (Point2<Real>, TileKindKey, &TileKind)> {
        self.groups
            .iter()
            .map(move |(_, group)| {
                group.occupants.iter().map(move |&(key, ref placement)| {
                    (
                        origin + placement.position.coords + vector![0.0, group.position],
                        key,
                        &self.kinds[key],
                    )
                })
            })
            .flatten()
    }

    pub fn insert_tile_kind(&mut self, mut tile_kind: TileKind) -> TileKindKey {
        let palette = if let Some(palette_placement) = &mut tile_kind.palette_placement {
            palette_placement.group_key =
                if let Some(&group_key) = self.group_names.get(&palette_placement.group_name) {
                    group_key
                } else {
                    self.insert_group(Group {
                        name: palette_placement.group_name.clone(),
                        sort: 0,

                        occupants: Vec::new(),
                        height: 0.0,
                        position: 0.0,
                    })
                };

            Some((palette_placement.group_key, palette_placement.sort))
        } else {
            None
        };

        let name = tile_kind.name.clone();
        let key = self.kinds.insert(tile_kind);
        assert!(
            self.names.insert(name.clone(), key).is_none(),
            "duplicate tile name {name:?}",
        );

        if let Some((group_key, sort)) = palette {
            let occupants = &mut self.groups[group_key].occupants;

            let (Ok(index) | Err(index)) = occupants.binary_search_by_key(&sort, |&(kind, _)| {
                self.kinds[kind]
                    .palette_placement
                    .as_ref()
                    .expect("group occupants should have a palette placement")
                    .sort
            });

            occupants.insert(index, (key, TileKindGroupPlacement::default()));
        }

        key
    }

    pub fn insert_group(&mut self, group: Group) -> GroupKey {
        let name = group.name.clone();
        let group_key = self.groups.insert(group);
        self.group_names.insert(name, group_key);

        group_key
    }

    pub fn get_tile_shape(
        &self,
        key: TileKindKey,
        direction: TileDirection,
    ) -> Option<EntityTileShape> {
        let kind = self.kinds.get(key)?;

        Some(kind.get_tile_shape(key, direction))
    }

    pub fn get_key(&self, named_key: &TileKeyWithName) -> TileKindKey {
        if named_key.key.get().is_none() {
            named_key.key.set(Some(self.names[&named_key.name]));
        }

        named_key.key.get().unwrap()
    }

    pub fn get_tile_kind(&self, named_key: &TileKeyWithName) -> &TileKind {
        &self.kinds[self.get_key(named_key)]
    }
}

#[derive(Clone, Debug)]
pub struct Group {
    pub name: String,
    pub sort: i32,

    pub occupants: Vec<(TileKindKey, TileKindGroupPlacement)>,
    pub height: Real,
    pub position: Real,
}

new_key_type! {
    pub struct GroupKey;
}

impl Group {
    pub fn update_tile_positions(
        &mut self,
        kinds: &SmallSlotMap<TileKindKey, TileKind, InvalidateEmptySlots>,
    ) {
        let mut position = point![0.0, 0.0];
        let mut layer_height = 0.0;

        self.height = 0.0;

        for &mut (key, ref mut placement) in &mut self.occupants {
            let tile_kind = &kinds[key];
            let tile_bounds = tile_kind.palette_placement.as_ref().unwrap().bounds();

            let mut right_edge = position.x + tile_bounds.size().x;

            if right_edge > MAX_PALETTE_WIDTH {
                position.x = 0.0;
                position.y -= layer_height + GROUP_PADDING;
                right_edge = tile_bounds.size().x;
            }

            let corner = position - vector![0.0, tile_bounds.size().y];

            self.height = self.height.max(corner.y.abs());

            placement.position = corner - tile_bounds.min.coords;
            layer_height = layer_height.max(tile_bounds.size().y);

            position.x = right_edge + GROUP_PADDING;
        }
    }
}

#[derive(Clone, Debug)]
pub struct PalettePlacement {
    pub bounds: TileRect,

    pub group_name: String,
    /// This is null until the parent TileKind has been inserted into a TileKindSet
    pub group_key: GroupKey,
    pub sort: i32,
}

impl PalettePlacement {
    pub fn bounds(&self) -> BoundingBox {
        BoundingBox::new(
            self.bounds.origin.map(|x| x as Real) * TILE_SIZE_PIXELS,
            self.bounds.size.map(|x| x as Real) * TILE_SIZE_PIXELS,
        )
    }
}

#[derive(Clone, Default, Debug)]
pub struct TileKindGroupPlacement {
    pub position: Point2<Real>,
}
