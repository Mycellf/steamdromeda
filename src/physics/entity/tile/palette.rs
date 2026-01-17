use std::ffi::OsStr;

use include_dir::{Dir, include_dir};
use miscellaneous_grids::tile_rect::TileRect;
use nalgebra::{Point2, point, vector};
use rapier2d_f64::parry::utils::hashmap::HashMap;
use slotmap::{SlotMap, new_key_type};
use small_slot_map::{InvalidateEmptySlots, SmallSlotMap};

use crate::physics::{
    Real, TILE_SIZE_PIXELS,
    bounding_box::BoundingBox,
    entity::tile::{EntityTileShape, TileDirection, TileKeyWithName, TileKind, TileKindKey},
};

static TILES: Dir = include_dir!("steamdromeda/resources/tiles");

#[derive(Clone, Debug)]
pub struct TilePalette {
    pub kinds: SmallSlotMap<TileKindKey, TileKind, InvalidateEmptySlots>,
    pub names: HashMap<String, TileKindKey>,

    pub groups: SlotMap<GroupKey, Group>,
    pub group_names: HashMap<String, GroupKey>,
}

impl Default for TilePalette {
    fn default() -> Self {
        let mut tile_palette = Self {
            kinds: SmallSlotMap::default(),
            names: HashMap::default(),
            groups: SlotMap::default(),
            group_names: HashMap::default(),
        };

        for entry in TILES.files() {
            if entry.path().extension() == Some(OsStr::new("toml")) {
                match toml::de::from_str(
                    entry
                        .contents_utf8()
                        .expect("Contents of toml files should be valid utf8"),
                ) {
                    Ok(tile) => {
                        tile_palette.insert(tile);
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

        tile_palette
    }
}

impl TilePalette {
    pub fn insert(&mut self, mut tile_kind: TileKind) -> TileKindKey {
        let palette = if let Some(palette_placement) = &mut tile_kind.palette_placement {
            palette_placement.group_key =
                if let Some(&group_key) = self.group_names.get(&palette_placement.group_name) {
                    group_key
                } else {
                    let group_key = self.groups.insert(Group {
                        name: palette_placement.group_name.clone(),
                        occupants: Vec::new(),
                        height: 0.0,
                    });
                    self.group_names
                        .insert(palette_placement.group_name.clone(), group_key);

                    group_key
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

            occupants.insert(index, (key, GroupPlacement::default()));
        }

        key
    }

    pub fn get_tile_shape(
        &self,
        key: TileKindKey,
        direction: TileDirection,
    ) -> Option<EntityTileShape> {
        let kind = self.kinds.get(key)?;

        Some(kind.get_tile_shape(key, direction))
    }

    pub fn get_tile_kind(&self, named_key: &TileKeyWithName) -> &TileKind {
        if named_key.key.get().is_none() {
            named_key.key.set(Some(self.names[&named_key.name]));
        }

        &self.kinds[named_key.key.get().unwrap()]
    }
}

#[derive(Clone, Debug)]
pub struct Group {
    pub name: String,
    pub occupants: Vec<(TileKindKey, GroupPlacement)>,
    pub height: Real,
}

new_key_type! {
    pub struct GroupKey;
}

impl Group {
    pub const PADDING: Real = 4.0;
    pub const WIDTH: Real = 28.0;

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

            if right_edge > Self::WIDTH {
                position.x = 0.0;
                position.y -= layer_height + Self::PADDING;
                right_edge = tile_bounds.size().x;
            }

            let corner = position - vector![0.0, tile_bounds.size().y];

            self.height = self.height.max(corner.y);

            placement.position = corner - tile_bounds.min.coords;
            layer_height = layer_height.max(tile_bounds.size().y);

            position.x = right_edge + Self::PADDING;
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
pub struct GroupPlacement {
    pub position: Point2<Real>,
}
