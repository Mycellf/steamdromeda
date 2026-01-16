use std::ffi::OsStr;

use include_dir::{Dir, include_dir};
use miscellaneous_grids::tile_rect::TileRect;
use rapier2d_f64::parry::utils::hashmap::HashMap;
use slotmap::{SlotMap, new_key_type};
use small_slot_map::{InvalidateEmptySlots, SmallSlotMap};

use crate::physics::entity::tile::{
    EntityTileShape, TileDirection, TileKeyWithName, TileKind, TileKindKey,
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

        tile_palette
    }
}

impl TilePalette {
    pub fn insert(&mut self, mut tile_kind: TileKind) -> TileKindKey {
        if let Some(palette_placement) = &mut tile_kind.palette_placement {
            palette_placement.group_key =
                if let Some(&group_key) = self.group_names.get(&palette_placement.group_name) {
                    group_key
                } else {
                    let group_key = self.groups.insert(Group {
                        name: palette_placement.group_name.clone(),
                    });
                    self.group_names
                        .insert(palette_placement.group_name.clone(), group_key);

                    group_key
                };
        }

        let name = tile_kind.name.clone();
        let key = self.kinds.insert(tile_kind);
        self.names.insert(name, key);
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
}

new_key_type! {
    pub struct GroupKey;
}

#[derive(Clone, Debug)]
pub struct PalettePlacement {
    pub bounds: TileRect,

    pub group_name: String,
    /// This is null until the parent TileKind has been inserted into a TileKindSet
    pub group_key: GroupKey,
    pub sort: i32,
}
