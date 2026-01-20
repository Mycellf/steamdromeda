use macroquad::{
    color::Color,
    input::{KeyCode, MouseButton},
    prelude::Material,
    texture::Texture2D,
};
use miscellaneous_grids::{
    TileIndex,
    multi_tile_grid::{IndexedTile, IndexedTileMut, RemovedTile, TileShape},
    tile_grid::TileGrid,
    tile_rect::TileRect,
};
use nalgebra::{Point2, Vector2, point, vector};
use rapier2d_f64::prelude::PrismaticJointBuilder;
use slotmap::{Key, SecondaryMap, SlotMap};

use crate::{
    UPDATE_DT,
    physics::{
        Real, TILE_SIZE_PIXELS,
        bounding_box::BoundingBox,
        entity::{
            Entity, EntityConnection, EntityKey, EntityKind, EntityTiles,
            tile::{
                EntityTileData, EntityTileShape, TileConnection, TileDirection, TileFunctionKind,
                TileKindKey, TileMaterial,
                palette::{MAX_PALETTE_WIDTH, TilePalette},
            },
        },
        rapier_info::RapierInfo,
    },
    tooltip::{self, TooltipLine},
};

pub const PALETTE_DISTANCE: Real = TILE_SIZE_PIXELS * 2.0 - 2.0;

#[derive(Debug)]
pub struct Editor {
    pub origin: Point2<Real>,
    pub size: Vector2<usize>,

    pub mouse_position: Point2<Real>,
    pub cursor: Cursor,

    pub core_entity: Option<EntityKey>,
    pub entities: SlotMap<EntityKey, EntityTiles>,

    pub connected: SecondaryMap<EntityKey, ()>,

    pub hovered_palette_tile: Option<(Point2<Real>, TileKindKey)>,
    pub hovered_tile: Option<(TileIndex, EntityKey)>,
}

#[derive(Clone, Default, Debug)]
pub enum Cursor {
    #[default]
    Empty,
    Grabbing(GrabbingCursor),
    ModifyingPiston(PistonModifyingCursor),
    Connecting(EntityKey),
}

impl Cursor {
    pub fn take(&mut self) -> Self {
        std::mem::take(self)
    }
}

#[derive(Clone, Debug)]
pub struct GrabbingCursor {
    pub core_entity: Option<EntityKey>,
    pub entities: SlotMap<EntityKey, EntityTiles>,
    pub offset: Vector2<Real>,
    pub original_position: Option<TileIndex>,
    pub original_connections: Option<SecondaryMap<EntityKey, Vec<EntityKey>>>,
    pub rotation_offset: TileDirection,

    pub target_position: Option<TileIndex>,
    pub target_connections: SecondaryMap<EntityKey, Vec<EntityKey>>,
    pub returning: bool,
}

impl GrabbingCursor {
    /// Assumes that the given entities do not contain the core
    pub fn from_entities(entities: SlotMap<EntityKey, EntityTiles>, offset: Vector2<Real>) -> Self {
        Self {
            core_entity: None,
            entities,
            offset,
            original_position: None,
            original_connections: None,
            rotation_offset: TileDirection::Default,

            target_position: None,
            target_connections: SecondaryMap::default(),
            returning: false,
        }
    }

    pub fn set_target_position(
        &mut self,
        mouse_position: Point2<Real>,
        target_position: TileIndex,
    ) {
        let position = self.get_position(mouse_position);

        self.target_position = Some(target_position);
        self.offset = position - target_position.map(|x| x as Real) * TILE_SIZE_PIXELS;
    }

    pub fn get_position(&self, mouse_position: Point2<Real>) -> Point2<Real> {
        if let Some(old_target_position) = self.target_position {
            old_target_position.map(|x| x as Real) * TILE_SIZE_PIXELS + self.offset
        } else {
            mouse_position + self.offset
        }
    }

    pub fn get_potential_tile_position(&self, mouse_position: Point2<Real>) -> TileIndex {
        if let Some(target_position) = self.target_position {
            target_position
        } else {
            (self.get_position(mouse_position) / TILE_SIZE_PIXELS).map(|x| x.round() as isize)
        }
    }

    pub fn rotate_by(&mut self, direction: TileDirection) {
        for _ in 0..direction as usize {
            self.rotate_counter_clockwise();
        }
    }

    pub fn rotate_counter_clockwise(&mut self) {
        for (_, entity) in &mut self.entities {
            *entity = entity.rotate_counter_clockwise();
        }
        let mut rounded_offset =
            (self.offset / TILE_SIZE_PIXELS).map(|x| x.floor() + 0.5) * TILE_SIZE_PIXELS;
        let offset_offset = self.offset - rounded_offset;
        rounded_offset = vector![-rounded_offset.y - TILE_SIZE_PIXELS, rounded_offset.x];
        self.offset = rounded_offset + offset_offset;
        self.rotation_offset = self
            .rotation_offset
            .rotate_by(TileDirection::CounterClockwise);
    }

    pub fn undo_rotation_offset(&mut self) {
        self.rotate_by(self.rotation_offset.inverse());
        self.rotation_offset = TileDirection::Default;
    }
}

#[derive(Clone, Debug)]
pub struct PistonModifyingCursor {
    pub direction: TileDirection,

    pub ferring_entity: EntityKey,
    pub ferring_index: TileIndex,

    pub rod_entity: EntityKey,
    pub rod_attachment: TileIndex,
    pub rod_length: usize,

    pub grab_index: TileIndex,
    pub mode: PistonModifyingMode,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PistonModifyingMode {
    ExtendAttachment,
    ExtendEnd,
    Shift,
}

impl Editor {
    pub fn new(tiles: &TilePalette, origin: Point2<Real>, size: Vector2<usize>) -> Self {
        let mut new = Self {
            origin,
            size,

            mouse_position: point![0.0, 0.0],
            cursor: Cursor::Empty,

            core_entity: None,
            entities: SlotMap::default(),

            connected: SecondaryMap::default(),

            hovered_palette_tile: None,
            hovered_tile: None,
        };
        new.add_core(tiles);

        new
    }

    pub fn can_disable(&self) -> bool {
        matches!(self.cursor, Cursor::Empty)
    }

    pub fn step(&mut self, tiles: &TilePalette) {
        if let Cursor::Grabbing(cursor) = &mut self.cursor
            && cursor.target_position.is_some()
        {
            if cursor.offset.iter().all(|x| x.abs() < 0.5) {
                self.place_cursor(tiles)
            } else {
                cursor
                    .offset
                    .apply(|x| *x = exp_decay(*x, 0.0, 50.0, UPDATE_DT));
            }
        } else if let Cursor::Grabbing(cursor) = &self.cursor {
            let get_all = macroquad::input::is_key_down(KeyCode::LeftShift)
                || macroquad::input::is_key_down(KeyCode::RightShift)
                || macroquad::input::is_key_down(KeyCode::Z);

            let get_none = macroquad::input::is_key_down(KeyCode::LeftControl)
                || macroquad::input::is_key_down(KeyCode::RightControl)
                || macroquad::input::is_key_down(KeyCode::X);

            let target_connections = if !get_none && self.is_cursor_valid() {
                self.get_cursor_connections(tiles, &cursor, get_all)
            } else {
                SecondaryMap::default()
            };

            let Cursor::Grabbing(cursor) = &mut self.cursor else {
                unreachable!("cursor should be Grabbing");
            };
            cursor.target_connections = target_connections;
        }

        self.hovered_palette_tile = None;
        self.hovered_tile = None;

        if matches!(self.cursor, Cursor::Empty) {
            'outer: {
                if self.mouse_position.x <= -PALETTE_DISTANCE {
                    for (position, tile_kind_key, tile_kind) in
                        tiles.iter_tile_palette(self.local_palette_origin(tiles))
                    {
                        let mouse_position = self.mouse_position - position.coords;
                        let mouse_index =
                            (mouse_position / TILE_SIZE_PIXELS).map(|x| x.floor() as isize);

                        for (_, entity) in &tile_kind.constructor {
                            if entity.inner.offset_of(mouse_index).is_some() {
                                self.hovered_palette_tile = Some((position, tile_kind_key));
                                break 'outer;
                            }
                        }
                    }
                }

                let mouse_index =
                    (self.mouse_position / TILE_SIZE_PIXELS).map(|x| x.floor() as isize);

                if let Some(entity_key) = self.get_hovered_entity(tiles) {
                    let entity = &self.entities[entity_key];
                    if entity.inner.offset_of(mouse_index).is_some() {
                        self.hovered_tile = Some((mouse_index, entity_key));
                        break 'outer;
                    }
                }
            }
        }

        // TODO: Extract some of this to its own function
        if let Cursor::ModifyingPiston(cursor) = &mut self.cursor {
            let mouse_index = (self.mouse_position / TILE_SIZE_PIXELS).map(|x| x.floor() as isize);

            let offset = cursor.direction.offset();
            let offset = mouse_index.coords.component_mul(&offset)
                - cursor.grab_index.coords.component_mul(&offset);

            let offset = if offset.x != 0 { offset.x } else { offset.y };

            if offset == 0 {
                return;
            }

            let IndexedTile {
                shape: &ferring_shape,
                ..
            } = self.entities[cursor.ferring_entity]
                .inner
                .get_tile(cursor.ferring_index)
                .expect("piston ferring should be present");

            let ferring_kind = &tiles.kinds[ferring_shape.tile_kind];
            let Some(TileFunctionKind::PistonFerring {
                attachment,
                middle,
                end,
            }) = ferring_kind
                .functions
                .iter()
                .find(|kind| matches!(kind, TileFunctionKind::PistonFerring { .. }))
            else {
                unreachable!("piston ferring should be a ferring");
            };

            let piston_attachment = tiles.get_tile_kind(attachment);
            let piston_middle = tiles.get_tile_kind(middle);
            let piston_end = tiles.get_tile_kind(end);

            let inserted_shape = if offset > 0 {
                piston_attachment.get_tile_shape(attachment.key.get().unwrap(), cursor.direction)
            } else {
                piston_end.get_tile_shape(end.key.get().unwrap(), cursor.direction)
            };

            let direction_offset = cursor.direction.offset() * offset.signum();

            let add_offset = -((offset < 0) as isize);
            let remove_offset = (offset > 0) as isize;

            let [mut adding_allowed, mut removing_allowed] = match cursor.mode {
                PistonModifyingMode::ExtendAttachment => [true, false],
                PistonModifyingMode::ExtendEnd => [false, true],
                PistonModifyingMode::Shift => [true, true],
            };

            if offset < 0 {
                std::mem::swap(&mut adding_allowed, &mut removing_allowed);
            }

            for _ in 0..offset.abs() {
                let next_index = cursor.rod_attachment + direction_offset;

                let length_offset = -direction_offset * (cursor.rod_length as isize - 1);

                let can_add = adding_allowed
                    && Self::can_insert_tile(
                        &self.entities,
                        self.size,
                        next_index + length_offset * add_offset,
                        inserted_shape,
                    );

                if !can_add && adding_allowed {
                    break;
                }

                let rod_entity = &mut self.entities[cursor.rod_entity];

                let can_remove = removing_allowed
                    && rod_entity
                        .inner
                        .get_tile(cursor.rod_attachment + length_offset * remove_offset)
                        .expect("piston should be present")
                        .tile
                        .connection
                        .is_none()
                    && tiles.kinds[rod_entity
                        .inner
                        .get_tile(next_index + length_offset * remove_offset)
                        .expect("piston should be present")
                        .shape
                        .tile_kind]
                        .contains_function(TileFunctionKind::PistonRodMiddle);

                if !can_remove && removing_allowed {
                    break;
                }

                if adding_allowed {
                    let &[mut removed] = &rod_entity.inner.insert_tile_overwriting(
                        cursor.rod_attachment + length_offset * add_offset,
                        EntityTileData::new(TileMaterial::Copper),
                        piston_middle.get_tile_shape(middle.key.get().unwrap(), cursor.direction),
                    )[..] else {
                        unreachable!("inserted tile should cover exactly one tile");
                    };

                    let inserted = rod_entity
                        .inner
                        .get_tile_mut(cursor.rod_attachment + length_offset * add_offset)
                        .expect("inserted tile should still be accessible");

                    inserted.tile.material = removed.tile.material;
                    inserted.tile.connection = removed.tile.connection.take();

                    rod_entity
                        .inner
                        .insert_tile(
                            next_index + length_offset * add_offset,
                            removed.tile,
                            removed.shape,
                        )
                        .expect("next_index should be clear");
                }

                if removing_allowed {
                    let RemovedTile { shape, .. } = rod_entity
                        .inner
                        .remove_tile(cursor.rod_attachment + length_offset * remove_offset)
                        .expect("piston should be present");

                    let &[mut removed] = &rod_entity.inner.insert_tile_overwriting(
                        next_index + length_offset * remove_offset,
                        EntityTileData::new(TileMaterial::Copper),
                        shape,
                    )[..] else {
                        unreachable!("inserted tile should cover exactly one tile");
                    };

                    let inserted = rod_entity
                        .inner
                        .get_tile_mut(next_index + length_offset * remove_offset)
                        .expect("inserted tile should still be accessible");

                    inserted.tile.material = removed.tile.material;
                    if offset > 0 {
                        inserted.tile.material = inserted.tile.material.without_transition();
                    }
                    inserted.tile.connection = removed.tile.connection.take();
                }

                let length_change = match cursor.mode {
                    PistonModifyingMode::ExtendAttachment => {
                        cursor.rod_attachment = next_index;
                        1
                    }
                    PistonModifyingMode::ExtendEnd => -1,
                    PistonModifyingMode::Shift => {
                        cursor.rod_attachment = next_index;
                        0
                    }
                };
                cursor.rod_length += (length_change * offset.signum()) as usize;

                cursor.grab_index += direction_offset;
            }
        }
    }

    pub fn validate_entities(&self) -> bool {
        if self.connected.len() != self.entities.len() {
            return false;
        }

        for (key, entity) in &self.entities {
            if Some(key) == self.core_entity {
                continue;
            }

            for IndexedTile {
                tile,
                shape: _,
                origin: _,
            } in &entity.inner
            {
                if !tile.material.can_be_moved() {
                    return false;
                }
            }
        }

        true
    }

    pub fn export_entities(
        &self,
        tiles: &TilePalette,
        rapier: &mut RapierInfo,
        entities: &mut SlotMap<EntityKey, Entity>,
    ) -> Option<EntityKey> {
        if !self.validate_entities() {
            return None;
        }

        let Some(core_entity) = self.core_entity else {
            return None;
        };

        let mut changes = SecondaryMap::new();

        for (key, entity_tiles) in &self.entities {
            entities.insert_with_key(|new_key| {
                changes.insert(key, new_key);

                Entity::new(
                    new_key,
                    rapier,
                    tiles,
                    EntityKind::Dynamic,
                    self.origin,
                    entity_tiles.clone(),
                    true,
                )
            });
        }

        for (_, &destination) in &changes {
            entities[destination]
                .tiles
                .update_connection_targets(&changes);
        }

        let mut piston_connections = Vec::new();

        for (_, &key) in &changes {
            let entity = &entities[key];

            for IndexedTile {
                tile,
                shape,
                origin,
            } in &entity.tiles.inner
            {
                let tile_kind = &tiles.kinds[shape.tile_kind];

                if tile_kind
                    .functions
                    .iter()
                    .any(|kind| matches!(kind, TileFunctionKind::PistonFerring { .. }))
                {
                    let connection_key = tile
                        .connection
                        .expect("piston ferrings should have a connection");

                    piston_connections.push((
                        connection_key,
                        EntityConnection {
                            target_entity: key,
                            target_index: origin,
                            joint: None,
                        },
                        entity.tiles.connections[connection_key],
                    ));
                }
            }
        }

        for (connection_key, piston_ferring, piston_rod) in piston_connections {
            let [ferring_entity, rod_entity] = entities
                .get_disjoint_mut([piston_ferring.target_entity, piston_rod.target_entity])
                .expect("piston connections should be valid");

            let (attachment_point, direction, length) =
                Self::get_piston_info(tiles, &rod_entity.tiles, piston_rod.target_index);

            let motion_range = (length - 1) as Real * TILE_SIZE_PIXELS;

            let joint = rapier.impulse_joints.insert(
                ferring_entity.rigid_body,
                rod_entity.rigid_body,
                PrismaticJointBuilder::new(direction.offset().into())
                    .local_anchor1(
                        (piston_ferring.target_index.map(|x| x as Real) * TILE_SIZE_PIXELS).into(),
                    )
                    .local_anchor2((attachment_point.map(|x| x as Real) * TILE_SIZE_PIXELS).into())
                    .limits([0.0, motion_range]),
                false,
            );

            ferring_entity.tiles.connections[connection_key].joint = Some(joint);
        }

        Some(changes[core_entity])
    }

    pub fn add_core(&mut self, tiles: &TilePalette) {
        let mut core_entity = EntityTiles::default();

        core_entity
            .inner
            .insert_tile(
                point![4, 4],
                EntityTileData::new(TileMaterial::Copper),
                tiles
                    .get_tile_shape(tiles.names["core"], TileDirection::Default)
                    .unwrap(),
            )
            .expect("tiles shouldn't overlap");

        core_entity.update_flows(tiles);

        self.core_entity = Some(self.entities.insert(core_entity));

        self.update_connected_entities();
    }

    pub fn place_cursor(&mut self, tiles: &TilePalette) {
        let Cursor::Grabbing(mut cursor) = self.cursor.take() else {
            unreachable!("cursor should be Grabbing");
        };
        let target_position = cursor
            .target_position
            .expect("cursor should have a target position");

        let connections = if cursor.returning
            && let Some(original_connections) = cursor.original_connections
        {
            original_connections
        } else {
            cursor.target_connections
        };

        let mut cursor_changes = SecondaryMap::default();
        let mut destination_changes = SecondaryMap::default();

        for (key, connections) in connections {
            let &[destination, ..] = &connections[..] else {
                continue;
            };

            cursor_changes.insert(key, destination);

            for &connection in connections.get(1..).into_iter().flatten() {
                destination_changes.insert(connection, destination);

                let source_entity = self
                    .entities
                    .remove(connection)
                    .expect("source entity should be present");
                let destination_entity = &mut self.entities[destination];

                if Some(connection) == self.core_entity {
                    self.core_entity = Some(destination);
                }

                Self::merge_entities(tiles, point![0, 0], source_entity, destination_entity);
            }
        }

        for (_, entity) in &mut self.entities {
            entity.update_connection_targets(&destination_changes);
        }

        for key in cursor.entities.keys() {
            if let Some(&new_key) = cursor_changes.get(key)
                && self.entities.contains_key(new_key)
            {
                continue;
            }

            let new_key = self.entities.insert(EntityTiles::default());
            cursor_changes.insert(key, new_key);
        }

        for (_, entity) in &mut cursor.entities {
            entity.update_connection_targets(&cursor_changes);
        }

        for (key, source_entity) in cursor.entities {
            let destination_entity = &mut self.entities[cursor_changes[key]];

            if Some(key) == cursor.core_entity {
                self.core_entity = Some(cursor_changes[key]);
            }

            Self::merge_entities(tiles, target_position, source_entity, destination_entity);
        }

        self.update_connected_entities();
        self.update_tile_materias(tiles);
    }

    /// Assumes that the entities don't overlap, will panic if they do
    pub fn merge_entities(
        tiles: &TilePalette,
        source_offset: TileIndex,
        mut source_entity: EntityTiles,
        destination_entity: &mut EntityTiles,
    ) {
        for RemovedTile {
            mut tile,
            shape,
            origin,
        } in source_entity.inner
        {
            if let Some(connection_key) = tile.connection {
                let mut connection = source_entity
                    .connections
                    .remove(connection_key)
                    .expect("connection key of tile should be valid");

                connection.target_index += source_offset.coords;

                tile.connection = Some(destination_entity.connections.insert(connection));
            }

            if destination_entity
                .inner
                .insert_tile(origin + source_offset.coords, tile, shape)
                .is_err()
            {
                println!("Invalid connection! A tile has been deleted.");
            }
        }

        destination_entity.update_flows(tiles);
    }

    pub fn grab_tile(&mut self, tiles: &TilePalette, index: TileIndex, copy: bool, grab_all: bool) {
        if !matches!(self.cursor, Cursor::Empty) {
            return;
        }

        let Some((start_key, _)) = self
            .entities
            .iter()
            .find(|(_, entity)| entity.inner.offset_of(index).is_some())
        else {
            return;
        };

        let mut cursor = GrabbingCursor {
            core_entity: None,
            entities: SlotMap::default(),
            offset: -self.mouse_position.coords,
            original_position: (!copy).then_some(point![0, 0]),
            original_connections: (!copy).then_some(SecondaryMap::default()),
            rotation_offset: TileDirection::Default,

            target_position: None,
            target_connections: SecondaryMap::default(),
            returning: false,
        };

        let mut entities = SecondaryMap::new();

        let mut stack = vec![(start_key, index)];

        while let Some((source_entity_key, source_index)) = stack.pop() {
            if !entities.contains_key(source_entity_key) {
                entities.insert(source_entity_key, EntityTiles::default());
            }

            let destination_entity = &mut entities[source_entity_key];

            if destination_entity.inner.offset_of(source_index).is_some() {
                continue;
            }

            let source_entity = &mut self.entities[source_entity_key];

            let Some(IndexedTile {
                tile: &(mut tile),
                shape: &shape,
                origin,
            }) = source_entity.inner.get_tile(source_index)
            else {
                continue;
            };

            if !copy {
                source_entity
                    .inner
                    .remove_tile(source_index)
                    .expect("Tile should still be available from the same index");
            }

            let tile_kind = &tiles.kinds[shape.tile_kind];
            let corner = origin + shape.shape_kind.offset();

            for (offset, connections) in &tile_kind.connections[shape.direction].inner {
                let index = corner + offset.coords;

                for (direction, connection) in connections.into_iter() {
                    let Some(connection) = connection else {
                        continue;
                    };

                    if grab_all {
                        if !connection.connects_tiles() {
                            continue;
                        }
                    } else {
                        if !matches!(connection, TileConnection::Forced) {
                            continue;
                        }
                    }

                    stack.push((source_entity_key, index + direction.offset()));
                }
            }

            if let Some(connection_key) = tile.connection {
                let connection = source_entity.connections[connection_key];

                stack.push((connection.target_entity, connection.target_index));
                tile.connection = Some(destination_entity.connections.insert(connection));

                if !copy {
                    source_entity.connections.remove(connection_key);
                }
            }

            tile.clear_flows();

            if tile_kind.contains_function(TileFunctionKind::Core) {
                if !copy {
                    cursor.core_entity = Some(source_entity_key);
                } else {
                    if destination_entity.inner.bounds().is_empty() {
                        entities.remove(source_entity_key);
                    }
                    continue;
                }
            }

            destination_entity
                .inner
                .insert_tile(origin, tile, shape)
                .expect("Tile should be valid as it was moved to the same place it was");
        }

        if entities.is_empty() {
            return;
        }

        if !copy {
            for key in entities.keys() {
                let modified_entity = &mut self.entities[key];

                modified_entity.inner.shrink_to_fit();
                if modified_entity.inner.bounds().is_empty() {
                    self.entities.remove(key);
                }
            }
        }

        let mut changes = SecondaryMap::default();

        for (key, entity) in entities {
            let new_key = cursor.entities.insert(entity);

            changes.insert(key, new_key);

            let new_entities =
                Self::split_entity(&mut self.core_entity, &mut self.entities, tiles, key);

            if let Some(original_connections) = &mut cursor.original_connections {
                original_connections.insert(new_key, new_entities);
            }
        }

        for (_, entity) in &mut cursor.entities {
            entity.update_connection_targets(&changes);
        }

        if let Some(core_entity) = cursor.core_entity {
            cursor.core_entity = Some(changes[core_entity]);
            self.core_entity = None;
        }

        for (_, key) in changes {
            Self::split_entity(&mut cursor.core_entity, &mut cursor.entities, tiles, key);
        }

        self.cursor = Cursor::Grabbing(cursor);

        self.update_connected_entities();
    }

    pub fn split_entity(
        core_entity: &mut Option<EntityKey>,
        entities: &mut SlotMap<EntityKey, EntityTiles>,
        tiles: &TilePalette,
        key: EntityKey,
    ) -> Vec<EntityKey> {
        let mut destinations = TileGrid::<Option<EntityKey>>::default();
        let mut destination_keys = vec![key];

        let mut first_key = Some(key);

        let Some(entity) = entities.get(key) else {
            return Vec::new();
        };

        let mut stack = entity
            .inner
            .iter()
            .map(|IndexedTile { origin, .. }| (origin, None))
            .collect::<Vec<_>>();

        while let Some((index, source_info)) = stack.pop() {
            let entity = &entities[key];

            let Some(IndexedTile {
                tile: _,
                shape: &shape,
                origin,
            }) = entity.inner.get_tile(index)
            else {
                continue;
            };

            if destinations[origin].is_some() {
                continue;
            }

            let tile_kind = &tiles.kinds[shape.tile_kind];
            let corner = origin + shape.shape_kind.offset();

            let source_info: Option<(TileDirection, EntityKey)> = source_info;

            if let Some((source_direction, _)) = source_info
                && entity
                    .get_tile_connection(tiles, source_direction.flip(), index)
                    .is_none_or(|connection| !connection.connects_tiles())
            {
                continue;
            }

            let destination = if let Some(first_key) = first_key.take() {
                first_key
            } else if let Some((_, source_key)) = source_info {
                source_key
            } else {
                let destination = entities.insert(EntityTiles::default());
                destination_keys.push(destination);

                destination
            };

            if tile_kind.contains_function(TileFunctionKind::Core) {
                *core_entity = Some(destination);
            }

            for (offset, connections) in &tile_kind.connections[shape.direction].inner {
                let index = corner + offset.coords;

                for (direction, connection) in connections.into_iter() {
                    let Some(connection) = connection else {
                        continue;
                    };

                    if connection.connects_tiles() {
                        stack.push((index + direction.offset(), Some((direction, destination))));
                    }
                }
            }

            destinations[origin] = Some(destination);
        }

        for (index, destination) in destinations {
            let destination_key = destination.unwrap();

            if destination_key == key {
                continue;
            }

            let entity = &mut entities[key];

            let RemovedTile {
                mut tile,
                shape,
                origin,
            } = entity
                .inner
                .remove_tile(index)
                .expect("tile should be present");

            let connection = if let Some(connection) = tile.connection {
                entity.connections.remove(connection)
            } else {
                None
            };

            let mut destination = &mut entities[destination_key];

            if let Some(connection) = connection {
                let target = &mut entities[connection.target_entity];
                let target_connection = target
                    .inner
                    .get_tile(connection.target_index)
                    .expect("target tile should be present")
                    .tile
                    .connection
                    .expect("target tile should have a connection");

                target.connections[target_connection].target_entity = destination_key;

                destination = &mut entities[destination_key];

                let connection = destination.connections.insert(connection);
                tile.connection = Some(connection);
            }

            destination
                .inner
                .insert_tile(origin, tile, shape)
                .expect("tiles should not overlap");
        }

        for &key in &destination_keys {
            let entity = &mut entities[key];
            entity.update_flows(tiles);
        }

        destination_keys
    }

    /// Assumes that the cursor is valid
    pub fn get_cursor_connections(
        &self,
        tiles: &TilePalette,
        cursor: &GrabbingCursor,
        get_all: bool,
    ) -> SecondaryMap<EntityKey, Vec<EntityKey>> {
        let cursor_position = cursor.get_position(self.mouse_position);
        let cursor_index = cursor.get_potential_tile_position(self.mouse_position);
        let priorities = self.get_connection_priorities(cursor_position);

        let mut connections = SecondaryMap::default();

        for (key, entity) in &cursor.entities {
            'outer: for direction in priorities {
                for IndexedTile {
                    tile: _,
                    shape,
                    origin,
                } in &entity.inner
                {
                    let tile_kind = &tiles.kinds[shape.tile_kind];

                    let index = origin + shape.shape_kind.offset();

                    for (offset, &tile_connections) in &tile_kind.connections[shape.direction].inner
                    {
                        if tile_connections[direction]
                            .is_none_or(|connection| !connection.connects_tiles())
                        {
                            continue;
                        };

                        let index = index + offset.coords;
                        let target_index = index + direction.offset() + cursor_index.coords;

                        for (target_key, target_entity) in &self.entities {
                            if target_entity
                                .get_tile_connection(tiles, direction.flip(), target_index)
                                .is_none_or(|connection| !connection.connects_tiles())
                            {
                                continue;
                            };

                            if !connections.contains_key(key) {
                                connections.insert(key, Vec::new());
                            }

                            let connections = &mut connections[key];

                            if !connections.contains(&target_key) {
                                connections.push(target_key);
                            }

                            if !get_all {
                                break 'outer;
                            }
                        }
                    }
                }
            }
        }

        let mut scratch_space = SecondaryMap::default();

        for source in connections.keys().collect::<Vec<_>>() {
            let reference = &cursor.entities[source].connections;

            scratch_space.clear();

            for (_, connection) in reference {
                for &connection in connections
                    .get(connection.target_entity)
                    .into_iter()
                    .flatten()
                {
                    scratch_space.insert(connection, ());
                }
            }

            connections[source].retain(|&key| !scratch_space.contains_key(key));
        }

        if !get_all {
            return connections;
        }

        for (_, targets) in &mut connections {
            let mut i = 0;

            while i < targets.len() {
                let reference = &self.entities[targets[i]].connections;

                scratch_space.clear();
                for (_, connection) in reference {
                    scratch_space.insert(connection.target_entity, ());
                }

                let mut j = i + 1;

                while j < targets.len() {
                    if scratch_space.contains_key(targets[j]) {
                        targets.remove(j);
                    } else {
                        j += 1;
                    }
                }

                i += 1;
            }
        }

        connections
    }

    pub fn entities_connect(
        tiles: &TilePalette,
        source: &EntityTiles,
        target: &EntityTiles,
    ) -> bool {
        for IndexedTile {
            tile: _,
            shape,
            origin,
        } in &source.inner
        {
            let tile_kind = &tiles.kinds[shape.tile_kind];

            let index = origin + shape.shape_kind.offset();

            for (offset, &tile_connections) in &tile_kind.connections[shape.direction].inner {
                for (direction, connection) in tile_connections.into_iter() {
                    if connection.is_none_or(|connection| !connection.connects_tiles()) {
                        continue;
                    };

                    let index = index + offset.coords;
                    let target_index = index + direction.offset();

                    if target
                        .get_tile_connection(tiles, direction.flip(), target_index)
                        .is_none_or(|connection| !connection.connects_tiles())
                    {
                        continue;
                    };

                    return true;
                }
            }
        }

        false
    }

    pub fn get_connection_priorities(&self, cursor_position: Point2<Real>) -> [TileDirection; 4] {
        let cursor_tile_position =
            (cursor_position / TILE_SIZE_PIXELS + vector![0.5, 0.5]).map(|x| x.rem_euclid(1.0));

        let primary_direction = match (
            cursor_tile_position.y > cursor_tile_position.x,
            cursor_tile_position.y > 1.0 - cursor_tile_position.x,
        ) {
            (true, true) => TileDirection::CounterClockwise,
            (true, false) => TileDirection::Flipped,
            (false, true) => TileDirection::Default,
            (false, false) => TileDirection::Clockwise,
        };

        let secondary_direction = if matches!(
            primary_direction,
            TileDirection::Default | TileDirection::Flipped
        ) {
            if cursor_tile_position.y > 0.5 {
                TileDirection::CounterClockwise
            } else {
                TileDirection::Clockwise
            }
        } else {
            if cursor_tile_position.x > 0.5 {
                TileDirection::Default
            } else {
                TileDirection::Flipped
            }
        };

        [
            primary_direction,
            secondary_direction,
            secondary_direction.flip(),
            primary_direction.flip(),
        ]
    }

    pub fn core_location_in_cursor(
        &mut self,
        tiles: &TilePalette,
    ) -> Option<(EntityKey, TileIndex)> {
        let Cursor::Grabbing(cursor) = &mut self.cursor else {
            return None;
        };

        let Some(core_entity) = cursor.core_entity else {
            return None;
        };

        for IndexedTile {
            tile: _,
            shape,
            origin,
        } in &cursor.entities[core_entity].inner
        {
            if tiles.kinds[shape.tile_kind].contains_function(TileFunctionKind::Core) {
                return Some((core_entity, origin));
            }
        }

        None
    }

    pub fn reset_cursor_keeping_core(&mut self, core_entity: EntityKey, core_index: TileIndex) {
        let Cursor::Grabbing(cursor) = &mut self.cursor else {
            return;
        };

        cursor.entities.retain(|key, _| key == core_entity);

        let core_entity = &mut cursor.entities[core_entity];

        let core_tile = core_entity
            .inner
            .remove_tile(core_index)
            .expect("core tile should be present at the specified index");

        let mut new_core_entity = EntityTiles::default();
        new_core_entity
            .inner
            .insert_tile(core_tile.origin, core_tile.tile, core_tile.shape)
            .expect("overlap should not be possible within an empty tile grid");

        *core_entity = new_core_entity;

        cursor.original_connections = Some(SecondaryMap::default());

        self.return_cursor();
    }

    pub fn return_cursor(&mut self) {
        if let Cursor::Grabbing(cursor) = &mut self.cursor {
            cursor.undo_rotation_offset();

            if let Cursor::Grabbing(cursor) = &self.cursor
                && let Some(original_position) = cursor.original_position
                && self.is_cursor_valid_with_position(&cursor, original_position)
                && let Cursor::Grabbing(cursor) = &mut self.cursor
            {
                cursor.set_target_position(self.mouse_position, original_position);
                cursor.returning = true;
            } else {
                self.cursor = Cursor::Empty;
            }
        }
    }

    pub fn update_connected_entities(&mut self) {
        self.connected = SecondaryMap::default();

        let Some(core_entity) = self.core_entity else {
            return;
        };

        let mut stack = vec![core_entity];

        while let Some(key) = stack.pop() {
            if self.connected.contains_key(key) {
                continue;
            }

            self.connected.insert(key, ());

            for (_, connection) in &self.entities[key].connections {
                stack.push(connection.target_entity);
            }
        }
    }

    pub fn update_tile_materias(&mut self, tiles: &TilePalette) {
        for key in self.connected.keys() {
            let (target_material, source_material) = if Some(key) == self.core_entity {
                (TileMaterial::Copper, TileMaterial::Brass)
            } else {
                (TileMaterial::Brass, TileMaterial::Copper)
            };

            for IndexedTileMut {
                tile,
                shape,
                origin: _,
            } in &mut self.entities[key].inner
            {
                if tile.material.matches(source_material) {
                    let tile_kind = &tiles.kinds[shape.tile_kind];

                    let new_material = tile.material.convert_to(target_material);
                    if tile_kind.materials[new_material].is_some() {
                        tile.material = new_material;
                    }
                }
            }
        }
    }

    pub fn get_hovered_entity(&self, tiles: &TilePalette) -> Option<EntityKey> {
        let mouse_index = (self.mouse_position / TILE_SIZE_PIXELS).map(|x| x.floor() as isize);

        if let Some((mut source, entity)) = self
            .entities
            .iter()
            .find(|&(_, entity)| entity.inner.offset_of(mouse_index).is_some())
        {
            let IndexedTile {
                tile,
                shape,
                origin: _,
            } = entity
                .inner
                .get_tile(mouse_index)
                .expect("selected entity should overlap the mouse");

            let tile_kind = &tiles.kinds[shape.tile_kind];

            if tile_kind.is_piston_rod()
                && let Some(connection) = tile.connection
            {
                source = entity.connections[connection].target_entity;
            }

            if let Cursor::Connecting(target) = self.cursor {
                let source_entity = &self.entities[source];
                let target_entity = &self.entities[target];

                if target == source || !Self::entities_connect(tiles, source_entity, target_entity)
                {
                    return None;
                }

                for (_, connection) in &source_entity.connections {
                    if connection.target_entity == target {
                        return None;
                    }
                }
            }

            return Some(source);
        }

        None
    }

    pub fn mouse_down(
        &mut self,
        tiles: &TilePalette,
        input: MouseButton,
        tapped: bool,
        position: Point2<Real>,
    ) {
        self.mouse_position = position - self.origin.coords;

        if !matches!(self.cursor, Cursor::Empty) {
            return;
        }

        let mouse_index = (self.mouse_position / TILE_SIZE_PIXELS).map(|x| x.floor() as isize);

        match input {
            MouseButton::Left
                if !tapped && macroquad::input::is_key_down(KeyCode::LeftShift)
                    || macroquad::input::is_key_down(KeyCode::RightShift)
                    || macroquad::input::is_key_down(KeyCode::Z) =>
            {
                if let Some(key) = self.get_hovered_entity(tiles) {
                    self.cursor = Cursor::Connecting(key);
                }
            }
            MouseButton::Left if !tapped => {
                if let Some((position, tile_kind_key)) = self.hovered_palette_tile {
                    let tile_kind = &tiles.kinds[tile_kind_key];

                    self.cursor = Cursor::Grabbing(GrabbingCursor::from_entities(
                        tile_kind.constructor.clone(),
                        position - self.mouse_position,
                    ));
                    return;
                }

                let copy = macroquad::input::is_key_down(KeyCode::LeftAlt)
                    || macroquad::input::is_key_down(KeyCode::RightAlt)
                    || macroquad::input::is_key_down(KeyCode::C);
                let grab_all = macroquad::input::is_key_down(KeyCode::LeftControl)
                    || macroquad::input::is_key_down(KeyCode::RightControl)
                    || macroquad::input::is_key_down(KeyCode::X);

                self.grab_tile(tiles, mouse_index, copy, grab_all);
            }
            MouseButton::Right if !tapped => {
                for (key, entity) in &self.entities {
                    let Some(IndexedTile {
                        tile: _,
                        shape,
                        origin: _,
                    }) = entity.inner.get_tile(mouse_index)
                    else {
                        continue;
                    };

                    let tile_kind = &tiles.kinds[shape.tile_kind];

                    if tile_kind.is_piston_rod() {
                        self.set_piston_modifying_cursor(
                            tiles,
                            key,
                            mouse_index,
                            shape.direction,
                            if tile_kind.contains_function(TileFunctionKind::PistonRodEnd) {
                                PistonModifyingMode::ExtendEnd
                            } else if tile_kind
                                .contains_function(TileFunctionKind::PistonRodAttachment)
                            {
                                PistonModifyingMode::ExtendAttachment
                            } else {
                                PistonModifyingMode::Shift
                            },
                        );
                        break;
                    }
                }
            }
            MouseButton::Middle => {
                if let Some(key) = self.get_hovered_entity(tiles) {
                    let Some(IndexedTileMut {
                        tile,
                        shape,
                        origin: _,
                    }) = self.entities[key].inner.get_tile_mut(mouse_index)
                    else {
                        return;
                    };

                    let new_material = match tile.material {
                        TileMaterial::Copper => TileMaterial::Steel,
                        TileMaterial::Steel => TileMaterial::Copper,
                        _ => return,
                    };

                    let tile_kind = &tiles.kinds[shape.tile_kind];

                    if tile_kind.materials[new_material].is_some() {
                        tile.material = new_material;
                    }

                    self.update_tile_materias(tiles);
                }
            }
            _ => (),
        }
    }

    pub fn set_piston_modifying_cursor(
        &mut self,
        tiles: &TilePalette,
        rod_entity: EntityKey,
        grab_index: TileIndex,
        direction: TileDirection,
        mode: PistonModifyingMode,
    ) {
        let entity = &self.entities[rod_entity];

        let mut rod_attachment = grab_index;

        while let Some(IndexedTile {
            tile: _,
            shape,
            origin: _,
        }) = entity.inner.get_tile(rod_attachment)
        {
            let tile_kind = &tiles.kinds[shape.tile_kind];

            if tile_kind.contains_function(TileFunctionKind::PistonRodAttachment) {
                break;
            }

            rod_attachment += direction.offset();
        }

        let mut index = rod_attachment;
        let mut rod_length = 1;

        let mut ferring_entity = None;
        let mut ferring_index = None;

        while let Some(IndexedTile {
            tile,
            shape,
            origin: _,
        }) = entity.inner.get_tile(index)
        {
            let tile_kind = &tiles.kinds[shape.tile_kind];

            if let Some(connection) = tile.connection {
                let connection = entity.connections[connection];

                if ferring_entity.is_some() || ferring_index.is_some() {
                    return;
                }

                ferring_entity = Some(connection.target_entity);
                ferring_index = Some(connection.target_index);
            }

            if tile_kind.contains_function(TileFunctionKind::PistonRodEnd) {
                break;
            }

            index -= direction.offset();
            rod_length += 1;
        }

        let (Some(ferring_entity), Some(ferring_index)) = (ferring_entity, ferring_index) else {
            return;
        };

        self.cursor = Cursor::ModifyingPiston(PistonModifyingCursor {
            direction,

            ferring_entity,
            ferring_index,

            rod_entity,
            rod_attachment,
            rod_length,

            grab_index,
            mode,
        });
    }

    pub fn get_piston_info(
        tiles: &TilePalette,
        rod_entity: &EntityTiles,
        index: TileIndex,
    ) -> (TileIndex, TileDirection, usize) {
        let IndexedTile {
            tile: _,
            shape: &EntityTileShape { direction, .. },
            origin: _,
        } = rod_entity
            .inner
            .get_tile(index)
            .expect("rod_entity should have a piston rod at index");

        let mut rod_attachment = index;

        while let Some(IndexedTile {
            tile: _,
            shape,
            origin: _,
        }) = rod_entity.inner.get_tile(rod_attachment)
        {
            let tile_kind = &tiles.kinds[shape.tile_kind];

            if tile_kind.contains_function(TileFunctionKind::PistonRodAttachment) {
                break;
            }

            rod_attachment += direction.offset();
        }

        let mut index = rod_attachment;
        let mut rod_length = 1;

        while let Some(IndexedTile {
            tile: _,
            shape,
            origin: _,
        }) = rod_entity.inner.get_tile(index)
        {
            let tile_kind = &tiles.kinds[shape.tile_kind];

            if tile_kind.contains_function(TileFunctionKind::PistonRodEnd) {
                break;
            }

            index -= direction.offset();
            rod_length += 1;
        }

        (rod_attachment, direction, rod_length)
    }

    pub fn mouse_up(&mut self, tiles: &TilePalette, _input: MouseButton, position: Point2<Real>) {
        self.mouse_position = position - self.origin.coords;

        match &self.cursor {
            Cursor::Empty => (),
            Cursor::Grabbing(cursor) => {
                if cursor.target_position.is_none() {
                    if self.mouse_position.x < -PALETTE_DISTANCE + 4.0 {
                        if let Some((core_entity, core_index)) = self.core_location_in_cursor(tiles)
                        {
                            self.reset_cursor_keeping_core(core_entity, core_index);
                        } else {
                            self.cursor = Cursor::Empty;
                        }

                        self.update_tile_materias(tiles);
                    } else if self.is_cursor_valid()
                        && let Cursor::Grabbing(cursor) = &mut self.cursor
                    {
                        cursor.set_target_position(
                            self.mouse_position,
                            cursor.get_potential_tile_position(self.mouse_position),
                        );
                    } else {
                        self.return_cursor();
                    }
                }
            }
            Cursor::ModifyingPiston(cursor) => {
                Self::split_entity(
                    &mut self.core_entity,
                    &mut self.entities,
                    tiles,
                    cursor.rod_entity,
                );

                self.update_connected_entities();

                self.cursor = Cursor::Empty;
            }
            &Cursor::Connecting(source) => {
                if let Some(target) = self.get_hovered_entity(tiles) {
                    let mut changes = SecondaryMap::default();
                    changes.insert(source, target);

                    let source_entity = self
                        .entities
                        .remove(source)
                        .expect("source entity should be present");
                    let destination_entity = &mut self.entities[target];

                    if Some(source) == self.core_entity {
                        self.core_entity = Some(target);
                    }

                    Self::merge_entities(tiles, point![0, 0], source_entity, destination_entity);

                    for (_, entity) in &mut self.entities {
                        entity.update_connection_targets(&changes);
                    }

                    self.update_connected_entities();
                    self.update_tile_materias(tiles);
                }

                self.cursor = Cursor::Empty;
            }
        }
    }

    pub fn key_down(&mut self, input: KeyCode) {
        match input {
            KeyCode::Q => {
                if let Cursor::Grabbing(cursor) = &mut self.cursor
                    && !cursor.returning
                {
                    cursor.rotate_counter_clockwise();
                }
            }
            KeyCode::E => {
                if let Cursor::Grabbing(cursor) = &mut self.cursor
                    && !cursor.returning
                {
                    cursor.rotate_by(TileDirection::Clockwise);
                }
            }
            _ => (),
        }
    }

    pub fn is_cursor_valid(&self) -> bool {
        if let Cursor::Grabbing(cursor) = &self.cursor {
            cursor.target_position.is_some()
                || self.is_cursor_valid_with_position(
                    cursor,
                    cursor.get_potential_tile_position(self.mouse_position),
                )
        } else {
            false
        }
    }

    pub fn is_cursor_valid_with_position(
        &self,
        cursor: &GrabbingCursor,
        cursor_position: TileIndex,
    ) -> bool {
        cursor
            .entities
            .iter()
            .map(|(_, entity)| &entity.inner)
            .flatten()
            .all(
                |IndexedTile {
                     tile: _,
                     shape,
                     origin,
                 }| {
                    Self::can_insert_tile(
                        &self.entities,
                        self.size,
                        origin + cursor_position.coords,
                        *shape,
                    )
                },
            )
    }

    pub fn mouse_moved(&mut self, position: Point2<Real>) {
        self.mouse_position = position - self.origin.coords;
    }

    pub fn local_palette_origin(&self, tiles: &TilePalette) -> Point2<Real> {
        point![
            -MAX_PALETTE_WIDTH - PALETTE_DISTANCE,
            (self.size.y as Real * TILE_SIZE_PIXELS / 2.0 + tiles.height / 2.0).floor(),
        ]
    }

    pub fn world_palette_origin(&self, tiles: &TilePalette) -> Point2<Real> {
        self.origin + self.local_palette_origin(tiles).coords
    }

    pub fn draw(
        &self,
        tiles: &TilePalette,
        tile_atlas: &Texture2D,
        fluid_material: &Material,
        debug: bool,
        screen_bounds: Option<BoundingBox>,
    ) {
        tiles.draw(tile_atlas, self.world_palette_origin(tiles), debug);

        macroquad::shapes::draw_rectangle(
            self.origin.x as f32,
            self.origin.y as f32,
            (self.size.x as Real * TILE_SIZE_PIXELS) as f32,
            (self.size.y as Real * TILE_SIZE_PIXELS) as f32,
            Color::new(0.5, 0.5, 1.0, 0.5),
        );

        for x in 0..self.size.x {
            for y in 0..self.size.y {
                if (x + y) % 2 != 0 {
                    continue;
                }

                macroquad::shapes::draw_rectangle(
                    (self.origin.x + x as Real * TILE_SIZE_PIXELS) as f32,
                    (self.origin.y + y as Real * TILE_SIZE_PIXELS) as f32,
                    TILE_SIZE_PIXELS as f32,
                    TILE_SIZE_PIXELS as f32,
                    Color::new(0.5, 0.5, 1.0, 0.25),
                );
            }
        }

        let no_connections = macroquad::input::is_key_down(KeyCode::LeftControl)
            || macroquad::input::is_key_down(KeyCode::RightControl)
            || macroquad::input::is_key_down(KeyCode::X);

        let connections = if let Cursor::Grabbing(cursor) = &self.cursor
            && !cursor.returning
        {
            Some(
                cursor
                    .target_connections
                    .iter()
                    .flat_map(|(_, target)| target)
                    .map(|&target| (target, ()))
                    .collect::<SecondaryMap<_, _>>(),
            )
        } else {
            None
        };

        let hovered_entity = if macroquad::input::is_key_down(KeyCode::LeftShift)
            || macroquad::input::is_key_down(KeyCode::RightShift)
            || macroquad::input::is_key_down(KeyCode::Z)
        {
            Some(self.get_hovered_entity(tiles).unwrap_or(EntityKey::null()))
        } else {
            None
        };

        Entity::draw_group(
            tiles,
            tile_atlas,
            |key, _| {
                let bright = if let Some(connections) = &connections {
                    !no_connections && (connections.is_empty() || connections.contains_key(key))
                } else if let Some(hovered_entity) = hovered_entity {
                    if let Cursor::Connecting(target) = self.cursor
                        && key == target
                    {
                        true
                    } else {
                        key == hovered_entity
                    }
                } else {
                    if !(self.connected.is_empty() || self.connected.contains_key(key)) {
                        return Color::new(0.75, 0.75, 0.75, 1.0);
                    }

                    true
                };

                if bright {
                    Color::new(1.0, 1.0, 1.0, 1.0)
                } else {
                    Color::new(0.5, 0.5, 0.5, 1.0)
                }
            },
            debug,
            true,
            Some(fluid_material),
            self.entities
                .iter()
                .map(|(key, entity)| (self.origin, key, entity)),
        );

        if let Cursor::Grabbing(cursor) = &self.cursor {
            let cursor_position = cursor.get_position(self.mouse_position);

            if self.is_cursor_valid() && !cursor.returning {
                let rounded_cursor_position = cursor
                    .get_potential_tile_position(self.mouse_position)
                    .map(|x| x as Real)
                    * TILE_SIZE_PIXELS;

                Entity::draw_group(
                    tiles,
                    tile_atlas,
                    |_, _| Color::new(0.0, 0.0, 0.0, 1.0),
                    false,
                    false,
                    None,
                    cursor.entities.iter().map(|(key, entity)| {
                        (rounded_cursor_position + self.origin.coords, key, entity)
                    }),
                );
            }

            Entity::draw_group(
                tiles,
                tile_atlas,
                |_, _| Color::new(1.0, 1.0, 1.0, 1.0),
                debug,
                true,
                None,
                cursor
                    .entities
                    .iter()
                    .map(|(key, entity)| (cursor_position + self.origin.coords, key, entity)),
            );
        }

        if (macroquad::input::is_key_down(KeyCode::LeftShift)
            || macroquad::input::is_key_down(KeyCode::RightShift)
            || macroquad::input::is_key_down(KeyCode::Z))
            && self.get_hovered_entity(tiles).is_some()
        {
            tooltip::draw_tooltip(
                self.mouse_position + self.origin.coords,
                [TooltipLine {
                    color: Color::new(1.0, 1.0, 1.0, 1.0),
                    text: "Click and drag to connect".to_owned(),
                }]
                .iter(),
                screen_bounds,
                1.0,
            );
        } else if let Some((_, tile_kind_key)) = self.hovered_palette_tile {
            let tile_kind = &tiles.kinds[tile_kind_key];

            tooltip::draw_tooltip(
                self.mouse_position + self.origin.coords,
                tile_kind.tooltip.iter(),
                screen_bounds,
                1.0,
            );
        } else if let Some((tile_index, entity_key)) = self.hovered_tile {
            let Some(entity) = self.entities.get(entity_key) else {
                return;
            };

            if let Some(IndexedTile {
                tile: &EntityTileData { material, .. },
                shape: &EntityTileShape { tile_kind, .. },
                origin: _,
            }) = entity.inner.get_tile(tile_index)
            {
                let tile_kind = &tiles.kinds[tile_kind];

                let function_message = match tile_kind.functions.first() {
                    Some(
                        TileFunctionKind::PistonFerring { .. }
                        | TileFunctionKind::PistonRodEnd
                        | TileFunctionKind::PistonRodMiddle
                        | TileFunctionKind::PistonRodAttachment,
                    ) => &[TooltipLine {
                        color: Color::new(0.75, 0.75, 0.75, 1.0),
                        text: "Right click to extend".to_owned(),
                    }][..],
                    _ => &[],
                };

                let material_message = match material {
                    TileMaterial::Copper => Some(TooltipLine {
                        color: Color::new(0.5, 0.5, 0.5, 1.0),
                        text: "Copper".to_owned(),
                    }),
                    TileMaterial::Brass => Some(TooltipLine {
                        color: Color::new(0.5, 0.5, 0.5, 1.0),
                        text: "Brass (movable)".to_owned(),
                    }),
                    TileMaterial::Steel => Some(TooltipLine {
                        color: Color::new(0.5, 0.5, 0.5, 1.0),
                        text: "Steel (heavy/insulated)".to_owned(),
                    }),
                    _ => None,
                };

                let toggle_message = match material {
                    TileMaterial::Copper | TileMaterial::Steel
                        if tile_kind.materials[TileMaterial::Copper].is_some()
                            && tile_kind.materials[TileMaterial::Steel].is_some() =>
                    {
                        Some(TooltipLine {
                            color: Color::new(0.5, 0.5, 0.5, 1.0),
                            text: "Middle click to toggle".to_owned(),
                        })
                    }
                    _ => None,
                };

                tooltip::draw_tooltip(
                    self.mouse_position + self.origin.coords,
                    tile_kind
                        .tooltip
                        .iter()
                        .chain(function_message)
                        .chain(material_message.as_ref())
                        .chain(toggle_message.as_ref()),
                    screen_bounds,
                    1.0,
                );
            }
        }
    }

    pub fn can_insert_tile(
        entities: &SlotMap<EntityKey, EntityTiles>,
        size: Vector2<usize>,
        origin: TileIndex,
        shape: EntityTileShape,
    ) -> bool {
        if let Some(bounds) = shape.bounds_hint() {
            if !Self::grid_contains_bounds(size, bounds.translate(origin.coords)) {
                return false;
            }
        } else {
            for offset in shape.offsets() {
                let index = origin + offset;

                if !Self::grid_contains_index(size, index) {
                    return false;
                }
            }
        }

        for (_, entity) in entities {
            if !entity.inner.can_insert_tile(origin, shape) {
                return false;
            }
        }

        true
    }

    pub fn grid_contains_bounds(size: Vector2<usize>, bounds: TileRect) -> bool {
        bounds.origin.x >= 0
            && bounds.origin.y >= 0
            && bounds.origin.x <= (size.x - bounds.size.x) as isize
            && bounds.origin.y <= (size.y - bounds.size.y) as isize
    }

    pub fn grid_contains_index(size: Vector2<usize>, index: TileIndex) -> bool {
        index.x >= 0 && index.y >= 0 && index.x < size.x as isize && index.y < size.y as isize
    }

    pub fn size_pixels(&self) -> Vector2<Real> {
        self.size.map(|x| x as Real) * TILE_SIZE_PIXELS
    }

    pub fn camera_center(&self) -> Point2<Real> {
        self.origin + self.size_pixels() / 2.0
    }
}

/// CREDIT: Freya Holmér: <https://www.youtube.com/watch?v=LSNQuFEDOyQ>
#[must_use]
pub fn exp_decay(a: Real, b: Real, decay: Real, dt: Real) -> Real {
    b + (a - b) * (-decay * dt).exp()
}
