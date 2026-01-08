use std::cmp::Ordering;

use macroquad::color::Color;
use miscellaneous_grids::{
    TileIndex, TileIndexOffset,
    multi_tile_grid::{IndexedTile, MultiTileGrid, TileShape},
    tile_grid::{Empty, TileGrid},
    tile_rect::TileRect,
};
use nalgebra::{Point2, Vector2, point, vector};
use slotmap::{SecondaryMap, SlotMap, new_key_type};
use small_slot_map::{InvalidateEmptySlots, SmallSlotMap, new_small_key_type};

use crate::UPDATE_DT;

pub type Real = f64;

pub const PIXELS_PER_METER: Real = TILE_SIZE_PIXELS;

pub const TILE_SIZE_PIXELS: Real = 8.0;
pub const CHUNK_SIZE_TILES: Real = 16.0;
pub const CHUNK_SIZE_PIXELS: Real = CHUNK_SIZE_TILES * TILE_SIZE_PIXELS;

pub const GRAVITY: Vector2<Real> = vector![0.0, -9.8];

pub const ENTITY_COLLISION_CHECK_PADDING: Real = TILE_SIZE_PIXELS * 24.0;

pub const PARALLEL_TILE_COLLISION_EPSILON: Real = 1.0;
pub const PERPENDICULAR_TILE_COLLISION_EPSILON: Real = 0.1;
/// Increasing this results in objects being held at a certain distance from each other
pub const COLLISION_INTERSECTION_EPSILON: Real = 0.0;
/// The distance at which two objects will be considered colliding
pub const PREDICTIVE_COLLISION_EPSILON: Real = 0.1;

#[derive(Clone, Debug)]
pub struct Physics {
    pub entities: SlotMap<EntityKey, Entity>,

    /// TODO: Keep this from using too much memory when objects get very far apart
    chunks: TileGrid<Chunk>,
    user_constraints: SecondaryMap<EntityKey, [ConstraintSet; 2]>,
    intersection_constraints: SecondaryMap<EntityKey, [ConstraintSet; 2]>,
    indirect_constraints: SecondaryMap<EntityKey, [ConstraintSet; 2]>,

    collision_constraints: SecondaryMap<EntityKey, [ConstraintSet; 2]>,

    pub tiles: TileKindSet,
}

impl Physics {
    pub fn new() -> Self {
        Self {
            entities: SlotMap::default(),

            chunks: TileGrid::default(),
            user_constraints: SecondaryMap::default(),
            intersection_constraints: SecondaryMap::default(),
            indirect_constraints: SecondaryMap::default(),

            collision_constraints: SecondaryMap::default(),

            tiles: TileKindSet::default(),
        }
    }

    pub fn draw_collisions(&self) {
        for (key, constraint_sets) in &self.collision_constraints {
            for (axis, constraint_set) in constraint_sets.iter().enumerate() {
                for &Constraint { target, .. } in &constraint_set.keep_greater {
                    let Some(start) = self.entities.get(key) else {
                        continue;
                    };
                    let start = start.position;

                    let Some(end) = self.entities.get(target) else {
                        continue;
                    };
                    let end = end.position;

                    macroquad::shapes::draw_line(
                        start.x as f32,
                        start.y as f32,
                        end.x as f32,
                        end.y as f32,
                        0.75,
                        match axis {
                            0 => Color::new(1.0, 0.5, 0.0, 1.0),
                            1 => Color::new(1.0, 0.0, 0.0, 1.0),
                            _ => unreachable!(),
                        },
                    )
                }
            }
        }
    }

    pub fn step(&mut self) {
        for (_, entity) in &mut self.entities {
            if entity.kind == EntityKind::Dynamic {
                entity.step_before();
            }
        }

        self.user_constraints
            .retain(|key, _| self.entities.contains_key(key));
        self.intersection_constraints
            .retain(|key, _| self.entities.contains_key(key));
        self.indirect_constraints
            .retain(|key, _| self.entities.contains_key(key));

        self.collision_constraints
            .retain(|key, _| self.entities.contains_key(key));

        self.step_axis(Axis::Horizontal);
        self.step_axis(Axis::Vertical);

        for (_, entity) in &mut self.entities {
            if entity.kind == EntityKind::Dynamic {
                entity.step_after();
            }
        }

        self.update_chunk_occupants(None);
    }

    pub fn step_axis(&mut self, axis: Axis) {
        self.update_chunk_occupants(Some(axis));

        self.update_intersection_constraints(axis);
        self.update_indirect_constraints(axis);

        for (_, entity) in &mut self.entities {
            entity.next_position = entity.position;

            if entity.kind == EntityKind::Dynamic {
                entity.next_position[axis.parallel()] +=
                    entity.predicted_displacement()[axis.parallel()];
            }
        }

        self.update_constraint_velocity(axis);

        self.update_constraint_positions(axis);

        for (_, entity) in &mut self.entities {
            if entity.kind == EntityKind::Dynamic {
                entity.position = entity.next_position;
            }
        }
    }

    fn update_constraint_velocity(&mut self, axis: Axis) {
        #[derive(Clone, Copy, Default, Debug)]
        struct IndirectMomentum {
            total_mass: Real,
            total_momentum: Real,
            visited: VisitedState,
        }

        #[derive(Clone, Copy, Default, Debug)]
        enum VisitedState {
            #[default]
            Searching,
            Finishd,
        }

        fn get_momentum_info(
            entities: &SlotMap<EntityKey, Entity>,
            axis: Axis,
            collision_constraints: &SecondaryMap<EntityKey, [ConstraintSet; 2]>,
            stack: &mut Vec<EntityKey>,
            mut side: impl FnMut(&ConstraintSet) -> &[Constraint],
        ) -> SecondaryMap<EntityKey, IndirectMomentum> {
            stack.clear();
            stack.extend(collision_constraints.keys());

            let mut indirect_momentum =
                SecondaryMap::<EntityKey, IndirectMomentum>::with_capacity(entities.capacity());
            while let Some(&key) = stack.last() {
                match indirect_momentum.get_mut(key) {
                    None => {
                        indirect_momentum.insert(key, IndirectMomentum::default());

                        if collision_constraints.contains_key(key) {
                            for &Constraint { target, .. } in
                                side(&collision_constraints[key][axis.parallel()])
                            {
                                if !indirect_momentum.contains_key(target) {
                                    stack.push(target);
                                }
                            }
                        }
                    }
                    Some(
                        &mut mut momentum_info @ IndirectMomentum {
                            visited: VisitedState::Searching,
                            ..
                        },
                    ) => {
                        if let Some(entity) = entities.get(key)
                            && entity.kind != EntityKind::Static
                            && collision_constraints.contains_key(key)
                        {
                            for &Constraint { target, .. } in
                                side(&collision_constraints[key][axis.parallel()])
                            {
                                if let Some(
                                    target_momentum @ IndirectMomentum {
                                        visited: VisitedState::Finishd,
                                        ..
                                    },
                                ) = indirect_momentum.get(target)
                                {
                                    let Some(target_entity) = entities.get(target) else {
                                        continue;
                                    };

                                    momentum_info.total_mass +=
                                        target_momentum.total_mass + target_entity.effective_mass();
                                    momentum_info.total_momentum += target_momentum.total_momentum
                                        + target_entity.momentum()[axis.parallel()];
                                }
                            }
                        }

                        momentum_info.visited = VisitedState::Finishd;

                        indirect_momentum[key] = momentum_info;
                        stack.pop();
                    }
                    Some(IndirectMomentum {
                        visited: VisitedState::Finishd,
                        ..
                    }) => {
                        stack.pop();
                    }
                }
            }
            indirect_momentum
        }

        self.update_collision_constraints(axis);

        let mut stack = Vec::new();

        let indirect_momentum_below = get_momentum_info(
            &self.entities,
            axis,
            &self.collision_constraints,
            &mut stack,
            |constraint_set| &constraint_set.keep_greater,
        );
        let indirect_momentum_above = get_momentum_info(
            &self.entities,
            axis,
            &self.collision_constraints,
            &mut stack,
            |constraint_set| &constraint_set.keep_less,
        );

        for (key, entity) in &mut self.entities {
            let Some(&below) = indirect_momentum_below.get(key) else {
                continue;
            };
            let above = indirect_momentum_above[key];

            let total_mass = entity.effective_mass() + below.total_mass + above.total_mass;

            if total_mass.is_finite() {
                let total_momentum = entity.momentum()[axis.parallel()]
                    + below.total_momentum
                    + above.total_momentum;

                entity.velocity[axis.parallel()] = total_momentum / total_mass;
            } else {
                entity.velocity[axis.parallel()] = 0.0;
            }
        }
    }

    pub fn update_collision_constraints(&mut self, axis: Axis) {
        for key in self.entities.keys() {
            let keep_greater = list_constraints(
                [&self.user_constraints, &self.intersection_constraints],
                key,
                axis,
                |constraint_set| &constraint_set.keep_greater,
            );
            let keep_less = list_constraints(
                [&self.user_constraints, &self.intersection_constraints],
                key,
                axis,
                |constraint_set| &constraint_set.keep_less,
            );
            let entity = &self.entities[key];

            let constraint_set = ConstraintSet {
                keep_greater: keep_greater
                    .filter(|&Constraint { target, offset }| {
                        entity.next_position[axis.parallel()]
                            - self.entities[target].next_position[axis.parallel()]
                            < offset + PREDICTIVE_COLLISION_EPSILON
                    })
                    .collect(),
                keep_less: keep_less
                    .filter(|&Constraint { target, offset }| {
                        entity.next_position[axis.parallel()]
                            - self.entities[target].next_position[axis.parallel()]
                            > offset - PREDICTIVE_COLLISION_EPSILON
                    })
                    .collect(),
            };

            if !self.collision_constraints.contains_key(key) {
                self.collision_constraints.insert(key, Default::default());
            }
            self.collision_constraints[key][axis.parallel()] = constraint_set;
        }
    }

    pub fn update_constraint_positions(&mut self, axis: Axis) {
        #[derive(Clone, Copy, Default, Debug)]
        enum VisitedState {
            #[default]
            Searching,
            Finishd,
        }

        let mut visited =
            SecondaryMap::<EntityKey, VisitedState>::with_capacity(self.entities.capacity());
        let mut stack = self.indirect_constraints.keys().collect::<Vec<_>>();

        while let Some(&key) = stack.last() {
            match visited.get(key) {
                None => {
                    let source_position = self.entities[key].position[axis.parallel()];

                    for &Constraint { target, offset } in
                        &self.indirect_constraints[key][axis.parallel()].keep_greater
                    {
                        if source_position - self.entities[target].position[axis.parallel()]
                            < offset
                            && !visited.contains_key(target)
                        {
                            stack.push(target);
                        }
                    }

                    visited.insert(key, VisitedState::Searching);
                }
                Some(VisitedState::Searching) => {
                    for &constraint in &self.indirect_constraints[key][axis.parallel()].keep_greater
                    {
                        Self::solve_greater_than_constraint_position(
                            &mut self.entities,
                            axis,
                            key,
                            constraint,
                        );
                    }

                    visited[key] = VisitedState::Finishd;
                }
                Some(VisitedState::Finishd) => {
                    stack.pop();
                }
            }
        }
    }

    fn solve_greater_than_constraint_position(
        entities: &mut SlotMap<EntityKey, Entity>,
        axis: Axis,
        source: EntityKey,
        Constraint { target, offset }: Constraint,
    ) {
        assert_ne!(target, source);

        let [positive_side, negative_side] = entities
            .get_disjoint_mut([source, target])
            .expect("Source and target should be valid and disjoint");

        let next_offset = positive_side.next_position[axis.parallel()]
            - negative_side.next_position[axis.parallel()];

        if next_offset >= offset {
            return;
        }

        let intersection_distance = offset - next_offset;

        let positive_side_mass = positive_side.effective_mass();
        let negative_side_mass = negative_side.effective_mass();

        let total_inverse_mass = 1.0 / negative_side_mass + 1.0 / positive_side_mass;

        if total_inverse_mass < Real::EPSILON {
            return;
        }

        let positive_side_proportion = 1.0 / positive_side_mass / total_inverse_mass;
        let negative_side_proportion = 1.0 / negative_side_mass / total_inverse_mass;

        positive_side.next_position[axis.parallel()] +=
            positive_side_proportion * intersection_distance;
        negative_side.next_position[axis.parallel()] +=
            negative_side_proportion * -intersection_distance;
    }

    // pub fn iterate_axis(&mut self, axis: usize) {
    //     for (positive_side_key, constraint_sets) in &self.indirect_constraints {
    //         let constraint_set = &constraint_sets[axis];
    //
    //         for &constraint in &constraint_set.keep_greater {
    //             let Some(([negative_nudge, positive_nudge], new_velocity)) =
    //                 Self::check_constraint_greater(
    //                     &self.entities,
    //                     positive_side_key,
    //                     constraint,
    //                     axis,
    //                 )
    //             else {
    //                 continue;
    //             };
    //
    //             let negative_side_key = constraint.target;
    //
    //             let [negative_side, positive_side] = self
    //                 .entities
    //                 .get_disjoint_mut([negative_side_key, positive_side_key])
    //                 .expect("Constraint source and target should be valid and disjoint");
    //
    //             negative_side.next_position[axis] += negative_nudge;
    //             positive_side.next_position[axis] += positive_nudge;
    //
    //             negative_side.velocity[axis] = new_velocity;
    //             positive_side.velocity[axis] = new_velocity;
    //         }
    //     }
    // }
    //
    // #[must_use]
    // fn check_constraint_less(
    //     entities: &SlotMap<EntityKey, Entity>,
    //     source: EntityKey,
    //     constraint: Constraint,
    //     axis: usize,
    // ) -> Option<([Real; 2], Real)> {
    //     Self::check_constraint_greater(
    //         entities,
    //         constraint.target,
    //         constraint.inverse(source),
    //         axis,
    //     )
    // }
    //
    // #[must_use]
    // fn check_constraint_greater(
    //     entities: &SlotMap<EntityKey, Entity>,
    //     source: EntityKey,
    //     constraint: Constraint,
    //     axis: usize,
    // ) -> Option<([Real; 2], Real)> {
    //     let positive_side_key = source;
    //     let negative_side_key = constraint.target;
    //     let minimum_offset = constraint.offset;
    //
    //     assert_ne!(negative_side_key, positive_side_key);
    //
    //     let negative_side = &entities[negative_side_key];
    //     let positive_side = &entities[positive_side_key];
    //
    //     let next_offset = positive_side.next_position[axis] - negative_side.next_position[axis];
    //
    //     if next_offset >= minimum_offset {
    //         return None;
    //     }
    //
    //     let intersection_distance = minimum_offset - next_offset;
    //
    //     let negative_side_mass = negative_side.effective_mass();
    //     let positive_side_mass = positive_side.effective_mass();
    //
    //     let total_inverse_mass = 1.0 / negative_side_mass + 1.0 / positive_side_mass;
    //
    //     if total_inverse_mass < Real::EPSILON {
    //         return None;
    //     }
    //
    //     let negative_side_proportion = 1.0 / negative_side_mass / total_inverse_mass;
    //     let positive_side_proportion = 1.0 / positive_side_mass / total_inverse_mass;
    //
    //     let total_momentum = negative_side_mass * negative_side.velocity[axis]
    //         + positive_side_mass * positive_side.velocity[axis];
    //
    //     let new_velocity = total_momentum / (negative_side_mass + positive_side_mass);
    //
    //     Some((
    //         [
    //             negative_side_proportion * -intersection_distance,
    //             positive_side_proportion * intersection_distance,
    //         ],
    //         if new_velocity.is_finite() {
    //             new_velocity
    //         } else {
    //             0.0
    //         },
    //     ))
    // }

    pub fn update_chunk_occupants(&mut self, axis: Option<Axis>) {
        for (_, chunk) in &mut self.chunks {
            chunk.clear();
        }

        let bounds = |entity: &Entity| {
            if let Some(axis) = axis {
                // Adding the padding here would result in double-applying it.
                entity.predicted_swept_volume(axis, 0.0)
            } else {
                entity.world_bounding_box()
            }
        };

        for (key, entity) in &self.entities {
            for index in bounds(entity)
                .into_tiles_inclusive(CHUNK_SIZE_PIXELS)
                .indices()
            {
                let chunk = &mut self.chunks[index];

                let occupants = match entity.kind {
                    EntityKind::Static => &mut chunk.static_occupants,
                    EntityKind::Dynamic => &mut chunk.dynamic_occupants,
                };

                occupants.push(key);
            }
        }
    }

    /// PERFORMANCE: This is the most expensive operation by almost an order of magnitude
    pub fn update_intersection_constraints(&mut self, axis: Axis) {
        let mut scratch_space =
            SecondaryMap::<EntityKey, ()>::with_capacity(self.entities.capacity());

        for (_, constraint_sets) in &mut self.intersection_constraints {
            let constraint_set = &mut constraint_sets[axis.parallel()];

            constraint_set.keep_less.clear();
            constraint_set.keep_greater.clear();
        }

        for (self_key, entity) in &self.entities {
            if entity.kind == EntityKind::Static {
                continue;
            }

            let swept_volume = entity.predicted_swept_volume(axis, ENTITY_COLLISION_CHECK_PADDING);

            for chunk_index in swept_volume
                .into_tiles_inclusive(CHUNK_SIZE_PIXELS)
                .indices()
            {
                let chunk = &self.chunks[chunk_index];
                scratch_space.extend(
                    chunk
                        .static_occupants
                        .iter()
                        .chain(&chunk.dynamic_occupants)
                        .map(|&key| (key, ())),
                );
            }

            scratch_space.remove(self_key);

            let mut collision_constraints = self
                .intersection_constraints
                .get(self_key)
                .map(|constraint_sets| &constraint_sets[axis.parallel()]);

            for (other_key, _) in scratch_space.drain() {
                if collision_constraints.is_none_or(|collision_constraints| {
                    !collision_constraints
                        .keep_less
                        .iter()
                        .any(|&Constraint { target, .. }| target == other_key)
                }) {
                    let collision = self.entities[other_key].cast_self_from_positive_to(
                        &self.tiles,
                        axis,
                        &self.entities[self_key],
                    );

                    if let Some(offset) = collision {
                        add_constraint(
                            &mut self.intersection_constraints,
                            other_key,
                            self_key,
                            offset,
                            Ordering::Greater,
                            axis,
                        );

                        collision_constraints =
                            Some(&self.intersection_constraints[self_key][axis.parallel()]);
                    }
                }

                if collision_constraints.is_none_or(|collision_constraints| {
                    !collision_constraints
                        .keep_greater
                        .iter()
                        .any(|&Constraint { target, .. }| target == other_key)
                }) {
                    let collision = self.entities[self_key].cast_self_from_positive_to(
                        &self.tiles,
                        axis,
                        &self.entities[other_key],
                    );

                    if let Some(offset) = collision {
                        add_constraint(
                            &mut self.intersection_constraints,
                            self_key,
                            other_key,
                            offset,
                            Ordering::Greater,
                            axis,
                        );

                        collision_constraints =
                            Some(&self.intersection_constraints[self_key][axis.parallel()]);
                    }
                }
            }
        }
    }

    pub fn update_indirect_constraints(&mut self, axis: Axis) {
        self.update_indirect_constraints_keep_greater(axis);

        let mut scratch_space = Vec::new();

        for key in self.entities.keys() {
            scratch_space.extend(list_constraints(
                [&self.indirect_constraints],
                key,
                axis,
                |constraint_sets| &constraint_sets.keep_greater,
            ));

            for constraint in scratch_space.drain(..) {
                self.indirect_constraints[constraint.target][axis.parallel()]
                    .keep_less
                    .push(constraint.inverse(key));
            }
        }
    }

    fn update_indirect_constraints_keep_greater(&mut self, axis: Axis) {
        #[derive(Clone, Copy, Debug)]
        enum VisitedState {
            Searching,
            Finished,
        }

        let mut visited =
            SecondaryMap::<EntityKey, VisitedState>::with_capacity(self.entities.capacity());

        let mut scratch_space =
            SecondaryMap::<EntityKey, f64>::with_capacity(self.entities.capacity());

        let mut stack = self.entities.keys().collect::<Vec<_>>();

        while let Some(&next_key) = stack.last() {
            match visited.get(next_key) {
                None => {
                    for Constraint { target, .. } in list_constraints(
                        [&self.user_constraints, &self.intersection_constraints],
                        next_key,
                        axis,
                        |constraint_sets| &constraint_sets.keep_greater,
                    ) {
                        if !visited.contains_key(target) {
                            stack.push(target);
                        }
                    }

                    visited.insert(next_key, VisitedState::Searching);
                }
                Some(VisitedState::Searching) => {
                    assert!(scratch_space.is_empty());

                    let mut insert = |constraint: Constraint| {
                        if let Some(old_offset) = scratch_space.get_mut(constraint.target) {
                            *old_offset = old_offset.max(constraint.offset);
                        } else {
                            scratch_space.insert(constraint.target, constraint.offset);
                        }
                    };

                    for constraint in list_constraints(
                        [&self.user_constraints, &self.intersection_constraints],
                        next_key,
                        axis,
                        |constraint_sets| &constraint_sets.keep_greater,
                    ) {
                        insert(constraint);

                        for mut indirect_constraint in list_constraints(
                            [&self.indirect_constraints],
                            constraint.target,
                            axis,
                            |constraint_sets| &constraint_sets.keep_greater,
                        ) {
                            if indirect_constraint.target == next_key {
                                continue;
                            }

                            indirect_constraint.offset += constraint.offset;
                            insert(indirect_constraint);
                        }
                    }

                    if let Some(constraints) = self.indirect_constraints.get_mut(next_key) {
                        constraints[axis.parallel()].keep_greater.clear();
                        constraints[axis.parallel()].keep_less.clear();
                    } else {
                        self.indirect_constraints
                            .insert(next_key, [const { ConstraintSet::new() }; 2]);
                    }

                    self.indirect_constraints[next_key][axis.parallel()]
                        .keep_greater
                        .extend(
                            scratch_space
                                .drain()
                                .map(|(target, offset)| Constraint { target, offset }),
                        );

                    visited[next_key] = VisitedState::Finished;
                }
                Some(VisitedState::Finished) => {
                    stack.pop();
                }
            }
        }
    }

    pub fn add_constraint(
        &mut self,
        source: EntityKey,
        target: EntityKey,
        offset: Real,
        direction: Ordering,
        axis: Axis,
    ) {
        add_constraint(
            &mut self.user_constraints,
            source,
            target,
            offset,
            direction,
            axis,
        );
    }

    pub fn remove_constraints(
        &mut self,
        source: EntityKey,
        target: EntityKey,
        direction: Ordering,
        axis: Axis,
    ) -> Option<usize> {
        remove_constraints(&mut self.user_constraints, source, target, direction, axis)
    }

    pub fn remove_entity(&mut self, key: EntityKey) -> Option<Entity> {
        if !self.entities.contains_key(key) {
            return None;
        }

        for constraint_sets in [
            &mut self.user_constraints,
            &mut self.intersection_constraints,
            &mut self.indirect_constraints,
        ] {
            if constraint_sets.contains_key(key) {
                for axis in [Axis::Horizontal, Axis::Vertical] {
                    let constraint_set = &constraint_sets[key][axis.parallel()];
                    let constraints = constraint_set
                        .keep_less
                        .iter()
                        .chain(&constraint_set.keep_greater)
                        .map(|&Constraint { target, .. }| target)
                        .collect::<Vec<_>>();

                    for target in constraints {
                        remove_constraints(constraint_sets, key, target, Ordering::Equal, axis);
                    }
                }
            }
        }

        Some(self.entities.remove(key).unwrap())
    }
}

pub fn list_constraints<const N: usize>(
    constraints: [&SecondaryMap<EntityKey, [ConstraintSet; 2]>; N],
    key: EntityKey,
    axis: Axis,
    mut side: impl FnMut(&ConstraintSet) -> &[Constraint],
) -> impl Iterator<Item = Constraint> {
    constraints
        .into_iter()
        .filter_map(move |constraints| constraints.get(key))
        .flat_map(move |constraint_sets| side(&constraint_sets[axis.parallel()]))
        .copied()
}

pub fn add_constraint(
    constraints: &mut SecondaryMap<EntityKey, [ConstraintSet; 2]>,
    source: EntityKey,
    target: EntityKey,
    offset: Real,
    direction: Ordering,
    axis: Axis,
) {
    let constraint = Constraint { target, offset };
    let inverse = constraint.inverse(source);

    if !constraints.contains_key(source) {
        constraints.insert(source, [const { ConstraintSet::new() }; 2]);
    }

    if !constraints.contains_key(target) {
        constraints.insert(target, [const { ConstraintSet::new() }; 2]);
    }

    if direction.is_ge() {
        constraints[source][axis.parallel()]
            .keep_greater
            .push(constraint);
        constraints[target][axis.parallel()].keep_less.push(inverse);
    }

    if direction.is_le() {
        constraints[source][axis.parallel()]
            .keep_less
            .push(constraint);
        constraints[target][axis.parallel()]
            .keep_greater
            .push(inverse);
    }
}

pub fn remove_constraints(
    constraints: &mut SecondaryMap<EntityKey, [ConstraintSet; 2]>,
    source: EntityKey,
    target: EntityKey,
    direction: Ordering,
    axis: Axis,
) -> Option<usize> {
    let mut num_removed = 0;

    let mut check = |constraint: &Constraint, target: EntityKey| {
        let keep = constraint.target != target;

        if !keep {
            num_removed += 1;
        }

        keep
    };

    let Some([source_constraints, target_constraints]) =
        constraints.get_disjoint_mut([source, target])
    else {
        return None;
    };

    if direction.is_ge() {
        source_constraints[axis.parallel()]
            .keep_greater
            .retain(|constraint| check(constraint, target));
        target_constraints[axis.parallel()]
            .keep_less
            .retain(|constraint| check(constraint, source));
    }

    if direction.is_le() {
        source_constraints[axis.parallel()]
            .keep_less
            .retain(|constraint| check(constraint, target));
        target_constraints[axis.parallel()]
            .keep_greater
            .retain(|constraint| check(constraint, source));
    }

    Some(num_removed)
}

#[derive(Clone, Debug)]
pub struct Chunk {
    pub static_occupants: Vec<EntityKey>,
    pub dynamic_occupants: Vec<EntityKey>,
}

impl Default for Chunk {
    fn default() -> Self {
        Self::new()
    }
}

impl Empty for Chunk {
    fn empty() -> &'static Self {
        const { &Self::new() }
    }

    fn is_empty(&self) -> bool {
        self.static_occupants.is_empty() && self.dynamic_occupants.is_empty()
    }
}

impl Chunk {
    pub const fn new() -> Self {
        Self {
            static_occupants: Vec::new(),
            dynamic_occupants: Vec::new(),
        }
    }

    pub fn clear(&mut self) {
        self.static_occupants.clear();
        self.dynamic_occupants.clear();
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Axis {
    Horizontal = 0,
    Vertical = 1,
}

impl Axis {
    pub fn parallel(self) -> usize {
        self as usize
    }

    pub fn perpendicular(self) -> usize {
        1 - self as usize
    }
}

#[derive(Clone, Debug)]
pub struct Entity {
    pub tiles: MultiTileGrid<EntityTileData, EntityTileShape>,

    pub kind: EntityKind,

    /// Units = pixels
    pub next_position: Point2<Real>,
    /// Units = pixels
    pub position: Point2<Real>,

    /// Units = meters/second
    pub velocity: Vector2<Real>,

    /// Units = newtons
    pub force: Vector2<Real>,
    /// Units = kilograms
    pub mass: Real,
}

new_key_type! {
    pub struct EntityKey;
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum EntityKind {
    Static,
    Dynamic,
}

impl Entity {
    pub fn new(kind: EntityKind, position: Point2<Real>, mass: Real) -> Self {
        Self {
            tiles: MultiTileGrid::default(),

            kind,

            next_position: position,

            position,
            velocity: vector![0.0, 0.0],

            force: vector![0.0, 0.0],
            mass,
        }
    }

    pub fn step_before(&mut self) {}

    pub fn step_after(&mut self) {
        self.velocity += self.acceleration() * UPDATE_DT;
    }

    pub fn time_until_collision(&self, axis: usize, offset: Real, other: &Entity) -> Real {
        let relative_position =
            (offset + self.position[axis] - other.position[axis]) / PIXELS_PER_METER;
        let relative_velocity = self.velocity[axis] - other.velocity[axis];
        let relative_acceleration = self.acceleration()[axis] - other.acceleration()[axis];

        // Solution to:
        // relative_position + relative_velocity * t + 0.5 * relative_acceleration * t^2
        let solution = (-relative_velocity
            + Real::sqrt(
                relative_velocity.powi(2) - 2.0 * relative_acceleration * relative_position,
            ))
            / relative_acceleration;

        if solution.is_finite() {
            solution
        } else {
            Real::INFINITY
        }
    }

    pub fn cast_self_from_positive_to(
        &self,
        tiles: &TileKindSet,
        axis: Axis,
        other: &Entity,
    ) -> Option<Real> {
        let self_bounds = self.world_bounding_box();
        let other_bounds = other.world_bounding_box();

        // other should be directly in the negative direction
        if self_bounds.min[axis.perpendicular()] >= other_bounds.max[axis.perpendicular()]
            || other_bounds.min[axis.perpendicular()] >= self_bounds.max[axis.perpendicular()]
            || self_bounds.max[axis.parallel()] <= other_bounds.min[axis.parallel()]
        {
            return None;
        }

        let mut other_bounds_in_self = self.world_bounding_box_to_local(other.world_bounding_box());
        other_bounds_in_self.max[axis.parallel()] = self.local_bounding_box().max[axis.parallel()];
        let mut other_bounds_in_self = other_bounds_in_self
            .into_tiles_inclusive(TILE_SIZE_PIXELS)
            .intersection(&self.tiles.bounds())?;

        let mut self_bounds_in_other =
            other.world_bounding_box_to_local(self.tile_rect_to_world(other_bounds_in_self));
        self_bounds_in_other.min[axis.parallel()] = other.local_bounding_box().min[axis.parallel()];
        let mut self_bounds_in_other = self_bounds_in_other.into_tiles_inclusive(TILE_SIZE_PIXELS);

        let height = other_bounds_in_self.size[axis.parallel()];
        other_bounds_in_self.size[axis.parallel()] = 1;

        self_bounds_in_other.origin[axis.parallel()] +=
            self_bounds_in_other.size[axis.parallel()] as isize - 1;
        self_bounds_in_other.size[axis.parallel()] = 1;

        for _ in 0..height {
            let result = other.cast_bounds_from_positive_to_self(
                tiles,
                axis,
                self,
                self_bounds_in_other,
                other_bounds_in_self,
            );

            if result.is_some() {
                return result;
            }

            other_bounds_in_self.origin[axis.parallel()] += 1;
            self_bounds_in_other.origin[axis.parallel()] += 1;
        }

        None
    }

    /// Treats `self_bounds_start` and `other_bounds` as though `size[axis] == 1`
    pub fn cast_bounds_from_positive_to_self(
        &self,
        tiles: &TileKindSet,
        axis: Axis,
        other: &Entity,
        mut self_bounds_start: TileRect,
        other_bounds: TileRect,
    ) -> Option<Real> {
        self_bounds_start.origin[axis.parallel()] = self_bounds_start.origin[axis.parallel()]
            .min(self.tiles.bounds().max_corner()[axis.parallel()] - 1);

        let other_width = other_bounds.size[axis.perpendicular()];
        let self_width = self_bounds_start.size[axis.perpendicular()];

        let exact = self_width == other_width;

        let height = self_bounds_start.origin[axis.parallel()]
            - self.tiles.bounds().origin[axis.parallel()]
            + 1;
        let height = usize::try_from(height).ok()?;

        for _ in 0..height {
            let mut column_result = None;

            for i in 0..other_width {
                let mut other_index = other_bounds.origin;
                other_index[axis.perpendicular()] += i as isize;

                if other.tiles.get_tile(other_index).is_none() {
                    continue;
                }

                let mut self_index = self_bounds_start.origin;
                self_index[axis.perpendicular()] += i as isize;

                for _ in 0..if exact { 1 } else { 2 } {
                    let result = self.check_tiles_for_collision_from_positive(
                        tiles,
                        axis,
                        other,
                        self_index,
                        other_index,
                    );

                    if let Some(result) = result {
                        if column_result.is_none_or(|column_result| result > column_result) {
                            column_result = Some(result);
                        }
                    }

                    self_index[axis.perpendicular()] += 1;
                }
            }

            if column_result.is_some() {
                return column_result;
            }

            self_bounds_start.origin[axis.parallel()] -= 1;
        }

        None
    }

    pub fn check_tiles_for_collision_from_positive(
        &self,
        tiles: &TileKindSet,
        axis: Axis,
        other: &Entity,
        self_index: TileIndex,
        other_index: TileIndex,
    ) -> Option<Real> {
        let self_tile = self.tiles.get_tile(self_index)?;
        let self_tile_kind = tiles.inner.get(self_tile.shape.kind)?;
        let self_tile_collider = &self_tile_kind.colliders[self_tile.shape.direction as usize];

        let other_tile = self.tiles.get_tile(other_index)?;
        let other_tile_kind = tiles.inner.get(other_tile.shape.kind)?;
        let other_tile_collider = &other_tile_kind.colliders[other_tile.shape.direction as usize];

        let self_tile_local_position = (self_tile.origin + self_tile.shape.shape.offset())
            .map(|x| x as Real)
            * TILE_SIZE_PIXELS;

        let other_tile_local_position = (other_tile.origin + other_tile.shape.shape.offset())
            .map(|x| x as Real)
            * TILE_SIZE_PIXELS;

        let offset = other.local_point_to_world(other_tile_local_position)
            - self.local_point_to_world(self_tile_local_position);

        let result =
            self_tile_collider.check_for_collision_from_positive(axis, other_tile_collider, offset);

        result.map(|collider_offset| {
            collider_offset + self_tile_local_position[axis.parallel()]
                - other_tile_local_position[axis.parallel()]
        })
    }

    pub fn world_bounding_box(&self) -> BoundingBox {
        self.local_bounding_box_to_world(self.local_bounding_box())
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

    pub fn tile_rect_to_world(&self, tile_bounds: TileRect) -> BoundingBox {
        self.local_bounding_box_to_world(self.tile_rect_to_local(tile_bounds))
    }

    pub fn world_bounding_box_to_local(&self, bounding_box: BoundingBox) -> BoundingBox {
        bounding_box.map_corners_unchecked(|corner| self.world_point_to_local(corner))
    }

    pub fn local_bounding_box_to_world(&self, bounding_box: BoundingBox) -> BoundingBox {
        bounding_box.map_corners_unchecked(|corner| self.local_point_to_world(corner))
    }

    pub fn world_point_to_local(&self, point: Point2<Real>) -> Point2<Real> {
        point - self.position.coords
    }

    pub fn local_point_to_world(&self, point: Point2<Real>) -> Point2<Real> {
        point + self.position.coords
    }

    pub fn effective_mass(&self) -> Real {
        match self.kind {
            EntityKind::Static => Real::INFINITY,
            EntityKind::Dynamic => self.mass,
        }
    }

    pub fn momentum(&self) -> Vector2<Real> {
        match self.kind {
            EntityKind::Static => vector![0.0, 0.0],
            EntityKind::Dynamic => self.velocity * self.mass,
        }
    }

    pub fn acceleration(&self) -> Vector2<Real> {
        match self.kind {
            EntityKind::Static => vector![0.0, 0.0],
            EntityKind::Dynamic => self.force / self.mass + GRAVITY,
        }
    }

    pub fn predicted_displacement(&self) -> Vector2<Real> {
        match self.kind {
            EntityKind::Static => vector![0.0, 0.0],
            EntityKind::Dynamic => {
                let acceleration = self.acceleration();

                let displacement_meters =
                    self.velocity * UPDATE_DT + 0.5 * acceleration * UPDATE_DT.powi(2);

                displacement_meters * PIXELS_PER_METER
            }
        }
    }

    pub fn predicted_swept_volume(&self, axis: Axis, padding: Real) -> BoundingBox {
        self.world_bounding_box()
            .expand_by(axis, self.predicted_displacement()[axis.parallel()])
            .expand_by(axis, padding)
            .expand_by(axis, -padding)
    }

    pub fn draw(&self, tiles: &TileKindSet) {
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
            let world_origin = self.position + origin.coords.map(|x| x as Real) * TILE_SIZE_PIXELS;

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

            let collider = &kind.colliders[*direction as usize];

            for (i, bounding_box) in collider.bounding_boxes.iter().enumerate() {
                let min_corner = bounding_box.min + world_origin.coords;
                let size = bounding_box.size();
                let t = (i % 4) as f32 / 4.0;
                let color = match self.kind {
                    EntityKind::Dynamic => Color::new(1.0 - t, 0.0, 1.0, 1.0),
                    EntityKind::Static => Color::new(0.0, 1.0 - t, 1.0, 1.0),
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

    pub fn draw_velocity_info(&self) {
        macroquad::shapes::draw_circle(
            self.position.x as f32,
            self.position.y as f32,
            1.0,
            Color::new(0.0, 1.0, 0.0, 1.0),
        );

        macroquad::shapes::draw_line(
            self.position.x as f32,
            self.position.y as f32,
            self.position.x as f32 + self.velocity.x as f32,
            self.position.y as f32 + self.velocity.y as f32,
            1.0,
            Color::new(0.0, 1.0, 0.0, 1.0),
        );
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

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TileMaterial {
    Copper,
    Brass,
    ElectrumTransition,
    Electrum,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TileDirection {
    Default = 0,
    CounterClockwise,
    Flipped,
    Clockwise,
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
    pub colliders: [TileCollider; 4],
}

new_small_key_type! {
    pub struct TileKindKey(u16);
}

impl TileKind {
    pub fn new(shape: TileShapeKind, mut collider: TileCollider) -> Self {
        let mut shape_acc = shape;

        Self {
            shape,
            colliders: std::array::from_fn(|_| {
                let new_collider = collider.rotate_counter_clockwise(shape_acc.pixel_bounds());
                shape_acc = shape_acc.rotate_counter_clockwise();
                let old_collider = std::mem::replace(&mut collider, new_collider);

                old_collider
            }),
        }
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
pub struct TileCollider {
    pub bounding_boxes: Vec<BoundingBox>,
}

impl TileCollider {
    pub const fn new() -> Self {
        Self {
            bounding_boxes: Vec::new(),
        }
    }

    pub fn rotate_counter_clockwise(&self, bounds: BoundingBox) -> Self {
        TileCollider {
            bounding_boxes: self
                .bounding_boxes
                .iter()
                .map(|bounding_box| bounding_box.rotate_counter_clockwise_within(bounds))
                .collect(),
        }
    }

    pub fn check_for_collision_from_positive(
        &self,
        axis: Axis,
        other: &TileCollider,
        offset: Vector2<Real>,
    ) -> Option<Real> {
        let mut result = None;

        for self_rect in &self.bounding_boxes {
            for other_rect in &other.bounding_boxes {
                if self_rect.max[axis.perpendicular()] - PERPENDICULAR_TILE_COLLISION_EPSILON
                    > other_rect.min[axis.perpendicular()] + offset[axis.perpendicular()]
                    && other_rect.max[axis.perpendicular()] + offset[axis.perpendicular()]
                        - PERPENDICULAR_TILE_COLLISION_EPSILON
                        > self_rect.min[axis.perpendicular()]
                    && other_rect.min[axis.parallel()]
                        + offset[axis.parallel()]
                        + PARALLEL_TILE_COLLISION_EPSILON
                        > self_rect.max[axis.parallel()]
                {
                    let offset = self_rect.max[axis.parallel()] - other_rect.min[axis.parallel()]
                        + COLLISION_INTERSECTION_EPSILON;
                    if result.is_none_or(|result| offset > result) {
                        result = Some(offset);
                    }
                }
            }
        }

        result
    }
}

impl Default for TileCollider {
    fn default() -> Self {
        Self::new()
    }
}

impl Empty for TileCollider {
    fn empty() -> &'static Self {
        const { &Self::new() }
    }

    fn is_empty(&self) -> bool {
        self.bounding_boxes.is_empty()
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

    pub fn expand_by(&self, axis: Axis, translation: Real) -> Self {
        let mut result = *self;

        if translation > 0.0 {
            result.max[axis.parallel()] += translation;
        } else {
            result.min[axis.parallel()] += translation;
        }

        result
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
