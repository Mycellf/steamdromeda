use macroquad::input::{KeyCode, MouseButton};
use miscellaneous_grids::{TileIndex, tile_grid::TileGrid};
use nalgebra::{Point2, Vector2, point, vector};
use rapier2d_f64::{parry::shape::Cuboid, prelude::PrismaticJointBuilder};

use crate::physics::{
    PIXELS_PER_METER, Physics, TILE_SIZE_PIXELS,
    entity::{
        Entity, EntityKind,
        tile::{EntityTileData, TileDirection, TileKind, TileKindKey, TileMaterial, TileShapeKind},
    },
};

pub struct World {
    pub physics: Physics,
    pub paused: bool,
}

impl World {
    pub fn new() -> Self {
        let mut physics = Physics::new();

        let hull = physics.tiles.inner.insert(TileKind::new(
            TileShapeKind::Rect1x1,
            vec![(
                point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS] / 2.0,
                Cuboid::new(vector![TILE_SIZE_PIXELS / 2.0, TILE_SIZE_PIXELS / 2.0].into()),
            )],
            TileGrid::default(),
        ));

        let big_hull = physics.tiles.inner.insert(TileKind::new(
            TileShapeKind::Rect2x1,
            vec![(
                point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS / 2.0],
                Cuboid::new(vector![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS / 2.0].into()),
            )],
            TileGrid::default(),
        ));

        let straight_pipe = physics.tiles.inner.insert(TileKind::new(
            TileShapeKind::Rect1x1,
            vec![(
                point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS] / 2.0,
                Cuboid::new(vector![TILE_SIZE_PIXELS / 2.0, TILE_SIZE_PIXELS / 4.0].into()),
            )],
            TileGrid::default(),
        ));

        let corner_pipe = physics.tiles.inner.insert(TileKind::new(
            TileShapeKind::Rect1x1,
            vec![
                (
                    point![TILE_SIZE_PIXELS + 3.0, TILE_SIZE_PIXELS] / 2.0,
                    Cuboid::new(
                        vector![TILE_SIZE_PIXELS / 2.0 - 1.5, TILE_SIZE_PIXELS / 4.0].into(),
                    ),
                ),
                (
                    point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS + 3.0] / 2.0,
                    Cuboid::new(
                        vector![TILE_SIZE_PIXELS / 4.0, TILE_SIZE_PIXELS / 2.0 - 1.5].into(),
                    ),
                ),
            ],
            TileGrid::default(),
        ));

        let mut insert_entity =
            |kind, position, mass, extra: &[(TileIndex, TileKindKey, TileDirection)]| {
                let mut entity = Entity::new(&mut physics.rapier, kind, position, mass);

                for (position, kind, direction) in [
                    (point![0, 0], hull, TileDirection::Default),
                    (point![1, 0], hull, TileDirection::Default),
                    (point![1, 1], hull, TileDirection::Default),
                    (point![3, 1], hull, TileDirection::Default),
                    (point![2, 0], big_hull, TileDirection::CounterClockwise),
                    (point![0, 1], straight_pipe, TileDirection::Default),
                    (point![-1, 1], straight_pipe, TileDirection::Default),
                    (point![-2, 1], corner_pipe, TileDirection::Clockwise),
                    (point![-2, 0], corner_pipe, TileDirection::Default),
                    (point![-1, 0], straight_pipe, TileDirection::Default),
                ]
                .into_iter()
                .chain(extra.iter().copied())
                {
                    entity.tiles.insert_tile_overwriting(
                        position,
                        EntityTileData {
                            temperature: 0,
                            material: TileMaterial::Copper,
                            animation_state: 0,
                            collider_start: 0,
                        },
                        physics.tiles.get_tile_shape(kind, direction).unwrap(),
                    );
                }

                entity.tiles.shrink_to_fit();

                entity.update_colliders(&mut physics.rapier, &physics.tiles);

                physics.entities.insert(entity)
            };

        insert_entity(EntityKind::Fixed, point![-16.0, 96.0], 1.0, &[]);
        for i in 0..5 {
            insert_entity(
                EntityKind::Dynamic,
                point![-36.0, 64.0 - i as f64 * 16.0],
                1.0,
                &[],
            );
        }

        for i in 0..5 {
            insert_entity(
                EntityKind::Dynamic,
                point![36.0, 66.0 - i as f64 * 16.0],
                1.0,
                &[],
            );
        }

        let key_a = insert_entity(EntityKind::Dynamic, point![-68.0, -128.0], 1.0, &[]);

        let key_b = insert_entity(
            EntityKind::Dynamic,
            point![-8.0, -128.0],
            1.0,
            &[
                (point![3, 1], big_hull, TileDirection::Default),
                (point![5, 1], big_hull, TileDirection::Default),
                (point![7, 1], big_hull, TileDirection::Default),
            ],
        );
        physics.rapier.rigid_bodies[physics.entities[key_b].rigid_body]
            .add_force(vector![0.0, 512.0 * PIXELS_PER_METER].into(), true);

        physics.rapier.impulse_joints.insert(
            physics.entities[key_a].rigid_body,
            physics.entities[key_b].rigid_body,
            PrismaticJointBuilder::new(vector![1.0, 0.0].into())
                .local_anchor1(point![0.0, 0.0].into())
                .local_anchor2(point![0.0, 0.0].into()),
            true,
        );

        Self {
            physics,
            paused: false,
        }
    }

    pub fn update(&mut self) {
        if !self.paused {
            let start = std::time::Instant::now();
            self.physics.step();
            println!("{:?}", start.elapsed());
        }
    }

    pub fn draw(&mut self) {
        for (_, entity) in &self.physics.entities {
            entity.draw(&self.physics.rapier, &self.physics.tiles);
        }
    }

    pub fn text_input(&mut self, _input: char) {}

    pub fn key_down(&mut self, input: KeyCode) {
        match input {
            KeyCode::R => {
                let paused = self.paused;
                *self = World::new();
                self.paused = paused;
            }
            KeyCode::P => {
                if macroquad::input::is_key_down(KeyCode::LeftShift) {
                    self.paused = true;
                    self.physics.step();
                } else {
                    self.paused ^= true;
                }
            }
            _ => (),
        }
    }

    pub fn key_up(&mut self, _input: KeyCode) {}

    pub fn mouse_down(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_up(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_moved(&mut self, _position: Point2<f64>, _delta: Vector2<f64>) {}
}
