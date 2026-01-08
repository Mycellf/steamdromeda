use std::cmp::Ordering;

use macroquad::input::{KeyCode, MouseButton};
use nalgebra::{Point2, Vector2, point, vector};

use crate::physics::{
    Axis, BoundingBox, Entity, EntityKey, EntityKind, EntityTileData, Physics, TILE_SIZE_PIXELS,
    TileCollider, TileDirection, TileKind, TileMaterial, TileShapeKind,
};

pub struct World {
    pub physics: Physics,
    pub key_a: EntityKey,
    pub key_b: EntityKey,
    pub paused: bool,
}

impl World {
    pub fn new() -> Self {
        let mut physics = Physics::new();

        let hull = physics.tiles.inner.insert(TileKind::new(
            TileShapeKind::Rect1x1,
            TileCollider {
                bounding_boxes: vec![BoundingBox {
                    min: point![0.0, 0.0],
                    max: point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS],
                }],
            },
        ));

        let big_hull = physics.tiles.inner.insert(TileKind::new(
            TileShapeKind::Rect2x1,
            TileCollider {
                bounding_boxes: vec![BoundingBox {
                    min: point![0.0, 0.0],
                    max: point![TILE_SIZE_PIXELS * 2.0, TILE_SIZE_PIXELS],
                }],
            },
        ));

        let straight_pipe = physics.tiles.inner.insert(TileKind::new(
            TileShapeKind::Rect1x1,
            TileCollider {
                bounding_boxes: vec![BoundingBox {
                    min: point![0.0, 2.0],
                    max: point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS - 2.0],
                }],
            },
        ));

        let curved_pipe = physics.tiles.inner.insert(TileKind::new(
            TileShapeKind::Rect1x1,
            TileCollider {
                bounding_boxes: vec![
                    BoundingBox {
                        min: point![2.0, 2.0],
                        max: point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS - 2.0],
                    },
                    BoundingBox {
                        min: point![2.0, TILE_SIZE_PIXELS - 2.0],
                        max: point![TILE_SIZE_PIXELS - 2.0, TILE_SIZE_PIXELS],
                    },
                ],
            },
        ));

        let mut entity = Entity::new(EntityKind::Dynamic, point![0.0, 0.0], 1.0);

        for (position, kind, direction) in [
            (point![0, 0], hull, TileDirection::Default),
            (point![1, 0], hull, TileDirection::Default),
            (point![1, 1], hull, TileDirection::Default),
            (point![3, 1], hull, TileDirection::Default),
            (point![2, 0], big_hull, TileDirection::CounterClockwise),
            (point![0, 1], straight_pipe, TileDirection::Default),
            (point![-1, 1], straight_pipe, TileDirection::Default),
            (point![-2, 1], curved_pipe, TileDirection::Clockwise),
            (point![-2, 0], curved_pipe, TileDirection::Default),
            (point![-1, 0], straight_pipe, TileDirection::Default),
        ] {
            entity
                .tiles
                .insert_tile(
                    position,
                    EntityTileData {
                        temperature: 0,
                        material: TileMaterial::Copper,
                        animation_frame: 0,
                    },
                    physics.tiles.get_tile_shape(kind, direction).unwrap(),
                )
                .unwrap();
        }

        entity.tiles.shrink_to_fit();

        entity.kind = EntityKind::Static;
        entity.position = point![-16.0, -96.0];
        physics.entities.insert(entity.clone());

        entity.kind = EntityKind::Dynamic;
        for i in 0..5 {
            entity.position = point![-36.0, -(64.0 - i as f64 * 16.0)];
            physics.entities.insert(entity.clone());
        }

        for i in 0..5 {
            entity.position = point![36.0, -(64.0 - i as f64 * 16.0)];
            physics.entities.insert(entity.clone());
        }

        entity.position = point![-128.0, 0.0];
        entity.velocity = vector![16.0, -16.0];
        physics.entities.insert(entity.clone());

        entity.position = point![-68.0, 128.0];
        entity.velocity = vector![0.0, 0.0];
        entity.force = vector![0.0, -10.0];
        let key_a = physics.entities.insert(entity.clone());

        for (position, kind, direction) in [
            (point![3, 1], big_hull, TileDirection::Default),
            (point![5, 1], big_hull, TileDirection::Default),
            (point![7, 1], big_hull, TileDirection::Default),
        ] {
            entity.tiles.insert_tile_overwriting(
                position,
                EntityTileData {
                    temperature: 0,
                    material: TileMaterial::Copper,
                    animation_frame: 0,
                },
                physics.tiles.get_tile_shape(kind, direction).unwrap(),
            );
        }

        entity.tiles.shrink_to_fit();

        entity.position = point![-8.0, 128.0];
        entity.velocity = vector![0.0, 0.0];
        entity.force = vector![0.0, -512.0];
        let key_b = physics.entities.insert(entity);

        // physics.add_constraint(key_a, key_b, 0.0, Ordering::Equal, Axis::Vertical);

        Self {
            physics,
            key_a,
            key_b,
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
            entity.draw(&self.physics.tiles);
        }

        for (_, entity) in &self.physics.entities {
            entity.draw_velocity_info();
        }

        self.physics.draw_collisions();
    }

    pub fn text_input(&mut self, _input: char) {}

    pub fn key_down(&mut self, input: KeyCode) {
        match input {
            KeyCode::R => {
                let paused = self.paused;
                *self = World::new();
                self.paused = paused;
            }
            KeyCode::Space => {
                self.physics.remove_entity(self.key_a);
                self.physics.remove_entity(self.key_b);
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
