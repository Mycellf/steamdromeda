use std::cmp::Ordering;

use macroquad::input::{KeyCode, MouseButton};
use nalgebra::{Point2, Vector2, point, vector};

use crate::physics::{
    BoundingBox, Entity, EntityKey, EntityKind, EntityTileData, Physics, TILE_SIZE_PIXELS,
    TileCollider, TileDirection, TileKind, TileShapeKind,
};

pub struct World {
    pub physics: Physics,
    pub key_to_delete: EntityKey,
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
                        animation_frame: 0,
                    },
                    physics.tiles.get_tile_shape(kind, direction).unwrap(),
                )
                .unwrap();
        }

        entity.tiles.shrink_to_fit();

        let mut entity_keys = Vec::new();

        entity.kind = EntityKind::Static;
        entity.position = point![0.0, 96.0];
        let key = physics.entities.insert(entity.clone());
        entity_keys.push(key);

        entity.kind = EntityKind::Dynamic;
        for i in 0..10 {
            entity.position = point![0.0, 64.0 - i as f64 * 16.0];
            let key = physics.entities.insert(entity.clone());
            entity_keys.push(key);
        }

        // entity.kind = EntityKind::Static;
        entity.position = point![0.0, -128.0];
        entity.mass = 1.0;
        entity.force += vector![0.0, 128.0];
        let key_to_delete = physics.entities.insert(entity);
        entity_keys.push(key_to_delete);

        for window in entity_keys.windows(2) {
            let &[above, below] = window else {
                unreachable!()
            };

            physics.add_constraint(above, below, 16.0, Ordering::Greater, 1);
        }

        Self {
            physics,
            key_to_delete,
        }
    }

    pub fn update(&mut self) {
        self.physics.step();
    }

    pub fn draw(&mut self) {
        for (_, entity) in &self.physics.entities {
            entity.draw(&self.physics.tiles);
        }
    }

    pub fn text_input(&mut self, _input: char) {}

    pub fn key_down(&mut self, input: KeyCode) {
        match input {
            KeyCode::R => {
                *self = World::new();
            }
            KeyCode::Space => {
                self.physics.remove_entity(self.key_to_delete);
            }
            _ => (),
        }
    }

    pub fn key_up(&mut self, _input: KeyCode) {}

    pub fn mouse_down(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_up(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_moved(&mut self, _position: Point2<f64>, _delta: Vector2<f64>) {}
}
