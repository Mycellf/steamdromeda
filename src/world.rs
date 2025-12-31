use std::array;

use macroquad::input::{KeyCode, MouseButton};
use nalgebra::{Point2, Vector2, point};

use crate::physics::{
    BoundingBox, Entity, EntityTileData, EntityTileShape, Physics, TILE_SIZE_PIXELS, TileCollider,
    TileDirection, TileKind, TileShapeKind,
};

pub struct World {
    pub physics: Physics,
}

impl World {
    pub fn new() -> Self {
        let mut physics = Physics::new();

        let hull = physics.tiles.insert(TileKind {
            shape: TileShapeKind::Rect1x1,
            colliders: array::from_fn(|_| TileCollider {
                bounding_boxes: vec![BoundingBox {
                    min: point![0.0, 0.0],
                    max: point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS],
                }],
            }),
        });

        let big_hull = physics.tiles.insert(TileKind {
            shape: TileShapeKind::Rect2x1,
            colliders: array::from_fn(|i| TileCollider {
                bounding_boxes: vec![BoundingBox {
                    min: point![0.0, 0.0],
                    max: if i % 2 == 0 {
                        point![TILE_SIZE_PIXELS * 2.0, TILE_SIZE_PIXELS]
                    } else {
                        point![TILE_SIZE_PIXELS, TILE_SIZE_PIXELS * 2.0]
                    },
                }],
            }),
        });

        physics.entities.insert({
            let mut entity = Entity::new(point![0.0, 0.0]);

            for position in [point![0, 0], point![1, 0], point![1, 1]] {
                entity
                    .tiles
                    .insert_tile(
                        position,
                        EntityTileData {
                            temperature: 0,
                            animation_frame: 0,
                        },
                        EntityTileShape {
                            kind: hull,
                            shape: TileShapeKind::Rect1x1,
                            direction: TileDirection::Default,
                        },
                    )
                    .unwrap();
            }

            entity
                .tiles
                .insert_tile(
                    point![2, 0],
                    EntityTileData {
                        temperature: 0,
                        animation_frame: 0,
                    },
                    EntityTileShape {
                        kind: big_hull,
                        shape: TileShapeKind::Rect1x2,
                        direction: TileDirection::Clockwise,
                    },
                )
                .unwrap();

            entity
                .tiles
                .insert_tile(
                    point![3, 1],
                    EntityTileData {
                        temperature: 0,
                        animation_frame: 0,
                    },
                    EntityTileShape {
                        kind: hull,
                        shape: TileShapeKind::Rect1x1,
                        direction: TileDirection::Default,
                    },
                )
                .unwrap();

            entity
        });

        Self { physics }
    }

    pub fn update(&mut self) {}

    pub fn draw(&mut self) {
        for (_, entity) in &self.physics.entities {
            entity.draw(&self.physics.tiles);
        }
    }

    pub fn text_input(&mut self, _input: char) {}

    pub fn key_down(&mut self, _input: KeyCode) {}

    pub fn key_up(&mut self, _input: KeyCode) {}

    pub fn mouse_down(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_up(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_moved(&mut self, _position: Point2<f64>, _delta: Vector2<f64>) {}
}
