use macroquad::{
    color::Color,
    input::{KeyCode, MouseButton},
    texture::{FilterMode, Texture2D},
};
use miscellaneous_grids::TileIndex;
use nalgebra::{Point2, Vector2, point, vector};

use crate::physics::{
    PIXELS_PER_METER, Physics,
    entity::{
        Entity, EntityKind,
        tile::{EntityTileData, TileDirection, TileKindKey, TileMaterial},
    },
};

static TILE_ATLAS: &[u8] = include_bytes!("../resources/tile_atlas.png");

pub const SKY_COLOR: Color = Color::from_hex(0x80f0ff);

pub struct World {
    pub physics: Physics,
    pub tile_atlas: Texture2D,
    pub paused: bool,
    pub debug: bool,
}

impl World {
    pub fn new() -> Self {
        let mut physics = Physics::new();

        let hull = physics
            .tiles
            .inner
            .insert(toml::de::from_str(include_str!("../resources/tiles/hull.toml")).unwrap());

        let big_hull = physics
            .tiles
            .inner
            .insert(toml::de::from_str(include_str!("../resources/tiles/big_hull.toml")).unwrap());

        let straight_pipe = physics.tiles.inner.insert(
            toml::de::from_str(include_str!("../resources/tiles/straight_pipe.toml")).unwrap(),
        );

        let corner_pipe = physics.tiles.inner.insert(
            toml::de::from_str(include_str!("../resources/tiles/corner_pipe.toml")).unwrap(),
        );

        let small_fan = physics
            .tiles
            .inner
            .insert(toml::de::from_str(include_str!("../resources/tiles/small_fan.toml")).unwrap());

        let big_fan = physics
            .tiles
            .inner
            .insert(toml::de::from_str(include_str!("../resources/tiles/big_fan.toml")).unwrap());

        let mut insert_entity =
            |kind, position, extra: &[(TileIndex, TileKindKey, TileDirection)]| {
                let mut entity = Entity::new(&mut physics.rapier, kind, position);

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
                        position - physics.tiles.inner[kind].shape.offset(),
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

        insert_entity(EntityKind::Fixed, point![-16.0, 96.0], &[]);
        for i in 0..5 {
            insert_entity(
                EntityKind::Dynamic,
                point![-36.0, 64.0 - i as f64 * 16.0],
                &[],
            );
        }

        for i in 0..5 {
            insert_entity(
                EntityKind::Dynamic,
                point![36.0, 66.0 - i as f64 * 16.0],
                &[],
            );
        }

        let key_a = insert_entity(
            EntityKind::Dynamic,
            point![-68.01, -128.0],
            &[(point![1, -1], big_fan, TileDirection::Clockwise)],
        );

        let key_b = insert_entity(
            EntityKind::Dynamic,
            point![-8.0, -128.0],
            &[
                (point![3, 1], big_hull, TileDirection::Default),
                (point![5, 1], big_hull, TileDirection::Default),
                (point![0, 0], small_fan, TileDirection::Clockwise),
                (point![3, -1], big_fan, TileDirection::Clockwise),
            ],
        );

        physics.rapier.rigid_bodies[physics.entities[key_a].rigid_body].add_force(
            vector![0.0, 256.0 * 9.5 * 12.0 * PIXELS_PER_METER].into(),
            true,
        );

        physics.rapier.rigid_bodies[physics.entities[key_b].rigid_body].add_force(
            vector![0.0, 256.0 * 14.5 * 12.0 * PIXELS_PER_METER].into(),
            true,
        );

        // physics.rapier.impulse_joints.insert(
        //     physics.entities[key_a].rigid_body,
        //     physics.entities[key_b].rigid_body,
        //     PrismaticJointBuilder::new(vector![1.0, 0.0].into())
        //         .local_anchor1(point![0.0, 0.0].into())
        //         .local_anchor2(point![0.0, 0.0].into()),
        //     true,
        // );

        let tile_atlas = Texture2D::from_file_with_format(TILE_ATLAS, None);

        tile_atlas.set_filter(FilterMode::Nearest);

        Self {
            physics,
            tile_atlas,
            paused: false,
            debug: false,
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
        macroquad::window::clear_background(SKY_COLOR);

        for (_, entity) in &self.physics.entities {
            entity.draw(
                &self.physics.rapier,
                &self.physics.tiles,
                &self.tile_atlas,
                self.debug,
            );
        }
    }

    pub fn text_input(&mut self, _input: char) {}

    pub fn key_down(&mut self, input: KeyCode) {
        match input {
            KeyCode::R => {
                let paused = self.paused;
                let debug = self.debug;
                *self = World::new();
                self.paused = paused;
                self.debug = debug;
            }
            KeyCode::P => {
                if macroquad::input::is_key_down(KeyCode::LeftShift) {
                    self.paused = true;
                    self.physics.step();
                } else {
                    self.paused ^= true;
                }
            }
            KeyCode::F3 => {
                self.debug ^= true;
            }
            _ => (),
        }
    }

    pub fn key_up(&mut self, _input: KeyCode) {}

    pub fn mouse_down(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_up(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_moved(&mut self, _position: Point2<f64>, _delta: Vector2<f64>) {}
}
