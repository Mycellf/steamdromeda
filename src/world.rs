use macroquad::{
    color::Color,
    input::{KeyCode, MouseButton},
    texture::{FilterMode, Texture2D},
};
use miscellaneous_grids::TileIndex;
use nalgebra::{Point2, Vector2, point, vector};

use crate::{
    UPDATE_DT,
    camera::Camera,
    physics::{
        Physics, Real, TILE_SIZE_PIXELS,
        entity::{
            Entity, EntityKey, EntityKind,
            tile::{EntityTileData, TileDirection, TileKindKey, TileMaterial},
        },
    },
};

static TILE_ATLAS: &[u8] = include_bytes!("../resources/tile_atlas.png");

pub struct World {
    pub camera: Camera,
    pub physics: Physics,
    pub tile_atlas: Texture2D,

    pub paused: bool,
    pub debug: bool,
    pub camera_input: Vector2<i8>,

    pub mouse_position: Point2<Real>,

    pub follow_target: EntityKey,
    pub follow: bool,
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

        let tee_pipe = physics
            .tiles
            .inner
            .insert(toml::de::from_str(include_str!("../resources/tiles/tee_pipe.toml")).unwrap());

        let cross_pipe = physics.tiles.inner.insert(
            toml::de::from_str(include_str!("../resources/tiles/cross_pipe.toml")).unwrap(),
        );

        let small_fan = physics
            .tiles
            .inner
            .insert(toml::de::from_str(include_str!("../resources/tiles/small_fan.toml")).unwrap());

        let big_fan = physics
            .tiles
            .inner
            .insert(toml::de::from_str(include_str!("../resources/tiles/big_fan.toml")).unwrap());

        #[rustfmt::skip]
        let default_tiles = [
            (point![0, 0], hull, TileMaterial::Copper, TileDirection::Default),
            (point![1, 0], hull, TileMaterial::Copper, TileDirection::Default),
            (point![1, 1], hull, TileMaterial::Copper, TileDirection::Default),
            (point![3, 1], hull, TileMaterial::Copper, TileDirection::Default),
            (point![2, 0], big_hull, TileMaterial::Copper, TileDirection::CounterClockwise),
            (point![0, 1], straight_pipe, TileMaterial::Copper, TileDirection::Default),
            (point![-1, 1], straight_pipe, TileMaterial::Copper, TileDirection::Default),
            (point![-2, 1], corner_pipe, TileMaterial::Copper, TileDirection::Clockwise),
            (point![-2, 0], corner_pipe, TileMaterial::Copper, TileDirection::Default),
            (point![-1, 0], straight_pipe, TileMaterial::Copper, TileDirection::Default),
        ];

        let mut insert_entity =
            |kind, position, extra: &[(TileIndex, TileKindKey, TileMaterial, TileDirection)]| {
                physics.entities.insert_with_key(|key| {
                    let mut entity = Entity::new(key, &mut physics.rapier, kind, position);

                    for (position, kind, material, direction) in
                        default_tiles.into_iter().chain(extra.iter().copied())
                    {
                        entity.tiles.insert_tile_overwriting(
                            position - physics.tiles.inner[kind].shape.offset(),
                            EntityTileData {
                                temperature: 0,
                                material,
                                animation_state: 0,
                                collider_start: 0,
                            },
                            physics.tiles.get_tile_shape(kind, direction).unwrap(),
                        );
                    }

                    entity.tiles.shrink_to_fit();

                    entity.update_colliders(&mut physics.rapier, &physics.tiles);

                    entity
                })
            };

        #[rustfmt::skip]
        let entity_fixed_tiles = [
            (point![2, 1], big_fan, TileMaterial::Steel, TileDirection::Default),
            (point![1, 1], hull, TileMaterial::Brass, TileDirection::Default),
            (point![1, 0], big_hull, TileMaterial::Electrum, TileDirection::Default),
            (point![0, 0], hull, TileMaterial::Steel, TileDirection::Default),
            (point![-1, 1], tee_pipe, TileMaterial::Brass, TileDirection::Default),
            (point![-1, 2], small_fan, TileMaterial::Brass, TileDirection::Flipped),
            (point![0, 1], tee_pipe, TileMaterial::Steel, TileDirection::Default),
            (point![0, 2], small_fan, TileMaterial::Steel, TileDirection::CounterClockwise),
            (point![1, 2], small_fan, TileMaterial::Electrum, TileDirection::Default),
            (point![-2, 0], cross_pipe, TileMaterial::Electrum, TileDirection::Clockwise),
            (point![-2, 1], corner_pipe, TileMaterial::Electrum, TileDirection::Clockwise),
            (point![-1, 0], straight_pipe, TileMaterial::Electrum, TileDirection::Default),
            (point![-4, 0], big_fan, TileMaterial::Electrum, TileDirection::Flipped),
            (point![-2, -1], hull, TileMaterial::Electrum, TileDirection::Default),
        ];

        insert_entity(EntityKind::Fixed, point![-16.0, 96.0], &entity_fixed_tiles);
        for i in 0..4 {
            insert_entity(
                EntityKind::Dynamic,
                point![-36.0, 32.0 - i as f64 * 16.0],
                &[],
            );
        }

        for i in 0..4 {
            insert_entity(
                EntityKind::Dynamic,
                point![36.0, 34.0 - i as f64 * 16.0],
                &[],
            );
        }

        // #[rustfmt::skip]
        // let entity_a_tiles = [
        //     (point![1, -1], big_fan, TileMaterial::Brass, TileDirection::Clockwise),
        //     (point![1, 1], hull, TileMaterial::Brass, TileDirection::Default),
        //     (point![0, 0], hull, TileMaterial::Electrum, TileDirection::Default),
        //     (point![-2, 0], small_fan, TileMaterial::Copper, TileDirection::Flipped),
        //     (point![3, 0], small_fan, TileMaterial::Brass, TileDirection::Default),
        //     (point![0, 1], small_fan, TileMaterial::Electrum, TileDirection::CounterClockwise),
        // ];
        //
        // insert_entity(EntityKind::Dynamic, point![-68.01, -128.0], &entity_a_tiles);

        #[rustfmt::skip]
        let entity_b_tiles = [
            (point![3, 1], big_hull, TileMaterial::Electrum, TileDirection::Default),
            (point![5, 1], big_hull, TileMaterial::Electrum, TileDirection::Default),
            (point![2, 0], big_hull, TileMaterial::Brass, TileDirection::CounterClockwise),
            (point![0, 0], small_fan, TileMaterial::Copper, TileDirection::Clockwise),
            (point![-1, 0], small_fan, TileMaterial::Copper, TileDirection::Clockwise),
            (point![-2, 0], small_fan, TileMaterial::Copper, TileDirection::Clockwise),
            (point![3, -1], big_fan, TileMaterial::Copper, TileDirection::Clockwise),
            (point![1, -1], small_fan, TileMaterial::Brass, TileDirection::Flipped),
            (point![4, 0], small_fan, TileMaterial::Electrum, TileDirection::Default),
            (point![0, 1], small_fan, TileMaterial::Steel, TileDirection::CounterClockwise),
        ];

        let follow_target =
            insert_entity(EntityKind::Dynamic, point![-24.0, 64.0], &entity_b_tiles);

        #[rustfmt::skip]
        let ground_tiles = [
            (point![3, 1], big_hull, TileMaterial::Copper, TileDirection::Default),
            (point![5, 1], big_hull, TileMaterial::Copper, TileDirection::Default),
            (point![-2, 1], tee_pipe, TileMaterial::Copper, TileDirection::Flipped),
            (point![-3, 1], straight_pipe, TileMaterial::Copper, TileDirection::Default),
            (point![-4, 1], straight_pipe, TileMaterial::Copper, TileDirection::Default),
            (point![-5, 1], straight_pipe, TileMaterial::Copper, TileDirection::Default),
            (point![-6, 1], straight_pipe, TileMaterial::Copper, TileDirection::Default),
            (point![-7, 1], straight_pipe, TileMaterial::Copper, TileDirection::Default),
            (point![-8, 1], corner_pipe, TileMaterial::Copper, TileDirection::Clockwise),
            (point![-8, 0], hull, TileMaterial::Copper, TileDirection::Default),
        ];

        insert_entity(EntityKind::Fixed, point![0.0, -96.0], &ground_tiles);

        let tile_atlas = Texture2D::from_file_with_format(TILE_ATLAS, None);

        tile_atlas.set_filter(FilterMode::Nearest);

        Self {
            camera: Camera::default(),
            physics,
            tile_atlas,

            paused: false,
            debug: false,
            camera_input: vector![0, 0],

            mouse_position: point![0.0, 0.0],

            follow_target,
            follow: true,
        }
    }

    pub fn update(&mut self) {
        if !self.paused {
            self.physics.step();
        }

        if self.follow {
            let target = &self.physics.entities[self.follow_target];
            let size = target.local_bounding_box().size();

            self.camera.target =
                (target.corrected_display_position + size / 2.0).map(|x| x.round());
        } else {
            self.camera.target +=
                self.camera_input.map(|x| x as Real) * 16.0 * TILE_SIZE_PIXELS * UPDATE_DT;
        }
    }

    pub fn draw(&mut self) {
        self.camera.start_drawing();

        let sky_color = Color::from_hex(0x80f0ff);

        macroquad::window::clear_background(sky_color);

        for (_, entity) in &self.physics.entities {
            entity.draw(&self.physics.tiles, &self.tile_atlas, self.debug);
        }

        self.camera.finish_drawing();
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

                self.camera.set_blurry(self.paused);
            }
            KeyCode::F3 => {
                self.debug ^= true;
            }
            KeyCode::Up => {
                set_input(&mut self.camera_input, vector![0, 1]);
            }
            KeyCode::Down => {
                set_input(&mut self.camera_input, vector![0, -1]);
            }
            KeyCode::Right => {
                set_input(&mut self.camera_input, vector![1, 0]);
            }
            KeyCode::Left => {
                set_input(&mut self.camera_input, vector![-1, 0]);
            }
            KeyCode::Tab => {
                self.follow ^= true;
            }
            _ => (),
        }
    }

    pub fn key_up(&mut self, input: KeyCode) {
        match input {
            KeyCode::Up => {
                reset_input(&mut self.camera_input, vector![0, 1]);
            }
            KeyCode::Down => {
                reset_input(&mut self.camera_input, vector![0, -1]);
            }
            KeyCode::Right => {
                reset_input(&mut self.camera_input, vector![1, 0]);
            }
            KeyCode::Left => {
                reset_input(&mut self.camera_input, vector![-1, 0]);
            }
            _ => (),
        }
    }

    pub fn mouse_down(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_up(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_moved(&mut self, position: Point2<f64>, _delta: Vector2<f64>) {
        self.mouse_position = position;
    }
}

fn set_input(input: &mut Vector2<i8>, axis: Vector2<i8>) {
    *input = Vector2::from_fn(|i, _| if axis[i] != 0 { axis[i] } else { input[i] })
}

fn reset_input(input: &mut Vector2<i8>, axis: Vector2<i8>) {
    *input = Vector2::from_fn(|i, _| if axis[i] == input[i] { 0 } else { input[i] })
}

/// CREDIT: Freya Holmér: <https://www.youtube.com/watch?v=LSNQuFEDOyQ>
#[must_use]
pub fn exp_decay(a: Real, b: Real, decay: Real, dt: Real) -> Real {
    b + (a - b) * (-decay * dt).exp()
}
