use std::ffi::OsStr;

use include_dir::{Dir, include_dir};
use macroquad::{
    color::Color,
    input::{KeyCode, MouseButton},
    texture::{FilterMode, Texture2D},
};
use nalgebra::{Point2, Vector2, point, vector};

use crate::{
    camera::Camera,
    editor::Editor,
    physics::{Physics, Real},
};

static TILE_ATLAS: &[u8] = include_bytes!("../resources/tile_atlas.png");
static TILES: Dir = include_dir!("steamdromeda/resources/tiles");

pub struct World {
    pub camera: Camera,
    pub physics: Physics,
    pub tile_atlas: Texture2D,

    pub editor: Editor,

    pub paused: bool,
    pub debug: bool,
    pub camera_input: Vector2<i8>,

    pub mouse_position: Point2<Real>,
    // pub follow_target: EntityKey,
    // pub follow: bool,
}

impl World {
    pub fn new() -> Option<Self> {
        let mut physics = Physics::new();

        for entry in TILES.files() {
            if entry.path().extension() == Some(OsStr::new("toml")) {
                match toml::de::from_str(
                    entry
                        .contents_utf8()
                        .expect("Contents of toml files should be valid utf8"),
                ) {
                    Ok(tile) => {
                        physics.tiles.insert(tile);
                    }
                    Err(error) => {
                        println!("{error}");
                        return None;
                    }
                }
            }
        }

        let tile_atlas = Texture2D::from_file_with_format(TILE_ATLAS, None);
        tile_atlas.set_filter(FilterMode::Nearest);

        Some(Self {
            camera: Camera::default(),
            physics,
            tile_atlas,

            editor: Editor::new(point![0.0, 0.0], vector![9, 9]),

            paused: false,
            debug: false,
            camera_input: vector![0, 0],

            mouse_position: point![0.0, 0.0],
            // follow_target,
            // follow: true,
        })
    }

    pub fn update(&mut self) {
        if !self.paused {
            self.physics.step();
        }

        self.editor.step(&self.physics.tiles);
        self.camera.target = self.editor.camera_center();
    }

    pub fn draw(&mut self) {
        self.camera.start_drawing();

        let sky_color = Color::from_hex(0x80f0ff);

        macroquad::window::clear_background(sky_color);

        for layer in 0..3 {
            for (_, entity) in &self.physics.entities {
                entity.tiles.draw(
                    &self.physics.tiles,
                    &self.tile_atlas,
                    self.debug,
                    layer,
                    Color::new(1.0, 1.0, 1.0, 1.0),
                    true,
                    entity.corrected_display_position,
                );
            }
        }

        self.editor
            .draw(&self.physics.tiles, &self.tile_atlas, self.debug);

        self.camera.finish_drawing();
    }

    pub fn text_input(&mut self, _input: char) {}

    pub fn key_down(&mut self, input: KeyCode) {
        match input {
            // KeyCode::R => {
            //     let paused = self.paused;
            //     let debug = self.debug;
            //     *self = World::new().unwrap();
            //     self.paused = paused;
            //     self.debug = debug;
            // }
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
                // self.follow ^= true;
            }
            _ => (),
        }

        self.editor.key_down(input);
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

    pub fn mouse_down(&mut self, input: MouseButton, position: Point2<f64>) {
        if !self.paused && macroquad::input::is_mouse_button_down(input) {
            self.editor.mouse_down(&self.physics.tiles, input, position);
        }
    }

    pub fn mouse_up(&mut self, input: MouseButton, position: Point2<f64>) {
        self.editor.mouse_up(&self.physics.tiles, input, position);
    }

    pub fn mouse_moved(&mut self, position: Point2<f64>, _delta: Vector2<f64>) {
        self.editor.mouse_moved(position);
        self.mouse_position = position;
    }
}

fn set_input(input: &mut Vector2<i8>, axis: Vector2<i8>) {
    *input = Vector2::from_fn(|i, _| if axis[i] != 0 { axis[i] } else { input[i] })
}

fn reset_input(input: &mut Vector2<i8>, axis: Vector2<i8>) {
    *input = Vector2::from_fn(|i, _| if axis[i] == input[i] { 0 } else { input[i] })
}
