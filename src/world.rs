use std::ffi::OsStr;

use include_dir::{Dir, include_dir};
use macroquad::{
    color::Color,
    input::{KeyCode, MouseButton},
    miniquad::{BlendFactor, BlendState, BlendValue, Equation},
    prelude::{Material, MaterialParams, PipelineParams, ShaderSource},
    texture::{FilterMode, Texture2D},
};
use nalgebra::{Point2, Vector2, point, vector};

use crate::{
    camera::Camera,
    editor::Editor,
    physics::{Physics, Real, entity::Entity},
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

    pub fluid_material: Material,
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
                        println!("Error parsing {:?}:\n{error}", entry.path());
                        return None;
                    }
                }
            }
        }

        let tile_atlas = Texture2D::from_file_with_format(TILE_ATLAS, None);
        tile_atlas.set_filter(FilterMode::Nearest);

        let editor = Editor::new(&physics.tiles, point![0.0, 0.0], vector![9, 9]);

        Some(Self {
            camera: Camera::default(),
            physics,
            tile_atlas,

            editor,

            paused: false,
            debug: false,
            camera_input: vector![0, 0],

            mouse_position: point![0.0, 0.0],

            fluid_material: macroquad::material::load_material(
                ShaderSource::Glsl {
                    vertex: FLUID_VERTEX_SHADER,
                    fragment: FLUID_FRAGMENT_SHADER,
                },
                MaterialParams {
                    pipeline_params: PipelineParams {
                        color_blend: Some(BlendState::new(
                            Equation::Add,
                            BlendFactor::Value(BlendValue::SourceAlpha),
                            BlendFactor::OneMinusValue(BlendValue::SourceAlpha),
                        )),
                        ..Default::default()
                    },
                    ..Default::default()
                },
            )
            .unwrap(),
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

        Entity::draw_group(
            &self.physics.tiles,
            &self.tile_atlas,
            |_, _| Color::new(1.0, 1.0, 1.0, 1.0),
            self.debug,
            true,
            Some(&self.fluid_material),
            self.physics
                .entities
                .iter()
                .map(|(key, entity)| (entity.corrected_display_position, key, &entity.tiles)),
        );

        self.editor.draw(
            &self.physics.tiles,
            &self.tile_atlas,
            &self.fluid_material,
            self.debug,
        );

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

pub const FLUID_VERTEX_SHADER: &str = r#"
    #version 100
    attribute vec3 position;
    attribute vec2 texcoord;
    attribute vec4 color0;
    attribute vec4 normal;

    varying lowp vec4 color;
    varying highp vec2 uv;

    uniform mat4 Model;
    uniform mat4 Projection;

    void main() {
        gl_Position = Projection * Model * vec4(position, 1);
        color = color0 / 255.0;
        uv = texcoord;
    }
"#;

pub const FLUID_FRAGMENT_SHADER: &str = r#"
    #version 100
    varying lowp vec4 color;
    varying highp vec2 uv;

    uniform sampler2D Texture;
    uniform lowp vec4 _Time;

    void main() {
        if (texture2D(Texture, mod(uv, 1.0)).a == 0.0) {
            discard;
        }

        highp float time = floor(_Time.x * 10.0) / 40.0;
        highp vec2 pos = mod(uv, 1.0) * 8.0 + mod(floor(uv), 8.0) * 16.0;

        lowp float noise1 = (sin(pos.x * 32.0 - time * 2.0) + sin(pos.y * 32.0 + pos.x * 16.0 + time)) * 0.25 + 0.5;
        lowp float noise2 = (sin(pos.x * 32.0 + pos.y * 16.0 + time * 5.0) + sin(pos.y * 32.0 - time * 3.0)) * 0.25 + 0.5;
        lowp float noise3 = (sin(pos.x * 64.0 + time * -7.0) + sin(pos.y * 64.0 + pos.x * 32.0 - time * 11.0)) * 0.25 + 0.5;

        lowp float noise = noise1 + noise2 + noise3;

        if (abs(noise) < 2.0 - color.a) {
            discard;
        }

        gl_FragColor = vec4(color.rgb, 1.0);
    }
"#;
