use macroquad::{
    color::Color,
    input::{KeyCode, MouseButton},
    miniquad::{BlendFactor, BlendState, BlendValue, Equation},
    prelude::{Material, MaterialParams, PipelineParams, ShaderSource},
    texture::{FilterMode, Texture2D},
};
use nalgebra::{Point2, Vector2, point, vector};

use crate::{
    UPDATE_DT,
    camera::Camera,
    editor::Editor,
    physics::{
        Physics, Real, TILE_SIZE_PIXELS,
        entity::{
            Entity, EntityKey, EntityKind, EntityTiles, TEMPERATURE_DECAY_TARGET,
            tile::{EntityTileData, TileDirection, TileMaterial, palette::TilePalette},
        },
    },
};

static TILE_ATLAS: &[u8] = include_bytes!("../resources/tile_atlas.png");

pub struct World {
    pub camera: Camera,
    pub physics: Physics,

    pub tile_palette: TilePalette,
    pub tile_atlas: Texture2D,

    pub editor: Editor,
    pub editor_enabled: bool,

    pub paused: bool,
    pub debug: bool,
    pub camera_input: Vector2<i8>,

    pub follow_target: Option<EntityKey>,
    pub follow: bool,

    pub mouse_position: Point2<Real>,

    pub fluid_material: Material,
}

impl World {
    pub fn new() -> Self {
        let mut physics = Physics::new();

        let tile_palette = TilePalette::default();

        let mut platform = EntityTiles::default();

        for (name, position, direction) in [
            ("big_hull", point![0, 1], TileDirection::CounterClockwise),
            ("big_hull", point![0, 3], TileDirection::CounterClockwise),
            ("big_hull", point![0, 5], TileDirection::CounterClockwise),
            ("big_hull", point![0, 7], TileDirection::CounterClockwise),
            ("big_hull", point![0, 9], TileDirection::CounterClockwise),
            ("big_hull", point![0, 11], TileDirection::Default),
            ("big_hull", point![2, 11], TileDirection::Default),
            ("big_hull", point![4, 11], TileDirection::Default),
            ("big_hull", point![6, 11], TileDirection::Default),
            ("big_hull", point![8, 11], TileDirection::Default),
            ("hull", point![10, 11], TileDirection::Default),
            ("big_hull", point![9, 12], TileDirection::Default),
            ("big_hull", point![7, 12], TileDirection::Default),
            ("big_hull", point![5, 12], TileDirection::Default),
            ("big_hull", point![3, 12], TileDirection::Default),
            ("big_hull", point![1, 12], TileDirection::Default),
            ("big_hull", point![-1, 12], TileDirection::Default),
            ("big_hull", point![-1, 10], TileDirection::CounterClockwise),
            ("big_hull", point![-1, 8], TileDirection::CounterClockwise),
            ("big_hull", point![-1, 6], TileDirection::CounterClockwise),
            ("big_hull", point![-1, 4], TileDirection::CounterClockwise),
            ("big_hull", point![-1, 2], TileDirection::CounterClockwise),
            ("big_hull", point![-1, 0], TileDirection::CounterClockwise),
            ("big_hull", point![-1, -1], TileDirection::Default),
            ("big_hull", point![1, -1], TileDirection::Default),
            ("big_hull", point![0, 0], TileDirection::Default),
            ("big_hull", point![2, 0], TileDirection::Default),
            ("hull", point![3, -1], TileDirection::Default),
            ("hull", point![8, -1], TileDirection::Default),
            ("big_hull", point![8, 0], TileDirection::Default),
            ("hull", point![10, 0], TileDirection::Default),
            ("big_hull", point![9, -1], TileDirection::Default),
            ("big_hull", point![15, 0], TileDirection::Default),
            ("big_hull", point![17, 0], TileDirection::Default),
            ("hull", point![19, 0], TileDirection::Default),
            ("hull", point![15, -1], TileDirection::Default),
            ("big_hull", point![16, -1], TileDirection::Default),
            ("big_hull", point![18, -1], TileDirection::Default),
        ] {
            let tile_kind_key = tile_palette.names[name];
            let tile_kind = &tile_palette.kinds[tile_kind_key];

            let mut tile_data = EntityTileData::new(TileMaterial::Copper);
            tile_data.temperature = TEMPERATURE_DECAY_TARGET;

            platform
                .inner
                .insert_tile(
                    position,
                    tile_data,
                    tile_kind.get_tile_shape(tile_kind_key, direction),
                )
                .unwrap();
        }

        physics.entities.insert_with_key(|key| {
            Entity::new(
                key,
                &mut physics.rapier,
                &tile_palette,
                EntityKind::Fixed,
                point![0.0, 0.0],
                platform,
                false,
            )
        });

        let mut fluid_supply = EntityTiles::default();

        for (name, position, direction, material) in [
            (
                "piston_rod_attachment",
                point![-1, 0],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "hull",
                point![0, -1],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "infinite_steam_source",
                point![1, -1],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "hull",
                point![2, -1],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "infinite_water_source",
                point![0, 0],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "straight_pipe",
                point![1, 0],
                TileDirection::CounterClockwise,
                TileMaterial::Brass,
            ),
            (
                "infinite_fuel_source",
                point![2, 0],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "pipe_connector",
                point![0, 1],
                TileDirection::CounterClockwise,
                TileMaterial::Brass,
            ),
            (
                "pipe_connector",
                point![1, 1],
                TileDirection::CounterClockwise,
                TileMaterial::Brass,
            ),
            (
                "pipe_connector",
                point![2, 1],
                TileDirection::CounterClockwise,
                TileMaterial::Brass,
            ),
            (
                "piston_rod_attachment",
                point![3, 0],
                TileDirection::Flipped,
                TileMaterial::Brass,
            ),
        ] {
            let tile_kind_key = tile_palette.names[name];
            let tile_kind = &tile_palette.kinds[tile_kind_key];

            let mut tile_data = EntityTileData::new(material);
            tile_data.temperature = TEMPERATURE_DECAY_TARGET;

            fluid_supply
                .inner
                .insert_tile(
                    position,
                    tile_data,
                    tile_kind.get_tile_shape(tile_kind_key, direction),
                )
                .unwrap();
        }

        fluid_supply.update_flows(&tile_palette);

        physics.entities.insert_with_key(|key| {
            Entity::new(
                key,
                &mut physics.rapier,
                &tile_palette,
                EntityKind::Fixed,
                point![36.0, -6.0],
                fluid_supply,
                false,
            )
        });

        let mut heat_supply = EntityTiles::default();

        for (name, position, direction, material) in [
            (
                "piston_rod_attachment",
                point![-1, 0],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "big_hull",
                point![0, 0],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "infinite_fuel_source",
                point![2, 0],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "heater",
                point![0, 1],
                TileDirection::Default,
                TileMaterial::Brass,
            ),
            (
                "corner_pipe",
                point![2, 1],
                TileDirection::Flipped,
                TileMaterial::Brass,
            ),
            (
                "piston_rod_attachment",
                point![3, 0],
                TileDirection::Flipped,
                TileMaterial::Brass,
            ),
        ] {
            let tile_kind_key = tile_palette.names[name];
            let tile_kind = &tile_palette.kinds[tile_kind_key];

            let mut tile_data = EntityTileData::new(material);
            tile_data.temperature = TEMPERATURE_DECAY_TARGET;

            heat_supply
                .inner
                .insert_tile(
                    position,
                    tile_data,
                    tile_kind.get_tile_shape(tile_kind_key, direction),
                )
                .unwrap();
        }

        heat_supply.update_flows(&tile_palette);

        physics.entities.insert_with_key(|key| {
            Entity::new(
                key,
                &mut physics.rapier,
                &tile_palette,
                EntityKind::Fixed,
                point![92.0, -6.0],
                heat_supply,
                false,
            )
        });

        let tile_atlas = Texture2D::from_file_with_format(TILE_ATLAS, None);
        tile_atlas.set_filter(FilterMode::Nearest);

        let editor = Editor::new(&tile_palette, point![12.0, 12.0], vector![9, 9]);

        Self {
            camera: Camera::default(),
            physics,

            tile_palette,
            tile_atlas,

            editor,
            editor_enabled: true,

            paused: false,
            debug: false,
            camera_input: vector![0, 0],

            follow_target: None,
            follow: true,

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
        }
    }

    pub fn update(&mut self) {
        if self.editor_enabled {
            self.editor.step(&self.tile_palette);

            self.camera.target = self.editor.camera_center();
        }

        if !self.paused {
            self.physics.step(&self.tile_palette, self.follow_target);

            if self.follow
                && let Some(target) = self.follow_target
            {
                let target_entity = &self.physics.entities[target];
                self.camera.target = target_entity.corrected_display_position.map(|x| x.round())
                    + target_entity
                        .local_bounding_box()
                        .center()
                        .coords
                        .map(|x| x.floor());
            } else {
                self.camera.target +=
                    self.camera_input.map(|x| x as Real) * 16.0 * TILE_SIZE_PIXELS * UPDATE_DT;
            }
        }
    }

    pub fn draw(&mut self) {
        self.camera.start_drawing();

        let sky_color = Color::from_hex(0x80f0ff);

        macroquad::window::clear_background(sky_color);

        Entity::draw_group(
            &self.tile_palette,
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

        if self.editor_enabled {
            self.editor.draw(
                &self.tile_palette,
                &self.tile_atlas,
                &self.fluid_material,
                self.debug,
                Some(self.camera.screen_bounds()),
            );
        }

        self.camera.finish_drawing();
    }

    pub fn text_input(&mut self, _input: char) {}

    pub fn key_down(&mut self, input: KeyCode) {
        match input {
            KeyCode::P => {
                if macroquad::input::is_key_down(KeyCode::LeftShift)
                    || macroquad::input::is_key_down(KeyCode::RightShift)
                    || macroquad::input::is_key_down(KeyCode::Z)
                {
                    self.paused = true;
                    self.physics.step(&self.tile_palette, self.follow_target);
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
            KeyCode::GraveAccent => {
                self.follow ^= true;
            }
            KeyCode::Tab | KeyCode::Enter => {
                if self.editor_enabled {
                    if self.editor.can_disable()
                        && let Some(core_entity) = self.editor.export_entities(
                            &self.tile_palette,
                            &mut self.physics.rapier,
                            &mut self.physics.entities,
                        )
                    {
                        self.follow_target = Some(core_entity);
                        self.follow = true;
                        self.editor_enabled = false;

                        self.camera.screen_height = 270.0;
                    }
                } else {
                    if let Some(target) = self.follow_target {
                        self.physics.remove_entity_recursive(target);
                        self.follow_target = None;
                    }

                    self.editor_enabled = true;
                    self.camera.screen_height = 135.0;
                }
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
        if !self.paused {
            self.editor.mouse_down(
                &self.tile_palette,
                input,
                !macroquad::input::is_mouse_button_down(input),
                position,
            );
        }
    }

    pub fn mouse_up(&mut self, input: MouseButton, position: Point2<f64>) {
        self.editor.mouse_up(&self.tile_palette, input, position);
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

// pub const THERMAL_VERTEX_SHADER: &str = r#"
//     #version 100
//     attribute vec3 position;
//     attribute vec2 texcoord;
//     attribute vec4 color0;
//     attribute vec4 normal;
//
//     varying lowp vec4 color;
//     varying lowp vec2 uv;
//
//     uniform mat4 Model;
//     uniform mat4 Projection;
//
//     void main() {
//         gl_Position = Projection * Model * vec4(position, 1);
//         color = color0 / 255.0;
//         uv = texcoord;
//     }
// "#;
//
// pub const THERMAL_FRAGMENT_SHADER: &str = r#"
//     #version 100
//     varying lowp vec4 color;
//     varying lowp vec2 uv;
//
//     uniform sampler2D Texture;
//
//     void main() {
//         gl_FragColor = vec4(color.rgb, color.a * texture2D(Texture, uv).a);
//     }
// "#;
