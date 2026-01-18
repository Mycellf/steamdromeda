pub(crate) mod camera;
pub(crate) mod editor;
pub(crate) mod physics;
pub(crate) mod world;
pub(crate) mod tooltip;

use macroquad::{
    input::{KeyCode, MouseButton},
    math::{Rect, Vec2},
    time,
    window::{self, Conf},
};
use nalgebra::{Point2, Vector2, point, vector};

use crate::{physics::Real, world::World};

pub const START_IN_FULLSCREEN: bool = true;
pub const MAX_UPDATES_PER_TICK: usize = 4;
pub const UPDATES_PER_SECOND: usize = 120;
pub const UPDATE_DT: Real = 1.0 / UPDATES_PER_SECOND as f64;

fn config() -> Conf {
    Conf {
        window_title: "Particles".to_owned(),
        high_dpi: true,
        fullscreen: START_IN_FULLSCREEN,
        ..Default::default()
    }
}

#[macroquad::main(config)]
async fn main() {
    let Some(mut state) = State::new() else {
        return;
    };

    let mut mouse_position = point![0.0, 0.0];

    loop {
        let last_mouse_position = mouse_position;

        mouse_position = get_mouse_position();
        let mouse_delta = mouse_position - last_mouse_position;

        // if mouse_delta != vector![0.0, 0.0] {
        state.mouse_motion_event(mouse_position, mouse_delta);
        // }

        for key in macroquad::input::get_keys_pressed() {
            state.key_down_event(key);
        }

        for key in macroquad::input::get_keys_released() {
            state.key_up_event(key);
        }

        const MOUSE_BUTTONS: [MouseButton; 4] = [
            MouseButton::Left,
            MouseButton::Middle,
            MouseButton::Right,
            MouseButton::Unknown,
        ];

        for input in MOUSE_BUTTONS {
            if macroquad::input::is_mouse_button_pressed(input) {
                state.mouse_button_down_event(input, mouse_position);
            }
        }

        for input in MOUSE_BUTTONS {
            if macroquad::input::is_mouse_button_released(input) {
                state.mouse_button_up_event(input, mouse_position);
            }
        }

        while let Some(input) = macroquad::input::get_char_pressed() {
            state.text_input_event(input);
        }

        state.update(time::get_frame_time() as f64);

        state.draw();

        window::next_frame().await;
    }
}

pub(crate) struct State {
    fullscreen: bool,

    world: World,
    update_time: f64,
}

impl State {
    fn new() -> Option<Self> {
        Some(State {
            fullscreen: START_IN_FULLSCREEN,

            world: World::new(),
            update_time: 0.0,
        })
    }
}

impl State {
    fn update(&mut self, dt: f64) {
        self.update_time += dt / UPDATE_DT;

        for _ in 0..MAX_UPDATES_PER_TICK.min(self.update_time.floor() as usize) {
            self.world.update();

            self.update_time -= 1.0;
        }

        self.update_time = self.update_time.min(1.0);
    }

    fn draw(&mut self) {
        self.world.draw();
    }

    fn text_input_event(&mut self, input: char) {
        self.world.text_input(input);
    }

    fn key_down_event(&mut self, input: KeyCode) {
        self.world.key_down(input);

        match input {
            KeyCode::F11 => {
                self.fullscreen ^= true;

                window::set_fullscreen(self.fullscreen);
            }
            KeyCode::Escape => {
                macroquad::miniquad::window::quit();
            }
            _ => (),
        }
    }

    fn key_up_event(&mut self, input: KeyCode) {
        self.world.key_up(input);
    }

    fn mouse_button_down_event(&mut self, button: MouseButton, position: Point2<f32>) {
        self.world.mouse_down(
            button,
            self.world
                .camera
                .screen_to_world(position.map(|x| x as Real)),
        );
    }

    fn mouse_button_up_event(&mut self, button: MouseButton, position: Point2<f32>) {
        self.world.mouse_up(
            button,
            self.world
                .camera
                .screen_to_world(position.map(|x| x as Real)),
        );
    }

    fn mouse_motion_event(&mut self, position: Point2<f32>, delta: Vector2<f32>) {
        self.world.mouse_moved(
            self.world
                .camera
                .screen_to_world(position.map(|x| x as Real)),
            delta.map(|x| x as Real) * self.world.camera.screen_to_world_scale_factor(),
        );
    }
}

pub fn rectangle_of_centered_camera(
    screen_size: Vector2<f32>,
    center: Point2<f32>,
    height: f32,
) -> Rect {
    let size = vector![height * screen_size.x / screen_size.y, height];
    let corner = center - size / 2.0;

    Rect::new(corner.x, corner.y, size.x, size.y)
}

pub fn transform_between_rectangles(
    source: Rect,
    destination: Rect,
    point: Point2<f32>,
) -> Point2<f32> {
    let source_origin = point![source.x, source.y];
    let source_size = vector![source.w, source.h];

    let destination_origin = point![destination.x, destination.y];
    let destination_size = vector![destination.w, destination.h];

    destination_origin
        + (point - source_origin)
            .component_div(&source_size)
            .component_mul(&destination_size)
}

pub fn get_mouse_position() -> Point2<f32> {
    Point2::from(Vec2::from(macroquad::input::mouse_position()))
}
