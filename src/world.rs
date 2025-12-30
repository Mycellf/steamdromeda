use macroquad::input::{KeyCode, MouseButton};
use nalgebra::{Point2, Vector2};

use crate::physics::Physics;

pub struct World {
    pub physics: Physics,
}

impl World {
    pub fn new() -> Self {
        Self {
            physics: Physics::new(),
        }
    }

    pub fn update(&mut self) {}

    pub fn draw(&mut self) {}

    pub fn text_input(&mut self, _input: char) {}

    pub fn key_down(&mut self, _input: KeyCode) {}

    pub fn key_up(&mut self, _input: KeyCode) {}

    pub fn mouse_down(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_up(&mut self, _input: MouseButton, _position: Point2<f64>) {}

    pub fn mouse_moved(&mut self, _position: Point2<f64>, _delta: Vector2<f64>) {}
}
