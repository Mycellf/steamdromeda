use macroquad::{
    camera::Camera2D,
    color::Color,
    math::Rect,
    texture::{DrawTextureParams, FilterMode},
};
use nalgebra::{Point2, Vector2, point, vector};

use crate::physics::Real;

#[derive(Debug)]
pub struct Camera {
    pub inner: Camera2D,
    pub target: Point2<Real>,
    pub screen_height: Real,
    pub screen_size: Vector2<u32>,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            inner: Camera2D::default(),
            target: point![0.0, 0.0],
            screen_height: 256.0,
            screen_size: vector![0, 0],
        }
    }
}

impl Camera {
    pub fn start_drawing(&mut self) {
        macroquad::camera::push_camera_state();

        let new_screen_size = self.render_target_size();
        if self.screen_size != new_screen_size {
            self.screen_size = new_screen_size;

            let render_target =
                macroquad::texture::render_target(new_screen_size.x, new_screen_size.y);
            render_target.texture.set_filter(FilterMode::Nearest);

            self.inner.render_target = Some(render_target);
        }

        self.inner.target = (self.target - self.screen_size_pixels() / 2.0)
            .map(|x| x.floor() as f32)
            .into();
        self.inner.offset = vector![-1.0, -1.0].into();
        self.inner.zoom = self.screen_size.map(|x| 2.0 / x as f32).into();

        // let target = vec2(rect.x + rect.w / 2., rect.y + rect.h / 2.);
        //
        // Camera2D {
        //     target,
        //     zoom: vec2(1. / rect.w * 2., -1. / rect.h * 2.),
        //     offset: vec2(0., 0.),
        //     rotation: 0.,
        //
        //     render_target: None,
        //     viewport: None,
        // }

        macroquad::camera::set_camera(&self.inner);
    }

    pub fn finish_drawing(&mut self) {
        if let Some(render_target) = &self.inner.render_target {
            macroquad::camera::set_default_camera();

            let pixel_size = 1.0 / self.screen_to_world_scale_factor();

            let size = self.screen_size.map(|x| x as Real) * pixel_size;

            let offset = -self.subpixel_offset() * pixel_size;

            macroquad::texture::draw_texture_ex(
                &render_target.texture,
                offset.x as f32,
                (-offset.y - pixel_size) as f32,
                Color::new(1.0, 1.0, 1.0, 1.0),
                DrawTextureParams {
                    dest_size: Some(size.map(|x| x as f32).into()),
                    flip_y: true,
                    ..Default::default()
                },
            );
        }

        macroquad::camera::pop_camera_state();
    }

    pub fn screen_to_world(&self, point: Point2<Real>) -> Point2<Real> {
        let world = self.screen_rect();
        let screen = Rect::new(
            0.0,
            0.0,
            macroquad::window::screen_width(),
            macroquad::window::screen_height(),
        );

        crate::transform_between_rectangles(screen, world, point.map(|x| x as f32))
            .map(|x| x as Real)
    }

    pub fn screen_to_world_scale_factor(&self) -> Real {
        self.screen_height / macroquad::window::screen_height() as Real
    }

    pub fn screen_rect(&self) -> Rect {
        crate::rectangle_of_centered_camera(
            vector![
                macroquad::window::screen_width(),
                macroquad::window::screen_height()
            ],
            point![0.0, 0.0],
            self.screen_height as f32,
        )
    }

    pub fn screen_size_pixels(&self) -> Vector2<Real> {
        vector![
            self.screen_height * macroquad::window::screen_width() as Real
                / macroquad::window::screen_height() as Real,
            self.screen_height
        ]
    }

    pub fn render_target_size(&self) -> Vector2<u32> {
        self.screen_size_pixels().map(|x| x.ceil() as u32 + 1)
    }

    pub fn subpixel_offset(&self) -> Vector2<Real> {
        let corner = self.target - self.screen_size_pixels() / 2.0;

        corner.map(|x| x.rem_euclid(1.0)).coords
    }
}

// pub fn screen_rect() -> Rect {
//     rectangle_of_centered_camera(
//         vector![window::screen_width(), window::screen_height()],
//         point![0.0, 0.0],
//         SCREEN_HEIGHT,
//     )
// }
//
// pub fn screen_to_world(point: Point2<f32>) -> Point2<f32> {
//     let world = screen_rect();
//     let screen = Rect::new(0.0, 0.0, window::screen_width(), window::screen_height());
//
//     transform_between_rectangles(screen, world, point)
// }
//
// pub fn screen_to_world_scale_factor() -> f32 {
//     SCREEN_HEIGHT / window::screen_height()
// }
//
// pub fn smooth_screen_pixel_size() -> Vector2<u32> {
//     const SCALE: f32 = if cfg!(target_family = "wasm") {
//         0.5
//     } else {
//         1.0
//     };
//
//     (window::screen_dpi_scale() * vector![window::screen_width(), window::screen_height()] * SCALE)
//         .map(|x| x.ceil() as u32)
// }
//
// pub fn screen_pixel_size() -> Vector2<u32> {
//     (vector![SCREEN_HEIGHT * 2.0, SCREEN_HEIGHT,]).map(|x| x.ceil() as u32)
// }
//
// pub fn new_texture_rect(origin: Point2<f32>, size: Vector2<f32>) -> Rect {
//     const EPSILON: f32 = 0.0;
//     Rect::new(
//         origin.x + EPSILON,
//         origin.y + EPSILON,
//         size.x - 2.0 * EPSILON,
//         size.y - 2.0 * EPSILON,
//     )
// }
