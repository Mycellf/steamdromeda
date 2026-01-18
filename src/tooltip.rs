use std::sync::LazyLock;

use macroquad::{
    color::Color,
    text::{Font, TextDimensions, TextParams},
};
use nalgebra::{Point2, vector};

use crate::physics::{Real, bounding_box::BoundingBox};

pub const FONT: &[u8] = include_bytes!("../resources/font.ttf");
pub const LINE_SPACING: Real = 8.0;

pub static RENDERED_FONT: LazyLock<Font> = LazyLock::new(|| {
    let font =
        macroquad::text::load_ttf_font_from_bytes(FONT).expect("included font should be valid");

    font.populate_font_cache(&Font::ascii_character_list(), 8);

    font
});

pub fn draw_tooltip<'a>(
    origin: Point2<Real>,
    lines: impl Iterator<Item = &'a TooltipLine> + Clone,
    screen_bounds: Option<BoundingBox>,
    scale: f64,
) {
    const OFFSET: Real = 2.0;

    let mut origin = origin.map(|x| x.round()) + vector![OFFSET, -OFFSET] * scale;
    let mut count = 0usize;

    let Some(TextDimensions { width, .. }) = lines
        .clone()
        .map(|line| {
            count += 1;
            macroquad::text::measure_text(&line.text, Some(&RENDERED_FONT), 8, 1.0)
        })
        .max_by(|a, b| a.width.total_cmp(&b.width))
    else {
        return;
    };

    let inner_size = vector![width as Real, count as Real * 8.0 - 3.0] * scale;
    let size = inner_size + vector![1.0, 2.0] * scale;

    if let Some(screen_bounds) = screen_bounds {
        let bounds = BoundingBox::new(origin - vector![0.0, size.y], size);

        if bounds.min.y < screen_bounds.min.y + 1.0 {
            origin.y += size.y + OFFSET * scale;
        }

        if bounds.max.x > screen_bounds.max.x - 1.0 {
            origin.x -= size.x + OFFSET * scale;
        }
    }

    macroquad::shapes::draw_rectangle(
        origin.x as f32,
        (origin.y - size.y) as f32,
        size.x as f32,
        size.y as f32,
        Color::new(0.0, 0.0, 0.0, 1.0),
    );

    let inner_origin = origin + vector![1.0, -6.0] * scale;

    for (i, line) in lines.enumerate() {
        let position = inner_origin - vector![0.0, i as Real * 8.0] * scale;

        macroquad::text::draw_text_ex(
            &line.text,
            position.x as f32,
            position.y as f32,
            TextParams {
                font: Some(&RENDERED_FONT),
                font_size: 8,
                font_scale: -scale as f32,
                font_scale_aspect: -1.0,
                rotation: 0.0,
                color: line.color,
            },
        );
    }
}

#[derive(Clone, Debug)]
pub struct TooltipLine {
    pub color: Color,
    pub text: String,
}
