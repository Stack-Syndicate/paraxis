use image::{GrayImage, Luma};
use paraxis::algorithms::noise::Plexwave;
use paraxis::containers::vector::*;

const SIZE: u32 = 512 * 2;
const SEED: u64 = 1;
const FREQUENCY: f32 = 3.0;

fn gray(value: f32) -> Luma<u8> {
    Luma([(value.clamp(0.0, 1.0) * 255.0).round() as u8])
}

fn radial_height(p: Vec2) -> f32 {
    1.0 - (p - Vec2::new(0.5, 0.5)).length() / 0.5
}

fn radial_gradient(p: Vec2) -> Vec2 {
    let displacement = p - Vec2::new(0.5, 0.5);
    let r = displacement.length();
    if r < 1e-6 {
        Vec2::ZERO
    } else {
        -displacement / (r * 0.5)
    }
}

fn main() {
    let mut plex_image = GrayImage::new(SIZE, SIZE);
    let mut light_image = GrayImage::new(SIZE, SIZE);
    for y in 0..SIZE {
        for x in 0..SIZE {
            let position = Vec2::new(
                (x as f32 + 0.5) / SIZE as f32,
                ((SIZE - 1 - y) as f32 + 0.5) / SIZE as f32,
            );
            let value = Plexwave::sample(position, radial_gradient, SEED, FREQUENCY, 0.25, 1.0).0;
            plex_image.put_pixel(x, y, gray(value[0] * 0.5 + 0.5));
            light_image.put_pixel(x, y, gray(radial_height(position)));
        }
    }

    plex_image.save("plexwave.png").unwrap();
    light_image.save("light.png").unwrap();
}
