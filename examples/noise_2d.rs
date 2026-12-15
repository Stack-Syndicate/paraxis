use image::{GrayImage, Luma};
use paraxis::algorithms::noise::Perlin;
use paraxis::containers::vector::*;

const SIZE: u32 = 512 * 2;
const SEED: u64 = 32;
const FREQUENCY: f32 = 8.0;

fn gray(value: f32) -> Luma<u8> {
    Luma([(value.clamp(0.0, 1.0) * 255.0).round() as u8])
}

fn main() {
    let mut image = GrayImage::new(SIZE, SIZE);
    for y in 0..SIZE {
        for x in 0..SIZE {
            let position = Vec2::new(
                (x as f32 + 0.5) / SIZE as f32,
                ((SIZE - 1 - y) as f32 + 0.5) / SIZE as f32,
            );
            let value = Perlin::sample_2d(position, SEED, FREQUENCY);
            image.put_pixel(x, y, gray(value.0 * 0.5 + 0.5));
        }
    }
    image.save("noise2d.png").unwrap();
}
