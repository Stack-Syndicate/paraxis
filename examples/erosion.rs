use image::{GrayImage, Luma};
use paraxis::algorithms::noise::{Erosion, Perlin};

const SIZE: u32 = 512;
const SEED: u64 = 1;
const EXTENT: f32 = 1.0;
const BASE_FREQUENCY: f32 = 3.0;
const BASE_OCTAVES: usize = 5;
const BASE_LACUNARITY: f32 = 2.0;
const BASE_GAIN: f32 = 0.1;
const HEIGHT_SCALE: f32 = 1.0;

fn gray(value: f32) -> Luma<u8> {
    Luma([(value.clamp(0.0, 1.0) * 255.0).round() as u8])
}

fn base_terrain(position: [f32; 2], seed: u64, frequency: f32) -> (f32, [f32; 2]) {
    let (noise, gradient) = Perlin::sample_octaves(
        position,
        seed,
        frequency,
        BASE_OCTAVES,
        BASE_LACUNARITY,
        BASE_GAIN,
    );

    let height = (noise * HEIGHT_SCALE + 1.0) * 0.5;
    let gradient = [
        gradient[0] * HEIGHT_SCALE * 0.5,
        gradient[1] * HEIGHT_SCALE * 0.5,
    ];

    (height, gradient)
}

fn main() {
    let erosion = Erosion::new();

    let mut base_image = GrayImage::new(SIZE, SIZE);
    let mut eroded_image = GrayImage::new(SIZE, SIZE);

    let mut base_min = f32::INFINITY;
    let mut base_max = f32::NEG_INFINITY;
    let mut eroded_min = f32::INFINITY;
    let mut eroded_max = f32::NEG_INFINITY;

    for y in 0..SIZE {
        for x in 0..SIZE {
            let position = [
                (x as f32 + 0.5) / SIZE as f32 * EXTENT,
                ((SIZE - 1 - y) as f32 + 0.5) / SIZE as f32 * EXTENT,
            ];

            let (base_height, _) = base_terrain(position, SEED, BASE_FREQUENCY);
            let result = erosion.sample_detailed(base_terrain, position, SEED, BASE_FREQUENCY);

            base_min = base_min.min(base_height);
            base_max = base_max.max(base_height);
            eroded_min = eroded_min.min(result.height);
            eroded_max = eroded_max.max(result.height);

            base_image.put_pixel(x, y, gray(base_height));
            eroded_image.put_pixel(x, y, gray(result.height));
        }
    }

    println!("Base terrain: min = {base_min:.6}, max = {base_max:.6}");
    println!("Eroded terrain: min = {eroded_min:.6}, max = {eroded_max:.6}");

    base_image.save("base.png").unwrap();
    eroded_image.save("eroded.png").unwrap();
}
