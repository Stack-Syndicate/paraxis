use image::{GrayImage, Luma};
use paraxis::algorithms::noise::Plexwave;

const SIZE: u32 = 512 * 2;
const SEED: u64 = 1;
const CELLS: f32 = 16.0;
const FREQUENCY: f32 = 3.0;

fn gray(value: f32) -> Luma<u8> {
    Luma([(value.clamp(0.0, 1.0) * 255.0).round() as u8])
}

fn radial_height(p: [f32; 2]) -> f32 {
    let c = CELLS * 0.5;
    let dx = p[0] - c;
    let dy = p[1] - c;
    1.0 - (dx * dx + dy * dy).sqrt() / c
}

fn radial_gradient(p: [f32; 2]) -> [f32; 2] {
    let c = CELLS * 0.5;
    let dx = p[0] - c;
    let dy = p[1] - c;
    let r = (dx * dx + dy * dy).sqrt();
    if r < 1e-6 {
        return [0.0, 0.0];
    }
    [-dx / (r * c), -dy / (r * c)]
}

fn main() {
    let sflow = Plexwave::new();
    let mut sflow_image = GrayImage::new(SIZE, SIZE);
    let mut light_image = GrayImage::new(SIZE, SIZE);
    for y in 0..SIZE {
        for x in 0..SIZE {
            let position = [
                (x as f32 + 0.5) / SIZE as f32 * CELLS,
                ((SIZE - 1 - y) as f32 + 0.5) / SIZE as f32 * CELLS,
            ];
            let value = sflow
                .sample(position, radial_gradient, SEED, FREQUENCY, 0.25, 1.0)
                .0;
            sflow_image.put_pixel(x, y, gray(value[0] * 0.5 + 0.5));
            light_image.put_pixel(x, y, gray(radial_height(position)));
        }
    }
    sflow_image.save("plexwave.png").unwrap();
    light_image.save("light.png").unwrap();
}
