use crate::{
    algorithms::hash::{hash_cell, hash_to_slice},
    containers::slice::Slice,
};

use crate::algorithms::interp::{lerp, smootherstep, smootherstep_derivative};

fn scale<const N: usize>() -> f32 {
    let mut scale = 2.0 / (N as f32).sqrt() * (N as f32).powf(0.75);
    if N > 7 {
        scale /= 1.15
    } else if N > 1 {
        scale /= 1.35;
    }
    scale
}

pub trait Noise<const N: usize> {
    fn sample(&self, position: [f32; N]) -> f32;
    fn sample_gradient(&self, position: [f32; N]) -> [f32; N];
}

#[derive(Debug, Clone, Copy)]
pub struct Perlin {
    frequency: f32,
    pub seed: u64,
}
impl Perlin {
    pub fn new(frequency: f32, seed: u64) -> Self {
        Self { frequency, seed }
    }
    fn grads_and_diffs<const N: usize>(
        &self,
        scaled_position: [f32; N],
    ) -> (Vec<[f32; N]>, Vec<[f32; N]>) {
        let bottom_left = scaled_position.map(|sp| sp.floor());
        let cell_bounds = <[f32]>::hypercube_corners(bottom_left);
        let grads: Vec<[f32; N]> = cell_bounds
            .iter()
            .map(|cb| hash_to_slice(hash_cell(*cb, self.seed), self.seed))
            .collect();
        let diffs: Vec<[f32; N]> = cell_bounds
            .iter()
            .map(|cb| <[f32]>::zip_map(scaled_position, *cb, |sp, c| sp - c))
            .collect();
        (grads, diffs)
    }
}
impl<const N: usize> Noise<N> for Perlin {
    fn sample(&self, position: [f32; N]) -> f32 {
        let scaled_position: [f32; N] = position.map(|p| p * self.frequency);
        let (grads, diffs) = self.grads_and_diffs(scaled_position);
        let mut contributions: Vec<f32> = grads
            .iter()
            .zip(&diffs)
            .map(|(grad, diff)| grad.dot(diff))
            .collect();
        let quintic_fade = diffs[0].map(smootherstep);
        for fade in quintic_fade {
            contributions = contributions
                .chunks(2)
                .map(|pair| lerp(pair[0], pair[1], fade))
                .collect();
        }
        scale::<N>() * contributions[0]
    }
    fn sample_gradient(&self, position: [f32; N]) -> [f32; N] {
        let scaled_position: [f32; N] = position.map(|p| p * self.frequency);
        let (grads, diffs) = self.grads_and_diffs(scaled_position);
        let mut contributions: Vec<(f32, [f32; N])> = grads
            .iter()
            .zip(&diffs)
            .map(|(grad, diff)| (grad.dot(diff), *grad))
            .collect();
        let quintic_fade = diffs[0].map(smootherstep);
        let fade_derivative = diffs[0].map(smootherstep_derivative);
        for axis in 0..N {
            contributions = contributions
                .chunks(2)
                .map(|pair| {
                    let (low, low_grad) = pair[0];
                    let (high, high_grad) = pair[1];
                    let mut grad = [0.0; N];
                    low_grad.lerp_into(&high_grad, quintic_fade[axis], &mut grad);
                    grad[axis] += fade_derivative[axis] * (high - low);
                    (lerp(low, high, quintic_fade[axis]), grad)
                })
                .collect();
        }
        let scale = scale::<N>() * self.frequency;
        contributions[0].1.map(|g| g * scale)
    }
}
