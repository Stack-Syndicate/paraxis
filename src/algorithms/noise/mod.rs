use crate::containers::slice::Slice;
use rapidhash::v3::{RapidSecrets, rapidhash_v3_seeded};
use std::f32::consts::TAU;

pub struct Perlin {}

impl Perlin {
    pub fn new() -> Self {
        Self {}
    }

    pub fn sample<const N: usize>(
        position: [f32; N],
        seed: u64,
        frequency: f32,
    ) -> (f32, [f32; N]) {
        assert!(
            N < usize::BITS as usize,
            "Perlin dimension must be smaller than the number of usize bits"
        );

        let hash_secrets = RapidSecrets::seed(seed);
        let position = position.map(|p| p * frequency);
        let cell_origin = position.map(|p| p.floor());

        let mut local_position = [0.0; N];
        for axis in 0..N {
            local_position[axis] = position[axis] - cell_origin[axis];
        }

        let corner_count = 1 << N;
        let mut corners = Vec::with_capacity(corner_count);

        for mask in 0..corner_count {
            let mut corner = cell_origin;

            for axis in 0..N {
                if mask & (1 << axis) != 0 {
                    corner[axis] += 1.0;
                }
            }

            corners.push(corner);
        }

        let mut contributions = Vec::with_capacity(corner_count);

        for corner in &corners {
            let mut bytes = Vec::with_capacity(N * 4);

            for x in corner {
                bytes.extend_from_slice(&x.to_le_bytes());
            }

            let hash = rapidhash_v3_seeded(&bytes, &hash_secrets);
            let mut gradient = [0.0; N];

            for axis in 0..N {
                let mut z =
                    hash.wrapping_add((axis as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15));

                z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
                z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
                z ^= z >> 31;

                gradient[axis] = (z >> 40) as f32 / (1u64 << 24) as f32 * 2.0 - 1.0;
            }

            let length = gradient.dot(&gradient).sqrt();

            if length > 1e-10 {
                for component in &mut gradient {
                    *component /= length;
                }
            } else if N > 0 {
                gradient[0] = 1.0;
            }

            let mut difference = [0.0; N];

            for axis in 0..N {
                difference[axis] = local_position[axis] - (corner[axis] - cell_origin[axis]);
            }

            let value = gradient.dot(&difference);
            contributions.push((value, gradient));
        }

        let fade = |t: f32| 6.0 * t.powf(5.0) - 15.0 * t.powf(4.0) + 10.0 * t.powf(3.0);
        let fade_grad = |t: f32| 30.0 * t.powf(2.0) * (t - 1.0).powf(2.0);

        let combine = |a: (f32, [f32; N]), b: (f32, [f32; N]), t: f32, axis: usize| {
            let f = fade(t);
            let fd = fade_grad(t);
            let value = a.0 + f * (b.0 - a.0);
            let mut gradient = [0.0; N];

            for other_axis in 0..N {
                gradient[other_axis] = a.1[other_axis] + f * (b.1[other_axis] - a.1[other_axis]);

                if other_axis == axis {
                    gradient[axis] += fd * (b.0 - a.0);
                }
            }

            (value, gradient)
        };

        for axis in 0..N {
            let mut next = Vec::with_capacity(contributions.len() / 2);

            for pair in contributions.chunks_exact(2) {
                next.push(combine(pair[0], pair[1], local_position[axis], axis));
            }

            contributions = next;
        }

        let (value, mut gradient) = contributions[0];

        for component in &mut gradient {
            *component *= frequency;
        }

        (value, gradient)
    }

    pub fn sample_octaves<const N: usize>(
        position: [f32; N],
        seed: u64,
        frequency: f32,
        octaves: usize,
        lacunarity: f32,
        gain: f32,
    ) -> (f32, [f32; N]) {
        let mut frequency = frequency;
        let mut amplitude = 1.0;
        let mut result = 0.0;
        let mut result_grad = [0.0; N];

        for _ in 0..octaves {
            let (value, gradient) = Self::sample(position, seed, frequency);

            result += value * amplitude;

            for axis in 0..N {
                result_grad[axis] += gradient[axis] * amplitude;
            }

            frequency *= lacunarity;
            amplitude *= gain;
        }

        (result, result_grad)
    }
}

pub struct Plexwave {}
impl Plexwave {
    pub fn new() -> Self {
        Self {}
    }
    pub fn sample_simple(
        &self,
        position: [f32; 2],
        direction: [f32; 2],
        seed: u64,
        frequency: f32,
        offset: f32,
    ) -> [f32; 2] {
        self.sample(position, |_| direction, seed, frequency, offset)
    }

    pub fn sample(
        &self,
        position: [f32; 2],
        direction_noise: impl Fn([f32; 2]) -> [f32; 2],
        seed: u64,
        frequency: f32,
        offset: f32,
    ) -> [f32; 2] {
        let sqrt_3 = 3.0f32.sqrt();
        let spacing = (2.0 / sqrt_3).sqrt();
        let unit = [position[0] / spacing, position[1] / spacing];
        let lattice_position = [unit[0] - unit[1] / sqrt_3, unit[1] * 2.0 / sqrt_3];
        let cell = lattice_position.map(|p| p.floor() as i32);
        let hash_secrets = RapidSecrets::seed(seed);
        let reach = 1.5 + spacing * 0.5 * 2.0f32.sqrt();
        let reach_squared = reach * reach;
        let cells = (-2..=2)
            .flat_map(|i| (-2..=2).map(move |j| (i, j)))
            .filter_map(|(i, j)| {
                let vertex = [cell[0] + i, cell[1] + j];
                let lattice_site = [
                    (vertex[0] as f32 + vertex[1] as f32 * 0.5) * spacing,
                    vertex[1] as f32 * (sqrt_3 * 0.5) * spacing,
                ];
                let dx = position[0] - lattice_site[0];
                let dy = position[1] - lattice_site[1];
                if dx * dx + dy * dy > reach_squared {
                    return None;
                }
                let mut bytes = [0u8; 8];
                bytes[..4].copy_from_slice(&vertex[0].to_le_bytes());
                bytes[4..].copy_from_slice(&vertex[1].to_le_bytes());
                let hash = rapidhash_v3_seeded(&bytes, &hash_secrets);
                let random_offset = [
                    hash as u32 as f32 / u32::MAX as f32 - 0.5,
                    (hash >> 32) as u32 as f32 / u32::MAX as f32 - 0.5,
                ];
                let cell_point = [
                    lattice_site[0] + random_offset[0] * spacing,
                    lattice_site[1] + random_offset[1] * spacing,
                ];
                let displacement = [position[0] - cell_point[0], position[1] - cell_point[1]];
                Some((cell_point, displacement))
            });
        let mut phase_dir = [0.0, 0.0];
        let mut weight_sum = 0.0;
        for (cell_point, displacement) in cells {
            let distance_squared =
                displacement[0] * displacement[0] + displacement[1] * displacement[1];
            let support = 2.0 * spacing;
            let r = (distance_squared / (support * support)).sqrt();
            let t = (1.0 - r).max(0.0);
            let weight = t.powi(4) * (4.0 * r + 1.0);
            if weight == 0.0 {
                continue;
            }
            let mut direction = direction_noise(cell_point);
            let length = (direction[0] * direction[0] + direction[1] * direction[1]).sqrt();
            if length > 1e-10 {
                direction = [direction[0] / length, direction[1] / length];
            }
            let side_direction = [
                -direction[1] * frequency * TAU,
                direction[0] * frequency * TAU,
            ];
            let phase = displacement[0] * side_direction[0]
                + displacement[1] * side_direction[1]
                + offset * TAU;
            phase_dir[0] += phase.cos() * weight;
            phase_dir[1] += phase.sin() * weight;
            weight_sum += weight;
        }
        if weight_sum == 0.0 {
            return [0.0, 0.0];
        }
        let mut value = [phase_dir[0] / weight_sum, phase_dir[1] / weight_sum];
        let magnitude = (value[0] * value[0] + value[1] * value[1]).sqrt();
        let divisor = magnitude.max(1e-6);
        value[0] /= divisor;
        value[1] /= divisor;
        value
    }
}

// #[derive(Clone, Copy, Debug, PartialEq)]
// pub struct ErosionResult {
//     pub height: f32,
//     pub delta: [f32; 3],
//     pub magnitude: f32,
//     pub ridge_map: f32,
//     pub debug: f32,
// }

// pub struct Erosion {
//     pub octaves: u32,
//     pub scale: f32,
//     pub strength: f32,
//     pub lacunarity: f32,
//     pub gain: f32,
//     pub detail: f32,
//     pub onset: [f32; 4],
//     pub rounding: [f32; 4],
//     pub gully_weight: f32,
//     pub height_range: [f32; 2],
//     pub assumed_slope: [f32; 2],
//     pub cell_scale: f32,
//     pub normalization: f32,
// }
//
// impl Erosion {
//     pub fn new() -> Self {
//         Self {
//             octaves: 5,
//             scale: 0.15,
//             strength: 0.22,
//             lacunarity: 2.0,
//             gain: 0.5,
//             detail: 1.5,
//             onset: [1.25, 1.25, 2.8, 1.5],
//             rounding: [0.1, 0.0, 0.1, 2.0],
//             gully_weight: 0.5,
//             height_range: [-1.0, 1.0],
//             assumed_slope: [0.7, 1.0],
//             cell_scale: 0.7,
//             normalization: 0.5,
//         }
//     }
//
//     pub fn sample(
//         &self,
//         base_terrain: impl Fn([f32; 2], u64, f32) -> (f32, [f32; 2]),
//         position: [f32; 2],
//         seed: u64,
//         base_frequency: f32,
//     ) -> f32 {
//         self.sample_detailed(base_terrain, position, seed, base_frequency)
//             .height
//     }
//
//     pub fn sample_detailed(
//         &self,
//         base_terrain: impl Fn([f32; 2], u64, f32) -> (f32, [f32; 2]),
//         position: [f32; 2],
//         seed: u64,
//         base_frequency: f32,
//     ) -> ErosionResult {
//         let sflow = SimplexFlow::new();
//         let (height, gradient) = base_terrain(position, seed, base_frequency);
//
//         let [low, high] = self.height_range;
//         let height_span = high - low;
//
//         let mut fade_target = if height_span.abs() > 1e-10 {
//             (((height - low) / height_span) * 2.0 - 1.0).clamp(-1.0, 1.0)
//         } else {
//             0.0
//         };
//
//         let input_height_slope = [height, gradient[0], gradient[1]];
//         let mut height_slope = input_height_slope;
//         let slope_length = gradient.dot(&gradient).sqrt().max(1e-10);
//
//         let ease_out = |t: f32| {
//             let t = 1.0 - t.clamp(0.0, 1.0);
//             1.0 - t * t
//         };
//
//         let smooth_start = |t: f32, smoothing: f32| {
//             if t >= smoothing {
//                 t - 0.5 * smoothing
//             } else {
//                 0.5 * t * t / smoothing
//             }
//         };
//
//         let rounding_for_input = lerp(
//             self.rounding[1],
//             self.rounding[0],
//             (fade_target + 0.5).clamp(0.0, 1.0),
//         ) * self.rounding[2];
//
//         let mut combi_mask = ease_out(smooth_start(
//             slope_length * self.onset[0],
//             rounding_for_input * self.onset[0],
//         ));
//
//         let mut ridge_map_combi_mask = ease_out(slope_length * self.onset[2]);
//         let mut ridge_map_fade_target = fade_target;
//
//         let normalized_gradient = [gradient[0] / slope_length, gradient[1] / slope_length];
//
//         let assumed_gradient = [
//             normalized_gradient[0] * self.assumed_slope[0],
//             normalized_gradient[1] * self.assumed_slope[0],
//         ];
//
//         let mut gully_slope = [
//             gradient[0] + (assumed_gradient[0] - gradient[0]) * self.assumed_slope[1],
//             gradient[1] + (assumed_gradient[1] - gradient[1]) * self.assumed_slope[1],
//         ];
//
//         let mut frequency = 1.0 / (self.scale * self.cell_scale);
//         let mut strength = self.strength * self.scale;
//         let mut magnitude = 0.0;
//         let mut rounding_mult = 1.0;
//
//         for _ in 0..self.octaves {
//             let direction_length = gully_slope.dot(&gully_slope).sqrt();
//
//             let direction = if direction_length > 1e-10 {
//                 [
//                     gully_slope[0] / direction_length,
//                     gully_slope[1] / direction_length,
//                 ]
//             } else {
//                 gully_slope
//             };
//
//             let (cos_sin, side_direction) = sflow.sample_simple(
//                 position,
//                 direction,
//                 frequency,
//                 self.cell_scale,
//                 self.normalization,
//             );
//
//             let p_zw = [
//                 -side_direction[0] * frequency,
//                 -side_direction[1] * frequency,
//             ];
//
//             let sloping = cos_sin[1].abs();
//
//             let sine_sign = if cos_sin[1] > 0.0 {
//                 1.0
//             } else if cos_sin[1] < 0.0 {
//                 -1.0
//             } else {
//                 0.0
//             };
//
//             gully_slope[0] += sine_sign * p_zw[0] * strength * self.gully_weight;
//             gully_slope[1] += sine_sign * p_zw[1] * strength * self.gully_weight;
//
//             let octave_height_slope = [cos_sin[0], cos_sin[1] * p_zw[0], cos_sin[1] * p_zw[1]];
//
//             let faded = [
//                 fade_target
//                     + (octave_height_slope[0] * self.gully_weight - fade_target) * combi_mask,
//                 octave_height_slope[1] * self.gully_weight * combi_mask,
//                 octave_height_slope[2] * self.gully_weight * combi_mask,
//             ];
//
//             height_slope[0] += faded[0] * strength;
//             height_slope[1] += faded[1] * strength;
//             height_slope[2] += faded[2] * strength;
//
//             magnitude += strength;
//             fade_target = faded[0];
//
//             let rounding_for_octave = lerp(
//                 self.rounding[1],
//                 self.rounding[0],
//                 (cos_sin[0] + 0.5).clamp(0.0, 1.0),
//             ) * rounding_mult;
//
//             let new_mask = ease_out(smooth_start(
//                 sloping * self.onset[1],
//                 rounding_for_octave * self.onset[1],
//             ));
//
//             let mut mask = 1.0 - combi_mask.clamp(0.0, 1.0);
//             mask = 1.0 - mask.powf(self.detail);
//             combi_mask = mask * new_mask;
//
//             ridge_map_fade_target = lerp(
//                 ridge_map_fade_target,
//                 octave_height_slope[0],
//                 ridge_map_combi_mask,
//             );
//
//             let new_ridge_mask = ease_out(sloping * self.onset[3]);
//             ridge_map_combi_mask *= new_ridge_mask;
//
//             strength *= self.gain;
//             frequency *= self.lacunarity;
//             rounding_mult *= self.rounding[3];
//         }
//
//         ErosionResult {
//             height: height_slope[0],
//             delta: [
//                 height_slope[0] - input_height_slope[0],
//                 height_slope[1] - input_height_slope[1],
//                 height_slope[2] - input_height_slope[2],
//             ],
//             magnitude,
//             ridge_map: ridge_map_fade_target * (1.0 - ridge_map_combi_mask),
//             debug: fade_target,
//         }
//     }
// }
