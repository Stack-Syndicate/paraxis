use crate::containers::slice::Slice;
use rapidhash::v3::{RapidSecrets, RapidStreamHasherV3, rapidhash_v3_seeded};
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
        let mut contributions = Vec::with_capacity(corner_count);
        for mask in 0..corner_count {
            let mut corner = cell_origin;
            for axis in 0..N {
                if mask & (1 << axis) != 0 {
                    corner[axis] += 1.0;
                }
            }
            let byte_chunks = corner.map(|x| x.to_le_bytes());
            let bytes = byte_chunks.as_flattened();
            let hash = rapidhash_v3_seeded(bytes, &hash_secrets);
            let mut gradient = [0.0; N];
            for axis in 0..N {
                let mut hasher = RapidStreamHasherV3::new(&hash_secrets);
                hasher.write(&hash.to_le_bytes());
                hasher.write(&(axis as u64).to_le_bytes());
                let z = hasher.finish();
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
            *component *= frequency * 2.0;
        }
        (value * 2.0, gradient)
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
        let mut amplitude_sum = 0.0;
        let mut result = 0.0;
        let mut result_grad = [0.0; N];

        for _ in 0..octaves {
            let (value, gradient) = Self::sample(position, seed, frequency);

            result += value * amplitude;

            for axis in 0..N {
                result_grad[axis] += gradient[axis] * amplitude;
            }

            amplitude_sum += amplitude;
            frequency *= lacunarity;
            amplitude *= gain;
        }

        if amplitude_sum > 0.0 {
            result /= amplitude_sum;

            for component in &mut result_grad {
                *component /= amplitude_sum;
            }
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
        normalization: f32,
    ) -> ([f32; 2], [[f32; 2]; 2], [f32; 2]) {
        let length = direction[0].hypot(direction[1]);
        let direction = if length > 1e-10 {
            [direction[0] / length, direction[1] / length]
        } else {
            [0.0, 0.0]
        };
        let side_direction = [
            -direction[1] * frequency * TAU,
            direction[0] * frequency * TAU,
        ];
        let (value, gradient, _) = self.sample(
            position,
            |_| direction,
            seed,
            frequency,
            offset,
            normalization,
        );
        (value, gradient, side_direction)
    }

    pub fn sample(
        &self,
        position: [f32; 2],
        direction_noise: impl Fn([f32; 2]) -> [f32; 2],
        seed: u64,
        frequency: f32,
        offset: f32,
        normalization: f32,
    ) -> ([f32; 2], [[f32; 2]; 2], [f32; 2]) {
        let sqrt_3 = 3.0f32.sqrt();
        let spacing = (2.0 / sqrt_3).sqrt();
        let support = 2.0 * spacing;
        let support_squared = support * support;
        let lattice_position = [
            (position[0] - position[1] / sqrt_3) / spacing,
            position[1] * 2.0 / (sqrt_3 * spacing),
        ];
        let cell = lattice_position.map(|p| p.floor() as i32);
        let hash_secrets = RapidSecrets::seed(seed);
        let reach = support + spacing / sqrt_3;
        let range = (2.0 * reach / (sqrt_3 * spacing)).ceil() as i32 + 2;
        let tau_frequency = TAU * frequency;
        let mut phase_sum = [0.0f32; 2];
        let mut phase_gradient = [[0.0f32; 2]; 2];
        let mut weight_sum = 0.0f32;
        let mut weight_gradient = [0.0f32; 2];
        let mut side_sum = [0.0f32; 2];
        for i in -range..=range {
            for j in -range..=range {
                let x = cell[0] + i;
                let y = cell[1] + j;
                let triangles = [
                    [[x, y], [x + 1, y], [x, y + 1]],
                    [[x + 1, y + 1], [x + 1, y], [x, y + 1]],
                ];
                for (triangle_index, triangle) in triangles.iter().enumerate() {
                    let mut bytes = [0u8; 12];
                    bytes[0..4].copy_from_slice(&x.to_le_bytes());
                    bytes[4..8].copy_from_slice(&y.to_le_bytes());
                    bytes[8..12].copy_from_slice(&(triangle_index as u32).to_le_bytes());
                    let hash = rapidhash_v3_seeded(&bytes, &hash_secrets);
                    let random_a = hash as u32 as f32 / 4294967296.0;
                    let random_b = (hash >> 32) as u32 as f32 / 4294967296.0;
                    let sqrt_a = random_a.sqrt();
                    let barycentric = [1.0 - sqrt_a, sqrt_a * (1.0 - random_b), sqrt_a * random_b];
                    let vertices = triangle.map(|vertex| {
                        [
                            (vertex[0] as f32 + vertex[1] as f32 * 0.5) * spacing,
                            vertex[1] as f32 * (sqrt_3 * 0.5) * spacing,
                        ]
                    });
                    let pivot = [
                        vertices[0][0] * barycentric[0]
                            + vertices[1][0] * barycentric[1]
                            + vertices[2][0] * barycentric[2],
                        vertices[0][1] * barycentric[0]
                            + vertices[1][1] * barycentric[1]
                            + vertices[2][1] * barycentric[2],
                    ];
                    let displacement = [position[0] - pivot[0], position[1] - pivot[1]];
                    let distance_squared =
                        displacement[0] * displacement[0] + displacement[1] * displacement[1];
                    if distance_squared >= support_squared {
                        continue;
                    }

                    let r = (distance_squared / support_squared).sqrt();
                    let t = 1.0 - r;
                    let weight = t.powi(4) * (4.0 * r + 1.0);
                    if weight <= 0.0 {
                        continue;
                    }

                    let weight_derivative = -20.0 * t.powi(3) / support_squared;
                    let dw = [
                        weight_derivative * displacement[0],
                        weight_derivative * displacement[1],
                    ];
                    let mut direction = direction_noise(pivot);
                    let length = direction[0].hypot(direction[1]);
                    if length <= 1e-10 {
                        continue;
                    }

                    direction[0] /= length;
                    direction[1] /= length;
                    let side_direction =
                        [-direction[1] * tau_frequency, direction[0] * tau_frequency];
                    let phase = displacement[0] * side_direction[0]
                        + displacement[1] * side_direction[1]
                        + offset * TAU;
                    let (sin_phase, cos_phase) = phase.sin_cos();
                    phase_sum[0] += cos_phase * weight;
                    phase_sum[1] += sin_phase * weight;
                    for axis in 0..2 {
                        let phase_derivative = side_direction[axis];
                        phase_gradient[axis][0] +=
                            dw[axis] * cos_phase - weight * sin_phase * phase_derivative;
                        phase_gradient[axis][1] +=
                            dw[axis] * sin_phase + weight * cos_phase * phase_derivative;
                        weight_gradient[axis] += dw[axis];
                    }

                    weight_sum += weight;
                    side_sum[0] += side_direction[0] * weight;
                    side_sum[1] += side_direction[1] * weight;
                }
            }
        }

        if weight_sum <= 0.0 {
            return ([0.0; 2], [[0.0; 2]; 2], [0.0; 2]);
        }

        let inverse_weight = 1.0 / weight_sum;
        let average = [phase_sum[0] * inverse_weight, phase_sum[1] * inverse_weight];
        let mut gradient = [[0.0f32; 2]; 2];
        for axis in 0..2 {
            gradient[axis][0] =
                (phase_gradient[axis][0] - average[0] * weight_gradient[axis]) * inverse_weight;
            gradient[axis][1] =
                (phase_gradient[axis][1] - average[1] * weight_gradient[axis]) * inverse_weight;
        }

        let magnitude = average[0].hypot(average[1]);
        let minimum_magnitude = (1.0 - normalization).max(1e-6);
        let value;
        if magnitude > minimum_magnitude {
            let inverse_magnitude = 1.0 / magnitude;
            value = [
                average[0] * inverse_magnitude,
                average[1] * inverse_magnitude,
            ];
            for axis in 0..2 {
                let projection = value[0] * gradient[axis][0] + value[1] * gradient[axis][1];
                gradient[axis][0] = (gradient[axis][0] - value[0] * projection) * inverse_magnitude;
                gradient[axis][1] = (gradient[axis][1] - value[1] * projection) * inverse_magnitude;
            }
        } else {
            let inverse_magnitude = 1.0 / minimum_magnitude;
            value = [
                average[0] * inverse_magnitude,
                average[1] * inverse_magnitude,
            ];
            for axis in 0..2 {
                gradient[axis][0] *= inverse_magnitude;
                gradient[axis][1] *= inverse_magnitude;
            }
        }

        let side_direction = [side_sum[0] * inverse_weight, side_sum[1] * inverse_weight];
        (value, gradient, side_direction)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ErosionResult {
    pub height: f32,
    pub delta: [f32; 3],
    pub magnitude: f32,
    pub ridge_map: f32,
    pub debug: f32,
}

pub struct Erosion {
    pub octaves: u32,
    pub scale: f32,
    pub strength: f32,
    pub lacunarity: f32,
    pub gain: f32,
    pub detail: f32,
    pub onset: [f32; 4],
    pub rounding: [f32; 4],
    pub gully_weight: f32,
    pub height_range: [f32; 2],
    pub assumed_slope: [f32; 2],
    pub cell_scale: f32,
    pub normalization: f32,
    pub fade_target_base: f32,
}

impl Erosion {
    pub fn new() -> Self {
        Self {
            octaves: 3,
            scale: 0.05,
            strength: 0.35,
            lacunarity: 2.0,
            gain: 0.8,
            detail: 5.0,
            onset: [0.5, 1.0, 2.8, 1.5],
            rounding: [1.5, 0.0, 0.25, 1.5],
            gully_weight: 0.35,
            height_range: [-1.0, 1.0],
            assumed_slope: [0.7, 1.0],
            cell_scale: 0.5,
            normalization: 0.8,
            fade_target_base: 0.5,
        }
    }
    pub fn sample(
        &self,
        base_terrain: impl Fn([f32; 2], u64, f32) -> (f32, [f32; 2]),
        position: [f32; 2],
        seed: u64,
        base_frequency: f32,
    ) -> f32 {
        self.sample_detailed(base_terrain, position, seed, base_frequency)
            .height
    }

    pub fn sample_detailed(
        &self,
        base_terrain: impl Fn([f32; 2], u64, f32) -> (f32, [f32; 2]),
        position: [f32; 2],
        seed: u64,
        base_frequency: f32,
    ) -> ErosionResult {
        const EPS: f32 = 1.0e-10;

        let (height, gradient) = base_terrain(position, seed, base_frequency);
        let input_height_slope = [height, gradient[0], gradient[1]];
        let mut height_slope = input_height_slope;
        let mut fade_target = self.fade_target_base;
        let mut strength = self.strength * self.scale;
        let mut frequency = 1.0 / (self.scale * self.cell_scale);
        let mut rounding_mult = 1.0;

        let slope_length = gradient[0].hypot(gradient[1]).max(EPS);
        let rounding_for_input = (self.rounding[1]
            + (self.rounding[0] - self.rounding[1]) * (fade_target + 0.5).clamp(0.0, 1.0)
            - self.rounding[2])
            .max(0.0);

        let smooth_step = |value: f32, smooth_width: f32| -> f32 {
            let t = value.clamp(0.0, 1.0);
            if smooth_width <= EPS {
                t
            } else if t >= smooth_width {
                t - 0.5 * smooth_width
            } else {
                0.5 * t * t / smooth_width
            }
        };

        let smooth_start = smooth_step(
            slope_length * self.onset[0],
            rounding_for_input * self.onset[0],
        );
        let mut combi_mask = 1.0 - (1.0 - smooth_start).powi(2);

        let ridge_t = (slope_length * self.onset[2]).clamp(0.0, 1.0);
        let mut ridge_map_combi_mask = 1.0 - (1.0 - ridge_t).powi(2);
        let mut ridge_map_fade_target = fade_target;

        let mut gully_slope = [gradient[0], gradient[1]];
        let assumed = [
            gully_slope[0] / slope_length * self.assumed_slope[0],
            gully_slope[1] / slope_length * self.assumed_slope[0],
        ];
        gully_slope[0] += (assumed[0] - gully_slope[0]) * self.assumed_slope[1];
        gully_slope[1] += (assumed[1] - gully_slope[1]) * self.assumed_slope[1];

        let mut magnitude = 0.0;
        let mut debug = fade_target;
        let plexwave = Plexwave::new();

        for _ in 0..self.octaves {
            let gully_length = gully_slope[0].hypot(gully_slope[1]);
            let direction = if gully_length > EPS {
                [gully_slope[0] / gully_length, gully_slope[1] / gully_length]
            } else {
                [0.0, 0.0]
            };

            let (cos_sin, _, side_direction) = plexwave.sample_simple(
                [position[0] * frequency, position[1] * frequency],
                direction,
                seed,
                self.cell_scale,
                0.25,
                self.normalization,
            );

            let p_zw = [
                -side_direction[0] * frequency,
                -side_direction[1] * frequency,
            ];
            let sloping = cos_sin[1].abs();
            let sign = cos_sin[1].signum();

            gully_slope[0] += sign * p_zw[0] * strength * self.gully_weight;
            gully_slope[1] += sign * p_zw[1] * strength * self.gully_weight;

            let gullies = [cos_sin[0], cos_sin[1] * p_zw[0], cos_sin[1] * p_zw[1]];
            let faded_gullies = [
                fade_target + (gullies[0] * self.gully_weight - fade_target) * combi_mask,
                gullies[1] * self.gully_weight * combi_mask,
                gullies[2] * self.gully_weight * combi_mask,
            ];

            height_slope[0] += faded_gullies[0] * strength;
            height_slope[1] += faded_gullies[1] * strength;
            height_slope[2] += faded_gullies[2] * strength;
            magnitude += strength;
            fade_target = faded_gullies[0];
            debug = fade_target;

            let rounding_for_octave = (self.rounding[1]
                + (self.rounding[0] - self.rounding[1]) * (cos_sin[0] + 0.5).clamp(0.0, 1.0)
                - rounding_mult)
                .max(0.0);
            let octave_smooth =
                smooth_step(sloping * self.onset[1], rounding_for_octave * self.onset[1]);
            let new_mask = 1.0 - (1.0 - octave_smooth).powi(2);
            let inverse_mask = 1.0 - (1.0 - combi_mask.clamp(0.0, 1.0)).powf(self.detail);
            combi_mask = inverse_mask * new_mask;

            ridge_map_fade_target += (gullies[0] - ridge_map_fade_target) * ridge_map_combi_mask;
            let ridge_t = (sloping * self.onset[3]).clamp(0.0, 1.0);
            let new_ridge_map_mask = 1.0 - (1.0 - ridge_t).powi(2);
            ridge_map_combi_mask *= new_ridge_map_mask;

            strength *= self.gain;
            frequency *= self.lacunarity;
            rounding_mult *= self.rounding[3];
        }

        let ridge_map = ridge_map_fade_target * (1.0 - ridge_map_combi_mask);
        let delta = [
            height_slope[0] - input_height_slope[0],
            height_slope[1] - input_height_slope[1],
            height_slope[2] - input_height_slope[2],
        ];

        ErosionResult {
            height: height_slope[0],
            delta,
            magnitude,
            ridge_map,
            debug,
        }
    }
}
