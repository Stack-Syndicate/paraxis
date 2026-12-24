use crate::{
    algorithms::{
        hash::splitmix64,
        interp::{quadratic_ease_out, quadratic_ramp, quintic, quintic_derivative},
    },
    containers::vector::*,
};
use rapidhash::v3::{RapidSecrets, rapidhash_v3_seeded};
use std::{array::from_fn, f32::consts::TAU};

pub struct Perlin {}
impl Perlin {
    pub fn sample_2d(position: Vec2, seed: u64, frequency: f32) -> (f32, Vec2) {
        let hash_secrets = RapidSecrets::seed(seed);
        let position = position * frequency;
        let cell_origin = position.floor();
        let local_position = position - cell_origin;
        let mut contributions = Vec::with_capacity(4);
        let corners = [
            cell_origin,
            cell_origin + Vec2::new(1.0, 0.0),
            cell_origin + Vec2::new(0.0, 1.0),
            cell_origin + Vec2::new(1.0, 1.0),
        ];
        for corner in corners {
            let byte_chunks = corner.to_array().map(|x| x.to_le_bytes());
            let mut hash = rapidhash_v3_seeded(byte_chunks.as_flattened(), &hash_secrets);
            let mut gradient = Vec2::from_array(from_fn(|_| {
                (splitmix64(&mut hash) >> 40) as f32 * (1.0 / 8_388_608.0) - 1.0
            }));
            gradient = gradient.normalize();
            let difference = local_position - (corner - cell_origin);
            contributions.push((gradient.dot(difference), gradient));
        }
        let combine = |a: (f32, Vec2), b: (f32, Vec2), t: f32, axis: usize| {
            let f = quintic(t);
            let fd = quintic_derivative(t);
            let value = a.0 + f * (b.0 - a.0);
            let mut gradient = a.1.lerp(b.1, f);
            gradient[axis] += fd * (b.0 - a.0);
            (value, gradient)
        };
        for axis in 0..2 {
            let mut next = Vec::with_capacity(contributions.len() / 2);
            for pair in contributions.chunks_exact(2) {
                next.push(combine(pair[0], pair[1], local_position[axis], axis));
            }
            contributions = next;
        }
        let (value, gradient) = contributions[0];
        (value * 2.0, gradient * frequency * 2.0)
    }
    pub fn sample_3d(position: Vec3, seed: u64, frequency: f32) -> (f32, Vec3) {
        let hash_secrets = RapidSecrets::seed(seed);
        let position = position * frequency;
        let cell_origin = position.floor();
        let local_position = position - cell_origin;
        let mut contributions = Vec::with_capacity(8);
        let corners = [
            cell_origin,
            cell_origin + Vec3::new(1.0, 0.0, 0.0),
            cell_origin + Vec3::new(0.0, 1.0, 0.0),
            cell_origin + Vec3::new(1.0, 1.0, 0.0),
            cell_origin + Vec3::new(0.0, 0.0, 1.0),
            cell_origin + Vec3::new(1.0, 0.0, 1.0),
            cell_origin + Vec3::new(0.0, 1.0, 1.0),
            cell_origin + Vec3::new(1.0, 1.0, 1.0),
        ];
        for corner in corners {
            let byte_chunks = corner.to_array().map(|x| x.to_le_bytes());
            let mut hash = rapidhash_v3_seeded(byte_chunks.as_flattened(), &hash_secrets);
            let mut gradient = Vec3::from_array(from_fn(|_| {
                (splitmix64(&mut hash) >> 40) as f32 * (1.0 / 8_388_608.0) - 1.0
            }));
            gradient = gradient.normalize();
            let difference = local_position - (corner - cell_origin);
            contributions.push((gradient.dot(difference), gradient));
        }
        let combine = |a: (f32, Vec3), b: (f32, Vec3), t: f32, axis: usize| {
            let f = quintic(t);
            let fd = quintic_derivative(t);
            let value = a.0 + f * (b.0 - a.0);
            let mut gradient = a.1.lerp(b.1, f);
            gradient[axis] += fd * (b.0 - a.0);
            (value, gradient)
        };
        for axis in 0..3 {
            let mut next = Vec::with_capacity(contributions.len() / 2);
            for pair in contributions.chunks_exact(2) {
                next.push(combine(pair[0], pair[1], local_position[axis], axis));
            }
            contributions = next;
        }
        let (value, gradient) = contributions[0];
        (value * 2.0, gradient * frequency * 2.0)
    }
    pub fn sample_4d(position: Vec4, seed: u64, frequency: f32) -> (f32, Vec4) {
        let hash_secrets = RapidSecrets::seed(seed);
        let position = position * frequency;
        let cell_origin = position.floor();
        let local_position = position - cell_origin;
        let mut contributions = Vec::with_capacity(16);
        let corners = [
            cell_origin,
            cell_origin + Vec4::new(1.0, 0.0, 0.0, 0.0),
            cell_origin + Vec4::new(0.0, 1.0, 0.0, 0.0),
            cell_origin + Vec4::new(1.0, 1.0, 0.0, 0.0),
            cell_origin + Vec4::new(0.0, 0.0, 1.0, 0.0),
            cell_origin + Vec4::new(1.0, 0.0, 1.0, 0.0),
            cell_origin + Vec4::new(0.0, 1.0, 1.0, 0.0),
            cell_origin + Vec4::new(1.0, 1.0, 1.0, 0.0),
            cell_origin + Vec4::new(0.0, 0.0, 0.0, 1.0),
            cell_origin + Vec4::new(1.0, 0.0, 0.0, 1.0),
            cell_origin + Vec4::new(0.0, 1.0, 0.0, 1.0),
            cell_origin + Vec4::new(1.0, 1.0, 0.0, 1.0),
            cell_origin + Vec4::new(0.0, 0.0, 1.0, 1.0),
            cell_origin + Vec4::new(1.0, 0.0, 1.0, 1.0),
            cell_origin + Vec4::new(0.0, 1.0, 1.0, 1.0),
            cell_origin + Vec4::ONE,
        ];
        for corner in corners {
            let byte_chunks = corner.to_array().map(|x| x.to_le_bytes());
            let mut hash = rapidhash_v3_seeded(byte_chunks.as_flattened(), &hash_secrets);
            let mut gradient = Vec4::from_array(from_fn(|_| {
                (splitmix64(&mut hash) >> 40) as f32 * (1.0 / 8_388_608.0) - 1.0
            }));
            gradient = gradient.normalize();
            let difference = local_position - (corner - cell_origin);
            contributions.push((gradient.dot(difference), gradient));
        }
        let combine = |a: (f32, Vec4), b: (f32, Vec4), t: f32, axis: usize| {
            let f = quintic(t);
            let fd = quintic_derivative(t);
            let value = a.0 + f * (b.0 - a.0);
            let mut gradient = a.1.lerp(b.1, f);
            gradient[axis] += fd * (b.0 - a.0);
            (value, gradient)
        };
        for axis in 0..4 {
            let mut next = Vec::with_capacity(contributions.len() / 2);
            for pair in contributions.chunks_exact(2) {
                next.push(combine(pair[0], pair[1], local_position[axis], axis));
            }
            contributions = next;
        }
        let (value, gradient) = contributions[0];
        (value * 2.0, gradient * frequency * 2.0)
    }
    pub fn sample_octaves_2d(
        position: Vec2,
        seed: u64,
        frequency: f32,
        octaves: usize,
        lacunarity: f32,
        gain: f32,
    ) -> (f32, Vec2) {
        let mut frequency = frequency;
        let mut amplitude = 1.0;
        let mut amplitude_sum = 0.0;
        let mut result = 0.0;
        let mut result_grad = Vec2::ZERO;
        for _ in 0..octaves {
            let (value, gradient) = Self::sample_2d(position, seed, frequency);
            result += value * amplitude;
            result_grad += gradient * amplitude;
            amplitude_sum += amplitude;
            frequency *= lacunarity;
            amplitude *= gain;
        }
        if amplitude_sum > 0.0 {
            let inverse_amplitude = 1.0 / amplitude_sum;
            result *= inverse_amplitude;
            result_grad *= inverse_amplitude;
        }
        (result, result_grad)
    }
    pub fn sample_octaves_3d(
        position: Vec3,
        seed: u64,
        frequency: f32,
        octaves: usize,
        lacunarity: f32,
        gain: f32,
    ) -> (f32, Vec3) {
        let mut frequency = frequency;
        let mut amplitude = 1.0;
        let mut amplitude_sum = 0.0;
        let mut result = 0.0;
        let mut result_grad = Vec3::ZERO;
        for _ in 0..octaves {
            let (value, gradient) = Self::sample_3d(position, seed, frequency);
            result += value * amplitude;
            result_grad += gradient * amplitude;
            amplitude_sum += amplitude;
            frequency *= lacunarity;
            amplitude *= gain;
        }
        if amplitude_sum > 0.0 {
            let inverse_amplitude = 1.0 / amplitude_sum;
            result *= inverse_amplitude;
            result_grad *= inverse_amplitude;
        }
        (result, result_grad)
    }
    pub fn sample_octaves_4d(
        position: Vec4,
        seed: u64,
        frequency: f32,
        octaves: usize,
        lacunarity: f32,
        gain: f32,
    ) -> (f32, Vec4) {
        let mut frequency = frequency;
        let mut amplitude = 1.0;
        let mut amplitude_sum = 0.0;
        let mut result = 0.0;
        let mut result_grad = Vec4::ZERO;
        for _ in 0..octaves {
            let (value, gradient) = Self::sample_4d(position, seed, frequency);
            result += value * amplitude;
            result_grad += gradient * amplitude;
            amplitude_sum += amplitude;
            frequency *= lacunarity;
            amplitude *= gain;
        }
        if amplitude_sum > 0.0 {
            let inverse_amplitude = 1.0 / amplitude_sum;
            result *= inverse_amplitude;
            result_grad *= inverse_amplitude;
        }
        (result, result_grad)
    }
}

pub struct Plexwave {}
impl Plexwave {
    pub fn sample_simple(
        position: Vec2,
        direction: Vec2,
        seed: u64,
        frequency: f32,
        offset: f32,
        normalization: f32,
    ) -> (Vec2, [Vec2; 2], Vec2) {
        let direction = if direction.length() > 1e-10 {
            direction.normalize()
        } else {
            Vec2::ZERO
        };
        let side_direction = Vec2::new(-direction[1], direction[0]) * (frequency * TAU);
        let (value, gradient, _) = Self::sample(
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
        position: Vec2,
        direction_noise: impl Fn(Vec2) -> Vec2,
        seed: u64,
        frequency: f32,
        offset: f32,
        normalization: f32,
    ) -> (Vec2, [Vec2; 2], Vec2) {
        let sqrt_3 = 3.0f32.sqrt();
        let spacing = (2.0 / sqrt_3).sqrt();
        let support = 2.0 * spacing;
        let support_squared = support * support;
        let lattice_position = Vec2::new(
            (position[0] - position[1] / sqrt_3) / spacing,
            position[1] * 2.0 / (sqrt_3 * spacing),
        );
        let cell = lattice_position
            .floor()
            .to_array()
            .map(|coordinate| coordinate as i32);
        let hash_secrets = RapidSecrets::seed(seed);
        let reach = support + spacing / sqrt_3;
        let range = (2.0 * reach / (sqrt_3 * spacing)).ceil() as i32 + 2;
        let tau_frequency = TAU * frequency;
        let mut phase_sum = Vec2::ZERO;
        let mut phase_gradient = [Vec2::ZERO; 2];
        let mut weight_sum = 0.0f32;
        let mut weight_gradient = Vec2::ZERO;
        let mut side_sum = Vec2::ZERO;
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
                        Vec2::new(
                            (vertex[0] as f32 + vertex[1] as f32 * 0.5) * spacing,
                            vertex[1] as f32 * (sqrt_3 * 0.5) * spacing,
                        )
                    });
                    let pivot = vertices[0] * barycentric[0]
                        + vertices[1] * barycentric[1]
                        + vertices[2] * barycentric[2];
                    let displacement = position - pivot;
                    let distance_squared = displacement.length_squared();
                    if distance_squared >= support_squared {
                        continue;
                    }
                    let r = (distance_squared / support_squared).sqrt();
                    let t: f32 = 1.0 - r;
                    let weight = t.powi(4) * (4.0 * r + 1.0);
                    if weight <= 0.0 {
                        continue;
                    }
                    let weight_derivative = -20.0 * t.powi(3) / support_squared;
                    let dw = displacement * weight_derivative;
                    let direction = direction_noise(pivot);
                    if direction.length() <= 1e-10 {
                        continue;
                    }
                    let direction = direction.normalize();
                    let side_direction = Vec2::new(-direction[1], direction[0]) * tau_frequency;
                    let phase = displacement.dot(side_direction) + offset * TAU;
                    let (sin_phase, cos_phase) = phase.sin_cos();
                    let phase_vector = Vec2::new(cos_phase, sin_phase);
                    let phase_derivative = Vec2::new(-sin_phase, cos_phase);
                    phase_sum += phase_vector * weight;
                    for axis in 0..2 {
                        phase_gradient[axis] += dw * phase_vector[axis]
                            + phase_derivative * (weight * side_direction[axis]);
                        weight_gradient[axis] += dw[axis];
                    }
                    weight_sum += weight;
                    side_sum += side_direction * weight;
                }
            }
        }
        if weight_sum <= 0.0 {
            return (Vec2::ZERO, [Vec2::ZERO; 2], Vec2::ZERO);
        }
        let inverse_weight = 1.0 / weight_sum;
        let average = phase_sum * inverse_weight;
        let mut gradient = [Vec2::ZERO; 2];
        for axis in 0..2 {
            gradient[axis] =
                (phase_gradient[axis] - average * weight_gradient[axis]) * inverse_weight;
        }
        let magnitude = average.length();
        let minimum_magnitude = (1.0 - normalization).max(1e-6);
        let value;
        if magnitude > minimum_magnitude {
            value = average.normalize();
            for axis in 0..2 {
                let projection = value.dot(gradient[axis]);
                gradient[axis] = (gradient[axis] - value * projection) / magnitude;
            }
        } else {
            let inverse_magnitude = 1.0 / minimum_magnitude;
            value = average * inverse_magnitude;
            for row in &mut gradient {
                *row *= inverse_magnitude;
            }
        }
        side_sum *= inverse_weight;
        (value, gradient, side_sum)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ErosionResult {
    pub height: f32,
    pub delta: Vec3,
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
        base_terrain: impl Fn(Vec2, u64, f32) -> (f32, Vec2),
        position: Vec2,
        seed: u64,
        base_frequency: f32,
    ) -> f32 {
        self.sample_detailed(base_terrain, position, seed, base_frequency)
            .height
    }

    pub fn sample_detailed(
        &self,
        base_terrain: impl Fn(Vec2, u64, f32) -> (f32, Vec2),
        position: Vec2,
        seed: u64,
        base_frequency: f32,
    ) -> ErosionResult {
        let (height, gradient) = base_terrain(position, seed, base_frequency);
        let input_height_slope = Vec3::new(height, gradient[0], gradient[1]);
        let mut height_slope = input_height_slope;
        let mut fade_target = self.fade_target_base;
        let mut strength = self.strength * self.scale;
        let mut frequency = 1.0 / (self.scale * self.cell_scale);
        let mut rounding_mult = 1.0;
        let slope_length = gradient.length().max(f32::EPSILON);
        let rounding_for_input = (self.rounding[1]
            + (self.rounding[0] - self.rounding[1]) * (fade_target + 0.5).clamp(0.0, 1.0)
            - self.rounding[2])
            .max(0.0);
        let smooth_start = quadratic_ramp(
            slope_length * self.onset[0],
            rounding_for_input * self.onset[0],
        );
        let mut combi_mask = quadratic_ease_out(smooth_start);
        let ridge_t = (slope_length * self.onset[2]).clamp(0.0, 1.0);
        let mut ridge_map_combi_mask = quadratic_ease_out(ridge_t);
        let mut ridge_map_fade_target = fade_target;
        let mut gully_slope = gradient;
        let assumed = gully_slope * (self.assumed_slope[0] / slope_length);
        gully_slope = gully_slope.lerp(assumed, self.assumed_slope[1]);
        let mut magnitude = 0.0;
        let mut debug = fade_target;
        for _ in 0..self.octaves {
            let gully_length = gully_slope.length();
            let direction = if gully_length > f32::EPSILON {
                gully_slope.normalize()
            } else {
                Vec2::ZERO
            };
            let (cos_sin, _, side_direction) = Plexwave::sample_simple(
                position * frequency,
                direction,
                seed,
                self.cell_scale,
                0.25,
                self.normalization,
            );
            let p_zw = side_direction * -frequency;
            let sloping = cos_sin[1].abs();
            let sign = cos_sin[1].signum();
            gully_slope += p_zw * (sign * strength * self.gully_weight);
            let gully_gradient = p_zw * cos_sin[1];
            let gullies = Vec3::new(cos_sin[0], gully_gradient[0], gully_gradient[1]);
            let faded_gully_gradient = Vec2::new(
                gullies[1] * self.gully_weight * combi_mask,
                gullies[2] * self.gully_weight * combi_mask,
            );
            let faded_gullies = Vec3::new(
                fade_target + (gullies[0] * self.gully_weight - fade_target) * combi_mask,
                faded_gully_gradient[0],
                faded_gully_gradient[1],
            );
            height_slope += faded_gullies * strength;
            magnitude += strength;
            fade_target = faded_gullies[0];
            debug = fade_target;
            let rounding_for_octave = (self.rounding[1]
                + (self.rounding[0] - self.rounding[1]) * (cos_sin[0] + 0.5).clamp(0.0, 1.0)
                - rounding_mult)
                .max(0.0);
            let octave_smooth =
                quadratic_ramp(sloping * self.onset[1], rounding_for_octave * self.onset[1]);
            let new_mask = quadratic_ease_out(octave_smooth);
            let inverse_mask = 1.0 - (1.0 - combi_mask.clamp(0.0, 1.0)).powf(self.detail);
            combi_mask = inverse_mask * new_mask;
            ridge_map_fade_target += (gullies[0] - ridge_map_fade_target) * ridge_map_combi_mask;
            let ridge_t = (sloping * self.onset[3]).clamp(0.0, 1.0);
            let new_ridge_map_mask = quadratic_ease_out(ridge_t);
            ridge_map_combi_mask *= new_ridge_map_mask;
            strength *= self.gain;
            frequency *= self.lacunarity;
            rounding_mult *= self.rounding[3];
        }

        let ridge_map = ridge_map_fade_target * (1.0 - ridge_map_combi_mask);
        let delta = height_slope - input_height_slope;
        ErosionResult {
            height: height_slope[0],
            delta,
            magnitude,
            ridge_map,
            debug,
        }
    }
}
