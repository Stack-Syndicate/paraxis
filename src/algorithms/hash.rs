use crate::containers::slice::Slice;
use std::array::from_fn;

use rapidhash::v3::{RapidSecrets, rapidhash_v3_seeded};

pub fn hash_to_unit(hash: u64) -> f32 {
    ((hash >> 40) as f32 + 0.5) / (1u64 << 24) as f32
}

pub fn hash_cell<const N: usize>(cell: [f32; N], seed: u64) -> u64 {
    let secrets = RapidSecrets::seed(seed);
    let bytes = cell.map(|c| c.to_le_bytes());
    rapidhash_v3_seeded(bytes.as_flattened(), &secrets)
}

pub fn hash_to_slice<const N: usize>(hash: u64, seed: u64) -> [f32; N] {
    let secrets = RapidSecrets::seed(seed);
    let draw = |k: u64| {
        let mut bytes = [0u8; 16];
        bytes[..8].copy_from_slice(&hash.to_le_bytes());
        bytes[8..].copy_from_slice(&k.to_le_bytes());
        hash_to_unit(rapidhash_v3_seeded(&bytes, &secrets))
    };
    let mut direction: [f32; N] = from_fn(|i| {
        let (u1, u2) = (draw(2 * i as u64), draw(2 * i as u64 + 1));
        (-2.0 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos()
    });
    direction.normalize();
    let length = draw(2 * N as u64);
    direction.map(|d| d * length)
}
