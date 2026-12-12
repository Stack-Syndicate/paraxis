use num_traits::{Float, Num};
use std::{array::from_fn, iter::Sum};

pub trait Slice {
    type Item;
    fn dot(&self, other: &[Self::Item]) -> Self::Item;
    fn normalize(&mut self)
    where
        Self::Item: Float;
    fn lerp_into(&self, other: &[Self::Item], t: Self::Item, out: &mut [Self::Item]);
    fn hypercube_corners<const N: usize>(origin: [f32; N]) -> Vec<[f32; N]>;
    fn zip_map<const N: usize>(a: [f32; N], b: [f32; N], f: impl Fn(f32, f32) -> f32) -> [f32; N];
}

impl<D: Num + Copy + Sum> Slice for [D] {
    type Item = D;
    fn dot(&self, other: &[D]) -> D {
        debug_assert_eq!(self.len(), other.len());
        self.iter().zip(other).map(|(&a, &b)| a * b).sum()
    }
    fn normalize(&mut self)
    where
        D: Float,
    {
        let length = self.dot(&*self).sqrt().max(D::epsilon());
        self.iter_mut().for_each(|x| *x = *x / length);
    }
    fn hypercube_corners<const N: usize>(origin: [f32; N]) -> Vec<[f32; N]> {
        (0..1usize << N)
            .map(|corner| from_fn(|i| origin[i] + ((corner >> i) & 1) as f32))
            .collect()
    }
    fn zip_map<const N: usize>(a: [f32; N], b: [f32; N], f: impl Fn(f32, f32) -> f32) -> [f32; N] {
        from_fn(|i| f(a[i], b[i]))
    }
    fn lerp_into(&self, other: &[D], t: D, out: &mut [D]) {
        debug_assert!(self.len() == other.len() && self.len() == out.len());
        for ((o, &a), &b) in out.iter_mut().zip(self).zip(other) {
            *o = a + t * (b - a);
        }
    }
}
