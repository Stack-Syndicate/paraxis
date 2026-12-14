pub fn argsort<D: PartialOrd, const N: usize>(data: &[D; N]) -> [usize; N] {
    let mut indices: [usize; N] = core::array::from_fn(|i| i);
    indices.sort_unstable_by(|&a, &b| data[b].partial_cmp(&data[a]).unwrap());
    indices
}
