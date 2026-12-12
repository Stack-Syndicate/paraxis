pub fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + t * (b - a)
}

pub fn smootherstep(t: f32) -> f32 {
    t.powi(3) * (t * (t * 6.0 - 15.0) + 10.0)
}

pub fn smootherstep_derivative(t: f32) -> f32 {
    30.0 * t * t * (t - 1.0) * (t - 1.0)
}

pub fn collapse<T: Copy, F: Copy>(
    mut values: Vec<T>,
    fades: &[F],
    lerp: impl Fn(T, T, F) -> T,
) -> T {
    let mut len = values.len();
    for &fade in fades {
        len /= 2;
        for i in 0..len {
            values[i] = lerp(values[2 * i], values[2 * i + 1], fade);
        }
    }
    values[0]
}
