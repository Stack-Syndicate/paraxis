pub fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + t * (b - a)
}

pub fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn smoothstep_derivative(e0: f32, e1: f32, x: f32) -> f32 {
    let t = (x - e0) / (e1 - e0);
    if !(0.0..=1.0).contains(&t) {
        return 0.0;
    }
    6.0 * t * (1.0 - t) / (e1 - e0)
}

pub fn ease_out(t: f32) -> f32 {
    let v = 1.0 - t.clamp(0.0, 1.0);
    1.0 - v * v
}

pub fn ease_out_derivative(t: f32) -> f32 {
    if !(0.0..=1.0).contains(&t) {
        return 0.0;
    }
    2.0 * (1.0 - t)
}

pub fn smootherstep(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t.powi(3) * (t * (t * 6.0 - 15.0) + 10.0)
}

pub fn smootherstep_derivative(t: f32) -> f32 {
    if !(0.0..=1.0).contains(&t) {
        return 0.0;
    }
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
