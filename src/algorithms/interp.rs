pub fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + t * (b - a)
}

pub fn cubic(start: f32, end: f32, x: f32) -> f32 {
    let t = ((x - start) / (end - start)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn cubic_derivative(start: f32, end: f32, x: f32) -> f32 {
    let t = (x - start) / (end - start);
    if !(0.0..=1.0).contains(&t) {
        return 0.0;
    }
    6.0 * t * (1.0 - t) / (end - start)
}

pub fn quintic(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

pub fn quintic_derivative(t: f32) -> f32 {
    if !(0.0..=1.0).contains(&t) {
        return 0.0;
    }
    30.0 * t * t * (t - 1.0) * (t - 1.0)
}

pub fn quadratic_ease_out(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    1.0 - (1.0 - t) * (1.0 - t)
}

pub fn quadratic_ease_out_derivative(t: f32) -> f32 {
    if !(0.0..=1.0).contains(&t) {
        return 0.0;
    }
    2.0 * (1.0 - t)
}

pub fn quadratic_ramp(t: f32, width: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    if width <= f32::EPSILON {
        t
    } else if t >= width {
        t - 0.5 * width
    } else {
        0.5 * t * t / width
    }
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
