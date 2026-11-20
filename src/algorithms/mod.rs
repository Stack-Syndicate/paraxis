use num_traits::Float;

pub fn newton_raphson<D: Float>(
    f: impl Fn(D) -> D,
    f_prime: impl Fn(D) -> D,
    guess: D,
    tolerance: D,
) -> D {
    let mut tolerance_reached = false;
    let mut x = guess;
    while !tolerance_reached {
        let xn = x - (f(x) / f_prime(x));
        tolerance_reached = D::abs(xn - x) <= tolerance;
        x = xn
    }
    return x;
}

pub fn trapezoidal_rule<D: Float>(f: impl Fn(D) -> D, a: D, b: D, segments: usize) -> D {
    let dx = (b - a) / D::from(segments).unwrap();
    let mut x = a;
    let mut i = (f(a) + f(b)) / D::from(2.0).unwrap();
    for _ in 1..segments {
        x = x + dx;
        i = i + f(x);
    }
    return i * dx;
}

pub fn midpoint_rule<D: Float>(f: impl Fn(D) -> D, a: D, b: D, segments: usize) -> D {
    let dx = (b - a) / D::from(segments).unwrap();
    let mut i = D::zero();
    for k in 0..segments {
        let x = a + (D::from(k).unwrap() + D::one() / D::from(2.0).unwrap()) * dx;
        i = i + f(x);
    }
    return i * dx;
}
