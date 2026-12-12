use paraxis::algorithms::roots::{midpoint_rule, newton_raphson, trapezoidal_rule};

#[test]
fn basic_newton_raphson() {
    let result = newton_raphson(|x| x * x - 25.0, |x| 2.0 * x, 10.0, 1e-3);
    assert!((result - 5.0f64).abs() < 1e-10);
}

#[test]
fn basic_trapezoidal_rule() {
    let result = trapezoidal_rule(|x| x, 0.0, 10.0, 3);
    assert_eq!(result, 50.0);
}

#[test]
fn basic_midpoint_rule() {
    let result = midpoint_rule(|x| x, 0.0, 10.0, 3);
    assert_eq!(result, 50.0);
}
