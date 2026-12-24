use criterion::{Criterion, criterion_group, criterion_main};
use paraxis::algorithms::noise::{Perlin, Plexwave};
use paraxis::containers::vector::*;

fn bench_perlin(c: &mut Criterion) {
    c.bench_function("noise/perlin_2d", |b| {
        b.iter(|| Perlin::sample_2d(Vec2::new(0.0, 0.0), 32, 2.0));
    });
}

fn bench_plexwave(c: &mut Criterion) {
    c.bench_function("noise/plexwave", |b| {
        b.iter(|| {
            Plexwave::sample_simple(Vec2::new(0.0, 0.0), Vec2::new(0.0, 0.0), 32, 2.0, 1.0, 0.5)
        })
    });
}

criterion_group!(benches, bench_perlin, bench_plexwave);
criterion_main!(benches);
