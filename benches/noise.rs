use criterion::{Criterion, criterion_group, criterion_main};
use paraxis::algorithms::noise::{Perlin, Plexwave};

fn bench_perlin(c: &mut Criterion) {
    c.bench_function("noise/perlin_2d", |b| {
        b.iter(|| Perlin::sample([0.0; 2], 32, 2.0));
    });
}

fn bench_plexwave(c: &mut Criterion) {
    let pw = Plexwave::new();
    c.bench_function("noise/plexwave", |b| {
        b.iter(|| {
            pw.sample(
                [0.0; 2],
                |p| Perlin::sample(p, 32, 1.0).1,
                32,
                2.0,
                1.0,
                0.8,
            )
        });
    });
}

criterion_group!(benches, bench_perlin, bench_plexwave);
criterion_main!(benches);
