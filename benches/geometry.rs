use criterion::{Criterion, criterion_group, criterion_main};
use paraxis::geometry::sphere::CubedSphere;

fn bench_cubedsphere(c: &mut Criterion) {
    c.bench_function("geometry/cubedsphere/new_16", |b| {
        b.iter(|| CubedSphere::new(16));
    });
    c.bench_function("geometry/cubedsphere/new_32", |b| {
        b.iter(|| CubedSphere::new(32));
    });
    c.bench_function("geometry/cubedsphere/new_64", |b| {
        b.iter(|| CubedSphere::new(64));
    });
    let cs_16 = CubedSphere::new(16).unwrap();
    let cs_32 = CubedSphere::new(32).unwrap();
    let cs_64 = CubedSphere::new(64).unwrap();
    c.bench_function("geometry/cubedspeher/to_mesh_16", |b| {
        b.iter(|| cs_16.to_mesh().unwrap())
    });
    c.bench_function("geometry/cubedsphere/to_mesh_32", |b| {
        b.iter(|| cs_32.to_mesh().unwrap())
    });
    c.bench_function("geometry/cubedsphere/to_mesh_64", |b| {
        b.iter(|| cs_64.to_mesh().unwrap())
    });
}

criterion_group!(benches, bench_cubedsphere);
criterion_main!(benches);
