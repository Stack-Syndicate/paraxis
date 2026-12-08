use paraxis::geometry::{
    Direction3D,
    sphere::{CubedSphere, CubedSphereCell},
};

#[test]
fn test_cell_vertices() {
    let sphere = CubedSphere::new(4).unwrap();
    for direction in Direction3D::collect() {
        let cell = CubedSphereCell {
            face_direction: direction,
            coordinates: [0, 0],
        };
        let vertices = sphere.cell_vertices(cell).unwrap();
        assert_eq!(
            vertices,
            [
                direction.key(0, 0, 3),
                direction.key(1, 0, 3),
                direction.key(1, 1, 3),
                direction.key(0, 1, 3),
            ],
            "Incorrect cell vertices for {direction:?}"
        );
    }
}
