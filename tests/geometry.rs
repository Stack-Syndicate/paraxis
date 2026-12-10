use paraxis::{
    containers::array::Array,
    geometry::{Direction3D, Mesh},
};

#[test]
fn directions_have_correct_vectors() {
    let cases = [
        (Direction3D::UP, [0.0, 1.0, 0.0]),
        (Direction3D::DOWN, [0.0, -1.0, 0.0]),
        (Direction3D::LEFT, [-1.0, 0.0, 0.0]),
        (Direction3D::RIGHT, [1.0, 0.0, 0.0]),
        (Direction3D::FORWARD, [0.0, 0.0, 1.0]),
        (Direction3D::BACKWARD, [0.0, 0.0, -1.0]),
    ];

    for (direction, expected) in cases {
        assert_eq!(direction.array().to_slice(), &expected);
    }
}

#[test]
fn collect_returns_all_directions() {
    let directions = Direction3D::collect();

    assert_eq!(directions.len(), 6);

    for direction in [
        Direction3D::UP,
        Direction3D::DOWN,
        Direction3D::LEFT,
        Direction3D::RIGHT,
        Direction3D::FORWARD,
        Direction3D::BACKWARD,
    ] {
        assert!(directions.contains(&direction));
    }
}

#[test]
fn direction_keys_are_correct() {
    let cases = [
        (Direction3D::UP, [2, 4, 3]),
        (Direction3D::DOWN, [2, 0, 1]),
        (Direction3D::LEFT, [0, 3, 2]),
        (Direction3D::RIGHT, [4, 3, 2]),
        (Direction3D::FORWARD, [2, 3, 4]),
        (Direction3D::BACKWARD, [2, 3, 0]),
    ];

    for (direction, expected) in cases {
        assert_eq!(direction.key(2, 1, 4), expected);
    }
}

#[test]
fn mesh_converts_to_point_cloud() {
    let mesh = Mesh {
        points: vec![
            Array::from_slice(&[1.0, 0.0, 0.0]),
            Array::from_slice(&[0.0, 1.0, 0.0]),
        ],
        triangles: vec![[0, 1, 0]],
        normals: vec![
            Array::from_slice(&[1.0, 0.0, 0.0]),
            Array::from_slice(&[0.0, 1.0, 0.0]),
        ],
    };

    let cloud = mesh.to_point_cloud();

    assert_eq!(cloud.points.len(), 2);
    assert_eq!(cloud.points[0][0], 1.0);
    assert_eq!(cloud.points[1][1], 1.0);
}
