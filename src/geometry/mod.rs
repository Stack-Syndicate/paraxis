pub mod sphere;

use crate::containers::array::Array;

#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Eq, Ord, Hash)]
pub enum Direction3D {
    UP = 0,
    DOWN = 1,
    LEFT = 2,
    RIGHT = 3,
    FORWARD = 4,
    BACKWARD = 5,
}
impl Direction3D {
    pub fn array(&self) -> Array<f32> {
        match self {
            Direction3D::UP => Array::from_slice(&[0.0, 1.0, 0.0]),
            Direction3D::DOWN => Array::from_slice(&[0.0, -1.0, 0.0]),
            Direction3D::LEFT => Array::from_slice(&[-1.0, 0.0, 0.0]),
            Direction3D::RIGHT => Array::from_slice(&[1.0, 0.0, 0.0]),
            Direction3D::FORWARD => Array::from_slice(&[0.0, 0.0, 1.0]),
            Direction3D::BACKWARD => Array::from_slice(&[0.0, 0.0, -1.0]),
        }
    }
    pub fn collect() -> Vec<Direction3D> {
        vec![
            Direction3D::UP,
            Direction3D::DOWN,
            Direction3D::RIGHT,
            Direction3D::LEFT,
            Direction3D::FORWARD,
            Direction3D::BACKWARD,
        ]
    }
    pub fn key(&self, x: usize, y: usize, n: usize) -> [usize; 3] {
        match self {
            Direction3D::UP => [x, n, n - y],
            Direction3D::DOWN => [x, 0, y],
            Direction3D::LEFT => [0, n - y, x],
            Direction3D::RIGHT => [n, n - y, n - x],
            Direction3D::FORWARD => [x, n - y, n],
            Direction3D::BACKWARD => [n - x, n - y, 0],
        }
    }
}

pub struct PointCloud {
    pub points: Vec<Array<f32>>,
}

pub struct Mesh {
    pub points: Vec<Array<f32>>,
    pub triangles: Vec<[usize; 3]>,
    pub normals: Vec<Array<f32>>,
}
impl Mesh {
    pub fn to_point_cloud(self) -> PointCloud {
        PointCloud {
            points: self.points,
        }
    }
}
