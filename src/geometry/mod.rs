use crate::common::{errors::ParaxisError, traits::Grid};
use crate::containers::array::Array;
use crate::containers::grid::DenseGrid;
use std::collections::HashMap;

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
}

pub struct CubedSphere {
    planes: HashMap<Direction3D, DenseGrid<[usize; 2], f32>>,
    subdivisions: usize,
}
impl CubedSphere {
    pub fn new(subdivisions: usize) -> Result<Self, ParaxisError> {
        if subdivisions < 2 {
            return Err(ParaxisError::InvalidSubdivisions);
        }
        let mut planes = HashMap::new();
        let mut plane = DenseGrid::new(&[subdivisions; 2]).unwrap();
        for x in 0..subdivisions {
            for y in 0..subdivisions {
                plane.insert(0.0, &[x, y])?;
            }
        }
        planes.insert(Direction3D::UP, plane.clone());
        planes.insert(Direction3D::DOWN, plane.clone());
        planes.insert(Direction3D::LEFT, plane.clone());
        planes.insert(Direction3D::RIGHT, plane.clone());
        planes.insert(Direction3D::FORWARD, plane.clone());
        planes.insert(Direction3D::BACKWARD, plane);
        Ok(Self {
            planes,
            subdivisions,
        })
    }

    pub fn to_point_cloud(&self) -> Result<PointCloud, ParaxisError> {
        let n = self.subdivisions;
        let mut heights: HashMap<[usize; 3], (f32, usize)> = HashMap::new();
        let directions = [
            Direction3D::UP,
            Direction3D::DOWN,
            Direction3D::RIGHT,
            Direction3D::LEFT,
            Direction3D::FORWARD,
            Direction3D::BACKWARD,
        ];
        for direction in directions {
            let face = self.planes.get(&direction).unwrap();
            for y in 0..n {
                for x in 0..n {
                    let height = face.get(&[x, y])?.read().inner.unwrap_or(0.0);
                    let key = match direction {
                        Direction3D::UP => [x, n - 1, n - 1 - y],
                        Direction3D::DOWN => [x, 0, y],
                        Direction3D::LEFT => [0, n - 1 - y, x],
                        Direction3D::RIGHT => [n - 1, n - 1 - y, n - 1 - x],
                        Direction3D::FORWARD => [x, n - 1 - y, n - 1],
                        Direction3D::BACKWARD => [n - 1 - x, n - 1 - y, 0],
                    };
                    let entry = heights.entry(key).or_insert((0.0, 0));
                    entry.0 += height;
                    entry.1 += 1;
                }
            }
        }
        let mut points = Vec::with_capacity(heights.len());
        for (key, (height, count)) in heights {
            let height = height / count as f32;
            let cube_point = [
                key[0] as f32 / (n - 1) as f32 - 0.5,
                key[1] as f32 / (n - 1) as f32 - 0.5,
                key[2] as f32 / (n - 1) as f32 - 0.5,
            ];
            let length =
                (cube_point[0].powi(2) + cube_point[1].powi(2) + cube_point[2].powi(2)).sqrt();
            let radius = 1.0 + height;
            let sphere_point = [
                cube_point[0] / length * radius,
                cube_point[1] / length * radius,
                cube_point[2] / length * radius,
            ];
            points.push(Array::from_slice(&sphere_point));
        }
        Ok(PointCloud { points })
    }
    pub fn to_mesh(&self) -> Result<Mesh, ParaxisError> {
        let n = self.subdivisions;
        let m = n - 1;
        let mut heights: HashMap<[usize; 3], (f32, usize)> = HashMap::new();
        let directions = [
            Direction3D::UP,
            Direction3D::DOWN,
            Direction3D::RIGHT,
            Direction3D::LEFT,
            Direction3D::FORWARD,
            Direction3D::BACKWARD,
        ];
        for direction in directions {
            let face = self.planes.get(&direction).unwrap();
            for y in 0..n {
                for x in 0..n {
                    let height = face.get(&[x, y])?.read().inner.unwrap_or(0.0);
                    let key = match direction {
                        Direction3D::UP => [x, n - 1, n - 1 - y],
                        Direction3D::DOWN => [x, 0, y],
                        Direction3D::LEFT => [0, n - 1 - y, x],
                        Direction3D::RIGHT => [n - 1, n - 1 - y, n - 1 - x],
                        Direction3D::FORWARD => [x, n - 1 - y, n - 1],
                        Direction3D::BACKWARD => [n - 1 - x, n - 1 - y, 0],
                    };
                    let entry = heights.entry(key).or_insert((0.0, 0));
                    entry.0 += height;
                    entry.1 += 1;
                }
            }
        }
        let mut points = Vec::with_capacity(heights.len());
        let mut point_indices = HashMap::new();
        for (key, (height, count)) in heights {
            let height = height / count as f32;
            let cube_point = [
                key[0] as f32 / (n - 1) as f32 - 0.5,
                key[1] as f32 / (n - 1) as f32 - 0.5,
                key[2] as f32 / (n - 1) as f32 - 0.5,
            ];
            let length =
                (cube_point[0].powi(2) + cube_point[1].powi(2) + cube_point[2].powi(2)).sqrt();
            let radius = 1.0 + height;
            let sphere_point = [
                cube_point[0] / length * radius,
                cube_point[1] / length * radius,
                cube_point[2] / length * radius,
            ];
            point_indices.insert(key, points.len());
            points.push(Array::from_slice(&sphere_point));
        }
        let mut triangles = Vec::new();
        for direction in directions {
            for y in 0..m {
                for x in 0..m {
                    let key = |x, y| match direction {
                        Direction3D::UP => [x, m, m - y],
                        Direction3D::DOWN => [x, 0, y],
                        Direction3D::LEFT => [0, m - y, x],
                        Direction3D::RIGHT => [m, m - y, m - x],
                        Direction3D::FORWARD => [x, m - y, m],
                        Direction3D::BACKWARD => [m - x, m - y, 0],
                    };
                    let a = point_indices[&key(x, y)];
                    let b = point_indices[&key(x + 1, y)];
                    let c = point_indices[&key(x + 1, y + 1)];
                    let d = point_indices[&key(x, y + 1)];
                    match direction {
                        Direction3D::UP | Direction3D::DOWN => {
                            triangles.push([a, b, c]);
                            triangles.push([a, c, d]);
                        }
                        Direction3D::LEFT
                        | Direction3D::RIGHT
                        | Direction3D::FORWARD
                        | Direction3D::BACKWARD => {
                            triangles.push([a, c, b]);
                            triangles.push([a, d, c]);
                        }
                    }
                }
            }
        }
        let mut normals = vec![Array::from_slice(&[0.0_f32; 3]); points.len()];
        for triangle in &triangles {
            let a = &points[triangle[0]];
            let b = &points[triangle[1]];
            let c = &points[triangle[2]];
            let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let normal = [
                ab[1] * ac[2] - ab[2] * ac[1],
                ab[2] * ac[0] - ab[0] * ac[2],
                ab[0] * ac[1] - ab[1] * ac[0],
            ];
            for &index in triangle {
                for i in 0..3 {
                    normals[index][i] += normal[i];
                }
            }
        }
        for normal in &mut normals {
            let length = normal.norm();
            *normal = &*normal / length;
        }
        Ok(Mesh {
            points,
            triangles,
            normals,
        })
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
