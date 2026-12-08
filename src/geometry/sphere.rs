use crate::{
    common::{errors::ParaxisError, traits::Grid},
    containers::{array::Array, grid::DenseGrid},
    geometry::{Direction3D, Mesh},
};
use rand::{RngExt, rng};
use std::collections::HashMap;

pub struct CubedSphereCell {
    pub face_direction: Direction3D,
    pub coordinates: [usize; 2],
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
        for direction in Direction3D::collect() {
            planes.insert(direction, plane.clone());
        }
        Ok(Self {
            planes,
            subdivisions,
        })
    }
    pub fn cell_vertices(&self, cell: CubedSphereCell) -> Result<[[usize; 3]; 4], ParaxisError> {
        let m = self.subdivisions - 1;
        let direction = cell.face_direction;
        let [x, y] = cell.coordinates;
        if x >= m || y >= m {
            return Err(ParaxisError::OutOfBounds);
        }
        Ok([
            direction.key(x, y, m),
            direction.key(x + 1, y, m),
            direction.key(x + 1, y + 1, m),
            direction.key(x, y + 1, m),
        ])
    }
    pub fn cell_center(&self, cell: CubedSphereCell) -> Result<Array<f32>, ParaxisError> {
        let vertices = self.cell_vertices(cell)?;
        let mut center = Array::from_slice(&[0.0; 3]);
        for vertex in vertices {
            center =
                center + Array::from_slice(&[vertex[0] as f32, vertex[1] as f32, vertex[2] as f32]);
        }
        Ok(center / 4.0)
    }
    pub fn cells(&self) -> Vec<CubedSphereCell> {
        let mut cells = Vec::new();
        let m = self.subdivisions - 1;
        for direction in Direction3D::collect() {
            for y in 0..m {
                for x in 0..m {
                    cells.push(CubedSphereCell {
                        face_direction: direction,
                        coordinates: [x, y],
                    });
                }
            }
        }
        cells
    }
    pub fn randomise(&mut self, magnitude: f32) -> Result<(), ParaxisError> {
        let mut rng = rng();
        for direction in Direction3D::collect() {
            let plane = self.planes.get_mut(&direction).unwrap();
            for y in 0..self.subdivisions {
                for x in 0..self.subdivisions {
                    plane.insert(rng.random::<f32>() * magnitude, &[x, y])?;
                }
            }
        }
        Ok(())
    }
    pub fn to_mesh(&self) -> Result<Mesh, ParaxisError> {
        let n = self.subdivisions;
        let m = n - 1;
        let mut heights: HashMap<[usize; 3], (f32, usize)> = HashMap::new();
        let directions = Direction3D::collect();
        for direction in &directions {
            let face = self.planes.get(direction).unwrap();
            for y in 0..n {
                for x in 0..n {
                    let height = face.get(&[x, y])?.read().inner.unwrap_or(0.0);
                    let key = direction.key(x, y, m);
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
            let cube_point = Array::from_slice(&[
                key[0] as f32 / m as f32 - 0.5,
                key[1] as f32 / m as f32 - 0.5,
                key[2] as f32 / m as f32 - 0.5,
            ]);
            let length = cube_point.norm();
            let radius = 1.0 + height;
            let sphere_point = cube_point / length * radius;
            point_indices.insert(key, points.len());
            points.push(sphere_point);
        }
        let mut triangles = Vec::new();
        for direction in directions {
            for y in 0..m {
                for x in 0..m {
                    let a = point_indices[&direction.key(x, y, m)];
                    let b = point_indices[&direction.key(x + 1, y, m)];
                    let c = point_indices[&direction.key(x + 1, y + 1, m)];
                    let d = point_indices[&direction.key(x, y + 1, m)];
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
            let ab = b - a;
            let ac = c - a;
            let normal = ab.cross(&ac);
            for &index in triangle {
                for i in 0..3 {
                    normals[index][i] += normal[i];
                }
            }
        }
        for normal in &mut normals {
            *normal = normal.clone().normalize();
        }
        Ok(Mesh {
            points,
            triangles,
            normals,
        })
    }
}
