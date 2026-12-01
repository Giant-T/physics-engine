use nalgebra::{Matrix3, Vector3};

pub mod aabb;
pub mod collisions;
pub mod detections;
pub mod elastic_model;
mod linalg;
pub mod tet_mesh;
pub mod tri_mesh;

pub const GRAVITY: Vector3<f64> = Vector3::new(0.0, -9.81, 0.0);

#[rustfmt::skip]
pub fn skew(vec: &Vector3<f64>) -> Matrix3<f64> {
    Matrix3::new(
        0.0, -vec[2], vec[1],
        vec[2], 0.0, -vec[0],
        -vec[1], vec[0], 0.0
    )
}

pub fn unskew(mat: &Matrix3<f64>) -> Vector3<f64> {
    0.5 * Vector3::new(
        mat[(2, 1)] - mat[(1, 2)],
        mat[(0, 2)] - mat[(2, 0)],
        mat[(1, 0)] - mat[(0, 1)],
    )
}
