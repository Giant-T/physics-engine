use nalgebra::{UnitVector3, Vector3};

pub struct Contact {
    pub point: Vector3<f64>,
    pub normal: UnitVector3<f64>,
    pub depth: f64,
}
