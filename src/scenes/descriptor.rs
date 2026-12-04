use nalgebra::{Point3, Vector3};

use crate::physics::collisions::{FrictionSolveMethod, RigidBodyDescriptor};

use super::{Anchoring, ElasticMeshType};

pub enum SceneType {
    Elastic {
        mesh_type: ElasticMeshType,
        anchoring: Anchoring,
        show_compression: bool,
    },
    CollisionDetections {
        n_bodies: usize,
        half_size: f64,
    },
    Collisions {
        friction: f64,
        friction_solve_method: FrictionSolveMethod,
        bodies: &'static [RigidBodyDescriptor],
        floor_position: Point3<f64>,
        floor_normal: Vector3<f64>,
    },
}

pub struct SceneDescriptor {
    pub name: &'static str,
    pub description: &'static str,
    pub time_step: f64,
    pub scene_type: SceneType,
}
