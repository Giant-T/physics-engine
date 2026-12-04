use std::{rc::Rc, sync::Mutex};

use nalgebra::{Matrix3, Point3, Vector3, Vector4};

use crate::{
    physics::{
        aabb::AABBTree,
        detections::PairTraversable,
        skew,
        tri_mesh::{BoxShape, TriMesh},
    },
    renderer::{MeshRenderer, Renderable, Renderer},
    transform::Transform,
};

pub enum RigidBodyShape {
    Box(BoxShape),
}

pub struct RigidBodyDescriptor {
    pub shape: RigidBodyShape,
    pub position: Point3<f64>,
    pub mass: f64,
    pub velocity: Vector3<f64>,
}

pub struct RigidBody {
    transform: Rc<Mutex<Transform<f64>>>,
    velocity: Vector3<f64>,
    angular_velocity: Vector3<f64>,
    mass: f64,
    body_inertia: Vector3<f64>,
    mesh: TriMesh,
    mesh_renderer: MeshRenderer,
    bounds: AABBTree,
    last_position: Point3<f64>,
}

impl RigidBody {
    pub fn new(descriptor: &RigidBodyDescriptor, renderer: &Renderer) -> Self {
        match descriptor.shape {
            RigidBodyShape::Box(ref box_shape) => Self::from_box(
                box_shape,
                descriptor.mass,
                &descriptor.position,
                &descriptor.velocity,
                renderer,
            ),
        }
    }

    pub fn from_box(
        shape: &BoxShape,
        mass: f64,
        position: &Point3<f64>,
        velocity: &Vector3<f64>,
        renderer: &Renderer,
    ) -> Self {
        let mesh = TriMesh::from_box(shape);
        let transform = Rc::new(Mutex::new(Transform::from_position(position)));
        let mesh_renderer = MeshRenderer::new(renderer, mesh.vertices(), &mesh.indices());
        mesh_renderer.update_transform_buffer(&transform.lock().unwrap(), renderer);
        let bounds = AABBTree::build(transform.clone(), &mesh, 0.02, renderer);

        Self {
            transform,
            velocity: *velocity,
            angular_velocity: Default::default(),
            mass,
            body_inertia: Self::box_inertia(shape, mass),
            mesh,
            mesh_renderer,
            bounds,
            last_position: *position,
        }
    }

    fn box_inertia(shape: &BoxShape, mass: f64) -> Vector3<f64> {
        let a2 = shape.size.x.powi(2);
        let b2 = shape.size.y.powi(2);
        let c2 = shape.size.z.powi(2);

        (mass / 12.0) * Vector3::new(b2 + c2, a2 + c2, a2 + b2)
    }

    pub fn world_inertia(&self) -> Matrix3<f64> {
        let R = self.transform.lock().unwrap().rotation_matrix();
        let body_inertia_mat = Matrix3::from_diagonal(&self.body_inertia);

        R * body_inertia_mat * R.transpose()
    }

    pub fn world_inverse_inertia(&self) -> Matrix3<f64> {
        let R = self.transform.lock().unwrap().rotation_matrix();
        let body_inertia_mat = Matrix3::from_diagonal(&self.body_inertia.map(|x| 1.0 / x));

        R * body_inertia_mat * R.transpose()
    }

    pub fn angular_acceleration(&self, torque: &Vector3<f64>) -> Vector3<f64> {
        let world_inertia = self.world_inertia();
        let gyroscopic_term = self
            .angular_velocity
            .cross(&(world_inertia * self.angular_velocity));

        world_inertia
            .lu()
            .solve(&(torque - gyroscopic_term))
            .unwrap()
    }

    pub fn integrate_rotation(&self, h: f64) -> Matrix3<f64> {
        let transform = self.transform.lock().unwrap();
        let angular_velocity_norm = self.angular_velocity.norm();

        if angular_velocity_norm < 1e-12 {
            return transform.rotation_matrix();
        }

        let theta = h * angular_velocity_norm;
        let k = self.angular_velocity.normalize();
        let skewed_k = skew(&k);
        let skewed_k2 = skewed_k * skewed_k;
        let lhs = Matrix3::identity() + theta.sin() * skewed_k + (1.0 - theta.cos()) * skewed_k2;

        lhs * transform.rotation_matrix()
    }

    pub fn update_mesh(&mut self, renderer: &Renderer) {
        self.mesh_renderer
            .update_transform_buffer(&self.transform.lock().unwrap(), renderer);
        self.bounds.update_mesh(renderer);
    }

    pub fn integrate_forces(&mut self, force: &Vector3<f64>, torque: &Vector3<f64>, h: f64) {
        self.velocity += (h / self.mass) * force;

        self.angular_velocity += h * self.angular_acceleration(torque);
    }

    pub fn integrate_position_and_rotation(&mut self, h: f64) {
        self.last_position = self.transform.lock().unwrap().position();
        self.transform.lock().unwrap().translate(h * self.velocity);

        let new_rotation = self.integrate_rotation(h);
        self.transform
            .lock()
            .unwrap()
            .set_rotation_from_matrix(&new_rotation);
    }

    pub fn position(&self) -> Point3<f64> {
        self.transform.lock().unwrap().position()
    }

    pub fn set_velocity(&mut self, velocity: Vector3<f64>) {
        self.velocity = velocity;
    }

    pub fn velocity(&self) -> &Vector3<f64> {
        &self.velocity
    }

    pub fn set_angular_velocity(&mut self, angular_velocity: Vector3<f64>) {
        self.angular_velocity = angular_velocity;
    }

    pub fn angular_velocity(&self) -> &Vector3<f64> {
        &self.angular_velocity
    }

    pub fn mass(&self) -> f64 {
        self.mass
    }

    pub fn position_squared_error(&self) -> f64 {
        (self.last_position - self.transform.lock().unwrap().position()).norm_squared()
    }
}

impl PairTraversable for RigidBody {
    fn bounds(&self) -> &AABBTree {
        &self.bounds
    }

    fn mesh(&self) -> &TriMesh {
        &self.mesh
    }

    fn transform(&self) -> Rc<Mutex<Transform<f64>>> {
        self.transform.clone()
    }

    fn world_vertices(&self) -> Vec<Vector3<f64>> {
        let transform = self.transform.lock().unwrap();
        let matrix = transform.matrix();
        self.mesh
            .vertices()
            .iter()
            .map(|vertex| (matrix * Vector4::new(vertex.x, vertex.y, vertex.z, 1.0)).xyz())
            .collect()
    }
}

impl Renderable for RigidBody {
    fn render(&self, renderer: &Renderer, render_pass: &mut wgpu::RenderPass) {
        self.mesh_renderer.render(renderer, render_pass);

        // TODO: afficher les bounds
    }
}
