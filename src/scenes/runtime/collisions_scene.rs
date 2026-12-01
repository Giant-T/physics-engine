use nalgebra::{Point3, UnitVector3, Vector3};

use crate::{
    physics::{
        GRAVITY,
        collisions::{Plane, ProjectedGaussSeidelSolver, RigidBody},
        detections::{ContactDetection, DetectionType, PlaneContact, detect_collisions_with_plane},
        tri_mesh::BoxShape,
    },
    ray::Ray,
    renderer::{PointsRenderer, Renderable, Renderer, UIElement},
};

use super::SceneRuntimeImpl;

pub struct CollisionsSceneRuntime {
    rigid_bodies: Box<[RigidBody]>,
    floor: Plane,
    pgs_solver: ProjectedGaussSeidelSolver,
    contacts_renderer: PointsRenderer,
    last_contacts: Vec<PlaneContact>,
}

impl CollisionsSceneRuntime {
    pub fn new(
        n_bodies: usize,
        floor_position: Point3<f64>,
        floor_normal: Vector3<f64>,
        renderer: &Renderer,
    ) -> Self {
        let rigid_bodies = Self::build_rigid_bodies(n_bodies, renderer);
        let floor = Plane::new(
            floor_position,
            UnitVector3::new_normalize(floor_normal),
            renderer,
        );

        let contacts_renderer = PointsRenderer::from_points(&[], renderer);
        contacts_renderer.set_color(&Vector3::new(1.0, 0.25, 0.0), renderer);

        let pgs_solver = ProjectedGaussSeidelSolver::new(20, 0.1, 0.2);

        Self {
            rigid_bodies,
            floor,
            pgs_solver,
            contacts_renderer,
            last_contacts: vec![],
        }
    }

    pub fn build_rigid_bodies(n_bodies: usize, renderer: &Renderer) -> Box<[RigidBody]> {
        (0..n_bodies)
            .map(|_| {
                RigidBody::from_box(
                    &BoxShape {
                        center: Vector3::zeros(),
                        size: Vector3::new(2.0, 1.2, 0.5),
                    },
                    1.0,
                    renderer,
                )
            })
            .collect()
    }
}

impl SceneRuntimeImpl for CollisionsSceneRuntime {
    fn update(&mut self, h: f64) {
        for rigid_body in &mut self.rigid_bodies {
            let force = rigid_body.mass() * GRAVITY;
            rigid_body.integrate_forces(&force, &Vector3::zeros(), h);
        }

        self.last_contacts = detect_collisions_with_plane(&self.rigid_bodies, &self.floor);
        let contacts = DetectionType::PairTraversal
            .detect(&self.rigid_bodies, &ContactDetection::PointTriangle);

        self.pgs_solver
            .solve(h, &mut self.rigid_bodies, &self.last_contacts);

        for rigid_body in &mut self.rigid_bodies {
            rigid_body.integrate_position_and_rotation(h);
        }
    }

    fn update_mesh(&mut self, renderer: &Renderer) {
        for rigid_body in &mut self.rigid_bodies {
            rigid_body.update_mesh(renderer);
        }

        let floor_contacts_positions: Box<[Vector3<f64>]> = self
            .last_contacts
            .iter()
            .map(|contact| contact.contact.point)
            .collect();
        self.contacts_renderer
            .set_points(&floor_contacts_positions, renderer);
    }

    fn reset(&mut self, renderer: &Renderer) {
        self.rigid_bodies = Self::build_rigid_bodies(self.rigid_bodies.len(), renderer);
    }

    fn select_from_ray(&mut self, ray: &Ray, renderer: &Renderer) {
        return; // Ne fait rien
    }
}

impl Renderable for CollisionsSceneRuntime {
    fn render(&self, renderer: &Renderer, render_pass: &mut wgpu::RenderPass) {
        for rigid_body in &self.rigid_bodies {
            rigid_body.render(renderer, render_pass);
        }

        self.floor.render(renderer, render_pass);
        self.contacts_renderer.render(renderer, render_pass);
    }
}

impl UIElement for CollisionsSceneRuntime {
    fn ui(&mut self, ui: &mut egui::Ui, renderer: &Renderer) {
        return; // TODO: remplir la fonction
    }
}
