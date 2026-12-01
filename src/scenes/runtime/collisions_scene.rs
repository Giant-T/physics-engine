use nalgebra::{Point3, UnitVector3, Vector3};

use crate::{
    physics::{
        GRAVITY,
        collisions::{Plane, ProjectedGaussSeidelSolver, RigidBody, RigidBodyDescriptor},
        detections::{Contact, ContactDetection, DetectionType, detect_collisions_with_plane},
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
    last_contacts: Vec<Contact>,
    body_descriptors: &'static [RigidBodyDescriptor],
}

impl CollisionsSceneRuntime {
    pub fn new(
        body_descriptors: &'static [RigidBodyDescriptor],
        floor_position: Point3<f64>,
        floor_normal: Vector3<f64>,
        renderer: &Renderer,
    ) -> Self {
        let rigid_bodies = Self::build_rigid_bodies(body_descriptors, renderer);
        let floor = Plane::new(
            floor_position,
            UnitVector3::new_normalize(floor_normal),
            renderer,
        );

        let contacts_renderer = PointsRenderer::from_points(&[], renderer);
        contacts_renderer.set_color(&Vector3::new(1.0, 0.25, 0.0), renderer);

        let pgs_solver = ProjectedGaussSeidelSolver::new(10, 0.2, 0.4, 0.2);

        Self {
            rigid_bodies,
            floor,
            pgs_solver,
            contacts_renderer,
            last_contacts: vec![],
            body_descriptors,
        }
    }

    pub fn build_rigid_bodies(
        descriptors: &[RigidBodyDescriptor],
        renderer: &Renderer,
    ) -> Box<[RigidBody]> {
        descriptors
            .iter()
            .map(|descriptor| RigidBody::new(descriptor, renderer))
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
        let detection_report =
            DetectionType::PairTraversal.detect(&self.rigid_bodies, &ContactDetection::EdgeEdge);

        self.last_contacts
            .extend(detection_report.contacts.into_iter());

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
            .map(|contact| contact.data().point)
            .collect();
        self.contacts_renderer
            .set_points(&floor_contacts_positions, renderer);
    }

    fn reset(&mut self, renderer: &Renderer) {
        self.rigid_bodies = Self::build_rigid_bodies(self.body_descriptors, renderer);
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
