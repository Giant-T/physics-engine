use nalgebra::{Point3, UnitVector3, Vector3};

use crate::{
    physics::{
        GRAVITY,
        collisions::{
            FrictionSolveMethod, Plane, ProjectedGaussSeidelSolver, RigidBody, RigidBodyDescriptor,
        },
        detections::{Contact, ContactDetection, DetectionType, detect_collisions_with_plane},
    },
    ray::Ray,
    renderer::{PointsRenderer, Renderable, Renderer, UIElement, VectorsRenderer},
};

use super::SceneRuntimeImpl;

pub struct CollisionsSceneRuntime {
    rigid_bodies: Box<[RigidBody]>,
    floor: Plane,
    pgs_solver: ProjectedGaussSeidelSolver,
    contacts_renderer: PointsRenderer,
    contact_normals_renderer: VectorsRenderer,
    show_contacts: bool,
    last_contacts: Vec<Contact>,
    body_descriptors: &'static [RigidBodyDescriptor],
    is_stabilized: bool,
    last_stabilized_change: f64,
    longest_stable_duration: f64,
}

impl CollisionsSceneRuntime {
    pub fn new(
        friction_solve_method: FrictionSolveMethod,
        friction: f64,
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

        let contact_normals_renderer = VectorsRenderer::from_vectors_positions(&[], renderer);
        contact_normals_renderer.set_color(&Vector3::new(0.0, 1.0, 0.25), renderer);

        let pgs_solver =
            ProjectedGaussSeidelSolver::new(30, 0.0, 0.2, friction, friction_solve_method);

        Self {
            rigid_bodies,
            floor,
            pgs_solver,
            contacts_renderer,
            contact_normals_renderer,
            show_contacts: false,
            last_contacts: vec![],
            body_descriptors,
            is_stabilized: false,
            last_stabilized_change: 0.0,
            longest_stable_duration: 0.0,
        }
    }

    fn root_mean_square(&self) -> f64 {
        (self
            .rigid_bodies
            .iter()
            .map(|body| body.position_squared_error())
            .sum::<f64>()
            / self.rigid_bodies.len() as f64)
            .sqrt()
    }

    fn update_stabilized(&mut self, time: f64) {
        let rms = self.root_mean_square();

        let is_stabilized = if rms <= 1e-5 { true } else { false };

        if is_stabilized != self.is_stabilized {
            self.is_stabilized = is_stabilized;

            self.last_stabilized_change = time;
        } else if is_stabilized {
            let duration = time - self.last_stabilized_change;

            if duration > self.longest_stable_duration {
                self.longest_stable_duration = duration;
            }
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
    fn update(&mut self, h: f64, time: f64) {
        for rigid_body in &mut self.rigid_bodies {
            let force = rigid_body.mass() * GRAVITY;
            rigid_body.integrate_forces(&force, &Vector3::zeros(), h);
        }

        self.last_contacts = detect_collisions_with_plane(&self.rigid_bodies, &self.floor);
        let detection_report = DetectionType::PairTraversal.detect(
            &self.rigid_bodies,
            &ContactDetection::PointTriangleAndEdgeEdge,
        );

        self.last_contacts
            .extend(detection_report.contacts.into_iter());

        self.pgs_solver
            .solve(h, &mut self.rigid_bodies, &self.last_contacts);

        for rigid_body in &mut self.rigid_bodies {
            rigid_body.integrate_position_and_rotation(h);
        }

        self.update_stabilized(time);
    }

    fn update_mesh(&mut self, renderer: &Renderer) {
        for rigid_body in &mut self.rigid_bodies {
            rigid_body.update_mesh(renderer);
        }

        let contact_positions: Box<[Vector3<f64>]> = self
            .last_contacts
            .iter()
            .map(|contact| contact.data().point)
            .collect();
        self.contacts_renderer
            .set_points(&contact_positions, renderer);

        let contact_normals: Vec<(Vector3<f64>, Vector3<f64>)> = self
            .last_contacts
            .iter()
            .map(|contact| (contact.data().normal.into_inner(), contact.data().point))
            .collect();
        self.contact_normals_renderer
            .set_vectors_positions(&contact_normals, renderer);
    }

    fn reset(&mut self, renderer: &Renderer) {
        self.rigid_bodies = Self::build_rigid_bodies(self.body_descriptors, renderer);

        self.pgs_solver.reset();

        self.last_contacts = vec![];
        self.contacts_renderer.set_points(&[], renderer);
        self.contact_normals_renderer
            .set_vectors_positions(&[], renderer);

        self.is_stabilized = false;
        self.last_stabilized_change = 0.0;
    }

    fn select_from_ray(&mut self, _: &Ray, _: &Renderer) {
        return; // Ne fait rien
    }
}

impl Renderable for CollisionsSceneRuntime {
    fn render(&self, renderer: &Renderer, render_pass: &mut wgpu::RenderPass) {
        for rigid_body in &self.rigid_bodies {
            rigid_body.render(renderer, render_pass);
        }

        self.floor.render(renderer, render_pass);

        if self.show_contacts {
            self.contacts_renderer.render(renderer, render_pass);
            self.contact_normals_renderer.render(renderer, render_pass);
        }
    }
}

impl UIElement for CollisionsSceneRuntime {
    fn ui(&mut self, ui: &mut egui::Ui, renderer: &Renderer) {
        ui.label(format!(
            "RMS des positions: {:.10}",
            self.root_mean_square()
        ));
        ui.label(format!(
            "Plus longue durée de stabilité: {:.2}s",
            self.longest_stable_duration
        ));
        ui.label(format!("Angle du plancher: {:.2}°", self.floor.angle()));
        self.pgs_solver.ui(ui, renderer);

        ui.checkbox(
            &mut self.show_contacts,
            "Afficher les contacts (points et normales)",
        );
    }
}
